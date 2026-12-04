//! The host side of the csd-wasm example (examples/csd-wasm/README.md): start the emulated drive, put text in its subsystem local memory,
//! download the word-count WebAssembly program, activate it, run it with Execute Program, and read its results back, checking them
//! against the same count done here.
//!
//! Run: `just example-csd-wasm` (builds the program first), or
//!      `cargo run --release --example csd-wasm --features sim,cs-wasm -- [program.wasm] [text file]`

use nvme_rs::compute::{RangeSel, PTYPE_WASM};
use nvme_rs::config::CP_DEVICE_PROGRAMS;
use nvme_rs::{sim, Ssd};

const DEFAULT_WASM: &str = "examples/csd-wasm/program/target/wasm32-unknown-unknown/release/csd_wasm_wordcount.wasm";

/// Where the text goes in the local memory, and where the program writes its summary.
const TEXT_AT: u64 = 0;
const SUMMARY_AT: u64 = 64 * 1024;

const SAMPLE: &str = "Computational storage moves the work to the data.\n\
The host downloads a program to the drive, points it at memory the drive owns,\n\
and gets back a small answer instead of every byte.\n";

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let wasm_path = args.first().map_or(DEFAULT_WASM, String::as_str);
    let module = std::fs::read(wasm_path).unwrap_or_else(|e| {
        eprintln!("{wasm_path}: {e}\nbuild the program first: cargo build --release --target wasm32-unknown-unknown --manifest-path examples/csd-wasm/program/Cargo.toml");
        std::process::exit(1)
    });
    let mut text = match args.get(1) {
        Some(p) => std::fs::read(p).unwrap_or_else(|e| panic!("{p}: {e}")),
        None => SAMPLE.as_bytes().to_vec(),
    };
    // Memory Write moves whole dwords: pad with spaces, which count as nothing
    let len = text.len();
    text.resize(len.next_multiple_of(4), b' ');
    assert!(text.len() as u64 <= SUMMARY_AT, "the text must fit below the summary at {SUMMARY_AT:#x}");

    let ssd = Ssd::new();
    let pind = CP_DEVICE_PROGRAMS as u16; // the first downloadable slot: the ones below hold the drive's own programs
    sim::run(ssd.drive(async {
        println!("1. the drive: local memory of {} KiB, backend {}", ssd.slm_size() / 1024, ssd.slm_backend());

        ssd.slm_write(TEXT_AT, &text).await.expect("Memory Write");
        println!("2. Memory Write: {len} bytes of text at {TEXT_AT:#x}");

        let image = nvme_rs::wasm::pad_image(&module);
        ssd.cp_load_program(pind, PTYPE_WASM, None, &image).await.expect("Load Program");
        println!("3. Load Program: {} byte module ({} padded) into slot {pind} as type {PTYPE_WASM:#04x} (WebAssembly)", module.len(), image.len());

        ssd.cp_activate(pind).await.expect("Program Activation");
        println!("4. Program Activation: slot {pind} active");

        // one range covering the text and the summary; CPARAM1 = bytes of text, CPARAM2 = where the summary goes
        let ranges = [(TEXT_AT, (SUMMARY_AT + 16) as u32)];
        let words = ssd.cp_execute(pind, RangeSel::Ranges(&ranges), &[], len as u64, SUMMARY_AT).await.expect("Execute Program");
        println!("5. Execute Program: returned {words} (words)");

        let s = ssd.slm_read(SUMMARY_AT, 16).await.expect("Memory Read");
        let f = |i: usize| u32::from_le_bytes(s[4 * i..4 * i + 4].try_into().expect("4 bytes"));
        let (lines, w, bytes, longest) = (f(0), f(1), f(2), f(3));
        println!("6. Memory Read of the summary: {lines} lines, {w} words, {bytes} bytes, longest word {longest}");
        println!("   trace: {:?}", ssd.cp_ebpf_trace());

        // the same count on the host, which had to hold all of the text to do it
        let t = &text[..len];
        let host_words = t.split(u8::is_ascii_whitespace).filter(|x| !x.is_empty()).count() as u32;
        let host_lines = t.iter().filter(|&&b| b == b'\n').count() as u32;
        let host_longest = t.split(u8::is_ascii_whitespace).map(|x| x.len() as u32).max().unwrap_or(0);
        assert_eq!((lines, w, bytes, longest), (host_lines, host_words, len as u32, host_longest), "drive and host disagree");
        assert_eq!(words, u64::from(w));
        let st = ssd.cs_stats();
        println!("7. checked against the host's own count: they agree.  Engine: {} executes, {} faults, {} steps", st.executes, st.faults, st.steps);
    }));
}
