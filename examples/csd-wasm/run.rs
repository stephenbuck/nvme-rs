//! The host side of the csd-wasm example (examples/csd-wasm/README.md): start the emulated drive, put text in its subsystem local memory,
//! download the word-count WebAssembly program, activate it, run it with Execute Program, and read its results back, checking them
//! against the same count done here.
//!
//! Run: `just example-csd-wasm [text file] [program.wasm]` (builds the program first), or
//!      `cargo run --release --example csd-wasm --features sim,cs-wasm -- [program.wasm] [text file]` ("" for the default module)

use nvme_rs::compute::{RangeSel, PTYPE_WASM};
use nvme_rs::config::CP_DEVICE_PROGRAMS;
use nvme_rs::nvme::StatusSet;
use nvme_rs::{sim, Ssd};

const DEFAULT_WASM: &str = "examples/csd-wasm/program/target/wasm32-unknown-unknown/release/csd_wasm_wordcount.wasm";

/// Where the text goes in the local memory, and where the program writes its summary.
const TEXT_AT: u64 = 0;
const SUMMARY_AT: u64 = 64 * 1024;

const SAMPLE: &str = "Computational storage moves the work to the data.\n\
The host downloads a program to the drive, points it at memory the drive owns,\n\
and gets back a small answer instead of every byte.\n";

/// Bad input from the command line: say what and stop (a panic is for bugs, not for a missing file).
fn fail(msg: &str) -> ! {
    eprintln!("{msg}");
    std::process::exit(1)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    // "" keeps the default, so a text file can be given alone: `-- "" notes.txt`
    let wasm_path = args.first().map(String::as_str).filter(|p| !p.is_empty()).unwrap_or(DEFAULT_WASM);
    let module = std::fs::read(wasm_path).unwrap_or_else(|e| {
        fail(&format!("{wasm_path}: {e}\nbuild the program first: cargo build --release --target wasm32-unknown-unknown --manifest-path examples/csd-wasm/program/Cargo.toml"))
    });
    let mut text = match args.get(1).filter(|p| !p.is_empty()) {
        Some(p) => std::fs::read(p).unwrap_or_else(|e| fail(&format!("{p}: {e}"))),
        None => SAMPLE.as_bytes().to_vec(),
    };
    // Memory Write moves whole dwords: pad with spaces, which count as nothing
    let len = text.len();
    text.resize(len.next_multiple_of(4), b' ');
    if text.len() as u64 > SUMMARY_AT {
        fail(&format!("{len} bytes of text: at most {SUMMARY_AT} fit below the summary"));
    }

    let ssd = Ssd::new();
    // the first downloadable slot: the ones below hold the drive's own programs
    let pind = u16::try_from(CP_DEVICE_PROGRAMS).expect("a handful of device-defined programs");
    sim::run(ssd.drive(async {
        println!("1. the drive: local memory of {} KiB, backend {}", ssd.slm_size() / 1024, ssd.slm_backend());

        ssd.slm_write(TEXT_AT, &text).await.expect("Memory Write");
        println!("2. Memory Write: {len} bytes of text at {TEXT_AT:#x}");

        let image = nvme_rs::wasm::pad_image(&module);
        // a module the drive refuses (not WebAssembly, an import it does not provide, no entry point) is Invalid Program Data
        if let Err(e) = ssd.cp_load_program(pind, PTYPE_WASM, None, &image).await {
            fail(&format!("Load Program of {wasm_path}: {}", e.text_in(StatusSet::Compute)));
        }
        println!("3. Load Program: {} byte module ({} padded) into slot {pind} as type {PTYPE_WASM:#04x} (WebAssembly)", module.len(), image.len());

        ssd.cp_activate(pind).await.expect("Program Activation");
        println!("4. Program Activation: slot {pind} active");

        // one range covering the text and the summary; CPARAM1 = bytes of text, CPARAM2 = where the summary goes
        let ranges = [(TEXT_AT, u32::try_from(SUMMARY_AT + 16).expect("64 KiB + 16 fits a range length"))];
        // a program that faults (an access outside the ranges, an endless loop, a trap) fails the command; the drive carries on
        let words = ssd
            .cp_execute(pind, RangeSel::Ranges(&ranges), &[], len as u64, SUMMARY_AT)
            .await
            .unwrap_or_else(|e| fail(&format!("Execute Program: {} ({} faults so far)", e.text_in(StatusSet::Compute), ssd.cs_stats().faults)));
        println!("5. Execute Program: returned {words} (words)");

        let s = ssd.slm_read(SUMMARY_AT, 16).await.expect("Memory Read");
        let f = |i: usize| u32::from_le_bytes(s[4 * i..4 * i + 4].try_into().expect("4 bytes"));
        let (lines, w, bytes, longest) = (f(0), f(1), f(2), f(3));
        println!("6. Memory Read of the summary: {lines} lines, {w} words, {bytes} bytes, longest word {longest}");
        println!("   trace: {:?}", ssd.cp_ebpf_trace());

        // the same count on the host, which had to hold all of the text to do it
        // every count is at most the text's length, which `fail` held to 64 KiB above
        let n = |x: usize| u32::try_from(x).expect("counts of at most 64 KiB of text");
        let t = &text[..len];
        let host_words = n(t.split(u8::is_ascii_whitespace).filter(|x| !x.is_empty()).count());
        let host_lines = n(t.iter().filter(|&&b| b == b'\n').count());
        let host_longest = t.split(u8::is_ascii_whitespace).map(|x| n(x.len())).max().unwrap_or(0);
        assert_eq!((lines, w, bytes, longest), (host_lines, host_words, n(len), host_longest), "drive and host disagree");
        assert_eq!(words, u64::from(w));
        let st = ssd.cs_stats();
        println!("7. checked against the host's own count: they agree.  Engine: {} executes, {} faults, {} steps", st.executes, st.faults, st.steps);
    }));
}
