//! The shell's `slm` command (local memory, its bench) and `compute` command (range sets, running programs, program management, the self test).
//!
//! Run:  cargo test --release --features sim,shell --test shell_compute_tests

use nvme_rs::{sim, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

#[test]
fn slm_write_read_fill_copy() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("slm write 0 01020304").await.contains("wrote 4 B"));
        let r = ssd.shell_exec("slm read 0 4").await;
        assert!(r.contains("01 02 03 04"), "{r}");
        assert!(ssd.shell_exec("slm write 16 a5a5a5a5").await.contains("wrote 4 B"));
        assert!(ssd.shell_exec("slm fill 20 12").await.contains("zeroed 12 B"));
        assert!(ssd.shell_exec("slm read 16 4").await.contains("a5 a5 a5 a5"));
        assert!(ssd.shell_exec("slm fill 16 16 0xA5A5A5A5").await.contains("usage"), "no pattern argument");
        assert!(ssd.shell_exec("slm copy 64 0:4,16:4").await.contains("copied 8 B"));
        let r = ssd.shell_exec("slm read 64 8").await;
        assert!(r.contains("01 02 03 04 a5 a5 a5 a5"), "{r}");
        assert!(ssd.shell_exec("slm write 0 abc").await.contains("usage"));
    });
}

#[test]
fn the_slm_command_shows_the_backend_and_moves_bytes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let r = ssd.shell_exec("slm").await;
        assert!(r.contains("backend ram") && r.contains("0 reads, 0 writes"), "{r}");
        assert!(ssd.shell_exec("slm write 0 0a0b0c0d").await.contains("wrote 4 B"));
        assert!(ssd.shell_exec("slm fill 8 8").await.contains("zeroed 8 B"));
        assert!(ssd.shell_exec("slm copy 32 0:4,8:4").await.contains("copied 8 B"));
        let r = ssd.shell_exec("slm read 32 8").await;
        assert!(r.contains("0a 0b 0c 0d 00 00 00 00"), "{r}");
        let r = ssd.shell_exec("slm stats").await;
        assert!(r.contains("1 reads, 1 writes, 1 fills, 1 copies"), "{r}");
        assert!(ssd.shell_exec("slm read 2 4").await.contains("failed"), "unaligned");
        assert!(ssd.shell_exec("slm bogus").await.contains("usage: slm"));
        assert!(ssd.shell_exec("help").await.contains("slm"));
    });
}

#[test]
fn slm_bench_measures_each_memory_command_and_names_the_backend() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // the local memory is the top-level `slm` only
        assert!(ssd.shell_exec("compute slm").await.contains("usage: compute"));
        let r = ssd.shell_exec("slm bench read 4096 1").await;
        assert!(r.contains("slm read 4096 B (backend ram)") && r.contains(" 0 errors") && r.contains("commands/s"), "{r}");
        // the ones that change the memory need confirm
        assert!(ssd.shell_exec("slm bench write 4096 1").await.contains("usage: slm bench"));
        for kind in ["write", "fill", "copy"] {
            let r = ssd.shell_exec(&format!("slm bench {kind} 1024 1 confirm")).await;
            assert!(r.contains(&format!("slm {kind} 1024 B")) && r.contains(" 0 errors"), "{r}");
        }
        let s = ssd.shell_exec("slm stats").await;
        assert!(!s.contains(" 0 copies"), "the copies were counted: {s}");
        // sizes: dword multiples up to 64 KiB; seconds 1..60
        for bad in ["read 6 1", "read 0 1", "read 131072 1", "read 4096 0", "read 4096 61", "erase 4096 1"] {
            assert!(ssd.shell_exec(&format!("slm bench {bad}")).await.contains("usage: slm bench"), "{bad}");
        }
    });
}

#[test]
fn run_device_programs_on_ranges_and_sets() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("slm write 0 0102030401020304").await;
        for p in ["sum32", "count"] {
            let n = ["crc32", "count", "fill", "sum32"].iter().position(|x| *x == p).unwrap();
            ssd.shell_exec(&format!("compute prog activate {n}")).await;
        }
        // sum32: 0x04030201 * 2
        let r = ssd.shell_exec("compute run sum32 0:8").await;
        assert!(r.contains(&format!("returned {}", 0x0403_0201u64 * 2)), "{r}");
        let r = ssd.shell_exec("compute run count 0:8 1").await;
        assert!(r.contains("returned 2 "), "{r}");
        let n = ssd.shell_exec("compute set new 0:4,4:4").await;
        assert!(n.contains("range set"), "{n}");
        let id: String = n.chars().filter(char::is_ascii_digit).collect();
        let l = ssd.shell_exec("compute set list").await;
        assert!(l.contains("1 range set"), "{l}");
        let r = ssd.shell_exec(&format!("compute run sum32 set:{id}")).await;
        assert!(r.contains(&format!("returned {}", 0x0403_0201u64 * 2)), "{r}");
        assert!(ssd.shell_exec(&format!("compute set del {id}")).await.contains("deleted"));
        assert!(ssd.shell_exec("compute run sum32 0:0").await.contains("usage"));
    });
}

#[cfg(feature = "cs-ebpf")]
#[test]
fn load_activate_run_unload() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("slm write 0 0102030405000000").await;
        assert!(ssd.shell_exec("compute prog load 4 sumbytes").await.contains("loaded"));
        assert!(ssd.shell_exec("compute prog activate 4").await.contains("activated"));
        assert!(ssd.shell_exec("compute prog list").await.contains("4: downloadable, active"));
        let r = ssd.shell_exec("compute run 4 0:8").await;
        assert!(r.contains("returned 15 "), "{r}");
        assert!(ssd.shell_exec("compute prog deactivate 4").await.contains("deactivated"));
        assert!(ssd.shell_exec("compute prog unload 4").await.contains("unloaded"));
    });
}

#[test]
fn selftest_passes_and_plain_compute_still_works() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let r = ssd.shell_exec("compute selftest").await;
        assert!(r.contains("selftest passed") && !r.contains("FAIL"), "{r}");
        assert!(ssd.shell_exec("compute").await.contains("programs"));
        assert!(ssd.shell_exec("compute queue").await.contains("parked"));
    });
}

/// `compute prog load <n> wasm`: a module on the line as hex, or staged in the local memory with `slm write`s and loaded from
/// `slm:<off>:<len>` (the way a real one goes in: a command line holds 128 bytes).  Odd lengths are padded for Load Program.
#[cfg(feature = "cs-wasm")]
#[test]
fn compute_prog_load_takes_a_wasm_module_from_the_line_or_the_local_memory() {
    // run(p1, p2) = p1 + p2 + mem_len()
    let m = wat::parse_str(
        r#"(module (import "nvme" "mem_len" (func $l (result i64))) (memory (export "memory") 1)
             (func (export "run") (param i64 i64) (result i64) (i64.add (i64.add (local.get 0) (local.get 1)) (call $l))))"#,
    )
    .unwrap();
    let hex: String = m.iter().map(|b| format!("{b:02x}")).collect();
    let ssd = Ssd::new();
    run(&ssd, async {
        // on the line, when it fits
        if hex.len() < 90 {
            let r = ssd.shell_exec(&format!("compute prog load 4 wasm {hex}")).await;
            assert!(r.contains("loaded"), "{r}");
            ssd.shell_exec("compute prog unload 4").await;
        }
        // staged: 24 bytes per `slm write`, the last one padded to a dword
        for (i, c) in m.chunks(24).enumerate() {
            let mut h: String = c.iter().map(|b| format!("{b:02x}")).collect();
            while !h.len().is_multiple_of(8) {
                h.push('0');
            }
            assert!(ssd.shell_exec(&format!("slm write {} {h}", 4096 + i * 24)).await.contains("wrote"));
        }
        let r = ssd.shell_exec(&format!("compute prog load 5 wasm slm:4096:{}", m.len())).await;
        assert!(r.contains("loaded"), "{r}");
        assert!(ssd.shell_exec("compute prog activate 5").await.contains("activated"));
        let r = ssd.shell_exec("compute run 5 0:16 1 2").await;
        assert!(r.contains("returned 19"), "1 + 2 + 16 bytes of ranges: {r}");
        // bad sources
        assert!(ssd.shell_exec("compute prog load 6 wasm slm:4096").await.contains("slm:<off>:<len>"));
        // the drive's status is named, not lost
        let r = ssd.shell_exec("compute prog load 6 wasm slm:999999999:4").await;
        assert!(r.contains("failed: ") && r.contains("SCT"), "{r}");
        // a typed length is bounded before anything is computed from it: no overflow, no truncation to a small length on 32 bits
        for len in ["18446744073709551615", "0x100000004", "0x7fffffff"] {
            let r = ssd.shell_exec(&format!("compute prog load 6 wasm slm:0:{len}")).await;
            assert!(r.contains("at most the local memory transfer limit"), "{len}: {r}");
        }
        assert!(ssd.shell_exec("compute prog load 6 wasm abc").await.contains("hex"));
        // garbage is refused by the drive: Invalid Program Data, and nothing loads
        assert!(ssd.shell_exec("slm write 8192 00000000").await.contains("wrote"));
        assert!(ssd.shell_exec("compute prog load 6 wasm slm:8192:4").await.contains("failed"));
    });
}
