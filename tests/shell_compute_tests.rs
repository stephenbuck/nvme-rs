//! The shell's `compute` command: local memory, range sets, running programs, program management and the self test.
//!
//! Run:  cargo test --release --features sim,shell --test shell_compute_tests

use ssd_dma_fw_embassy::{sim, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

#[test]
fn slm_write_read_fill_copy() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("compute slm write 0 01020304").await.contains("wrote 4 B"));
        let r = ssd.shell_exec("compute slm read 0 4").await;
        assert!(r.contains("01 02 03 04"), "{r}");
        assert!(ssd.shell_exec("compute slm fill 16 16 0xA5A5A5A5").await.contains("filled 16 B"));
        assert!(ssd.shell_exec("compute slm read 16 4").await.contains("a5 a5 a5 a5"));
        assert!(ssd.shell_exec("compute slm copy 64 0:4,16:4").await.contains("copied 8 B"));
        let r = ssd.shell_exec("compute slm read 64 8").await;
        assert!(r.contains("01 02 03 04 a5 a5 a5 a5"), "{r}");
        assert!(ssd.shell_exec("compute slm write 0 abc").await.contains("usage"));
    });
}

#[test]
fn run_device_programs_on_ranges_and_sets() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("compute slm write 0 0102030401020304").await;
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
        let id: String = n.chars().filter(|c| c.is_ascii_digit()).collect();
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
        ssd.shell_exec("compute slm write 0 0102030405000000").await;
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
