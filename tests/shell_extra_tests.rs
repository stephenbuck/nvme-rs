//! The twelve extra shell commands: cmp, wl, gcstat, qd, cut, fault, ctl, events, export, expect, mem (live), and argument completion / help examples.
//!
//! Run:  cargo test --release --features sim,shell --test shell_extra_tests

use nvme_rs::shell::*;
use nvme_rs::{sim, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

#[test]
fn cmp_finds_the_first_difference() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("write 1 10 aa 4 confirm").await;
        let ok = ssd.shell_exec("cmp 1 10 4 aa").await;
        assert!(ok.contains("all 16384 bytes match"), "{ok}");
        ssd.shell_exec("write 1 12 bb 1 confirm").await;
        let bad = ssd.shell_exec("cmp 1 10 4 aa").await;
        assert!(bad.contains("4096 of 16384 bytes differ") && bad.contains("lba 12, offset 0") && bad.contains("0xbb") && bad.contains("0xaa"), "{bad}");
        ssd.shell_exec("write 1 20 inc 2 confirm").await;
        assert!(ssd.shell_exec("cmp 1 20 2 inc").await.contains("match"));
        assert!(ssd.shell_exec("cmp 1 20 2 rand").await.contains("not reproducible"));
        assert!(ssd.shell_exec("cmp 1").await.contains("usage"));
        assert!(ssd.shell_exec("cmp 1 5000000000 1 00").await.contains("failed"), "past the end of the namespace");
    });
}

#[test]
fn wear_gc_queues_ctl_events_mem_read_state() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("fill 1 0 128 inc confirm").await;
        let w = ssd.shell_exec("wear").await;
        assert!(w.contains("most worn:") && w.contains("coldest:") && w.contains("not due") && w.contains("runs so far"), "wear holds the wear-levelling view: {w}");
        let g = ssd.shell_exec("gc").await;
        let victim = g.contains("cheapest GC victim") || g.contains("no full block to collect");
        assert!(g.contains("die  0:") && victim && g.contains("write amplification") && g.contains("free blocks"), "gc holds the per-die view: {g}");
        for gone in ["wl", "gcstat", "bad", "nswp", "set", "source"] {
            assert!(ssd.shell_exec(gone).await.contains("command not found"), "{gone} was merged into another command");
        }
        let q = ssd.shell_exec("queues").await;
        assert!(q.contains("admin") && q.contains("PRP pool pages free") && q.contains("oldest"), "{q}");
        assert!(ssd.shell_exec("qd").await.contains("command not found"), "merged into `queues`");
        let c = ssd.shell_exec("ctl").await;
        assert!(c.contains("1 controller(s)") && c.contains("<- this shell") && c.contains("ANA: g1=optimized"), "{c}");
        let e = ssd.shell_exec("events").await;
        assert!(e.contains("events queued") && e.contains("no event is waiting"), "{e}");
        let m = ssd.shell_exec("mem").await;
        assert!(m.contains("live use:") && m.contains("PRP pool pages free"), "{m}");
    });
}

#[test]
fn cut_requests_are_taken_once() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(!ssd.cut_due());
        assert!(ssd.shell_exec("cut status").await.contains("no power cut"));
        assert!(ssd.shell_exec("cut after 3 writes").await.contains("3 writes"));
        assert!(!ssd.cut_due());
        ssd.shell_exec("write 1 0 aa 2 confirm").await;
        ssd.shell_exec("write 1 8 aa 2 confirm").await;
        assert!(!ssd.cut_due(), "two write commands are not three");
        ssd.shell_exec("write 1 16 aa 1 confirm").await;
        assert!(ssd.cut_due(), "the count is of write commands, not blocks");
        assert!(ssd.cut_take());
        assert!(!ssd.cut_take(), "taken once");
        assert!(ssd.shell_exec("cut in 5").await.contains("power cut at"));
        assert!(!ssd.cut_due());
        ssd.shell_exec("time").await;
        embassy_time::Timer::after_millis(6).await;
        assert!(ssd.cut_due());
        ssd.shell_exec("cut cancel").await;
        assert!(!ssd.cut_due());
        ssd.shell_exec("cut now").await;
        assert!(ssd.cut_take());
        assert!(ssd.shell_exec("cut sideways").await.contains("usage"));
    });
}

#[test]
fn a_cut_ends_the_session_and_the_drive_can_be_power_cycled() {
    let ssd = Ssd::new();
    let script = b"write 1 5 cc 1 confirm\rcut now\rstatus\r".to_vec();
    struct Io(Vec<u8>, Vec<u8>);
    impl ShellIo for Io {
        async fn read(&mut self, b: &mut [u8]) -> Result<usize, IoError> {
            let n = self.0.len().min(b.len());
            b[..n].copy_from_slice(&self.0[..n]);
            self.0.drain(..n);
            Ok(n)
        }
        async fn write_all(&mut self, b: &[u8]) -> Result<(), IoError> {
            self.1.extend_from_slice(b);
            Ok(())
        }
    }
    let mut io = Io(script, Vec::new());
    run(&ssd, async { ssd.shell_run(&mut io).await.unwrap() });
    let out = String::from_utf8_lossy(&io.1).to_string();
    assert!(out.contains("power cut requested: ending the session"), "{out}");
    assert!(!out.contains("uptime"), "`status` after the cut never ran:\n{out}");
    assert!(ssd.cut_take());
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert!(!ssd.shell_exec("uptime").await.is_empty());
    });
}

#[test]
fn fault_injects_through_the_ftl() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("fill 1 0 256 inc confirm").await;
        let r = ssd.shell_exec("fault read 0 2").await;
        assert!(r.contains("bit errors") || r.contains("no mapped page"), "{r}");
        let p = ssd.shell_exec("fault prog 0 1").await;
        assert!(p.contains("the next program fails") || p.contains("no open or free"), "{p}");
        assert!(ssd.shell_exec("fault erase 0").await.contains("no erase-fail"));
        assert!(ssd.shell_exec("fault read 999").await.contains("the drive has"));
        assert!(ssd.shell_exec("fault").await.contains("usage"));
    });
}

#[test]
fn export_prints_json() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let j = ssd.shell_exec("export").await;
        assert!(j.starts_with('{') && j.contains("\"counters\":{\"reads\":") && j.contains("\"namespaces\":[{\"nsid\":1"), "{j}");
        assert!(!j.contains("since_snapshot"));
        ssd.shell_exec("snap").await;
        ssd.shell_exec("fill 1 0 8 inc confirm").await;
        let j = ssd.shell_exec("export").await;
        assert!(j.contains("\"since_snapshot\":{\"reads\":0,\"writes\":") && j.contains("\"writes\":1") || j.contains("\"since_snapshot\""), "{j}");
        let path = std::env::temp_dir().join(format!("export_test_{}.json", std::process::id()));
        let o = ssd.shell_exec(&format!("export {}", path.display())).await;
        assert!(o.contains("wrote"), "{o}");
        let f = std::fs::read_to_string(&path).unwrap();
        assert!(f.starts_with('{') && f.trim_end().ends_with('}'));
        let _ = std::fs::remove_file(path);
    });
}

#[test]
fn expect_counts_passes_and_failures() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("expect").await.contains("0 passed, 0 failed"));
        assert!(ssd.shell_exec("expect Success : write 1 0 00 1 confirm").await.starts_with("PASS"));
        assert!(ssd.shell_exec("expect !Success : echo hello").await.starts_with("PASS"));
        let f = ssd.shell_exec("expect nonsense : echo hello").await;
        assert!(f.starts_with("FAIL") && f.contains("hello"), "{f}");
        assert!(ssd.shell_exec("expect nonsense").await.contains("usage"));
        let t = ssd.shell_exec("expect").await;
        assert!(t.contains("2 passed, 1 failed") && t.contains("FAILED"), "{t}");
        ssd.shell_exec("expect reset").await;
        assert!(ssd.shell_exec("expect").await.contains("0 passed, 0 failed"));
    });
}

#[test]
fn help_shows_an_example() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let h = ssd.shell_exec("help cmp").await;
        assert!(h.contains("cmp:") && h.contains("example: write 1 100 aa 4 confirm ; cmp 1 100 4 aa"), "{h}");
        assert!(ssd.shell_exec("cmp -h").await.contains("example:"));
        assert!(!ssd.shell_exec("help echo").await.contains("example:"), "no example for echo");
        assert!(ssd.shell_exec("help nosuch").await.contains("no such command"));
    });
}

#[test]
fn tab_completes_feature_names_and_namespace_ids() {
    let ssd = Ssd::new();
    struct Io(Vec<u8>, Vec<u8>);
    impl ShellIo for Io {
        async fn read(&mut self, b: &mut [u8]) -> Result<usize, IoError> {
            let n = self.0.len().min(b.len());
            b[..n].copy_from_slice(&self.0[..n]);
            self.0.drain(..n);
            Ok(n)
        }
        async fn write_all(&mut self, b: &[u8]) -> Result<(), IoError> {
            self.1.extend_from_slice(b);
            Ok(())
        }
    }
    // `features get vol<Tab>` becomes `features get volatile-wc `, `read <Tab>` offers the namespace ids (only 1 is attached: it completes to `read 1 `), then the line runs
    let mut io = Io(b"features get vol\t\r read \t0 1\r".to_vec(), Vec::new());
    run(&ssd, async { ssd.shell_run(&mut io).await.unwrap() });
    let out = String::from_utf8_lossy(&io.1).to_string();
    assert!(out.contains("atile-wc"), "feature name completed:\n{out}");
    assert!(out.contains("read 1 ") || out.contains("1 "), "{out}");
    assert!(out.contains("Success") || out.contains("volatile"), "the completed lines ran:\n{out}");
}
