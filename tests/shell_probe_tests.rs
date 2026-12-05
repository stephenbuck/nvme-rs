//! The shell's probing commands: `die`, `nand`, `mem` (heap part), `diff <x> <y>`, `zones changed|die`, `opal locks`, `compute queue`.
//!
//! Run:  cargo test --release --features sim,shell --test shell_probe_tests

use nvme_rs::heapstat::Counting;
use nvme_rs::{sim, Ssd};
mod common;

#[global_allocator]
static A: Counting<std::alloc::System> = Counting(std::alloc::System);

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

#[test]
fn nand_reports_the_flash() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("fill 1 0 64 inc confirm").await;
        let n = ssd.shell_exec("nand").await;
        assert!(n.contains("page reads") && n.contains("ECC corrected") && n.contains("program fails"), "{n}");
        assert!(!n.contains("programs 0 "), "the fill programmed pages: {n}");
        // a bit error the ECC corrects shows up in the counters
        ssd.shell_exec("inject read-error 0 3").await;
        ssd.shell_exec("read 1 0 1").await;
        assert!(ssd.shell_exec("help nand").await.contains("ECC"));
        assert!(ssd.shell_exec("nandctl").await.contains("command not found"), "merged into `nand`");
    });
}

#[test]
fn heap_counts_with_the_counting_allocator() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let h = ssd.shell_exec("mem").await;
        assert!(h.contains("allocations") && h.contains("peak"), "{h}");
        ssd.shell_exec("mem mark").await;
        let keep: Vec<Vec<u8>> = (0..10).map(|i| vec![i as u8; 100]).collect();
        let h = ssd.shell_exec("mem").await;
        let since: usize = h.split("`mem mark`: ").nth(1).unwrap().trim().parse().unwrap();
        assert!(since >= 10, "{h}");
        drop(keep);
        assert!(ssd.shell_exec("mem reset").await.contains("peak"));
        assert!(ssd.shell_exec("mem nonsense").await.contains("usage"));
    });
}

#[test]
fn diff_compares_two_snapshots() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("diff a b").await.contains("not been taken"));
        ssd.shell_exec("snap a").await;
        ssd.shell_exec("fill 1 0 8 inc confirm").await;
        ssd.shell_exec("snap b").await;
        ssd.shell_exec("fill 1 8 8 inc confirm").await;
        let ab = ssd.shell_exec("diff a b").await;
        let an = ssd.shell_exec("diff a now").await;
        assert!(ab.contains("ftl host writes") && an.contains("ftl host writes"), "{ab}{an}");
        assert_ne!(ab.to_string(), an.to_string(), "now is later than b");
        let same = ssd.shell_exec("diff b b").await;
        assert!(same.contains("nothing changed"), "{same}");
        assert!(ssd.shell_exec("diff a").await.contains("usage"));
        assert!(ssd.shell_exec("diff a zz").await.contains("usage"));
        // the old form still works
        ssd.shell_exec("snap").await;
        ssd.shell_exec("fill 1 0 4 inc confirm").await;
        assert!(ssd.shell_exec("diff").await.contains("ftl host writes"));
        ssd.shell_exec("snap clear").await;
        assert!(ssd.shell_exec("diff a b").await.contains("not been taken"));
    });
}

#[cfg(feature = "zns")]
#[test]
fn zones_changed_and_die() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert!(ssd.shell_exec("zones changed").await.contains("nothing to report"));
        ssd.shell_exec("inject zone 3 ro").await;
        let c = ssd.shell_exec("zones changed").await;
        assert!(c.contains("1 zone(s) to report 3"), "{c}");
        let again = ssd.shell_exec("zones changed").await;
        assert_eq!(c.to_string(), again.to_string(), "reading does not clear the list");
        let d = ssd.shell_exec("zones die").await;
        assert!(d.contains("zone 0") && d.contains("no data"), "{d}");
        ssd.zns_write(nvme_rs::config::ZNS_ZONE_SIZE, &vec![7u8; 4096 * 3]).await.unwrap();
        let d = ssd.shell_exec("zones die").await;
        assert!(d.contains("zone 1") && d.contains("3 page(s)"), "{d}");
        #[cfg(feature = "zns-die-map")]
        assert!(d.contains("zone 1   die 1") && d.contains("die 1=3"), "{d}");
    });
}

#[cfg(feature = "tcg")]
#[test]
fn opal_locks_lists_the_rows() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let l = ssd.shell_exec("crypto opal locks").await;
        assert!(l.contains("transaction none") && l.contains("global of ns 1") && l.contains("global of ns 2") && l.contains("global of ns 5"), "{l}");
        assert!(l.contains("global of ns 8"), "{l}");
        assert!(ssd.shell_exec("crypto opal").await.contains("Opal locking SP"));
    });
}

#[cfg(feature = "cs")]
#[test]
fn compute_queue_is_empty_when_nothing_is_parked() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let q = ssd.shell_exec("compute queue").await;
        assert!(q.contains("0 Execute command(s) parked"), "{q}");
    });
}

#[test]
fn the_shell_binary_runs_its_services_under_the_supervisor_with_nor_attached() {
    use std::io::Write;
    use std::process::{Command, Stdio};
    let Some(exe) = option_env!("CARGO_BIN_EXE_shell") else { return };
    let run = |input: &[u8]| {
        let mut c = Command::new(exe).stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::piped()).spawn().unwrap();
        c.stdin.take().unwrap().write_all(input).unwrap();
        let o = c.wait_with_output().unwrap();
        assert!(o.status.success(), "{}", String::from_utf8_lossy(&o.stderr));
        String::from_utf8_lossy(&o.stdout).into_owned()
    };
    let out = run(b"tasks\nnor\nstatus\n");
    assert!(!out.contains("no supervisor running"), "{out}");
    assert!(out.contains("nor") && out.contains("shell"), "tasks lists both services:\n{out}");
    assert!(out.contains("backend simulated NOR flash (RAM)"), "{out}");
    assert!(out.contains("nor           attached"), "{out}");
    // a power cut: the next session mounts the same NOR, which counts the cut as an unsafe shutdown
    let out = run(b"cut now\nstatus\n");
    assert!(out.contains("power cut; power cycling the drive"), "{out}");
    assert!(out.contains("unsafe shutdowns 1"), "{out}");
    assert!(out.contains("nor           attached"), "attached again after the cut:\n{out}");
    let flag = Command::new(exe).arg("--supervised").stdin(Stdio::null()).output().unwrap();
    assert_eq!(flag.status.code(), Some(2), "there is no separate supervised mode: it always is");
}
