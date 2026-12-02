//! Text log ring (feature `log-text`) and the shell's `dmesg`.
//!
//! Run:  cargo test --release --features sim --test logring_tests

use ssd_dma_fw_embassy::config::{LOG_LINES, LOG_LINE_MAX};
use ssd_dma_fw_embassy::logring::*;
use ssd_dma_fw_embassy::{sim, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

fn lines() -> Vec<(u8, String)> {
    let mut v = vec![];
    for_each_newest(1000, |_, l, t| v.push((l, t.to_string())));
    v
}

#[test]
fn threshold_ring_and_truncation() {
    clear();
    set_level(INFO);
    push(DEBUG, format_args!("hidden {}", 1));
    push(INFO, format_args!("shown {}", 2));
    push(ERROR, format_args!("bad {}", 3));
    assert_eq!(lines(), vec![(INFO, "shown 2".to_string()), (ERROR, "bad 3".to_string())]);
    set_level(TRACE);
    push(TRACE, format_args!("now {}", 4));
    assert_eq!(lines().len(), 3);
    // a long message is cut on a character boundary
    clear();
    push(WARN, format_args!("{}", "é".repeat(LOG_LINE_MAX)));
    let l = lines();
    assert!(l[0].1.len() <= LOG_LINE_MAX && l[0].1.chars().all(|c| c == 'é'), "{}", l[0].1);
    // the ring overwrites the oldest line and counts what it lost
    clear();
    for i in 0..LOG_LINES + 5 {
        push(WARN, format_args!("n{i}"));
    }
    let l = lines();
    assert_eq!(l.len(), LOG_LINES);
    assert_eq!(l[0].1, "n5");
    assert_eq!(counts(), (LOG_LINES, 5));
    assert_eq!(level_by_name("warn"), Some(WARN));
    assert_eq!(level_by_name("nope"), None);
    set_level(INFO);
}

#[test]
fn firmware_events_reach_the_ring_and_dmesg() {
    clear();
    set_level(INFO);
    let ssd = Ssd::new();
    run(&ssd, async {
        let _ = ssd.shell_exec("reset ctrl").await;
        let d = ssd.shell_exec("dmesg").await;
        assert!(d.contains("controller reset") && d.contains("INFO"), "{d}");
        assert!(d.contains("lines kept") && d.contains("recording INFO and above"), "{d}");
        // admin commands log at debug level: invisible at info, visible after `dmesg level debug`
        let _ = ssd.shell_exec("identify ctrl").await;
        assert!(!ssd.shell_exec("dmesg").await.contains("admin opcode"), "debug lines must not appear by default");
        assert!(ssd.shell_exec("dmesg level debug").await.contains("DEBUG and above"));
        assert!(ssd.shell_exec("dmesg level x").await.contains("usage"));
        assert!(ssd.shell_exec("dmesg 3").await.lines().count() <= 4);
        assert!(ssd.shell_exec("dmesg clear").await.contains("cleared"));
        assert!(ssd.shell_exec("dmesg").await.contains("0 lines kept"));
        assert!(ssd.shell_exec("help dmesg").await.contains("text log"));
        assert!(ssd.shell_exec("help trace").await.contains("dmesg"));
        assert!(ssd.shell_exec("dumpstate").await.contains("log:"));
    });
}
