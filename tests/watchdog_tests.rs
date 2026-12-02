//! Hardware watchdog supervision: fed while the firmware is making progress, starved when a command is stuck,
//! gated by supervised-service heartbeats.
//!
//! Run:  cargo test --release --features sim --test watchdog_tests

use std::future::Future;
use std::vec::Vec;

use embassy_futures::select::{select, Either};
use embassy_time::Timer;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::supervisor::*;
use ssd_dma_fw_embassy::time::now_ns;
use ssd_dma_fw_embassy::watchdog::*;
use ssd_dma_fw_embassy::{sim, AdminCmd, Ssd};

const MS: u64 = 1_000_000;

/// Run `body` with the feeder task on `wd` alongside.
fn run<R>(ssd: &Ssd, wd: &SimWatchdog, body: impl Future<Output = R>) -> R {
    let wd = wd.clone();
    sim::run(ssd.drive(async {
        match select(ssd.watchdog_task(wd), body).await {
            Either::First(never) => match never {},
            Either::Second(v) => v,
        }
    }))
}

#[test]
fn an_idle_controller_keeps_the_watchdog_fed() {
    let ssd = Ssd::new();
    let wd = SimWatchdog::new(1000 * MS);
    run(&ssd, &wd, async {
        Timer::after_millis(5000).await;
    });
    assert_eq!(wd.expired_at(), None);
    let s = ssd.watchdog_stats();
    assert!(s.feeds >= 49 && s.withheld == 0, "{s:?}");
    assert_eq!(s.busy, 0);
    assert_eq!(wd.feeds(), s.feeds + 1, "one feed at start");
}

#[test]
fn normal_traffic_is_not_a_fault() {
    let ssd = Ssd::new();
    let wd = SimWatchdog::new(500 * MS);
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, &wd, async {
        ssd.host_fill(hb, 16 * PAGE_SIZE, 0x5A);
        for i in 0..200u64 {
            ssd.write(i * 16, 16, hb).await;
            let _ = ssd.admin(AdminCmd::identify(1, 0, hb)).await;
        }
        Timer::after_millis(300).await;
    });
    assert_eq!(wd.expired_at(), None);
    assert_eq!(ssd.watchdog_stats().withheld, 0);
    assert_eq!(ssd.watchdog_stats().busy, 0, "every guard was released");
}

#[test]
fn a_stuck_command_stops_the_feeding_and_the_chip_resets() {
    let ssd = Ssd::new();
    ssd.watchdog_set_limit(1000 * MS);
    let wd = SimWatchdog::new(500 * MS);
    run(&ssd, &wd, async {
        Timer::after_millis(300).await;
        let t0 = now_ns();
        let g = ssd.watchdog_busy(3); // a worker context that never finishes
        Timer::after_millis(3000).await;
        let s = ssd.watchdog_stats();
        assert_eq!(s.stuck, Some(3));
        assert!(s.withheld >= 15, "{s:?}");
        let at = wd.expired_at().expect("watchdog ran out");
        // the feeder withholds only after the limit: last feed ~ t0 + limit + one period, expiry 500 ms later
        assert!(at >= t0 + 1000 * MS && at <= t0 + 1000 * MS + 700 * MS, "{} vs {}", at, t0);
        drop(g);
        Timer::after_millis(300).await;
        assert_eq!(ssd.watchdog_stats().stuck, None, "feeding resumes once it is no longer stuck");
    });
    assert!(wd.expired_at().is_some(), "an expiry is sticky");
}

#[test]
fn a_dropped_guard_leaves_nothing_behind() {
    let ssd = Ssd::new();
    drop(ssd.watchdog_busy(0));
    assert_eq!(ssd.watchdog_stats().busy, 0);
    let g1 = ssd.watchdog_busy(WD_ADMIN);
    let g2 = ssd.watchdog_busy(1);
    assert_eq!(ssd.watchdog_stats().busy, 2);
    drop(g1);
    drop(g2);
    assert_eq!(ssd.watchdog_stats().busy, 0);
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn the_worker_path_is_covered() {
    // with a limit shorter than any command, a command in progress at a check is "stuck": proves the guard is placed
    let ssd = Ssd::new();
    ssd.watchdog_set_limit(1);
    let wd = SimWatchdog::new(10_000 * MS);
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    let mut seen = None;
    run(&ssd, &wd, async {
        ssd.host_fill(hb, 16 * PAGE_SIZE, 1);
        let end = now_ns() + 1000 * MS;
        let mut i = 0u64;
        while now_ns() < end {
            ssd.write((i * 16) % 4096, 16, hb).await;
            i += 1;
            if let Some(s) = ssd.watchdog_stats().stuck {
                seen = Some(s);
            }
        }
    });
    assert!(ssd.watchdog_stats().withheld > 0);
    assert!(seen.is_some_and(|s| s < SSD_NUM_CTX), "{seen:?}");
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn the_admin_path_is_covered() {
    let ssd = Ssd::new();
    ssd.watchdog_set_limit(1);
    let wd = SimWatchdog::new(10_000 * MS);
    let hb = ssd.host_alloc(PAGE_SIZE);
    let mut seen = None;
    run(&ssd, &wd, async {
        let end = now_ns() + 1000 * MS;
        while now_ns() < end {
            let _ = ssd.admin(AdminCmd::identify(1, 0, hb)).await;
            if let Some(s) = ssd.watchdog_stats().stuck {
                seen = Some(s);
            }
        }
    });
    assert!(ssd.watchdog_stats().withheld > 0);
    assert_eq!(seen, Some(WD_ADMIN));
}

#[test]
fn a_gate_that_is_closed_withholds_the_feed() {
    let ssd = Ssd::new();
    let wd = SimWatchdog::new(300 * MS);
    let open = std::cell::Cell::new(true);
    sim::run(ssd.drive(async {
        let w = wd.clone();
        match select(ssd.watchdog_task_gated(w, || open.get()), async {
            Timer::after_millis(1000).await;
            assert_eq!(wd.expired_at(), None);
            open.set(false);
            Timer::after_millis(1000).await;
        })
        .await
        {
            Either::First(n) => match n {},
            Either::Second(()) => {}
        }
    }));
    assert!(wd.expired_at().is_some());
    assert!(ssd.watchdog_stats().withheld > 5);
}

// One supervisor graph per test binary (its state is static): the liveness test below is the only one that uses it.
async fn beating_worker(node: &'static TaskNode) {
    let _ = node
        .run_cancellable_acked(async {
            loop {
                node.beat();
                Timer::after_millis(50).await;
            }
        })
        .await;
}

async fn silent_worker(node: &'static TaskNode) {
    let _ = node.run_cancellable_acked(Timer::after_millis(1_000_000)).await;
}

fn graph_fresh() -> bool {
    GRAPH.all_fresh()
}

supervisor_graph! {
    node WORKER = Terminate, task: beating_worker, beat_timeout: 200;
    node LAZY = Terminate, task: silent_worker, beat_timeout: 200;
    node FREE = Terminate, task: silent_worker;
    node FEEDER = Terminate, task: watchdog_worker(graph_fresh),
        resources: [SSD: local shared &'static Ssd, WD: local SimWatchdog];
}

#[test]
fn a_service_that_stops_beating_closes_the_watchdog_gate() {
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    let wd = SimWatchdog::new(400 * MS);
    sim::run(ssd.drive(async {
        // SAFETY: filled on this thread, which runs the executor every node runs on (`sim::run`).
        unsafe {
            SSD.provide(ssd);
            WD.provide(wd.clone());
        }
        let sup = Supervisor::new(&GRAPH);
        sup.start(&sim::spawner()).await.expect("start");
        assert!(GRAPH.all_fresh(), "just started");
        Timer::after_millis(150).await;
        assert_eq!(wd.expired_at(), None, "fed while every policed node beats");
        Timer::after_millis(350).await;
        let stale: Vec<&str> = GRAPH.stale_nodes().map(|n| n.name()).collect();
        assert_eq!(stale, ["lazy"], "only the policed node that never beats; FREE has no beat_timeout");
        assert!(!GRAPH.all_fresh());
        // the feeder withholds the feed from then on: the hardware timeout (400 ms) runs out
        Timer::after_millis(1000).await;
        assert!(wd.expired_at().is_some(), "the gate stopped the feeding");
        assert!(ssd.watchdog_stats().withheld > 0);
        sup.teardown().await.expect("teardown");
    }));
}

#[test]
fn a_reset_reported_by_the_board_is_counted() {
    let ssd = Ssd::new();
    assert_eq!(ssd.watchdog_stats().resets, 0);
    ssd.note_watchdog_reset();
    assert_eq!(ssd.watchdog_stats().resets, 1);
}
