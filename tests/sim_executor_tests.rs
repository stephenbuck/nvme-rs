//! `sim::run` drives a raw embassy executor next to the root future: tasks spawned through `sim::spawner()` run on the same
//! virtual clock.
//!
//! Run:  cargo test --release --features sim --test sim_executor_tests

use std::cell::Cell;
use std::sync::atomic::{AtomicU64, Ordering};

use embassy_time::{Duration, Instant, Timer};
use ssd_dma_fw_embassy::{sim, Ssd};

static TICKS: AtomicU64 = AtomicU64::new(0);
static LAST_US: AtomicU64 = AtomicU64::new(0);

#[embassy_executor::task]
async fn ticker(n: u64) {
    for _ in 0..n {
        Timer::after(Duration::from_millis(10)).await;
        TICKS.fetch_add(1, Ordering::SeqCst);
        LAST_US.store(Instant::now().as_micros(), Ordering::SeqCst);
    }
}

#[test]
fn executor_tasks_run_on_the_virtual_clock_next_to_the_drive() {
    let ssd = Ssd::new();
    let seen = Cell::new(0u64);
    let t0 = sim::run(async { Instant::now().as_micros() });
    sim::run(ssd.drive(async {
        let start = Instant::now();
        sim::spawner().spawn(ticker(5).unwrap());
        // the root future waits on the same clock; the ticker's five 10 ms sleeps finish inside this 100 ms
        Timer::after(Duration::from_millis(100)).await;
        seen.set(TICKS.load(Ordering::SeqCst));
        assert!(Instant::now() - start >= Duration::from_millis(100));
    }));
    assert_eq!(seen.get(), 5, "the executor task ran to completion while the root future slept");
    let last = LAST_US.load(Ordering::SeqCst);
    assert!(last >= t0 + 50_000, "its timers fired on the virtual clock: {last} us");
}

#[test]
#[should_panic(expected = "outside sim::run")]
fn spawner_outside_run_panics() {
    let _ = sim::spawner();
}
