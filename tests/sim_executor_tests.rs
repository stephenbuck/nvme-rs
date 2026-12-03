//! `sim::run` drives a raw embassy executor next to the root future: tasks spawned through `sim::spawner()` run on the same
//! virtual clock.
//!
//! Run:  cargo test --release --features sim --test sim_executor_tests

use std::cell::Cell;
use std::sync::atomic::{AtomicU64, Ordering};

use embassy_time::{Duration, Instant, Timer};
use nvme_rs::{sim, Ssd};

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

/// On the paced clock (`run_realtime`) an idle wait that sees input ends the sleep early: the clock moves on by the real time waited,
/// not to the next alarm, and the task the input woke runs long before that alarm.  A wait that times out moves the clock as a
/// sleep does.  (The TCP bridge waits on its sockets this way: `sim::set_idle_wait`.)
#[test]
fn an_idle_wait_that_sees_input_ends_the_paced_sleep_early() {
    use embassy_futures::select::{select, Either};
    use embassy_sync::blocking_mutex::raw::NoopRawMutex;
    use embassy_sync::signal::Signal;
    use std::rc::Rc;
    let input = Rc::new(Signal::<NoopRawMutex, ()>::new());
    let calls = Rc::new(Cell::new(0u32));
    let (i2, c2) = (input.clone(), calls.clone());
    let before = sim::set_idle_wait(Some(Box::new(move |us| {
        c2.set(c2.get() + 1);
        if c2.get() == 3 {
            i2.signal(()); // input on the third wait, at once
            return true;
        }
        std::thread::sleep(std::time::Duration::from_micros(us));
        false
    })));
    let woke_at = sim::run_realtime(async {
        let t0 = Instant::now();
        match select(Timer::after_millis(50), input.wait()).await {
            Either::Second(()) => t0.elapsed().as_micros(),
            Either::First(()) => panic!("the input was not seen before the 50 ms timer"),
        }
    });
    assert!(sim::set_idle_wait(before).is_some(), "the test's wait was still installed");
    // two waits that time out (2 ms each, the cap on one wait), then the early one: the clock is not moved to the 50 ms alarm
    assert!((4_000..4_500).contains(&woke_at), "woke at {woke_at} us");
    assert_eq!(calls.get(), 3);
}
