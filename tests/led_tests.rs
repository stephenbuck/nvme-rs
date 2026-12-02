//! Activity LED: idle off, one blink per lone command, steady blinking under load,
//! active-low wiring, admin commands count, pulses are never cut short.
//!
//! Run:  cargo test --release --features sim --test led_tests

use std::future::Future;

use embassy_time::Timer;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::led::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{sim, AdminCmd, Ssd, Status};

fn run<R>(ssd: &Ssd, pin: RecordingPin, active_low: bool, body: impl Future<Output = R>) -> R {
    sim::run(ssd.drive_with_led(pin, active_low, body))
}

fn highs(pin: &RecordingPin) -> Vec<(u64, u64)> {
    // (start, duration) of every high pulse
    let e = pin.edges();
    e.windows(2).filter(|w| w[0].1 && !w[1].1).map(|w| (w[0].0, w[1].0 - w[0].0)).collect()
}

#[test]
fn idle_is_off_and_one_command_is_one_blink() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, pin.clone(), false, async {
        Timer::after_millis(200).await;
        assert!(pin.edges().iter().all(|e| !e.1), "LED lit with no activity");
        assert!(!pin.level());
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        Timer::after_millis(300).await;
    });
    let h = highs(&pin);
    assert_eq!(h.len(), 1, "{:?}", pin.edges());
    assert_eq!(h[0].1, LED_ON_NS); // exactly the on time
    assert!(h[0].0 >= 200_000_000 && h[0].0 < 201_000_000); // lights within a millisecond of the command
    assert_eq!(ssd.led.pulses(), 1);
    assert!(!pin.level());
}

#[test]
fn steady_blink_under_load_then_off() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    let busy_ms = run(&ssd, pin.clone(), false, async {
        let t0 = embassy_time::Instant::now();
        // a few hundred ms of continuous reads
        let mut n = 0u64;
        while embassy_time::Instant::now().as_micros() - t0.as_micros() < 600_000 {
            assert_eq!(ssd.read(n % 64, 1, hb).await, Status::Success);
            n += 1;
        }
        Timer::after_millis(300).await;
        600u64
    });
    let h = highs(&pin);
    // 600 ms of traffic at one blink per 60 ms, plus the one that follows the last kick
    assert!((9..=12).contains(&h.len()), "{} blinks", h.len());
    for w in h.windows(2) {
        assert!(w[1].0 - w[0].0 >= LED_ON_NS + LED_OFF_NS, "blinks too close: {w:?}");
        assert_eq!(w[0].1, LED_ON_NS);
    }
    assert!(h.last().unwrap().0 < (busy_ms + 100) * 1_000_000, "still blinking long after the traffic stopped");
    assert!(!pin.level());
}

#[test]
fn active_low_wiring() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, pin.clone(), true, async {
        Timer::after_millis(10).await;
        assert!(pin.level(), "idle active-low LED must have the pin high (off)");
        assert_eq!(ssd.read(0, 1, hb).await, Status::Success);
        Timer::after_millis(10).await;
        assert!(!pin.level(), "lit: pin low");
        Timer::after_millis(100).await;
        assert!(pin.level());
    });
    let e = pin.edges();
    assert_eq!(e.iter().map(|x| x.1).collect::<Vec<_>>(), vec![true, false, true]); // off, on, off
}

#[test]
fn admin_commands_blink_too() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    let buf = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, pin.clone(), false, async {
        Timer::after_millis(50).await;
        let c = ssd.admin(AdminCmd::identify(CNS_CONTROLLER, 0, buf)).await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        Timer::after_millis(200).await;
    });
    assert_eq!(highs(&pin).len(), 1);
}
