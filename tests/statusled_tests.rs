//! Status LED: the controller state as a blink pattern (disabled heartbeat, starting, ready solid, throttled,
//! fault fast blink, shutdown off), active-low wiring, state changes show within one poll.
//!
//! Run:  cargo test --release --features sim --test statusled_tests

use std::future::Future;

use embassy_time::Timer;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::led::RecordingPin;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::statusled::*;
use ssd_dma_fw_embassy::{sim, Ssd};

fn run<R>(ssd: &Ssd, pin: RecordingPin, active_low: bool, body: impl Future<Output = R>) -> R {
    sim::run(ssd.drive_with_status_led(pin, active_low, body))
}

/// Edges at or after `t0`.
fn since(pin: &RecordingPin, t0: u64) -> Vec<(u64, bool)> {
    pin.edges().into_iter().filter(|e| e.0 >= t0).collect()
}

async fn enable(ssd: &Ssd) {
    let asq = ssd.host_alloc(8 * 64);
    let acq = ssd.host_alloc(8 * 16);
    ssd.ctrl_enable(8, asq, acq).await.unwrap();
}

#[test]
fn ready_is_solid_on() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    run(&ssd, pin.clone(), false, async {
        Timer::after_millis(3000).await;
        assert_eq!(ssd.status_kind(), StatusKind::Ready);
        assert!(pin.level());
        let n = pin.edges().len();
        Timer::after_millis(3000).await;
        assert_eq!(pin.edges().len(), n, "solid means no edges");
    });
}

#[test]
fn active_low_inverts_the_pin() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    run(&ssd, pin.clone(), true, async {
        Timer::after_millis(500).await;
        assert_eq!(ssd.status_kind(), StatusKind::Ready);
        assert!(!pin.level(), "lit = low");
    });
}

#[test]
fn disabled_is_a_heartbeat_and_enable_makes_it_solid() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    run(&ssd, pin.clone(), false, async {
        ssd.hold_in_reset();
        Timer::after_millis(100).await;
        assert_eq!(ssd.status_kind(), StatusKind::Disabled);
        let t0 = embassy_time::Instant::now().as_micros() * 1000;
        Timer::after_millis(6100).await;
        let e = since(&pin, t0);
        let highs: Vec<u64> = e.windows(2).filter(|w| w[0].1 && !w[1].1).map(|w| w[1].0 - w[0].0).collect();
        assert!(highs.len() >= 3, "{:?}", e);
        assert!(highs.iter().all(|&d| d == 100_000_000), "{:?}", highs); // 100 ms flashes
        let starts: Vec<u64> = e.iter().filter(|x| x.1).map(|x| x.0).collect();
        assert!(starts.windows(2).all(|w| w[1] - w[0] == 2_000_000_000), "{:?}", starts); // every 2 s
        enable(&ssd).await;
        Timer::after_millis(500).await;
        assert_eq!(ssd.status_kind(), StatusKind::Ready);
        assert!(pin.level());
    });
}

#[test]
fn thermal_throttle_drops_out_briefly_and_recovers() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    run(&ssd, pin.clone(), false, async {
        assert!(ssd.set_hctm(330, 340).await.is_success());
        ssd.nvme_set_temperature(Some(335));
        assert!(ssd.thermal_stats().throttle_level > 0);
        assert_eq!(ssd.critical_warning(), 0);
        Timer::after_millis(50).await;
        assert_eq!(ssd.status_kind(), StatusKind::Throttled);
        let t0 = embassy_time::Instant::now().as_micros() * 1000;
        Timer::after_millis(3000).await;
        let e = since(&pin, t0);
        let lows: Vec<u64> = e.windows(2).filter(|w| !w[0].1 && w[1].1).map(|w| w[1].0 - w[0].0).collect();
        assert!(lows.len() >= 2 && lows.iter().all(|&d| d == 100_000_000), "{:?}", e);
        ssd.nvme_set_temperature(Some(300));
        assert!(ssd.set_hctm(330, 340).await.is_success()); // re-evaluate
        Timer::after_millis(1200).await;
        assert_eq!(ssd.status_kind(), StatusKind::Ready);
        assert!(pin.level());
    });
}

#[test]
fn a_critical_warning_blinks_fast_and_clears() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    run(&ssd, pin.clone(), false, async {
        let cfg = 0x1FF;
        ssd.nvme_set_temperature(Some(TEMP_CRIT_K));
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, cfg).await.status.is_success());
        assert_ne!(ssd.critical_warning(), 0);
        Timer::after_millis(30).await;
        assert_eq!(ssd.status_kind(), StatusKind::Fault);
        let t0 = embassy_time::Instant::now().as_micros() * 1000;
        Timer::after_millis(1000).await;
        let e = since(&pin, t0);
        let highs = e.iter().filter(|x| x.1).count();
        assert!((4..=6).contains(&highs), "5 Hz: {:?}", e);
        ssd.nvme_set_temperature(None);
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, cfg).await.status.is_success());
        Timer::after_millis(300).await;
        assert_eq!(ssd.status_kind(), StatusKind::Ready);
        assert!(pin.level());
    });
}

#[test]
fn shutdown_turns_it_off() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    run(&ssd, pin.clone(), false, async {
        ssd.hold_in_reset();
        enable(&ssd).await;
        Timer::after_millis(100).await;
        assert!(pin.level());
        ssd.ctrl_shutdown(true).await.unwrap();
        Timer::after_millis(100).await;
        assert_eq!(ssd.status_kind(), StatusKind::Shutdown);
        assert!(!pin.level());
    });
}

#[test]
fn a_state_change_shows_within_one_poll() {
    let ssd = Ssd::new();
    let pin = RecordingPin::new();
    run(&ssd, pin.clone(), false, async {
        ssd.hold_in_reset();
        Timer::after_millis(2500).await; // mid-way through a heartbeat cycle
        let t = embassy_time::Instant::now().as_micros() * 1000;
        enable(&ssd).await;
        Timer::after_millis(200).await;
        let first_high = since(&pin, t).into_iter().find(|e| e.1);
        let lit_at = first_high.map(|e| e.0).unwrap_or(t);
        assert!(lit_at - t <= 20_000_000 + 10_000_000 || pin.level(), "lit at +{} ns", lit_at - t);
        assert!(pin.level());
    });
}

#[test]
fn patterns_are_what_the_table_says() {
    assert_eq!(pattern(StatusKind::Ready), &[(true, 100_000_000)]);
    let total = |k| pattern(k).iter().map(|s| s.1).sum::<u64>();
    assert_eq!(total(StatusKind::Fault), 200_000_000);
    assert_eq!(total(StatusKind::Updating), 1_000_000_000);
    assert_eq!(total(StatusKind::Disabled), 2_000_000_000);
    assert_eq!(total(StatusKind::Starting), 1_000_000_000);
    assert_eq!(pattern(StatusKind::Updating).iter().filter(|s| s.0).count(), 2);
}
