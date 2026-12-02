//! Thermal management: Host Controlled Thermal Management (FID 10h), throttling, and the SMART counters.
//!
//! Run:  cargo test --release --features sim --test thermal_tests


use embassy_time::{Instant, Timer};
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::thermal::*;
use ssd_dma_fw_embassy::{AdminCmd, Op, Ssd, Status, Ticket};

mod common;
use common::run;

fn us() -> u64 {
    Instant::now().as_micros()
}

/// 16 one-block reads submitted at once; elapsed microseconds.
async fn burst(ssd: &Ssd) -> u64 {
    let hb = ssd.host_alloc(4096);
    let t0 = us();
    let t: Vec<Ticket> = (0..16).map(|i| ssd.submit(Op::Read, i, 1, hb).unwrap()).collect();
    for x in t {
        assert_eq!(ssd.wait(x).await.status, Status::Success);
    }
    us() - t0
}

#[test]
fn identify_advertises_host_controlled_thermal_management() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let id = ssd.identify_controller().await.unwrap();
        assert_eq!((id.hctma, id.mntmt, id.mxtmt), (1, MNTMT, MXTMT));
        assert!(ssd.feature_effects().await.unwrap().iter().any(|e| e.0 == FID_HCTM));
    });
}

#[test]
fn setting_and_getting_the_thresholds() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.get_hctm().await, Ok((0, 0)));
        assert!(ssd.set_hctm(330, 340).await.is_success());
        assert_eq!(ssd.get_hctm().await, Ok((330, 340)));
        assert!(ssd.set_hctm(0, 340).await.is_success(), "TMT1 alone off");
        assert!(ssd.set_hctm(330, 0).await.is_success(), "TMT2 alone off");
        assert!(ssd.set_hctm(0, 0).await.is_success());
        // validation
        assert_eq!(ssd.set_hctm(340, 330).await, NvmeStatus::INVALID_FIELD, "TMT1 must be below TMT2");
        assert_eq!(ssd.set_hctm(340, 340).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.set_hctm(MNTMT - 1, 340).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.set_hctm(300, MXTMT + 1).await, NvmeStatus::INVALID_FIELD);
        assert!(ssd.set_hctm(MNTMT, MXTMT).await.is_success());
        let save = AdminCmd::set_features(FID_HCTM, 300 << 16 | 310, true);
        assert!(ssd.admin(save).await.status.is_success(), "saveable (persist_tests)");
        // default selection reads 0
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_HCTM, 1)).await.dw0, 0);
    });
}

#[test]
fn crossing_the_thresholds_is_counted_and_timed() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_hctm(330, 340).await.is_success());
        ssd.nvme_set_temperature(Some(300));
        assert_eq!(ssd.thermal_stats().host_level, 0);
        ssd.nvme_set_temperature(Some(335));
        assert_eq!(ssd.thermal_stats().host_level, 1);
        Timer::after_millis(2500).await;
        ssd.nvme_set_temperature(Some(345));
        let s = ssd.thermal_stats();
        assert_eq!((s.host_level, s.tmt1_count, s.tmt2_count), (2, 1, 1));
        assert!(s.tmt1_ns >= 2_500_000_000 && s.tmt1_ns < 2_600_000_000, "{}", s.tmt1_ns);
        assert_eq!(s.tmt2_ns, 0);
        Timer::after_millis(1500).await;
        ssd.nvme_set_temperature(Some(300));
        let s = ssd.thermal_stats();
        assert_eq!(s.host_level, 0);
        assert!(s.tmt2_ns >= 1_500_000_000 && s.tmt2_ns < 1_600_000_000);
        assert!(s.tmt1_ns >= 4_000_000_000, "level 2 counts as at or above TMT1 too: {}", s.tmt1_ns);
        // a jump from 0 straight to level 2 counts for both
        ssd.nvme_set_temperature(Some(350));
        let s = ssd.thermal_stats();
        assert_eq!((s.tmt1_count, s.tmt2_count), (2, 2));
        // the SMART log carries them (seconds are whole)
        let sm = ssd.smart_log(true).await.unwrap();
        assert_eq!((sm.tmt1_count, sm.tmt2_count), (2, 2));
        assert_eq!((sm.tmt1_secs, sm.tmt2_secs), (4, 1));
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn throttling_slows_commands_by_level() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let base = burst(&ssd).await;
        assert!(ssd.set_hctm(330, 340).await.is_success());
        ssd.nvme_set_temperature(Some(335));
        let light = burst(&ssd).await;
        ssd.nvme_set_temperature(Some(345));
        let heavy = burst(&ssd).await;
        assert!(light >= base + 300, "level 1 adds 25 us to each of 16 fetches: {base} -> {light}");
        assert!(heavy >= base + 1400, "level 2 adds 100 us: {base} -> {heavy}");
        assert!(heavy > light);
        let s = ssd.thermal_stats();
        assert_eq!((s.throttled[1], s.throttled[2]), (16, 16));
        // back to cool: full speed again
        ssd.nvme_set_temperature(Some(300));
        let again = burst(&ssd).await;
        assert!(again < base + 100, "{base} vs {again}");
    });
}

#[test]
fn the_controller_throttles_on_its_own_at_the_warning_and_critical_temperatures() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.nvme_set_temperature(Some(TEMP_WARN_K - 1));
        assert_eq!(ssd.thermal_stats().throttle_level, 0);
        ssd.nvme_set_temperature(Some(TEMP_WARN_K));
        let s = ssd.thermal_stats();
        assert_eq!((s.host_level, s.throttle_level), (0, 1), "no HCTM set: the host level stays 0");
        assert_eq!((s.tmt1_count, s.tmt2_count), (0, 0), "autonomous throttling is not a HCTM transition");
        ssd.nvme_set_temperature(Some(TEMP_CRIT_K));
        assert_eq!(ssd.thermal_stats().throttle_level, 2);
        // the host level can be higher than the controller's own
        ssd.nvme_set_temperature(Some(300));
        assert!(ssd.set_hctm(290, 295).await.is_success());
        assert_eq!(ssd.thermal_stats().throttle_level, 2);
    });
}

#[test]
fn a_controller_reset_clears_the_thresholds() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_hctm(330, 340).await.is_success());
        ssd.ctrl_disable().await.unwrap();
        let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.get_hctm().await, Ok((0, 0)));
    });
}
