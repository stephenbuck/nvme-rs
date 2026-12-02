//! Timestamp feature (FID 0Eh).
//!
//! Run:  cargo test --release --features sim --test timestamp_tests


use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::timestamp::FID_TIMESTAMP;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

#[test]
fn counts_from_zero_until_the_host_sets_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        embassy_time::Timer::after_millis(40).await;
        let t = ssd.get_timestamp().await.unwrap();
        assert!(!t.host_set && !t.synch);
        assert!((40..=42).contains(&t.ms), "{}", t.ms);
    });
}

#[test]
fn set_then_get_keeps_counting() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let base = 1_700_000_000_000u64; // a 2023 wall clock in ms
        assert!(ssd.set_timestamp(base).await.is_success());
        let t = ssd.get_timestamp().await.unwrap();
        assert!(t.host_set && !t.synch);
        assert!((base..=base + 2).contains(&t.ms), "{}", t.ms - base);
        embassy_time::Timer::after_millis(250).await;
        let t = ssd.get_timestamp().await.unwrap();
        assert!((base + 250..=base + 253).contains(&t.ms), "{}", t.ms - base);
        assert!((ssd.timestamp_now() as i64 - t.ms as i64).abs() <= 2);
        // a second Set replaces the first
        assert!(ssd.set_timestamp(5).await.is_success());
        assert!(ssd.get_timestamp().await.unwrap().ms <= 7);
    });
}

#[test]
fn timestamp_is_48_bits_and_wraps() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let top = (1u64 << 48) - 10;
        assert!(ssd.set_timestamp(top).await.is_success());
        embassy_time::Timer::after_millis(50).await;
        let t = ssd.get_timestamp().await.unwrap();
        assert!((38..=42).contains(&t.ms), "{}", t.ms);
        assert!(ssd.timestamp_now() < (1 << 48), "the firmware's own view wraps too");
        // bits above 47 are ignored (only 6 bytes are read)
        assert!(ssd.set_timestamp(0xFFFF_0000_0000_0000 | 1000).await.is_success());
        let t = ssd.get_timestamp().await.unwrap();
        assert!((1000..=1003).contains(&t.ms), "{}", t.ms);
    });
}

#[test]
fn not_saveable_and_selects() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let buf = ssd.admin_host_buf();
        ssd.host_fill(buf, 8, 0);
        let save = AdminCmd { prp1: buf, ..AdminCmd::set_features(FID_TIMESTAMP, 0, true) };
        assert_eq!(ssd.admin(save).await.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        assert!(ssd.set_timestamp(777_000).await.is_success());
        // default (SEL 1): 0, not host set; saved / capabilities (SEL 2, 3) are not supported
        let c = ssd.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_TIMESTAMP, 1) }).await;
        assert!(c.status.is_success());
        assert_eq!(ssd.host_copy_out(buf, 8), vec![0u8; 8]);
        for sel in [2, 3] {
            let c = ssd.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_TIMESTAMP, sel) }).await;
            assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "SEL {sel}");
        }
        // the attributes byte is TSORG = 1 << 1 for a host set value, wire format little endian
        let c = ssd.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_TIMESTAMP, 0) }).await;
        assert!(c.status.is_success());
        let d = ssd.host_copy_out(buf, 8);
        assert_eq!(d[6], 0b010);
        assert_eq!(d[7], 0);
        let ms = d[..6].iter().enumerate().fold(0u64, |a, (i, b)| a | (*b as u64) << (8 * i));
        assert!((777_000..=777_003).contains(&ms));
    });
}

#[test]
fn bad_data_buffer_leaves_the_timestamp_alone() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_timestamp(9_000).await.is_success());
        let bad = AdminCmd { prp1: 0, ..AdminCmd::set_features(FID_TIMESTAMP, 0, false) };
        assert!(!ssd.admin(bad).await.status.is_success());
        let bad = AdminCmd { prp1: 0, ..AdminCmd::get_features(FID_TIMESTAMP, 0) };
        assert!(!ssd.admin(bad).await.status.is_success());
        let t = ssd.get_timestamp().await.unwrap();
        assert!(t.host_set && (9_000..=9_003).contains(&t.ms));
    });
}

#[test]
fn advertised_and_present_in_every_revision() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let id = ssd.identify_controller().await.unwrap();
            assert_ne!(id.oncs & (1 << 6), 0, "{v:?}: ONCS Timestamp");
            assert!(ssd.set_timestamp(42).await.is_success(), "{v:?}");
            assert!(ssd.get_timestamp().await.unwrap().host_set);
            if v >= NvmeVersion::V2_0 {
                assert!(ssd.feature_effects().await.unwrap().iter().any(|e| e.0 == FID_TIMESTAMP));
            }
        });
    }
}

#[test]
fn power_cycle_starts_the_counter_again() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_timestamp(1_000_000_000).await.is_success());
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        embassy_time::Timer::after_millis(10).await;
        let t = ssd.get_timestamp().await.unwrap();
        assert!(!t.host_set);
        assert!(t.ms < 1_000_000, "{}", t.ms);
    });
}
