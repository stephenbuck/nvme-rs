//! Host Behavior Support (feature `hbs`, FID 16h).
//!
//! Run:  cargo test --release --features sim --test hbs_tests


use nvme_rs::hbs::*;
use nvme_rs::nvme::*;
use nvme_rs::{AdminCmd, Ssd};

mod common;
use common::run;

#[test]
fn default_is_all_zero_and_set_round_trips() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.hbs_read().await, Ok(HostBehavior::default()));
        let h = HostBehavior { acre: 1, etdas: 1, lbafee: 1, hdisns: 1, cdfe: 0x1C };
        assert_eq!(ssd.hbs_set(&h).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.hbs_read().await, Ok(h));
        assert_eq!(ssd.hbs_get(), h);
        assert_eq!(ssd.hbs_sets(), 1);
        // a different combination replaces all fields
        let g = HostBehavior { acre: 0, etdas: 1, lbafee: 0, hdisns: 0, cdfe: 0 };
        assert_eq!(ssd.hbs_set(&g).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.hbs_read().await, Ok(g));
    });
}

#[test]
fn values_outside_the_table_are_refused_and_change_nothing() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let h = HostBehavior { acre: 1, ..Default::default() };
        assert_eq!(ssd.hbs_set(&h).await, NvmeStatus::SUCCESS);
        for (i, v) in [(0usize, 2u8), (1, 2), (2, 9), (3, 2), (4, 0x20)] {
            let mut b = h.to_bytes();
            b[i] = v;
            assert_eq!(ssd.hbs_set_raw(&b).await, NvmeStatus::INVALID_FIELD, "byte {i}");
        }
        let mut b = h.to_bytes();
        b[5] = 1; // CDFE bit 8: reserved
        assert_eq!(ssd.hbs_set_raw(&b).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.hbs_get(), h, "unchanged");
        assert_eq!(ssd.hbs_sets(), 1);
    });
}

#[test]
fn reserved_bytes_are_ignored_on_set_and_zero_on_get() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let mut b = HostBehavior { lbafee: 1, ..Default::default() }.to_bytes();
        b[6] = 0xFF;
        b[100] = 0xAA;
        b[511] = 0x55;
        assert_eq!(ssd.hbs_set_raw(&b).await, NvmeStatus::SUCCESS);
        let buf = ssd.host_alloc(512);
        ssd.host_fill(buf, 512, 0xEE);
        let c = AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_HOST_BEHAVIOR, 0) };
        assert!(ssd.admin(c).await.status.is_success());
        let d = ssd.host_copy_out(buf, 512);
        assert_eq!(d[2], 1);
        assert_eq!((d[3], d[100], d[511]), (0, 0, 0));
    });
}

#[test]
fn needs_a_buffer_and_cannot_be_saved() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.admin(AdminCmd::set_features(FID_HOST_BEHAVIOR, 0, false)).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_HOST_BEHAVIOR, 0)).await.status, NvmeStatus::INVALID_FIELD);
        let buf = ssd.host_alloc(512);
        let sv = AdminCmd { prp1: buf, ..AdminCmd::set_features(FID_HOST_BEHAVIOR, 0, true) };
        assert_eq!(ssd.admin(sv).await.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        // SEL 2 (saved) is not available, SEL 3 says changeable only
        let g2 = AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_HOST_BEHAVIOR, 2) };
        assert_eq!(ssd.admin(g2).await.status, NvmeStatus::INVALID_FIELD);
        let g3 = AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_HOST_BEHAVIOR, 3) };
        assert_eq!(ssd.admin(g3).await.dw0, 0b100);
        // SEL 1 default
        assert_eq!(ssd.hbs_set(&HostBehavior { acre: 1, ..Default::default() }).await, NvmeStatus::SUCCESS);
        let g1 = AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_HOST_BEHAVIOR, 1) };
        assert!(ssd.admin(g1).await.status.is_success());
        assert_eq!(ssd.host_copy_out(buf, 4), [0, 0, 0, 0]);
    });
}

#[test]
fn a_controller_reset_clears_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.hbs_set(&HostBehavior { acre: 1, etdas: 1, lbafee: 1, hdisns: 0, cdfe: 0 }).await, NvmeStatus::SUCCESS);
        ssd.ctrl_disable().await.unwrap();
        let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.hbs_get(), HostBehavior::default());
    });
    // and a power cycle
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.hbs_set(&HostBehavior { acre: 1, ..Default::default() }).await, NvmeStatus::SUCCESS);
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.hbs_get(), HostBehavior::default());
}

#[test]
fn the_feature_is_in_the_effects_log() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = ssd.get_log_page(LID_FEATURE_EFFECTS, 4096, false).await.unwrap();
        assert_ne!(u32::from_le_bytes(b[0x16 * 4..0x16 * 4 + 4].try_into().unwrap()) & FE_FSUPP, 0);
    });
}
