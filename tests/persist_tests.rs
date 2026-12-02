//! Persistent features: Set Features with the Save bit without NOR flash, Get Features SEL = saved / capabilities,
//! replay after controller reset and power cycle, replayable dword features (KATO, HCTM, IVC, write atomicity,
//! vendor), what is not saveable.
//!
//! Run:  cargo test --release --features sim --test persist_tests

use std::cell::RefCell;

use ssd_dma_fw_embassy::keepalive::FID_KATO;
use ssd_dma_fw_embassy::msix::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::timestamp::FID_TIMESTAMP;
use ssd_dma_fw_embassy::thermal::FID_HCTM;
use ssd_dma_fw_embassy::{sim, AdminCmd, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

async fn reset(ssd: &Ssd) {
    ssd.ctrl_disable().await.unwrap();
    let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
    ssd.ctrl_enable(8, asq, acq).await.unwrap();
}

fn save(fid: u8, v: u32) -> AdminCmd {
    AdminCmd::set_features(fid, v, true)
}

#[test]
fn saved_structured_features_survive_reset_and_power_cycle_without_nor() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.admin(save(FID_VOLATILE_WC, 0)).await.status.is_success());
        assert!(ssd.admin(save(FID_ASYNC_EVENT_CFG, 0x3)).await.status.is_success());
        assert!(ssd.set_feature(FID_ARBITRATION, 0x77).await.status.is_success()); // current only
        assert_eq!(ssd.get_feature(FID_VOLATILE_WC).await.dw0, 0);
        reset(&ssd).await;
        assert_eq!(ssd.get_feature(FID_VOLATILE_WC).await.dw0, 0, "saved value is what a reset returns to");
        assert_eq!(ssd.get_feature(FID_ASYNC_EVENT_CFG).await.dw0, 3);
        assert_eq!(ssd.get_feature(FID_ARBITRATION).await.dw0, 0, "unsaved value is gone");
        // a later current value is not saved
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, 0).await.status.is_success());
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_ASYNC_EVENT_CFG, 2)).await.dw0, 3);
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_ASYNC_EVENT_CFG, 1)).await.dw0, 0);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.get_feature(FID_VOLATILE_WC).await.dw0, 0);
        assert_eq!(ssd.get_feature(FID_ASYNC_EVENT_CFG).await.dw0, 3, "the saved one, not the unsaved 0");
        assert_eq!(ssd.get_feature(FID_ARBITRATION).await.dw0, 0);
    });
}

#[test]
fn a_second_save_replaces_the_first() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.admin(save(FID_ASYNC_EVENT_CFG, 0x1)).await.status.is_success());
        assert!(ssd.admin(save(FID_ASYNC_EVENT_CFG, 0x5)).await.status.is_success());
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_ASYNC_EVENT_CFG, 2)).await.dw0, 5);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async { assert_eq!(ssd.get_feature(FID_ASYNC_EVENT_CFG).await.dw0, 5) });
}

#[test]
fn saved_kato_is_replayed_and_rounded_value_is_what_is_kept() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let k = AdminCmd { cdw11: 500, ..save(FID_KATO, 0) };
        assert!(ssd.admin(k).await.status.is_success());
        let cur = ssd.get_kato().await.unwrap();
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_KATO, 2)).await.dw0, cur);
        // a current-only change is lost at reset, the saved one comes back
        assert!(ssd.set_kato(2000).await.is_success());
        reset(&ssd).await;
        assert_eq!(ssd.get_kato().await, Ok(cur));
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert!(ssd.get_kato().await.unwrap() > 0);
    });
}

#[test]
fn a_rejected_save_is_not_remembered() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let bad = AdminCmd { cdw11: (NVEC as u32) | (1 << 16), ..save(FID_IRQ_VECTOR_CONFIG, 0) };
        assert_eq!(ssd.admin(bad).await.status, NvmeStatus::INVALID_FIELD);
    });
    assert_eq!(ssd.saved_feature_count(), 0);
}

#[test]
fn saved_hctm_and_write_atomicity_come_back() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.admin(save(FID_HCTM, 330 << 16 | 340)).await.status.is_success());
        assert!(ssd.admin(save(FID_WRITE_ATOMICITY, 1)).await.status.is_success());
        assert_eq!(ssd.get_feature(FID_HCTM).await.dw0, 330 << 16 | 340);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.get_feature(FID_HCTM).await.dw0, 330 << 16 | 340);
        assert_eq!(ssd.get_feature(FID_WRITE_ATOMICITY).await.dw0, 1);
    });
}

#[test]
fn interrupt_vector_configs_are_saved_per_vector() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for (iv, off) in [(1u32, true), (3, true)] {
            let c = AdminCmd { cdw11: iv | ((off as u32) << 16), ..save(FID_IRQ_VECTOR_CONFIG, 0) };
            assert!(ssd.admin(c).await.status.is_success());
        }
        // vector 1 again, now with coalescing on: replaces its own entry only
        let c = AdminCmd { cdw11: 1, ..save(FID_IRQ_VECTOR_CONFIG, 0) };
        assert!(ssd.admin(c).await.status.is_success());
        assert!(ssd.set_irq_vector_config(2, true).await.is_success()); // current only
        reset(&ssd).await;
        assert_eq!(ssd.get_irq_vector_config(1).await, Ok(false));
        assert_eq!(ssd.get_irq_vector_config(3).await, Ok(true), "saved");
        assert_eq!(ssd.get_irq_vector_config(2).await, Ok(false), "not saved");
        let mut g = AdminCmd::get_features(FID_IRQ_VECTOR_CONFIG, 2);
        g.cdw11 = 3;
        assert_eq!(ssd.admin(g).await.dw0, 3 | 1 << 16, "SEL=saved: vector 3, coalescing disabled");
    });
    assert_eq!(ssd.saved_feature_count(), 2);
}

#[test]
fn saved_vendor_feature_runs_its_handler_again_at_reset() {
    let ssd = Ssd::new();
    thread_local! {
        static LOG: RefCell<Vec<u32>> = const { RefCell::new(Vec::new()) };
    }
    ssd.vendor_register_feature(
        0xC8,
        10,
        Some(|_, v| {
            LOG.with(|l| l.borrow_mut().push(v));
            Ok(())
        }),
    )
    .unwrap();
    let seen = || LOG.with(|l| l.borrow().clone());
    run(&ssd, async {
        assert!(ssd.admin(save(0xC8, 42)).await.status.is_success());
        assert_eq!(seen().as_slice(), &[42]);
        assert!(ssd.set_feature(0xC8, 7).await.status.is_success());
        reset(&ssd).await;
        assert_eq!(ssd.get_feature(0xC8).await.dw0, 42);
        assert_eq!(seen().as_slice(), &[42, 7, 42], "the handler saw the replay");
        assert_eq!(ssd.admin(AdminCmd::get_features(0xC8, 1)).await.dw0, 10, "default unchanged");
    });
    // after a power cycle the vendor module has not registered yet: the entry waits, nothing breaks
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.get_feature(0xC8).await.status, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn a_vendor_handler_that_refuses_is_not_saved() {
    let ssd = Ssd::new();
    ssd.vendor_register_feature(0xC9, 0, Some(|_, v| if v > 5 { Err(NvmeStatus::INVALID_FIELD) } else { Ok(()) })).unwrap();
    run(&ssd, async {
        assert_eq!(ssd.admin(save(0xC9, 9)).await.status, NvmeStatus::INVALID_FIELD);
    });
    assert_eq!(ssd.saved_feature_count(), 0);
}

#[test]
fn capabilities_report_what_can_be_saved() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let caps = |fid| ssd.admin(AdminCmd::get_features(fid, 3));
        for fid in [FID_ARBITRATION, FID_VOLATILE_WC, FID_ASYNC_EVENT_CFG, FID_KATO, FID_HCTM] {
            assert_eq!(caps(fid).await.dw0 & 0b101, 0b101, "fid {fid:#x}");
        }
        assert_eq!(caps(FID_NUM_QUEUES).await.dw0 & 1, 0, "not saveable");
        assert_eq!(caps(FID_NUM_QUEUES).await.dw0 & 0b100, 0b100, "changeable");
        assert_eq!(caps(0x7E).await.status, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn what_needs_a_host_buffer_stays_unsaveable() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.admin(save(FID_NUM_QUEUES, 0)).await.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        assert_eq!(ssd.admin(save(FID_TIMESTAMP, 0)).await.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
    });
    assert_eq!(ssd.saved_feature_count(), 0);
}
