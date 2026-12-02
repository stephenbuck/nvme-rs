//! The miscellaneous Set / Get Features (one module each in src/features/, dispatched in src/controller/admin.rs): one test per feature identifier, plus the shared rules (no feature is
//! saveable, select 3 reports capabilities, a controller reset restores the defaults).
//!
//! Run:  cargo test --release --features sim --test featmisc_tests

use ssd_dma_fw_embassy::admin::{is_misc_fid, MISC_FIDS};
use ssd_dma_fw_embassy::eg_event::*;
use ssd_dma_fw_embassy::iocs_profile::*;
use ssd_dma_fw_embassy::lba_status_attrs::*;
use ssd_dma_fw_embassy::nops::*;
use ssd_dma_fw_embassy::ns_label::*;
use ssd_dma_fw_embassy::performance::*;
use ssd_dma_fw_embassy::plm::*;
use ssd_dma_fw_embassy::power_loss::*;
use ssd_dma_fw_embassy::sanitize_config::*;
use ssd_dma_fw_embassy::spinup::*;
use ssd_dma_fw_embassy::nvme::CW_SPARE;
use ssd_dma_fw_embassy::{sim, AdminCmd, NvmeStatus, Ssd};

const SET: u32 = 1; // NVM set 1, endurance group 1

fn run(body: impl AsyncFnOnce(&Ssd)) {
    let ssd = Ssd::new();
    sim::run(ssd.drive(body(&ssd)));
}

async fn get(ssd: &Ssd, fid: u8, cdw11: u32) -> u32 {
    ssd.get_misc_feature(fid, cdw11).await.unwrap_or_else(|s| panic!("get {fid:#x}: {s}"))
}

#[test]
fn nop_power_state_config_11h() {
    run(async |ssd| {
        assert_eq!(get(ssd, FID_NOP_POWER_STATE, 0).await, 0);
        assert_eq!(ssd.set_misc_feature(FID_NOP_POWER_STATE, 1, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_NOP_POWER_STATE, 0).await, 1);
        assert_eq!(ssd.set_misc_feature(FID_NOP_POWER_STATE, 2, 0).await, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn predictable_latency_config_13h_and_window_14h() {
    run(async |ssd| {
        // the window cannot be chosen before the mode is on
        assert_eq!(ssd.set_misc_feature(FID_PLM_WINDOW, SET, WINDOW_DETERMINISTIC as u32).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.set_misc_feature(FID_PLM_CONFIG, 2, 1).await, NvmeStatus::INVALID_FIELD, "NVM set 2 does not exist");
        assert_eq!(ssd.set_misc_feature(FID_PLM_CONFIG, SET, 1).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_PLM_CONFIG, SET).await, 1);
        assert_eq!(get(ssd, FID_PLM_WINDOW, SET).await, WINDOW_NON_DETERMINISTIC as u32, "the mode starts non-deterministic");
        assert_eq!(ssd.set_misc_feature(FID_PLM_WINDOW, SET, WINDOW_DETERMINISTIC as u32).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_PLM_WINDOW, SET).await, WINDOW_DETERMINISTIC as u32);
        assert_eq!(ssd.set_misc_feature(FID_PLM_WINDOW, SET, 3).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.get_misc_feature(FID_PLM_WINDOW, 2).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.set_misc_feature(FID_PLM_CONFIG, SET, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_PLM_WINDOW, SET).await, WINDOW_NONE as u32, "no window with the mode off");
    });
}

#[test]
fn lba_status_information_attributes_15h() {
    run(async |ssd| {
        assert_eq!(ssd.set_misc_feature(FID_LBA_STATUS_ATTRS, 0x0002_0005, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_LBA_STATUS_ATTRS, 0).await, 0x0002_0005);
    });
}

#[test]
fn sanitize_config_17h() {
    run(async |ssd| {
        assert_eq!(ssd.set_misc_feature(FID_SANITIZE_CONFIG, 1, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_SANITIZE_CONFIG, 0).await, 1);
        assert_eq!(ssd.set_misc_feature(FID_SANITIZE_CONFIG, 2, 0).await, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn endurance_group_event_config_18h() {
    run(async |ssd| {
        let v = SET | (CW_SPARE as u32) << 16;
        assert_eq!(ssd.set_misc_feature(FID_EG_EVENT_CONFIG, v, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_EG_EVENT_CONFIG, SET).await, (CW_SPARE as u32) << 16);
        assert_eq!(ssd.set_misc_feature(FID_EG_EVENT_CONFIG, 2 | (CW_SPARE as u32) << 16, 0).await, NvmeStatus::INVALID_FIELD, "group 2");
        assert_eq!(ssd.set_misc_feature(FID_EG_EVENT_CONFIG, SET | 0x80 << 16, 0).await, NvmeStatus::INVALID_FIELD, "not a warning an event can follow");
        assert_eq!(ssd.get_misc_feature(FID_EG_EVENT_CONFIG, 2).await, Err(NvmeStatus::INVALID_FIELD));
    });
}

#[test]
fn io_command_set_profile_19h() {
    run(async |ssd| {
        assert_eq!(ssd.set_misc_feature(FID_IOCS_PROFILE, 0, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_IOCS_PROFILE, 0).await, 0);
        assert_eq!(ssd.set_misc_feature(FID_IOCS_PROFILE, 511, 0).await, NvmeStatus::INVALID_FIELD, "a combination this build does not have");
        assert_eq!(ssd.set_misc_feature(FID_IOCS_PROFILE, 1 << 9, 0).await, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn spinup_control_1ah() {
    run(async |ssd| {
        assert_eq!(ssd.set_misc_feature(FID_SPINUP_CONTROL, 1, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_SPINUP_CONTROL, 0).await, 1);
        assert_eq!(ssd.set_misc_feature(FID_SPINUP_CONTROL, 2, 0).await, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn power_loss_signaling() {
    run(async |ssd| {
        assert!(!ssd.signal_power_loss().await, "off: the signal is ignored");
        assert_eq!(ssd.set_misc_feature(FID_POWER_LOSS_SIGNALING, PLS_ON as u32, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(get(ssd, FID_POWER_LOSS_SIGNALING, 0).await, PLS_ON as u32);
        assert!(ssd.signal_power_loss().await, "on: the write cache is drained");
        assert_eq!(ssd.set_misc_feature(FID_POWER_LOSS_SIGNALING, 2, 0).await, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn namespace_admin_label_1fh() {
    run(async |ssd| {
        assert_eq!(ssd.get_namespace_label(1).await.unwrap(), "");
        assert_eq!(ssd.set_namespace_label(1, "boot volume").await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.get_namespace_label(1).await.unwrap(), "boot volume");
        assert_eq!(ssd.set_namespace_label(0, "x").await, NvmeStatus::INVALID_FIELD, "a label belongs to one namespace");
    });
}

#[test]
fn performance_characteristics_read_only() {
    run(async |ssd| {
        let p = ssd.get_performance_characteristics().await.unwrap();
        let mut want = [0u8; PERFORMANCE_LEN];
        write_performance(&mut want);
        assert_eq!(p, want);
        assert_eq!(u32::from_le_bytes(p[..4].try_into().unwrap()), 1, "structure version");
        assert_eq!(ssd.set_misc_feature(FID_PERFORMANCE, 0, 0).await, NvmeStatus::INVALID_FIELD, "read only");
        assert_eq!(ssd.get_misc_feature(FID_PERFORMANCE, 1).await, Err(NvmeStatus::INVALID_FIELD), "attribute type 0 only");
    });
}

#[test]
fn none_is_saveable_and_select_3_reports_capabilities() {
    run(async |ssd| {
        for fid in MISC_FIDS {
            assert!(is_misc_fid(fid));
            let s = ssd.admin(AdminCmd::set_features(fid, 0, true)).await.status;
            assert_eq!(s, NvmeStatus::FEATURE_NOT_SAVEABLE, "fid {fid:#x}");
            let c = ssd.admin(AdminCmd::get_features(fid, 3)).await;
            assert!(c.status.is_success(), "fid {fid:#x}: {}", c.status);
            let want = match fid {
                FID_NS_ADMIN_LABEL => 0b110,
                FID_PERFORMANCE => 0,
                _ => 0b100,
            };
            assert_eq!(c.dw0, want, "capabilities of fid {fid:#x}");
        }
        assert!(!is_misc_fid(0x01));
    });
}

#[test]
fn a_controller_reset_restores_the_defaults_but_keeps_the_labels() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        assert_eq!(ssd.set_misc_feature(FID_NOP_POWER_STATE, 1, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.set_misc_feature(FID_SPINUP_CONTROL, 1, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.set_namespace_label(1, "kept").await, NvmeStatus::SUCCESS);
        // a controller reset: CC.EN cleared, then the admin queue set up again
        ssd.ctrl_disable().await.unwrap();
        let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(get(&ssd, FID_NOP_POWER_STATE, 0).await, 0);
        assert_eq!(get(&ssd, FID_SPINUP_CONTROL, 0).await, 0);
        assert_eq!(ssd.get_namespace_label(1).await.unwrap(), "kept");
    }));
}
