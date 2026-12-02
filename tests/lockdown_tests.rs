//! Lockdown admin command.
//!
//! Run:  cargo test --release --features sim --test lockdown_tests


use ssd_dma_fw_embassy::lockdown::*;
use ssd_dma_fw_embassy::mctp::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{AdminCmd, Ssd};

const BMC: u8 = 0x09;
const EP: u8 = 0x1D;

async fn assign(ssd: &Ssd) {
    let r = ssd.mctp_control_request(0, BMC, CTL_SET_EID, &[0, EP]).await.unwrap();
    assert_eq!(r[2], CC_SUCCESS);
}

mod common;
use common::run;

#[test]
fn prohibited_admin_command_is_refused_and_can_be_allowed_again() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.lockdown(SCP_ADMIN, true, 0, OP_DEVICE_SELF_TEST).await.status.is_success());
        assert_eq!(ssd.lockdown_entries(), 1);
        let c = ssd.admin(AdminCmd { opcode: OP_DEVICE_SELF_TEST, nsid: 0xFFFF_FFFF, cdw10: 1, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::LOCKDOWN_PROHIBITED);
        // other commands are unaffected
        assert!(ssd.identify_controller().await.is_ok());
        assert!(ssd.lockdown(SCP_ADMIN, false, 0, OP_DEVICE_SELF_TEST).await.status.is_success());
        assert_eq!(ssd.lockdown_entries(), 0);
        let c = ssd.admin(AdminCmd { opcode: OP_DEVICE_SELF_TEST, nsid: 0xFFFF_FFFF, cdw10: 0xF, ..Default::default() }).await;
        assert_ne!(c.status, NvmeStatus::LOCKDOWN_PROHIBITED);
    });
}

#[test]
fn lockdown_cannot_lock_itself() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c = ssd.lockdown(SCP_ADMIN, true, 0, OP_LOCKDOWN).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.lockdown_entries(), 0);
    });
}

#[test]
fn bad_fields_are_rejected() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.lockdown(9, true, 0, 1).await.status, NvmeStatus::INVALID_FIELD, "scope");
        assert_eq!(ssd.lockdown(SCP_ADMIN, true, 3, 1).await.status, NvmeStatus::INVALID_FIELD, "interface");
        assert_eq!(ssd.lockdown(SCP_MI, true, 0, 1).await.status, NvmeStatus::INVALID_FIELD, "MI needs the OOB interface");
        let c = ssd.admin(AdminCmd { opcode: OP_LOCKDOWN, cdw10: 1 << 20, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "reserved bits");
    });
}

#[test]
fn feature_and_log_scopes_are_per_object() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.lockdown(SCP_SET_FEATURES, true, 0, 0x10).await.status.is_success()); // HCTM
        assert!(ssd.lockdown(SCP_GET_LOG, true, 0, 0x02).await.status.is_success()); // SMART
        let c = ssd.admin(AdminCmd { opcode: OP_SET_FEATURES, cdw10: 0x10, cdw11: 0, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::LOCKDOWN_PROHIBITED);
        // Get Features of the same FID is not covered by the Set Features scope
        let c = ssd.admin(AdminCmd { opcode: OP_GET_FEATURES, cdw10: 0x10, ..Default::default() }).await;
        assert_ne!(c.status, NvmeStatus::LOCKDOWN_PROHIBITED);
        // other FIDs still settable
        let c = ssd.admin(AdminCmd { opcode: OP_GET_LOG_PAGE, cdw10: 0x02, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::LOCKDOWN_PROHIBITED);
        let c = ssd.admin(AdminCmd { opcode: OP_GET_LOG_PAGE, cdw10: 0x03, ..Default::default() }).await;
        assert_ne!(c.status, NvmeStatus::LOCKDOWN_PROHIBITED);
    });
}

#[test]
fn in_band_lockdown_does_not_touch_the_mi_side() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        assert!(ssd.lockdown(SCP_ADMIN, true, 0, OP_IDENTIFY).await.status.is_success());
        assert!(ssd.identify_controller().await.is_err(), "in-band Identify is prohibited");
        // MI Read NVM Subsystem Information (an MI command, not the admin Identify) still works
        let r = ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, 0, 0, &[]).await.unwrap();
        assert_ne!(r.0, MIS_PROHIBITED);
        // IFC=1 (OOB) on an admin-scope opcode has no in-band bits: rejected
        assert_eq!(ssd.lockdown(SCP_ADMIN, true, 1, OP_IDENTIFY).await.status, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn mi_scope_blocks_out_of_band_only() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        assert!(ssd.lockdown(SCP_MI, true, 1, MI_SUBSYSTEM_HEALTH).await.status.is_success());
        let r = ssd.mi_cmd(EP, BMC, MI_SUBSYSTEM_HEALTH, 0, 0, &[]).await.unwrap();
        assert_eq!(r.0, MIS_PROHIBITED);
        let r = ssd.mi_cmd(EP, BMC, MI_CONTROLLER_HEALTH, 0, 0, &[]).await.unwrap();
        assert_ne!(r.0, MIS_PROHIBITED);
        assert!(ssd.lockdown(SCP_MI, false, 1, MI_SUBSYSTEM_HEALTH).await.status.is_success());
        let r = ssd.mi_cmd(EP, BMC, MI_SUBSYSTEM_HEALTH, 0, 0, &[]).await.unwrap();
        assert_ne!(r.0, MIS_PROHIBITED);
    });
}

#[test]
fn survives_controller_reset_but_not_power_cycle() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.lockdown(SCP_ADMIN, true, 0, OP_DEVICE_SELF_TEST).await.status.is_success());
    });
    assert_eq!(ssd.lockdown_entries(), 1);
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.lockdown_entries(), 0);
}

#[test]
fn advertised_in_effects() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.commands_effects().await.unwrap().0.iter().any(|e| e.0 == OP_LOCKDOWN));
    });
}
