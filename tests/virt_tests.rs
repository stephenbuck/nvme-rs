//! Virtualization enhancements: primary / secondary controllers and their resources.
//!
//! Run:  cargo test --release --features sim --test virt_tests


use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::virt::*;
use ssd_dma_fw_embassy::{AdminCmd, Ssd};

mod common;
use common::run;

#[test]
fn identify_controller_advertises_virtualization_management() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
        ssd.sriov_enable(4);
            let id = ssd.identify_controller().await.unwrap();
            assert_ne!(id.oacs & 0x80, 0, "{v:?}: OACS bit 7");
        });
    }
}

#[test]
fn primary_controller_capabilities_at_power_on() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        let c = ssd.virt_primary_caps().await.unwrap();
        assert_eq!((c.cntlid, c.portid, c.crt), (0, 0, 3));
        assert_eq!((c.vqfrt, c.vqrfa, c.vqrfap, c.vqprt, c.vqfrsm, c.vqgran), (16, 16, 0, VQPRT as u32 as u16, 8, 2));
        assert_eq!((c.vifrt, c.virfa, c.virfap, c.viprt, c.vifrsm, c.vigran), (8, 8, 0, VIPRT, 4, 1));
    });
}

#[test]
fn secondary_controller_list_at_power_on() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        let l = ssd.virt_secondary_list(0).await.unwrap();
        assert_eq!(l.len(), NSEC as usize);
        for (i, e) in l.iter().enumerate() {
            assert_eq!(*e, SecondaryEntry { scid: i as u16 + 1, pcid: 0, online: false, vfn: i as u16 + 1, nvq: 0, nvi: 0 });
        }
        // starting identifier: the list begins at the first secondary with SCID >= it
        assert_eq!(ssd.virt_secondary_list(3).await.unwrap().iter().map(|e| e.scid).collect::<Vec<_>>(), vec![3, 4]);
        assert!(ssd.virt_secondary_list(5).await.unwrap().is_empty());
    });
}

#[test]
fn assigning_and_onlining_a_secondary() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        assert!(ssd.virt_assign(1, RT_VQ, 4).await.is_success());
        assert!(ssd.virt_assign(1, RT_VI, 2).await.is_success());
        let l = ssd.virt_secondary_list(0).await.unwrap();
        assert_eq!((l[0].nvq, l[0].nvi, l[0].online), (4, 2, false));
        assert!(ssd.virt_online(1).await.is_success());
        assert!(ssd.virt_secondary_list(0).await.unwrap()[0].online);
        // an online secondary cannot be re-assigned
        assert_eq!(ssd.virt_assign(1, RT_VQ, 2).await, NvmeStatus::INVALID_SECONDARY_STATE);
        assert!(ssd.virt_offline(1).await.is_success());
        let e = ssd.virt_secondary_list(1).await.unwrap()[0];
        assert!(!e.online);
        assert_eq!((e.nvq, e.nvi), (4, 2), "resources stay assigned while offline");
        assert!(ssd.virt_assign(1, RT_VQ, 2).await.is_success(), "re-assign replaces");
        assert_eq!(ssd.virt_secondary_list(1).await.unwrap()[0].nvq, 2);
        assert!(ssd.virt_assign(1, RT_VQ, 0).await.is_success(), "0 releases");
        assert_eq!(ssd.virt_secondary_list(1).await.unwrap()[0].nvq, 0);
    });
}

#[test]
fn the_assign_command_reports_what_was_assigned() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        assert_eq!(ssd.virt_mgmt(ACT_SECONDARY_ASSIGN, RT_VQ, 2, 6).await.dw0, 6);
    });
}

#[test]
fn onlining_needs_two_queues_and_an_interrupt_and_state_errors_are_reported() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        assert_eq!(ssd.virt_online(1).await, NvmeStatus::INVALID_SECONDARY_STATE, "nothing assigned");
        assert!(ssd.virt_assign(1, RT_VQ, 2).await.is_success());
        assert_eq!(ssd.virt_online(1).await, NvmeStatus::INVALID_SECONDARY_STATE, "no interrupt vector yet");
        assert!(ssd.virt_assign(1, RT_VI, 1).await.is_success());
        assert!(ssd.virt_online(1).await.is_success());
        assert_eq!(ssd.virt_online(1).await, NvmeStatus::INVALID_SECONDARY_STATE, "already online");
        assert!(ssd.virt_offline(1).await.is_success());
        assert_eq!(ssd.virt_offline(1).await, NvmeStatus::INVALID_SECONDARY_STATE, "already offline");
        // exactly 2 VQ and 1 VI is the minimum
        assert!(ssd.virt_assign(2, RT_VQ, 2).await.is_success());
        assert!(ssd.virt_assign(2, RT_VI, 1).await.is_success());
        assert!(ssd.virt_online(2).await.is_success());
    });
}

#[test]
fn bad_controllers_resources_and_actions() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        for id in [0u16, 5, 0xFFFF] {
            assert_eq!(ssd.virt_assign(id, RT_VQ, 2).await, NvmeStatus::INVALID_CONTROLLER_ID, "assign {id}");
            assert_eq!(ssd.virt_online(id).await, NvmeStatus::INVALID_CONTROLLER_ID, "online {id}");
            assert_eq!(ssd.virt_offline(id).await, NvmeStatus::INVALID_CONTROLLER_ID, "offline {id}");
        }
        assert_eq!(ssd.virt_mgmt(ACT_PRIMARY_ALLOC, RT_VQ, 1, 2).await.status, NvmeStatus::INVALID_CONTROLLER_ID, "primary action on a secondary");
        assert_eq!(ssd.virt_mgmt(ACT_SECONDARY_ASSIGN, 2, 1, 2).await.status, NvmeStatus::INVALID_RESOURCE_ID);
        assert_eq!(ssd.virt_mgmt(0, RT_VQ, 1, 2).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.virt_mgmt(15, RT_VQ, 1, 2).await.status, NvmeStatus::INVALID_FIELD);
        // granularity 2 for VQ, per-secondary maximum 8 / 4
        assert_eq!(ssd.virt_assign(1, RT_VQ, 3).await, NvmeStatus::INVALID_NUM_RESOURCES);
        assert_eq!(ssd.virt_assign(1, RT_VQ, 10).await, NvmeStatus::INVALID_NUM_RESOURCES);
        assert!(ssd.virt_assign(1, RT_VQ, 8).await.is_success());
        assert_eq!(ssd.virt_assign(1, RT_VI, 5).await, NvmeStatus::INVALID_NUM_RESOURCES);
        assert!(ssd.virt_assign(1, RT_VI, 4).await.is_success());
        assert_eq!(ssd.virt_primary_alloc(RT_VQ, 3).await, NvmeStatus::INVALID_NUM_RESOURCES, "granularity");
        assert_eq!(ssd.virt_secondary_list(1).await.unwrap()[0].nvq, 8, "failed commands change nothing");
    });
}

#[test]
fn resources_are_shared_out_of_one_pool() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        assert!(ssd.virt_assign(1, RT_VQ, 8).await.is_success());
        assert!(ssd.virt_assign(2, RT_VQ, 6).await.is_success());
        assert_eq!(ssd.virt_primary_caps().await.unwrap().vqrfa, 2);
        assert_eq!(ssd.virt_assign(3, RT_VQ, 4).await, NvmeStatus::INVALID_NUM_RESOURCES, "only 2 left");
        assert!(ssd.virt_assign(3, RT_VQ, 2).await.is_success());
        assert_eq!(ssd.virt_primary_caps().await.unwrap().vqrfa, 0);
        assert_eq!(ssd.virt_primary_alloc(RT_VQ, 2).await, NvmeStatus::INVALID_NUM_RESOURCES, "nothing left for the primary");
        // releasing makes room again
        assert!(ssd.virt_assign(1, RT_VQ, 0).await.is_success());
        assert!(ssd.virt_primary_alloc(RT_VQ, 8).await.is_success());
        let c = ssd.virt_primary_caps().await.unwrap();
        assert_eq!((c.vqrfap, c.vqrfa), (8, 0));
        // the primary's own allocation can be changed in place
        assert!(ssd.virt_primary_alloc(RT_VQ, 4).await.is_success());
        assert_eq!(ssd.virt_primary_caps().await.unwrap().vqrfa, 4);
        // VQ and VI are separate pools
        assert!(ssd.virt_primary_alloc(RT_VI, 8).await.is_success());
        assert_eq!(ssd.virt_primary_caps().await.unwrap().virfa, 0);
        assert_eq!(ssd.virt_assign(1, RT_VI, 1).await, NvmeStatus::INVALID_NUM_RESOURCES);
        assert_eq!(ssd.virt_primary_caps().await.unwrap().vqrfa, 4, "VI did not touch VQ");
    });
}

#[test]
fn the_controller_list_names_the_secondaries() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        assert_eq!(ssd.identify_controller_list(0).await.unwrap(), vec![0], "offline secondaries are not listed");
        for c in [2u16, 4] {
            assert!(ssd.virt_assign(c, RT_VQ, 2).await.is_success());
            assert!(ssd.virt_assign(c, RT_VI, 1).await.is_success());
            assert!(ssd.virt_online(c).await.is_success());
        }
        assert_eq!(ssd.identify_controller_list(0).await.unwrap(), vec![0, 2, 4]);
        assert_eq!(ssd.identify_controller_list(3).await.unwrap(), vec![4]);
        assert!(ssd.identify_controller_list(5).await.unwrap().is_empty());
    });
}

#[test]
fn namespaces_attach_to_secondary_controllers() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        ssd.ns_delete(1).await.unwrap();
        let ns = ssd.ns_create_shared(1000).await.unwrap();
        assert!(ssd.identify_ns_controllers(ns).await.unwrap().is_empty());
        assert!(ssd.ns_attach_ids(ns, true, &[1, 3]).await.is_ok());
        assert_eq!(ssd.identify_ns_controllers(ns).await.unwrap(), vec![1, 3]);
        // attaching to the primary as well
        assert!(ssd.ns_attach_ids(ns, true, &[0, 2]).await.is_ok());
        assert_eq!(ssd.identify_ns_controllers(ns).await.unwrap(), vec![0, 1, 2, 3]);
        // one controller already attached: nothing changes at all
        assert_eq!(ssd.ns_attach_ids(ns, true, &[2, 4]).await.unwrap_err(), NvmeStatus::NS_ALREADY_ATTACHED);
        assert_eq!(ssd.identify_ns_controllers(ns).await.unwrap(), vec![0, 1, 2, 3], "4 was not attached");
        assert!(ssd.ns_attach_ids(ns, false, &[1, 2]).await.is_ok());
        assert_eq!(ssd.identify_ns_controllers(ns).await.unwrap(), vec![0, 3]);
        assert_eq!(ssd.ns_attach_ids(ns, false, &[1]).await.unwrap_err(), NvmeStatus::NS_NOT_ATTACHED);
        assert_eq!(ssd.ns_attach_ids(ns, false, &[0, 4]).await.unwrap_err(), NvmeStatus::NS_NOT_ATTACHED);
        assert_eq!(ssd.identify_ns_controllers(ns).await.unwrap(), vec![0, 3], "the primary stayed attached");
        // controller list problems
        assert_eq!(ssd.ns_attach_ids(ns, true, &[5]).await.unwrap_err(), NvmeStatus::CONTROLLER_LIST_INVALID);
        assert_eq!(ssd.ns_attach_ids(ns, true, &[2, 1]).await.unwrap_err(), NvmeStatus::CONTROLLER_LIST_INVALID, "not ascending");
        assert_eq!(ssd.ns_attach_ids(ns, true, &[]).await.unwrap_err(), NvmeStatus::CONTROLLER_LIST_INVALID);
    });
}

#[test]
fn deleting_a_namespace_detaches_it_from_the_secondaries() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        ssd.ns_delete(1).await.unwrap();
        let ns = ssd.ns_create(1000).await.unwrap();
        assert!(ssd.ns_attach_ids(ns, true, &[2]).await.is_ok());
        assert!(ssd.ns_delete(ns).await.is_ok());
        let again = ssd.ns_create(1000).await.unwrap();
        assert_eq!(again, ns, "same NSID reused");
        assert!(ssd.identify_ns_controllers(again).await.unwrap().is_empty());
    });
}

#[test]
fn the_command_is_in_the_effects_log() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        let (admin, _) = ssd.commands_effects().await.unwrap();
        assert!(admin.iter().any(|a| a.0 == OP_VIRT_MGMT && a.1 & CE_CCC != 0));
    });
}

#[test]
fn a_power_cycle_resets_everything_and_a_controller_reset_does_not() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.sriov_enable(4);
        assert!(ssd.virt_assign(1, RT_VQ, 4).await.is_success());
        assert!(ssd.virt_assign(1, RT_VI, 2).await.is_success());
        assert!(ssd.virt_online(1).await.is_success());
        assert!(ssd.virt_primary_alloc(RT_VQ, 4).await.is_success());
        ssd.ctrl_disable().await.ok();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        let e = ssd.virt_secondary_list(1).await.unwrap()[0];
        assert!(e.online && e.nvq == 4, "a controller reset leaves the secondaries alone");
        assert_eq!(ssd.virt_primary_caps().await.unwrap().vqrfap, 4);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        ssd.sriov_enable(4);
        let e = ssd.virt_secondary_list(1).await.unwrap()[0];
        assert!(!e.online && e.nvq == 0 && e.nvi == 0);
        assert_eq!(ssd.virt_primary_caps().await.unwrap().vqrfap, 0);
    });
}

#[test]
fn cross_controller_reset_targets_online_secondaries() {
    let ssd = Ssd::new();
    ssd.sriov_enable(4);
    run(&ssd, async {
        // self, out of range, offline secondary
        assert_eq!(ssd.cross_controller_reset(0).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.cross_controller_reset(NSEC + 1).await.status, NvmeStatus::INVALID_CONTROLLER_ID);
        assert_eq!(ssd.cross_controller_reset(1).await.status, NvmeStatus::INVALID_SECONDARY_STATE);
        assert_eq!(ssd.cross_resets_received(1), 0);
        // bring secondary 1 online, then reset it twice
        assert!(ssd.virt_assign(1, 0, 2).await.is_success());
        assert!(ssd.virt_assign(1, 1, 1).await.is_success());
        assert!(ssd.virt_online(1).await.is_success());
        assert!(ssd.cross_controller_reset(1).await.status.is_success());
        assert!(ssd.cross_controller_reset(1).await.status.is_success());
        assert_eq!(ssd.cross_resets_received(1), 2);
        assert_eq!(ssd.cross_resets_received(2), 0);
        // reserved bits
        let c = ssd.admin(AdminCmd { opcode: OP_CROSS_CONTROLLER_RESET, cdw10: 1 << 16 | 1, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
    });
}
