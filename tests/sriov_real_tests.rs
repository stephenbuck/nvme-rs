//! SR-IOV secondary controllers as real controllers: online creates one behind its VF BAR, offline / VF disable ends it.
//!
//! Run:  cargo test --release --features sim --test sriov_real_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::sriov::*;
use ssd_dma_fw_embassy::virt::*;
use ssd_dma_fw_embassy::{Ssd, Status};

const VF_BAR: u32 = 0xE000_0000;

mod common;
use common::run;

fn fill(ssd: &Ssd, byte: u8) -> u64 {
    let buf = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(buf, PAGE_SIZE, byte);
    buf
}

/// Program the VF BAR, enable `n` VFs and bring secondary 1..=`online` online with 4 queues and 2 vectors each.
async fn bring_up(ssd: &Ssd, vfs: u16, online: u16) {
    ssd.pci_ext_write(SRIOV_CAP_OFFSET + 0x24, VF_BAR);
    ssd.pci_ext_write(SRIOV_CAP_OFFSET + 0x28, 0);
    assert!(ssd.sriov_enable(vfs));
    for id in 1..=online {
        assert_eq!(ssd.virt_assign(id, RT_VQ, 4).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.virt_assign(id, RT_VI, 2).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.virt_online(id).await, NvmeStatus::SUCCESS);
    }
}

#[test]
fn online_creates_a_controller_and_offline_ends_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        bring_up(&ssd, 2, 0).await;
        assert!(ssd.secondary(1).is_none());
        assert_eq!(ssd.virt_assign(1, RT_VQ, 4).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.virt_assign(1, RT_VI, 2).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.virt_online(1).await, NvmeStatus::SUCCESS);
        let sec = ssd.secondary(1).expect("a controller behind the VF");
        assert_eq!(sec.cntlid(), 1);
        assert_eq!(ssd.sub.controller_ids(), vec![0, 1]);
        assert_eq!(ssd.identify_controller_list(0).await.unwrap(), vec![0, 1]);
        assert_eq!(sec.identify_controller().await.unwrap().cntlid, 1);
        // it is a controller of its own: its features are not the primary's
        assert!(sec.set_feature(FID_ASYNC_EVENT_CFG, AEC_NS_ATTR_NOTICE).await.status.is_success());
        assert_eq!(ssd.get_feature(FID_ASYNC_EVENT_CFG).await.dw0, 0);
        // offline ends it; the resources stay assigned
        assert_eq!(ssd.virt_offline(1).await, NvmeStatus::SUCCESS);
        assert!(ssd.secondary(1).is_none());
        assert_eq!(ssd.sub.controller_ids(), vec![0]);
        assert_eq!(ssd.virt_secondary_list(0).await.unwrap()[0].nvq, 4);
        // online again: a fresh controller
        assert_eq!(ssd.virt_online(1).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.secondary(1).unwrap().get_feature(FID_ASYNC_EVENT_CFG).await.dw0, 0);
    });
}

#[test]
fn the_vf_bar_reaches_the_secondary_registers() {
    let ssd = Ssd::new();
    run(&ssd, async {
        bring_up(&ssd, 2, 2).await;
        for n in 1..=2u16 {
            let base = VF_BAR as u64 + (n as u64 - 1) * VF_BAR_SIZE;
            assert_eq!(ssd.sriov_vf_bar_address(n), Some(base));
            let sec = ssd.secondary(n).unwrap();
            assert_eq!(ssd.sriov_mem_read(base + REG_CAP as u64, 8), Some(sec.reg_read64(REG_CAP)));
            assert_eq!(ssd.sriov_mem_read(base + REG_VS as u64, 4), Some(sec.reg_read32(REG_VS) as u64));
        }
        // a write through VF 2's window lands in VF 2 only
        let b2 = VF_BAR as u64 + VF_BAR_SIZE;
        assert!(ssd.sriov_mem_write(b2 + REG_INTMS as u64, 4, 0x5));
        assert_eq!(ssd.secondary(2).unwrap().reg_read32(REG_INTMS), 0x5);
        assert_eq!(ssd.secondary(1).unwrap().reg_read32(REG_INTMS), 0);
        // outside every window: nothing answers
        assert_eq!(ssd.sriov_mem_read(VF_BAR as u64 + 2 * VF_BAR_SIZE, 4), None);
    });
}

#[test]
fn a_secondary_does_io_on_a_namespace_it_is_attached_to() {
    let ssd = Ssd::new();
    run(&ssd, async {
        bring_up(&ssd, 2, 0).await;
        ssd.ns_delete(1).await.unwrap();
        let n = ssd.ns_create_shared(64).await.unwrap();
        // attached while the secondary is still offline: attachments are subsystem state
        ssd.ns_attach_ids(n, true, &[0, 1]).await.unwrap();
        assert_eq!(ssd.identify_ns_controllers(n).await.unwrap(), vec![0, 1]);
        assert_eq!(ssd.virt_assign(1, RT_VQ, 4).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.virt_assign(1, RT_VI, 2).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.virt_online(1).await, NvmeStatus::SUCCESS);
        let sec = ssd.secondary(1).unwrap();
        assert_eq!(sec.identify_namespace(n).await.unwrap().nmic & 1, 1);
        let w = fill(&ssd, 0x6B);
        assert_eq!(ssd.write_ns(n, 3, 1, w).await, Status::Success);
        let r = sec.host_alloc(PAGE_SIZE);
        assert_eq!(sec.read_ns(n, 3, 1, r).await, Status::Success);
        assert_eq!(sec.host_copy_out(r, PAGE_SIZE), vec![0x6B; PAGE_SIZE]);
        // a namespace that is not attached to the secondary is not there for it
        let m = ssd.ns_create_shared(32).await.unwrap();
        ssd.ns_attach(m).await.unwrap();
        assert_ne!(sec.read_ns(m, 0, 1, r).await, Status::Success);
        // a private namespace cannot be on two controllers
        let p = ssd.ns_create(32).await.unwrap();
        ssd.ns_attach_ids(p, true, &[0]).await.unwrap();
        assert_eq!(ssd.ns_attach_ids(p, true, &[1]).await.unwrap_err(), NvmeStatus::NS_IS_PRIVATE);
        // the secondary hears about namespace changes like any controller
        let q = ssd.ns_create_shared(32).await.unwrap();
        ssd.ns_attach_ids(q, true, &[0, 1]).await.unwrap();
        assert!(sec.changed_ns_list(false).await.unwrap().contains(&q));
    });
}

#[test]
fn the_secondary_has_the_queues_it_was_assigned() {
    let ssd = Ssd::new();
    run(&ssd, async {
        bring_up(&ssd, 1, 1).await; // 4 VQ resources: the admin queue pair and 3 I/O queue pairs
        let sec = ssd.secondary(1).unwrap();
        let c = sec.set_feature(FID_NUM_QUEUES, 7 | 7 << 16).await;
        assert_eq!(c.dw0 & 0xFFFF, 2, "3 submission queues, zero based");
        assert_eq!(c.dw0 >> 16, 2);
        let c = ssd.set_feature(FID_NUM_QUEUES, 0x3F | 0x3F << 16).await;
        assert_eq!(c.dw0 & 0xFFFF, MAX_IO_QUEUES as u32 - 1, "the primary keeps its own limit");
    });
}

#[test]
fn a_cross_controller_reset_resets_the_secondary() {
    let ssd = Ssd::new();
    run(&ssd, async {
        bring_up(&ssd, 1, 1).await;
        let sec = ssd.secondary(1).unwrap();
        assert!(sec.set_feature(FID_ASYNC_EVENT_CFG, AEC_NS_ATTR_NOTICE).await.status.is_success());
        assert!(ssd.cross_controller_reset(1).await.status.is_success());
        assert_eq!(ssd.cross_resets_received(1), 1);
        assert_eq!(sec.get_feature(FID_ASYNC_EVENT_CFG).await.dw0, 0, "its features are back to the defaults");
        assert_eq!(ssd.get_feature(FID_ASYNC_EVENT_CFG).await.dw0, 0);
    });
}

#[test]
fn disabling_the_virtual_functions_ends_every_secondary() {
    let ssd = Ssd::new();
    run(&ssd, async {
        bring_up(&ssd, 2, 2).await;
        assert_eq!(ssd.sub.controller_ids(), vec![0, 1, 2]);
        ssd.sriov_disable();
        assert!(ssd.secondary(1).is_none() && ssd.secondary(2).is_none());
        assert_eq!(ssd.sub.controller_ids(), vec![0]);
        assert_eq!(ssd.sriov_mem_read(VF_BAR as u64, 4), None);
        // the assignments stayed: with the VFs back they can go online at once
        assert!(ssd.sriov_enable(2));
        assert_eq!(ssd.virt_online(2).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.sub.controller_ids(), vec![0, 2]);
    });
}

#[test]
fn a_power_cycle_takes_the_secondaries_with_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        bring_up(&ssd, 2, 2).await;
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.sub.controller_ids(), vec![0]);
    assert!(ssd.secondary(1).is_none());
}
