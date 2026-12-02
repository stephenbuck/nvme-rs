//! PCIe SR-IOV capability and its tie to the secondary controllers.
//!
//! Run:  cargo test --release --features sim --test sriov_tests


use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::sriov::*;
use ssd_dma_fw_embassy::virt::*;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

const C: u16 = SRIOV_CAP_OFFSET;

#[test]
fn the_capability_header_and_fixed_registers() {
    let ssd = Ssd::new();
    let next = if cfg!(feature = "pcie") { (ssd_dma_fw_embassy::pcie::AER_OFFSET as u32) << 20 } else { 0 }; // the AER capability follows
    assert_eq!(ssd.pci_ext_read(C), SRIOV_CAP_ID as u32 | 1 << 16 | next, "ID 0010h, version 1, next capability");
    assert_eq!(ssd.pci_ext_read(C + 0x04), 0, "no VF migration");
    assert_eq!(ssd.pci_ext_read(C + 0x0C), NSEC as u32 | (NSEC as u32) << 16, "InitialVFs and TotalVFs");
    assert_eq!(ssd.pci_ext_read(C + 0x14), FIRST_VF_OFFSET as u32 | (VF_STRIDE as u32) << 16);
    assert_eq!(ssd.pci_ext_read(C + 0x18) >> 16, VF_DEVICE_ID as u32);
    assert_eq!(ssd.pci_ext_read(C + 0x1C), 1, "4 KiB pages");
    // read only registers ignore writes
    for off in [0x00, 0x04, 0x0C, 0x14, 0x18, 0x1C] {
        let before = ssd.pci_ext_read(C + off);
        ssd.pci_ext_write(C + off, 0xFFFF_FFFF);
        assert_eq!(ssd.pci_ext_read(C + off), before, "offset {off:#x}");
    }
    // outside the capability, or unaligned
    assert_eq!(ssd.pci_ext_read(0x0FC), 0);
    assert_eq!(ssd.pci_ext_read(C + 0x40), 0);
    assert_eq!(ssd.pci_ext_read(C + 2), 0);
    ssd.pci_ext_write(C + 0x40, 1);
    assert_eq!(ssd.sriov_active_vfs(), 0);
}

#[test]
fn numvfs_and_vf_enable_rules() {
    let ssd = Ssd::new();
    // enabling with NumVFs = 0 or without the page size is refused
    ssd.pci_ext_write(C + 0x08, CTRL_VF_ENABLE as u32);
    assert_eq!(ssd.pci_ext_read(C + 0x08) & 1, 0, "nothing to enable");
    ssd.pci_ext_write(C + 0x10, 2);
    ssd.pci_ext_write(C + 0x08, CTRL_VF_ENABLE as u32);
    assert_eq!(ssd.pci_ext_read(C + 0x08) & 1, 0, "system page size not set");
    // NumVFs above TotalVFs is ignored
    ssd.pci_ext_write(C + 0x10, NSEC as u32 + 1);
    assert_eq!(ssd.pci_ext_read(C + 0x10) & 0xFFFF, 2);
    ssd.pci_ext_write(C + 0x20, 1);
    ssd.pci_ext_write(C + 0x08, (CTRL_VF_ENABLE | CTRL_VF_MSE | CTRL_ARI) as u32 | 0x8000);
    assert_eq!(ssd.pci_ext_read(C + 0x08), (CTRL_VF_ENABLE | CTRL_VF_MSE | CTRL_ARI) as u32, "reserved bits drop");
    assert_eq!(ssd.sriov_active_vfs(), 2);
    // NumVFs is locked while enabled
    ssd.pci_ext_write(C + 0x10, 4);
    assert_eq!(ssd.pci_ext_read(C + 0x10) & 0xFFFF, 2);
    ssd.sriov_disable();
    assert_eq!(ssd.sriov_active_vfs(), 0);
    ssd.pci_ext_write(C + 0x10, 4);
    assert_eq!(ssd.pci_ext_read(C + 0x10) & 0xFFFF, 4);
    assert!(ssd.sriov_enable(3));
    assert_eq!(ssd.sriov_active_vfs(), 3);
}

#[test]
fn a_secondary_controller_can_go_online_only_while_its_vf_exists() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for c in 1..=3u16 {
            assert!(ssd.virt_assign(c, RT_VQ, 2).await.is_success());
            assert!(ssd.virt_assign(c, RT_VI, 1).await.is_success());
        }
        assert_eq!(ssd.virt_online(1).await, NvmeStatus::INVALID_SECONDARY_STATE, "no VFs yet");
        assert!(ssd.sriov_enable(2));
        assert!(ssd.virt_online(1).await.is_success());
        assert!(ssd.virt_online(2).await.is_success());
        assert_eq!(ssd.virt_online(3).await, NvmeStatus::INVALID_SECONDARY_STATE, "beyond NumVFs");
        assert_eq!(ssd.identify_controller_list(0).await.unwrap(), vec![0, 1, 2]);
        // VF Enable off: everything goes offline, assignments stay
        ssd.sriov_disable();
        let l = ssd.virt_secondary_list(0).await.unwrap();
        assert!(l.iter().all(|e| !e.online));
        assert_eq!((l[0].nvq, l[0].nvi), (2, 1));
        assert_eq!(ssd.identify_controller_list(0).await.unwrap(), vec![0]);
        assert!(ssd.sriov_enable(3));
        assert!(ssd.virt_online(3).await.is_success());
        // the secondary list still names the functions
        let l = ssd.virt_secondary_list(0).await.unwrap();
        assert_eq!(l.iter().map(|e| e.vfn).collect::<Vec<_>>(), vec![1, 2, 3, 4]);
    });
}

#[test]
fn a_controller_reset_leaves_sriov_alone() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.sriov_enable(2));
        ssd.ctrl_disable().await.unwrap();
        let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.sriov_active_vfs(), 2);
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.sriov_active_vfs(), 0, "a power cycle starts without VFs");
}

#[test]
fn vf_bar_sizing_and_addresses() {
    let ssd = Ssd::new();
    // size the BAR: write all ones to both halves
    ssd.pci_ext_write(C + 0x24, 0xFFFF_FFFF);
    ssd.pci_ext_write(C + 0x28, 0xFFFF_FFFF);
    let (lo, hi) = (ssd.pci_ext_read(C + 0x24), ssd.pci_ext_read(C + 0x28));
    let mask = (hi as u64) << 32 | (lo & !0xF) as u64;
    assert_eq!(!mask + 1, VF_BAR_SIZE, "16 KiB");
    assert_eq!(lo & 0xF, 0x4, "64-bit memory BAR");
    // program it
    ssd.pci_ext_write(C + 0x24, 0x8000_0000);
    ssd.pci_ext_write(C + 0x28, 0x1);
    assert_eq!(ssd.pci_ext_read(C + 0x24), 0x8000_0004);
    assert_eq!(ssd.pci_ext_read(C + 0x28), 1);
    // no VFs, no MSE: nothing decoded
    assert_eq!(ssd.sriov_vf_bar_address(1), None);
    ssd.pci_ext_write(C + 0x10, 3);
    ssd.pci_ext_write(C + 0x20, 1);
    ssd.pci_ext_write(C + 0x08, CTRL_VF_ENABLE as u32);
    assert_eq!(ssd.sriov_vf_bar_address(1), None, "VF MSE off");
    ssd.pci_ext_write(C + 0x08, (CTRL_VF_ENABLE | CTRL_VF_MSE) as u32);
    let base = 0x1_8000_0000u64;
    assert_eq!(ssd.sriov_vf_bar_address(1), Some(base));
    assert_eq!(ssd.sriov_vf_bar_address(3), Some(base + 2 * VF_BAR_SIZE));
    assert_eq!(ssd.sriov_vf_bar_address(4), None, "beyond NumVFs");
    // fixed while enabled
    ssd.pci_ext_write(C + 0x24, 0x4000_0000);
    assert_eq!(ssd.sriov_vf_bar_address(1), Some(base));
}

#[test]
fn routing_ids_follow_offset_and_stride() {
    let ssd = Ssd::new();
    assert_eq!(ssd.sriov_vf_routing_id(0x0300, 1), None);
    assert!(ssd.sriov_enable(3));
    assert_eq!(ssd.sriov_vf_routing_id(0x0300, 1), Some(0x0300 + FIRST_VF_OFFSET));
    assert_eq!(ssd.sriov_vf_routing_id(0x0300, 3), Some(0x0300 + FIRST_VF_OFFSET + 2 * VF_STRIDE));
    assert_eq!(ssd.sriov_vf_routing_id(0x0300, 4), None);
    assert_eq!(ssd.sriov_vf_routing_id(0x0300, 0), None);
}
