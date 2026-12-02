//! PCIe function model.
//!
//! Run:  cargo test --release --features sim --test pcie_tests


use embassy_time::Instant;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::msix::*;
use ssd_dma_fw_embassy::pcie::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::virt::NSEC;
use ssd_dma_fw_embassy::{Ssd, Status};

mod common;
use common::run;

async fn wr(ssd: &Ssd, lba: u64, n: u32) -> Status {
    let a = ssd.host_alloc(n as usize * PAGE_SIZE);
    ssd.write(lba, n, a).await
}

/// Microseconds a 64 KiB write takes.
async fn write_us(ssd: &Ssd, lba: u64) -> u64 {
    let t0 = Instant::now().as_micros();
    assert_eq!(wr(ssd, lba, 16).await, Status::Success);
    Instant::now().as_micros() - t0
}

#[test]
fn config_header() {
    let ssd = Ssd::new();
    let id = ssd.pcie_cfg_read(0);
    assert_eq!(id >> 16, DEVICE_ID as u32);
    assert_ne!(id & 0xFFFF, 0);
    assert_eq!(ssd.pcie_cfg_read(0x08) >> 8, 0x01_08_02, "class: mass storage, NVM, NVMe");
    assert_eq!(ssd.pcie_cfg_read(0x34), CAP_PM as u32);
    assert_eq!(ssd.pcie_cfg_read(0x04) & 0xFFFF, (CMD_MSE | CMD_BME) as u32);
    assert_eq!(ssd.pcie_cfg_read(0x04) >> 16 & 0x10, 0x10, "capability list");
    // writable command bits only
    ssd.pcie_cfg_write(0x04, 0xFFFF);
    assert_eq!(ssd.pcie_cfg_read(0x04) & 0xFFFF, 0x0546);
    ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
    // the capability chain: PM -> MSI-X -> PCIe -> end
    let mut at = CAP_PM;
    let mut ids = vec![];
    while at != 0 {
        let d = ssd.pcie_cfg_read(at);
        ids.push(d as u8);
        at = (d >> 8) as u8 as u16;
    }
    assert_eq!(ids, vec![0x01, 0x11, 0x10]);
    // the extended chain: SR-IOV -> AER -> end
    let d = ssd.pcie_cfg_read(0x100);
    assert_eq!(d & 0xFFFF, 0x0010);
    assert_eq!(d >> 20, AER_OFFSET as u32);
    let d = ssd.pcie_cfg_read(AER_OFFSET);
    assert_eq!((d & 0xFFFF, d >> 20), (1, 0));
}

#[test]
fn bar_sizing_and_programming() {
    let ssd = Ssd::new();
    assert_eq!(ssd.pcie_bar0(), BAR0_DEFAULT);
    assert_eq!(ssd.pcie_cfg_read(0x10) & 0xF, 4, "64-bit memory BAR");
    // sizing protocol
    ssd.pcie_cfg_write(0x10, 0xFFFF_FFFF);
    ssd.pcie_cfg_write(0x14, 0xFFFF_FFFF);
    let lo = ssd.pcie_cfg_read(0x10);
    let hi = ssd.pcie_cfg_read(0x14);
    let size = !((hi as u64) << 32 | (lo & !0xF) as u64) + 1;
    assert_eq!(size, BAR0_SIZE);
    // restore and move it above 4 GiB
    ssd.pcie_cfg_write(0x10, 0x0000_4000);
    ssd.pcie_cfg_write(0x14, 0x2);
    assert_eq!(ssd.pcie_bar0(), 0x2_0000_4000);
    // low bits of the address are read only
    ssd.pcie_cfg_write(0x10, 0x0000_5123);
    assert_eq!(ssd.pcie_cfg_read(0x10) & 0x3FFF, 4);
    assert_eq!(ssd.pcie_bar0(), 0x2_0000_4000);
}

#[test]
fn mmio_registers() {
    let ssd = Ssd::new();
    let b = ssd.pcie_bar0();
    assert_eq!(ssd.pcie_mem_read(b + REG_VS as u64, 4), Some(ssd.reg_read32(REG_VS) as u64));
    assert_eq!(ssd.pcie_mem_read(b + REG_CAP as u64, 8), Some(ssd.reg_read64(REG_CAP)));
    // a byte and a word of CAP
    let cap = ssd.reg_read64(REG_CAP);
    assert_eq!(ssd.pcie_mem_read(b + 1, 1), Some((cap >> 8) & 0xFF));
    assert_eq!(ssd.pcie_mem_read(b + 2, 2), Some((cap >> 16) & 0xFFFF));
    // a read that crosses a dword is malformed
    assert_eq!(ssd.pcie_mem_read(b + 3, 2), None);
    // write CC through MMIO in a held-in-reset controller
    ssd.hold_in_reset();
    assert!(ssd.pcie_mem_write(b + REG_AQA as u64, 4, 0x0007_0007));
    assert_eq!(ssd.reg_read32(REG_AQA), 0x0007_0007);
    assert!(ssd.pcie_mem_write(b + REG_ASQ as u64, 8, 0x1_2345_6000));
    assert_eq!(ssd.reg_read64(REG_ASQ), 0x1_2345_6000);
    // a byte write to the high byte of AQA keeps the rest
    assert!(ssd.pcie_mem_write(b + REG_AQA as u64 + 3, 1, 0x00));
    assert_eq!(ssd.reg_read32(REG_AQA), 0x0007_0007 & 0x00FF_FFFF);
    // outside BAR0
    assert_eq!(ssd.pcie_mem_read(b + BAR0_SIZE, 4), None);
    assert!(!ssd.pcie_mem_write(b - 4, 4, 0));
    assert_eq!(ssd.pcie_stats().unsupported, 3);
    // reserved space reads 0, doorbells read 0
    assert_eq!(ssd.pcie_mem_read(b + 0x70, 4), Some(0));
    assert_eq!(ssd.pcie_mem_read(b + REG_DOORBELL as u64, 4), Some(0));
}

#[test]
fn memory_space_enable_and_d3hot_gate_mmio() {
    let ssd = Ssd::new();
    let b = ssd.pcie_bar0();
    assert!(ssd.pcie_mem_read(b + REG_VS as u64, 4).is_some());
    ssd.pcie_cfg_write(0x04, CMD_BME as u32);
    assert_eq!(ssd.pcie_mem_read(b + REG_VS as u64, 4), None, "memory space off");
    ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
    // D3hot: the controller does not answer, the state is kept (NoSoftReset)
    ssd.pcie_cfg_write(CAP_PM + 4, 3);
    assert_eq!(ssd.pcie_cfg_read(CAP_PM + 4) & 3, 3);
    assert_eq!(ssd.pcie_mem_read(b + REG_VS as u64, 4), None);
    assert_eq!(ssd.pcie_cfg_read(CAP_PM + 4) >> 3 & 1, 1, "NoSoftReset");
    // D1 is not supported and ignored
    ssd.pcie_cfg_write(CAP_PM + 4, 1);
    assert_eq!(ssd.pcie_cfg_read(CAP_PM + 4) & 3, 3);
    ssd.pcie_cfg_write(CAP_PM + 4, 0);
    assert!(ssd.pcie_mem_read(b + REG_VS as u64, 4).is_some());
}

#[test]
fn msix_capability_and_table_through_bar0() {
    let ssd = Ssd::new();
    let b = ssd.pcie_bar0();
    let c = ssd.pcie_cfg_read(CAP_MSIX);
    assert_eq!((c >> 16) & 0x7FF, NVEC as u32 - 1);
    assert_eq!(c >> 31, 0);
    assert_eq!(ssd.pcie_cfg_read(CAP_MSIX + 4), MSIX_TABLE_OFFSET as u32);
    assert_eq!(ssd.pcie_cfg_read(CAP_MSIX + 8), MSIX_PBA_OFFSET as u32);
    // program vector 3 through MMIO: address, data, then unmask
    let t = b + MSIX_TABLE_OFFSET + 3 * 16;
    assert_eq!(ssd.pcie_mem_read(t + 12, 4), Some(1), "masked at power-on");
    assert!(ssd.pcie_mem_write(t, 4, 0xFEE0_0030));
    assert!(ssd.pcie_mem_write(t + 4, 4, 0));
    assert!(ssd.pcie_mem_write(t + 8, 4, 0x43));
    assert!(ssd.pcie_mem_write(t + 12, 4, 0));
    assert_eq!(ssd.msix_table_read(3), Some(MsixEntry { addr: 0xFEE0_0030, data: 0x43, masked: false }));
    assert_eq!(ssd.pcie_mem_read(t, 8), Some(0xFEE0_0030));
    // a 64-bit write of the address
    assert!(ssd.pcie_mem_write(t, 8, 0x1_FEE0_0040));
    assert_eq!(ssd.msix_table_read(3).unwrap().addr, 0x1_FEE0_0040);
    // enable through the capability
    ssd.pcie_cfg_write(CAP_MSIX, c | 1 << 31);
    assert_eq!(ssd.msix_control(), (true, false, NVEC));
    ssd.pcie_cfg_write(CAP_MSIX, c | 1 << 31 | 1 << 30);
    assert_eq!(ssd.msix_control(), (true, true, NVEC));
    assert_eq!(ssd.pcie_cfg_read(CAP_MSIX) >> 30, 3);
    // the PBA reads back pending bits
    ssd.pcie_cfg_write(CAP_MSIX, c | 1 << 31 | 1 << 30);
    assert_eq!(ssd.pcie_mem_read(b + MSIX_PBA_OFFSET, 4), Some(ssd.msix_pba() as u64));
    // past the table is reserved
    assert_eq!(ssd.pcie_mem_read(b + MSIX_TABLE_OFFSET + NVEC as u64 * 16, 4), Some(0));
}

#[test]
fn doorbell_writes_go_through_the_validation() {
    let ssd = Ssd::new();
    let b = ssd.pcie_bar0();
    let before = ssd.regs.bad_doorbells();
    // queue 9 does not exist: Write to Invalid Doorbell Register
    assert!(ssd.pcie_mem_write(b + REG_DOORBELL as u64 + 9 * 8, 4, 1));
    assert_eq!(ssd.regs.bad_doorbells(), before + 1);
}

#[test]
fn link_defaults_and_bandwidth_formula() {
    let ssd = Ssd::new();
    assert_eq!(ssd.pcie_link(), (3, 4));
    let lc = ssd.pcie_cfg_read(CAP_PCIE + 0xC);
    assert_eq!((lc & 0xF, lc >> 4 & 0x3F), (4, 4), "capable of Gen4 x4");
    let ls = ssd.pcie_cfg_read(CAP_PCIE + 0x10) >> 16;
    assert_eq!((ls & 0xF, ls >> 4 & 0x3F, ls >> 13 & 1, ls >> 11 & 1), (3, 4, 1, 0));
    // 4 x 984.6 MB/s x 256/282
    assert_eq!(link_bandwidth_mbps(3, 4, 256), 3575);
    assert_eq!(ssd.pcie_bandwidth_mbps(), 3575);
    assert_eq!(link_bandwidth_mbps(1, 1, 128), 250 * 128 / 154);
    assert!(link_bandwidth_mbps(4, 4, 512) > 7000);
    assert!(link_bandwidth_mbps(3, 4, 512) > link_bandwidth_mbps(3, 4, 128));
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn retraining_changes_dma_speed_and_stalls_for_a_moment() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let fast = write_us(&ssd, 0).await;
        // Gen1 x1
        ssd.pcie_set_target_link(1, 1);
        assert_eq!(ssd.pcie_link(), (3, 4), "nothing changes before the retrain");
        ssd.pcie_retrain();
        assert_eq!(ssd.pcie_link(), (1, 1));
        let ls = ssd.pcie_cfg_read(CAP_PCIE + 0x10) >> 16;
        assert_eq!(ls >> 11 & 1, 1, "training");
        let t0 = Instant::now().as_micros();
        let slow = write_us(&ssd, 16).await;
        assert!(Instant::now().as_micros() - t0 >= 100, "the transfer waited for the retrain");
        assert!(slow > fast * 5, "x1 Gen1 is much slower: {slow} vs {fast}");
        assert_eq!(ssd.pcie_cfg_read(CAP_PCIE + 0x10) >> 27 & 1, 0, "training done");
        // up to Gen4 x4 through Link Control bit 5 (retrain link); targets are clamped
        ssd.pcie_set_target_link(9, 16);
        ssd.pcie_cfg_write(CAP_PCIE + 0x10, 1 << 5);
        assert_eq!(ssd.pcie_link(), (LINK_MAX_SPEED, LINK_MAX_WIDTH));
        let _ = write_us(&ssd, 31).await; // absorbs the retrain stall
        let quick = write_us(&ssd, 32).await;
        assert!(quick <= fast, "Gen4 is not slower than Gen3: {quick} vs {fast}");
        assert_eq!(ssd.pcie_stats().retrains, 2);
    });
}

#[test]
fn max_payload_size_changes_efficiency() {
    let ssd = Ssd::new();
    let base = ssd.pcie_bandwidth_mbps();
    let dc = ssd.pcie_cfg_read(CAP_PCIE + 8);
    assert_eq!(dc >> 5 & 7, 1, "256 bytes at power-on");
    ssd.pcie_cfg_write(CAP_PCIE + 8, (dc & 0xFFFF & !0xE0) | 2 << 5);
    assert!(ssd.pcie_bandwidth_mbps() > base);
    assert_eq!(ssd.pcie_bandwidth_mbps(), link_bandwidth_mbps(3, 4, 512));
    // more than the 512 supported is refused
    ssd.pcie_cfg_write(CAP_PCIE + 8, (dc & 0xFFFF & !0xE0) | 3 << 5);
    assert_eq!(ssd.pcie_cfg_read(CAP_PCIE + 8) >> 5 & 7, 2);
}

#[test]
fn bus_master_enable_gates_dma() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(wr(&ssd, 0, 1).await, Status::Success);
        ssd.pcie_cfg_write(0x04, CMD_MSE as u32);
        assert_ne!(wr(&ssd, 1, 1).await, Status::Success, "the function may not master the bus");
        ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
        assert_eq!(wr(&ssd, 1, 1).await, Status::Success);
        // D3hot stops it too
        ssd.pcie_cfg_write(CAP_PM + 4, 3);
        assert_ne!(wr(&ssd, 2, 1).await, Status::Success);
        ssd.pcie_cfg_write(CAP_PM + 4, 0);
        assert_eq!(wr(&ssd, 2, 1).await, Status::Success);
    });
}

#[test]
fn injected_errors_set_aer_bits() {
    let ssd = Ssd::new();
    // correctable
    ssd.pcie_inject(PcieError::BadTlp);
    assert_eq!(ssd.pcie_cfg_read(AER_OFFSET + 0x10), 1 << 6);
    assert_eq!(ssd.pcie_device_status(), 1);
    ssd.pcie_inject(PcieError::ReplayTimeout);
    assert_eq!(ssd.pcie_cfg_read(AER_OFFSET + 0x10), 1 << 6 | 1 << 12);
    // write 1 to clear one bit; device status is write 1 to clear in Device Status
    ssd.pcie_cfg_write(AER_OFFSET + 0x10, 1 << 6);
    assert_eq!(ssd.pcie_cfg_read(AER_OFFSET + 0x10), 1 << 12);
    let dc = ssd.pcie_cfg_read(CAP_PCIE + 8);
    ssd.pcie_cfg_write(CAP_PCIE + 8, (dc & 0xFFFF) | 1 << 16);
    assert_eq!(ssd.pcie_device_status(), 0);
    // a masked correctable error still sets its status but is not reported
    ssd.pcie_cfg_write(AER_OFFSET + 0x14, 1 << 7);
    ssd.pcie_inject(PcieError::BadDllp);
    assert_eq!(ssd.pcie_cfg_read(AER_OFFSET + 0x10) >> 7 & 1, 1);
    assert_eq!(ssd.pcie_device_status(), 0);
    // uncorrectable non-fatal: the first error pointer, then the status, no CFS
    ssd.pcie_inject(PcieError::CompleterAbort);
    assert_eq!(ssd.pcie_cfg_read(AER_OFFSET + 0x04), 1 << 15);
    assert_eq!(ssd.pcie_first_error(), 15);
    assert_eq!(ssd.pcie_device_status(), 2);
    ssd.pcie_inject(PcieError::UnsupportedRequest);
    assert_eq!(ssd.pcie_first_error(), 15, "the first one stays");
    assert_eq!(ssd.pcie_device_status() & 8, 8);
    assert_eq!(ssd.reg_read32(REG_CSTS) & CSTS_CFS, 0);
    ssd.pcie_cfg_write(AER_OFFSET + 0x04, 0xFFFF_FFFF);
    assert_eq!((ssd.pcie_cfg_read(AER_OFFSET + 0x04), ssd.pcie_first_error()), (0, 0));
}

#[test]
fn fatal_uncorrectable_error_sets_cfs_unless_masked_or_reclassified() {
    let ssd = Ssd::new();
    assert_eq!(ssd.pcie_cfg_read(AER_OFFSET + 0x0C), 0x0046_2030);
    // masked: status set, nothing else
    ssd.pcie_cfg_write(AER_OFFSET + 0x08, 1 << 18);
    ssd.pcie_inject(PcieError::MalformedTlp);
    assert_eq!(ssd.pcie_cfg_read(AER_OFFSET + 0x04), 1 << 18);
    assert_eq!(ssd.reg_read32(REG_CSTS) & CSTS_CFS, 0);
    assert_eq!(ssd.pcie_first_error(), 0);
    // downgraded to non-fatal
    ssd.pcie_cfg_write(AER_OFFSET + 0x08, 0);
    ssd.pcie_cfg_write(AER_OFFSET + 0x0C, 0);
    ssd.pcie_inject(PcieError::ReceiverOverflow);
    assert_eq!(ssd.reg_read32(REG_CSTS) & CSTS_CFS, 0);
    // fatal by default severity
    ssd.pcie_cfg_write(AER_OFFSET + 0x0C, 0x0046_2030);
    ssd.pcie_inject(PcieError::DataLinkProtocol);
    assert_eq!(ssd.reg_read32(REG_CSTS) & CSTS_CFS, CSTS_CFS);
    assert_eq!(ssd.pcie_device_status() & 4, 4);
}

#[test]
fn poisoned_tlp_fails_exactly_the_next_dma() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(wr(&ssd, 0, 1).await, Status::Success);
        ssd.pcie_inject(PcieError::PoisonedTlp);
        assert_ne!(wr(&ssd, 1, 1).await, Status::Success);
        assert_eq!(wr(&ssd, 1, 1).await, Status::Success, "only one chain was hit");
        ssd.pcie_inject(PcieError::BadTlp);
        assert_eq!(wr(&ssd, 2, 1).await, Status::Success, "correctable errors are replayed away");
        ssd.pcie_inject(PcieError::CompletionTimeout);
        ssd.pcie_inject(PcieError::UnsupportedRequest);
        assert_ne!(wr(&ssd, 3, 1).await, Status::Success);
        assert_ne!(wr(&ssd, 3, 1).await, Status::Success);
        assert_eq!(wr(&ssd, 3, 1).await, Status::Success);
    });
}

#[test]
fn function_level_reset() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(wr(&ssd, 5, 1).await, Status::Success);
    });
    ssd.msix_table_write(1, 0xFEE0_0000, 0x41, false);
    ssd.msix_set_enable(true);
    ssd.pcie_cfg_write(0x10, 0x0000_8000); // move BAR0
    let bar = ssd.pcie_bar0();
    ssd.pcie_inject(PcieError::BadTlp);
    // initiate FLR through Device Control bit 15
    let dc = ssd.pcie_cfg_read(CAP_PCIE + 8) & 0xFFFF;
    ssd.pcie_cfg_write(CAP_PCIE + 8, dc | 1 << 15);
    assert_eq!(ssd.pcie_stats().flrs, 1);
    assert_eq!(ssd.pcie_cfg_read(CAP_PCIE + 8) >> 15 & 1, 0, "the trigger reads back 0");
    assert_eq!(ssd.pcie_cfg_read(0x04) & 0xFFFF, 0, "command cleared: no memory space, no bus master");
    assert_eq!(ssd.pcie_mem_read(bar + REG_VS as u64, 4), None);
    assert!(!ssd.msix_control().0);
    assert!(ssd.msix_table_read(1).unwrap().masked);
    assert_eq!(ssd.reg_read32(REG_CC) & CC_EN, 0, "controller in its power-on state");
    // BAR0 and AER survive
    assert_eq!(ssd.pcie_bar0(), bar);
    assert_eq!(ssd.pcie_cfg_read(AER_OFFSET + 0x10), 1 << 6);
    // the host re-enables the function and the drive still has the data
    ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
    assert!(ssd.pcie_mem_read(bar + REG_VS as u64, 4).is_some());
}

#[test]
fn power_cycle_resets_the_function() {
    let ssd = Ssd::new();
    ssd.pcie_cfg_write(0x10, 0x0000_8000);
    ssd.pcie_set_target_link(1, 1);
    ssd.pcie_retrain();
    ssd.pcie_inject(PcieError::BadTlp);
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.pcie_bar0(), BAR0_DEFAULT);
    assert_eq!(ssd.pcie_link(), (3, 4));
    assert_eq!(ssd.pcie_cfg_read(AER_OFFSET + 0x10), 0);
}

#[test]
fn sriov_capability_still_reachable_at_100h() {
    let ssd = Ssd::new();
    assert_eq!(ssd.pcie_cfg_read(0x100 + 0x0C) & 0xFFFF, NSEC as u32, "TotalVFs");
    ssd.pcie_cfg_write(0x100 + 0x10, 2);
    assert_eq!(ssd.pcie_cfg_read(0x100 + 0x10) & 0xFFFF, 2, "NumVFs");
    // config space beyond what exists reads 0 and ignores writes
    assert_eq!(ssd.pcie_cfg_read(0x400), 0);
    ssd.pcie_cfg_write(0x400, 1);
    assert_eq!(ssd.pcie_cfg_read(0x1000), 0);
}
