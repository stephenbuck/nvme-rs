//! Controller Memory Buffer (feature `cmb`).
//!
//! Run:  cargo test --release --features sim --test cmb_tests


use embassy_time::Instant;
use ssd_dma_fw_embassy::cmb::*;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::{Ssd, Status};

/// Where the tests put the CMB in bus address space.
const CBA: u64 = 0xF004_0000;

mod common;
use common::run;

fn pattern(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)).collect()
}

#[test]
fn registers_describe_the_buffer() {
    let ssd = Ssd::new();
    assert_ne!(ssd.reg_read64(REG_CAP) >> 57 & 1, 0, "CAP.CMBS");
    assert_eq!(ssd.reg_read32(REG_CMBLOC) & 7, 2, "BIR: BAR2");
    assert_eq!(ssd.reg_read32(REG_CMBLOC) >> 12, 0, "OFST");
    let sz = ssd.reg_read32(REG_CMBSZ);
    assert_eq!(sz & 0x1F, (CMBSZ_SQS | CMBSZ_CQS | CMBSZ_RDS | CMBSZ_WDS));
    assert_eq!(sz >> 8 & 0xF, 0, "SZU 4 KiB");
    assert_eq!(sz >> 12, (CMB_SIZE / 4096) as u32);
    assert_eq!(ssd.reg_read32(REG_CMBMSC), 0);
    assert_eq!(ssd.reg_read32(REG_CMBSTS), 0);
    // read only registers
    ssd.reg_write32(REG_CMBLOC, 0xFFFF_FFFF);
    ssd.reg_write32(REG_CMBSZ, 0xFFFF_FFFF);
    ssd.reg_write32(REG_CMBSTS, 0xFFFF_FFFF);
    assert_eq!(ssd.reg_read32(REG_CMBLOC) & 7, 2);
    assert_eq!(ssd.reg_read32(REG_CMBSZ) >> 12, (CMB_SIZE / 4096) as u32);
    assert_eq!(ssd.reg_read32(REG_CMBSTS), 0);
}

#[test]
fn space_enable_needs_cre_and_a_usable_base() {
    let ssd = Ssd::new();
    // CMSE without CRE is ignored
    ssd.reg_write64(REG_CMBMSC, CMBMSC_CMSE | CBA);
    assert_eq!(ssd.reg_read64(REG_CMBMSC) & 3, 0);
    assert!(!ssd.cmb_mapped().0);
    // CRE + CBA, then CMSE
    ssd.reg_write64(REG_CMBMSC, CMBMSC_CRE | CBA);
    assert_eq!(ssd.reg_read64(REG_CMBMSC), CMBMSC_CRE | CBA);
    assert!(!ssd.cmb_mapped().0);
    ssd.reg_write64(REG_CMBMSC, CMBMSC_CRE | CMBMSC_CMSE | CBA);
    assert_eq!(ssd.cmb_mapped(), (true, CBA));
    assert_eq!(ssd.reg_read32(REG_CMBSTS), 0);
    // CBA is 4 KiB granular: the low bits do not stick
    ssd.reg_write64(REG_CMBMSC, CMBMSC_CRE | CMBMSC_CMSE | CBA | 0x7FC);
    assert_eq!(ssd.reg_read64(REG_CMBMSC) & 0xFFC, 0);
    // CMSE off unmaps
    ssd.cmb_disable();
    assert!(!ssd.cmb_mapped().0);
    assert_eq!(ssd.reg_read64(REG_CMBMSC) & 3, 1, "CRE stays");
    // 32 bit writes of the two halves
    ssd.reg_write32(REG_CMBMSC, 3 | CBA as u32);
    ssd.reg_write32(0x54, 0);
    assert_eq!(ssd.cmb_mapped(), (true, CBA));
}

#[test]
fn unusable_base_sets_cbai() {
    let ssd = Ssd::new();
    for bad in [0, HOST_MEM_BASE, HOST_MEM_BASE + 0x1000, DEV_DRAM_BASE + 0x2000, DEV_DRAM_BASE - 0x1000, HOST_MEM_BASE - 0x1000] {
        assert!(!ssd.cmb_enable(bad), "{bad:#x}");
        assert_eq!(ssd.reg_read32(REG_CMBSTS) & CMBSTS_CBAI, CMBSTS_CBAI);
        assert!(!ssd.cmb_mapped().0);
    }
    // the neighbours just outside the windows are fine, and a good base clears CBAI
    assert!(ssd.cmb_enable(HOST_MEM_BASE + HOST_MEM_SIZE as u64));
    assert_eq!(ssd.reg_read32(REG_CMBSTS), 0);
    assert!(ssd.cmb_enable(CBA));
    assert_eq!(ssd.cmb_addr(0x1000), CBA + 0x1000);
}

#[test]
fn contents_through_the_host_functions() {
    let ssd = Ssd::new();
    assert!(ssd.cmb_write(0, &[1, 2, 3]));
    assert_eq!(ssd.cmb_read(0, 3), Some(vec![1, 2, 3]));
    assert!(ssd.cmb_write(CMB_SIZE - 2, &[9, 8]));
    assert_eq!(ssd.cmb_read(CMB_SIZE - 2, 2), Some(vec![9, 8]));
    assert!(!ssd.cmb_write(CMB_SIZE - 1, &[1, 2]));
    assert_eq!(ssd.cmb_read(CMB_SIZE - 1, 2), None);
    assert_eq!(ssd.cmb_read(CMB_SIZE, 0), Some(vec![]));
}

#[test]
fn a_write_command_can_take_its_data_from_the_cmb() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.cmb_enable(CBA));
        let d = pattern(4 * PAGE_SIZE, 3);
        ssd.cmb_write(0x1000, &d);
        assert_eq!(ssd.write(10, 4, ssd.cmb_addr(0x1000)).await, Status::Success);
        let out = ssd.host_alloc(4 * PAGE_SIZE);
        assert_eq!(ssd.read(10, 4, out).await, Status::Success);
        assert_eq!(ssd.host_copy_out(out, 4 * PAGE_SIZE), d);
        let s = ssd.cmb_stats();
        assert_eq!(s.dma_out_bytes, 4 * PAGE_SIZE as u64);
        assert_eq!(s.dma_in_bytes, 0);
    });
}

#[test]
fn a_read_command_can_put_its_data_in_the_cmb() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.cmb_enable(CBA));
        let d = pattern(3 * PAGE_SIZE, 11);
        let src = ssd.host_alloc(3 * PAGE_SIZE);
        ssd.host_copy_in(src, &d);
        assert_eq!(ssd.write(20, 3, src).await, Status::Success);
        assert_eq!(ssd.read(20, 3, ssd.cmb_addr(0x8000)).await, Status::Success);
        assert_eq!(ssd.cmb_read(0x8000, 3 * PAGE_SIZE).unwrap(), d);
        assert_eq!(ssd.cmb_stats().dma_in_bytes, 3 * PAGE_SIZE as u64);
    });
}

#[test]
fn data_in_the_cmb_needs_the_right_support_bits() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // no RDS: a read cannot land in the CMB
        ssd.cmb_set_support(CMBSZ_WDS);
        assert_eq!(ssd.reg_read32(REG_CMBSZ) & 0x1F, CMBSZ_WDS);
        assert!(ssd.cmb_enable(CBA));
        let h = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(1, 1, h).await, Status::Success);
        assert_ne!(ssd.read(1, 1, ssd.cmb_addr(0)).await, Status::Success);
        assert_eq!(ssd.cmb_stats().denied, 1);
        // WDS still works
        ssd.cmb_write(0, &pattern(PAGE_SIZE, 1));
        assert_eq!(ssd.write(2, 1, ssd.cmb_addr(0)).await, Status::Success);
        // no WDS: a write cannot take data from it
        ssd.cmb_disable();
        ssd.cmb_set_support(CMBSZ_RDS);
        assert!(ssd.cmb_enable(CBA));
        assert_ne!(ssd.write(3, 1, ssd.cmb_addr(0)).await, Status::Success);
        assert_eq!(ssd.read(1, 1, ssd.cmb_addr(0)).await, Status::Success);
        assert_eq!(ssd.cmb_stats().denied, 2);
    });
}

#[test]
fn an_unmapped_cmb_address_is_a_bus_error() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let h = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(1, 1, h).await, Status::Success);
        // never enabled
        assert_ne!(ssd.read(1, 1, CBA).await, Status::Success);
        assert!(ssd.cmb_enable(CBA));
        assert_eq!(ssd.read(1, 1, CBA).await, Status::Success);
        // one page past the end
        assert_ne!(ssd.read(1, 1, CBA + CMB_SIZE as u64).await, Status::Success);
        // the last page is fine
        assert_eq!(ssd.read(1, 1, CBA + CMB_SIZE as u64 - PAGE_SIZE as u64).await, Status::Success);
        // unmapped again
        ssd.cmb_disable();
        assert_ne!(ssd.read(1, 1, CBA).await, Status::Success);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn cmb_transfers_skip_the_host_link() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.cmb_enable(CBA));
        let h = ssd.host_alloc(16 * PAGE_SIZE);
        assert_eq!(ssd.write(0, 16, h).await, Status::Success);
        // reads of 64 KiB to host memory and to the CMB, warm
        let t0 = Instant::now().as_micros();
        assert_eq!(ssd.read(0, 16, h).await, Status::Success);
        let host_us = Instant::now().as_micros() - t0;
        let t1 = Instant::now().as_micros();
        assert_eq!(ssd.read(0, 16, ssd.cmb_addr(0)).await, Status::Success);
        let cmb_us = Instant::now().as_micros() - t1;
        assert!(cmb_us < host_us, "cmb {cmb_us} us, host {host_us} us");
    });
}

#[cfg(feature = "pcie")]
mod pcie {
    use super::*;
    use ssd_dma_fw_embassy::pcie::*;

    #[test]
    fn bar2_sizing_and_programming() {
        let ssd = Ssd::new();
        assert_eq!(ssd.pcie_bar2(), BAR2_DEFAULT);
        assert_eq!(ssd.pcie_cfg_read(0x18) & 0xF, 0xC, "64-bit, prefetchable");
        ssd.pcie_cfg_write(0x18, 0xFFFF_FFFF);
        ssd.pcie_cfg_write(0x1C, 0xFFFF_FFFF);
        let lo = ssd.pcie_cfg_read(0x18);
        let hi = ssd.pcie_cfg_read(0x1C);
        assert_eq!(!((hi as u64) << 32 | (lo & !0xF) as u64) + 1, CMB_SIZE as u64);
        ssd.pcie_cfg_write(0x18, 0x0010_0000);
        ssd.pcie_cfg_write(0x1C, 0x3);
        assert_eq!(ssd.pcie_bar2(), 0x3_0010_0000);
        assert_eq!(ssd.pcie_bar0(), BAR0_DEFAULT, "BAR0 untouched");
        ssd.pcie_cfg_write(0x18, 0x0010_0000 | 0x3FFFF & !0xF);
        assert_eq!(ssd.pcie_bar2() & (CMB_SIZE as u64 - 1), 0, "aligned to the size");
    }

    #[test]
    fn mmio_to_the_buffer() {
        let ssd = Ssd::new();
        let b = ssd.pcie_bar2();
        assert!(ssd.pcie_mem_write(b + 0x100, 8, 0x1122_3344_5566_7788));
        assert_eq!(ssd.cmb_read(0x100, 8).unwrap(), 0x1122_3344_5566_7788u64.to_le_bytes());
        assert_eq!(ssd.pcie_mem_read(b + 0x100, 8), Some(0x1122_3344_5566_7788));
        assert_eq!(ssd.pcie_mem_read(b + 0x102, 2), Some(0x5566), "unaligned small reads are plain memory");
        assert_eq!(ssd.pcie_mem_read(b + 0x103, 1), Some(0x55));
        assert!(ssd.pcie_mem_write(b + CMB_SIZE as u64 - 4, 4, 0xAABBCCDD));
        assert_eq!(ssd.pcie_mem_read(b + CMB_SIZE as u64 - 4, 4), Some(0xAABBCCDD));
        // crossing the end, odd sizes
        assert_eq!(ssd.pcie_mem_read(b + CMB_SIZE as u64 - 4, 8), None);
        assert!(!ssd.pcie_mem_write(b + CMB_SIZE as u64 - 2, 4, 0));
        assert_eq!(ssd.pcie_mem_read(b + 0x100, 3), None);
        // BAR0 still answers
        assert_eq!(ssd.pcie_mem_read(ssd.pcie_bar0() + REG_VS as u64, 4), Some(ssd.reg_read32(REG_VS) as u64));
        assert_eq!(ssd.cmb_stats().mmio_writes, 2);
        assert_eq!(ssd.cmb_stats().mmio_reads, 4);
    }

    #[test]
    fn bar2_follows_memory_space_and_power_state() {
        let ssd = Ssd::new();
        let b = ssd.pcie_bar2();
        ssd.pcie_cfg_write(0x04, CMD_BME as u32);
        assert_eq!(ssd.pcie_mem_read(b, 4), None);
        assert!(!ssd.pcie_mem_write(b, 4, 1));
        ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
        assert!(ssd.pcie_mem_write(b, 4, 1));
        ssd.pcie_cfg_write(CAP_PM + 4, 3);
        assert_eq!(ssd.pcie_mem_read(b, 4), None, "D3hot");
        // an address between the BARs is not ours
        ssd.pcie_cfg_write(CAP_PM + 4, 0);
        assert_eq!(ssd.pcie_mem_read(b - 4, 4), None);
    }

    #[test]
    fn the_host_fills_the_buffer_over_the_bus_and_the_controller_writes_it_to_nand() {
        let ssd = Ssd::new();
        run(&ssd, async {
            let b = ssd.pcie_bar2();
            assert!(ssd.cmb_enable(b));
            let d = pattern(PAGE_SIZE, 5);
            for (i, w) in d.chunks(8).enumerate() {
                assert!(ssd.pcie_mem_write(b + 0x2000 + i as u64 * 8, 8, u64::from_le_bytes(w.try_into().unwrap())));
            }
            assert_eq!(ssd.write(30, 1, ssd.cmb_addr(0x2000)).await, Status::Success);
            let out = ssd.host_alloc(PAGE_SIZE);
            assert_eq!(ssd.read(30, 1, out).await, Status::Success);
            assert_eq!(ssd.host_copy_out(out, PAGE_SIZE), d);
        });
    }

    #[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
    #[test]
    fn cmb_data_does_not_need_bus_mastering_or_a_fast_link() {
        let ssd = Ssd::new();
        run(&ssd, async {
            assert!(ssd.cmb_enable(ssd.pcie_bar2()));
            let h = ssd.host_alloc(16 * PAGE_SIZE);
            assert_eq!(ssd.write(0, 16, h).await, Status::Success);
            // bus mastering off: host memory fails, the CMB still works
            ssd.pcie_cfg_write(0x04, CMD_MSE as u32);
            assert_ne!(ssd.read(0, 1, h).await, Status::Success);
            assert_eq!(ssd.read(0, 1, ssd.cmb_addr(0)).await, Status::Success);
            ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
            // crawl the link to Gen1 x1: 64 KiB to the host takes ages, to the CMB it does not
            ssd.pcie_set_target_link(1, 1);
            ssd.pcie_retrain();
            assert_eq!(ssd.read(0, 1, h).await, Status::Success); // absorb the retrain stall
            // warm up both paths once, then compare
            assert_eq!(ssd.read(0, 16, h).await, Status::Success);
            assert_eq!(ssd.read(0, 16, ssd.cmb_addr(0)).await, Status::Success);
            let t0 = Instant::now().as_micros();
            assert_eq!(ssd.read(0, 16, h).await, Status::Success);
            let host_us = Instant::now().as_micros() - t0;
            let t1 = Instant::now().as_micros();
            assert_eq!(ssd.read(0, 16, ssd.cmb_addr(0)).await, Status::Success);
            let cmb_us = Instant::now().as_micros() - t1;
            assert!(host_us > cmb_us + 80, "host {host_us} us, cmb {cmb_us} us");
        });
    }

    #[test]
    fn flr_keeps_bar2_but_unmaps_the_buffer() {
        let ssd = Ssd::new();
        let b = ssd.pcie_bar2();
        assert!(ssd.cmb_enable(b));
        ssd.cmb_write(0x40, &[7; 8]);
        ssd.pcie_flr();
        assert_eq!(ssd.pcie_bar2(), b);
        assert!(!ssd.cmb_mapped().0);
        assert_eq!(ssd.reg_read32(REG_CMBMSC), 0);
        assert_eq!(ssd.cmb_read(0x40, 8).unwrap(), vec![7; 8], "contents are not cleared");
    }
}

#[test]
fn queues_can_live_in_the_cmb() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // not mapped yet: the address does not exist
        let c = ssd.admin(AdminCmd::create_io_cq(2, 16, CBA, true, 2)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        assert!(ssd.cmb_enable(CBA));
        let c = ssd.admin(AdminCmd::create_io_cq(2, 16, ssd.cmb_addr(0), true, 2)).await;
        assert!(c.status.is_success());
        let c = ssd.admin(AdminCmd::create_io_sq(2, 16, ssd.cmb_addr(0x1000), 2, 0)).await;
        assert!(c.status.is_success());
        assert!(ssd.cmb_queue_in_cmb(false, 2));
        assert!(ssd.cmb_queue_in_cmb(true, 2));
        assert_eq!(ssd.cmb_stats().queues_placed, 2);
        // a pair in host memory is not
        ssd.create_io_queue_pair(3, 16).await.unwrap();
        assert!(!ssd.cmb_queue_in_cmb(true, 3) && !ssd.cmb_queue_in_cmb(false, 3));
        // the one in the CMB works
        let h = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(0, 1, h).await, Status::Success);
        // deleting forgets the placement
        ssd.delete_io_queue_pair(2).await.unwrap();
        assert!(!ssd.cmb_queue_in_cmb(true, 2) && !ssd.cmb_queue_in_cmb(false, 2));
    });
}

#[test]
fn queue_placement_needs_sqs_and_cqs() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.cmb_set_support(CMBSZ_CQS);
        assert!(ssd.cmb_enable(CBA));
        let c = ssd.admin(AdminCmd::create_io_cq(2, 16, ssd.cmb_addr(0), true, 2)).await;
        assert!(c.status.is_success());
        let c = ssd.admin(AdminCmd::create_io_sq(2, 16, ssd.cmb_addr(0x1000), 2, 0)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "no SQS");
        assert!(!ssd.cmb_queue_in_cmb(true, 2));
        ssd.cmb_disable();
        ssd.cmb_set_support(CMBSZ_SQS);
        assert!(ssd.cmb_enable(CBA));
        let c = ssd.admin(AdminCmd::create_io_cq(3, 16, ssd.cmb_addr(0x2000), true, 3)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "no CQS");
    });
}

#[test]
fn controller_reset_clears_the_registers_and_placement_but_not_the_memory() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.cmb_enable(CBA));
        ssd.cmb_write(0x10, &[5; 4]);
        let c = ssd.admin(AdminCmd::create_io_cq(2, 16, ssd.cmb_addr(0), true, 2)).await;
        assert!(c.status.is_success());
        assert!(ssd.cmb_queue_in_cmb(false, 2));
        ssd.hold_in_reset();
        assert_eq!(ssd.reg_read64(REG_CMBMSC), 0);
        assert!(!ssd.cmb_mapped().0);
        assert!(!ssd.cmb_queue_in_cmb(false, 2));
        assert_eq!(ssd.cmb_read(0x10, 4).unwrap(), vec![5; 4]);
    });
}

#[test]
fn a_cmb_buffer_and_a_host_buffer_in_one_command_stream() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.cmb_enable(CBA));
        let h = ssd.host_alloc(2 * PAGE_SIZE);
        let d = pattern(2 * PAGE_SIZE, 9);
        ssd.host_copy_in(h, &d);
        assert_eq!(ssd.write(40, 2, h).await, Status::Success);
        assert_eq!(ssd.read(40, 2, ssd.cmb_addr(0x3000)).await, Status::Success);
        assert_eq!(ssd.write(50, 2, ssd.cmb_addr(0x3000)).await, Status::Success);
        let o = ssd.host_alloc(2 * PAGE_SIZE);
        assert_eq!(ssd.read(50, 2, o).await, Status::Success);
        assert_eq!(ssd.host_copy_out(o, 2 * PAGE_SIZE), d);
    });
}
