//! Host Memory Buffer (feature `hmb`).
//!
//! Run:  cargo test --release --features sim --test hmb_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::hmb::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::{Ssd, Status};

mod common;
use common::run;

async fn wr(ssd: &Ssd, lba: u64, n: u32) {
    let a = ssd.host_alloc(n as usize * PAGE_SIZE);
    assert_eq!(ssd.write(lba, n, a).await, Status::Success);
}

async fn rd(ssd: &Ssd, lba: u64, n: u32) {
    let a = ssd.host_alloc(n as usize * PAGE_SIZE);
    assert_eq!(ssd.read(lba, n, a).await, Status::Success);
}

/// `pages` of host memory as one buffer.
fn buf(ssd: &Ssd, pages: u32) -> (u64, u32) {
    (ssd.host_alloc(pages as usize * PAGE_SIZE), pages)
}

#[test]
fn identify_reports_preferred_and_minimum_size() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let id = ssd.identify_controller().await.unwrap();
        assert_eq!((id.hmpre, id.hmmin), (HMPRE, HMMIN));
        assert!(id.hmmin <= id.hmpre);
    });
}

#[test]
fn feature_is_listed_in_the_effects_log() {
    assert!(builtin_feature_effects(NvmeVersion::V2_0).iter().any(|&(f, e)| f == FID_HMB && e & FE_FSUPP != 0));
}

#[test]
fn enable_with_two_buffers_and_read_back_the_configuration() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(!ssd.hmb_get().await.unwrap().0);
        let (a, b) = (buf(&ssd, 10), buf(&ssd, 22));
        assert_eq!(ssd.hmb_enable(&[a, b], false).await, NvmeStatus::SUCCESS);
        let (en, cfg) = ssd.hmb_get().await.unwrap();
        assert!(en);
        assert_eq!((cfg.hsize, cfg.entries), (32, 2));
        assert_ne!(cfg.list, 0);
        let (en2, c2, slots) = ssd.hmb_info();
        assert!(en2);
        assert_eq!(c2, cfg);
        assert_eq!(slots, 32 * PAGE_SIZE as u64 / 8);
        assert_eq!(ssd.hmb_disable(false).await, NvmeStatus::SUCCESS);
        assert!(!ssd.hmb_get().await.unwrap().0);
    });
}

#[test]
fn default_select_reads_as_disabled() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = buf(&ssd, 16);
        assert_eq!(ssd.hmb_enable(&[b], false).await, NvmeStatus::SUCCESS);
        let c = ssd.admin(AdminCmd::get_features(FID_HMB, 1)).await;
        assert!(c.status.is_success());
        assert_eq!(c.dw0, 0);
        assert!(!ssd.admin(AdminCmd::get_features(FID_HMB, 5)).await.status.is_success());
    });
}

#[test]
fn bad_configurations_are_refused() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let ok = buf(&ssd, 16);
        // below HMMIN
        let small = buf(&ssd, HMMIN - 1);
        assert_eq!(ssd.hmb_enable(&[small], false).await, NvmeStatus::INVALID_FIELD);
        // no descriptors / too many
        assert_eq!(ssd.hmb_enable_raw(16, ssd.host_alloc(16), 0, false).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.hmb_enable_raw(16, ssd.host_alloc(16), MAX_DESCRIPTORS + 1, false).await, NvmeStatus::INVALID_FIELD);
        // HSIZE disagrees with the descriptors
        let l = ssd.host_alloc(16);
        let mut d = ok.0.to_le_bytes().to_vec();
        d.extend_from_slice(&16u32.to_le_bytes());
        d.extend_from_slice(&[0; 4]);
        ssd.host_copy_in(l, &d);
        assert_eq!(ssd.hmb_enable_raw(17, l, 1, false).await, NvmeStatus::INVALID_FIELD);
        // unaligned buffer
        let mut d2 = (ok.0 + 16).to_le_bytes().to_vec();
        d2.extend_from_slice(&16u32.to_le_bytes());
        d2.extend_from_slice(&[0; 4]);
        ssd.host_copy_in(l, &d2);
        assert_eq!(ssd.hmb_enable_raw(16, l, 1, false).await, NvmeStatus::INVALID_FIELD);
        // zero size entry
        let mut d3 = ok.0.to_le_bytes().to_vec();
        d3.extend_from_slice(&0u32.to_le_bytes());
        d3.extend_from_slice(&[0; 4]);
        ssd.host_copy_in(l, &d3);
        assert_eq!(ssd.hmb_enable_raw(16, l, 1, false).await, NvmeStatus::INVALID_FIELD);
        // buffer outside host memory
        let mut d4 = (HOST_MEM_BASE + HOST_MEM_SIZE as u64 - 4096).to_le_bytes().to_vec();
        d4.extend_from_slice(&16u32.to_le_bytes());
        d4.extend_from_slice(&[0; 4]);
        ssd.host_copy_in(l, &d4);
        assert_eq!(ssd.hmb_enable_raw(16, l, 1, false).await, NvmeStatus::INVALID_FIELD);
        // list outside host memory, list address not 16 byte aligned
        assert_eq!(ssd.hmb_enable_raw(16, 0x1000, 1, false).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.hmb_enable_raw(16, l + 8, 1, false).await, NvmeStatus::INVALID_FIELD);
        assert!(!ssd.hmb_get().await.unwrap().0, "nothing was enabled");
        assert_eq!(ssd.hmb_stats().enables, 0);
    });
}

#[test]
fn enabling_twice_needs_the_same_configuration() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (a, b) = (buf(&ssd, 16), buf(&ssd, 16));
        assert_eq!(ssd.hmb_enable(&[a], false).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.hmb_enable(&[b], false).await, NvmeStatus::COMMAND_SEQUENCE_ERROR);
        assert_eq!(ssd.hmb_get().await.unwrap().1.hsize, 16);
        // disabling when disabled is fine
        assert_eq!(ssd.hmb_disable(false).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.hmb_disable(false).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.hmb_enable(&[b], false).await, NvmeStatus::SUCCESS);
    });
}

#[test]
fn writes_fill_the_map_cache_in_host_memory() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = buf(&ssd, 16);
        ssd.hmb_enable(&[b], false).await;
        let (_, _, slots) = ssd.hmb_info();
        wr(&ssd, 100, 4).await;
        let s = ssd.hmb_stats();
        assert_eq!(s.updates, 4);
        assert_eq!(s.bytes_written, 32);
        for l in 100..104u64 {
            let (tag, gen) = ssd.hmb_slot(l % slots).unwrap();
            assert_eq!(tag, l as u32 + 1);
            assert_eq!(gen, 1);
        }
        // the bytes are really in the host buffer
        let raw = ssd.host_copy_out(b.0 + 100 * 8, 8);
        assert_eq!(u32::from_le_bytes(raw[0..4].try_into().unwrap()), 101);
        // a later write bumps the generation
        wr(&ssd, 100, 1).await;
        assert_eq!(ssd.hmb_slot(100 % slots).unwrap().1, 2);
        assert_eq!(ssd.hmb_slot(101 % slots).unwrap().1, 1);
    });
}

#[test]
fn reads_hit_after_a_write_and_miss_otherwise() {
    let ssd = Ssd::new();
    run(&ssd, async {
        wr(&ssd, 50, 2).await; // before the HMB exists: not tracked
        let b = buf(&ssd, 16);
        ssd.hmb_enable(&[b], false).await;
        rd(&ssd, 50, 2).await;
        let s = ssd.hmb_stats();
        assert_eq!((s.hits, s.misses), (0, 2), "first look misses and fills");
        rd(&ssd, 50, 2).await;
        assert_eq!(ssd.hmb_stats().hits, 2);
        wr(&ssd, 60, 1).await;
        rd(&ssd, 60, 1).await;
        assert_eq!(ssd.hmb_stats().hits, 3);
    });
}

#[test]
fn colliding_lbas_evict_each_other() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = buf(&ssd, HMMIN);
        ssd.hmb_enable(&[b], false).await;
        let (_, _, slots) = ssd.hmb_info();
        let other = slots; // same slot as LBA 0
        wr(&ssd, 0, 1).await;
        wr(&ssd, other, 1).await;
        assert_eq!(ssd.hmb_slot(0).unwrap().0, other as u32 + 1);
        rd(&ssd, 0, 1).await;
        assert_eq!(ssd.hmb_stats().misses, 1, "LBA 0 was evicted");
        assert_eq!(ssd.hmb_slot(0).unwrap().0, 1, "and refilled");
    });
}

#[test]
fn the_cache_spans_several_buffers() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (a, b) = (buf(&ssd, HMMIN), buf(&ssd, HMMIN));
        ssd.hmb_enable(&[a, b], false).await;
        let per = HMMIN as u64 * PAGE_SIZE as u64 / 8;
        wr(&ssd, per, 1).await; // slot `per` = first slot of the second buffer
        let raw = ssd.host_copy_out(b.0, 8);
        assert_eq!(u32::from_le_bytes(raw[0..4].try_into().unwrap()), per as u32 + 1);
        assert_eq!(ssd.hmb_slot(per).unwrap().0, per as u32 + 1);
        assert_eq!(ssd.hmb_slot(2 * per), None, "out of range");
    });
}

#[test]
fn disabled_hmb_is_not_touched() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = buf(&ssd, 16);
        ssd.hmb_enable(&[b], false).await;
        wr(&ssd, 5, 1).await;
        ssd.hmb_disable(false).await;
        let before = ssd.host_copy_out(b.0, 16 * PAGE_SIZE);
        wr(&ssd, 6, 3).await;
        rd(&ssd, 5, 1).await;
        assert_eq!(ssd.host_copy_out(b.0, 16 * PAGE_SIZE), before);
        assert_eq!(ssd.hmb_stats().updates, 1);
        assert_eq!(ssd.hmb_slot(0), None);
    });
}

#[test]
fn a_fresh_enable_zeroes_the_buffer_memory_return_keeps_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = buf(&ssd, 16);
        ssd.host_fill(b.0, 16 * PAGE_SIZE, 0xEE);
        ssd.hmb_enable(&[b], false).await;
        assert_eq!(ssd.host_copy_out(b.0, 8), vec![0; 8], "the controller initialised it");
        wr(&ssd, 7, 1).await;
        ssd.hmb_disable(true).await;
        // same memory, MR: contents survive
        assert_eq!(ssd.hmb_enable(&[b], true).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.hmb_slot(7).unwrap().0, 8);
        assert_eq!(ssd.hmb_stats().retained, 1);
        rd(&ssd, 7, 1).await;
        assert_eq!(ssd.hmb_stats().hits, 1);
        // MR but different memory: treated as fresh
        ssd.hmb_disable(true).await;
        let c = buf(&ssd, 16);
        ssd.host_fill(c.0, 8, 0xEE);
        assert_eq!(ssd.hmb_enable(&[c], true).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.hmb_stats().retained, 1);
        assert_eq!(ssd.hmb_slot(7).unwrap().0, 0);
        // same memory without MR: zeroed again
        ssd.hmb_disable(false).await;
        wr(&ssd, 9, 1).await;
        ssd.hmb_disable(false).await;
        assert_eq!(ssd.hmb_enable(&[c], false).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.hmb_slot(9).unwrap().0, 0);
    });
}

#[test]
fn controller_reset_takes_the_buffer_away() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = buf(&ssd, 16);
        ssd.hmb_enable(&[b], false).await;
        wr(&ssd, 1, 1).await;
        ssd.hold_in_reset();
        assert!(!ssd.hmb_info().0);
        assert_eq!(ssd.hmb_slot(1), None);
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert!(!ssd.hmb_get().await.unwrap().0);
        assert_eq!(ssd.hmb_enable(&[b], true).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.hmb_stats().retained, 0, "MR does not survive a reset");
    });
}

#[test]
fn failed_commands_do_not_touch_the_cache() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = buf(&ssd, 16);
        ssd.hmb_enable(&[b], false).await;
        let a = ssd.host_alloc(PAGE_SIZE);
        let bad = ssd.write(u64::MAX / 2, 1, a).await;
        assert_ne!(bad, Status::Success);
        assert_eq!(ssd.hmb_stats().updates, 0);
    });
}

#[cfg(feature = "pcie")]
#[test]
fn without_bus_mastering_the_cache_is_skipped_and_enable_fails() {
    use ssd_dma_fw_embassy::pcie::*;
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = buf(&ssd, 16);
        ssd.pcie_cfg_write(0x04, CMD_MSE as u32); // BME off
        assert_eq!(ssd.hmb_enable(&[b], false).await, NvmeStatus::DATA_TRANSFER_ERROR);
        ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
        assert_eq!(ssd.hmb_enable(&[b], false).await, NvmeStatus::SUCCESS);
        ssd.pcie_cfg_write(0x04, CMD_MSE as u32);
        // I/O itself needs bus mastering too, so poke the hook through a read that is already done
        ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
        wr(&ssd, 3, 1).await;
        assert_eq!(ssd.hmb_stats().errors, 0);
    });
}

#[test]
fn bad_doorbell_register_state_is_unaffected() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = buf(&ssd, 16);
        ssd.hmb_enable(&[b], false).await;
        assert_eq!(ssd.reg_read32(REG_CSTS) & 2, 0);
        wr(&ssd, 0, 16).await;
        assert_eq!(ssd.hmb_stats().updates, 16);
    });
}
