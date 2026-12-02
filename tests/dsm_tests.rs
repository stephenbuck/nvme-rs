//! Dataset Management (09h, Trim): multi-range, one completion, validate-then-apply.
//!
//! Run:  cargo test --release --features sim --test dsm_tests

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{Ssd, Status};

mod common;
use common::run;

async fn put(ssd: &Ssd, lba: u64, n: u32, byte: u8, hb: u64) {
    ssd.host_fill(hb, n as usize * PAGE_SIZE, byte);
    assert_eq!(ssd.write(lba, n, hb).await, Status::Success);
}
/// First byte of block `lba` (the block must read back uniform).
async fn get(ssd: &Ssd, lba: u64, hb: u64) -> u8 {
    ssd.host_fill(hb, PAGE_SIZE, 0xEE);
    assert_eq!(ssd.read(lba, 1, hb).await, Status::Success);
    let d = ssd.host_copy_out(hb, PAGE_SIZE);
    assert!(d.iter().all(|&b| b == d[0]));
    d[0]
}

#[test]
fn several_ranges_in_one_command() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(16 * PAGE_SIZE);
        let rb = ssd.host_alloc(PAGE_SIZE);
        put(&ssd, 0, 16, 0x5A, hb).await;
        let before = ssd.ftl.borrow().stats().host_trims;
        assert_eq!(ssd.dataset_mgmt(NSID, &[(1, 2), (6, 1), (10, 3)], true, rb).await, Status::Success);
        assert_eq!(ssd.ftl.borrow().stats().host_trims - before, 6);
        for lba in 0..16u64 {
            let gone = matches!(lba, 1 | 2 | 6 | 10 | 11 | 12);
            assert_eq!(get(&ssd, lba, hb).await, if gone { 0 } else { 0x5A }, "lba {lba}");
        }
    });
}

#[test]
fn an_invalid_range_deallocates_nothing() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(4 * PAGE_SIZE);
        let rb = ssd.host_alloc(PAGE_SIZE);
        put(&ssd, 0, 4, 0x77, hb).await;
        let past = LOGICAL_BLOCKS as u64;
        // the first range is fine, the second runs past the end of the namespace
        assert_eq!(ssd.dataset_mgmt(NSID, &[(0, 2), (past - 1, 2)], true, rb).await, Status::InvalidField);
        assert_eq!(get(&ssd, 0, hb).await, 0x77);
        assert_eq!(get(&ssd, 1, hb).await, 0x77);
    });
}

#[test]
fn without_the_deallocate_attribute_nothing_changes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(2 * PAGE_SIZE);
        let rb = ssd.host_alloc(PAGE_SIZE);
        put(&ssd, 0, 2, 0x31, hb).await;
        assert_eq!(ssd.dataset_mgmt(NSID, &[(0, 2)], false, rb).await, Status::Success);
        assert_eq!(get(&ssd, 0, hb).await, 0x31);
        // a zero-length range is skipped, the other one still applies
        assert_eq!(ssd.dataset_mgmt(NSID, &[(0, 0), (1, 1)], true, rb).await, Status::Success);
        assert_eq!(get(&ssd, 0, hb).await, 0x31);
        assert_eq!(get(&ssd, 1, hb).await, 0);
    });
}

#[test]
fn bad_namespace_and_bad_counts() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let rb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.dataset_mgmt(0x77, &[(0, 1)], true, rb).await, Status::Other(NvmeStatus::INVALID_NAMESPACE));
        assert_eq!(ssd.dataset_mgmt(NSID, &[], true, rb).await, Status::InvalidField);
        let many = vec![(0u64, 1u32); 257];
        assert_eq!(ssd.dataset_mgmt(NSID, &many, true, rb).await, Status::InvalidField);
        // the full 256 ranges go through
        assert_eq!(ssd.dataset_mgmt(NSID, &many[..256], true, rb).await, Status::Success);
    });
}
