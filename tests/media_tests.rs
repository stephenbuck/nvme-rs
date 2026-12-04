//! The `Media` seam (src/hw/media.rs): the firmware reaches flash only through the trait, so a wrapper around the model sees every
//! media call and the drive behaves exactly as it does on the model itself.
//!
//! Run:  cargo test --release --features sim --test media_tests

use std::cell::RefCell;
use std::rc::Rc;

use nvme_rs::config::*;
use nvme_rs::ftl::{FtlError, FtlStats};
use nvme_rs::media::{self, AnyMedia, MFut, Media};
use nvme_rs::nand::NandStats;
use nvme_rs::nvme::NSID;
use nvme_rs::{NvmeVersion, Ssd, Status};

mod common;
use common::run;

#[derive(Default, Debug, Clone, PartialEq)]
struct Counts {
    reads: u32,
    writes: u32,
    trims: u32,
    background: u32,
    format: u32,
    power_cycles: u32,
}

/// Forwards every call to the model and counts the data-path ones.
struct Spy {
    inner: AnyMedia,
    n: Rc<RefCell<Counts>>,
}

impl Media for Spy {
    fn read<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, Result<(), FtlError>> {
        self.n.borrow_mut().reads += 1;
        Media::read(&mut self.inner, lba, buf)
    }
    fn write<'a>(&'a mut self, lba: u32, data: &'a [u8]) -> MFut<'a, Result<(), FtlError>> {
        self.n.borrow_mut().writes += 1;
        Media::write(&mut self.inner, lba, data)
    }
    fn write_ruh<'a>(&'a mut self, lba: u32, data: &'a [u8], ruh: usize, first_die: usize, ndies: usize) -> MFut<'a, Result<(), FtlError>> {
        self.n.borrow_mut().writes += 1;
        Media::write_ruh(&mut self.inner, lba, data, ruh, first_die, ndies)
    }
    fn trim(&mut self, lba: u32) {
        self.n.borrow_mut().trims += 1;
        self.inner.trim(lba);
    }
    fn peek<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, ()> {
        Media::peek(&mut self.inner, lba, buf)
    }
    fn is_mapped(&self, lba: u32) -> bool {
        self.inner.is_mapped(lba)
    }
    fn lookup(&self, lba: u32) -> Option<u32> {
        self.inner.lookup(lba)
    }
    fn bg_needed(&self) -> bool {
        self.inner.bg_needed()
    }
    fn background(&mut self) -> MFut<'_, bool> {
        self.n.borrow_mut().background += 1;
        Media::background(&mut self.inner)
    }
    fn format_namespace(&mut self, erase: bool) -> MFut<'_, ()> {
        self.n.borrow_mut().format += 1;
        Media::format_namespace(&mut self.inner, erase)
    }
    fn set_wl_params(&mut self, enabled: bool, delta: u32, interval: u32) {
        self.inner.set_wl_params(enabled, delta, interval);
    }
    fn free_blocks(&self) -> usize {
        self.inner.free_blocks()
    }
    fn erase_spread(&self) -> (u32, u32, u32) {
        self.inner.erase_spread()
    }
    fn valid_pages(&self) -> u32 {
        self.inner.valid_pages()
    }
    fn fdp_configure(&mut self, mode: Option<bool>) {
        self.inner.fdp_configure(mode);
    }
    fn fdp_mode(&self) -> Option<bool> {
        self.inner.fdp_mode()
    }
    fn ruh_update(&mut self, ruh: usize, first_die: usize, ndies: usize) -> bool {
        self.inner.ruh_update(ruh, first_die, ndies)
    }
    fn ruh_available(&self, ruh: usize, first_die: usize, ndies: usize) -> u64 {
        self.inner.ruh_available(ruh, first_die, ndies)
    }
    fn ruh_pages(&self, ruh: usize) -> u64 {
        self.inner.ruh_pages(ruh)
    }
    fn ruh_blocks(&self, ruh: usize) -> usize {
        self.inner.ruh_blocks(ruh)
    }
    fn stats(&self) -> &FtlStats {
        self.inner.stats()
    }
    fn stats_reset(&mut self) {
        self.inner.stats_reset();
    }
    fn nand_stats(&self) -> &NandStats {
        self.inner.nand_stats()
    }
    fn nand_stats_reset(&mut self) {
        self.inner.nand_stats_reset();
    }
    fn power_cycle(self: Box<Self>) -> AnyMedia {
        let Spy { inner, n } = *self;
        n.borrow_mut().power_cycles += 1;
        AnyMedia::other(Spy { inner: inner.power_cycle(), n })
    }
}

fn spy() -> (Ssd, Rc<RefCell<Counts>>) {
    let n = Rc::new(RefCell::new(Counts::default()));
    let ssd = Ssd::with_media(AnyMedia::other(Spy { inner: media::model(), n: n.clone() }), NvmeVersion::default());
    (ssd, n)
}

async fn put(ssd: &Ssd, lba: u64, n: u32, byte: u8, hb: u64) {
    ssd.host_fill(hb, n as usize * PAGE_SIZE, byte);
    assert_eq!(ssd.write(lba, n, hb).await, Status::Success);
}

#[test]
fn every_data_path_command_reaches_the_media() {
    let (ssd, n) = spy();
    run(&ssd, async {
        let hb = ssd.host_alloc(8 * PAGE_SIZE);
        let rb = ssd.host_alloc(PAGE_SIZE);
        put(&ssd, 0, 8, 0x42, hb).await;
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        assert_eq!(n.borrow().writes, 8, "one media write per block");
        // the data is on the media now, not in the write cache: a read goes down to it
        let before = n.borrow().reads;
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.read(3, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x42));
        assert_eq!(n.borrow().reads - before, 1);
        // Trim and Dataset Management: one media trim per block
        assert_eq!(ssd.trim(0, 2).await, Status::Success);
        assert_eq!(ssd.dataset_mgmt(NSID, &[(4, 2), (7, 1)], true, rb).await, Status::Success);
        assert_eq!(n.borrow().trims, 5);
        assert!(!ssd.ftl.get().is_mapped(0) && !ssd.ftl.get().is_mapped(7) && ssd.ftl.get().is_mapped(3));
    });
}

#[test]
fn the_wrapper_changes_nothing_a_host_can_see() {
    // the same workload on the model and on the wrapped model: same data, same media counters
    fn workload(ssd: &Ssd) -> (Vec<u8>, u64, u64, u32) {
        run(ssd, async {
            let hb = ssd.host_alloc(16 * PAGE_SIZE);
            for round in 0..3u8 {
                for lba in (0..200u64).step_by(16) {
                    put(ssd, lba, 16, round + 1, hb).await;
                }
            }
            assert_eq!(ssd.flush().await, Status::Success);
            ssd.quiesce().await;
            ssd.host_fill(hb, PAGE_SIZE, 0);
            assert_eq!(ssd.read(100, 1, hb).await, Status::Success);
            let d = ssd.host_copy_out(hb, 16);
            let f = ssd.ftl.get();
            (d, f.stats().host_writes, f.nand_stats().page_progs, f.valid_pages())
        })
    }
    let plain = workload(&Ssd::new());
    let (wrapped, _n) = spy();
    assert_eq!(workload(&wrapped), plain);
}

#[test]
fn a_power_cycle_goes_through_the_media_and_keeps_the_wrapper() {
    let (ssd, n) = spy();
    run(&ssd, async {
        let hb = ssd.host_alloc(4 * PAGE_SIZE);
        put(&ssd, 10, 4, 0x6B, hb).await;
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
    });
    let valid = ssd.ftl.get().valid_pages();
    let ssd = ssd.power_cycle();
    assert_eq!(n.borrow().power_cycles, 1);
    assert_eq!(ssd.ftl.get().valid_pages(), valid, "the mapping was recovered through the wrapper");
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        let before = n.borrow().reads;
        assert_eq!(ssd.read(12, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x6B));
        assert!(n.borrow().reads > before, "the new wrapper still counts");
    });
}

#[test]
fn background_work_and_format_are_media_calls() {
    let (ssd, n) = spy();
    run(&ssd, async {
        let hb = ssd.host_alloc(16 * PAGE_SIZE);
        // fill the logical space, then overwrite at random until garbage collection has run
        for lba in (0..LOGICAL_BLOCKS as u64).step_by(16) {
            put(&ssd, lba, (LOGICAL_BLOCKS as u64 - lba).min(16) as u32, 0xA5, hb).await;
        }
        let mut x = 12345u32;
        for _ in 0..4000 {
            x = x.wrapping_mul(1664525).wrapping_add(1013904223);
            put(&ssd, (x >> 8) as u64 % LOGICAL_BLOCKS as u64, 1, 0x5A, hb).await;
        }
        ssd.quiesce().await;
        assert!(n.borrow().background > 0, "garbage collection runs through Media::background");
        assert_eq!(ssd.format_nvm(1).await, nvme_rs::nvme::NvmeStatus::SUCCESS);
        assert!(n.borrow().format > 0);
    });
}

#[test]
fn a_media_that_stores_no_metadata_offers_only_the_format_without() {
    // `Spy` does not pass the metadata calls on: to the drive it is a media without room for metadata
    let (ssd, _) = spy();
    run(&ssd, async {
        let ns = ssd.identify_namespace(NSID).await.unwrap();
        assert_eq!(ns.lbafs.len(), 1, "only LBA format 0 (no metadata)");
        assert_eq!(ns.lbafs[0].0, 0);
        assert_eq!(ssd.format_nvm_pi(NSID, 1, 1, false, 0).await, nvme_rs::nvme::NvmeStatus::INVALID_FORMAT);
        assert_eq!(ssd.format_nvm_pi(NSID, 0, 0, false, 0).await, nvme_rs::nvme::NvmeStatus::SUCCESS);
    });
}

