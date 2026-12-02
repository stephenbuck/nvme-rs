//! The RAM disk media (src/hw/ram_media.rs): the drive over `RamMedia` instead of the FTL.
//!
//! Run:  cargo test --release --features sim --test ram_media_tests

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::media::Media;
use ssd_dma_fw_embassy::nvme::NSID;
use ssd_dma_fw_embassy::ram_media::{RamMedia, RamTiming};
use ssd_dma_fw_embassy::{NvmeVersion, Ssd, Status};

mod common;
use common::run;

fn block_on<F: std::future::Future>(f: F) -> F::Output {
    use std::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};
    fn raw() -> RawWaker {
        fn clone(_: *const ()) -> RawWaker {
            raw()
        }
        fn noop(_: *const ()) {}
        static VT: RawWakerVTable = RawWakerVTable::new(clone, noop, noop, noop);
        RawWaker::new(std::ptr::null(), &VT)
    }
    let w = unsafe { Waker::from_raw(raw()) }; // test helper: a waker that does nothing; its vtable functions ignore the (null) data pointer
    let mut cx = Context::from_waker(&w);
    let mut f = Box::pin(f);
    loop {
        if let Poll::Ready(v) = f.as_mut().poll(&mut cx) {
            return v;
        }
    }
}

// ---- the medium itself --------------------------------------------------------------------------

#[test]
fn write_read_trim_and_pooling() {
    let mut m = RamMedia::with_blocks(64);
    let page = vec![0xA5u8; PAGE_SIZE];
    assert_eq!(block_on(m.write(3, &page, 100)), Ok(100), "zero latency by default");
    assert!(m.is_mapped(3) && m.lookup(3) == Some(3) && !m.is_mapped(4));
    assert_eq!(m.valid_pages(), 1);
    let mut out = vec![0u8; PAGE_SIZE];
    let (t, r) = block_on(m.read(3, &mut out, 200));
    assert_eq!((t, r), (200, Ok(())));
    assert_eq!(out, page);
    // unmapped reads are zeros
    out.fill(0xFF);
    assert_eq!(block_on(m.read(4, &mut out, 0)).1, Ok(()));
    assert!(out.iter().all(|&b| b == 0));
    // trim returns the slot; rewriting reuses it
    m.trim(3);
    assert!(!m.is_mapped(3));
    assert_eq!(m.valid_pages(), 0);
    block_on(m.write(9, &page, 0)).unwrap();
    assert_eq!(m.valid_pages(), 1);
    // out of range
    assert!(block_on(m.write(64, &page, 0)).is_err());
    assert!(block_on(m.read(64, &mut out, 0)).1.is_err());
}

#[test]
fn a_short_write_zero_fills_and_timing_is_added() {
    let mut m = RamMedia::with_blocks(8).with_timing(RamTiming { read_ns: 7, write_ns: 11 });
    assert_eq!(block_on(m.write(0, &[1, 2, 3], 1000)), Ok(1011));
    let mut out = vec![9u8; PAGE_SIZE];
    assert_eq!(block_on(m.read(0, &mut out, 2000)), (2007, Ok(())));
    assert_eq!(&out[..4], &[1, 2, 3, 0]);
    assert!(out[3..].iter().all(|&b| b == 0));
}

#[test]
fn format_and_power_cycle_policy() {
    let page = vec![1u8; PAGE_SIZE];
    let mut m = RamMedia::with_blocks(16);
    block_on(m.write(1, &page, 0)).unwrap();
    assert_eq!(block_on(m.format_namespace(5, true)), 5);
    assert_eq!(m.valid_pages(), 0);
    // volatile by default: the data is gone after a power cycle
    block_on(m.write(1, &page, 0)).unwrap();
    let m: Box<dyn Media> = Box::new(m).power_cycle();
    assert!(!m.is_mapped(1));
    // persistent: it survives
    let mut p = RamMedia::with_blocks(16).persistent(true);
    block_on(p.write(2, &page, 0)).unwrap();
    let p: Box<dyn Media> = Box::new(p).power_cycle();
    assert!(p.is_mapped(2) && p.valid_pages() == 1);
}

#[test]
fn counters_and_free_space() {
    let page = vec![0u8; PAGE_SIZE];
    let mut m = RamMedia::with_blocks(PAGES_PER_BLOCK * 4);
    assert_eq!(m.free_blocks(), 4);
    for l in 0..PAGES_PER_BLOCK as u32 {
        block_on(m.write(l, &page, 0)).unwrap();
    }
    assert_eq!(m.free_blocks(), 3);
    assert_eq!((m.stats().host_writes, m.nand_stats().page_progs), (PAGES_PER_BLOCK as u64, PAGES_PER_BLOCK as u64), "write amplification is exactly 1");
    assert!(!m.bg_needed());
    assert_eq!(block_on(m.background(0)), None);
    m.stats_reset();
    assert_eq!(m.stats().host_writes, 0);
}

// ---- the drive over it ---------------------------------------------------------------------------

#[test]
fn the_drive_reads_what_it_wrote() {
    let ssd = Ssd::new_ram();
    run(&ssd, async {
        let hb = ssd.host_alloc(8 * PAGE_SIZE);
        ssd.host_fill(hb, 8 * PAGE_SIZE, 0x42);
        assert_eq!(ssd.write(100, 8, hb).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        ssd.host_fill(hb, 8 * PAGE_SIZE, 0);
        assert_eq!(ssd.read(100, 8, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, 8 * PAGE_SIZE).iter().all(|&b| b == 0x42));
        assert_eq!(ssd.trim(100, 8).await, Status::Success);
        ssd.quiesce().await;
        assert_eq!(ssd.read(100, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0), "trimmed blocks read as zeros");
    });
    assert_eq!(ssd.ftl.get().stats().gc_runs, 0, "no garbage collection on a RAM disk");
}

#[test]
fn a_power_cycle_over_a_volatile_ram_disk_loses_the_data_and_a_persistent_one_keeps_it() {
    for persistent in [false, true] {
        let ssd = Ssd::with_media(RamMedia::new().persistent(persistent).boxed(), NvmeVersion::default());
        run(&ssd, async {
            let hb = ssd.host_alloc(PAGE_SIZE);
            ssd.host_fill(hb, PAGE_SIZE, 0x6B);
            assert_eq!(ssd.write(5, 1, hb).await, Status::Success);
            assert_eq!(ssd.flush().await, Status::Success);
            ssd.quiesce().await;
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let hb = ssd.host_alloc(PAGE_SIZE);
            ssd.host_fill(hb, PAGE_SIZE, 0xEE);
            assert_eq!(ssd.read(5, 1, hb).await, Status::Success);
            let kept = ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x6B);
            let zero = ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0);
            assert_eq!((persistent, kept, zero), (persistent, persistent, !persistent));
        });
    }
}

#[test]
fn identify_reports_the_ram_capacity() {
    let ssd = Ssd::new_ram();
    run(&ssd, async {
        let ns = ssd.identify_namespace(NSID).await.unwrap();
        assert!(ns.nsze > 0);
    });
}
