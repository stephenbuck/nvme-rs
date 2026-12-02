//! Factory and grown bad blocks: the marker scan, the table on flash, the refusal to erase a bad block, and an FTL running on top.
//!
//! Run:  cargo test --release --features sim --test bbt_tests

use ssd_dma_fw_embassy::bbt::*;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::ftl::Ftl;
use ssd_dma_fw_embassy::nand::{Nand, NandStatus};
use ssd_dma_fw_embassy::nand_driver::NandDriver;

mod common;
use common::bo;

fn attach(n: Nand, t: u64) -> (BbtNand<Nand>, u64) {
    bo(BbtNand::attach(n, t)).expect("attach")
}

#[test]
fn the_markers_are_scanned_once_and_the_table_is_written() {
    let n = Nand::new(7, 6);
    let marked: Vec<usize> = (0..TOTAL_BLOCKS).filter(|&g| n.block_marker(g) != 0xFF).collect();
    assert_eq!(marked.len(), 6);
    let (bb, t) = attach(n, 1_000_000);
    assert!(!bb.bbt.loaded);
    assert_eq!(bb.bbt.markers_scanned as usize, TOTAL_BLOCKS);
    assert_eq!((bb.bbt.factory_bad, bb.bbt.grown_bad, bb.bbt.reserved), (6, 0, 2));
    assert!(t >= 1_000_000 + 2 * BLOCKS_PER_DIE as u64 * T_READ_NS, "the scan takes time: {t}");
    for g in 0..TOTAL_BLOCKS {
        assert_eq!(bb.kind(g) == FACTORY, marked.contains(&g));
        assert_eq!(bb.is_bad(g), bb.kind(g) != GOOD);
    }
    // the reserved blocks are the last good blocks of die 0 and are not the FTL's
    let res: Vec<usize> = (0..TOTAL_BLOCKS).filter(|&g| bb.kind(g) == RESERVED).collect();
    assert!(res.iter().all(|&g| g < BLOCKS_PER_DIE) && bb.is_bad(res[0]) && bb.is_bad(res[1]));
    assert_eq!(bb.stats().bad_blocks as usize, 6 + 2);
}

#[test]
fn the_next_start_reads_the_table_instead_of_scanning() {
    let (bb, _) = attach(Nand::new(7, 6), 0);
    let tab: Vec<u8> = (0..TOTAL_BLOCKS).map(|g| bb.kind(g)).collect();
    let mut nand = bb.inner;
    nand.reset_timing();
    let (bb2, t) = attach(nand, 5_000);
    assert!(bb2.bbt.loaded);
    assert_eq!(bb2.bbt.markers_scanned, 0);
    assert_eq!(t, 5_000, "reading the table costs no flash time here: nothing is scanned");
    assert_eq!((0..TOTAL_BLOCKS).map(|g| bb2.kind(g)).collect::<Vec<_>>(), tab);
}

#[test]
fn a_block_marked_bad_is_never_erased() {
    let (mut bb, _) = attach(Nand::new(7, 6), 0);
    let g = (0..TOTAL_BLOCKS).find(|&g| bb.kind(g) == FACTORY).unwrap();
    let erases = bb.inner.stats().block_erases;
    let (_, st) = bo(bb.erase(g, 10));
    assert_eq!(st, NandStatus::BadBlock);
    assert_eq!(bb.inner.stats().block_erases, erases, "the flash was not touched");
    assert_eq!(bb.bbt.erases_refused, 1);
    assert_eq!(bb.inner.block_marker(g), 0x00, "the factory marker is still there");
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_grown_bad_block_is_recorded_and_stays_bad() {
    let (mut bb, t) = attach(Nand::new(7, 2), 0);
    let g = (0..BLOCKS_PER_DIE).find(|&g| bb.kind(g) == GOOD).unwrap();
    let v0 = bb.bbt.version;
    let t1 = bo(bb.record_grown(g, t)).unwrap();
    assert!(t1 > t && bb.bbt.version == v0 + 1 && bb.kind(g) == GROWN && bb.bbt.grown_bad == 1);
    assert_eq!(bb.inner.block_marker(g), 0xF0, "the marker is written into the block");
    let mut nand = bb.inner;
    nand.reset_timing();
    let (bb2, _) = attach(nand, 0);
    assert!(bb2.bbt.loaded && bb2.kind(g) == GROWN && bb2.is_bad(g));
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_cut_during_a_table_update_leaves_a_valid_table() {
    let mut saw_old = false;
    let mut saw_new = false;
    for k in 0..40u64 {
        let (mut bb, t) = attach(Nand::new(9, 3), 0);
        let g = (0..BLOCKS_PER_DIE).find(|&g| bb.kind(g) == GOOD).unwrap();
        let done = bo(bb.record_grown(g, t)).unwrap();
        let cut = t + k * (done - t) * 12 / 10 / 40;
        let mut nand = bb.inner;
        nand.power_cut(cut);
        nand.reset_timing();
        let (bb2, _) = attach(nand, 0);
        assert!(bb2.bbt.loaded, "cut {k}: the table is found");
        match bb2.kind(g) {
            GOOD => saw_old = true,
            GROWN => saw_new = true,
            x => panic!("block kind {x}"),
        }
        assert_eq!(bb2.bbt.factory_bad, 3);
    }
    assert!(saw_old && saw_new, "the sweep covers both sides of the update");
}

#[test]
fn the_table_rolls_over_into_the_other_block() {
    let (mut bb, mut t) = attach(Nand::new(11, 2), 0);
    let blocks: Vec<usize> = (0..TOTAL_BLOCKS).filter(|&g| bb.kind(g) == GOOD).take(PAGES_PER_BLOCK + 10).collect();
    for &g in &blocks {
        t = bo(bb.record_grown(g, t)).unwrap();
    }
    assert!(bb.bbt.table_writes as usize > PAGES_PER_BLOCK, "more table pages than one block holds");
    let mut nand = bb.inner;
    nand.reset_timing();
    let (bb2, _) = attach(nand, 0);
    assert!(bb2.bbt.loaded);
    assert!(blocks.iter().all(|&g| bb2.kind(g) == GROWN), "every update survived the roll-over");
    assert_eq!(bb2.bbt.version as usize, 1 + blocks.len());
}

#[test]
fn a_die_with_too_few_good_blocks_is_refused() {
    let mut n = Nand::new(1, 0);
    for g in BLOCKS_PER_DIE..BLOCKS_PER_DIE + BLOCKS_PER_DIE / 3 {
        n.mark_block_bad(g);
    }
    match bo(BbtNand::attach(n, 0)) {
        Err(BbtError::TooManyBad { die: 1, good }) => assert!(good * 100 < BLOCKS_PER_DIE * MIN_GOOD_PERCENT),
        Err(e) => panic!("{e:?}"),
        Ok(_) => panic!("accepted a die with a third of its blocks bad"),
    }
}

#[test]
fn an_ftl_on_top_never_touches_a_bad_block_and_remounts() {
    let (bb, t0) = attach(Nand::new(5, 8), 0);
    let bad: Vec<usize> = (0..TOTAL_BLOCKS).filter(|&g| bb.is_bad(g)).collect();
    assert_eq!(bad.len(), 8 + 2);
    let mut ftl = Ftl::new(bb);
    let mut x = 99u64;
    let mut t = t0 + 1_000_000;
    let mut want = vec![0u64; 1500];
    bo(async {
        for i in 0..6000u64 {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let lba = (x % 1500) as u32;
            let page = vec![(i % 251) as u8 + 1; PAGE_SIZE];
            t = t.max(ftl.write(lba, &page, t).await.unwrap()) + 1;
            want[lba as usize] = i % 251 + 1;
            if i % 40 == 39 {
                while ftl.bg_needed() && ftl.background(t).await.is_some() {}
            }
        }
        // no mapped page lives in a bad block
        for lba in 0..1500u32 {
            if let Some(p) = ftl.lookup(lba) {
                assert!(!bad.contains(&(p as usize / PAGES_PER_BLOCK)), "lba {lba} in a bad block");
            }
        }
        assert_eq!(ftl.nand.bbt.erases_refused, 0, "the FTL never asked to erase a bad block");
        for g in bad.iter().filter(|&&g| ftl.nand.kind(g) != RESERVED) {
            assert_eq!(ftl.nand.inner.pe_cycles(*g), 0, "bad block {g} was erased");
        }
        let mut nand = ftl.into_nand();
        nand.power_cut(t + 1_000_000);
        nand.reset_timing();
        let (bb2, _) = BbtNand::attach(nand.inner, 0).await.unwrap();
        assert!(bb2.bbt.loaded);
        let mut f2 = Ftl::new(bb2);
        f2.mount().await;
        let mut buf = vec![0u8; PAGE_SIZE];
        let mut ok = 0;
        for lba in 0..1500u32 {
            f2.peek(lba, &mut buf).await;
            if want[lba as usize] != 0 && buf[0] as u64 == want[lba as usize] {
                ok += 1;
            }
        }
        assert!(ok > 1400, "{ok} of the written blocks came back");
    });
}
