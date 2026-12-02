//! Planes: the blocks of a die are split over its planes, and the FTL stripes writes over (die, plane) lanes.  The tests hold for any `PLANES`
//! (1 is the single-plane model), so they run with and without the `planes-2` / `planes-4` features.
//!
//! Run:  cargo test --release --features sim --test planes_tests
//!       cargo test --release --features sim,planes-2 --test planes_tests

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::ftl::Ftl;
use ssd_dma_fw_embassy::nand::{gb_to_die, gb_to_plane, Nand};

mod common;
use common::bo;

fn page(b: u8) -> Vec<u8> {
    vec![b; PAGE_SIZE]
}

#[test]
fn planes_partition_the_blocks_of_a_die() {
    let mut n = vec![0usize; NUM_DIES * PLANES];
    for gb in 0..TOTAL_BLOCKS {
        assert!(gb_to_plane(gb) < PLANES);
        n[gb_to_die(gb) * PLANES + gb_to_plane(gb)] += 1;
    }
    assert!(n.iter().all(|&c| c == BLOCKS_PER_DIE / PLANES), "{n:?}");
    // neighbouring blocks are on different planes (when there is more than one)
    if PLANES > 1 {
        assert_ne!(gb_to_plane(0), gb_to_plane(1));
    }
    assert_eq!(NUM_LANES, NUM_DIES * PLANES);
}

#[test]
fn consecutive_writes_visit_every_lane() {
    let mut f = Ftl::new(Nand::new(3, 0));
    let mut lanes = std::collections::BTreeSet::new();
    let mut seen = Vec::new();
    for lba in 0..(NUM_LANES * 2) as u32 {
        bo(f.write(lba, &page(lba as u8))).unwrap();
        let ppn = f.lookup(lba).unwrap();
        let gb = ppn as usize / PAGES_PER_BLOCK;
        let lane = (gb_to_die(gb), gb_to_plane(gb));
        seen.push(lane);
        lanes.insert(lane);
    }
    assert_eq!(lanes.len(), NUM_LANES, "{seen:?}");
    // the first NUM_DIES writes use different dies; planes change only after every die has had one
    let first: std::collections::BTreeSet<_> = seen[..NUM_DIES].iter().map(|l| l.0).collect();
    assert_eq!(first.len(), NUM_DIES, "{seen:?}");
    for d in 0..NUM_DIES {
        assert_eq!(seen[d].1, seen[0].1, "the first round stays on one plane: {seen:?}");
    }
}

#[test]
fn data_survives_garbage_collection_and_a_remount_with_planes() {
    let mut f = Ftl::new(Nand::new(9, 0));
    let span = 200u32;
    // overwrite the same LBAs many times so GC and wear levelling run on every plane
    for round in 0..40u32 {
        for lba in 0..span {
            let v = (lba as u8).wrapping_add(round as u8);
            bo(f.write(lba, &page(v))).unwrap();
        }
    }
    assert!(f.stats.gc_runs > 0, "GC ran");
    let check = |f: &mut Ftl<Nand>| {
        for lba in 0..span {
            let mut b = page(0);
            bo(f.read(lba, &mut b)).unwrap();
            assert!(b.iter().all(|&x| x == (lba as u8).wrapping_add(39)), "lba {lba}");
        }
    };
    check(&mut f);
    let mut f = Ftl::new(f.into_nand());
    f.rebuild();
    check(&mut f);
}

#[test]
fn erase_counts_stay_even_across_planes() {
    let mut f = Ftl::new(Nand::new(11, 0));
    for round in 0..60u32 {
        for lba in 0..300u32 {
            bo(f.write(lba, &page(round as u8))).unwrap();
        }
    }
    let (lo, hi, _) = f.erase_spread();
    assert!(hi - lo <= WL_DELTA + 4, "wear levelling holds the spread with {PLANES} plane(s): {lo}..{hi}");
}
