//! Planes: the NAND times each plane of a die on its own, and the FTL stripes writes over (die, plane) lanes.  The tests hold for any `PLANES`
//! (1 is the single-plane model), so they run with and without the `planes-2` / `planes-4` features.
//!
//! Run:  cargo test --release --features sim --test planes_tests
//!       cargo test --release --features sim,planes-2 --test planes_tests

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::ftl::Ftl;
use ssd_dma_fw_embassy::nand::{gb_to_die, gb_to_plane, Nand, NandStatus};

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
fn erases_on_different_planes_overlap_on_the_same_plane_they_queue() {
    let mut n = Nand::new(1, 0);
    // two blocks of die 0: on different planes when there are several, else the same plane
    let (a, b) = (0usize, 1usize);
    let (_, sa) = n.erase(a, 0);
    let (db, sb) = n.erase(b, 0);
    assert_eq!((sa, sb), (NandStatus::Ok, NandStatus::Ok));
    if PLANES > 1 {
        assert_eq!(db, T_ERASE_NS, "a second plane erases at the same time");
    } else {
        assert_eq!(db, 2 * T_ERASE_NS, "one plane: the erases run one after the other");
    }
    // the same plane twice always queues: blocks `PLANES` apart share a plane
    let mut n = Nand::new(1, 0);
    n.erase(0, 0);
    let (d, _) = n.erase(PLANES, 0);
    assert_eq!(d, 2 * T_ERASE_NS);
}

#[test]
fn programs_and_reads_on_different_planes_overlap() {
    let mut n = Nand::new(1, 0);
    // block 0 and block 1 of die 0, page 0 of each
    let (d0, _) = n.program(0, &page(1), 0, 1, 0);
    let (d1, _) = n.program((PAGES_PER_BLOCK) as u32, &page(2), 1, 2, 0);
    let one = d0; // transfer + tPROG of the first
    if PLANES > 1 {
        assert!(d1 < one + T_PROG_NS / 2, "the second plane programs while the first does: {d1} vs {one}");
    } else {
        assert!(d1 >= one + T_PROG_NS, "one plane: the second program waits for the first: {d1} vs {one}");
    }
    // reads of the two pages once both are done
    let t = d0.max(d1);
    let mut buf = page(0);
    let r0 = n.read(0, &mut buf, t);
    let r1 = n.read(PAGES_PER_BLOCK as u32, &mut buf, t);
    assert_eq!((r0.status, r1.status), (NandStatus::Ok, NandStatus::Ok));
    if PLANES > 1 {
        assert!(r1.done < r0.done + T_READ_NS, "the second sense overlaps the first: {} vs {}", r1.done, r0.done);
    } else {
        assert!(r1.done >= r0.done + T_READ_NS, "{} vs {}", r1.done, r0.done);
    }
}

#[test]
fn consecutive_writes_visit_every_lane() {
    let mut f = Ftl::new(Nand::new(3, 0));
    let mut lanes = std::collections::BTreeSet::new();
    let mut seen = Vec::new();
    for lba in 0..(NUM_LANES * 2) as u32 {
        bo(f.write(lba, &page(lba as u8), 0)).unwrap();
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

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_burst_of_writes_is_faster_with_more_planes() {
    let mut f = Ftl::new(Nand::new(3, 0));
    let n = (NUM_LANES * 8) as u32;
    let mut end = 0;
    for lba in 0..n {
        end = end.max(bo(f.write(lba, &page(7), 0)).unwrap());
    }
    // every lane programs n / NUM_LANES pages one after another; the bus transfers are small beside tPROG
    let per_lane = (n as usize / NUM_LANES) as u64;
    let floor = per_lane * T_PROG_NS;
    assert!(end >= floor, "{end} >= {floor}");
    assert!(end < floor + floor / 4, "writes spread over {NUM_LANES} lanes finish in about {per_lane} program times: {end} vs {floor}");
}

#[test]
fn data_survives_garbage_collection_and_a_remount_with_planes() {
    let mut f = Ftl::new(Nand::new(9, 0));
    let span = 200u32;
    let mut t = 0u64;
    // overwrite the same LBAs many times so GC and wear levelling run on every plane
    for round in 0..40u32 {
        for lba in 0..span {
            let v = (lba as u8).wrapping_add(round as u8);
            t = t.max(bo(f.write(lba, &page(v), t)).unwrap());
        }
    }
    assert!(f.stats.gc_runs > 0, "GC ran");
    let check = |f: &mut Ftl<Nand>| {
        for lba in 0..span {
            let mut b = page(0);
            let (_, r) = bo(f.read(lba, &mut b, 0));
            r.unwrap();
            assert!(b.iter().all(|&x| x == (lba as u8).wrapping_add(39)), "lba {lba}");
        }
    };
    check(&mut f);
    let mut nand = f.into_nand();
    nand.reset_timing();
    let mut f = Ftl::new(nand);
    f.rebuild();
    check(&mut f);
}

#[test]
fn erase_counts_stay_even_across_planes() {
    let mut f = Ftl::new(Nand::new(11, 0));
    let mut t = 0u64;
    for round in 0..60u32 {
        for lba in 0..300u32 {
            t = t.max(bo(f.write(lba, &page(round as u8), t)).unwrap());
        }
    }
    let (lo, hi, _) = f.erase_spread();
    assert!(hi - lo <= WL_DELTA + 4, "wear levelling holds the spread with {PLANES} plane(s): {lo}..{hi}");
}
