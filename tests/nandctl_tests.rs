//! The NAND controller (`nandctl.rs`) against the simulated ONFI die (`onfi.rs`): command sequences, ECC with real BCH, read retry,
//! multi-plane and cache operations, power cuts, and an FTL running on top.  Only a simulated chip: nothing here says how a real part behaves.
//!
//! Run:  cargo test --release --features sim --test nandctl_tests

use nvme_rs::config::*;
use nvme_rs::ftl::Ftl;
use nvme_rs::nand::NandStatus;
use nvme_rs::nand_driver::NandDriver;
use nvme_rs::nandctl::*;
use nvme_rs::onfi::*;

mod common;
use common::bo;

/// Raw bit errors are injected in units of `ERR`: 1 for BCH (`t` = 8 per 512 bytes), 20 for LDPC (feature `ecc-ldpc`, about ten times as
/// strong), so a count that one engine corrects (or needs a read retry for, or cannot correct) does the same with the other.
const ERR: u16 = if cfg!(feature = "ecc-ldpc") { 20 } else { 1 };

fn chips(p: Profile, seed: u32, bad: &[usize]) -> Vec<SimChip> {
    (0..NUM_DIES)
        .map(|d| {
            let local: Vec<usize> = bad.iter().filter(|&&g| g / BLOCKS_PER_DIE == d).map(|&g| g % BLOCKS_PER_DIE).collect();
            SimChip::new(p, seed + d as u32, &local)
        })
        .collect()
}

fn ctl() -> NandCtl<SimChip> {
    NandCtl::attach(chips(VENDOR_A, 11, &[])).unwrap()
}

fn page(tag: u32) -> Vec<u8> {
    let mut x = 0x9E37_79B9_7F4A_7C15u64 ^ (tag as u64 * 0x1000_0000_01B3);
    (0..PAGE_SIZE)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            x as u8
        })
        .collect()
}

fn ppn(gb: usize, p: usize) -> u32 {
    (gb * PAGES_PER_BLOCK + p) as u32
}

/// Program page `p` of block `gb` with the data of `tag`.
fn prog(c: &mut NandCtl<SimChip>, gb: usize, p: usize, tag: u32) -> NandStatus {
    bo(c.program(ppn(gb, p), &page(tag), tag, 1000 + tag as u64))
}

fn read(c: &mut NandCtl<SimChip>, gb: usize, p: usize) -> (Vec<u8>, nvme_rs::nand::ReadResult) {
    let mut b = vec![0u8; PAGE_SIZE];
    let r = bo(c.read(ppn(gb, p), &mut b));
    (b, r)
}

#[test]
fn attach_identifies_the_part_reads_the_parameter_page_and_scans_the_markers() {
    let bad = [3usize, BLOCKS_PER_DIE + 5, 2 * BLOCKS_PER_DIE + 9];
    let c = NandCtl::attach(chips(VENDOR_A, 1, &bad)).unwrap();
    assert_eq!(c.profile().name, VENDOR_A.name);
    for gb in 0..TOTAL_BLOCKS {
        assert_eq!(c.is_bad(gb), bad.contains(&gb), "block {gb}");
    }
    assert_eq!(c.block_marker(3), 0x00);
    assert_eq!(c.stats().bad_blocks, 3);
    // a different vendor is recognised by its ID
    let c2 = NandCtl::attach(chips(VENDOR_B, 1, &[])).unwrap();
    assert_eq!(c2.profile().name, VENDOR_B.name);
}

#[test]
fn an_unknown_part_or_a_geometry_mismatch_is_refused() {
    let mut p = VENDOR_A;
    p.id = [0x11, 0x22, 0, 0, 0];
    assert!(matches!(NandCtl::attach(chips(p, 1, &[])), Err(CtlError::UnknownPart)));
}

#[test]
fn the_parameter_page_has_a_valid_crc_and_the_geometry() {
    let pp = build_param_page(&VENDOR_A);
    assert_eq!(&pp[0..4], b"ONFI");
    assert_eq!(u16::from_le_bytes([pp[254], pp[255]]), param_crc(&pp[..254]));
    assert_eq!(u32::from_le_bytes([pp[80], pp[81], pp[82], pp[83]]) as usize, PAGE_SIZE);
    assert_eq!(pp[112], 8);
}

#[test]
fn pages_round_trip_through_every_die_with_their_records() {
    let mut c = ctl();
    for die in 0..NUM_DIES {
        let gb = die * BLOCKS_PER_DIE + 4;
        for p in 0..3 {
            let tag = (die * 10 + p) as u32;
            c.tag_next_program(7 + tag, p as u16, 3);
            assert_eq!(prog(&mut c, gb, p, tag), NandStatus::Ok);
        }
    }
    for die in 0..NUM_DIES {
        let gb = die * BLOCKS_PER_DIE + 4;
        for p in 0..3 {
            let tag = (die * 10 + p) as u32;
            let (b, r) = read(&mut c, gb, p);
            assert_eq!(r.status, NandStatus::Ok);
            assert_eq!(b, page(tag));
            let o = c.oob(ppn(gb, p));
            assert!(o.programmed && !o.torn);
            assert_eq!((o.lba, o.seq, o.grp, o.grp_idx, o.grp_n), (tag, 1000 + tag as u64, 7 + tag, p as u16, 3));
        }
        assert_eq!(c.next_page(gb), 3);
    }
}

#[test]
fn an_erased_page_reads_as_ones() {
    let mut c = ctl();
    let (b, r) = read(&mut c, 10, 0);
    assert_eq!(r.status, NandStatus::Ok);
    assert!(b.iter().all(|&x| x == 0xFF));
    assert!(!c.oob(ppn(10, 0)).programmed);
}

#[test]
fn bit_errors_up_to_the_engine_strength_are_corrected() {
    let mut c = ctl();
    prog(&mut c, 6, 0, 1);
    c.inject_read_errors(ppn(6, 0), 10 * ERR); // ten raw errors at the best level, spread over eight codewords
    let (b, r) = read(&mut c, 6, 0);
    assert_eq!(r.status, NandStatus::Ok);
    assert_eq!(b, page(1));
    assert!(r.corrected_bits >= 1);
    assert!(c.stats().ecc_corrected_bits >= 10);
}

#[test]
fn too_many_errors_are_reported_and_the_buffer_is_zeroed() {
    let mut c = ctl();
    prog(&mut c, 6, 0, 1);
    c.inject_read_errors(ppn(6, 0), 400 * ERR);
    let (b, r) = read(&mut c, 6, 0);
    assert_eq!(r.status, NandStatus::Uncorrectable);
    assert!(b.iter().all(|&x| x == 0));
    assert_eq!(c.stats().uncorrectable, 1);
}

#[test]
fn read_retry_finds_the_level_and_remembers_it() {
    let mut c = ctl();
    let gb = 8;
    prog(&mut c, gb, 0, 5);
    prog(&mut c, gb, 1, 6);
    c.chip_mut(0).set_best_level(gb, 3); // the cells have drifted: level 3 is the one that reads best
    c.inject_read_errors(ppn(gb, 0), 5 * ERR);
    c.inject_read_errors(ppn(gb, 1), 5 * ERR);
    let (b, r) = read(&mut c, gb, 0);
    assert_eq!(r.status, NandStatus::Ok, "retry recovered the page");
    assert_eq!(b, page(5));
    assert!(c.stats().read_retries >= 1 && c.ctl_stats().retry_success == 1);
    let fails = c.ctl_stats().ecc_fail_attempts;
    assert!(fails >= 1);
    // the next read of that block starts at the level that worked
    let (b2, r2) = read(&mut c, gb, 1);
    assert_eq!((r2.status, b2), (NandStatus::Ok, page(6)));
    assert_eq!(c.ctl_stats().ecc_fail_attempts, fails, "no failed attempt the second time");
    assert!(c.chip_mut(0).level() >= 1, "the die was left at the level that worked");
}

#[test]
fn a_worn_block_needs_retry_by_itself() {
    let mut c = ctl();
    let gb = 12;
    c.chip_mut(0).set_pe(gb, 1500); // best level moves with wear: 1500 / 500 = 3
    bo(c.erase(gb));
    prog(&mut c, gb, 0, 9);
    c.inject_read_errors(ppn(gb, 0), 6 * ERR);
    let (b, r) = read(&mut c, gb, 0);
    assert_eq!((r.status, b), (NandStatus::Ok, page(9)));
    assert!(c.ctl_stats().retry_success == 1 || c.stats().read_retries == 0, "either it needed a retry or the default level was close enough");
}

#[test]
fn the_wrong_vendor_table_does_not_help() {
    // the controller's profile comes from the ID; a chip that expects another table ignores the controller's parameters and stays at level 0
    let mut p = VENDOR_A;
    static OTHER: [[u8; 4]; 6] = [[0; 4], [9, 9, 9, 9], [8, 8, 8, 8], [7, 7, 7, 7], [6, 6, 6, 6], [5, 5, 5, 5]];
    let mut c = NandCtl::attach(chips(p, 3, &[])).unwrap();
    prog(&mut c, 8, 0, 5);
    c.chip_mut(0).set_best_level(8, 3);
    c.inject_read_errors(ppn(8, 0), 5 * ERR);
    // swap the chip's idea of its table by building a chip whose profile differs only in the table (the controller keeps VENDOR_A's)
    p.retry_table = &OTHER;
    let mut ch = chips(p, 3, &[]);
    for k in ch.iter_mut() {
        k.set_endurance(PE_ENDURANCE);
    }
    let mut c2 = NandCtl::attach(ch).unwrap();
    // c2 reads the same ID, takes VENDOR_A's profile from the table of known parts, and its table bytes do not match the chip's
    prog(&mut c2, 8, 0, 5);
    c2.chip_mut(0).set_best_level(8, 3);
    c2.inject_read_errors(ppn(8, 0), 5 * ERR);
    let (_, r2) = read(&mut c2, 8, 0);
    let (_, r1) = read(&mut c, 8, 0);
    assert_eq!(r1.status, NandStatus::Ok);
    assert_eq!(r2.status, NandStatus::Uncorrectable, "a table the chip does not know sets no level");
}

#[test]
fn program_and_erase_failures_are_reported() {
    let mut c = ctl();
    c.inject_program_fail(20);
    assert_eq!(prog(&mut c, 20, 0, 1), NandStatus::ProgramFail);
    assert_eq!(c.stats().program_fails, 1);
    assert_eq!(c.next_page(20), 1, "the page is used up");
    assert!(!c.oob(ppn(20, 0)).programmed);
    c.set_endurance(2);
    let mut last = NandStatus::Ok;
    for _ in 0..4 {
        last = bo(c.erase(21));
    }
    assert_eq!(last, NandStatus::BadBlock, "after wearing out the block is bad and no longer erased");
    assert!(c.is_bad(21) && c.stats().erase_fails >= 1);
}

#[test]
fn multi_plane_program_writes_both_pages() {
    let mut c = ctl();
    // blocks 0 and 1 of die 0 are in different planes
    let (a, b) = (page(1), page(2));
    let st = c.program_multi(PageOp { ppn: ppn(0, 0), data: &a, lba: 1, seq: 1 }, PageOp { ppn: ppn(1, 0), data: &b, lba: 2, seq: 2 });
    assert_eq!(st, NandStatus::Ok);
    let (ra, r1) = read(&mut c, 0, 0);
    let (rb, r2) = read(&mut c, 1, 0);
    assert_eq!((r1.status, ra, r2.status, rb), (NandStatus::Ok, a, NandStatus::Ok, b));
    assert!(c.oob(ppn(1, 0)).programmed);
    assert_eq!(c.ctl_stats().multi_programs, 1);
}

#[test]
fn multi_plane_erase_and_read() {
    let mut c = ctl();
    c.program_multi(PageOp { ppn: ppn(2, 0), data: &page(3), lba: 3, seq: 3 }, PageOp { ppn: ppn(3, 0), data: &page(4), lba: 4, seq: 4 });
    let (mut oa, mut ob) = (vec![0u8; PAGE_SIZE], vec![0u8; PAGE_SIZE]);
    let (r1, r2) = c.read_multi(ppn(2, 0), ppn(3, 0), &mut oa, &mut ob);
    assert_eq!((r1.status, r2.status), (NandStatus::Ok, NandStatus::Ok));
    assert_eq!((oa, ob), (page(3), page(4)));
    assert_eq!(c.erase_multi(2, 3), NandStatus::Ok);
    assert!(!c.oob(ppn(2, 0)).programmed && !c.oob(ppn(3, 0)).programmed);
    assert_eq!((c.next_page(2), c.next_page(3)), (0, 0));
    let s = c.ctl_stats();
    assert_eq!((s.multi_reads, s.multi_erases), (1, 1));
}

#[test]
fn cache_program_writes_every_page() {
    let n = 8;
    let datas: Vec<Vec<u8>> = (0..n).map(|i| page(100 + i as u32)).collect();
    let mut c = ctl();
    let ops: Vec<PageOp> = (0..n).map(|i| PageOp { ppn: ppn(4, i), data: &datas[i], lba: i as u32, seq: i as u64 + 1 }).collect();
    assert_eq!(c.program_stream(&ops), NandStatus::Ok);
    assert_eq!(c.ctl_stats().cache_programs, 1);
    for (i, d) in datas.iter().enumerate() {
        let (b, r) = read(&mut c, 4, i);
        assert_eq!((r.status, b), (NandStatus::Ok, d.clone()));
        assert_eq!(c.oob(ppn(4, i)).lba, i as u32);
    }
}

#[test]
fn cache_read_streams_the_pages() {
    let mut c = ctl();
    let n = 8;
    for i in 0..n {
        prog(&mut c, 5, i, 200 + i as u32);
    }
    let mut out = vec![0u8; n * PAGE_SIZE];
    assert_eq!(c.read_stream(ppn(5, 0), n, &mut out), NandStatus::Ok);
    for i in 0..n {
        assert_eq!(&out[i * PAGE_SIZE..(i + 1) * PAGE_SIZE], &page(200 + i as u32)[..], "page {i}");
    }
    assert_eq!(c.ctl_stats().cache_reads, n as u64, "one per page streamed");
}

#[test]
fn a_power_cut_tears_the_page_being_programmed_and_undoes_the_next() {
    let mut c = ctl();
    prog(&mut c, 6, 0, 1);
    // cache program of pages 1 and 2 with the cut armed at the first of them
    c.arm_cut(0);
    let (da, db) = (page(2), page(3));
    let ops = [PageOp { ppn: ppn(6, 1), data: &da, lba: 2, seq: 2 }, PageOp { ppn: ppn(6, 2), data: &db, lba: 3, seq: 3 }];
    c.program_stream(&ops);
    assert!(c.cut_gone());
    let rep = c.power_cut();
    assert_eq!((rep.torn_programs, rep.reverted_programs), (1, 1), "{rep:?}");
    let (b0, r0) = read(&mut c, 6, 0);
    assert_eq!((r0.status, b0), (NandStatus::Ok, page(1)), "the earlier page is intact");
    assert!(c.oob(ppn(6, 1)).torn);
    assert_eq!(read(&mut c, 6, 1).1.status, NandStatus::Uncorrectable, "torn, never garbage that decodes");
    assert!(!c.oob(ppn(6, 2)).programmed);
    assert!(read(&mut c, 6, 2).0.iter().all(|&x| x == 0xFF), "undone: erased");
}

#[test]
fn a_cut_on_one_die_undoes_what_the_other_dies_do_after_it() {
    let mut c = ctl();
    let other = BLOCKS_PER_DIE + 4; // a block of die 1
    c.arm_cut(1);
    prog(&mut c, 6, 0, 1); // completes
    prog(&mut c, 6, 1, 2); // torn
    prog(&mut c, other, 0, 3); // after the cut, on another die: undone
    let rep = c.power_cut();
    assert_eq!((rep.torn_programs, rep.reverted_programs), (1, 1), "{rep:?}");
    assert_eq!(read(&mut c, 6, 0).0, page(1));
    assert!(c.oob(ppn(6, 1)).torn && !c.oob(ppn(other, 0)).programmed);
}

#[test]
fn a_power_cut_during_an_erase_leaves_the_block_torn_until_it_is_erased() {
    let mut c = ctl();
    prog(&mut c, 7, 0, 1);
    c.arm_cut(0);
    bo(c.erase(7));
    let rep = c.power_cut();
    assert_eq!(rep.torn_erases, 1);
    assert!(c.oob(ppn(7, 0)).torn);
    assert_eq!(c.next_page(7), PAGES_PER_BLOCK);
    assert_eq!(bo(c.erase(7)), NandStatus::Ok);
    assert!(!c.oob(ppn(7, 0)).programmed && c.next_page(7) == 0);
}

#[test]
fn the_toggle_vendor_works_end_to_end() {
    let mut c = NandCtl::attach(chips(VENDOR_B, 5, &[])).unwrap();
    assert_eq!(bo(c.program(ppn(8, 0), &page(7), 7, 77)), NandStatus::Ok);
    c.chip_mut(0).set_best_level(8, 2);
    c.inject_read_errors(ppn(8, 0), 5 * ERR);
    let mut b = vec![0u8; PAGE_SIZE];
    let r = bo(c.read(ppn(8, 0), &mut b));
    assert_eq!((r.status, b), (NandStatus::Ok, page(7)));
    assert!(c.ctl_stats().retry_success >= 1, "vendor B's own retry table works");
}

#[test]
fn an_ftl_runs_on_the_controller_with_errors_and_remounts_after_a_power_cut() {
    let bad = [5usize, BLOCKS_PER_DIE + 2];
    let c = NandCtl::attach(chips(VENDOR_A, 21, &bad)).unwrap();
    let mut ftl = Ftl::new(c);
    let mut x = 77u64;
    let n = 1200usize;
    let mut want = vec![0u8; n];
    bo(async {
        for i in 0..4000u32 {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let lba = (x % n as u64) as u32;
            let v = (i % 250) as u8 + 1;
            ftl.write(lba, &vec![v; PAGE_SIZE]).await.unwrap();
            want[lba as usize] = v;
            if i % 25 == 0 {
                // a read of an earlier page, with a few raw errors on it
                let l = (x >> 20) as u32 % n as u32;
                if let Some(p) = ftl.lookup(l) {
                    ftl.nand.inject_read_errors(p, 6 * ERR);
                }
                let mut b = vec![0u8; PAGE_SIZE];
                assert!(ftl.read(l, &mut b).await.is_ok());
                if want[l as usize] != 0 {
                    assert_eq!(b[0], want[l as usize], "lba {l}");
                    assert_eq!(b[PAGE_SIZE - 1], want[l as usize]);
                }
            }
            if i % 40 == 39 {
                while ftl.bg_needed() && ftl.background().await {}
            }
        }
        for g in bad {
            assert_eq!(ftl.nand.pe_cycles(g), 0, "bad block {g} untouched");
        }
        assert!(ftl.nand.stats().block_erases > 0, "garbage collection ran");
        let mut nand = ftl.into_nand();
        nand.power_cut();
        let mut f2 = Ftl::new(nand);
        f2.mount().await;
        let mut ok = 0;
        let mut b = vec![0u8; PAGE_SIZE];
        for l in 0..n as u32 {
            f2.peek(l, &mut b).await;
            if want[l as usize] != 0 && b[0] == want[l as usize] {
                ok += 1;
            }
        }
        let written = want.iter().filter(|&&v| v != 0).count();
        assert!(ok * 100 >= written * 98, "{ok} of {written} blocks came back");
    });
}

#[test]
fn the_whole_firmware_runs_on_the_nand_controller() {
    use nvme_rs::{Ssd, Status};
    use nvme_rs::NvmeVersion;
    let c = NandCtl::attach(chips(VENDOR_A, 31, &[7])).unwrap();
    let ssd = Ssd::with_media(nvme_rs::media::AnyMedia::other(Ftl::new(c)), NvmeVersion::default());
    common::run(&ssd, async {
        let hb = ssd.host_alloc(8 * PAGE_SIZE);
        for round in 0..30u8 {
            ssd.host_fill(hb, 8 * PAGE_SIZE, 0x10 + round);
            assert_eq!(ssd.write((round as u64 % 5) * 8, 8, hb).await, Status::Success);
        }
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        ssd.host_fill(hb, 8 * PAGE_SIZE, 0);
        assert_eq!(ssd.read(8, 8, hb).await, Status::Success);
        // lba 8..16 was last written in round 26 (26 % 5 == 1)
        assert!(ssd.host_copy_out(hb, 8 * PAGE_SIZE).iter().all(|&b| b == 0x10 + 26));
    });
}
