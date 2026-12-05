//! NVM command set I/O commands beyond Read / Write / Flush / Dataset Management:
//! Write Uncorrectable, Compare, Write Zeroes, Verify and Copy.
//!
//! Run:  cargo test --release --features sim --test nvmcmd_tests


use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::nvmcmd::*;
use nvme_rs::{Op, Ssd, Status};

/// Everything written so far has reached the flash (reads are no longer served from the write cache).
async fn settle(ssd: &Ssd) {
    ssd.quiesce().await;
    embassy_time::Timer::after_millis(5).await;
}

mod common;
use common::run;

const COMPARE_FAIL: Status = Status::Other(NvmeStatus::COMPARE_FAILURE);
const BAD_NS: Status = Status::Other(NvmeStatus::INVALID_NAMESPACE);

async fn put(ssd: &Ssd, lba: u64, n: u32, byte: u8, hb: u64) -> Status {
    ssd.host_fill(hb, n as usize * PAGE_SIZE, byte);
    ssd.write(lba, n, hb).await
}
/// First byte of block `lba`, or the failing status.
async fn get(ssd: &Ssd, lba: u64, hb: u64) -> Result<u8, Status> {
    ssd.host_fill(hb, PAGE_SIZE, 0xEE);
    match ssd.read(lba, 1, hb).await {
        Status::Success => {
            let d = ssd.host_copy_out(hb, PAGE_SIZE);
            assert!(d.iter().all(|&b| b == d[0]));
            Ok(d[0])
        }
        s => Err(s),
    }
}

// ---- Write Uncorrectable ---------------------------------------------------------------------------

#[test]
fn write_uncorrectable_fails_reads_until_rewritten() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, async {
        put(&ssd, 0, 16, 0x11, hb).await;
        assert_eq!(ssd.write_uncorrectable(4, 3).await, Status::Success);
        for l in [4, 5, 6] {
            assert_eq!(get(&ssd, l, hb).await, Err(Status::MediaError), "lba {l}");
        }
        for l in [3, 7] {
            assert_eq!(get(&ssd, l, hb).await, Ok(0x11), "lba {l}");
        }
        // a multi block read that touches one fails as a whole
        assert_eq!(ssd.read(2, 4, hb).await, Status::MediaError);
        assert_eq!(ssd.read(7, 4, hb).await, Status::Success);
        let s = ssd.smart_log(false).await.unwrap();
        assert!(s.media_errors >= 4, "{}", s.media_errors);
        // the data is gone also in the mapping
        settle(&ssd).await;
        assert_eq!(ssd.identify_namespace(1).await.unwrap().nuse, 13);
        // every way of replacing the content clears the mark
        assert_eq!(put(&ssd, 4, 1, 0x22, hb).await, Status::Success); // write
        assert_eq!(get(&ssd, 4, hb).await, Ok(0x22));
        assert_eq!(ssd.trim(5, 1).await, Status::Success); // deallocate
        assert_eq!(get(&ssd, 5, hb).await, Ok(0));
        assert_eq!(ssd.write_zeroes(6, 1, true).await, Status::Success);
        assert_eq!(get(&ssd, 6, hb).await, Ok(0));
        // Write Zeroes that programs zeros repairs too
        ssd.write_uncorrectable(8, 2).await;
        assert_eq!(get(&ssd, 8, hb).await, Err(Status::MediaError));
        assert_eq!(ssd.write_zeroes(8, 2, false).await, Status::Success);
        assert_eq!(get(&ssd, 8, hb).await, Ok(0));
        assert_eq!(get(&ssd, 9, hb).await, Ok(0));
        // range checks
        assert_eq!(ssd.write_uncorrectable(0, 0).await, Status::InvalidField);
        assert_eq!(ssd.write_uncorrectable(LOGICAL_BLOCKS as u64 - 1, 2).await, Status::InvalidField);
    });
}

#[test]
fn uncorrectable_survives_power_cycle_and_is_cleared_by_format() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        put(&ssd, 9, 1, 0x33, hb).await;
        ssd.write_uncorrectable(9, 1).await;
        settle(&ssd).await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(get(&ssd, 9, hb).await, Err(Status::MediaError));
        assert!(ssd.admin(AdminCmd::format_nvm(NSID_ALL, 0, 0)).await.status.is_success());
        assert_eq!(get(&ssd, 9, hb).await, Ok(0));
    });
}

// ---- Compare -----------------------------------------------------------------------------------------

#[test]
fn compare_matches_and_mismatches() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    let hb2 = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, async {
        // different content in each block, written just before: served from the write cache
        for i in 0..4u64 {
            put(&ssd, 20 + i, 1, 0x40 + i as u8, hb2).await;
        }
        let mut want = Vec::new();
        for i in 0..4u8 {
            want.extend(vec![0x40 + i; PAGE_SIZE]);
        }
        ssd.host_copy_in(hb, &want);
        assert_eq!(ssd.compare(20, 4, hb).await, Status::Success);
        settle(&ssd).await; // and again from the flash
        assert_eq!(ssd.compare(20, 4, hb).await, Status::Success);
        // one byte of the third block differs
        want[2 * PAGE_SIZE + 100] ^= 1;
        ssd.host_copy_in(hb, &want);
        assert_eq!(ssd.compare(20, 4, hb).await, COMPARE_FAIL);
        assert_eq!(ssd.compare(20, 2, hb).await, Status::Success); // the first two are fine
        // unmapped blocks compare as zeros
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.compare(500, 1, hb).await, Status::Success);
        ssd.host_fill(hb, PAGE_SIZE, 1);
        assert_eq!(ssd.compare(500, 1, hb).await, COMPARE_FAIL);
        // nothing was modified
        assert_eq!(get(&ssd, 22, hb2).await, Ok(0x42));
        // a block that cannot be read is a media error, not a mismatch
        ssd.write_uncorrectable(21, 1).await;
        assert_eq!(ssd.compare(20, 4, hb).await, Status::MediaError);
        // range checks
        assert_eq!(ssd.compare(0, 0, hb).await, Status::InvalidField);
        assert_eq!(ssd.compare(0, MAX_XFER_BLOCKS as u32 + 1, hb).await, Status::InvalidField);
        assert_eq!(ssd.compare(LOGICAL_BLOCKS as u64 - 1, 2, hb).await, Status::InvalidField);
    });
}

// ---- Verify ------------------------------------------------------------------------------------------

#[test]
fn verify_reads_media_without_data_transfer() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, async {
        put(&ssd, 0, 16, 0x77, hb).await;
        settle(&ssd).await;
        assert_eq!(ssd.verify(0, 16).await, Status::Success);
        // a long range, mapped and unmapped
        assert_eq!(ssd.verify(0, 600).await, Status::Success);
        ssd.write_uncorrectable(300, 1).await;
        assert_eq!(ssd.verify(0, 600).await, Status::MediaError);
        assert_eq!(ssd.verify(0, 300).await, Status::Success);
        assert_eq!(ssd.verify(301, 299).await, Status::Success);
        assert_eq!(ssd.verify(0, 0).await, Status::InvalidField);
        assert_eq!(ssd.verify(LOGICAL_BLOCKS as u64 - 1, 2).await, Status::InvalidField);
        assert_eq!(ssd.verify(LOGICAL_BLOCKS as u64 - 1, 1).await, Status::Success);
    });
}

// ---- Write Zeroes ------------------------------------------------------------------------------------

#[test]
fn write_zeroes_both_ways() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, async {
        put(&ssd, 0, 16, 0x55, hb).await;
        settle(&ssd).await;
        let used = ssd.identify_namespace(1).await.unwrap().nuse;
        // DEAC: the blocks are deallocated
        assert_eq!(ssd.write_zeroes(2, 4, true).await, Status::Success);
        for l in 2..6 {
            assert_eq!(get(&ssd, l, hb).await, Ok(0));
        }
        assert_eq!(get(&ssd, 1, hb).await, Ok(0x55));
        assert_eq!(get(&ssd, 6, hb).await, Ok(0x55));
        assert_eq!(ssd.identify_namespace(1).await.unwrap().nuse, used - 4);
        // not DEAC: zeros are programmed, the blocks stay allocated
        assert_eq!(ssd.write_zeroes(8, 4, false).await, Status::Success);
        for l in 8..12 {
            assert_eq!(get(&ssd, l, hb).await, Ok(0));
        }
        settle(&ssd).await;
        assert_eq!(ssd.identify_namespace(1).await.unwrap().nuse, used - 4);
        assert_eq!(get(&ssd, 12, hb).await, Ok(0x55));
        // longer than a Write may be
        assert_eq!(ssd.write_zeroes(0, 100, false).await, Status::Success);
        assert_eq!(ssd.write_zeroes(0, 100, true).await, Status::Success);
        // no data buffer is needed, and the host buffer is not touched
        ssd.host_fill(hb, PAGE_SIZE, 0x99);
        assert_eq!(ssd.write_zeroes(40, 1, false).await, Status::Success);
        assert_eq!(ssd.host_copy_out(hb, 1)[0], 0x99);
        assert_eq!(ssd.write_zeroes(0, 0, true).await, Status::InvalidField);
        assert_eq!(ssd.write_zeroes(LOGICAL_BLOCKS as u64 - 1, 2, false).await, Status::InvalidField);
    });
}

// ---- Copy ----------------------------------------------------------------------------------------------

#[test]
fn copy_ranges_to_a_destination() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    let desc = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        for i in 0..32u64 {
            put(&ssd, i, 1, 0x80 + i as u8, hb).await;
        }
        // two ranges, gathered in order
        assert_eq!(ssd.copy(100, &[(10, 3), (20, 2)], desc).await, Status::Success);
        for (d, s) in [(100, 10), (101, 11), (102, 12), (103, 20), (104, 21)] {
            assert_eq!(get(&ssd, d, hb).await, Ok(0x80 + s as u8), "dest {d}");
        }
        assert_eq!(get(&ssd, 105, hb).await, Ok(0)); // nothing beyond
        assert_eq!(get(&ssd, 10, hb).await, Ok(0x8A)); // the source is unchanged
        // the same after the writes reached the flash
        settle(&ssd).await;
        assert_eq!(get(&ssd, 103, hb).await, Ok(0x94));
        // overlapping source and destination behaves as if the source was read first
        assert_eq!(ssd.copy(2, &[(0, 6)], desc).await, Status::Success);
        for (d, s) in [(2, 0), (3, 1), (4, 2), (5, 3), (6, 4), (7, 5)] {
            assert_eq!(get(&ssd, d, hb).await, Ok(0x80 + s as u8), "dest {d}");
        }
        assert_eq!(get(&ssd, 0, hb).await, Ok(0x80));
        assert_eq!(get(&ssd, 8, hb).await, Ok(0x88));
        // unmapped sources copy as zeros and deallocated stays readable
        assert_eq!(ssd.copy(200, &[(900, 2)], desc).await, Status::Success);
        assert_eq!(get(&ssd, 200, hb).await, Ok(0));
        // the command is counted as a write
        let s = ssd.smart_log(false).await.unwrap();
        assert!(s.host_write_cmds >= 32 + 3);
    });
}

#[test]
fn copy_limits_and_errors() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    let desc = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        put(&ssd, 0, 16, 0x21, hb).await;
        let n = LOGICAL_BLOCKS as u64;
        assert_eq!(ssd.copy(50, &[(n - 1, 2)], desc).await, Status::InvalidField); // source past the end
        assert_eq!(ssd.copy(n - 1, &[(0, 2)], desc).await, Status::InvalidField); // destination past the end
        assert_eq!(ssd.copy(50, &[(0, COPY_MAX_BLOCKS as u32 + 1)], desc).await, Status::InvalidField);
        assert_eq!(ssd.copy(50, &[(0, COPY_MAX_BLOCKS as u32)], desc).await, Status::Success);
        let many: Vec<(u64, u32)> = (0..COPY_MAX_RANGES as u64 + 1).map(|i| (i % 8, 1)).collect();
        assert_eq!(ssd.copy(300, &many, desc).await, Status::InvalidField);
        let many: Vec<(u64, u32)> = (0..COPY_MAX_BLOCKS).map(|i| (i % 8, 1)).collect();
        assert_eq!(ssd.copy(300, &many, desc).await, Status::Success);
        // a descriptor format this drive does not have (4 is the SLM's byte ranges; 1 and 3 are the 16 byte PI formats')
        let mut c = [0u32; 16];
        c[12] = 0x500;
        assert_eq!(ssd.execute_nvm(Op::Copy, NSID, 400, 0, desc, c).await, Status::InvalidField);
        // an unreadable source: nothing is written
        ssd.write_uncorrectable(5, 1).await;
        put(&ssd, 600, 1, 0x66, hb).await;
        assert_eq!(ssd.copy(600, &[(4, 3)], desc).await, Status::MediaError);
        assert_eq!(get(&ssd, 600, hb).await, Ok(0x66));
        // writing over an uncorrectable block repairs it
        assert_eq!(ssd.copy(5, &[(0, 1)], desc).await, Status::Success);
        assert_eq!(get(&ssd, 5, hb).await, Ok(0x21));
    });
}

/// Replace the default namespace (it takes the whole drive) with attached namespaces of `sizes` blocks; their NSIDs.
async fn carve(ssd: &Ssd, sizes: &[u64]) -> Vec<u32> {
    ssd.ns_delete(NSID).await.unwrap();
    let mut v = Vec::new();
    for &n in sizes {
        let id = ssd.ns_create(n).await.unwrap();
        ssd.ns_attach(id).await.unwrap();
        v.push(id);
    }
    v
}

/// First byte of block `lba` of namespace `nsid` (the whole block is that byte).
async fn get_ns(ssd: &Ssd, nsid: u32, lba: u64, hb: u64) -> u8 {
    ssd.host_fill(hb, PAGE_SIZE, 0xEE);
    assert_eq!(ssd.read_ns(nsid, lba, 1, hb).await, Status::Success, "read {nsid}:{lba}");
    let d = ssd.host_copy_out(hb, PAGE_SIZE);
    assert!(d.iter().all(|&b| b == d[0]));
    d[0]
}

async fn put_ns(ssd: &Ssd, nsid: u32, lba: u64, byte: u8, hb: u64) {
    ssd.host_fill(hb, PAGE_SIZE, byte);
    assert_eq!(ssd.write_ns(nsid, lba, 1, hb).await, Status::Success);
}

#[test]
fn copy_across_namespaces() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(PAGE_SIZE);
    let desc = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.hbs_enable_copy_formats().await.unwrap(); // cross-namespace Copy formats need CDFE
        assert_ne!(ssd.identify_controller().await.unwrap().ocfs & OCFS_FMT2, 0, "format 2 is advertised");
        let ids = carve(&ssd, &[2000, 1000]).await;
        let (p, a) = (ids[0], ids[1]);
        for i in 0..4u64 {
            put_ns(&ssd, a, 5 + i, 0xA0 + i as u8, hb).await;
        }
        put_ns(&ssd, p, 10, 0x10, hb).await;
        // into A: one range of P and one of A itself, in descriptor order
        assert_eq!(ssd.copy_across(a, 100, &[(p, 10, 1), (a, 5, 3)], desc).await, Status::Success);
        for (lba, want) in [(100, 0x10), (101, 0xA0), (102, 0xA1), (103, 0xA2)] {
            assert_eq!(get_ns(&ssd, a, lba, hb).await, want, "A:{lba}");
        }
        // and the other way: A's blocks into P, the sources unchanged
        assert_eq!(ssd.copy_across(p, 50, &[(a, 8, 1), (a, 5, 1)], desc).await, Status::Success);
        assert_eq!((get_ns(&ssd, p, 50, hb).await, get_ns(&ssd, p, 51, hb).await), (0xA3, 0xA0));
        assert_eq!(get_ns(&ssd, a, 5, hb).await, 0xA0);
        settle(&ssd).await;
        assert_eq!(get_ns(&ssd, a, 100, hb).await, 0x10, "the same once the writes reached the flash");
    });
}

#[test]
fn copy_across_namespaces_errors() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(PAGE_SIZE);
    let desc = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.hbs_enable_copy_formats().await.unwrap(); // cross-namespace Copy formats need CDFE
        let ids = carve(&ssd, &[2000, 1000]).await;
        let (p, a) = (ids[0], ids[1]);
        let detached = ssd.ns_create(100).await.unwrap();
        put_ns(&ssd, p, 300, 0x33, hb).await;
        let bad_ns = Status::Other(NvmeStatus::INVALID_NAMESPACE);
        // a source namespace that does not exist or is not attached; nothing is written, even when another range is good
        assert_eq!(ssd.copy_across(p, 300, &[(a, 0, 1), (999, 0, 1)], desc).await, bad_ns);
        assert_eq!(ssd.copy_across(p, 300, &[(detached, 0, 1)], desc).await, bad_ns);
        assert_eq!(get_ns(&ssd, p, 300, hb).await, 0x33);
        // the range is checked against the source namespace's size, not the destination's
        assert_eq!(ssd.copy_across(p, 300, &[(a, 999, 2)], desc).await, Status::InvalidField);
        assert_eq!(ssd.copy_across(p, 300, &[(a, 999, 1)], desc).await, Status::Success);
        // the destination's limits still hold
        assert_eq!(ssd.copy_across(a, 999, &[(p, 0, 2)], desc).await, Status::InvalidField);
    });
    // before 2.1, format 2 does not exist (and is not advertised)
    let ssd = common::with_kv_zns(Ssd::with_version(NvmeVersion::V2_0));
    let desc = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        assert_eq!(ssd.identify_controller().await.unwrap().ocfs, OCFS_FMT0 | if cfg!(feature = "pi") { OCFS_FMT1 } else { 0 });
        assert_eq!(ssd.copy_across(NSID, 10, &[(NSID, 0, 1)], desc).await, Status::InvalidField);
    });
}

#[test]
fn not_offered_before_2_0_for_copy() {
    let ssd = common::with_kv_zns(Ssd::with_version(NvmeVersion::V1_4));
    let hb = ssd.host_alloc(PAGE_SIZE);
    let desc = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        let id = ssd.identify_controller().await.unwrap();
        assert_eq!(id.oncs & 0x100, 0, "no Copy bit");
        assert_eq!(id.oncs & 0x8F, 0x8F);
        assert_eq!(ssd.copy(10, &[(0, 1)], desc).await, Status::Other(NvmeStatus::INVALID_OPCODE));
        let (_, io) = ssd.commands_effects().await.unwrap();
        assert!(io.iter().all(|e| e.0 != 0x19));
        // the others work
        put(&ssd, 0, 1, 7, hb).await;
        assert_eq!(ssd.compare(0, 1, hb).await, Status::Success);
    });
}

// ---- identification and namespaces -----------------------------------------------------------------------

#[test]
fn advertised_in_identify_and_effects() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let id = ssd.identify_controller().await.unwrap();
        for (bit, what) in [(0, "Compare"), (1, "Write Uncorrectable"), (2, "Dataset Management"), (3, "Write Zeroes"), (7, "Verify"), (8, "Copy")] {
            assert_ne!(id.oncs & (1 << bit), 0, "ONCS {what}");
        }
        assert_eq!(id.oncs & (1 << 5) != 0, cfg!(feature = "rsv"), "reservations follow the feature");
        let (_, io) = ssd.commands_effects().await.unwrap();
        let e = |op: u8| io.iter().find(|e| e.0 == op).unwrap_or_else(|| panic!("opcode {op:#x} not listed")).1;
        for op in [0x04u8, 0x05, 0x08, 0x0C, 0x19] {
            assert_ne!(e(op) & CE_CSUPP, 0);
        }
        for op in [0x04u8, 0x08, 0x19] {
            assert_ne!(e(op) & CE_LBCC, 0, "{op:#x} changes block content");
        }
        for op in [0x05u8, 0x0C] {
            assert_eq!(e(op) & CE_LBCC, 0);
        }
    });
}

#[test]
fn work_inside_a_created_namespace_and_not_outside_it() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    let desc = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        let a = ssd.ns_create(100).await.unwrap();
        let b = ssd.ns_create(50).await.unwrap();
        ssd.ns_attach(b).await.unwrap();
        let no_cdw = [0u32; 16];
        // detached: every one of them is Invalid Namespace
        for op in [Op::Compare, Op::Verify, Op::WriteZeroes, Op::WriteUncorrectable, Op::Copy] {
            assert_eq!(ssd.execute_nvm(op, a, 0, 1, hb, no_cdw).await, BAD_NS, "{op:?}");
        }
        ssd.ns_attach(a).await.unwrap();
        // data of a (base 0) and b (base 100)
        ssd.host_fill(hb, PAGE_SIZE, 0xA1);
        assert_eq!(ssd.write_ns(a, 0, 1, hb).await, Status::Success);
        ssd.host_fill(hb, PAGE_SIZE, 0xB1);
        assert_eq!(ssd.write_ns(b, 0, 1, hb).await, Status::Success);
        assert_eq!(ssd.execute_nvm(Op::Compare, b, 0, 1, hb, no_cdw).await, Status::Success);
        assert_eq!(ssd.execute_nvm(Op::Compare, a, 0, 1, hb, no_cdw).await, COMPARE_FAIL);
        // bounds are per namespace
        assert_eq!(ssd.execute_nvm(Op::Verify, b, 49, 2, 0, no_cdw).await, Status::InvalidField);
        assert_eq!(ssd.execute_nvm(Op::Verify, b, 49, 1, 0, no_cdw).await, Status::Success);
        assert_eq!(ssd.execute_nvm(Op::WriteZeroes, b, 45, 6, 0, no_cdw).await, Status::InvalidField);
        assert_eq!(ssd.execute_nvm(Op::WriteUncorrectable, b, 50, 1, 0, no_cdw).await, Status::InvalidField);
        // Write Uncorrectable in b does not reach a's blocks
        assert_eq!(ssd.execute_nvm(Op::WriteUncorrectable, b, 0, 1, 0, no_cdw).await, Status::Success);
        assert_eq!(ssd.read_ns(b, 0, 1, hb).await, Status::MediaError);
        assert_eq!(ssd.read_ns(a, 0, 1, hb).await, Status::Success);
        // Copy between namespaces is not a thing; within one it is bounded by that namespace
        let mut d = vec![0u8; 32];
        d[8..16].copy_from_slice(&1u64.to_le_bytes());
        d[16..18].copy_from_slice(&0u16.to_le_bytes());
        ssd.host_copy_in(desc, &d);
        assert_eq!(ssd.execute_nvm(Op::Copy, b, 49, 0, desc, no_cdw).await, Status::Success);
        assert_eq!(ssd.execute_nvm(Op::Copy, b, 50, 0, desc, no_cdw).await, Status::InvalidField);
        // the destination is relative to the namespace: b's block 2 to b's block 48 (not block 48 of a)
        ssd.host_fill(hb, PAGE_SIZE, 0xC3);
        assert_eq!(ssd.write_ns(b, 2, 1, hb).await, Status::Success);
        d[8..16].copy_from_slice(&2u64.to_le_bytes());
        ssd.host_copy_in(desc, &d);
        assert_eq!(ssd.execute_nvm(Op::Copy, b, 48, 0, desc, no_cdw).await, Status::Success);
        ssd.host_fill(hb, PAGE_SIZE, 0xEE);
        assert_eq!(ssd.read_ns(b, 48, 1, hb).await, Status::Success);
        assert_eq!(ssd.host_copy_out(hb, 1)[0], 0xC3);
        assert_eq!(ssd.read_ns(a, 48, 1, hb).await, Status::Success);
        assert_eq!(ssd.host_copy_out(hb, 1)[0], 0, "a is untouched");
        // after deleting b the mark is gone for whoever gets the extent
        ssd.ns_delete(b).await.unwrap();
        let b2 = ssd.ns_create(50).await.unwrap();
        ssd.ns_attach(b2).await.unwrap();
        assert_eq!(ssd.read_ns(b2, 0, 1, hb).await, Status::Success);
        // fixed namespaces have none of these commands
        for ns in [2u32, 3, 4, 5] {
            assert_eq!(ssd.execute_nvm(Op::Verify, ns, 0, 1, 0, no_cdw).await, BAD_NS, "nsid {ns}");
        }
    });
}

/// An LBA range past the end of the namespace fails, also when the SLBA is so large that SLBA + NLB passes 2^64: the bounds checks
/// do not wrap (when they did, the wrapped LBA stopped the drive, or reached the extent before the namespace's).
#[test]
fn ranges_whose_end_passes_2_64_are_refused() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(2 * PAGE_SIZE);
    let desc = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        for lba in [u64::MAX, u64::MAX - 1] {
            assert_eq!(ssd.read(lba, 2, hb).await, Status::InvalidField, "read {lba:#x}");
            assert_eq!(ssd.write(lba, 2, hb).await, Status::InvalidField, "write {lba:#x}");
            assert_eq!(ssd.compare(lba, 2, hb).await, Status::InvalidField, "compare {lba:#x}");
            assert_eq!(ssd.verify(lba, 2).await, Status::InvalidField, "verify {lba:#x}");
            assert_eq!(ssd.write_zeroes(lba, 2, false).await, Status::InvalidField, "write zeroes {lba:#x}");
            assert_eq!(ssd.write_zeroes(lba, 2, true).await, Status::InvalidField, "write zeroes, deallocate {lba:#x}");
            assert_eq!(ssd.write_uncorrectable(lba, 2).await, Status::InvalidField, "write uncorrectable {lba:#x}");
            assert_eq!(ssd.trim(lba, 2).await, Status::InvalidField, "trim {lba:#x}");
            assert_eq!(ssd.copy(lba, &[(0, 2)], desc).await, Status::InvalidField, "copy to {lba:#x}");
            assert_eq!(ssd.copy(0, &[(lba, 2)], desc).await, Status::InvalidField, "copy from {lba:#x}");
        }
        // the drive is still serving
        ssd.host_fill(hb, PAGE_SIZE, 0x42);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        assert_eq!(ssd.verify(0, 1).await, Status::Success);
    });
}
