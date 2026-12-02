//! Fused Compare and Write: the pair runs as one unit, a failed Compare aborts the Write, malformed or orphaned halves get
//! the fused-command statuses, and the Identify fields advertise it.
//!
//! Run:  cargo test --release --features sim --test fused_tests        (the Opal test also needs `tcg`)


use embassy_futures::join::join;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{Op, Ssd, Status};

mod common;
use common::run;

const CMP_FAIL: Status = Status::Other(NvmeStatus::COMPARE_FAILURE);
const FAILED: Status = Status::Other(NvmeStatus::FAILED_FUSED);
const MISSING: Status = Status::Other(NvmeStatus::MISSING_FUSED);
const INVALID: Status = Status::Other(NvmeStatus::INVALID_FIELD);

async fn put(ssd: &Ssd, nsid: u32, lba: u64, n: u32, byte: u8) -> u64 {
    let hb = ssd.host_alloc(PAGE_SIZE * n as usize);
    ssd.host_fill(hb, PAGE_SIZE * n as usize, byte);
    assert_eq!(ssd.write_ns(nsid, lba, n, hb).await, Status::Success);
    hb
}

fn buf(ssd: &Ssd, n: u32, byte: u8) -> u64 {
    let hb = ssd.host_alloc(PAGE_SIZE * n as usize);
    ssd.host_fill(hb, PAGE_SIZE * n as usize, byte);
    hb
}

async fn first_byte(ssd: &Ssd, nsid: u32, lba: u64) -> (Status, u8) {
    let hb = buf(ssd, 1, 0xEE);
    let s = ssd.read_ns(nsid, lba, 1, hb).await;
    (s, ssd.host_copy_out(hb, 1)[0])
}

#[test]
fn identify_advertises_fused_compare_and_write() {
    for v in NvmeVersion::ALL {
        let c = build_identify_controller(v);
        assert_eq!(c[522] & 1, 1, "{v:?}: FUSES bit 0");
        let acwu = u16::from_le_bytes(c[532..534].try_into().unwrap());
        assert_eq!(acwu as u32, MAX_XFER_BLOCKS as u32 - 1, "{v:?}: ACWU (0's based)");
    }
}

#[test]
fn a_matching_compare_lets_the_write_through() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 1, 10, 1, 0x11).await;
        let (cmp, wr) = (buf(&ssd, 1, 0x11), buf(&ssd, 1, 0x22));
        assert_eq!(ssd.compare_and_write(1, 10, 1, cmp, wr).await, (Status::Success, Status::Success));
        assert_eq!(first_byte(&ssd, 1, 10).await, (Status::Success, 0x22));
    });
}

#[test]
fn a_mismatch_fails_the_compare_and_aborts_the_write() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 1, 10, 1, 0x11).await;
        let (cmp, wr) = (buf(&ssd, 1, 0x99), buf(&ssd, 1, 0x22));
        assert_eq!(ssd.compare_and_write(1, 10, 1, cmp, wr).await, (CMP_FAIL, FAILED));
        assert_eq!(first_byte(&ssd, 1, 10).await, (Status::Success, 0x11), "the data is untouched");
        // the lock is gone: ordinary writes and a later pair work
        put(&ssd, 1, 11, 1, 0x33).await;
        let cmp = buf(&ssd, 1, 0x11);
        assert_eq!(ssd.compare_and_write(1, 10, 1, cmp, wr).await, (Status::Success, Status::Success));
    });
}

#[test]
fn multi_block_pairs_compare_every_block() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 1, 20, 3, 0x44).await;
        // one differing block in the middle is enough to fail
        let cmp = buf(&ssd, 3, 0x44);
        ssd.host_fill(cmp + PAGE_SIZE as u64, PAGE_SIZE, 0x45);
        let wr = buf(&ssd, 3, 0x55);
        assert_eq!(ssd.compare_and_write(1, 20, 3, cmp, wr).await, (CMP_FAIL, FAILED));
        for b in 0..3 {
            assert_eq!(first_byte(&ssd, 1, 20 + b).await.1, 0x44);
        }
        let cmp = buf(&ssd, 3, 0x44);
        assert_eq!(ssd.compare_and_write(1, 20, 3, cmp, wr).await, (Status::Success, Status::Success));
        for b in 0..3 {
            assert_eq!(first_byte(&ssd, 1, 20 + b).await.1, 0x55);
        }
    });
}

/// Compare-and-swap increments from four clients at once: with the pair atomic no increment is lost.
#[test]
fn concurrent_pairs_are_atomic() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 1, 7, 1, 0).await;
        let ssd = &ssd;
        let client = |n: usize| async move {
            let mut retries = 0u32;
            for _ in 0..n {
                loop {
                    let old = first_byte(ssd, 1, 7).await.1;
                    let (cmp, wr) = (buf(ssd, 1, old), buf(ssd, 1, old + 1));
                    let (c, w) = ssd.compare_and_write(1, 7, 1, cmp, wr).await;
                    if (c, w) == (Status::Success, Status::Success) {
                        break;
                    }
                    assert_eq!((c, w), (CMP_FAIL, FAILED));
                    retries += 1;
                }
            }
            retries
        };
        let ((a, b), (c, d)) = join(join(client(6), client(6)), join(client(6), client(6))).await;
        assert_eq!(first_byte(ssd, 1, 7).await.1, 24, "every increment landed");
        assert!(a + b + c + d > 0, "the clients did race (some pair saw a changed block)");
    });
}

#[test]
fn a_plain_write_never_lands_between_the_halves() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 1, 3, 1, 0x10).await;
        let (cmp, wr, other) = (buf(&ssd, 1, 0x10), buf(&ssd, 1, 0x20), buf(&ssd, 1, 0x30));
        let ssd = &ssd;
        let (pair, plain) = join(ssd.compare_and_write(1, 3, 1, cmp, wr), ssd.write_ns(1, 3, 1, other)).await;
        assert_eq!(plain, Status::Success);
        match pair {
            // pair first, then the plain write
            (Status::Success, Status::Success) => assert_eq!(first_byte(ssd, 1, 3).await.1, 0x30),
            // plain write first, so the Compare saw 0x30
            (c, w) => {
                assert_eq!((c, w), (CMP_FAIL, FAILED));
                assert_eq!(first_byte(ssd, 1, 3).await.1, 0x30);
            }
        }
    });
}

/// A large write that is already running when the pair arrives finishes first (the pair waits for it), so the pair never
/// compares against data that a write then replaces before the pair's own Write: with the pair submitted behind the
/// write the outcome is "pair, then write" or "write, then pair (Compare fails)", and in both the write's data is last.
#[test]
fn a_write_already_running_is_waited_for() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 1, 3, 8, 0x10).await;
        let big = buf(&ssd, 8, 0x30);
        let (cmp, wr) = (buf(&ssd, 1, 0x10), buf(&ssd, 1, 0x20));
        let t = ssd.submit(Op::Write, 3, 8, big).unwrap();
        let pair = ssd.compare_and_write(1, 3, 1, cmp, wr).await;
        assert_eq!(ssd.wait(t).await.status, Status::Success);
        assert!(matches!(pair, (Status::Success, Status::Success) | (CMP_FAIL, FAILED)), "{pair:?}");
        assert_eq!(first_byte(&ssd, 1, 3).await.1, 0x30, "the pair's Write is not the last word: {pair:?}");
    });
}

#[test]
fn malformed_pairs_are_refused_and_change_nothing() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 1, 5, 2, 0x11).await;
        let (a, b) = (buf(&ssd, 2, 0x11), buf(&ssd, 2, 0x77));
        let ssd = &ssd;
        // (first op, second op, first lba/n, second lba/n)
        let cases = [
            (Op::Write, Op::Write, (5, 1), (5, 1)),
            (Op::Compare, Op::Read, (5, 1), (5, 1)),
            (Op::Compare, Op::Write, (5, 1), (6, 1)),  // other LBA
            (Op::Compare, Op::Write, (5, 1), (5, 2)),  // other length
            (Op::Compare, Op::Write, (5, 2), (5, 1)),
        ];
        for (o1, o2, (l1, n1), (l2, n2)) in cases {
            let t1 = ssd.submit_fused_half(1, 1, o1, 1, l1, n1, a).unwrap();
            let t2 = ssd.submit_fused_half(2, 1, o2, 1, l2, n2, b).unwrap();
            let (c1, c2) = (ssd.wait(t1).await.status, ssd.wait(t2).await.status);
            assert_eq!((c1, c2), (INVALID, FAILED), "{o1:?}+{o2:?} {l1}/{n1} {l2}/{n2}");
        }
        for l in 5..7 {
            assert_eq!(first_byte(ssd, 1, l).await.1, 0x11, "nothing was written");
        }
        // the controller still works
        assert_eq!(ssd.compare_and_write(1, 5, 1, a, b).await, (Status::Success, Status::Success));
    });
}

#[test]
fn halves_in_different_namespaces_are_refused() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        let mut ids = vec![];
        for _ in 0..2 {
            let n = ssd.ns_create(100).await.unwrap();
            ssd.ns_attach(n).await.unwrap();
            ids.push(n);
        }
        put(&ssd, ids[0], 5, 1, 0x11).await;
        put(&ssd, ids[1], 5, 1, 0x11).await;
        let (a, b) = (buf(&ssd, 1, 0x11), buf(&ssd, 1, 0x77));
        let t1 = ssd.submit_fused_half(1, 1, Op::Compare, ids[0], 5, 1, a).unwrap();
        let t2 = ssd.submit_fused_half(2, 1, Op::Write, ids[1], 5, 1, b).unwrap();
        assert_eq!((ssd.wait(t1).await.status, ssd.wait(t2).await.status), (INVALID, FAILED));
        assert_eq!(first_byte(&ssd, ids[1], 5).await.1, 0x11);
        // each namespace on its own works, and the pair addresses the right one
        assert_eq!(ssd.compare_and_write(ids[1], 5, 1, a, b).await, (Status::Success, Status::Success));
        assert_eq!(first_byte(&ssd, ids[0], 5).await.1, 0x11);
        assert_eq!(first_byte(&ssd, ids[1], 5).await.1, 0x77);
    });
}

#[test]
fn a_half_without_its_partner_is_missing_fused() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 1, 5, 1, 0x11).await;
        let (a, b) = (buf(&ssd, 1, 0x11), buf(&ssd, 1, 0x77));
        // a first half alone, then an ordinary command behind it
        let t1 = ssd.submit_fused_half(1, 1, Op::Compare, 1, 5, 1, a).unwrap();
        let t2 = ssd.submit(Op::Read, 5, 1, buf(&ssd, 1, 0)).unwrap();
        let (c1, c2) = (ssd.wait(t1).await.status, ssd.wait(t2).await.status);
        assert_eq!(c1, MISSING);
        assert_eq!(c2, Status::Success, "the command behind it runs normally");
        // a second half with no first half
        let t = ssd.submit_fused_half(2, 1, Op::Write, 1, 5, 1, b).unwrap();
        assert_eq!(ssd.wait(t).await.status, MISSING);
        assert_eq!(first_byte(&ssd, 1, 5).await.1, 0x11, "no Write ran");
        // the lock was never taken: pairs and writes still work
        assert_eq!(ssd.compare_and_write(1, 5, 1, a, b).await, (Status::Success, Status::Success));
    });
}

#[test]
fn a_pair_on_an_unwritten_range_compares_against_zeroes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (zero, wr) = (buf(&ssd, 1, 0), buf(&ssd, 1, 0x66));
        assert_eq!(ssd.compare_and_write(1, 900, 1, zero, wr).await, (Status::Success, Status::Success));
        assert_eq!(first_byte(&ssd, 1, 900).await.1, 0x66);
    });
}

#[test]
fn a_range_past_the_end_is_refused() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (a, b) = (buf(&ssd, 1, 0), buf(&ssd, 1, 1));
        let (c, w) = ssd.compare_and_write(1, u32::MAX as u64 * 4, 1, a, b).await;
        assert_ne!(c, Status::Success);
        assert_ne!(w, Status::Success);
    });
}

#[cfg(feature = "tcg")]
mod opal {
    use super::*;
    use ssd_dma_fw_embassy::opal::*;

    const SID: &[u8] = b"sid-secret";

    /// Whole-namespace read lock and write lock each refuse the pair: the Compare reads, the Write writes.
    #[test]
    fn locked_ranges_deny_the_halves() {
        let ssd = Ssd::new();
        run(&ssd, async {
            put(&ssd, 1, 10, 1, 0x11).await;
            ssd.opal_take_ownership(SID).await.unwrap();
            ssd.opal_activate(SID).await.unwrap();
            let s = ssd.opal_start_session(UID_LOCKING_SP, true, Some((UID_AUTH_ADMIN1, SID))).await.unwrap();
            let (cmp, wr) = (buf(&ssd, 1, 0x11), buf(&ssd, 1, 0x22));
            let denied = Status::Other(NvmeStatus::ACCESS_DENIED);
            // write lock only: the Compare passes, the Write is denied (not a Compare failure)
            ssd.opal_set(&s, uid_range(0), &[(5, V::Int(1)), (6, V::Int(1)), (7, V::Int(0)), (8, V::Int(1))]).await.unwrap();
            assert_eq!(ssd.compare_and_write(1, 10, 1, cmp, wr).await, (Status::Success, denied));
            // read lock: the Compare is denied and the Write aborted
            ssd.opal_set(&s, uid_range(0), &[(7, V::Int(1)), (8, V::Int(0))]).await.unwrap();
            assert_eq!(ssd.compare_and_write(1, 10, 1, cmp, wr).await, (denied, FAILED));
            ssd.opal_set(&s, uid_range(0), &[(7, V::Int(0)), (8, V::Int(0))]).await.unwrap();
            assert_eq!(ssd.compare_and_write(1, 10, 1, cmp, wr).await, (Status::Success, Status::Success));
            assert_eq!(first_byte(&ssd, 1, 10).await.1, 0x22);
        });
    }
}
