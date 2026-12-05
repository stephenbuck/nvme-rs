//! NVMe Reservations (feature `rsv`).
//!
//! Run:  cargo test --release --features sim --test rsv_tests


use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::rsv::*;
use nvme_rs::{Op, Ssd, Status};

const A: u128 = 0xA;
const B: u128 = 0xB;
const C: u128 = 0xC;
const KA: u64 = 0x1111;
const KB: u64 = 0x2222;
const KC: u64 = 0x3333;
const INVALID: Status = Status::Other(NvmeStatus::INVALID_FIELD);
const CONFLICT: Status = Status::Other(NvmeStatus::RESERVATION_CONFLICT);

mod common;
use common::run;

/// Host A on queue 1, B on 2, C on 3.
async fn three_hosts(ssd: &Ssd) {
    for q in 2..=3u16 {
        ssd.create_io_queue_pair(q, 16).await.unwrap();
    }
    ssd.rsv_bind_queue(1, Some(A));
    ssd.rsv_bind_queue(2, Some(B));
    ssd.rsv_bind_queue(3, Some(C));
}

async fn io(ssd: &Ssd, q: u16, op: Op, lba: u64) -> Status {
    let a = ssd.host_alloc(PAGE_SIZE);
    let t = ssd.submit_on(q, op, lba, 1, a).unwrap();
    ssd.wait(t).await.status
}

async fn ptpl(ssd: &Ssd, nsid: u32) -> u32 {
    let mut c = AdminCmd::get_features(FID_RSV_PERSIST, 0);
    c.nsid = nsid;
    let r = ssd.admin(c).await;
    assert!(r.status.is_success());
    r.dw0
}

async fn reg(ssd: &Ssd, q: u16, key: u64) -> Status {
    ssd.rsv_register(q, NSID, 0, false, 0, 0, key).await
}

#[test]
fn identify_advertises_reservations() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let id = ssd.identify_controller().await.unwrap();
        assert_ne!(id.oncs & 0x20, 0);
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().rescap, RESCAP_VALUE);
        assert!(ssd.supported_log_pages().await.unwrap().contains(&LID_RSV_NOTIFY));
        assert!(builtin_feature_effects(NvmeVersion::V2_0).iter().any(|e| e.0 == FID_HOST_ID));
    });
}

#[test]
fn register_report_replace_unregister() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        assert_eq!(reg(&ssd, 1, KA).await, Status::Success);
        assert_eq!(reg(&ssd, 2, KB).await, Status::Success);
        let r = ssd.rsv_report(3, NSID, false).await.unwrap();
        assert_eq!((r.regctl, r.rtype, r.gen), (2, 0, 2));
        assert_eq!(r.entries.iter().map(|e| (e.hostid, e.rkey, e.holds)).collect::<Vec<_>>(), vec![(A, KA, false), (B, KB, false)]);
        let x = ssd.rsv_report(3, NSID, true).await.unwrap();
        assert_eq!(x.entries, r.entries, "extended and plain forms agree");
        // replace
        assert_eq!(ssd.rsv_register(1, NSID, 2, false, 0, KA, 0x9999).await, Status::Success);
        assert_eq!(ssd.rsv_report(1, NSID, false).await.unwrap().entries[0].rkey, 0x9999);
        assert_eq!(ssd.rsv_register(1, NSID, 2, false, 0, KA, 5).await, CONFLICT, "old key");
        // unregister
        assert_eq!(ssd.rsv_register(1, NSID, 1, false, 0, KA, 0).await, CONFLICT, "wrong key");
        assert_eq!(ssd.rsv_register(1, NSID, 1, false, 0, 0x9999, 0).await, Status::Success);
        let r = ssd.rsv_report(1, NSID, false).await.unwrap();
        assert_eq!(r.regctl, 1);
        assert_eq!(r.entries[0].hostid, B);
        assert_eq!(r.gen, 4);
        // not registered any more
        assert_eq!(ssd.rsv_register(1, NSID, 1, false, 0, 0x9999, 0).await, CONFLICT);
        assert_eq!(ssd.rsv_register(1, NSID, 2, false, 0, 0, 0).await, CONFLICT);
    });
}

#[test]
fn register_edge_cases() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        assert_eq!(reg(&ssd, 1, KA).await, Status::Success);
        assert_eq!(reg(&ssd, 1, KA).await, Status::Success, "same key again is a no-op");
        assert_eq!(reg(&ssd, 1, KB).await, CONFLICT, "different key");
        assert_eq!(ssd.rsv_register(1, NSID, 0, true, 0, 0, KB).await, Status::Success, "IEKEY replaces");
        assert_eq!(ssd.rsv_report(1, NSID, false).await.unwrap().entries[0].rkey, KB);
        // IEKEY on replace / unregister ignores CRKEY
        assert_eq!(ssd.rsv_register(1, NSID, 2, true, 0, 0, KC).await, Status::Success);
        assert_eq!(ssd.rsv_register(1, NSID, 1, true, 0, 0, 0).await, Status::Success);
        assert_eq!(ssd.rsv_report(1, NSID, false).await.unwrap().regctl, 0);
        // reserved action, reserved CPTPL, bad namespace
        assert_eq!(ssd.rsv_register(1, NSID, 3, false, 0, 0, 0).await, INVALID);
        assert_eq!(ssd.rsv_register(1, NSID, 0, false, 1, 0, KA).await, INVALID);
        assert_eq!(ssd.rsv_register(1, 77, 0, false, 0, 0, KA).await, Status::Other(NvmeStatus::INVALID_NAMESPACE));
        assert_eq!(ssd.rsv_register(1, 0xFFFF_FFFF, 0, false, 0, 0, KA).await, Status::Other(NvmeStatus::INVALID_NAMESPACE));
        assert_eq!(ssd.rsv_report(1, 77, false).await, Err(Status::Other(NvmeStatus::INVALID_NAMESPACE)));
    });
}

#[test]
fn write_exclusive_blocks_other_writers_only() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_WE, false, KA, 0).await, Status::Success);
        let r = ssd.rsv_report(1, NSID, false).await.unwrap();
        assert_eq!(r.rtype, RT_WE);
        assert_eq!(r.entries.iter().map(|e| e.holds).collect::<Vec<_>>(), vec![true, false]);
        // holder
        assert_eq!(io(&ssd, 1, Op::Write, 0).await, Status::Success);
        assert_eq!(io(&ssd, 1, Op::Read, 0).await, Status::Success);
        // a registrant who is not the holder, and a stranger: reads fine, writes refused
        for q in [2, 3] {
            assert_eq!(io(&ssd, q, Op::Read, 0).await, Status::Success, "queue {q}");
            assert_eq!(io(&ssd, q, Op::Write, 1).await, CONFLICT, "queue {q}");
            assert_eq!(io(&ssd, q, Op::Trim, 1).await, CONFLICT);
            assert_eq!(io(&ssd, q, Op::WriteZeroes, 1).await, CONFLICT);
            assert_eq!(io(&ssd, q, Op::WriteUncorrectable, 1).await, CONFLICT);
            assert_ne!(io(&ssd, q, Op::Compare, 0).await, CONFLICT, "compare is a read");
            assert_eq!(io(&ssd, q, Op::Verify, 0).await, Status::Success);
            assert_eq!(io(&ssd, q, Op::Flush, 0).await, Status::Success, "flush is never refused");
        }
        assert_eq!(ssd.rsv_stats().conflicts, 8);
    });
}

#[test]
fn exclusive_access_blocks_readers_too() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        assert_eq!(io(&ssd, 3, Op::Write, 5).await, Status::Success, "no reservation yet");
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_EA, false, KA, 0).await, Status::Success);
        assert_eq!(io(&ssd, 1, Op::Read, 5).await, Status::Success);
        for q in [2, 3] {
            assert_eq!(io(&ssd, q, Op::Read, 5).await, CONFLICT);
            assert_eq!(io(&ssd, q, Op::Compare, 5).await, CONFLICT);
            assert_eq!(io(&ssd, q, Op::Verify, 5).await, CONFLICT);
            assert_eq!(io(&ssd, q, Op::Write, 5).await, CONFLICT);
            assert_eq!(io(&ssd, q, Op::Flush, 5).await, Status::Success);
        }
    });
}

#[test]
fn a_cross_namespace_copy_needs_read_access_to_its_source_namespace() {
    let ssd = Ssd::new();
    let desc = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.hbs_enable_copy_formats().await.unwrap(); // cross-namespace Copy formats need CDFE
        // NS 1 shrinks to make room for a second namespace with no reservation
        ssd.ns_delete(NSID).await.unwrap();
        let mut ids = Vec::new();
        for _ in 0..2 {
            let n = ssd.ns_create(1000).await.unwrap();
            ssd.ns_attach(n).await.unwrap();
            ids.push(n);
        }
        let (src, dst) = (ids[0], ids[1]);
        assert_eq!(src, NSID);
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_EA, false, KA, 0).await, Status::Success);
        // B may write the second namespace, but not read NS 1, which A holds for exclusive access
        assert_eq!(ssd.copy_across_on(2, dst, 0, &[(src, 5, 1)], desc).await, CONFLICT);
        assert_eq!(ssd.copy_across_on(1, dst, 0, &[(src, 5, 1)], desc).await, Status::Success, "the holder may");
    });
}

#[test]
fn registrants_only_types_admit_every_registrant() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        // write exclusive - registrants only
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_WE_RO, false, KA, 0).await, Status::Success);
        assert_eq!(io(&ssd, 2, Op::Write, 1).await, Status::Success, "B is a registrant");
        assert_eq!(io(&ssd, 3, Op::Write, 1).await, CONFLICT);
        assert_eq!(io(&ssd, 3, Op::Read, 1).await, Status::Success);
        // exclusive access - registrants only
        assert_eq!(ssd.rsv_release(1, NSID, 0, RT_WE_RO, false, KA).await, Status::Success);
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_EA_RO, false, KA, 0).await, Status::Success);
        assert_eq!(io(&ssd, 2, Op::Read, 1).await, Status::Success);
        assert_eq!(io(&ssd, 3, Op::Read, 1).await, CONFLICT);
        assert_eq!(io(&ssd, 3, Op::Write, 1).await, CONFLICT);
    });
}

#[test]
fn all_registrants_types_make_everyone_a_holder() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        assert_eq!(ssd.rsv_acquire(2, NSID, 0, RT_WE_AR, false, KB, 0).await, Status::Success);
        let r = ssd.rsv_report(3, NSID, false).await.unwrap();
        assert_eq!(r.rtype, RT_WE_AR);
        assert!(r.entries.iter().all(|e| e.holds), "every registrant holds it");
        assert_eq!(ssd.rsv_state(NSID).unwrap().holder, None);
        assert_eq!(io(&ssd, 1, Op::Write, 2).await, Status::Success);
        assert_eq!(io(&ssd, 2, Op::Write, 2).await, Status::Success);
        assert_eq!(io(&ssd, 3, Op::Write, 2).await, CONFLICT);
        assert_eq!(io(&ssd, 3, Op::Read, 2).await, Status::Success);
        // the last registrant leaving ends it
        assert_eq!(ssd.rsv_register(1, NSID, 1, false, 0, KA, 0).await, Status::Success);
        assert_eq!(ssd.rsv_state(NSID).unwrap().rtype, RT_WE_AR);
        assert_eq!(ssd.rsv_register(2, NSID, 1, false, 0, KB, 0).await, Status::Success);
        assert_eq!(ssd.rsv_state(NSID).unwrap().rtype, 0);
        assert_eq!(io(&ssd, 3, Op::Write, 2).await, Status::Success);
        // exclusive access, all registrants
        reg(&ssd, 1, KA).await;
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_EA_AR, false, KA, 0).await, Status::Success);
        assert_eq!(io(&ssd, 3, Op::Read, 2).await, CONFLICT);
    });
}

#[test]
fn acquire_rules() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        // not registered
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_WE, false, KA, 0).await, CONFLICT);
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        // wrong key, but IEKEY gets around it
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_WE, false, 7, 0).await, CONFLICT);
        // bad types / actions
        for rt in [0u8, 7, 255] {
            assert_eq!(ssd.rsv_acquire(1, NSID, 0, rt, false, KA, 0).await, INVALID, "rtype {rt}");
        }
        assert_eq!(ssd.rsv_acquire(1, NSID, 3, RT_WE, false, KA, 0).await, INVALID);
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_WE, true, 7, 0).await, Status::Success);
        // again with the same type: fine; another type, another host: conflict
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_WE, false, KA, 0).await, Status::Success);
        assert_eq!(ssd.rsv_acquire(1, NSID, 0, RT_EA, false, KA, 0).await, CONFLICT);
        assert_eq!(ssd.rsv_acquire(2, NSID, 0, RT_WE, false, KB, 0).await, CONFLICT);
        assert_eq!(ssd.rsv_stats().acquires, 1);
    });
}

#[test]
fn release_rules() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        // nothing to release
        assert_eq!(ssd.rsv_release(1, NSID, 0, RT_WE, false, KA).await, Status::Success);
        // not registered / wrong key
        assert_eq!(ssd.rsv_release(3, NSID, 0, RT_WE, false, KC).await, CONFLICT);
        assert_eq!(ssd.rsv_release(1, NSID, 0, RT_WE, false, 0).await, CONFLICT);
        ssd.rsv_acquire(1, NSID, 0, RT_WE, false, KA, 0).await;
        // the other registrant is not the holder: nothing happens
        assert_eq!(ssd.rsv_release(2, NSID, 0, RT_WE, false, KB).await, Status::Success);
        assert_eq!(ssd.rsv_state(NSID).unwrap().rtype, RT_WE);
        // wrong type from the holder
        assert_eq!(ssd.rsv_release(1, NSID, 0, RT_EA, false, KA).await, INVALID);
        assert_eq!(ssd.rsv_release(1, NSID, 2, RT_WE, false, KA).await, INVALID);
        // proper release; registrations stay
        assert_eq!(ssd.rsv_release(1, NSID, 0, RT_WE, false, KA).await, Status::Success);
        let st = ssd.rsv_state(NSID).unwrap();
        assert_eq!((st.rtype, st.regs.len(), st.holder), (0, 2, None));
        assert_eq!(io(&ssd, 2, Op::Write, 0).await, Status::Success);
        // exclusive types do not tell anybody
        assert_eq!(ssd.rsv_pending(), 0);
    });
}

#[test]
fn clear_removes_everything() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        ssd.rsv_acquire(1, NSID, 0, RT_EA, false, KA, 0).await;
        assert_eq!(ssd.rsv_release(3, NSID, 1, 0, false, KC).await, CONFLICT, "must be registered");
        assert_eq!(ssd.rsv_release(2, NSID, 1, 0, false, KB).await, Status::Success, "any registrant may clear");
        let r = ssd.rsv_report(1, NSID, false).await.unwrap();
        assert_eq!((r.regctl, r.rtype), (0, 0));
        assert_eq!(io(&ssd, 3, Op::Read, 0).await, Status::Success);
        let n = ssd.rsv_notification(false).await.unwrap();
        assert_eq!((n.kind, n.nsid), (NOTE_REG_PREEMPTED, NSID));
        assert_eq!(ssd.rsv_stats().clears, 1);
    });
}

#[test]
fn preempt_takes_the_reservation_and_notifies_the_loser() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        reg(&ssd, 3, KC).await;
        ssd.rsv_acquire(1, NSID, 0, RT_WE, false, KA, 0).await;
        // PRKEY that nobody has
        assert_eq!(ssd.rsv_acquire(2, NSID, 1, RT_WE, false, KB, 0xDEAD).await, CONFLICT);
        // B preempts A
        assert_eq!(ssd.rsv_acquire(2, NSID, 1, RT_EA, false, KB, KA).await, Status::Success);
        let st = ssd.rsv_state(NSID).unwrap();
        assert_eq!((st.rtype, st.holder), (RT_EA, Some(B)));
        assert_eq!(st.regs.iter().map(|r| r.hostid).collect::<Vec<_>>(), vec![B, C]);
        assert_eq!(io(&ssd, 1, Op::Read, 0).await, CONFLICT, "A lost its registration and the new type blocks readers");
        assert_eq!(io(&ssd, 2, Op::Write, 0).await, Status::Success);
        // the log says: reservation preempted, registration preempted
        let n1 = ssd.rsv_notification(false).await.unwrap();
        assert_eq!((n1.kind, n1.available), (NOTE_RES_PREEMPTED, 1));
        let n2 = ssd.rsv_notification(false).await.unwrap();
        assert_eq!((n2.kind, n2.available), (NOTE_REG_PREEMPTED, 0));
        assert_eq!(n2.count, n1.count + 1);
        assert_eq!(ssd.rsv_stats().preempts, 1);
    });
}

#[test]
fn preempt_by_a_non_holder_with_the_holders_key_and_abort() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        ssd.rsv_acquire(1, NSID, 0, RT_WE_RO, false, KA, 0).await;
        // preempt and abort
        assert_eq!(ssd.rsv_acquire(2, NSID, 2, RT_WE_RO, false, KB, KA).await, Status::Success);
        assert_eq!(ssd.rsv_stats().aborts, 1);
        assert_eq!(ssd.rsv_state(NSID).unwrap().holder, Some(B));
        assert_eq!(ssd.rsv_state(NSID).unwrap().regs.len(), 1);
        // a registrant that preempts itself away is not a thing: PRKEY of the caller alone does not match anybody else
        assert_eq!(ssd.rsv_acquire(2, NSID, 1, RT_WE_RO, false, KB, KB).await, Status::Success);
    });
}

#[test]
fn preempting_an_all_registrants_reservation_with_key_zero_removes_the_others() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        reg(&ssd, 3, KC).await;
        ssd.rsv_acquire(1, NSID, 0, RT_WE_AR, false, KA, 0).await;
        assert_eq!(ssd.rsv_acquire(3, NSID, 1, RT_EA, false, KC, 0).await, Status::Success);
        let st = ssd.rsv_state(NSID).unwrap();
        assert_eq!((st.rtype, st.holder, st.regs.len()), (RT_EA, Some(C), 1));
        // one notification per kind: reservation preempted (the type changed), registration preempted
        assert_eq!(ssd.rsv_pending(), 2);
    });
}

#[test]
fn preempting_a_single_holder_reservation_with_key_zero_matches_nobody() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        ssd.rsv_acquire(1, NSID, 0, RT_WE, false, KA, 0).await;
        // key 0 means "everybody else" only for all-registrants types
        assert_eq!(ssd.rsv_acquire(2, NSID, 1, RT_WE, false, KB, 0).await, CONFLICT);
        let st = ssd.rsv_state(NSID).unwrap();
        assert_eq!((st.holder, st.regs.len()), (Some(A), 2));
    });
}

#[test]
fn holder_unregistering_releases_the_reservation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        ssd.rsv_acquire(1, NSID, 0, RT_WE_RO, false, KA, 0).await;
        assert_eq!(io(&ssd, 3, Op::Write, 0).await, CONFLICT);
        assert_eq!(ssd.rsv_register(1, NSID, 1, false, 0, KA, 0).await, Status::Success);
        assert_eq!(ssd.rsv_state(NSID).unwrap().rtype, 0);
        assert_eq!(io(&ssd, 3, Op::Write, 0).await, Status::Success);
        // B, registered, is told
        let n = ssd.rsv_notification(false).await.unwrap();
        assert_eq!(n.kind, NOTE_RES_RELEASED);
    });
}

#[test]
fn release_of_registrants_only_types_notifies() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        ssd.rsv_acquire(1, NSID, 0, RT_EA_RO, false, KA, 0).await;
        assert_eq!(ssd.rsv_pending(), 0);
        ssd.rsv_release(1, NSID, 0, RT_EA_RO, false, KA).await;
        assert_eq!(ssd.rsv_pending(), 1);
        let n = ssd.rsv_notification(false).await.unwrap();
        assert_eq!((n.kind, n.nsid, n.available), (NOTE_RES_RELEASED, NSID, 0));
        // an empty log reads as a zero entry
        let e = ssd.rsv_notification(false).await.unwrap();
        assert_eq!((e.kind, e.nsid, e.available), (0, 0, 0));
        assert_eq!(e.count, n.count);
    });
}

#[test]
fn notification_mask_feature() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        assert_eq!(ssd.get_feature(FID_RSV_NOTIFY_MASK).await.dw0, 0);
        assert_eq!(ssd.set_rsv_notify_mask(0x4 | 0x1).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.get_feature(FID_RSV_NOTIFY_MASK).await.dw0, 0x4, "only the three mask bits exist");
        ssd.rsv_acquire(1, NSID, 0, RT_WE_RO, false, KA, 0).await;
        ssd.rsv_release(1, NSID, 0, RT_WE_RO, false, KA).await;
        assert_eq!(ssd.rsv_pending(), 0, "release notifications are masked");
        assert_eq!(ssd.rsv_stats().masked, 1);
        // registration preempted still goes through
        ssd.rsv_release(2, NSID, 1, 0, false, KB).await;
        assert_eq!(ssd.rsv_pending(), 1);
        assert_eq!(ssd.set_rsv_notify_mask(0xE).await, NvmeStatus::SUCCESS);
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        ssd.rsv_release(1, NSID, 1, 0, false, KA).await;
        assert_eq!(ssd.rsv_pending(), 1, "everything masked now");
    });
}

#[test]
fn async_event_announces_the_log_page() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        let t = ssd.async_event_request().unwrap();
        ssd.rsv_acquire(1, NSID, 0, RT_WE_RO, false, KA, 0).await;
        ssd.rsv_release(1, NSID, 0, RT_WE_RO, false, KA).await;
        let a = ssd.admin_wait(t).await;
        assert!(a.status.is_success());
        assert_eq!(a.dw0 & 0xFF, AET_IO_CMD_SET as u32);
        assert_eq!(a.dw0 >> 8 & 0xFF, AEI_RSV_LOG as u32);
        assert_eq!(a.dw0 >> 16 & 0xFF, LID_RSV_NOTIFY as u32);
        // a second notification waits until the log has been read
        ssd.rsv_release(2, NSID, 1, 0, false, KB).await;
        assert_eq!(ssd.rsv_pending(), 2);
        let t2 = ssd.async_event_request().unwrap();
        ssd.rsv_notification(false).await.unwrap();
        // reading with RAE clear re-arms and, as one entry is left, announces again
        let a2 = ssd.admin_wait(t2).await;
        assert_eq!(a2.dw0 >> 16 & 0xFF, LID_RSV_NOTIFY as u32);
    });
}

#[test]
fn host_identifier_feature_and_queue_binding() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.create_io_queue_pair(2, 16).await.unwrap();
        // no binding: the Host Identifier feature names the host, 8 byte form
        assert_eq!(ssd.set_host_id(0x77, false).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.rsv_register(1, NSID, 0, false, 0, 0, KA).await, Status::Success);
        assert_eq!(ssd.rsv_register(2, NSID, 0, false, 0, 0, KA).await, Status::Success, "queue 2 is the same host");
        assert_eq!(ssd.rsv_report(1, NSID, false).await.unwrap().regctl, 1);
        assert_eq!(ssd.rsv_report(1, NSID, false).await.unwrap().entries[0].hostid, 0x77);
        // 16 byte form; one registration per host id
        let wide = 0x1234_5678_9ABC_DEF0_1122_3344_5566_7788u128;
        assert_eq!(ssd.set_host_id(wide, true).await, NvmeStatus::SUCCESS);
        assert_eq!(reg(&ssd, 1, KB).await, Status::Success);
        let x = ssd.rsv_report(1, NSID, true).await.unwrap();
        assert_eq!(x.entries.iter().map(|e| e.hostid).collect::<Vec<_>>(), vec![0x77, wide]);
        // plain form truncates the id: the wide one does not fit
        assert_eq!(ssd.rsv_report(1, NSID, false).await.unwrap().entries[1].hostid, wide as u64 as u128);
        // binding wins, and can be removed
        ssd.rsv_bind_queue(2, Some(0x99));
        assert_eq!(reg(&ssd, 2, KC).await, Status::Success);
        assert_eq!(ssd.rsv_state(NSID).unwrap().regs.len(), 3);
        ssd.rsv_bind_queue(2, None);
        assert_eq!(reg(&ssd, 2, KB).await, Status::Success, "back to the feature's id");
    });
}

#[test]
fn host_identifier_get_features() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let buf = ssd.admin_host_buf();
        let mut c = AdminCmd::get_features(FID_HOST_ID, 0);
        c.prp1 = buf;
        assert!(ssd.admin(c).await.status.is_success());
        assert_eq!(ssd.host_copy_out(buf, 8), vec![0; 8]);
        ssd.set_host_id(0xABCD, false).await;
        let mut c = AdminCmd::get_features(FID_HOST_ID, 0);
        c.prp1 = buf;
        assert!(ssd.admin(c).await.status.is_success());
        assert_eq!(ssd.host_copy_out(buf, 8), 0xABCDu64.to_le_bytes());
        // a wide id does not fit the 8 byte form
        ssd.set_host_id(1 << 100, true).await;
        let mut c = AdminCmd::get_features(FID_HOST_ID, 0);
        c.prp1 = buf;
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_FIELD);
        let mut c = AdminCmd::get_features(FID_HOST_ID, 0);
        c.prp1 = buf;
        c.cdw11 = 1;
        assert!(ssd.admin(c).await.status.is_success());
        assert_eq!(ssd.host_copy_out(buf, 16), (1u128 << 100).to_le_bytes());
    });
}

#[test]
fn persistence_across_power_cycle_follows_ptpl() {
    let ssd = Ssd::new();
    let ssd = {
        run(&ssd, async {
            three_hosts(&ssd).await;
            assert_eq!(ptpl(&ssd, NSID).await, 0);
            // CPTPL = 3 in a register command sets PTPL
            assert_eq!(ssd.rsv_register(1, NSID, 0, false, 3, 0, KA).await, Status::Success);
            assert!(ssd.rsv_report(1, NSID, false).await.unwrap().ptpl);
            assert_eq!(ptpl(&ssd, NSID).await, 1);
            reg(&ssd, 2, KB).await;
            ssd.rsv_acquire(1, NSID, 0, RT_WE, false, KA, 0).await;
            ssd.flush().await;
        });
        ssd.power_cycle()
    };
    run(&ssd, async {
        let st = ssd.rsv_state(NSID).expect("kept");
        assert_eq!((st.rtype, st.regs.len(), st.ptpl), (RT_WE, 2, true));
        // CPTPL = 2 clears it again
        ssd.create_io_queue_pair(2, 16).await.unwrap();
        ssd.rsv_bind_queue(1, Some(A));
        assert_eq!(ssd.rsv_register(1, NSID, 2, false, 2, KA, KA).await, Status::Success);
        assert_eq!(ssd.set_rsv_persistence(NSID, true).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.set_rsv_persistence(NSID, false).await, NvmeStatus::SUCCESS);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.rsv_state(NSID), None, "PTPL was 0");
    });
}

#[test]
fn persistence_feature_needs_a_namespace() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.set_rsv_persistence(0, true).await, NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.set_rsv_persistence(0xFFFF_FFFF, true).await, NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.set_rsv_persistence(42, true).await, NvmeStatus::INVALID_NAMESPACE);
    });
}

#[test]
fn controller_reset_keeps_reservations_but_not_the_host_id() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        ssd.rsv_acquire(1, NSID, 0, RT_WE, false, KA, 0).await;
        ssd.set_host_id(5, false).await;
        ssd.set_rsv_notify_mask(0xE).await;
        ssd.hold_in_reset();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        ssd.create_io_queue_pair(1, QUEUE_DEPTH as u16).await.unwrap();
        assert_eq!(ssd.get_feature(FID_RSV_NOTIFY_MASK).await.dw0, 0);
        let st = ssd.rsv_state(NSID).unwrap();
        assert_eq!((st.rtype, st.holder), (RT_WE, Some(A)));
        // queue 1 is host 0 now, not A: it is refused as a writer
        assert_eq!(io(&ssd, 1, Op::Write, 0).await, CONFLICT);
    });
}

#[test]
fn format_and_namespace_deletion_drop_the_state() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        ssd.rsv_acquire(1, NSID, 0, RT_EA, false, KA, 0).await;
        assert!(ssd.rsv_state(NSID).is_some());
        assert_eq!(ssd.format_nvm(0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.rsv_state(NSID), None);
        assert_eq!(io(&ssd, 2, Op::Read, 0).await, Status::Success);
        // deleting the namespace drops it too
        reg(&ssd, 1, KA).await;
        assert!(ssd.rsv_state(NSID).is_some());
        ssd.ns_delete(NSID).await.unwrap();
        assert_eq!(ssd.rsv_state(NSID), None);
    });
}

#[test]
fn reservations_are_per_namespace() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        ssd.ns_delete(NSID).await.unwrap();
        let a = ssd.ns_create(500).await.unwrap();
        let b = ssd.ns_create(500).await.unwrap();
        ssd.ns_attach(a).await.unwrap();
        ssd.ns_attach(b).await.unwrap();
        assert_eq!(ssd.rsv_register(2, a, 0, false, 0, 0, KB).await, Status::Success);
        assert_eq!(ssd.rsv_acquire(2, a, 0, RT_EA, false, KB, 0).await, Status::Success);
        // the other namespace is untouched
        assert_eq!(ssd.rsv_register(1, b, 0, false, 0, 0, KA).await, Status::Success);
        assert_eq!(ssd.rsv_report(1, b, false).await.unwrap().rtype, 0);
        assert_eq!(ssd.rsv_report(1, a, false).await.unwrap().regctl, 1);
        let buf = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.read_ns(a, 0, 1, buf).await, CONFLICT, "A may not read the reserved one ...");
        assert_eq!(ssd.read_ns(b, 0, 1, buf).await, Status::Success, "... but may read the other");
    });
}

#[test]
fn report_reflects_the_generation_and_holder_flags() {
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        reg(&ssd, 1, KA).await;
        reg(&ssd, 2, KB).await;
        ssd.rsv_acquire(2, NSID, 0, RT_WE_RO, false, KB, 0).await;
        let r = ssd.rsv_report(1, NSID, false).await.unwrap();
        assert_eq!(r.gen, 3);
        assert_eq!(r.entries.iter().map(|e| (e.hostid, e.holds)).collect::<Vec<_>>(), vec![(A, false), (B, true)]);
        ssd.rsv_release(2, NSID, 0, RT_WE_RO, false, KB).await;
        assert_eq!(ssd.rsv_report(1, NSID, false).await.unwrap().gen, 4);
        // failed commands do not bump it
        let _ = ssd.rsv_acquire(1, NSID, 0, RT_WE, false, 0, 0).await;
        assert_eq!(ssd.rsv_report(1, NSID, false).await.unwrap().gen, 4);
        assert_eq!(ssd.rsv_stats().reports, 3);
    });
}

/// Reservations on the key-value namespace (KV 1.3 Figures 4 and 5): Register / Acquire work on NSID 4, Store / Delete / Retrieve from
/// a host without access get Reservation Conflict (83h), Exist and List do not; Identify reports RESCAP.  Flush is accepted too.
#[cfg(feature = "kv")]
#[test]
fn the_key_value_namespace_takes_reservations() {
    use nvme_rs::kv::kv_cdw;
    let ssd = Ssd::new();
    run(&ssd, async {
        three_hosts(&ssd).await;
        let buf = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(buf, 8, 0x5A);
        let kv = |q: u16, op: Op, len: u32| {
            let ssd = &ssd;
            async move {
                match ssd.execute_cmd(q, op, nvme_rs::ns::FACTORY_KV_NSID, kv_cdw(b"key", len, 0), buf).await {
                    Ok(c) => c.status,
                    Err(e) => panic!("{e:?}"),
                }
            }
        };
        assert_eq!(kv(2, Op::KvStore, 8).await, Status::Success, "no reservation yet");
        assert_eq!(kv(2, Op::Flush, 0).await, Status::Success, "Flush on the key-value namespace");
        assert_eq!(ssd.rsv_register(1, nvme_rs::ns::FACTORY_KV_NSID, 0, false, 0, 0, KA).await, Status::Success);
        assert_eq!(ssd.rsv_acquire(1, nvme_rs::ns::FACTORY_KV_NSID, 0, RT_EA, false, KA, 0).await, Status::Success);
        // the holder goes on; another host is refused the data commands, not Exist / List / Flush
        assert_eq!(kv(1, Op::KvStore, 8).await, Status::Success);
        assert_eq!(kv(1, Op::KvRetrieve, 8).await, Status::Success);
        for op in [Op::KvStore, Op::KvRetrieve, Op::KvDelete] {
            assert_eq!(kv(3, op, 8).await, CONFLICT, "{op:?}");
        }
        assert_eq!(kv(3, Op::KvExist, 0).await, Status::Success);
        assert_eq!(kv(3, Op::KvList, 64).await, Status::Success);
        assert_eq!(kv(3, Op::Flush, 0).await, Status::Success);
        // released: everyone again
        assert_eq!(ssd.rsv_release(1, nvme_rs::ns::FACTORY_KV_NSID, 0, RT_EA, false, KA).await, Status::Success);
        assert_eq!(kv(3, Op::KvDelete, 0).await, Status::Success);
        // Identify Namespace (CSI 01h) byte 27: RESCAP
        let id = ssd.identify_csi(nvme_rs::nvme::CNS_NVM_NAMESPACE, nvme_rs::ns::FACTORY_KV_NSID, nvme_rs::nvme::CSI_KV).await.unwrap();
        assert_eq!(id[27], RESCAP_VALUE);
    });
}
