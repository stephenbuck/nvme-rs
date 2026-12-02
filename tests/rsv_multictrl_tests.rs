//! Reservations across controllers of one subsystem (feature `rsv`): registrations per (host, controller), real CNTLIDs in reports,
//! per-controller Host Identifier / mask / notification log, notifications delivered to the affected controllers, preempt and abort.
//!
//! Run:  cargo test --release --features sim --test rsv_multictrl_tests

use std::future::Future;

use embassy_futures::select::{select, Either};
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::rsv::*;
use ssd_dma_fw_embassy::time::sleep_ns;
use ssd_dma_fw_embassy::{sim, Ssd, Status};

const A: u128 = 0xA;
const B: u128 = 0xB;
const KA: u64 = 0x1111;
const KB: u64 = 0x2222;
const CONFLICT: Status = Status::Other(NvmeStatus::RESERVATION_CONFLICT);

fn run2<R>(a: &Ssd, b: &Ssd, body: impl Future<Output = R>) -> R {
    sim::run(async {
        match select(select(a.firmware(), b.firmware()), body).await {
            Either::First(_) => unreachable!(),
            Either::Second(v) => v,
        }
    })
}

/// Two controllers, one shared namespace attached to both; host A on queue 1 of controller 0, host B on queue 1 of controller 8.
async fn setup(a: &Ssd, b: &Ssd) -> u32 {
    a.ns_delete(1).await.unwrap();
    let n = a.ns_create_shared(64).await.unwrap();
    a.ns_attach_ids(n, true, &[0, 8]).await.unwrap();
    a.rsv_bind_queue(1, Some(A));
    b.rsv_bind_queue(1, Some(B));
    n
}

fn buf(ssd: &Ssd) -> u64 {
    let p = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(p, PAGE_SIZE, 0x5A);
    p
}

#[test]
fn two_initiators_on_two_controllers_conflict() {
    let a = Ssd::new();
    let b = a.add_controller().unwrap();
    run2(&a, &b, async {
        let n = setup(&a, &b).await;
        assert_eq!(a.rsv_register(1, n, 0, false, 0, 0, KA).await, Status::Success);
        assert_eq!(b.rsv_register(1, n, 0, false, 0, 0, KB).await, Status::Success);
        assert_eq!(a.rsv_acquire(1, n, 0, RT_WE, false, KA, 0).await, Status::Success);
        let (pa, pb) = (buf(&a), buf(&b));
        assert_eq!(a.write_ns(n, 1, 1, pa).await, Status::Success);
        assert_eq!(b.write_ns(n, 1, 1, pb).await, CONFLICT, "B is not the holder");
        assert_eq!(b.read_ns(n, 1, 1, pb).await, Status::Success, "Write Exclusive admits readers");
        // the report names the controller each host registered through
        let r = b.rsv_report(1, n, true).await.unwrap();
        let mut e: Vec<_> = r.entries.iter().map(|e| (e.hostid, e.cntlid, e.holds)).collect();
        e.sort();
        assert_eq!(e, vec![(A, 0, true), (B, 8, false)]);
    });
}

#[test]
fn the_same_host_registers_through_each_controller() {
    let a = Ssd::new();
    let b = a.add_controller().unwrap();
    run2(&a, &b, async {
        let n = setup(&a, &b).await;
        b.rsv_bind_queue(1, Some(A)); // the same host reaches the namespace through both controllers
        assert_eq!(a.rsv_register(1, n, 0, false, 0, 0, KA).await, Status::Success);
        let (pa, pb) = (buf(&a), buf(&b));
        assert_eq!(a.rsv_acquire(1, n, 0, RT_WE_RO, false, KA, 0).await, Status::Success);
        assert_eq!(b.write_ns(n, 2, 1, pb).await, CONFLICT, "registered only through controller 0");
        assert_eq!(b.rsv_register(1, n, 0, false, 0, 0, KA).await, Status::Success);
        assert_eq!(b.write_ns(n, 2, 1, pb).await, Status::Success);
        assert_eq!(a.write_ns(n, 2, 1, pa).await, Status::Success);
        let r = a.rsv_report(1, n, true).await.unwrap();
        assert_eq!((r.regctl, r.entries.len()), (2, 2));
        // unregistering through one controller leaves the other registration (and the reservation)
        assert_eq!(b.rsv_register(1, n, 1, false, 0, KA, 0).await, Status::Success);
        assert_eq!(a.rsv_state(n).unwrap().rtype, RT_WE_RO);
        assert_eq!(a.rsv_state(n).unwrap().regs.len(), 1);
    });
}

#[test]
fn preempting_from_b_notifies_a_on_its_own_controller() {
    let a = Ssd::new();
    let b = a.add_controller().unwrap();
    run2(&a, &b, async {
        let n = setup(&a, &b).await;
        a.rsv_register(1, n, 0, false, 0, 0, KA).await;
        b.rsv_register(1, n, 0, false, 0, 0, KB).await;
        a.rsv_acquire(1, n, 0, RT_WE, false, KA, 0).await;
        let t = a.async_event_request().unwrap(); // parked on controller 0
        assert_eq!(b.rsv_acquire(1, n, 1, RT_WE, false, KB, KA).await, Status::Success);
        let e = a.admin_wait(t).await; // raised by controller 0's own admin task
        assert_eq!((e.dw0 & 0xFF, e.dw0 >> 16 & 0xFF), (AET_IO_CMD_SET as u32, LID_RSV_NOTIFY as u32));
        assert_eq!((a.rsv_pending(), b.rsv_pending()), (2, 0), "only A's controller has entries");
        let n1 = a.rsv_notification(false).await.unwrap();
        let n2 = a.rsv_notification(false).await.unwrap();
        assert_eq!((n1.kind, n2.kind, n1.nsid), (NOTE_RES_PREEMPTED, NOTE_REG_PREEMPTED, n));
        assert_eq!(b.rsv_notification(false).await.unwrap().kind, 0, "B's log is empty");
        let st = b.rsv_state(n).unwrap();
        assert_eq!((st.holder, st.regs.len(), st.regs[0].cntlid), (Some(B), 1, 8));
        assert_eq!(a.write_ns(n, 3, 1, buf(&a)).await, CONFLICT);
    });
}

#[test]
fn host_identifier_and_mask_are_per_controller() {
    let a = Ssd::new();
    let b = a.add_controller().unwrap();
    run2(&a, &b, async {
        let n = setup(&a, &b).await;
        a.rsv_bind_queue(1, None);
        b.rsv_bind_queue(1, None);
        assert_eq!(a.set_host_id(0x11, false).await, NvmeStatus::SUCCESS);
        assert_eq!(b.set_host_id(0x22, false).await, NvmeStatus::SUCCESS);
        a.rsv_register(1, n, 0, false, 0, 0, KA).await;
        b.rsv_register(1, n, 0, false, 0, 0, KA).await;
        let r = a.rsv_report(1, n, true).await.unwrap();
        let mut e: Vec<_> = r.entries.iter().map(|e| (e.hostid, e.cntlid)).collect();
        e.sort();
        assert_eq!(e, vec![(0x11, 0), (0x22, 8)], "the Host Identifier of one controller does not change the other's");
        // the mask: A masks everything, which does not stop notifications for B's controller
        assert!(a.set_rsv_notify_mask(0xE).await.is_success());
        a.rsv_acquire(1, n, 0, RT_WE_RO, false, KA, 0).await;
        a.rsv_release(1, n, 0, RT_WE_RO, false, KA).await;
        assert_eq!((a.rsv_pending(), b.rsv_pending()), (0, 1));
        // B masks too: the next one is counted as masked
        assert!(b.set_rsv_notify_mask(0xE).await.is_success());
        a.rsv_acquire(1, n, 0, RT_WE_RO, false, KA, 0).await;
        a.rsv_release(1, n, 0, RT_WE_RO, false, KA).await;
        assert_eq!(b.rsv_pending(), 1);
        assert_eq!(a.rsv_stats().masked, 1);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn preempt_and_abort_fails_the_commands_of_the_preempted_host() {
    // A's write is racing B's Preempt and Abort: sweep B's delay.  Whatever the timing, A sees success (it finished first), a conflict (it
    // started after the preempt) or the abort status, and for some delay the write is caught in flight.
    let mut seen = std::collections::BTreeSet::new();
    for delay in (0..80_000u64).step_by(2_000) {
        let a = Ssd::new();
        let b = a.add_controller().unwrap();
        let st = run2(&a, &b, async {
            let n = setup(&a, &b).await;
            a.rsv_register(1, n, 0, false, 0, 0, KA).await;
            b.rsv_register(1, n, 0, false, 0, 0, KB).await;
            a.rsv_acquire(1, n, 0, RT_WE_AR, false, KA, 0).await;
            let t = a.submit_on_ns(1, n, ssd_dma_fw_embassy::Op::Write, 4, 1, buf(&a)).unwrap();
            sleep_ns(delay).await;
            assert_eq!(b.rsv_acquire(1, n, 2, RT_WE, false, KB, KA).await, Status::Success);
            assert_eq!(b.rsv_stats().aborts, 1);
            a.wait(t).await.status
        });
        seen.insert(format!("{st:?}"));
    }
    let aborted = format!("{:?}", Status::Other(NvmeStatus::ABORTED_PREEMPT));
    assert!(seen.contains(&aborted), "no delay caught the write in flight: {seen:?}");
    assert!(seen.iter().all(|s| *s == aborted || *s == format!("{:?}", Status::Success) || *s == format!("{CONFLICT:?}")), "{seen:?}");
}
