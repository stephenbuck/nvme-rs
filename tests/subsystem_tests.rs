//! Subsystem-wide behaviour with several controllers: ANA (groups, per-controller path states, log page 0Ch, gating, event), Flush and Format
//! across controllers, registrations of a controller that goes away, and a power cycle with other controllers attached.
//!
//! Run:  cargo test --release --features sim --test subsystem_tests

use std::future::Future;

use embassy_futures::select::{select, Either};
use nvme_rs::ana::*;
use nvme_rs::config::*;
use nvme_rs::ns::build_ns_create_data_shared;
use nvme_rs::nvme::*;
use nvme_rs::{sim, AdminCmd, Ssd, Status};

fn run2<R>(a: &Ssd, b: &Ssd, body: impl Future<Output = R>) -> R {
    sim::run(async {
        match select(select(a.firmware(), b.firmware()), body).await {
            Either::First(_) => unreachable!(),
            Either::Second(v) => v,
        }
    })
}

fn pair() -> (Ssd, Ssd) {
    let a = Ssd::new();
    let b = a.add_controller().unwrap();
    (a, b)
}

fn buf(ssd: &Ssd, byte: u8) -> u64 {
    let p = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(p, PAGE_SIZE, byte);
    p
}

/// A shared namespace of 64 blocks in ANA group `g`, attached to controllers 0 and 8 (NSID 1 deleted first).
async fn shared_in_group(a: &Ssd, g: u32) -> u32 {
    let mut d = build_ns_create_data_shared(64, 64);
    d[92..96].copy_from_slice(&g.to_le_bytes());
    let n = a.ns_create_raw(&d, 0).await.unwrap();
    a.ns_attach_ids(n, true, &[0, 8]).await.unwrap();
    n
}

fn group(l: &AnaLog, id: u32) -> &AnaGroup {
    l.groups.iter().find(|g| g.id == id).unwrap_or_else(|| panic!("group {id} in {l:?}"))
}

// ---- ANA ----------------------------------------------------------------------------------------------

#[test]
fn ana_identify_and_the_default_log() {
    let (a, b) = pair();
    run2(&a, &b, async {
        let i = a.identify_controller().await.unwrap();
        assert_eq!(i.cmic & 8, 8, "CMIC bit 3: ANA reporting");
        let l = a.ana_log(false, true).await.unwrap();
        assert_eq!(l.groups.len(), 1);
        assert_eq!((l.groups[0].id, l.groups[0].state), (1, ANA_OPTIMIZED));
        assert!(l.groups[0].nsids.contains(&1));
        assert_eq!(a.ana_group_of(1), 1);
        assert_eq!(a.ana_state(8, 1), Some(ANA_OPTIMIZED));
        assert_eq!(a.ana_state(5, 1), None, "no such controller");
        assert_eq!(a.ana_set_state(0, 5, ANA_OPTIMIZED), Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(a.ana_set_state(0, 1, 9), Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(a.ana_set_state(77, 1, 1), Err(NvmeStatus::INVALID_CONTROLLER_ID));
    });
}

#[test]
fn ana_group_at_create_and_the_log_shows_it() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = shared_in_group(&a, 3).await;
        assert_eq!(a.ana_group_of(n), 3);
        let l = b.ana_log(false, true).await.unwrap();
        // group 1 holds the fixed namespaces (compute, local memory, key-value, zoned); the new namespace is alone in group 3
        assert_eq!(group(&l, 3).nsids, vec![n]);
        assert!(!group(&l, 1).nsids.contains(&n));
        let rgo = b.ana_log(true, true).await.unwrap();
        assert_eq!((group(&rgo, 3).nnsids, group(&rgo, 3).nsids.len()), (1, 0), "RGO: no NSID list");
        // the create refuses a group the subsystem does not have
        let mut d = build_ns_create_data_shared(8, 8);
        d[92..96].copy_from_slice(&(ANA_GROUPS as u32 + 1).to_le_bytes());
        assert_eq!(a.ns_create_raw(&d, 0).await, Err(NvmeStatus::ANA_GROUP_ID_INVALID));
        // the group count moved with the membership
        a.ns_delete(n).await.unwrap();
        assert!(a.ana_log(false, true).await.unwrap().change_count > l.change_count);
    });
}

#[test]
fn ana_failover_moves_the_traffic_to_the_other_controller() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = shared_in_group(&a, 2).await;
        let (pa, pb) = (buf(&a, 0x11), buf(&b, 0x22));
        assert_eq!(a.write_ns(n, 0, 1, pa).await, Status::Success);
        // non-optimized still serves
        a.ana_set_state(0, 2, ANA_NON_OPTIMIZED).unwrap();
        assert_eq!(a.write_ns(n, 1, 1, pa).await, Status::Success);
        assert_eq!(group(&a.ana_log(false, true).await.unwrap(), 2).state, ANA_NON_OPTIMIZED);
        assert_eq!(group(&b.ana_log(false, true).await.unwrap(), 2).state, ANA_OPTIMIZED, "per controller");
        // inaccessible / persistent loss / change fail with a path status; the other controller serves
        for (st, want) in [(ANA_INACCESSIBLE, NvmeStatus::ANA_INACCESSIBLE), (ANA_PERSISTENT_LOSS, NvmeStatus::ANA_PERSISTENT_LOSS), (ANA_CHANGE, NvmeStatus::ANA_TRANSITION)] {
            a.ana_set_state(0, 2, st).unwrap();
            assert_eq!(a.write_ns(n, 2, 1, pa).await, Status::Other(want), "state {st}");
            assert_eq!(a.read_ns(n, 0, 1, pa).await, Status::Other(want));
            assert_eq!(b.write_ns(n, 2, 1, pb).await, Status::Success);
            assert!(!want.dnr, "a path error may be retried on another path");
        }
        // data written through B is what A reads once its path is back
        a.ana_set_state(0, 2, ANA_OPTIMIZED).unwrap();
        assert_eq!(a.read_ns(n, 2, 1, pa).await, Status::Success);
        assert_eq!(a.host_copy_out(pa, PAGE_SIZE), vec![0x22; PAGE_SIZE]);
        // a namespace in another group is not affected
        a.ana_set_state(0, 1, ANA_INACCESSIBLE).unwrap();
        assert_eq!(a.read_ns(n, 2, 1, pa).await, Status::Success);
    });
}

#[test]
fn ana_change_event_and_log_counts() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let _n = shared_in_group(&a, 1).await;
        for s in [&a, &b] {
            assert!(s.set_feature(FID_ASYNC_EVENT_CFG, AEC_ANA_NOTICE).await.status.is_success());
        }
        let before = a.ana_log(false, true).await.unwrap();
        let pa = a.admin_submit(AdminCmd { opcode: OP_ASYNC_EVENT_REQUEST, ..Default::default() }).unwrap();
        let pb = b.admin_submit(AdminCmd { opcode: OP_ASYNC_EVENT_REQUEST, ..Default::default() }).unwrap();
        // setting a state raises the event on the controller concerned (here B, set from A)
        a.ana_set_state(8, 1, ANA_NON_OPTIMIZED).unwrap();
        let cb = b.admin_wait(pb).await;
        assert_eq!((cb.dw0 & 0xFF, cb.dw0 >> 8 & 0xFF, cb.dw0 >> 16 & 0xFF), (AET_NOTICE as u32, AEI_NOTICE_ANA_CHANGE as u32, LID_ANA as u32));
        let after = b.ana_log(false, false).await.unwrap(); // reading it re-arms the event
        assert_eq!(after.change_count, before.change_count + 1);
        assert_eq!(group(&after, 1).change_count, group(&before, 1).change_count + 1);
        assert_eq!(group(&after, 1).state, ANA_NON_OPTIMIZED);
        // the same state again is no change
        a.ana_set_state(8, 1, ANA_NON_OPTIMIZED).unwrap();
        assert_eq!(b.ana_log(false, true).await.unwrap().change_count, after.change_count);
        // controller A got no event for B's state
        assert_eq!(a.aer_pending().0, 0);
        let _ = pa;
    });
}

#[cfg(feature = "shell")]
#[test]
fn ana_shell_command() {
    let (a, b) = pair();
    run2(&a, &b, async {
        let out = a.shell_exec("ana 8 1 inacc").await.to_string();
        assert!(out.contains("controller 8 group 1: inacc"), "{out}");
        assert_eq!(a.ana_state(8, 1), Some(ANA_INACCESSIBLE));
        let t = a.shell_exec("ana").await.to_string();
        assert!(t.contains("optimized") && t.contains("inaccessible"), "{t}");
        assert!(a.shell_exec("ana 8 1 bogus").await.to_string().contains("state:"));
    });
}

// ---- Flush, Format -------------------------------------------------------------------------------------

#[test]
fn flush_on_one_controller_makes_the_deallocations_of_another_durable() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = shared_in_group(&a, 1).await;
        let p = buf(&a, 0x77);
        for i in 0..4 {
            assert_eq!(a.write_ns(n, i, 1, p).await, Status::Success);
        }
        assert_eq!(a.trim_ns(n, 1, 2).await, Status::Success);
        assert!(a.ftl.lock().await.meta_stats().journal_pending > 0, "A's deallocation waits in the journal buffer");
        assert_eq!(b.flush().await, Status::Success);
        assert_eq!(a.ftl.lock().await.meta_stats().journal_pending, 0, "B's flush wrote the shared journal");
    });
}

#[test]
fn format_holds_off_other_controllers_and_drops_their_cache() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = shared_in_group(&a, 1).await;
        let pb = buf(&b, 0x5C);
        assert_eq!(b.write_ns(n, 3, 1, pb).await, Status::Success); // still in B's write cache
        assert_eq!(a.format_nvm(0).await, NvmeStatus::SUCCESS);
        let r = b.host_alloc(PAGE_SIZE);
        let s = b.read_ns(n, 3, 1, r).await;
        assert!(s != Status::Success || b.host_copy_out(r, PAGE_SIZE) != vec![0x5C; PAGE_SIZE], "the formatted data is gone on B too");
        // the gate is open again on both
        assert_eq!(b.write_ns(n, 3, 1, pb).await, Status::Success);
        assert_eq!(a.write_ns(n, 4, 1, buf(&a, 1)).await, Status::Success);
    });
}

// ---- a controller goes away; power cycle with several controllers ----------------------------------------

#[cfg(feature = "rsv")]
#[test]
fn registrations_of_a_detached_controller_are_removed() {
    use nvme_rs::rsv::*;
    let (a, b) = pair();
    let (ha, hb) = (0xA_u128, 0xB_u128);
    let n = run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = shared_in_group(&a, 1).await;
        a.rsv_bind_queue(1, Some(ha));
        b.rsv_bind_queue(1, Some(hb));
        assert_eq!(a.rsv_register(1, n, 0, false, 0, 0, 0x11).await, Status::Success);
        assert_eq!(b.rsv_register(1, n, 0, false, 0, 0, 0x22).await, Status::Success);
        assert_eq!(a.rsv_acquire(1, n, 0, RT_WE_RO, false, 0x11, 0).await, Status::Success);
        assert_eq!(a.rsv_report(1, n, true).await.unwrap().entries.len(), 2);
        n
    });
    b.detach();
    sim::run(a.drive(async {
        let r = a.rsv_report(1, n, true).await.unwrap();
        assert_eq!(r.entries.len(), 2 - 1, "B's registration is gone");
        assert_eq!(r.entries[0].hostid, ha);
        assert_eq!(a.sub.controller_count(), 1);
    }));
}

#[cfg(feature = "rsv")]
#[test]
fn registrations_of_a_controller_dropped_without_detach_are_removed() {
    use nvme_rs::rsv::*;
    let (a, b) = pair();
    let (ha, hb) = (0xA_u128, 0xB_u128);
    let n = run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = shared_in_group(&a, 1).await;
        a.rsv_bind_queue(1, Some(ha));
        b.rsv_bind_queue(1, Some(hb));
        assert_eq!(a.rsv_register(1, n, 0, false, 0, 0, 0x11).await, Status::Success);
        assert_eq!(b.rsv_register(1, n, 0, false, 0, 0, 0x22).await, Status::Success);
        assert_eq!(a.rsv_acquire(1, n, 0, RT_WE_RO, false, 0x11, 0).await, Status::Success);
        assert_eq!(a.rsv_report(1, n, true).await.unwrap().entries.len(), 2);
        n
    });
    drop(b); // no `detach`
    sim::run(a.drive(async {
        let r = a.rsv_report(1, n, true).await.unwrap();
        assert_eq!(r.entries.len(), 2 - 1, "B's registration is gone");
        assert_eq!(r.entries[0].hostid, ha);
        assert_eq!(a.sub.controller_count(), 1);
    }));
}

#[test]
fn power_cycle_with_other_controllers_attached() {
    let (a, b) = pair();
    let n = run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = shared_in_group(&a, 2).await;
        assert_eq!(a.write_ns(n, 7, 1, buf(&a, 0x6E)).await, Status::Success);
        assert_eq!(b.flush().await, Status::Success); // durable (and a flush through B covers A's write)
        assert!(a.set_feature(FID_ASYNC_EVENT_CFG, AEC_ANA_NOTICE).await.status.is_success());
        n
    });
    let mut v = a.power_cycle_with(vec![b]);
    let (a, b) = (v.remove(0), v.remove(0));
    assert_eq!((a.cntlid(), b.cntlid()), (0, 8));
    assert_eq!(a.sub.controller_ids(), vec![0, 8]);
    let count = run2(&a, &b, async {
        // the shared namespace, its attachment, its ANA group and its data are back, through both controllers
        assert_eq!(a.ana_group_of(n), 2);
        assert_eq!(b.identify_ns_controllers(n).await.unwrap(), vec![0, 8]);
        let r = b.host_alloc(PAGE_SIZE);
        assert_eq!(b.read_ns(n, 7, 1, r).await, Status::Success);
        assert_eq!(b.host_copy_out(r, PAGE_SIZE), vec![0x6E; PAGE_SIZE]);
        // nothing was set before: optimized
        assert_eq!(a.ana_state(8, 2), Some(ANA_OPTIMIZED));
        // a state that was set stays set across the next power cycle, with the change counts
        a.ana_set_state(8, 2, ANA_INACCESSIBLE).unwrap();
        a.ana_set_state(0, 1, ANA_NON_OPTIMIZED).unwrap();
        a.ana_log(false, true).await.unwrap().change_count
    });
    let mut v = a.power_cycle_with(vec![b]);
    let (a, b) = (v.remove(0), v.remove(0));
    run2(&a, &b, async {
        assert_eq!(a.ana_state(8, 2), Some(ANA_INACCESSIBLE), "the state of the other controller");
        assert_eq!(a.ana_state(0, 1), Some(ANA_NON_OPTIMIZED));
        assert_eq!(a.ana_state(0, 2), Some(ANA_OPTIMIZED));
        assert_eq!(b.ana_log(false, true).await.unwrap().change_count, count, "the change count did not go back");
    });
}

// ---- Streams, FDP and zones belong to the subsystem, not to one controller ---------------------------

#[cfg(feature = "streams")]
#[test]
fn streams_allocated_through_one_controller_are_the_namespaces() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = shared_in_group(&a, 1).await;
        assert!(a.streams_enable(true).await.is_success());
        assert_eq!(b.streams_allocate(n, 2).await, Err(NvmeStatus::INVALID_FIELD), "streams are not enabled on B");
        assert!(b.streams_enable(true).await.is_success());
        assert_eq!(a.streams_allocate(n, 3).await, Ok(3));
        assert_eq!(b.streams_params(n).await.unwrap().nsa, 3, "B sees what A allocated");
        assert_eq!(b.streams_allocate(n, 1).await, Err(NvmeStatus::COMMAND_SEQUENCE_ERROR), "already allocated: counted once");
        assert_eq!(b.streams_release_all(n).await, NvmeStatus::SUCCESS);
        assert_eq!(a.streams_params(n).await.unwrap().nsa, 0);
        // switching it off on one controller keeps the other's streams; the last one off releases them
        assert_eq!(a.streams_allocate(n, 2).await, Ok(2));
        assert!(a.streams_enable(false).await.is_success());
        assert_eq!(b.streams_params(n).await.unwrap().nsa, 2);
        assert!(b.streams_enable(false).await.is_success());
        assert!(a.streams_enable(true).await.is_success());
        assert_eq!(a.streams_params(n).await.unwrap().nsa, 0);
    });
}

#[cfg(feature = "fdp")]
#[test]
fn fdp_is_one_configuration_for_the_subsystem() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        assert_eq!(a.fdp_set(true, 1).await, NvmeStatus::SUCCESS);
        assert_eq!(b.fdp_get().await, Ok((true, 1)));
        assert_eq!(b.fdp_set(false, 1).await, NvmeStatus::SUCCESS);
        assert_eq!(a.fdp_get().await.map(|g| g.0), Ok(false));
    });
}

#[cfg(feature = "zns")]
#[test]
fn zone_resources_are_counted_once_for_all_controllers() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_create_zns().await.unwrap(); // the zoned namespace is the subsystem's: one create serves both
        let z = |i: u64| i * ZNS_ZONE_SIZE;
        for i in 0..ZNS_MAX_OPEN as u64 {
            a.zns_open(z(i)).await.unwrap();
        }
        assert_eq!(b.zns_zone(z(0)).await.unwrap().state, nvme_rs::zns::ZoneState::ExpOpen, "zone state is shared");
        assert_eq!(b.zns_open(z(ZNS_MAX_OPEN as u64)).await, Err(NvmeStatus::TOO_MANY_OPEN_ZONES), "the open count is the subsystem's");
        b.zns_close(z(0)).await.unwrap();
        a.zns_open(z(ZNS_MAX_OPEN as u64)).await.unwrap();
    });
}

// ---- reachability logs ---------------------------------------------------------------------------

#[test]
fn reachability_logs_follow_the_ana_groups() {
    let (a, b) = pair();
    run2(&a, &b, async {
        // 2.1+ only
        let (groups_before, _) = (a.reach_groups().await.unwrap(), ());
        assert!(groups_before.1.iter().any(|g| g.0 == 1 && g.2.contains(&1)), "group 1 holds namespace 1: {groups_before:?}");
        let (_, assoc) = a.reach_assocs().await.unwrap();
        assert_eq!(assoc.len(), 1);
        assert_eq!(assoc[0].0, 1);
        assert_eq!(assoc[0].1, 1, "reachable");
        assert!(assoc[0].2.contains(&1));
        // a shareable namespace in group 2 appears as its own reachability group
        a.ns_delete(1).await.unwrap();
        let n = {
            let mut d = build_ns_create_data_shared(64, 64);
            d[92..96].copy_from_slice(&2u32.to_le_bytes());
            a.ns_create_raw(&d, 0).await.unwrap()
        };
        a.ns_attach(n).await.unwrap();
        let (c0, groups) = a.reach_groups().await.unwrap();
        assert!(groups.iter().any(|g| g.0 == 2 && g.2 == vec![n]), "{groups:?}");
        let (_, assoc) = a.reach_assocs().await.unwrap();
        assert!(assoc[0].2.contains(&2));
        // every path to group 2 lost on this controller: it is no longer in a reachable association alone
        let cid = a.cntlid();
        for g in 1..=4 {
            a.ana_set_state(cid, g, ANA_INACCESSIBLE).unwrap();
        }
        let (c1, _) = a.reach_groups().await.unwrap();
        assert!(c1 > c0, "the change count moved");
        let (_, assoc) = a.reach_assocs().await.unwrap();
        assert_eq!(assoc[0].1, 2, "nothing reachable: {assoc:?}");
    });
}

#[test]
fn reachability_logs_need_nvme_2_1() {
    use nvme_rs::NvmeVersion;
    let ssd = Ssd::with_version(NvmeVersion::V2_0);
    sim::run(ssd.drive(async {
        assert_eq!(ssd.reach_groups().await.unwrap_err(), NvmeStatus::INVALID_LOG_PAGE);
    }));
}

#[cfg(feature = "zns")]
#[test]
fn zone_changes_made_through_one_controller_are_noticed_by_the_other() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_create_zns().await.unwrap(); // the zoned namespace is the subsystem's: one create serves both
        for s in [&a, &b] {
            assert!(s.set_feature(FID_ASYNC_EVENT_CFG, AEC_ZONE_NOTICE).await.status.is_success());
        }
        let pb = b.admin_submit(AdminCmd { opcode: OP_ASYNC_EVENT_REQUEST, ..Default::default() }).unwrap();
        a.zns_open(2 * ZNS_ZONE_SIZE).await.unwrap();
        let c = b.admin_wait(pb).await;
        assert_eq!((c.dw0 & 0xFF, c.dw0 >> 8 & 0xFF, c.dw0 >> 16 & 0xFF), (AET_NOTICE as u32, AEI_NOTICE_ZONE_CHANGED as u32, LID_CHANGED_ZONE_LIST as u32));
        let lb = b.get_log_page(LID_CHANGED_ZONE_LIST, 4096, false).await.unwrap();
        assert_eq!(u16::from_le_bytes([lb[0], lb[1]]), 1);
        assert_eq!(u64::from_le_bytes(lb[8..16].try_into().unwrap()), 2 * ZNS_ZONE_SIZE);
        let la = a.get_log_page(LID_CHANGED_ZONE_LIST, 4096, false).await.unwrap();
        assert_eq!(u16::from_le_bytes([la[0], la[1]]), 0, "the controller that did it is not told");
    });
}
