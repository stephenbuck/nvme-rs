//! Several controllers over one NVM subsystem: shared media and namespaces, per-controller attachment, identity, events.
//!
//! Run:  cargo test --release --features sim --test multictrl_tests

use std::future::Future;

use embassy_futures::select::{select, Either};
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::subsystem::*;
use ssd_dma_fw_embassy::{sim, Ssd, Status};

/// Run both controllers' firmware and `body`.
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
    let b = a.add_controller().expect("a second controller");
    (a, b)
}

fn fill(ssd: &Ssd, byte: u8) -> u64 {
    let buf = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(buf, PAGE_SIZE, byte);
    buf
}

#[test]
fn identities_and_limits() {
    let (a, b) = pair();
    assert_eq!((a.cntlid(), b.cntlid()), (0, 8));
    assert_eq!(a.sub.controller_ids(), vec![0, 8]);
    assert!(std::rc::Rc::ptr_eq(&a.sub, &b.sub));
    run2(&a, &b, async {
        let (ia, ib) = (a.identify_controller().await.unwrap(), b.identify_controller().await.unwrap());
        assert_eq!((ia.cntlid, ib.cntlid), (0, 8));
        assert_eq!((ia.cmic & 2, ib.cmic & 2), (2, 2), "CMIC bit 1: multi-controller subsystem");
        assert_eq!(a.identify_controller_list(0).await.unwrap(), vec![0, 8]);
        assert_eq!(b.identify_controller_list(1).await.unwrap(), vec![8], "start at CNTLID 1");
    });
    let c = a.add_controller().unwrap();
    let d = a.add_controller().unwrap();
    assert_eq!((c.cntlid(), d.cntlid()), (9, 10));
    assert!(a.add_controller().is_none(), "at most {MAX_CONTROLLERS}");
    drop(c);
}

#[test]
fn a_single_controller_is_unchanged() {
    let a = Ssd::new();
    run2_one(&a, async {
        let i = a.identify_controller().await.unwrap();
        assert_eq!((i.cntlid, i.cmic & 2), (0, 0));
        assert_eq!(a.identify_ns_controllers(1).await.unwrap(), vec![0]);
    });
}

fn run2_one<R>(a: &Ssd, body: impl Future<Output = R>) -> R {
    sim::run(a.drive(body))
}

#[test]
fn the_default_namespace_is_only_on_the_primary() {
    let (a, b) = pair();
    run2(&a, &b, async {
        let buf = fill(&a, 0x5A);
        assert_eq!(a.write(3, 1, buf).await, Status::Success);
        let rb = b.host_alloc(PAGE_SIZE);
        assert_ne!(b.read(3, 1, rb).await, Status::Success, "NSID 1 is private to controller 0");
        assert_eq!(a.identify_ns_controllers(1).await.unwrap(), vec![0]);
    });
}

#[test]
fn a_shared_namespace_is_one_namespace_through_two_controllers() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = a.ns_create_shared(64).await.unwrap();
        a.ns_attach_ids(n, true, &[0, 8]).await.unwrap();
        assert_eq!(a.identify_ns_controllers(n).await.unwrap(), vec![0, 8]);
        assert_eq!(b.identify_ns_controllers(n).await.unwrap(), vec![0, 8]);
        assert_eq!(b.identify_namespace(n).await.unwrap().nmic & 1, 1, "NMIC: shared");
        // write through A, read through B (same media, different host memory)
        let wa = fill(&a, 0xA7);
        assert_eq!(a.write_ns(n, 5, 1, wa).await, Status::Success);
        let rb = b.host_alloc(PAGE_SIZE);
        assert_eq!(b.read_ns(n, 5, 1, rb).await, Status::Success);
        assert_eq!(b.host_copy_out(rb, PAGE_SIZE), vec![0xA7; PAGE_SIZE]);
        // and the other way
        let wb = fill(&b, 0x3C);
        assert_eq!(b.write_ns(n, 6, 1, wb).await, Status::Success);
        let ra = a.host_alloc(PAGE_SIZE);
        assert_eq!(a.read_ns(n, 6, 1, ra).await, Status::Success);
        assert_eq!(a.host_copy_out(ra, PAGE_SIZE), vec![0x3C; PAGE_SIZE]);
        // detach from A only: B keeps it
        a.ns_attach_ids(n, false, &[0]).await.unwrap();
        assert_ne!(a.read_ns(n, 5, 1, ra).await, Status::Success);
        assert_eq!(b.read_ns(n, 5, 1, rb).await, Status::Success);
        assert_eq!(b.identify_ns_controllers(n).await.unwrap(), vec![8]);
        // already / not attached are per controller
        assert_eq!(a.ns_attach_ids(n, false, &[0]).await, Err(NvmeStatus::NS_NOT_ATTACHED));
        assert_eq!(a.ns_attach_ids(n, true, &[8]).await, Err(NvmeStatus::NS_ALREADY_ATTACHED));
    });
}

#[test]
fn a_private_namespace_stays_on_one_controller() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = a.ns_create(64).await.unwrap();
        assert_eq!(a.ns_attach_ids(n, true, &[0, 8]).await, Err(NvmeStatus::NS_IS_PRIVATE));
        a.ns_attach_ids(n, true, &[8]).await.unwrap(); // only the second controller
        assert_eq!(a.identify_ns_controllers(n).await.unwrap(), vec![8]);
        assert_eq!(a.ns_attach_ids(n, true, &[0]).await, Err(NvmeStatus::NS_IS_PRIVATE), "a second controller");
        let wb = fill(&b, 0x11);
        assert_eq!(b.write_ns(n, 0, 1, wb).await, Status::Success);
        let ra = a.host_alloc(PAGE_SIZE);
        assert_ne!(a.read_ns(n, 0, 1, ra).await, Status::Success, "not attached to A");
        // a controller id that does not exist in the subsystem
        assert_eq!(a.ns_attach_ids(n, true, &[9]).await, Err(NvmeStatus::CONTROLLER_LIST_INVALID));
    });
}

#[test]
fn namespace_changes_notify_every_controller() {
    let (a, b) = pair();
    run2(&a, &b, async {
        for s in [&a, &b] {
            assert!(s.set_feature(FID_ASYNC_EVENT_CFG, AEC_NS_ATTR_NOTICE).await.status.is_success());
        }
        a.ns_delete(1).await.unwrap();
        // park an event request on each controller
        let pa = a.admin_submit(AdminCmd { opcode: OP_ASYNC_EVENT_REQUEST, ..Default::default() }).unwrap();
        let pb = b.admin_submit(AdminCmd { opcode: OP_ASYNC_EVENT_REQUEST, ..Default::default() }).unwrap();
        let n = a.ns_create_shared(32).await.unwrap();
        a.ns_attach_ids(n, true, &[0, 8]).await.unwrap();
        let (ca, cb) = (a.admin_wait(pa).await, b.admin_wait(pb).await);
        for c in [ca, cb] {
            assert_eq!(c.dw0 & 0xFF, AET_NOTICE as u32);
            assert_eq!(c.dw0 >> 8 & 0xFF, AEI_NOTICE_NS_CHANGED as u32);
        }
        // each controller has its own Changed Namespace List; reading one does not empty the other
        assert!(b.changed_ns_list(false).await.unwrap().contains(&n));
        assert!(b.changed_ns_list(false).await.unwrap().is_empty());
        assert!(a.changed_ns_list(false).await.unwrap().contains(&n));
    });
}

#[test]
fn controllers_keep_their_own_statistics_and_features() {
    let (a, b) = pair();
    run2(&a, &b, async {
        a.ns_delete(1).await.unwrap();
        let n = a.ns_create_shared(32).await.unwrap();
        a.ns_attach_ids(n, true, &[0, 8]).await.unwrap();
        let wa = fill(&a, 1);
        assert_eq!(a.write_ns(n, 0, 1, wa).await, Status::Success);
        assert_eq!(a.smart_log(true).await.unwrap().host_write_cmds, 1);
        assert_eq!(b.smart_log(true).await.unwrap().host_write_cmds, 0, "SMART counts per controller");
        // features are per controller
        assert!(a.set_feature(FID_ASYNC_EVENT_CFG, AEC_NS_ATTR_NOTICE).await.status.is_success());
        assert_eq!(b.get_feature(FID_ASYNC_EVENT_CFG).await.dw0, 0);
        // media is shared: B reads A's write
        let rb = b.host_alloc(PAGE_SIZE);
        assert_eq!(b.read_ns(n, 0, 1, rb).await, Status::Success);
        assert_eq!(b.host_copy_out(rb, PAGE_SIZE), vec![1; PAGE_SIZE]);
    });
}

#[cfg(feature = "shell")]
#[test]
fn the_topology_command_shows_controllers_and_attachment() {
    let (a, b) = pair();
    run2(&a, &b, async {
        let out = a.shell_exec("topology").await.to_string();
        assert!(out.contains("2 controller(s), this one is CNTLID 0"), "{out}");
        assert!(out.contains("controller 0: slot 0, primary  <- this shell"), "{out}");
        assert!(out.contains("controller 8: slot 1, additional"), "{out}");
        let row = out.lines().find(|l| l.trim_start().starts_with("1 ")).expect("namespace 1 row");
        assert!(row.trim_end().ends_with("A  -"), "attached to controller 0 only: {row}");
        assert!(b.shell_exec("topology").await.to_string().contains("this one is CNTLID 8"));
    });
}
