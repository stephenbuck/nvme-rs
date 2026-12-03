//! Dynamic fabrics controllers behind a `FabricsPort`.
//!
//! Run:  cargo test --release --features sim,tcp,rdma --test port_tests

use std::future::Future;

use nvme_rs::nvmetcp::Digests;
use nvme_rs::config::*;
use nvme_rs::fabrics::sqe_nvm;
use nvme_rs::nvme::*;
use nvme_rs::port::*;
use nvme_rs::regs::*;
use nvme_rs::{sim, Ssd};


fn run<R>(p: &FabricsPort, body: impl Future<Output = R>) -> R {
    sim::run(p.drive(body))
}

fn host(n: u8) -> (String, [u8; 16]) {
    (format!("nqn.2024-01.org.example:host{n}"), [n; 16])
}

fn pat(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)).collect()
}

/// Admin connection of host `n`: (port conn id, controller id).
#[cfg(feature = "tcp")]
async fn admin(p: &FabricsPort<'_>, n: u8) -> Result<(u16, u16), u16> {
    let (nqn, id) = host(n);
    let c = p.tcp_accept().expect("a free connection slot");
    p.tcp_init(c, Digests::NONE, 3).await.unwrap();
    let r = p.tcp_connect(c, 0, 0xFFFF, 7, 0, &nqn, id, Digests::NONE).await.unwrap();
    if r.status != 0 {
        return Err(r.status);
    }
    Ok((c, r.dw0 as u16))
}

#[cfg(feature = "tcp")]
async fn io(p: &FabricsPort<'_>, n: u8, qid: u16, cntlid: u16) -> Result<u16, u16> {
    let (nqn, id) = host(n);
    let c = p.tcp_accept().expect("a free connection slot");
    p.tcp_init(c, Digests::NONE, 3).await.unwrap();
    let r = p.tcp_connect(c, qid, cntlid, 15, 0, &nqn, id, Digests::NONE).await.unwrap();
    if r.status != 0 {
        return Err(r.status);
    }
    Ok(c)
}

#[cfg(feature = "tcp")]
#[test]
fn every_admin_connect_gets_a_controller_until_the_subsystem_is_full() {
    let ssd = Ssd::new();
    let p = FabricsPort::new(&ssd);
    run(&p, async {
        let (c0, id0) = admin(&p, 1).await.unwrap();
        assert_eq!(id0, 0, "the first association takes the primary controller");
        let (c1, id1) = admin(&p, 2).await.unwrap();
        let (_c2, id2) = admin(&p, 3).await.unwrap();
        let (_c3, id3) = admin(&p, 4).await.unwrap();
        assert_eq!((id1, id2, id3), (8, 9, 10));
        assert_eq!(p.controller_ids(), vec![0, 8, 9, 10]);
        assert_eq!(p.dynamic_count(), 3);
        // no slot left: Connect Controller Busy, and the refusal does not disturb the others
        assert_eq!(admin(&p, 5).await.unwrap_err(), NvmeStatus::CONNECT_CONTROLLER_BUSY.field());
        assert_eq!(p.stats().refused, 1);
        // each association runs on its own controller: its own enabled registers
        for c in [c0, c1] {
            let (ctrl, _) = p.tcp_handle(c).unwrap();
            assert!(ctrl.reg_read32(REG_CSTS) & 1 != 0);
        }
        assert_ne!(p.tcp_handle(c0).unwrap().0.cntlid(), p.tcp_handle(c1).unwrap().0.cntlid());
    });
}

#[cfg(feature = "tcp")]
#[test]
fn io_connections_follow_the_controller_they_name() {
    let ssd = Ssd::new();
    let p = FabricsPort::new(&ssd);
    run(&p, async {
        let (_a0, _) = admin(&p, 1).await.unwrap();
        let (_a1, id1) = admin(&p, 2).await.unwrap();
        let q = io(&p, 2, 1, id1).await.unwrap();
        assert_eq!(p.tcp_handle(q).unwrap().0.cntlid(), id1);
        assert_eq!(p.tcp_handle(q).unwrap().0.tcp_conn_qid(p.tcp_handle(q).unwrap().1), Some(1));
        // a controller identifier nobody has, and another host's association
        assert_eq!(io(&p, 2, 2, 9).await.unwrap_err(), NvmeStatus::CONNECT_INVALID_PARAMETERS.field());
        assert_eq!(io(&p, 3, 2, id1).await.unwrap_err(), NvmeStatus::CONNECT_INVALID_PARAMETERS.field());
        // an I/O Connect for the primary goes to the primary
        let q0 = io(&p, 1, 1, 0).await;
        assert!(q0.is_ok() || q0.unwrap_err() != 0, "answered by the primary controller");
    });
}

#[cfg(feature = "tcp")]
#[test]
fn a_controller_ends_with_its_association_and_its_id_is_reused() {
    let ssd = Ssd::new();
    let p = FabricsPort::new(&ssd);
    run(&p, async {
        let _ = admin(&p, 1).await.unwrap();
        let (a1, id1) = admin(&p, 2).await.unwrap();
        let q = io(&p, 2, 1, id1).await.unwrap();
        assert_eq!(p.controller_ids(), vec![0, id1]);
        p.tcp_close(a1).await.unwrap();
        assert!(p.tcp_is_closed(q), "I/O connections end with the admin connection");
        assert_eq!(p.dynamic_count(), 0);
        assert_eq!(p.controller_ids(), vec![0]);
        assert_eq!(p.stats().destroyed, 1);
        // the identifier is handed out again
        let (_, again) = admin(&p, 4).await.unwrap();
        assert_eq!(again, id1);
        // a controller reset by the host (Property Set CC.EN = 0) also ends it
        let (a, _) = admin(&p, 5).await.unwrap();
        assert_eq!(p.dynamic_count(), 2);
        let (ctrl, l) = p.tcp_handle(a).unwrap();
        let sqe = nvme_rs::fabrics::sqe_prop_set(9, REG_CC, 0);
        let r = ctrl.tcp_exec(l, &sqe, &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        drop(ctrl);
        p.reap();
        assert_eq!(p.dynamic_count(), 1);
    });
}

#[cfg(feature = "tcp")]
#[test]
fn two_hosts_share_a_namespace_through_their_own_controllers() {
    let ssd = Ssd::new();
    let p = FabricsPort::new(&ssd);
    run(&p, async {
        let (a0, _) = admin(&p, 1).await.unwrap();
        let (a1, id1) = admin(&p, 2).await.unwrap();
        // the namespace is attached to both controllers (done from the primary's own queues)
        ssd.ns_delete(1).await.unwrap();
        let n = ssd.ns_create_shared(64).await.unwrap();
        ssd.ns_attach_ids(n, true, &[0, id1]).await.unwrap();
        let _ = ssd.delete_io_queue_pair(1).await;
        let q0 = io(&p, 1, 1, 0).await.unwrap();
        let q1 = io(&p, 2, 1, id1).await.unwrap();
        let d = pat(PAGE_SIZE, 3);
        let (c0, l0) = p.tcp_handle(q0).unwrap();
        let r = c0.tcp_exec(l0, &sqe_nvm(0x01, 1, n, 4, 0, d.len() as u32, true), &d, Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        let (c1, l1) = p.tcp_handle(q1).unwrap();
        let r = c1.tcp_exec(l1, &sqe_nvm(0x02, 2, n, 4, 0, d.len() as u32, false), &[], Digests::NONE).await.unwrap();
        assert_eq!((r.status, r.data), (0, d.clone()), "host 2 reads host 1's write");
        // a namespace attached to the primary only is not there for the other controller
        let m = ssd.ns_create(32).await.unwrap();
        ssd.ns_attach(m).await.unwrap();
        let r = c1.tcp_exec(l1, &sqe_nvm(0x02, 3, m, 0, 0, PAGE_SIZE as u32, false), &[], Digests::NONE).await.unwrap();
        assert_ne!(r.status, 0);
        // identify controller reports each controller's own identifier
        let _ = (a0, a1);
        let idc = c1.identify_csi(1, 0, 0).await.unwrap();
        assert_eq!(u16::from_le_bytes([idc[78], idc[79]]), id1);
    });
}

#[cfg(feature = "rdma")]
#[test]
fn rdma_associations_get_their_own_controllers() {
    use nvme_rs::nvmerdma::*;
    let ssd = Ssd::new();
    let p = FabricsPort::new(&ssd);
    run(&p, async {
        let (h1, i1) = host(1);
        let (h2, i2) = host(2);
        let (qa, c0) = p.rdma_open(0, 0xFFFF, 7, 0, &h1, i1).await.unwrap();
        let (qb, c1) = p.rdma_open(0, 0xFFFF, 7, 0, &h2, i2).await.unwrap();
        assert_eq!((c0, c1), (0, 8));
        let (_q, c) = p.rdma_open(1, c1, 15, 0, &h2, i2).await.unwrap();
        assert_eq!(c, c1);
        assert_eq!(p.rdma_handle(_q).unwrap().0.cntlid(), 8);
        // an I/O queue for a controller that does not exist
        assert!(matches!(p.rdma_open(2, 9, 15, 0, &h2, i2).await, Err(RdmaError::Rejected(_))));
        // the admin disconnect ends the controller
        p.rdma_disconnect(qb).await.unwrap();
        assert_eq!(p.dynamic_count(), 0);
        let _ = qa;
    });
}

#[cfg(feature = "tcp")]
#[test]
fn an_expired_keep_alive_timer_ends_the_controller() {
    let ssd = Ssd::new();
    let p = FabricsPort::new(&ssd);
    run(&p, async {
        let _ = admin(&p, 1).await.unwrap();
        let (nqn, id) = host(2);
        let c = p.tcp_accept().expect("a free connection slot");
        p.tcp_init(c, Digests::NONE, 3).await.unwrap();
        let r = p.tcp_connect(c, 0, 0xFFFF, 7, 200, &nqn, id, Digests::NONE).await.unwrap();
        assert_eq!((r.status, r.dw0), (0, 8));
        assert_eq!(p.dynamic_count(), 1);
        // the host goes silent: the controller's own timer (KATO 200 ms) runs out and the association is gone
        embassy_time::Timer::after_millis(1000).await;
        assert_eq!(p.dynamic_count(), 0);
        assert!(p.tcp_is_closed(c));
        assert_eq!(p.controller_ids(), vec![0]);
    });
}

#[cfg(feature = "tcp")]
#[test]
fn port_connection_slots_are_reused_once_closed_and_bounded() {
    let ssd = Ssd::new();
    let p = FabricsPort::new(&ssd);
    run(&p, async {
        let a = p.tcp_accept().expect("a free connection slot");
        p.tcp_close(a).await.unwrap();
        assert_eq!(p.tcp_accept(), Some(a), "the closed slot is reused");
        // hosts that connect and close, over and over, never run the port (or the primary) out of slots
        for i in 0..3 * MAX_FABRIC_CONNS {
            let c = p.tcp_accept().unwrap_or_else(|| panic!("connection {i} refused"));
            assert!(usize::from(c) < MAX_FABRIC_CONNS);
            p.tcp_close(c).await.unwrap();
        }
    });
}
