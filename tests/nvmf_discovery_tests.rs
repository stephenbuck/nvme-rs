//! The NVMe/TCP discovery controller.
//!
//! Run:  cargo test --release --features sim,tcp --test nvmf_discovery_tests
#![cfg(all(feature = "sim", feature = "tcp"))]

use nvme_rs::nvmetcp::Digests;
use nvme_rs::discovery::*;
use nvme_rs::fabrics::*;
use nvme_rs::nvme::*;
use nvme_rs::regs::*;
use nvme_rs::Ssd;

mod common;
use common::run;

const HOST: &str = "nqn.2024-01.org.example:disc-host";

async fn disc_conn(ssd: &Ssd) -> u16 {
    let c = ssd.tcp_accept().expect("a free connection slot");
    ssd.tcp_init(c, Digests::NONE, 3).await.unwrap();
    let d = connect_data([3; 16], 0xFFFF, DISCOVERY_NQN, HOST);
    let r = ssd.tcp_exec(c, &sqe_connect(0, 0, 7, 0), &d, Digests::NONE).await.unwrap();
    assert_eq!(r.status, 0, "discovery connect");
    c
}

#[test]
fn enable_identify_and_read_the_log() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.tcp_set_listen("192.0.2.7", "4420");
        let c = disc_conn(&ssd).await;
        // the registers a host reads before it enables the controller
        let r = ssd.tcp_exec(c, &sqe_prop_get(1, REG_CAP, true), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        let r = ssd.tcp_exec(c, &sqe_prop_set(2, REG_CC, 1), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        let r = ssd.tcp_exec(c, &sqe_prop_get(3, REG_CSTS, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.dw0 & 1, 1, "RDY follows EN");
        // Identify Controller: a discovery controller
        let r = ssd.tcp_exec(c, &sqe_admin(OP_IDENTIFY, 4, 0, 1, 0, 4096, false), &[], Digests::NONE).await.unwrap();
        assert_eq!((r.status, r.data[111]), (0, 2));
        assert_eq!(&r.data[768..768 + DISCOVERY_NQN.len()], DISCOVERY_NQN.as_bytes());
        // the discovery log: one entry for the NVM subsystem
        let cdw10 = LID_DISCOVERY as u32 | (511 << 16);
        let r = ssd.tcp_exec(c, &sqe_admin(OP_GET_LOG_PAGE, 5, 0, cdw10, 0, 2048, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(u64::from_le_bytes(r.data[8..16].try_into().unwrap()), 1, "NUMREC");
        let e = &r.data[1024..];
        assert_eq!((e[0], e[1], e[2]), (3, 1, 2), "TCP, IPv4, NVM subsystem");
        assert!(e[32..].starts_with(b"4420"));
        assert!(e[256..].starts_with(SUBNQN.as_bytes()));
        assert!(e[512..].starts_with(b"192.0.2.7"));
        // other log pages and commands are refused
        let r = ssd.tcp_exec(c, &sqe_admin(OP_GET_LOG_PAGE, 6, 0, 0x02 | (127 << 16), 0, 512, false), &[], Digests::NONE).await.unwrap();
        assert_ne!(r.status, 0);
        let r = ssd.tcp_exec(c, &sqe_admin(0x01, 7, 0, 0, 0, 0, false), &[], Digests::NONE).await.unwrap();
        assert_ne!(r.status, 0);
    });
}

#[test]
fn discovery_does_not_disturb_the_nvm_controller() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c = disc_conn(&ssd).await;
        assert!(ssd.tcp_host().is_none(), "no association");
        ssd.tcp_close(c).await.unwrap();
        // a normal host can still connect afterwards, and closing the discovery connection did not end its association
        let a = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(a, Digests::NONE, 3).await.unwrap();
        assert_eq!(ssd.tcp_connect(a, 0, 7, 0, HOST, Digests::NONE).await.unwrap().status, 0);
        let d = disc_conn(&ssd).await;
        ssd.tcp_close(d).await.unwrap();
        assert!(ssd.tcp_host().is_some());
        // an I/O queue on the discovery NQN is refused
        let x = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(x, Digests::NONE, 3).await.unwrap();
        let data = connect_data([3; 16], 0, DISCOVERY_NQN, HOST);
        assert_ne!(ssd.tcp_exec(x, &sqe_connect(0, 1, 15, 0), &data, Digests::NONE).await.unwrap().status, 0);
    });
}
