//! The real TCP listener: a blocking socket client talks NVMe/TCP to the model through `TcpBridge`.
//!
//! Run:  cargo test --release --features sim,tcp --test nvmf_net_tests

use embassy_futures::select::select;
use embassy_time::Timer;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::fabrics::*;
use ssd_dma_fw_embassy::net::TcpBridge;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::nvmetcp::*;
use ssd_dma_fw_embassy::{sim, Ssd};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

const HOST: &str = "nqn.2024-01.org.example:socket-host";

fn read_pdu(s: &mut TcpStream) -> Vec<u8> {
    let mut h = [0u8; 8];
    s.read_exact(&mut h).unwrap();
    let plen = u32::from_le_bytes([h[4], h[5], h[6], h[7]]) as usize;
    let mut v = h.to_vec();
    v.resize(plen, 0);
    s.read_exact(&mut v[8..]).unwrap();
    v
}

/// Send one command capsule and collect the response (status, data).
fn exec(s: &mut TcpStream, sqe: &[u8; 64], data: &[u8]) -> (u16, Vec<u8>) {
    s.write_all(&capsule(sqe, data, false, false)).unwrap();
    let mut out = Vec::new();
    loop {
        let pdus = parse_pdus(&read_pdu(s), false, false).unwrap();
        for p in pdus {
            match p {
                Pdu::C2hData { datao, data, .. } => {
                    let end = datao as usize + data.len();
                    if out.len() < end {
                        out.resize(end, 0);
                    }
                    out[datao as usize..end].copy_from_slice(&data);
                }
                Pdu::Resp { status, .. } => return (status, out),
                other => panic!("unexpected {other:?}"),
            }
        }
    }
}

fn connect_queue(addr: std::net::SocketAddr, qid: u16) -> TcpStream {
    let mut s = TcpStream::connect(addr).unwrap();
    s.set_read_timeout(Some(std::time::Duration::from_secs(5))).unwrap();
    s.write_all(&ic_req(false, false, 3)).unwrap();
    let r = parse_pdus(&read_pdu(&mut s), false, false).unwrap();
    assert!(matches!(r.as_slice(), [Pdu::IcResp { .. }]), "{r:?}");
    let d = connect_data([9; 16], if qid == 0 { 0xFFFF } else { 0 }, SUBNQN, HOST);
    let (st, _) = exec(&mut s, &sqe_connect(0, qid, if qid == 0 { 7 } else { 15 }, 0), &d);
    assert_eq!(st, 0, "connect qid {qid}");
    s
}

#[test]
fn a_socket_client_connects_identifies_and_does_io() {
    let ssd = Ssd::new();
    let bridge = TcpBridge::bind(&ssd, "127.0.0.1:0").unwrap();
    let addr = bridge.local_addr().unwrap();
    let done = Arc::new(AtomicBool::new(false));
    let d2 = done.clone();
    struct Done(Arc<AtomicBool>);
    impl Drop for Done {
        fn drop(&mut self) {
            self.0.store(true, Ordering::SeqCst); // also when the client panics
        }
    }
    let client = std::thread::spawn(move || {
        let _done = Done(d2);
        let mut adm = connect_queue(addr, 0);
        let (st, id) = exec(&mut adm, &sqe_admin(OP_IDENTIFY, 1, 0, 1, 0, 4096, false), &[]);
        assert_eq!(st, 0);
        assert_eq!(&id[768..768 + SUBNQN.len()], SUBNQN.as_bytes());
        let mut io = connect_queue(addr, 1);
        let data: Vec<u8> = (0..PAGE_SIZE).map(|i| (i as u8).wrapping_mul(3)).collect();
        let (st, _) = exec(&mut io, &sqe_nvm(0x01, 2, NSID, 5, 0, PAGE_SIZE as u32, true), &data);
        assert_eq!(st, 0, "write");
        let (st, back) = exec(&mut io, &sqe_nvm(0x02, 3, NSID, 5, 0, PAGE_SIZE as u32, false), &[]);
        assert_eq!(st, 0, "read");
        assert_eq!(back, data);
        drop(io);
        drop(adm);
    });
    sim::run(ssd.drive(async {
        let t0 = std::time::Instant::now();
        let wait = async {
            while !done.load(Ordering::SeqCst) && t0.elapsed().as_secs() < 20 {
                Timer::after_micros(500).await;
            }
            // let the bridge see the closes
            for _ in 0..50 {
                Timer::after_micros(500).await;
            }
        };
        select(bridge.run(), wait).await;
    }));
    client.join().unwrap();
    let st = bridge.stats();
    assert_eq!(st.accepted, 2);
    assert!(st.bytes_in > 4096 && st.bytes_out > 4096);
    assert_eq!(st.closed, 2, "{st:?}");
    assert!(ssd.tcp_host().is_none(), "closing the admin socket ends the association");
}
