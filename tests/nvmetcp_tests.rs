//! NVMe/TCP transport.
//!
//! Run:  cargo test --release --features sim --test nvmetcp_tests


use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::nvmetcp::*;
use nvme_rs::regs::*;
use nvme_rs::Ssd;

mod common;
use common::run;

fn pat(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(13).wrapping_add(seed)).collect()
}

const HOST: &str = "nqn.2024-01.org.example:host1";

/// Admin connection brought up: (conn id, digests).
async fn admin_conn(ssd: &Ssd, hd: bool, dd: bool) -> u16 {
    let c = ssd.tcp_accept().expect("a free connection slot");
    ssd.tcp_init(c, Digests { header: hd, data: dd }, 3).await.unwrap();
    let r = ssd.tcp_connect(c, 0, 7, 0, HOST, Digests { header: hd, data: dd }).await.unwrap();
    assert_eq!(r.status, 0, "admin connect: {:#x}", r.status);
    // the default PCIe-style queue pair 1 is in the way of a fabric host that wants queue 1
    let _ = ssd.delete_io_queue_pair(1).await;
    c
}

async fn io_conn(ssd: &Ssd, qid: u16, hd: bool, dd: bool) -> u16 {
    let c = ssd.tcp_accept().expect("a free connection slot");
    ssd.tcp_init(c, Digests { header: hd, data: dd }, 3).await.unwrap();
    let r = ssd.tcp_connect(c, qid, 15, 0, HOST, Digests { header: hd, data: dd }).await.unwrap();
    assert_eq!(r.status, 0, "io connect: {:#x}", r.status);
    c
}

#[test]
fn identify_controller_has_fabrics_fields() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let id = ssd.identify_csi(1, 0, 0).await.unwrap();
        assert_eq!(&id[768..768 + SUBNQN.len()], SUBNQN.as_bytes());
        assert_eq!(u32::from_le_bytes(id[1792..1796].try_into().unwrap()), ((64 + MAX_INCAPSULE) / 16) as u32);
        assert_eq!(u32::from_le_bytes(id[1796..1800].try_into().unwrap()), 1);
        assert_eq!(id[1803], 1);
    });
}

#[test]
fn handshake_and_sequence_errors() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // a command before ICReq kills the connection
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_send(c, &capsule(&sqe_prop_get(1, REG_CAP, true), &[], Digests::NONE)).await.unwrap();
        let r = parse_pdus(&ssd.tcp_recv(c).await.unwrap(), Digests::NONE).unwrap();
        assert_eq!(r, vec![Pdu::Term { fes: FES_SEQUENCE, fei: 0 }]);
        assert!(ssd.tcp_is_closed(c));
        assert_eq!(ssd.tcp_send(c, &[0]).await, Err(TcpError::Closed));
        // ICReq twice
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::NONE, 0).await.unwrap();
        assert_eq!(ssd.tcp_init(c, Digests::NONE, 0).await, Err(TcpError::Terminated(FES_SEQUENCE)));
        // a command before Connect
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::NONE, 0).await.unwrap();
        let r = ssd.tcp_exec(c, &sqe_prop_get(2, REG_VS, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::COMMAND_SEQUENCE_ERROR.field());
        // bad ICReq: version, padding
        let c = ssd.tcp_accept().expect("a free connection slot");
        let mut b = ic_req(Digests::NONE, 0);
        b[8] = 1;
        ssd.tcp_send(c, &b).await.unwrap();
        let r = parse_pdus(&ssd.tcp_recv(c).await.unwrap(), Digests::NONE).unwrap();
        assert_eq!(r, vec![Pdu::Term { fes: FES_UNSUPPORTED, fei: 8 }]);
        let c = ssd.tcp_accept().expect("a free connection slot");
        let mut b = ic_req(Digests::NONE, 0);
        b[10] = 2;
        ssd.tcp_send(c, &b).await.unwrap();
        assert!(ssd.tcp_is_closed(c));
        // ICReq with a flag set
        let c = ssd.tcp_accept().expect("a free connection slot");
        let mut b = ic_req(Digests::NONE, 0);
        b[1] = 1;
        ssd.tcp_send(c, &b).await.unwrap();
        assert_eq!(parse_pdus(&ssd.tcp_recv(c).await.unwrap(), Digests::NONE).unwrap(), vec![Pdu::Term { fes: FES_INVALID_HEADER, fei: 2 }]);
        assert_eq!(ssd.tcp_stats().term_reqs, 5);
    });
}

#[test]
fn connect_validation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // I/O connect before the admin queue
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::NONE, 0).await.unwrap();
        let r = ssd.tcp_connect(c, 1, 7, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::COMMAND_SEQUENCE_ERROR.field());
        // wrong subsystem
        let d = connect_data([7; 16], 0xFFFF, "nqn.other", HOST);
        let r = ssd.tcp_exec(c, &sqe_connect(0, 0, 7, 0), &d, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INVALID_PARAMETERS.field());
        // empty host NQN
        let d = connect_data([7; 16], 0xFFFF, SUBNQN, "");
        let r = ssd.tcp_exec(c, &sqe_connect(0, 0, 7, 0), &d, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INVALID_PARAMETERS.field());
        // record format
        let mut s = sqe_connect(0, 0, 7, 0);
        s[40] = 1;
        let d = connect_data([7; 16], 0xFFFF, SUBNQN, HOST);
        let r = ssd.tcp_exec(c, &s, &d, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INCOMPATIBLE_FORMAT.field());
        // admin queue too deep
        let r = ssd.tcp_connect(c, 0, ADMIN_QUEUE_DEPTH as u16, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INVALID_PARAMETERS.field());
        // good
        let r = ssd.tcp_connect(c, 0, 7, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!((r.status, r.dw0 & 0xFFFF), (0, 0));
        assert_eq!(ssd.tcp_conn_qid(c), Some(0));
        let _ = ssd.delete_io_queue_pair(1).await;
        // second Connect on the same connection, second admin association
        let r = ssd.tcp_connect(c, 0, 7, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::COMMAND_SEQUENCE_ERROR.field());
        let c2 = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c2, Digests::NONE, 0).await.unwrap();
        let r = ssd.tcp_connect(c2, 0, 7, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INVALID_PARAMETERS.field());
        // I/O: other host, bad qid, queue size, then good, then duplicate
        let c3 = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c3, Digests::NONE, 0).await.unwrap();
        let r = ssd.tcp_connect(c3, 1, 7, 0, "nqn.other-host", Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INVALID_PARAMETERS.field());
        let r = ssd.tcp_connect(c3, MAX_IO_QUEUES as u16 + 1, 7, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INVALID_PARAMETERS.field());
        let r = ssd.tcp_connect(c3, 1, 0, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INVALID_PARAMETERS.field(), "a one entry queue");
        let r = ssd.tcp_connect(c3, 1, 15, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        let c4 = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c4, Digests::NONE, 0).await.unwrap();
        let r = ssd.tcp_connect(c4, 1, 15, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INVALID_PARAMETERS.field(), "qid 1 is taken");
        assert_eq!(ssd.tcp_stats().connects, 2);
    });
}

#[test]
fn properties() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c = admin_conn(&ssd, false, false).await;
        let r = ssd.tcp_exec(c, &sqe_prop_get(1, REG_CAP, true), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(r.dw0 as u64 | (r.dw1 as u64) << 32, ssd.reg_read64(REG_CAP));
        let r = ssd.tcp_exec(c, &sqe_prop_get(2, REG_VS, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.dw0, ssd.reg_read32(REG_VS));
        let r = ssd.tcp_exec(c, &sqe_prop_get(3, REG_CSTS, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.dw0 & CSTS_RDY, CSTS_RDY, "the connect brought the controller up");
        // unknown / read-only offsets, 8 byte access to a 4 byte register
        let r = ssd.tcp_exec(c, &sqe_prop_get(4, 0x100, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::INVALID_FIELD.field());
        let r = ssd.tcp_exec(c, &sqe_prop_get(5, REG_VS, true), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::INVALID_FIELD.field());
        let r = ssd.tcp_exec(c, &sqe_prop_set(6, REG_CSTS, 0), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::INVALID_FIELD.field());
        let r = ssd.tcp_exec(c, &sqe_prop_set(7, REG_CC, ssd.reg_read32(REG_CC)), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0, "EN = 1 again is accepted");
        // CC.EN = 0 resets the controller and drops I/O connections
        let io = io_conn(&ssd, 1, false, false).await;
        let r = ssd.tcp_exec(c, &sqe_prop_set(8, REG_CC, ssd.reg_read32(REG_CC) & !CC_EN), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert!(ssd.tcp_is_closed(io));
        assert!(!ssd.tcp_is_closed(c));
        let r = ssd.tcp_exec(c, &sqe_prop_get(9, REG_CSTS, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.dw0 & CSTS_RDY, 0);
        // and EN = 1 brings it back
        let r = ssd.tcp_exec(c, &sqe_prop_set(10, REG_CC, CC_EN | (6 << 16) | (4 << 20)), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        let r = ssd.tcp_exec(c, &sqe_prop_get(11, REG_CSTS, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.dw0 & CSTS_RDY, CSTS_RDY);
    });
}

#[test]
fn admin_identify_and_log_over_the_wire() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c = admin_conn(&ssd, false, false).await;
        // Identify Controller (CNS 1): ctrl -> host, 4096 bytes in C2HData PDUs of at most 8 KiB
        let r = ssd.tcp_exec(c, &sqe_admin(OP_IDENTIFY, 1, 0, 1, 0, 4096, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(r.data.len(), 4096);
        assert_eq!(&r.data[768..768 + SUBNQN.len()], SUBNQN.as_bytes());
        // Get Log Page SMART (LID 2, 512 bytes)
        let r = ssd.tcp_exec(c, &sqe_admin(OP_GET_LOG_PAGE, 2, 0xFFFF_FFFF, 0x02 | (127 << 16), 0, 512, false), &[], Digests::NONE).await.unwrap();
        assert_eq!((r.status, r.data.len()), (0, 512));
        // Set Features (no data) and Get Features
        let r = ssd.tcp_exec(c, &sqe_admin(OP_SET_FEATURES, 3, 0, FID_ARBITRATION as u32, 0x0000_0003, 0, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        // an unknown opcode and queue management over a fabric
        let r = ssd.tcp_exec(c, &sqe_admin(0x77, 4, 0, 0, 0, 0, false), &[], Digests::NONE).await.unwrap();
        assert_ne!(r.status, 0);
        let r = ssd.tcp_exec(c, &sqe_admin(OP_CREATE_IOSQ, 5, 0, 0, 0, 0, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::INVALID_OPCODE.field());
        // an SGL that is neither in-capsule nor a transport data block
        let mut s = sqe_admin(OP_IDENTIFY, 6, 0, 1, 0, 4096, false);
        s[39] = 0x00;
        let r = ssd.tcp_exec(c, &s, &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID.field());
        // too long for the admin buffer
        let r = ssd.tcp_exec(c, &sqe_admin(OP_IDENTIFY, 7, 0, 1, 0, 8192, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::SGL_DATA_LENGTH_INVALID.field());
    });
}

#[test]
fn io_write_read_with_r2t_and_in_capsule_data() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_conn(&ssd, false, false).await;
        let io = io_conn(&ssd, 1, false, false).await;
        assert_eq!(ssd.tcp_conn_qid(io), Some(1));
        // 16 blocks (64 KiB) through R2T: H2CData PDUs of 4 KiB, the controller asks once
        let d = pat(16 * PAGE_SIZE, 1);
        let r = ssd.tcp_exec(io, &sqe_nvm(0x01, 10, NSID, 0, 15, d.len() as u32, false), &d, Digests::NONE).await.unwrap();
        assert_eq!((r.status, r.r2ts, r.sqid), (0, 1, 1));
        // read it back: 8 C2HData PDUs of 8 KiB
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 11, NSID, 0, 15, d.len() as u32, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(r.data, d);
        // a small write with the data in the capsule, no R2T
        let d2 = pat(2 * PAGE_SIZE, 9);
        let before = ssd.tcp_stats().r2ts;
        let r = ssd.tcp_exec(io, &sqe_nvm(0x01, 12, NSID, 100, 1, d2.len() as u32, true), &d2, Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(ssd.tcp_stats().r2ts, before);
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 13, NSID, 100, 1, d2.len() as u32, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.data, d2);
        // the same data is visible through the PCIe style host interface
        ssd.tcp_close(io).await.unwrap();
        ssd.create_io_queue_pair(1, 32).await.unwrap();
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.read(100, 1, hb).await, nvme_rs::Status::Success);
        assert_eq!(ssd.host_copy_out(hb, PAGE_SIZE), d2[..PAGE_SIZE]);
        ssd.delete_io_queue_pair(1).await.unwrap();
        let io = io_conn(&ssd, 1, false, false).await;
        // SGL length that does not match NLB
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 14, NSID, 0, 3, PAGE_SIZE as u32, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::SGL_DATA_LENGTH_INVALID.field());
        // LBA past the end
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 15, NSID, u64::MAX / 2, 0, PAGE_SIZE as u32, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::INVALID_FIELD.field(), "the same status the PCIe path gives");
        // data in the capsule for a command whose SGL says transport block
        let mut s = sqe_nvm(0x01, 16, NSID, 0, 0, PAGE_SIZE as u32, false);
        s[39] = 0x5A;
        ssd.tcp_send(io, &capsule(&s, &pat(PAGE_SIZE, 0), Digests::NONE)).await.unwrap();
        let p = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::NONE).unwrap();
        assert!(matches!(p[0], Pdu::Resp { status, .. } if status == NvmeStatus::SGL_DATA_LENGTH_INVALID.field()));
    });
}

#[test]
fn other_io_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_conn(&ssd, false, false).await;
        let io = io_conn(&ssd, 1, false, false).await;
        let d = pat(4 * PAGE_SIZE, 5);
        let w = ssd.tcp_exec(io, &sqe_nvm(0x01, 1, NSID, 0, 3, d.len() as u32, false), &d, Digests::NONE).await.unwrap();
        assert_eq!(w.status, 0);
        // Compare: equal, then different
        let r = ssd.tcp_exec(io, &sqe_nvm(0x05, 2, NSID, 0, 3, d.len() as u32, false), &d, Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        let mut e = d.clone();
        e[5000] ^= 1;
        let r = ssd.tcp_exec(io, &sqe_nvm(0x05, 3, NSID, 0, 3, e.len() as u32, false), &e, Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::COMPARE_FAILURE.field());
        // Flush, Verify
        assert_eq!(ssd.tcp_exec(io, &sqe_nvm(0x00, 4, NSID, 0, 0, 0, false), &[], Digests::NONE).await.unwrap().status, 0);
        assert_eq!(ssd.tcp_exec(io, &sqe_nvm(0x0C, 5, NSID, 0, 3, 0, false), &[], Digests::NONE).await.unwrap().status, 0);
        // Write Zeroes of block 1
        assert_eq!(ssd.tcp_exec(io, &sqe_nvm(0x08, 6, NSID, 1, 0, 0, false), &[], Digests::NONE).await.unwrap().status, 0);
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 7, NSID, 0, 3, d.len() as u32, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(&r.data[..PAGE_SIZE], &d[..PAGE_SIZE]);
        assert!(r.data[PAGE_SIZE..2 * PAGE_SIZE].iter().all(|&b| b == 0));
        assert_eq!(&r.data[2 * PAGE_SIZE..], &d[2 * PAGE_SIZE..]);
        // Dataset Management deallocate of block 2 (one range: attr, nlb, slba)
        let mut range = vec![0u8; 16];
        range[4..8].copy_from_slice(&1u32.to_le_bytes());
        range[8..16].copy_from_slice(&2u64.to_le_bytes());
        let mut s = sqe_nvm(0x09, 8, NSID, 0, 0, 16, true);
        s[40..44].copy_from_slice(&0u32.to_le_bytes()); // NR = 1 range
        s[44..48].copy_from_slice(&4u32.to_le_bytes()); // AD
        assert_eq!(ssd.tcp_exec(io, &s, &range, Digests::NONE).await.unwrap().status, 0);
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 9, NSID, 2, 0, PAGE_SIZE as u32, false), &[], Digests::NONE).await.unwrap();
        assert!(r.data.iter().all(|&b| b == 0), "deallocated block reads zeroes");
        // unknown NVM opcode
        assert_eq!(ssd.tcp_exec(io, &sqe_nvm(0x7E, 10, NSID, 0, 0, 0, false), &[], Digests::NONE).await.unwrap().status, NvmeStatus::INVALID_OPCODE.field());
    });
}

#[test]
fn digests() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_conn(&ssd, true, true).await;
        let io = io_conn(&ssd, 1, true, true).await;
        let d = pat(3 * PAGE_SIZE, 2);
        let r = ssd.tcp_exec(io, &sqe_nvm(0x01, 1, NSID, 0, 2, d.len() as u32, false), &d, Digests::BOTH).await.unwrap();
        assert_eq!(r.status, 0);
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 2, NSID, 0, 2, d.len() as u32, false), &[], Digests::BOTH).await.unwrap();
        assert_eq!(r.data, d);
        // a corrupt data digest in a capsule: transient transport error, nothing written
        let d2 = pat(PAGE_SIZE, 77);
        let mut p = capsule(&sqe_nvm(0x01, 3, NSID, 50, 0, PAGE_SIZE as u32, true), &d2, Digests::BOTH);
        let n = p.len();
        p[n - 1] ^= 0xFF;
        ssd.tcp_send(io, &p).await.unwrap();
        let pdus = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::BOTH).unwrap();
        assert!(matches!(pdus[0], Pdu::Resp { status, .. } if status == NvmeStatus::TRANSIENT_TRANSPORT_ERROR.field()));
        assert!(!ssd.tcp_is_closed(io));
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 4, NSID, 50, 0, PAGE_SIZE as u32, false), &[], Digests::BOTH).await.unwrap();
        assert!(r.data.iter().all(|&b| b == 0), "the corrupt write never happened");
        // a corrupt data digest in an H2CData PDU of an R2T write
        ssd.tcp_send(io, &capsule(&sqe_nvm(0x01, 5, NSID, 60, 0, PAGE_SIZE as u32, false), &[], Digests::BOTH)).await.unwrap();
        let pdus = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::BOTH).unwrap();
        let Pdu::R2t { ttag, .. } = pdus[0] else { panic!("expected R2T") };
        let mut h = h2c_data(5, ttag, 0, &d2, true, Digests::BOTH);
        let n = h.len();
        h[n - 2] ^= 1;
        ssd.tcp_send(io, &h).await.unwrap();
        let pdus = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::BOTH).unwrap();
        assert!(matches!(pdus[0], Pdu::Resp { status, .. } if status == NvmeStatus::TRANSIENT_TRANSPORT_ERROR.field()));
        // a corrupt header digest is fatal
        let mut p = capsule(&sqe_nvm(0x00, 6, NSID, 0, 0, 0, false), &[], Digests::BOTH);
        p[8 + 1] ^= 1; // inside the SQE: covered by HDGST
        ssd.tcp_send(io, &p).await.unwrap();
        let t = ssd.tcp_recv(io).await.unwrap();
        assert_eq!(parse_pdus(&t, Digests::NONE).unwrap(), vec![Pdu::Term { fes: FES_HDGST, fei: 0 }]);
        assert!(ssd.tcp_is_closed(io));
        assert_eq!(ssd.tcp_stats().digest_errors, 3);
        // a header without digests on a connection that agreed to them
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::HEADER, 0).await.unwrap();
        ssd.tcp_send(c, &capsule(&sqe_prop_get(1, REG_VS, false), &[], Digests::NONE)).await.unwrap();
        assert!(ssd.tcp_is_closed(c));
    });
}

#[test]
fn h2c_data_rules() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_conn(&ssd, false, false).await;
        let io = io_conn(&ssd, 1, false, false).await;
        let d = pat(2 * PAGE_SIZE, 4);
        // out of order offset
        ssd.tcp_send(io, &capsule(&sqe_nvm(0x01, 1, NSID, 0, 1, d.len() as u32, false), &[], Digests::NONE)).await.unwrap();
        let Pdu::R2t { ttag, .. } = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::NONE).unwrap()[0] else { panic!() };
        ssd.tcp_send(io, &h2c_data(1, ttag, 4096, &d[4096..], true, Digests::NONE)).await.unwrap();
        assert_eq!(parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::NONE).unwrap(), vec![Pdu::Term { fes: FES_DATA_RANGE, fei: 12 }]);
        // unknown ttag
        let io = io_conn(&ssd, 2, false, false).await;
        ssd.tcp_send(io, &h2c_data(1, 99, 0, &d, true, Digests::NONE)).await.unwrap();
        assert!(ssd.tcp_is_closed(io));
        // LAST flag early
        let io = io_conn(&ssd, 3, false, false).await;
        ssd.tcp_send(io, &capsule(&sqe_nvm(0x01, 1, NSID, 0, 1, d.len() as u32, false), &[], Digests::NONE)).await.unwrap();
        let Pdu::R2t { ttag, .. } = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::NONE).unwrap()[0] else { panic!() };
        ssd.tcp_send(io, &h2c_data(1, ttag, 0, &d[..4096], true, Digests::NONE)).await.unwrap();
        assert!(ssd.tcp_is_closed(io));
    });
}

/// The ICResp advertises MAXH2CDATA: H2CData PDUs of that size are accepted, with and without digests (the Linux initiator sends
/// them that large; the receive path once capped PDUs at the in-capsule size and terminated the connection).
#[test]
fn h2c_data_as_large_as_maxh2cdata_is_accepted() {
    for dg in [Digests::NONE, Digests { header: true, data: true }] {
        let ssd = Ssd::new();
        run(&ssd, async {
            let _a = admin_conn(&ssd, dg.header, dg.data).await;
            let io = io_conn(&ssd, 1, dg.header, dg.data).await;
            let d = pat(16 * PAGE_SIZE, 6);
            ssd.tcp_send(io, &capsule(&sqe_nvm(0x01, 1, NSID, 0, 15, d.len() as u32, false), &[], dg)).await.unwrap();
            let Pdu::R2t { ttag, r2tl, .. } = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), dg).unwrap()[0] else { panic!("no R2T") };
            assert_eq!(r2tl as usize, d.len());
            for (i, chunk) in d.chunks(MAX_H2C_DATA).enumerate() {
                let last = (i + 1) * MAX_H2C_DATA >= d.len();
                ssd.tcp_send(io, &h2c_data(1, ttag, (i * MAX_H2C_DATA) as u32, chunk, last, dg)).await.unwrap();
            }
            let r = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), dg).unwrap();
            assert!(matches!(r[..], [Pdu::Resp { status: 0, cid: 1, .. }]), "{r:?}");
            let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 2, NSID, 0, 15, d.len() as u32, false), &[], dg).await.unwrap();
            assert_eq!((r.status, r.data == d), (0, true));
        });
    }
}

/// MAXR2T counts R2Ts per command (NVMe/TCP ICReq), not commands: with MAXR2T = 0 (what Linux sends) several writes on one
/// connection each get their R2T and complete in whatever order their data comes; only more of them waiting than a queue holds
/// ends the connection.
#[test]
fn r2ts_are_per_command() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_conn(&ssd, false, false).await;
        let io = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(io, Digests::NONE, 0).await.unwrap(); // MAXR2T = 0: one R2T per command
        let r = ssd.tcp_connect(io, 1, 15, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        for cid in 1..=5u16 {
            ssd.tcp_send(io, &capsule(&sqe_nvm(0x01, cid, NSID, cid as u64, 0, PAGE_SIZE as u32, false), &[], Digests::NONE)).await.unwrap();
        }
        let p = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::NONE).unwrap();
        let tags: Vec<(u16, u16)> = p.iter().map(|x| match x { Pdu::R2t { cccid, ttag, .. } => (*cccid, *ttag), _ => panic!("{p:?}") }).collect();
        assert_eq!(tags.iter().map(|t| t.0).collect::<Vec<_>>(), [1, 2, 3, 4, 5]);
        // the data in reverse order: each completes when its own data is in
        for &(cid, ttag) in tags.iter().rev() {
            ssd.tcp_send(io, &h2c_data(cid, ttag, 0, &pat(PAGE_SIZE, cid as u8), true, Digests::NONE)).await.unwrap();
        }
        let p = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::NONE).unwrap();
        let done: Vec<u16> = p.iter().map(|x| match x { Pdu::Resp { cid, status: 0, .. } => *cid, _ => panic!("{p:?}") }).collect();
        assert_eq!(done, [5, 4, 3, 2, 1]);
        for cid in 1..=5u16 {
            let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 100 + cid, NSID, cid as u64, 0, PAGE_SIZE as u32, false), &[], Digests::NONE).await.unwrap();
            assert_eq!(r.data, pat(PAGE_SIZE, cid as u8));
        }
        // more writes waiting for data than any queue holds: the host overran its queue
        for cid in 0..=QUEUE_DEPTH as u16 {
            ssd.tcp_send(io, &capsule(&sqe_nvm(0x01, 200 + cid, NSID, 0, 0, PAGE_SIZE as u32, false), &[], Digests::NONE)).await.unwrap();
        }
        let p = parse_pdus(&ssd.tcp_recv(io).await.unwrap(), Digests::NONE).unwrap();
        assert!(matches!(p.last(), Some(Pdu::Term { fes: FES_R2T_LIMIT, .. })), "{p:?}");
        assert!(ssd.tcp_is_closed(io));
    });
}

#[test]
fn byte_stream_framing() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c = ssd.tcp_accept().expect("a free connection slot");
        // PDUs arrive in arbitrary pieces, and two at once
        let mut s = ic_req(Digests::NONE, 0);
        s.extend_from_slice(&capsule(&sqe_connect(1, 0, 7, 0), &connect_data([1; 16], 0xFFFF, SUBNQN, HOST), Digests::NONE));
        for piece in s.chunks(37) {
            ssd.tcp_send(c, piece).await.unwrap();
        }
        let p = parse_pdus(&ssd.tcp_recv(c).await.unwrap(), Digests::NONE).unwrap();
        assert!(matches!(p[0], Pdu::IcResp { .. }));
        assert!(matches!(p[1], Pdu::Resp { cid: 1, status: 0, .. }));
        // an absurd length is a header error
        let c2 = ssd.tcp_accept().expect("a free connection slot");
        let mut bad = ic_req(Digests::NONE, 0);
        bad[4..8].copy_from_slice(&1_000_000u32.to_le_bytes());
        ssd.tcp_send(c2, &bad[..8]).await.unwrap();
        assert!(ssd.tcp_is_closed(c2));
        assert_eq!(ssd.tcp_send(99, &[]).await, Err(TcpError::NoSuchConn));
    });
}

#[test]
fn teardown() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = admin_conn(&ssd, false, false).await;
        let io = io_conn(&ssd, 1, false, false).await;
        // Disconnect of the I/O queue deletes the queue pair; the qid can be connected again
        let r = ssd.tcp_exec(io, &sqe_disconnect(1), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert!(ssd.tcp_is_closed(io));
        let io2 = io_conn(&ssd, 1, false, false).await;
        // the host dropping the socket of an I/O queue does the same
        ssd.tcp_close(io2).await.unwrap();
        let io3 = io_conn(&ssd, 1, false, false).await;
        let w = pat(PAGE_SIZE, 3);
        assert_eq!(ssd.tcp_exec(io3, &sqe_nvm(0x01, 1, NSID, 7, 0, PAGE_SIZE as u32, true), &w, Digests::NONE).await.unwrap().status, 0);
        // closing the admin socket ends the association: the I/O connection goes, the controller resets
        ssd.tcp_close(a).await.unwrap();
        assert!(ssd.tcp_is_closed(io3));
        assert_eq!(ssd.reg_read32(REG_CSTS) & CSTS_RDY, 0);
        // a new association works and the data is still there
        let a2 = admin_conn(&ssd, false, false).await;
        let io4 = io_conn(&ssd, 1, false, false).await;
        let r = ssd.tcp_exec(io4, &sqe_nvm(0x02, 1, NSID, 7, 0, PAGE_SIZE as u32, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.data, w);
        // Disconnect on the admin queue ends it too
        let r = ssd.tcp_exec(a2, &sqe_disconnect(2), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert!(ssd.tcp_is_closed(io4));
    });
}

#[test]
fn keep_alive_from_connect_and_a_parked_async_event_request() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::NONE, 0).await.unwrap();
        let r = ssd.tcp_connect(c, 0, 7, 10_000, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(ssd.get_kato().await.unwrap(), 10_000);
        // an Async Event Request parks: no response yet, and tcp_exec reports that
        let s = sqe_admin(OP_ASYNC_EVENT_REQUEST, 9, 0, 0, 0, 0, false);
        assert_eq!(ssd.tcp_exec(c, &s, &[], Digests::NONE).await, Err(TcpError::NoResponse));
        assert!(ssd.tcp_recv(c).await.unwrap().is_empty());
    });
}

#[test]
fn dataset_management_without_the_deallocate_attribute_changes_nothing() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_conn(&ssd, false, false).await;
        let io = io_conn(&ssd, 1, false, false).await;
        let d = pat(PAGE_SIZE, 6);
        assert_eq!(ssd.tcp_exec(io, &sqe_nvm(0x01, 1, NSID, 3, 0, PAGE_SIZE as u32, true), &d, Digests::NONE).await.unwrap().status, 0);
        let mut range = vec![0u8; 16];
        range[4..8].copy_from_slice(&1u32.to_le_bytes());
        range[8..16].copy_from_slice(&3u64.to_le_bytes());
        let mut s = sqe_nvm(0x09, 2, NSID, 0, 0, 16, true);
        s[40..44].copy_from_slice(&0u32.to_le_bytes()); // one range, AD clear
        assert_eq!(ssd.tcp_exec(io, &s, &range, Digests::NONE).await.unwrap().status, 0);
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 3, NSID, 3, 0, PAGE_SIZE as u32, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.data, d);
    });
}

#[test]
fn in_capsule_data_on_a_read_is_refused() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_conn(&ssd, false, false).await;
        let io = io_conn(&ssd, 1, false, false).await;
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 1, NSID, 0, 0, PAGE_SIZE as u32, true), &pat(PAGE_SIZE, 1), Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::SGL_DATA_LENGTH_INVALID.field());
        // nothing was executed: the queue is still healthy
        let r = ssd.tcp_exec(io, &sqe_nvm(0x02, 2, NSID, 0, 0, PAGE_SIZE as u32, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
    });
}

#[test]
fn a_pdu_shorter_than_its_header_is_a_header_error_not_a_crash() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // after the handshake: a Command PDU (header 72 bytes) and an H2CData PDU (header 24) whose length says 8
        for (ty, hlen) in [(0x04u8, 72u8), (0x06, 24), (0x04, 0)] {
            let c = ssd.tcp_accept().expect("a free connection slot");
            ssd.tcp_send(c, &ic_req(Digests::NONE, 0)).await.unwrap();
            let _ = ssd.tcp_recv(c).await;
            let _ = ssd.tcp_send(c, &[ty, 0, hlen, 0, 8, 0, 0, 0]).await;
            assert!(ssd.tcp_is_closed(c), "type {ty:#x} hlen {hlen}: the connection is terminated");
        }
    });
}

#[test]
fn connection_slots_are_reused_once_the_host_lets_go_and_the_table_is_bounded() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // a closed and released connection gives its slot (and id) to the next one
        let a = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_close(a).await.unwrap();
        assert_eq!(ssd.tcp_accept(), Some(a), "the released slot is reused");
        // one the controller closed (a termination) but the host still holds is not reused: the host may still read its termination
        let b = ssd.tcp_accept().expect("a free connection slot");
        let _ = ssd.tcp_send(b, &[0x04, 0, 72, 0, 8, 0, 0, 0]).await;
        assert!(ssd.tcp_is_closed(b));
        let c = ssd.tcp_accept().expect("a free connection slot");
        assert_ne!(c, b);
        assert!(!ssd.tcp_recv(b).await.unwrap().is_empty(), "the termination is still there to read");
        // the table is bounded: past MAX_FABRIC_CONNS open connections the next one is refused, and a release makes room again
        let mut open = vec![a, b, c];
        while let Some(id) = ssd.tcp_accept() {
            open.push(id);
            assert!(open.len() <= MAX_FABRIC_CONNS, "no more than MAX_FABRIC_CONNS slots");
        }
        assert_eq!(open.len(), MAX_FABRIC_CONNS);
        ssd.tcp_close(b).await.unwrap();
        assert_eq!(ssd.tcp_accept(), Some(b), "the slot the host let go of is the free one");
        assert_eq!(ssd.tcp_accept(), None);
    });
}
