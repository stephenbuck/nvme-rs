//! NVMe over RDMA transport.
//!
//! Run:  cargo test --release --features sim --test nvmerdma_tests


use nvme_rs::nvmetcp::Digests;
use nvme_rs::config::*;
use nvme_rs::fabrics::*;
use nvme_rs::nvme::*;
use nvme_rs::nvmerdma::*;
use nvme_rs::regs::*;
use nvme_rs::Ssd;

mod common;
use common::run;

fn pat(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(13).wrapping_add(seed)).collect()
}

const HOST: &str = "nqn.2024-01.org.example:host1";

async fn admin_qp(ssd: &Ssd) -> u16 {
    let qp = ssd.rdma_open(0, 7, 0, HOST).await.unwrap();
    // the default PCIe-style queue pair 1 is in the way of a fabric host that wants queue 1
    let _ = ssd.delete_io_queue_pair(1).await;
    qp
}

async fn io_qp(ssd: &Ssd, qid: u16) -> u16 {
    ssd.rdma_open(qid, 15, 0, HOST).await.unwrap()
}

fn st(e: NvmeStatus) -> u16 {
    e.field()
}

#[test]
fn identify_controller_has_fabrics_fields() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let id = ssd.identify_csi(1, 0, 0).await.unwrap();
        assert_eq!(&id[768..768 + SUBNQN.len()], SUBNQN.as_bytes());
        assert_eq!(u32::from_le_bytes(id[1792..1796].try_into().unwrap()), ((64 + MAX_INCAPSULE) / 16) as u32);
        assert_eq!(u32::from_le_bytes(id[1796..1800].try_into().unwrap()), 1);
    });
}

#[test]
fn cm_request_validation() {
    let ssd = Ssd::new();
    // good request: accept private data carries CRQSIZE
    assert_eq!(ssd.rdma_cm_connect(&rdma_cm_request(0, 0, 4, 8, 0)), Ok((0, RDMA_CRQSIZE)));
    let rej = |req: Vec<u8>| ssd.rdma_cm_connect(&req);
    assert_eq!(rej(rdma_cm_request(1, 0, 4, 7, 0)), Err(RdmaError::Rejected(CM_REJ_INVALID_RECFMT)));
    assert_eq!(rej(rdma_cm_request(0, 0, 4, 8, 0)[..8].to_vec()), Err(RdmaError::Rejected(CM_REJ_INVALID_RECFMT)), "short private data");
    assert_eq!(rej(rdma_cm_request(0, MAX_IO_QUEUES as u16 + 1, 4, 7, 0)), Err(RdmaError::Rejected(CM_REJ_INVALID_QID)));
    assert_eq!(rej(rdma_cm_request(0, 0, 4, 1, 0)), Err(RdmaError::Rejected(CM_REJ_INVALID_HSQSIZE)));
    assert_eq!(rej(rdma_cm_request(0, 0, 4, ADMIN_QUEUE_DEPTH as u16 + 1, 0)), Err(RdmaError::Rejected(CM_REJ_INVALID_HSQSIZE)));
    assert_eq!(rej(rdma_cm_request(0, 1, 4, QUEUE_DEPTH as u16 + 1, 0)), Err(RdmaError::Rejected(CM_REJ_INVALID_HSQSIZE)));
    assert_eq!(rej(rdma_cm_request(0, 1, 0, 8, 0)), Err(RdmaError::Rejected(CM_REJ_INVALID_HRQSIZE)));
    assert_eq!(rej(rdma_cm_request(0, 1, 4, 8, 9)), Err(RdmaError::Rejected(CM_REJ_INVALID_CNTLID)));
    assert_eq!(ssd.rdma_stats().rejects, 8);
}

#[test]
fn cm_resource_limit() {
    let ssd = Ssd::new();
    let mut n = 0;
    while ssd.rdma_cm_connect(&rdma_cm_request(0, 1, 4, 8, 0)).is_ok() {
        n += 1;
        assert!(n < 100);
    }
    assert_eq!(n, 2 * (MAX_IO_QUEUES + 1));
    assert_eq!(ssd.rdma_cm_connect(&rdma_cm_request(0, 1, 4, 8, 0)), Err(RdmaError::Rejected(CM_REJ_NO_RESOURCES)));
}

#[test]
fn connect_validation_and_sequence() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // a command before Connect
        let (q, _) = ssd.rdma_cm_connect(&rdma_cm_request(0, 0, 4, 8, 0)).unwrap();
        let r = ssd.rdma_exec(q, &sqe_prop_get(1, REG_VS, false), &[]).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::COMMAND_SEQUENCE_ERROR));
        let r = ssd.rdma_exec(q, &sqe_nvm(0x02, 2, NSID, 0, 0, 0, true), &[]).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::COMMAND_SEQUENCE_ERROR));
        // Connect has to agree with the CM request: qid and SQSIZE
        let d = connect_data([7; 16], 0xFFFF, SUBNQN, HOST);
        let r = ssd.rdma_exec(q, &sqe_connect(3, 1, 7, 0), &d).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::CONNECT_INVALID_PARAMETERS), "qid differs from the CM request");
        let r = ssd.rdma_exec(q, &sqe_connect(4, 0, 8, 0), &d).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::CONNECT_INVALID_PARAMETERS), "SQSIZE above HSQSIZE");
        // wrong subsystem, no host NQN, short data, bad record format
        let bad = connect_data([7; 16], 0xFFFF, "nqn.wrong", HOST);
        assert_eq!(ssd.rdma_exec(q, &sqe_connect(5, 0, 7, 0), &bad).await.unwrap().status, st(NvmeStatus::CONNECT_INVALID_PARAMETERS));
        let bad = connect_data([7; 16], 0xFFFF, SUBNQN, "");
        assert_eq!(ssd.rdma_exec(q, &sqe_connect(6, 0, 7, 0), &bad).await.unwrap().status, st(NvmeStatus::CONNECT_INVALID_PARAMETERS));
        let mut s = sqe_connect(7, 0, 7, 0);
        s[40] = 1;
        assert_eq!(ssd.rdma_exec(q, &s, &d).await.unwrap().status, st(NvmeStatus::CONNECT_INCOMPATIBLE_FORMAT));
        let mut s = sqe_connect(8, 0, 7, 0);
        s[32..36].copy_from_slice(&512u32.to_le_bytes());
        assert_eq!(ssd.rdma_exec(q, &s, &d[..512]).await.unwrap().status, st(NvmeStatus::SGL_DATA_LENGTH_INVALID));
        // a good one, and a second Connect on the same queue pair
        let r = ssd.rdma_exec(q, &sqe_connect(9, 0, 7, 0), &d).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(ssd.rdma_qp_qid(q), Some(0));
        assert_eq!(ssd.rdma_exec(q, &sqe_connect(10, 0, 7, 0), &d).await.unwrap().status, st(NvmeStatus::COMMAND_SEQUENCE_ERROR));
        // a second association is refused
        let (q2, _) = ssd.rdma_cm_connect(&rdma_cm_request(0, 0, 4, 8, 0)).unwrap();
        assert_eq!(ssd.rdma_exec(q2, &sqe_connect(1, 0, 7, 0), &d).await.unwrap().status, st(NvmeStatus::CONNECT_INVALID_PARAMETERS));
        // I/O queue pairs: the host has to match the association, the queue must be free
        let (i, _) = ssd.rdma_cm_connect(&rdma_cm_request(0, 1, 4, 16, 0)).unwrap();
        let other = connect_data([8; 16], 0, SUBNQN, HOST);
        let _ = ssd.delete_io_queue_pair(1).await;
        assert_eq!(ssd.rdma_exec(i, &sqe_connect(1, 1, 15, 0), &other).await.unwrap().status, st(NvmeStatus::CONNECT_INVALID_PARAMETERS), "other host id");
        let other = connect_data([7; 16], 0, SUBNQN, "nqn.other-host");
        assert_eq!(ssd.rdma_exec(i, &sqe_connect(2, 1, 15, 0), &other).await.unwrap().status, st(NvmeStatus::CONNECT_INVALID_PARAMETERS), "other host nqn");
        let ok = connect_data([7; 16], 0, SUBNQN, HOST);
        assert_eq!(ssd.rdma_exec(i, &sqe_connect(3, 1, 15, 0), &ok).await.unwrap().status, 0);
        let (i2, _) = ssd.rdma_cm_connect(&rdma_cm_request(0, 1, 4, 16, 0)).unwrap();
        assert_eq!(ssd.rdma_exec(i2, &sqe_connect(1, 1, 15, 0), &ok).await.unwrap().status, st(NvmeStatus::CONNECT_INVALID_PARAMETERS), "queue 1 is taken");
        assert_eq!(ssd.rdma_stats().connects, 2);
    });
}

#[test]
fn io_connect_before_the_admin_connect_is_a_sequence_error() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (i, _) = ssd.rdma_cm_connect(&rdma_cm_request(0, 1, 4, 16, 0)).unwrap();
        let d = connect_data([7; 16], 0, SUBNQN, HOST);
        assert_eq!(ssd.rdma_exec(i, &sqe_connect(1, 1, 15, 0), &d).await.unwrap().status, st(NvmeStatus::COMMAND_SEQUENCE_ERROR));
    });
}

#[test]
fn properties() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = admin_qp(&ssd).await;
        let r = ssd.rdma_exec(a, &sqe_prop_get(1, REG_CAP, true), &[]).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(r.dw0 as u64 | (r.dw1 as u64) << 32, ssd.reg_read64(REG_CAP));
        let r = ssd.rdma_exec(a, &sqe_prop_get(2, REG_VS, false), &[]).await.unwrap();
        assert_eq!(r.dw0, ssd.reg_read32(REG_VS));
        let r = ssd.rdma_exec(a, &sqe_prop_get(3, REG_CSTS, false), &[]).await.unwrap();
        assert_eq!(r.dw0 & CSTS_RDY, CSTS_RDY, "the connect brought the controller up");
        assert_eq!(ssd.rdma_exec(a, &sqe_prop_get(4, 0x100, false), &[]).await.unwrap().status, st(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.rdma_exec(a, &sqe_prop_get(5, REG_VS, true), &[]).await.unwrap().status, st(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.rdma_exec(a, &sqe_prop_set(6, REG_CSTS, 0), &[]).await.unwrap().status, st(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.rdma_exec(a, &sqe_prop_set(7, REG_CC, ssd.reg_read32(REG_CC)), &[]).await.unwrap().status, 0, "EN = 1 again is accepted");
        // properties are admin queue business
        let io = io_qp(&ssd, 1).await;
        assert_eq!(ssd.rdma_exec(io, &sqe_prop_get(8, REG_VS, false), &[]).await.unwrap().status, st(NvmeStatus::COMMAND_SEQUENCE_ERROR));
        // CC.EN = 0 resets the controller and drops I/O queue pairs
        let r = ssd.rdma_exec(a, &sqe_prop_set(9, REG_CC, ssd.reg_read32(REG_CC) & !CC_EN), &[]).await.unwrap();
        assert_eq!(r.status, 0);
        assert!(ssd.rdma_qp_closed(io));
        assert!(!ssd.rdma_qp_closed(a));
        let r = ssd.rdma_exec(a, &sqe_prop_get(10, REG_CSTS, false), &[]).await.unwrap();
        assert_eq!(r.dw0 & CSTS_RDY, 0);
        let r = ssd.rdma_exec(a, &sqe_prop_set(11, REG_CC, CC_EN | (6 << 16) | (4 << 20)), &[]).await.unwrap();
        assert_eq!(r.status, 0);
        let r = ssd.rdma_exec(a, &sqe_prop_get(12, REG_CSTS, false), &[]).await.unwrap();
        assert_eq!(r.dw0 & CSTS_RDY, CSTS_RDY);
        assert_eq!(ssd.rdma_send(io, &[0; 64]).await, Err(RdmaError::Closed));
    });
}

#[test]
fn admin_identify_with_a_keyed_sgl_lands_in_host_memory() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = admin_qp(&ssd).await;
        let mr = ssd.rdma_reg_mr(4096, false, true);
        let r = ssd.rdma_exec(a, &sqe_admin_keyed(OP_IDENTIFY, 1, 0, 1, 0, &mr, 4096, false), &[]).await.unwrap();
        assert_eq!(r.status, 0);
        let id = ssd.host_copy_out(mr.addr, 4096);
        assert_eq!(&id[768..768 + SUBNQN.len()], SUBNQN.as_bytes());
        assert_eq!(&id[4..24], &ssd.host_copy_out(mr.addr, 24)[4..24]);
        let s = ssd.rdma_stats();
        assert_eq!((s.rdma_writes, s.bytes_written, s.rdma_reads), (1, 4096, 0));
        // a log page (admin data out) and a Set Features (no data)
        let r = ssd.rdma_exec(a, &sqe_admin_keyed(OP_GET_LOG_PAGE, 2, 0xFFFF_FFFF, 0x02 | (127 << 16), 0, &mr, 512, false), &[]).await.unwrap();
        assert_eq!(r.status, 0);
        let r = ssd.rdma_exec(a, &sqe_admin(OP_SET_FEATURES, 3, 0, FID_ARBITRATION as u32, 3, 0, true), &[]).await.unwrap();
        assert_eq!(r.status, 0);
        // unknown opcode; queue management is Connect's job
        assert_eq!(ssd.rdma_exec(a, &sqe_admin(0x77, 4, 0, 0, 0, 0, true), &[]).await.unwrap().status, st(NvmeStatus::INVALID_OPCODE));
        assert_eq!(ssd.rdma_exec(a, &sqe_admin(OP_CREATE_IOSQ, 5, 0, 0, 0, 0, true), &[]).await.unwrap().status, st(NvmeStatus::INVALID_OPCODE));
        // a failing command: no data goes back
        let before = ssd.rdma_stats().rdma_writes;
        let r = ssd.rdma_exec(a, &sqe_admin_keyed(OP_IDENTIFY, 6, 0, 0xEE, 0, &mr, 4096, false), &[]).await.unwrap();
        assert_ne!(r.status, 0);
        assert_eq!(ssd.rdma_stats().rdma_writes, before);
        assert_eq!(r.sqid, 0);
    });
}

#[test]
fn io_write_and_read_through_keyed_regions() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_qp(&ssd).await;
        let io = io_qp(&ssd, 1).await;
        let len = 16 * PAGE_SIZE;
        let wmr = ssd.rdma_reg_mr(len as u32, true, false);
        let rmr = ssd.rdma_reg_mr(len as u32, false, true);
        let d = pat(len, 5);
        ssd.host_copy_in(wmr.addr, &d);
        let r = ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 10, NSID, 0, 15, &wmr, len as u32, false), &[]).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!((r.sqid, r.cid), (1, 10));
        let r = ssd.rdma_exec(io, &sqe_nvm_keyed(0x02, 11, NSID, 0, 15, &rmr, len as u32, false), &[]).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(ssd.host_copy_out(rmr.addr, len), d);
        let s = ssd.rdma_stats();
        assert_eq!((s.rdma_reads, s.bytes_read, s.rdma_writes, s.bytes_written), (1, len as u64, 1, len as u64));
        // a region offset: second page of a bigger region
        let big = ssd.rdma_reg_mr(3 * PAGE_SIZE as u32, false, true);
        let mut sqe = sqe_nvm(0x02, 12, NSID, 1, 0, 0, true);
        sqe_set_keyed(&mut sqe, &big, PAGE_SIZE as u32, PAGE_SIZE as u32, false);
        assert_eq!(ssd.rdma_exec(io, &sqe, &[]).await.unwrap().status, 0);
        assert_eq!(ssd.host_copy_out(big.addr + PAGE_SIZE as u64, PAGE_SIZE), d[PAGE_SIZE..2 * PAGE_SIZE]);
        assert!(ssd.host_copy_out(big.addr, PAGE_SIZE).iter().all(|&b| b == 0), "neighbours untouched");
        // an unwritten block reads back zeros
        let z = ssd.rdma_reg_mr(PAGE_SIZE as u32, false, true);
        ssd.host_copy_in(z.addr, &pat(PAGE_SIZE, 9));
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x02, 13, NSID, LOGICAL_BLOCKS as u64 - 100, 0, &z, PAGE_SIZE as u32, false), &[]).await.unwrap().status, 0);
        assert!(ssd.host_copy_out(z.addr, PAGE_SIZE).iter().all(|&b| b == 0));
    });
}

#[test]
fn in_capsule_data() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_qp(&ssd).await;
        let io = io_qp(&ssd, 1).await;
        let d = pat(2 * PAGE_SIZE, 3);
        let r = ssd.rdma_exec(io, &sqe_nvm(0x01, 1, NSID, 100, 1, d.len() as u32, true), &d).await.unwrap();
        assert_eq!(r.status, 0);
        assert_eq!(ssd.rdma_stats().rdma_reads, 0, "no RDMA READ for in-capsule data");
        let mr = ssd.rdma_reg_mr(d.len() as u32, false, true);
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x02, 2, NSID, 100, 1, &mr, d.len() as u32, false), &[]).await.unwrap().status, 0);
        assert_eq!(ssd.host_copy_out(mr.addr, d.len()), d);
        // in-capsule data on a read is refused; so is data that is not all there; an offset past the data
        let r = ssd.rdma_exec(io, &sqe_nvm(0x02, 3, NSID, 0, 0, PAGE_SIZE as u32, true), &pat(PAGE_SIZE, 1)).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::SGL_DATA_LENGTH_INVALID));
        let r = ssd.rdma_exec(io, &sqe_nvm(0x01, 4, NSID, 0, 1, d.len() as u32, true), &d[..PAGE_SIZE]).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::SGL_DATA_LENGTH_INVALID));
        let mut s = sqe_nvm(0x01, 5, NSID, 0, 0, PAGE_SIZE as u32, true);
        s[24..32].copy_from_slice(&16u64.to_le_bytes());
        assert_eq!(ssd.rdma_exec(io, &s, &d[..PAGE_SIZE]).await.unwrap().status, st(NvmeStatus::SGL_DATA_LENGTH_INVALID));
        // an offset inside the data works
        let mut s = sqe_nvm(0x01, 6, NSID, 7, 0, PAGE_SIZE as u32, true);
        s[24..32].copy_from_slice(&(PAGE_SIZE as u64).to_le_bytes());
        assert_eq!(ssd.rdma_exec(io, &s, &d).await.unwrap().status, 0);
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x02, 7, NSID, 7, 0, &mr, PAGE_SIZE as u32, false), &[]).await.unwrap().status, 0);
        assert_eq!(ssd.host_copy_out(mr.addr, PAGE_SIZE), d[PAGE_SIZE..]);
        // data length rules: the SGL length has to match the block count
        let r = ssd.rdma_exec(io, &sqe_nvm(0x01, 8, NSID, 0, 1, PAGE_SIZE as u32, true), &d[..PAGE_SIZE]).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::SGL_DATA_LENGTH_INVALID));
        // a descriptor type the transport does not know
        let mut s = sqe_nvm(0x01, 9, NSID, 0, 0, PAGE_SIZE as u32, true);
        s[39] = 0x5A;
        assert_eq!(ssd.rdma_exec(io, &s, &[]).await.unwrap().status, st(NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID));
        // more than the controller can stage
        let huge = ssd.rdma_reg_mr(1 << 20, true, true);
        let r = ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 10, NSID, 0, 255, &huge, 256 * PAGE_SIZE as u32, false), &[]).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::SGL_DATA_LENGTH_INVALID));
    });
}

#[test]
fn key_checks() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_qp(&ssd).await;
        let io = io_qp(&ssd, 1).await;
        let ro = ssd.rdma_reg_mr(PAGE_SIZE as u32, true, false); // the controller may only read it
        let wo = ssd.rdma_reg_mr(PAGE_SIZE as u32, false, true); // the controller may only write it
        let derr = st(NvmeStatus::DATA_TRANSFER_ERROR);
        // a write command needs RDMA READ access, a read command RDMA WRITE access
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 1, NSID, 0, 0, &wo, PAGE_SIZE as u32, false), &[]).await.unwrap().status, derr);
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x02, 2, NSID, 0, 0, &ro, PAGE_SIZE as u32, false), &[]).await.unwrap().status, derr);
        // beyond the end of the region, before its start, wrapping around
        let mut s = sqe_nvm(0x01, 3, NSID, 0, 0, 0, true);
        sqe_set_keyed(&mut s, &ro, 1, PAGE_SIZE as u32, false);
        assert_eq!(ssd.rdma_exec(io, &s, &[]).await.unwrap().status, derr);
        let mut s = sqe_nvm(0x01, 4, NSID, 0, 0, 0, true);
        sqe_set_keyed(&mut s, &ro, 0, PAGE_SIZE as u32, false);
        s[24..32].copy_from_slice(&(ro.addr - 1).to_le_bytes());
        assert_eq!(ssd.rdma_exec(io, &s, &[]).await.unwrap().status, derr);
        s[24..32].copy_from_slice(&u64::MAX.to_le_bytes());
        assert_eq!(ssd.rdma_exec(io, &s, &[]).await.unwrap().status, derr);
        // unknown key, deregistered key
        let mut forged = ro;
        forged.rkey ^= 0x55;
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 5, NSID, 0, 0, &forged, PAGE_SIZE as u32, false), &[]).await.unwrap().status, derr);
        assert!(ssd.rdma_dereg_mr(ro.rkey));
        assert!(!ssd.rdma_dereg_mr(ro.rkey));
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 6, NSID, 0, 0, &ro, PAGE_SIZE as u32, false), &[]).await.unwrap().status, derr);
        assert_eq!(ssd.rdma_stats().key_errors, 7);
        assert_eq!(ssd.rdma_stats().rdma_reads, 0, "no data moved");
        // the queue pair survives
        assert!(!ssd.rdma_qp_error(io));
        let ok = ssd.rdma_reg_mr(PAGE_SIZE as u32, true, true);
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 7, NSID, 0, 0, &ok, PAGE_SIZE as u32, false), &[]).await.unwrap().status, 0);
    });
}

#[test]
fn send_with_invalidate() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_qp(&ssd).await;
        let io = io_qp(&ssd, 1).await;
        let mr = ssd.rdma_reg_mr(PAGE_SIZE as u32, true, true);
        ssd.host_copy_in(mr.addr, &pat(PAGE_SIZE, 2));
        // a plain key stays valid
        let r = ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 1, NSID, 0, 0, &mr, PAGE_SIZE as u32, false), &[]).await.unwrap();
        assert_eq!((r.status, r.invalidated), (0, None));
        assert!(ssd.rdma_mr_valid(mr.rkey));
        // a failed command leaves the key alone
        let r = ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 2, NSID, u64::MAX / 2, 0, &mr, PAGE_SIZE as u32, true), &[]).await.unwrap();
        assert_ne!(r.status, 0);
        assert_eq!(r.invalidated, None);
        assert!(ssd.rdma_mr_valid(mr.rkey));
        // subtype Fh: the response invalidates the key, so it cannot be used again
        let r = ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 3, NSID, 1, 0, &mr, PAGE_SIZE as u32, true), &[]).await.unwrap();
        assert_eq!((r.status, r.invalidated), (0, Some(mr.rkey)));
        assert!(!ssd.rdma_mr_valid(mr.rkey));
        assert_eq!(ssd.rdma_stats().invalidates, 1);
        let r = ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 4, NSID, 1, 0, &mr, PAGE_SIZE as u32, false), &[]).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::DATA_TRANSFER_ERROR));
        // the same on a read (the RDMA WRITE happens, then the key goes)
        let rd = ssd.rdma_reg_mr(PAGE_SIZE as u32, false, true);
        let r = ssd.rdma_exec(io, &sqe_nvm_keyed(0x02, 5, NSID, 0, 0, &rd, PAGE_SIZE as u32, true), &[]).await.unwrap();
        assert_eq!(r.invalidated, Some(rd.rkey));
        assert_eq!(ssd.host_copy_out(rd.addr, PAGE_SIZE), pat(PAGE_SIZE, 2));
    });
}

#[test]
fn other_io_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_qp(&ssd).await;
        let io = io_qp(&ssd, 1).await;
        let d = pat(4 * PAGE_SIZE, 4);
        // 16 KiB does not fit the in-capsule data area: it goes through a keyed region
        let src = ssd.rdma_reg_mr(d.len() as u32, true, false);
        ssd.host_copy_in(src.addr, &d);
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x01, 1, NSID, 0, 3, &src, d.len() as u32, false), &[]).await.unwrap().status, 0);
        // Compare: match / mismatch
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x05, 2, NSID, 0, 3, &src, d.len() as u32, false), &[]).await.unwrap().status, 0);
        let mut e = d.clone();
        e[10] ^= 1;
        ssd.host_copy_in(src.addr, &e);
        assert_ne!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x05, 3, NSID, 0, 3, &src, e.len() as u32, false), &[]).await.unwrap().status, 0);
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm(0x00, 4, NSID, 0, 0, 0, true), &[]).await.unwrap().status, 0, "flush");
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm(0x0C, 5, NSID, 0, 3, 0, true), &[]).await.unwrap().status, 0, "verify");
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm(0x08, 6, NSID, 1, 0, 0, true), &[]).await.unwrap().status, 0, "write zeroes");
        let mr = ssd.rdma_reg_mr(d.len() as u32, false, true);
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x02, 7, NSID, 0, 3, &mr, d.len() as u32, false), &[]).await.unwrap().status, 0);
        let got = ssd.host_copy_out(mr.addr, d.len());
        assert_eq!(got[..PAGE_SIZE], d[..PAGE_SIZE]);
        assert!(got[PAGE_SIZE..2 * PAGE_SIZE].iter().all(|&b| b == 0));
        assert_eq!(got[2 * PAGE_SIZE..], d[2 * PAGE_SIZE..]);
        // Dataset Management with a keyed range list (RDMA READ), deallocating block 2
        let rl = ssd.rdma_reg_mr(16, true, false);
        let mut range = vec![0u8; 16];
        range[4..8].copy_from_slice(&1u32.to_le_bytes());
        range[8..16].copy_from_slice(&2u64.to_le_bytes());
        ssd.host_copy_in(rl.addr, &range);
        let mut s = sqe_nvm_keyed(0x09, 8, NSID, 0, 0, &rl, 16, false);
        s[40..44].copy_from_slice(&0u32.to_le_bytes());
        s[44..48].copy_from_slice(&4u32.to_le_bytes()); // AD
        assert_eq!(ssd.rdma_exec(io, &s, &[]).await.unwrap().status, 0);
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm_keyed(0x02, 9, NSID, 2, 0, &mr, PAGE_SIZE as u32, false), &[]).await.unwrap().status, 0);
        assert!(ssd.host_copy_out(mr.addr, PAGE_SIZE).iter().all(|&b| b == 0));
        assert_eq!(ssd.rdma_exec(io, &sqe_nvm(0x7E, 10, NSID, 0, 0, 0, true), &[]).await.unwrap().status, st(NvmeStatus::INVALID_OPCODE));
        // out of range
        let r = ssd.rdma_exec(io, &sqe_nvm_keyed(0x02, 11, NSID, u64::MAX / 2, 0, &mr, PAGE_SIZE as u32, false), &[]).await.unwrap();
        assert_ne!(r.status, 0);
    });
}

#[test]
fn queue_pair_credits_and_bad_sends() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // the host posted two receive buffers: the third response with none free is a receiver-not-ready
        let (q, _) = ssd.rdma_cm_connect(&rdma_cm_request(0, 0, 2, 8, 0)).unwrap();
        let d = connect_data([7; 16], 0xFFFF, SUBNQN, HOST);
        assert_eq!(ssd.rdma_exec(q, &sqe_connect(1, 0, 7, 0), &d).await.unwrap().status, 0);
        ssd.rdma_send(q, &rdma_capsule(&sqe_prop_get(2, REG_VS, false), &[])).await.unwrap();
        ssd.rdma_send(q, &rdma_capsule(&sqe_prop_get(3, REG_VS, false), &[])).await.unwrap();
        assert!(!ssd.rdma_qp_error(q));
        ssd.rdma_send(q, &rdma_capsule(&sqe_prop_get(4, REG_VS, false), &[])).await.unwrap();
        assert!(ssd.rdma_qp_error(q));
        assert_eq!(ssd.rdma_stats().host_rnr, 1);
        assert_eq!(ssd.rdma_send(q, &[0; 64]).await, Err(RdmaError::QpError));
        // a SEND shorter than a command, or longer than the receive buffer: local length error
        let (q2, _) = ssd.rdma_cm_connect(&rdma_cm_request(0, 1, 4, 16, 0)).unwrap();
        assert_eq!(ssd.rdma_send(q2, &[0; 63]).await, Err(RdmaError::QpError));
        assert!(ssd.rdma_qp_error(q2));
        let (q3, _) = ssd.rdma_cm_connect(&rdma_cm_request(0, 1, 4, 16, 0)).unwrap();
        assert_eq!(ssd.rdma_send(q3, &vec![0; 64 + MAX_INCAPSULE + 1]).await, Err(RdmaError::QpError));
        assert_eq!(ssd.rdma_send(99, &[0; 64]).await, Err(RdmaError::NoSuchQp));
    });
}

#[test]
fn receive_queue_credit_runs_out() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _a = admin_qp(&ssd).await;
        // Async Event Requests keep their receive buffer until they complete: AERL + 1 are allowed, the next fails
        // as a command (not as a receiver-not-ready) and gives its buffer back
        let a2 = ssd.rdma_open(0, 7, 0, HOST).await;
        assert!(a2.is_err(), "one association at a time");
        let qp = 0u16;
        for cid in 100..(100 + AERL as u16 + 2) {
            ssd.rdma_send(qp, &rdma_capsule(&sqe_admin(OP_ASYNC_EVENT_REQUEST, cid, 0, 0, 0, 0, true), &[])).await.unwrap();
        }
        nvme_rs::time::sleep_ns(1_000_000).await;
        let mut limited = 0;
        while let Some(r) = ssd.rdma_poll(qp).await.unwrap() {
            assert_eq!(r.status, st(NvmeStatus::AER_LIMIT));
            limited += 1;
        }
        assert_eq!(limited, 1);
        assert!(!ssd.rdma_qp_error(qp));
    });
}

#[test]
fn teardown() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = admin_qp(&ssd).await;
        let io = io_qp(&ssd, 1).await;
        // Disconnect on the I/O queue deletes it; the qid can be connected again
        assert_eq!(ssd.rdma_exec(io, &sqe_disconnect(1), &[]).await.unwrap().status, 0);
        assert!(ssd.rdma_qp_closed(io));
        let io2 = io_qp(&ssd, 1).await;
        // the CM disconnect of the host does the same
        ssd.rdma_disconnect(io2).await.unwrap();
        assert!(ssd.rdma_qp_closed(io2));
        assert_eq!(ssd.rdma_send(io2, &[0; 64]).await, Err(RdmaError::Closed));
        let io3 = io_qp(&ssd, 1).await;
        let w = pat(PAGE_SIZE, 3);
        assert_eq!(ssd.rdma_exec(io3, &sqe_nvm(0x01, 1, NSID, 7, 0, PAGE_SIZE as u32, true), &w).await.unwrap().status, 0);
        // the admin queue pair going away ends the association: I/O queue pairs close, the controller resets
        ssd.rdma_disconnect(a).await.unwrap();
        assert!(ssd.rdma_qp_closed(io3));
        assert_eq!(ssd.reg_read32(REG_CSTS) & CSTS_RDY, 0);
        // a new association works and the data is still there
        let a2 = admin_qp(&ssd).await;
        let io4 = io_qp(&ssd, 1).await;
        let mr = ssd.rdma_reg_mr(PAGE_SIZE as u32, false, true);
        assert_eq!(ssd.rdma_exec(io4, &sqe_nvm_keyed(0x02, 1, NSID, 7, 0, &mr, PAGE_SIZE as u32, false), &[]).await.unwrap().status, 0);
        assert_eq!(ssd.host_copy_out(mr.addr, PAGE_SIZE), w);
        // Disconnect on the admin queue ends it too
        assert_eq!(ssd.rdma_exec(a2, &sqe_disconnect(2), &[]).await.unwrap().status, 0);
        assert!(ssd.rdma_qp_closed(io4));
    });
}

#[test]
fn a_reset_behind_the_transports_back_ends_the_association() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = admin_qp(&ssd).await;
        let io = io_qp(&ssd, 1).await;
        ssd.ctrl_disable().await.unwrap();
        assert_eq!(ssd.rdma_send(io, &rdma_capsule(&sqe_nvm(0x00, 1, NSID, 0, 0, 0, true), &[])).await, Err(RdmaError::Closed));
        assert_eq!(ssd.rdma_send(a, &rdma_capsule(&sqe_prop_get(1, REG_VS, false), &[])).await, Err(RdmaError::Closed));
        // a fresh association can be made
        let a2 = ssd.rdma_open(0, 7, 0, HOST).await.unwrap();
        assert_eq!(ssd.rdma_qp_qid(a2), Some(0));
    });
}

#[test]
fn keep_alive_from_connect_and_a_parked_async_event_request() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = ssd.rdma_open(0, 7, 10_000, HOST).await.unwrap();
        assert_eq!(ssd.get_kato().await.unwrap(), 10_000);
        let s = sqe_admin(OP_ASYNC_EVENT_REQUEST, 9, 0, 0, 0, 0, true);
        assert_eq!(ssd.rdma_exec(a, &s, &[]).await, Err(RdmaError::NoResponse));
        assert_eq!(ssd.rdma_poll(a).await, Ok(None));
    });
}

#[test]
fn fabrics_commands_with_unknown_types() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = admin_qp(&ssd).await;
        let mut s = sqe_prop_get(1, REG_VS, false);
        s[4] = 0x55;
        assert_eq!(ssd.rdma_exec(a, &s, &[]).await.unwrap().status, st(NvmeStatus::INVALID_OPCODE));
        // data on a Property Get is refused
        let mut s = sqe_prop_get(2, REG_VS, false);
        s[39] = SGL_ID_OFFSET;
        assert_eq!(ssd.rdma_exec(a, &s, &[1, 2, 3]).await.unwrap().status, st(NvmeStatus::SGL_DATA_LENGTH_INVALID));
        // NSSR with the wrong magic is refused
        assert_eq!(ssd.rdma_exec(a, &sqe_prop_set(3, REG_NSSR, 1), &[]).await.unwrap().status, st(NvmeStatus::INVALID_FIELD));
    });
}

#[test]
fn subsystem_reset_through_nssr() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = admin_qp(&ssd).await;
        let io = io_qp(&ssd, 1).await;
        let r = ssd.rdma_exec(a, &sqe_prop_set(1, REG_NSSR, NSSR_MAGIC), &[]).await.unwrap();
        assert_eq!(r.status, 0);
        assert!(ssd.rdma_qp_closed(a));
        assert!(ssd.rdma_qp_closed(io));
    });
}

#[cfg(feature = "tcp")]
#[test]
fn one_transport_owns_the_controller_at_a_time() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::NONE, 0).await.unwrap();
        let r = ssd.tcp_connect(c, 0, 7, 0, HOST, Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        let (q, _) = ssd.rdma_cm_connect(&rdma_cm_request(0, 0, 4, 8, 0)).unwrap();
        let d = connect_data([7; 16], 0xFFFF, SUBNQN, HOST);
        let r = ssd.rdma_exec(q, &sqe_connect(1, 0, 7, 0), &d).await.unwrap();
        assert_eq!(r.status, st(NvmeStatus::CONNECT_CONTROLLER_BUSY));
        // after the TCP association ends, RDMA can take over
        ssd.tcp_close(c).await.unwrap();
        let r = ssd.rdma_exec(q, &sqe_connect(2, 0, 7, 0), &d).await.unwrap();
        assert_eq!(r.status, 0);
    });
}

#[test]
fn response_queue_head_and_ids() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = admin_qp(&ssd).await;
        let mut heads = vec![];
        for cid in 1..=9u16 {
            let r = ssd.rdma_exec(a, &sqe_prop_get(cid, REG_VS, false), &[]).await.unwrap();
            assert_eq!((r.sqid, r.cid), (0, cid));
            heads.push(r.sqhd);
        }
        // SQHD advances by one per command and wraps at the queue size the host asked for (8)
        assert!(heads.windows(2).all(|w| w[1] == (w[0] + 1) % 8), "{heads:?}");
    });
}

#[test]
fn queue_pair_slots_are_reused_once_disconnected_and_the_table_is_bounded() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let req = rdma_cm_request(0, 1, 4, 8, 0);
        let (a, _) = ssd.rdma_cm_connect(&req).unwrap();
        ssd.rdma_disconnect(a).await.unwrap();
        assert_eq!(ssd.rdma_cm_connect(&req).map(|r| r.0), Ok(a), "the disconnected slot is reused");
        // queue pairs that come and go reuse slots: with a table of MAX_FABRIC_CONNS, three times that many all connect
        for i in 0..3 * MAX_FABRIC_CONNS {
            let (q, _) = ssd.rdma_cm_connect(&req).unwrap_or_else(|e| panic!("connect {i}: {e:?}"));
            assert!(usize::from(q) < MAX_FABRIC_CONNS);
            ssd.rdma_disconnect(q).await.unwrap();
        }
    });
}
