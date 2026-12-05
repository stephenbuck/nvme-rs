//! Pieces shared by the Fabrics transports (features `tcp` and `rdma`): the subsystem NQN, Fabrics command types,
//! initiator-side SQE builders for Connect / Property Get / Property Set / Disconnect, the Identify Controller
//! fabrics fields, the Property Get helper and the NVM I/O command executor (`fabric_io`).

#[cfg(feature = "host")]
use alloc::vec;
#[cfg(feature = "host")]
use alloc::vec::Vec;

use crate::config::*;
use crate::nvme::*;
use crate::regs::*;
use crate::system::Ssd;
use crate::time::sleep_ns;
use crate::types::*;
use crate::wire::SqeWire;

pub const SUBNQN: &str = "nqn.2024-01.org.example:ssd-dma-fw";
pub const MAX_INCAPSULE: usize = 8192;
pub const BOUNCE_SIZE: usize = MAX_XFER_BLOCKS * PAGE_SIZE;
pub const FC_PROPERTY_SET: u8 = 0x00;
pub const FC_CONNECT: u8 = 0x01;
pub const FC_PROPERTY_GET: u8 = 0x04;
pub const FC_DISCONNECT: u8 = 0x08;
pub const OP_FABRICS: u8 = 0x7F;

/// Identify Controller bytes of a fabrics controller: SUBNQN (768), IOCCSZ (1792), IORCSZ (1796), ICDOFF (1800),
/// MSDBD (1803).
pub(crate) fn fill_identify_fabrics(b: &mut [u8]) {
    b[768..768 + SUBNQN.len()].copy_from_slice(SUBNQN.as_bytes());
    b[1792..1796].copy_from_slice(&(((64 + MAX_INCAPSULE) / 16) as u32).to_le_bytes());
    b[1796..1800].copy_from_slice(&1u32.to_le_bytes());
    b[1800..1802].copy_from_slice(&4u16.to_le_bytes());
    b[1803] = 1;
}

pub(crate) use crate::util::bytes::{get_u16 as le16, get_u32 as le32, get_u64 as le64};

#[allow(dead_code)] // used by the TCP / RDMA builders only
pub(crate) fn sqe_base(opcode: u8, cid: u16, nsid: u32) -> [u8; 64] {
    SqeWire::new(opcode, cid, nsid).to_array()
}

/// SGL1 as a data block of `len` bytes: in the capsule (subtype 1) or a transport data block (type 5 subtype Ah).
#[cfg(feature = "host")]
fn set_sgl(s: &mut SqeWire, len: u32, in_capsule: bool) {
    s.flags |= 0x40; // PSDT = SGL
    s.dptr.len = len.into();
    s.dptr.id = if in_capsule { 0x01 } else { 0x5A };
}

#[cfg(feature = "host")]
/// Set SGL1 to a data block of `len` bytes: in the capsule (subtype 1) or a transport data block (type 5 subtype Ah).
pub fn sqe_set_sgl(s: &mut [u8; 64], len: u32, in_capsule: bool) {
    let mut w = SqeWire::from_array(s);
    set_sgl(&mut w, len, in_capsule);
    *s = w.to_array();
}

/// A Fabrics command (opcode 7Fh) of type `fctype`.
#[cfg(feature = "host")]
fn fabrics(fctype: u8, cid: u16) -> SqeWire {
    let mut s = SqeWire::new(OP_FABRICS, cid, 0);
    s.set_fctype(fctype);
    s
}

#[cfg(feature = "host")]
fn sqe_auth(fctype: u8, cid: u16, len: u32, in_capsule: bool) -> [u8; 64] {
    let mut s = fabrics(fctype, cid);
    // `nvmf_auth_send_command`: spsp0 / spsp1 / secp in CDW10 bytes 1..3, tl / al in CDW11
    s.cdw10[0] = (u32::from(crate::crypto::auth::AUTH_SECP) << 24 | 1 << 16 | 1 << 8).into();
    s.cdw10[1] = len.into();
    if len > 0 {
        set_sgl(&mut s, len, in_capsule);
    }
    s.to_array()
}

/// Authentication Send of `len` bytes.
#[cfg(feature = "host")]
#[must_use]
pub fn sqe_auth_send(cid: u16, len: u32, in_capsule: bool) -> [u8; 64] {
    sqe_auth(crate::crypto::auth::FC_AUTH_SEND, cid, len, in_capsule)
}

/// Authentication Receive with room for `len` bytes.
#[cfg(feature = "host")]
#[must_use]
pub fn sqe_auth_recv(cid: u16, len: u32) -> [u8; 64] {
    sqe_auth(crate::crypto::auth::FC_AUTH_RECEIVE, cid, len, false)
}

#[cfg(feature = "host")]
#[must_use]
pub fn sqe_connect(cid: u16, qid: u16, sqsize: u16, kato: u32) -> [u8; 64] {
    let mut s = fabrics(FC_CONNECT, cid);
    set_sgl(&mut s, 1024, true);
    s.cdw10[0] = (u32::from(qid) << 16).into(); // RECFMT 0, QID
    s.cdw10[1] = u32::from(sqsize).into(); // SQSIZE, CATTR 0
    s.cdw10[2] = kato.into();
    s.to_array()
}

#[cfg(feature = "host")]
#[must_use]
pub fn connect_data(hostid: [u8; 16], cntlid: u16, subnqn: &str, hostnqn: &str) -> Vec<u8> {
    let mut d = vec![0u8; 1024];
    d[0..16].copy_from_slice(&hostid);
    d[16..18].copy_from_slice(&cntlid.to_le_bytes());
    d[256..256 + subnqn.len()].copy_from_slice(subnqn.as_bytes());
    d[512..512 + hostnqn.len()].copy_from_slice(hostnqn.as_bytes());
    d
}

#[cfg(feature = "host")]
#[must_use]
pub fn sqe_prop_get(cid: u16, ofst: u32, eight: bool) -> [u8; 64] {
    let mut s = fabrics(FC_PROPERTY_GET, cid);
    s.cdw10[0] = u32::from(eight).into(); // ATTRIB: size
    s.cdw10[2] = ofst.into();
    s.to_array()
}

#[cfg(feature = "host")]
#[must_use]
pub fn sqe_prop_set(cid: u16, ofst: u32, value: u32) -> [u8; 64] {
    let mut s = fabrics(FC_PROPERTY_SET, cid);
    s.cdw10[2] = ofst.into();
    s.cdw10[4] = value.into(); // VALUE: 8 bytes, the upper four 0
    s.to_array()
}

#[cfg(feature = "host")]
#[must_use]
pub fn sqe_disconnect(cid: u16) -> [u8; 64] {
    fabrics(FC_DISCONNECT, cid).to_array()
}

#[cfg(feature = "host")]
/// An admin command with `len` bytes of data (0 = none), data in or out by the opcode's direction bits.
#[must_use]
pub fn sqe_admin(opcode: u8, cid: u16, nsid: u32, cdw10: u32, cdw11: u32, len: u32, in_capsule: bool) -> [u8; 64] {
    let mut s = SqeWire::new(opcode, cid, nsid);
    if len > 0 {
        set_sgl(&mut s, len, in_capsule);
    }
    s.cdw10[0] = cdw10.into();
    s.cdw10[1] = cdw11.into();
    s.to_array()
}

#[cfg(feature = "host")]
/// An NVM command: SLBA, NLB (0's based) and `len` data bytes.
#[must_use]
pub fn sqe_nvm(opcode: u8, cid: u16, nsid: u32, slba: u64, nlb0: u16, len: u32, in_capsule: bool) -> [u8; 64] {
    let mut s = SqeWire::new(opcode, cid, nsid);
    if len > 0 {
        set_sgl(&mut s, len, in_capsule);
    }
    s.cdw10[0] = (slba as u32).into();
    s.cdw10[1] = ((slba >> 32) as u32).into();
    s.cdw10[2] = u32::from(nlb0).into();
    s.to_array()
}

impl Ssd {
    /// Fabrics Property Get: (status, 64-bit value).
    pub(crate) fn fabric_property_get(&self, sqe: &[u8; 64]) -> (NvmeStatus, u64) {
        let w = SqeWire::view(sqe);
        let (size8, ofst) = (w.cdw10[0].get() & 7 == 1, w.cdw10[2].get());
        match (ofst, size8) {
            (REG_CAP, true) => (NvmeStatus::SUCCESS, self.reg_read64(REG_CAP)),
            (REG_CAP, false) => (NvmeStatus::SUCCESS, u64::from(self.reg_read32(REG_CAP))),
            (REG_VS | REG_CC | REG_CSTS | REG_NSSR, false) => (NvmeStatus::SUCCESS, u64::from(self.reg_read32(ofst))),
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    /// NVM I/O command on queue pair `qid`.  Returns (status, result, bytes to send back).
    pub(crate) async fn fabric_io(&self, qid: u16, sqe: &[u8; 64], bounce: u64, dlen: usize) -> (NvmeStatus, u64, usize) {
        let opcode = sqe[0];
        let nsid = le32(sqe, 4);
        let mut cdw = [0u32; 16];
        for (i, w) in cdw.iter_mut().enumerate() {
            *w = le32(sqe, i * 4);
        }
        let slba = u64::from(cdw[10]) | u64::from(cdw[11]) << 32;
        let nlb = (cdw[12] & 0xFFFF) + 1;
        let want_len = nlb as usize * PAGE_SIZE;
        let run = |op: Op, lba: u64, n: u32, addr: u64| {
            let cdw = cdw;
            async move {
                loop {
                    match self.submit_raw(qid, op, nsid, lba, n, addr, cdw) {
                        Ok(t) => {
                            let c = self.wait(t).await;
                            return (c.status.to_nvme(), c.result);
                        }
                        Err(HostError::QueueFull) => sleep_ns(1000).await,
                        Err(_) => return (NvmeStatus::INTERNAL_ERROR, 0),
                    }
                }
            }
        };
        match opcode {
            0x00 => {
                let (s, r) = run(Op::Flush, 0, 0, 0).await;
                (s, r, 0)
            }
            0x01 | 0x02 | 0x05 => {
                if dlen != want_len {
                    return (NvmeStatus::SGL_DATA_LENGTH_INVALID, 0, 0);
                }
                let op = match opcode {
                    1 => Op::Write,
                    2 => Op::Read,
                    _ => Op::Compare,
                };
                let (s, r) = run(op, slba, nlb, bounce).await;
                (s, r, if opcode == 2 { dlen } else { 0 })
            }
            0x04 | 0x08 | 0x0C => {
                let op = match opcode {
                    4 => Op::WriteUncorrectable,
                    8 => Op::WriteZeroes,
                    _ => Op::Verify,
                };
                let (s, r) = run(op, slba, nlb, 0).await;
                (s, r, 0)
            }
            0x09 => {
                // Dataset Management: NR in CDW10 (0's based), AD in CDW11 bit 2; 16-byte ranges in the data
                let nr = (cdw[10] & 0xFF) as usize + 1;
                if dlen != nr * 16 {
                    return (NvmeStatus::SGL_DATA_LENGTH_INVALID, 0, 0);
                }
                // the zoned namespace is served by the zoned command set, one Trim per range; everything else is one Dsm command
                if cfg!(feature = "zns") && self.zns_nsid() == Some(nsid) {
                    if cdw[11] & 4 != 0 {
                        let d = self.host_copy_out(bounce, dlen);
                        for r in d.as_chunks::<16>().0.iter() {
                            let (n, lba) = (le32(r, 4), le64(r, 8));
                            let (s, _) = run(Op::Trim, lba, n, 0).await;
                            if !s.is_success() {
                                return (s, 0, 0);
                            }
                        }
                    }
                    (NvmeStatus::SUCCESS, 0, 0)
                } else {
                    let (s, r) = run(Op::Dsm, 0, 0, bounce).await;
                    (s, r, 0)
                }
            }
            0x19 => {
                let nr = (cdw[12] & 0xFF) as usize + 1;
                if dlen != nr * 32 {
                    return (NvmeStatus::SGL_DATA_LENGTH_INVALID, 0, 0);
                }
                let (s, r) = run(Op::Copy, slba, 0, bounce).await;
                (s, r, 0)
            }
            _ => (NvmeStatus::INVALID_OPCODE, 0, 0),
        }
    }
}
