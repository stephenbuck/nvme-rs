//! NVMe over RDMA transport (feature `rdma`).
//!
//! The "fabric" is a set of reliable-connected queue pairs.  The host side registers memory regions
//! ([`Ssd::rdma_reg_mr`]), opens a queue pair with a connection-manager request carrying the NVMe/RDMA private data
//! ([`Ssd::rdma_cm_connect`]), SENDs command capsules ([`Ssd::rdma_send`]) and polls the response capsules
//! ([`Ssd::rdma_poll`]).  Modelled: CM private data (RECFMT, QID, HRQSIZE, HSQSIZE, CNTLID) and CM rejects, the
//! controller's receive queue credit (a SEND beyond CRQSIZE outstanding commands is a receiver-not-ready that kills
//! the queue pair), command capsules with in-capsule data (SGL data block, subtype offset), keyed SGL data blocks
//! (address, 24 bit length, remote key; subtype 0Fh = invalidate the key) moved with RDMA READ (host to controller)
//! and RDMA WRITE (controller to host) after a check of the key, its access flags and its range, SEND with
//! invalidate for the response, response credit on the host's receive queue (HRQSIZE), Fabrics Connect /
//! Property Get / Property Set / Disconnect, and queue pair teardown.  Layouts, field offsets, CM reject codes and
//! status codes are from memory of the RDMA transport binding and unverified.
//!
//! **Mapping.**  Same as the TCP transport (see `nvmetcp.rs`): a queue pair becomes the admin queue (qid 0) or I/O
//! queue (qid 1..) by its Fabrics Connect, commands go through the normal admin path or the I/O submission queue, and
//! data is staged in a 64 KiB bounce buffer in host memory per queue pair.  The RDMA READ / WRITE move bytes between the
//! registered region and the bounce buffer.
//!
//! **Simplifications.**  The admin Connect also enables the controller; Property Set CC.EN = 0 resets the controller
//! and drops every I/O queue pair.  A queue pair handles commands in arrival order, one at a time (apart from a
//! parked Async Event Request).  Only one transport may own the controller association at a time (with `tcp`, a
//! Connect on the other transport is answered Controller Busy).  A bad key / range / access flag fails the command
//! with Data Transfer Error and is counted; it does not tear down the queue pair.  No SRQ, no multiple SGL
//! descriptors per command, no authentication.

use alloc::rc::Rc;
#[cfg(feature = "host")]
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::fabrics::*;
use crate::nvme::*;
use crate::regs::*;
use crate::system::Ssd;

/// Controller receive queue size (CRQSIZE): commands the controller accepts at once on one queue pair.
pub const RDMA_CRQSIZE: u16 = QUEUE_DEPTH as u16;

/// CM private data of a connection request: RECFMT u16, QID u16, HRQSIZE u16, HSQSIZE u16, CNTLID u16.
pub const CM_REQ_LEN: usize = 32;
pub const CM_REJ_INVALID_RECFMT: u16 = 1;
pub const CM_REJ_INVALID_QID: u16 = 2;
pub const CM_REJ_INVALID_HSQSIZE: u16 = 3;
pub const CM_REJ_INVALID_HRQSIZE: u16 = 4;
pub const CM_REJ_NO_RESOURCES: u16 = 5;
pub const CM_REJ_INVALID_CNTLID: u16 = 6;

/// SGL identifiers: data block / offset (in the capsule), keyed data block / address, keyed with invalidate.
pub const SGL_ID_OFFSET: u8 = 0x01;
pub const SGL_ID_KEYED: u8 = 0x40;
pub const SGL_ID_KEYED_INVALIDATE: u8 = 0x4F;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum RdmaError {
    NoSuchQp,
    /// The queue pair was disconnected.
    Closed,
    /// The queue pair is in the error state (receiver not ready, bad capsule length, host receive queue overrun).
    QpError,
    /// The connection request was rejected (CM reject status), or Connect failed (NVMe status).
    Rejected(u16),
    /// `rdma_exec` got no response (the command is parked, e.g. an Async Event Request).
    NoResponse,
}

impl core::fmt::Display for RdmaError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            RdmaError::NoSuchQp => f.write_str("no such RDMA queue pair"),
            RdmaError::Closed => f.write_str("RDMA queue pair disconnected"),
            RdmaError::QpError => f.write_str("RDMA queue pair in the error state"),
            RdmaError::Rejected(s) => write!(f, "RDMA connection rejected (status {s:#x})"),
            RdmaError::NoResponse => f.write_str("no response capsule"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for RdmaError {}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RdmaStats {
    pub sends_in: u64,
    pub sends_out: u64,
    pub commands: u64,
    pub rdma_reads: u64,
    pub rdma_writes: u64,
    pub bytes_read: u64,
    pub bytes_written: u64,
    pub invalidates: u64,
    pub key_errors: u64,
    pub rnr: u64,
    pub host_rnr: u64,
    pub connects: u64,
    pub rejects: u64,
}

/// A registered memory region of the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RdmaMr {
    pub addr: u64,
    pub len: u32,
    pub rkey: u32,
    pub remote_read: bool,
    pub remote_write: bool,
}

/// A decoded response capsule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RdmaResp {
    pub dw0: u32,
    pub dw1: u32,
    pub sqhd: u16,
    pub sqid: u16,
    pub cid: u16,
    pub status: u16,
    /// The remote key the response SEND invalidated (keyed SGL subtype 0Fh).
    pub invalidated: Option<u32>,
}

struct Qp {
    cm_qid: u16,
    hrqsize: u16,
    hsqsize: u16,
    qid: Cell<Option<u16>>,
    closed: Cell<bool>,
    /// The host has let go of the id (`rdma_disconnect`): once closed too, the slot can carry a new queue pair.
    released: Cell<bool>,
    error: Cell<bool>,
    outstanding: Cell<u16>,
    rx: RefCell<Vec<RdmaResp>>,
    sqhd: Cell<u16>,
    bounce: Cell<u64>,
    aer: RefCell<Vec<(u16, AdminTicket)>>,
}

impl super::Released for Qp {
    fn released(&self) -> bool {
        self.released.get() // set together with `closed`, with no await between
    }
}

struct Assoc {
    hostnqn: Vec<u8>,
    hostid: [u8; 16],
}

pub struct RdmaState {
    qps: RefCell<Vec<Rc<Qp>>>,
    mrs: RefCell<Vec<RdmaMr>>,
    next_rkey: Cell<u32>,
    assoc: RefCell<Option<Assoc>>,
    resets: Cell<u32>,
    admin_mem: Cell<Option<(u64, u64)>>,
    stats: Cell<RdmaStats>,
}

impl core::fmt::Debug for RdmaState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RdmaState").finish_non_exhaustive()
    }
}

impl RdmaState {
    #[must_use]
    pub fn new() -> Self {
        RdmaState {
            qps: RefCell::new(Vec::new()),
            mrs: RefCell::new(Vec::new()),
            next_rkey: Cell::new(0x1000),
            assoc: RefCell::new(None),
            resets: Cell::new(0),
            admin_mem: Cell::new(None),
            stats: Cell::new(RdmaStats::default()),
        }
    }
    fn bump(&self, f: impl FnOnce(&mut RdmaStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }
    pub(crate) fn has_assoc(&self) -> bool {
        self.assoc.borrow().is_some()
    }
    pub(crate) fn reset(&self) {
        for q in self.qps.borrow().iter() {
            q.closed.set(true);
        }
        *self.assoc.borrow_mut() = None;
    }
}

impl Default for RdmaState {
    fn default() -> Self {
        Self::new()
    }
}

fn le24(b: &[u8], o: usize) -> u32 {
    u32::from(b[o]) | u32::from(b[o + 1]) << 8 | u32::from(b[o + 2]) << 16
}

impl Ssd {
    // ---- host (verbs) API -------------------------------------------------------------------------------

    /// Register `len` bytes of host memory with remote access flags; the region gets a fresh remote key.
    pub fn rdma_reg_mr(&self, len: u32, remote_read: bool, remote_write: bool) -> RdmaMr {
        let t = &self.nvme.rdma;
        let rkey = t.next_rkey.get();
        t.next_rkey.set(rkey.wrapping_add(0x101));
        let mr = RdmaMr { addr: self.host_alloc(len as usize), len, rkey, remote_read, remote_write };
        t.mrs.borrow_mut().push(mr);
        mr
    }

    /// Deregister a region: its key stops working.
    pub fn rdma_dereg_mr(&self, rkey: u32) -> bool {
        let mut m = self.nvme.rdma.mrs.borrow_mut();
        let n = m.len();
        m.retain(|x| x.rkey != rkey);
        m.len() != n
    }

    /// Is the key still valid?
    pub fn rdma_mr_valid(&self, rkey: u32) -> bool {
        self.nvme.rdma.mrs.borrow().iter().any(|x| x.rkey == rkey)
    }

    fn rdma_qp(&self, id: u16) -> Result<Rc<Qp>, RdmaError> {
        self.nvme.rdma.qps.borrow().get(id as usize).cloned().ok_or(RdmaError::NoSuchQp)
    }

    /// CM connection request: returns the queue pair id and the CRQSIZE of the accept private data, or a reject.
    /// `req` is the private data (see [`rdma_cm_request`]).
    pub fn rdma_cm_connect(&self, req: &[u8]) -> Result<(u16, u16), RdmaError> {
        let t = &self.nvme.rdma;
        let rej = |c: u16| {
            t.bump(|s| s.rejects += 1);
            Err(RdmaError::Rejected(c))
        };
        if req.len() < CM_REQ_LEN {
            return rej(CM_REJ_INVALID_RECFMT);
        }
        let (recfmt, qid, hrq, hsq, cntlid) = (le16(req, 0), le16(req, 2), le16(req, 4), le16(req, 6), le16(req, 8));
        if recfmt != 0 {
            return rej(CM_REJ_INVALID_RECFMT);
        }
        if qid as usize > MAX_IO_QUEUES {
            return rej(CM_REJ_INVALID_QID);
        }
        let max_sq = if qid == 0 { ADMIN_QUEUE_DEPTH as u16 } else { QUEUE_DEPTH as u16 };
        if hsq < 2 || hsq > max_sq {
            return rej(CM_REJ_INVALID_HSQSIZE);
        }
        if hrq == 0 {
            return rej(CM_REJ_INVALID_HRQSIZE);
        }
        if cntlid != self.cntlid() && cntlid != 0xFFFF {
            return rej(CM_REJ_INVALID_CNTLID);
        }
        if t.qps.borrow().iter().filter(|q| !q.closed.get()).count() >= 2 * (MAX_IO_QUEUES + 1) {
            return rej(CM_REJ_NO_RESOURCES);
        }
        let q = Rc::new(Qp {
            cm_qid: qid,
            hrqsize: hrq,
            hsqsize: hsq,
            qid: Cell::new(None),
            closed: Cell::new(false),
            released: Cell::new(false),
            error: Cell::new(false),
            outstanding: Cell::new(0),
            rx: RefCell::new(Vec::new()),
            sqhd: Cell::new(0),
            bounce: Cell::new(0),
            aer: RefCell::new(Vec::new()),
        });
        let mut v = t.qps.borrow_mut();
        let Some(id) = super::put_conn(&mut v, q) else { return rej(CM_REJ_NO_RESOURCES) };
        Ok((id, RDMA_CRQSIZE))
    }

    /// SEND a command capsule (the 64 byte SQE followed by the in-capsule data) on the queue pair.  The command is
    /// processed (and its data moved) before this returns; the response is then available from [`Ssd::rdma_poll`].
    pub async fn rdma_send(&self, id: u16, capsule: &[u8]) -> Result<(), RdmaError> {
        let q = self.rdma_qp(id)?;
        if q.closed.get() {
            return Err(RdmaError::Closed);
        }
        if q.error.get() {
            return Err(RdmaError::QpError);
        }
        self.rdma_check_reset();
        if q.closed.get() {
            return Err(RdmaError::Closed);
        }
        let t = &self.nvme.rdma;
        // the receive buffer is CAPSULE + ICD bytes: a longer SEND is a local length error, a shorter one is no command
        if capsule.len() < 64 || capsule.len() > 64 + MAX_INCAPSULE {
            q.error.set(true);
            return Err(RdmaError::QpError);
        }
        if q.outstanding.get() >= RDMA_CRQSIZE {
            // no receive buffer posted: receiver not ready
            t.bump(|s| s.rnr += 1);
            q.error.set(true);
            return Err(RdmaError::QpError);
        }
        q.outstanding.set(q.outstanding.get() + 1);
        t.bump(|s| {
            s.sends_in += 1;
            s.commands += 1;
        });
        let mut sqe = [0u8; 64];
        sqe.copy_from_slice(&capsule[..64]);
        self.rdma_command(&q, sqe, &capsule[64..]).await;
        Ok(())
    }

    /// Take one response capsule from the queue pair (also delivers a parked Async Event Request that completed).
    pub async fn rdma_poll(&self, id: u16) -> Result<Option<RdmaResp>, RdmaError> {
        let q = self.rdma_qp(id)?;
        let parked: Vec<(u16, AdminTicket)> = q.aer.borrow_mut().drain(..).collect();
        for (cid, tk) in parked {
            if self.nvme.admin_cpl[tk.0 as usize].signaled() {
                let cqe = self.admin_wait(tk).await;
                self.rdma_respond(&q, cid, cqe.status, cqe.dw0, 0, None);
            } else {
                q.aer.borrow_mut().push((cid, tk));
            }
        }
        let mut rx = q.rx.borrow_mut();
        if rx.is_empty() {
            return if q.error.get() { Err(RdmaError::QpError) } else { Ok(None) };
        }
        Ok(Some(rx.remove(0)))
    }

    /// CM disconnect by the host: an I/O queue pair deletes its queue, the admin one ends the association.
    pub async fn rdma_disconnect(&self, id: u16) -> Result<(), RdmaError> {
        let q = self.rdma_qp(id)?;
        q.released.set(true); // the host will not use the id again
        if q.closed.get() {
            return Ok(());
        }
        q.closed.set(true);
        match q.qid.get() {
            Some(0) => self.rdma_end_association().await,
            Some(n) if self.nvme.rdma.has_assoc() => {
                let _ = self.delete_io_queue_pair(n).await;
            }
            _ => {}
        }
        Ok(())
    }

    pub fn rdma_qp_closed(&self, id: u16) -> bool {
        self.rdma_qp(id).map_or(true, |q| q.closed.get())
    }
    pub fn rdma_qp_error(&self, id: u16) -> bool {
        self.rdma_qp(id).is_ok_and(|q| q.error.get())
    }
    /// Queue id the queue pair was bound to by Connect.
    pub fn rdma_qp_qid(&self, id: u16) -> Option<u16> {
        self.rdma_qp(id).ok().and_then(|q| q.qid.get())
    }
    pub fn rdma_stats(&self) -> RdmaStats {
        self.nvme.rdma.stats.get()
    }

    // ---- controller side --------------------------------------------------------------------------------

    pub(crate) fn rdma_check_reset(&self) {
        let t = &self.nvme.rdma;
        if t.has_assoc() && self.regs.resets() != t.resets.get() {
            t.reset();
        }
    }

    async fn rdma_end_association(&self) {
        let t = &self.nvme.rdma;
        for q in t.qps.borrow().iter() {
            q.closed.set(true);
        }
        *t.assoc.borrow_mut() = None;
        let _ = self.ctrl_disable().await;
        t.resets.set(self.regs.resets());
    }

    /// Response SEND (with invalidate when `inv` is a key); the command's receive buffer is free again.
    fn rdma_respond(&self, q: &Qp, cid: u16, st: NvmeStatus, dw0: u32, dw1: u32, inv: Option<u32>) {
        q.outstanding.set(q.outstanding.get().saturating_sub(1));
        if q.rx.borrow().len() >= q.hrqsize as usize {
            // the host has no receive buffer posted for it
            self.nvme.rdma.bump(|s| s.host_rnr += 1);
            q.error.set(true);
            return;
        }
        let sqhd = q.sqhd.get();
        q.sqhd.set(sqhd.wrapping_add(1) % q.hsqsize.max(1));
        if let Some(k) = inv {
            self.nvme.rdma.mrs.borrow_mut().retain(|m| m.rkey != k);
            self.nvme.rdma.bump(|s| s.invalidates += 1);
        }
        self.nvme.rdma.bump(|s| s.sends_out += 1);
        q.rx.borrow_mut().push(RdmaResp { dw0, dw1, sqhd, sqid: q.qid.get().unwrap_or(q.cm_qid), cid, status: st.field(), invalidated: inv });
    }

    fn rdma_bounce(&self, q: &Qp) -> u64 {
        if q.bounce.get() == 0 {
            q.bounce.set(self.host_alloc(BOUNCE_SIZE));
        }
        q.bounce.get()
    }

    /// Look up and check a remote key for `len` bytes at `addr`.
    fn rdma_check_key(&self, key: u32, addr: u64, len: u32, write: bool) -> Result<(), NvmeStatus> {
        let ok = self.nvme.rdma.mrs.borrow().iter().any(|m| {
            m.rkey == key
                && (if write { m.remote_write } else { m.remote_read })
                && addr >= m.addr
                && addr.checked_add(u64::from(len)).is_some_and(|e| e <= m.addr + u64::from(m.len))
        });
        if ok {
            Ok(())
        } else {
            self.nvme.rdma.bump(|s| s.key_errors += 1);
            Err(NvmeStatus::DATA_TRANSFER_ERROR)
        }
    }

    async fn rdma_command(&self, q: &Rc<Qp>, sqe: [u8; 64], incap: &[u8]) {
        let cid = le16(&sqe, 2);
        let opcode = sqe[0];
        let fabrics = opcode == OP_FABRICS;
        let fail = |s: &Self, st: NvmeStatus| s.rdma_respond(q, cid, st, 0, 0, None);
        if !fabrics && q.qid.get().is_none() {
            return fail(self, NvmeStatus::COMMAND_SEQUENCE_ERROR);
        }
        let sgl = sqe[39];
        let keyed = sgl == SGL_ID_KEYED || sgl == SGL_ID_KEYED_INVALIDATE;
        let dlen = if keyed { le24(&sqe, 32) as usize } else if sgl != 0 { le32(&sqe, 32) as usize } else { 0 };
        let has_data = dlen > 0 && (!fabrics || sqe[4] == FC_CONNECT);
        let host_to_ctrl = has_data && if fabrics { sqe[4] == FC_CONNECT } else { opcode & 1 != 0 };
        let mut data: Vec<u8> = Vec::new();
        let (mut key_addr, mut key) = (0u64, 0u32);
        if has_data {
            if !keyed && sgl != SGL_ID_OFFSET {
                return fail(self, NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID);
            }
            let cap = if q.qid.get() == Some(0) || fabrics { ADMIN_BUF_SIZE.max(1024) } else { BOUNCE_SIZE };
            if dlen > cap {
                return fail(self, NvmeStatus::SGL_DATA_LENGTH_INVALID);
            }
            if sgl == SGL_ID_OFFSET {
                // an offset that does not fit a usize (a 32-bit board) is out of range, not cut down to one that fits
                let off = usize::try_from(le64(&sqe, 24)).unwrap_or(usize::MAX);
                if !host_to_ctrl || dlen > MAX_INCAPSULE || off.checked_add(dlen).map_or(true, |e| e > incap.len()) {
                    return fail(self, NvmeStatus::SGL_DATA_LENGTH_INVALID);
                }
                data = incap[off..off + dlen].to_vec();
            } else {
                if !incap.is_empty() {
                    return fail(self, NvmeStatus::SGL_DATA_LENGTH_INVALID);
                }
                key_addr = le64(&sqe, 24);
                key = get_u32(&sqe, 35);
                if let Err(s) = self.rdma_check_key(key, key_addr, dlen as u32, !host_to_ctrl) {
                    return fail(self, s);
                }
                if host_to_ctrl {
                    // RDMA READ of the host's buffer
                    data = self.host_copy_out(key_addr, dlen);
                    self.nvme.rdma.bump(|s| {
                        s.rdma_reads += 1;
                        s.bytes_read += dlen as u64;
                    });
                }
            }
        } else if !incap.is_empty() {
            return fail(self, NvmeStatus::SGL_DATA_LENGTH_INVALID);
        }
        let inv = if sgl == SGL_ID_KEYED_INVALIDATE && has_data { Some(key) } else { None };
        if fabrics {
            return self.rdma_fabrics(q, &sqe, &data, inv).await;
        }
        let bounce = self.rdma_bounce(q);
        if !data.is_empty() {
            self.host_copy_in(bounce, &data);
        }
        let mut raw = sqe;
        raw[24..40].fill(0); // the SGL has been consumed
        let nsid = le32(&sqe, 4);
        let cdw = |i: usize| le32(&sqe, i * 4);
        let (st, result, out_len): (NvmeStatus, u64, usize) = if q.qid.get() == Some(0) {
            if opcode == OP_ASYNC_EVENT_REQUEST {
                match self.admin_submit(AdminCmd { opcode, ..Default::default() }) {
                    Ok(t) => {
                        q.aer.borrow_mut().push((cid, t));
                        return;
                    }
                    Err(_) => return fail(self, NvmeStatus::INTERNAL_ERROR),
                }
            }
            if matches!(opcode, OP_DELETE_IOSQ | OP_CREATE_IOSQ | OP_DELETE_IOCQ | OP_CREATE_IOCQ) {
                // queues come from Connect / Disconnect on a fabric
                return fail(self, NvmeStatus::INVALID_OPCODE);
            }
            let cmd = AdminCmd { opcode, nsid, prp1: if dlen > 0 { bounce } else { 0 }, prp2: 0, cdw10: cdw(10), cdw11: cdw(11), cdw12: cdw(12), cdw13: cdw(13), cdw14: cdw(14), cdw15: cdw(15), ..Default::default() };
            let r = self.admin(cmd).await;
            (r.status, u64::from(r.dw0), if opcode & 2 != 0 { dlen } else { 0 })
        } else {
            let Some(qid) = q.qid.get() else { return fail(self, NvmeStatus::COMMAND_SEQUENCE_ERROR) }; // no Connect on this queue pair
            self.fabric_io(qid, &raw, bounce, dlen).await
        };
        if st.is_success() && out_len > 0 && !host_to_ctrl && key_addr != 0 {
            // RDMA WRITE into the host's buffer
            let d = self.host_copy_out(bounce, out_len.min(dlen));
            self.host_copy_in(key_addr, &d);
            self.nvme.rdma.bump(|s| {
                s.rdma_writes += 1;
                s.bytes_written += d.len() as u64;
            });
        }
        // a failed command leaves the key valid: the host still owns it
        self.rdma_respond(q, cid, st, result as u32, (result >> 32) as u32, if st.is_success() { inv } else { None });
    }

    async fn rdma_fabrics(&self, q: &Rc<Qp>, sqe: &[u8; 64], data: &[u8], inv: Option<u32>) {
        let cid = le16(sqe, 2);
        let reply = |s: &Self, st: NvmeStatus, dw0: u32, dw1: u32| s.rdma_respond(q, cid, st, dw0, dw1, if st.is_success() { inv } else { None });
        let t = &self.nvme.rdma;
        match sqe[4] {
            FC_CONNECT => {
                if q.qid.get().is_some() {
                    return reply(self, NvmeStatus::COMMAND_SEQUENCE_ERROR, 0, 0);
                }
                let (recfmt, qid, sqsize) = (le16(sqe, 40), le16(sqe, 42), le16(sqe, 44) as usize + 1);
                if recfmt != 0 {
                    return reply(self, NvmeStatus::CONNECT_INCOMPATIBLE_FORMAT, 0, 0);
                }
                if data.len() != 1024 {
                    return reply(self, NvmeStatus::SGL_DATA_LENGTH_INVALID, 0, 0);
                }
                let nul = |b: &[u8]| b.iter().position(|&x| x == 0).unwrap_or(b.len());
                let (subnqn, hostnqn) = (&data[256..512], &data[512..768]);
                let (subnqn, hostnqn) = (&subnqn[..nul(subnqn)], &hostnqn[..nul(hostnqn)]);
                let mut hostid = [0u8; 16];
                hostid.copy_from_slice(&data[0..16]);
                let cntlid = le16(data, 16);
                if subnqn != SUBNQN.as_bytes() || hostnqn.is_empty() {
                    return reply(self, NvmeStatus::CONNECT_INVALID_PARAMETERS, 0, 0);
                }
                // the Connect must agree with the CM request it follows
                if qid != q.cm_qid || sqsize > q.hsqsize as usize {
                    return reply(self, NvmeStatus::CONNECT_INVALID_PARAMETERS, 0, 0);
                }
                if qid == 0 {
                    #[cfg(feature = "tcp")]
                    if self.tcp_has_assoc() {
                        return reply(self, NvmeStatus::CONNECT_CONTROLLER_BUSY, 0, 0);
                    }
                    if cntlid != 0xFFFF && cntlid != self.cntlid() || !(2..=ADMIN_QUEUE_DEPTH).contains(&sqsize) || t.has_assoc() {
                        return reply(self, NvmeStatus::CONNECT_INVALID_PARAMETERS, 0, 0);
                    }
                    let (asq, acq) = match t.admin_mem.get() {
                        Some(m) => m,
                        None => {
                            let m = (self.host_alloc(ADMIN_QUEUE_DEPTH * 64), self.host_alloc(ADMIN_QUEUE_DEPTH * 16));
                            t.admin_mem.set(Some(m));
                            m
                        }
                    };
                    if !self.regs.operational() && self.ctrl_enable(ADMIN_QUEUE_DEPTH as u16, asq, acq).await.is_err() {
                        return reply(self, NvmeStatus::CONNECT_CONTROLLER_BUSY, 0, 0);
                    }
                    *t.assoc.borrow_mut() = Some(Assoc { hostnqn: hostnqn.to_vec(), hostid });
                    t.resets.set(self.regs.resets());
                    let kato = le32(sqe, 48);
                    if kato != 0 {
                        self.nvme.ka.set_kato(kato);
                    }
                    q.qid.set(Some(0));
                } else {
                    let ok = match t.assoc.borrow().as_ref() {
                        None => return reply(self, NvmeStatus::COMMAND_SEQUENCE_ERROR, 0, 0),
                        Some(a) => a.hostnqn == hostnqn && a.hostid == hostid,
                    };
                    let taken = t.qps.borrow().iter().any(|o| !o.closed.get() && o.qid.get() == Some(qid));
                    if !ok || cntlid != self.cntlid() || taken || !(2..=QUEUE_DEPTH).contains(&sqsize) {
                        return reply(self, NvmeStatus::CONNECT_INVALID_PARAMETERS, 0, 0);
                    }
                    if let Err(s) = self.create_io_queue_pair(qid, sqsize as u16).await {
                        return reply(self, if s == NvmeStatus::INVALID_FIELD { NvmeStatus::CONNECT_INVALID_PARAMETERS } else { s }, 0, 0);
                    }
                    // reservations tell hosts apart by the Host ID of the Connect that created the queue
                    #[cfg(feature = "rsv")]
                    self.rsv_bind_queue(qid, Some(u128::from_le_bytes(hostid)));
                    q.qid.set(Some(qid));
                }
                t.bump(|s| s.connects += 1);
                reply(self, NvmeStatus::SUCCESS, u32::from(self.cntlid()), 0);
            }
            FC_PROPERTY_GET | FC_PROPERTY_SET if q.qid.get() != Some(0) => reply(self, NvmeStatus::COMMAND_SEQUENCE_ERROR, 0, 0),
            FC_PROPERTY_GET => {
                let (st, v) = self.fabric_property_get(sqe);
                reply(self, st, v as u32, (v >> 32) as u32);
            }
            FC_PROPERTY_SET => {
                let (size8, ofst, val) = (sqe[40] & 7 == 1, le32(sqe, 48), le64(sqe, 56));
                if size8 {
                    return reply(self, NvmeStatus::INVALID_FIELD, 0, 0);
                }
                let val = val as u32;
                match ofst {
                    REG_CC => {
                        let was = self.reg_read32(REG_CC) & CC_EN != 0;
                        if val & CC_EN == 0 && was {
                            // a controller reset: I/O queue pairs end with it
                            for o in t.qps.borrow().iter() {
                                if o.qid.get().is_some_and(|n| n != 0) {
                                    o.closed.set(true);
                                }
                            }
                            self.reg_write32(REG_CC, val);
                            let _ = self.poll_csts(false, |s| s & CSTS_RDY == 0).await;
                            t.resets.set(self.regs.resets());
                        } else if val & CC_EN != 0 && !self.regs.operational() {
                            let (asq, acq) = t.admin_mem.get().unwrap_or((0, 0));
                            self.reg_write32(REG_AQA, (ADMIN_QUEUE_DEPTH as u32 - 1) | ((ADMIN_QUEUE_DEPTH as u32 - 1) << 16));
                            self.reg_write64(REG_ASQ, asq);
                            self.reg_write64(REG_ACQ, acq);
                            self.reg_write32(REG_CC, val);
                            let _ = self.poll_csts(false, |s| s & CSTS_RDY != 0).await;
                        }
                        reply(self, NvmeStatus::SUCCESS, 0, 0);
                    }
                    REG_NSSR if val == NSSR_MAGIC => {
                        for o in t.qps.borrow().iter() {
                            o.closed.set(true);
                        }
                        reply(self, NvmeStatus::SUCCESS, 0, 0);
                        *t.assoc.borrow_mut() = None;
                        let _ = self.ctrl_subsystem_reset().await;
                    }
                    _ => reply(self, NvmeStatus::INVALID_FIELD, 0, 0),
                }
            }
            FC_DISCONNECT => {
                let n = q.qid.get();
                reply(self, NvmeStatus::SUCCESS, 0, 0);
                q.closed.set(true);
                match n {
                    Some(0) => self.rdma_end_association().await,
                    Some(n) => {
                        let _ = self.delete_io_queue_pair(n).await;
                    }
                    None => {}
                }
            }
            _ => reply(self, NvmeStatus::INVALID_OPCODE, 0, 0),
        }
    }
}

// ---- initiator side: CM request / capsule builders and a command helper (used by tests and by hosts built on the crate) ----

#[cfg(feature = "host")]
/// CM request private data.
#[must_use]
pub fn rdma_cm_request(recfmt: u16, qid: u16, hrqsize: u16, hsqsize: u16, cntlid: u16) -> Vec<u8> {
    let mut b = vec![0u8; CM_REQ_LEN];
    b[0..2].copy_from_slice(&recfmt.to_le_bytes());
    b[2..4].copy_from_slice(&qid.to_le_bytes());
    b[4..6].copy_from_slice(&hrqsize.to_le_bytes());
    b[6..8].copy_from_slice(&hsqsize.to_le_bytes());
    b[8..10].copy_from_slice(&cntlid.to_le_bytes());
    b
}

#[cfg(feature = "host")]
/// A command capsule: the SQE followed by the in-capsule data.
#[must_use]
pub fn rdma_capsule(sqe: &[u8; 64], incap: &[u8]) -> Vec<u8> {
    let mut v = sqe.to_vec();
    v.extend_from_slice(incap);
    v
}

#[cfg(feature = "host")]
/// SGL1 = keyed data block over `len` bytes at offset `off` of `mr` (`invalidate`: subtype 0Fh).
pub fn sqe_set_keyed(s: &mut [u8; 64], mr: &RdmaMr, off: u32, len: u32, invalidate: bool) {
    s[1] |= 0x40; // PSDT = SGL
    s[24..32].copy_from_slice(&(mr.addr + u64::from(off)).to_le_bytes());
    s[32..35].copy_from_slice(&len.to_le_bytes()[..3]);
    s[35..39].copy_from_slice(&mr.rkey.to_le_bytes());
    s[39] = if invalidate { SGL_ID_KEYED_INVALIDATE } else { SGL_ID_KEYED };
}

#[cfg(feature = "host")]
/// An admin command whose data is the keyed region `mr` (`len` bytes).
#[allow(clippy::too_many_arguments)] // the arguments are the fields of the wire format / command
#[must_use]
pub fn sqe_admin_keyed(opcode: u8, cid: u16, nsid: u32, cdw10: u32, cdw11: u32, mr: &RdmaMr, len: u32, invalidate: bool) -> [u8; 64] {
    let mut s = sqe_admin(opcode, cid, nsid, cdw10, cdw11, 0, true);
    sqe_set_keyed(&mut s, mr, 0, len, invalidate);
    s
}

#[cfg(feature = "host")]
/// An NVM command whose data is the keyed region `mr` (`len` bytes).
#[allow(clippy::too_many_arguments)] // the arguments are the fields of the wire format / command
#[must_use]
pub fn sqe_nvm_keyed(opcode: u8, cid: u16, nsid: u32, slba: u64, nlb0: u16, mr: &RdmaMr, len: u32, invalidate: bool) -> [u8; 64] {
    let mut s = sqe_nvm(opcode, cid, nsid, slba, nlb0, 0, true);
    sqe_set_keyed(&mut s, mr, 0, len, invalidate);
    s
}

#[cfg(feature = "host")]
impl Ssd {
    /// Initiator helper: SEND the capsule and return the response for its command id.
    pub async fn rdma_exec(&self, qp: u16, sqe: &[u8; 64], incap: &[u8]) -> Result<RdmaResp, RdmaError> {
        self.rdma_send(qp, &rdma_capsule(sqe, incap)).await?;
        let cid = le16(sqe, 2);
        for _ in 0..16 {
            match self.rdma_poll(qp).await? {
                Some(r) if r.cid == cid => return Ok(r),
                Some(_) => {}
                None => break,
            }
        }
        Err(RdmaError::NoResponse)
    }

    /// Initiator helper: CM connect plus Fabrics Connect for `qid` (admin when 0); returns the queue pair id.
    pub async fn rdma_open(&self, qid: u16, sqsize: u16, kato: u32, hostnqn: &str) -> Result<u16, RdmaError> {
        let (qp, _crq) = self.rdma_cm_connect(&rdma_cm_request(0, qid, sqsize + 1, sqsize + 1, 0))?;
        let d = connect_data([7; 16], if qid == 0 { 0xFFFF } else { 0 }, SUBNQN, hostnqn);
        let r = self.rdma_exec(qp, &sqe_connect(0, qid, sqsize, kato), &d).await?;
        if r.status != 0 {
            return Err(RdmaError::Rejected(r.status));
        }
        Ok(qp)
    }
}
