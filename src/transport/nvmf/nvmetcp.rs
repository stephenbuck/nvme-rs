//! NVMe/TCP transport (feature `tcp`).
//!
//! The "socket" is a byte stream per connection: the host side pushes bytes with [`Ssd::tcp_send`] and takes
//! the controller's bytes with [`Ssd::tcp_recv`].  Everything above the socket is modelled: PDU framing,
//! header / data digests (CRC32C), the Initialize Connection handshake, Fabrics Connect / Property Get /
//! Property Set / Disconnect, command capsules (in-capsule data, R2T + H2CData for host to controller data,
//! C2HData for controller to host data), and termination requests.  Layouts, field offsets and status codes are
//! from memory of the TCP transport binding and the Fabrics spec and are unverified.
//!
//! **Mapping.**  A connection becomes the admin queue (qid 0) or an I/O queue (qid 1..) by its Fabrics Connect.
//! Admin commands run through the normal admin path; I/O commands go through the normal submission queue `qid`
//! (the Connect creates the queue pair).  Data goes through a 64 KiB bounce buffer in host memory per
//! connection, so the data pointer in the SQE (an SGL Data Block with subtype "offset" = in capsule, or the
//! Transport Data Block, type 5 subtype Ah) is only used for its length and kind.
//!
//! **Simplifications.**  The admin Connect also enables the controller (the host's Property Set CC.EN = 1
//! afterwards is accepted and changes nothing); Property Set CC.EN = 0 resets the controller and drops every I/O
//! connection.  Commands are processed in arrival order and a connection handles one at a time apart from
//! writes waiting for H2CData.  The SUCCESS flag on C2HData is never used.  No PDU padding (CPDA / HPDA = 0).
//! In-band authentication (DH-HMAC-CHAP, NULL group: `auth.rs`) and discovery (`discovery.rs`) are supported; TLS and fused commands are not.

use crate::wire::{CqeWire, SqeWire, TcpCh};
use zerocopy::{FromBytes, IntoBytes};
use alloc::rc::Rc;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::crypto::auth::{FC_AUTH_RECEIVE, FC_AUTH_SEND};
use crate::config::*;
use crate::util::crc::crc32c;
use crate::nvme::*;
use crate::regs::*;
use crate::system::Ssd;

pub use crate::fabrics::*;


pub const PDU_ICREQ: u8 = 0;
pub const PDU_ICRESP: u8 = 1;
pub const PDU_H2C_TERM: u8 = 2;
pub const PDU_C2H_TERM: u8 = 3;
pub const PDU_CMD: u8 = 4;
pub const PDU_RESP: u8 = 5;
pub const PDU_H2C_DATA: u8 = 6;
pub const PDU_C2H_DATA: u8 = 7;
pub const PDU_R2T: u8 = 9;

pub const FLAG_HDGST: u8 = 1;
pub const FLAG_DDGST: u8 = 2;
pub const FLAG_LAST: u8 = 4;

/// Fatal error status codes of a termination request.
pub const FES_INVALID_HEADER: u16 = 1;
pub const FES_SEQUENCE: u16 = 2;
pub const FES_HDGST: u16 = 3;
pub const FES_DATA_RANGE: u16 = 4;
pub const FES_R2T_LIMIT: u16 = 5;
pub const FES_UNSUPPORTED: u16 = 6;

pub const MAX_H2C_DATA: usize = 16384;
pub const C2H_CHUNK: usize = 8192;


/// Which NVMe/TCP digests a connection uses: the CRC32C after each PDU header (HDGST) and after its data (DDGST).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Digests {
    /// Header digest.
    pub header: bool,
    /// Data digest.
    pub data: bool,
}

impl Digests {
    /// No digests.
    pub const NONE: Self = Self { header: false, data: false };
    /// Header digest only.
    pub const HEADER: Self = Self { header: true, data: false };
    /// Data digest only.
    pub const DATA: Self = Self { header: false, data: true };
    /// Both digests.
    pub const BOTH: Self = Self { header: true, data: true };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum TcpError {
    NoSuchConn,
    Closed,
    /// The controller sent a termination request (FES).
    Terminated(u16),
    /// `tcp_exec` got neither a response nor an error.
    NoResponse,
    Protocol,
}

impl core::fmt::Display for TcpError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            TcpError::NoSuchConn => f.write_str("no such NVMe/TCP connection"),
            TcpError::Closed => f.write_str("NVMe/TCP connection closed"),
            TcpError::Terminated(fes) => write!(f, "NVMe/TCP connection terminated by the controller (FES {fes:#x})"),
            TcpError::NoResponse => f.write_str("no response PDU"),
            TcpError::Protocol => f.write_str("NVMe/TCP protocol error"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for TcpError {}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TcpStats {
    pub pdus_in: u64,
    pub pdus_out: u64,
    pub bytes_in: u64,
    pub bytes_out: u64,
    pub commands: u64,
    pub r2ts: u64,
    pub term_reqs: u64,
    pub digest_errors: u64,
    pub connects: u64,
    /// Connections that completed authentication / that failed it.
    pub auth_ok: u64,
    pub auth_fail: u64,
}

/// Target-side policy for new NVMe/TCP connections (existing ones are not affected).  The default accepts everything, as before.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FabricsConfig {
    /// Any host NQN may connect; when false only `hosts` may (the discovery controller stays open).
    pub allow_any: bool,
    pub hosts: Vec<alloc::string::String>,
    /// Refuse an Initialize Connection that does not ask for header / data digests.
    pub require_hdgst: bool,
    pub require_ddgst: bool,
    /// Host NQN and DH-HMAC-CHAP secret: a listed host has to authenticate each connection.
    pub auth_secrets: Vec<(alloc::string::String, Vec<u8>)>,
    /// The controller's own secret: when set, hosts that ask for it are authenticated back (bidirectional).
    pub ctrl_secret: Option<Vec<u8>>,
    /// Every host has to authenticate; a host without a secret is refused.
    pub require_auth: bool,
}

impl Default for FabricsConfig {
    fn default() -> Self {
        FabricsConfig { allow_any: true, hosts: Vec::new(), require_hdgst: false, require_ddgst: false, auth_secrets: Vec::new(), ctrl_secret: None, require_auth: false }
    }
}

/// One entry of the connection table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TcpConnInfo {
    pub id: u16,
    /// Queue the Connect bound it to (`None` before Connect).
    pub qid: Option<u16>,
    /// Initialize Connection is done.
    pub ready: bool,
    pub closed: bool,
    /// A connection to the discovery controller.
    pub discovery: bool,
    pub hdgst: bool,
    pub ddgst: bool,
    /// Commands waiting for host data.
    pub pending: usize,
}

struct Pending {
    cid: u16,
    sqe: [u8; 64],
    ttag: u16,
    want: usize,
    buf: Vec<u8>,
    data_err: bool,
}

pub(crate) struct TcpConn {
    qid: Cell<Option<u16>>,
    ready: Cell<bool>,
    closed: Cell<bool>,
    /// The host has let go of the id (`tcp_close`): once closed too, the slot can carry a new connection.
    released: Cell<bool>,
    hdgst: Cell<bool>,
    ddgst: Cell<bool>,
    /// The host's MAXR2T (ICReq, 0's based): R2Ts outstanding *per command*.  The controller sends one R2T per command for all its
    /// data, so any value is met; kept for the shell.
    maxr2t: Cell<u32>,
    rx: RefCell<Vec<u8>>,
    tx: RefCell<Vec<u8>>,
    pending: RefCell<Vec<Pending>>,
    next_ttag: Cell<u16>,
    sqhd: Cell<u16>,
    bounce: Cell<u64>,
    aer: RefCell<Vec<(u16, AdminTicket)>>,
    /// A connection to the discovery controller (see `discovery.rs`) and its CC.
    disc: Cell<bool>,
    disc_cc: Cell<u32>,
    /// Authentication state of a connection that has to authenticate (`None`: not required).
    auth: RefCell<Option<crate::crypto::auth::AuthSt>>,
}

struct Assoc {
    hostnqn: Vec<u8>,
    hostid: [u8; 16],
}

pub struct TcpState {
    conns: RefCell<Vec<Rc<TcpConn>>>,
    assoc: RefCell<Option<Assoc>>,
    resets: Cell<u32>,
    admin_mem: Cell<Option<(u64, u64)>>,
    stats: Cell<TcpStats>,
    /// Address and service id the discovery log reports.
    listen: RefCell<Option<crate::discovery::Listen>>,
    /// Counters of the socket bridge (accepted, bytes in, bytes out, closed), reported by it for the shell.
    net: Cell<[u64; 4]>,
    cfg: RefCell<FabricsConfig>,
    auth_ctr: Cell<u64>,
    /// Raised when the controller has output no host PDU asked for in the same call (an admin completion such as an AER, a
    /// termination request): a socket bridge waits on it besides its sockets ([`Ssd::tcp_output`]).
    out: embassy_sync::signal::Signal<crate::fw::Rm, ()>,
}

impl core::fmt::Debug for TcpState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TcpState").finish_non_exhaustive()
    }
}

impl TcpState {
    #[must_use]
    pub fn new() -> Self {
        TcpState { conns: RefCell::new(Vec::new()), assoc: RefCell::new(None), resets: Cell::new(0), admin_mem: Cell::new(None), stats: Cell::new(TcpStats::default()), listen: RefCell::new(None), net: Cell::new([0; 4]), cfg: RefCell::new(FabricsConfig::default()), auth_ctr: Cell::new(0), out: embassy_sync::signal::Signal::new() }
    }
    fn bump(&self, f: impl FnOnce(&mut TcpStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }
    pub(crate) fn reset(&self) {
        for c in self.conns.borrow().iter() {
            c.closed.set(true);
        }
        *self.assoc.borrow_mut() = None;
    }
}

impl Default for TcpState {
    fn default() -> Self {
        Self::new()
    }
}

impl super::Released for TcpConn {
    fn released(&self) -> bool {
        self.released.get() // set together with `closed`, with no await between
    }
}

/// A PDU: header (with optional digest), padding-free data (with optional digest).
fn build_pdu(ty: u8, flags: u8, hlen: usize, hdr_fields: &[(usize, &[u8])], data: &[u8], hd: bool, dd: bool) -> Vec<u8> {
    let mut h = vec![0u8; hlen];
    for (o, v) in hdr_fields {
        h[*o..*o + v.len()].copy_from_slice(v);
    }
    let pdo = if data.is_empty() { 0 } else { hlen + if hd { 4 } else { 0 } };
    let plen = hlen + if hd { 4 } else { 0 } + data.len() + if dd && !data.is_empty() { 4 } else { 0 };
    let mut fl = flags;
    if hd {
        fl |= FLAG_HDGST;
    }
    if dd && !data.is_empty() {
        fl |= FLAG_DDGST;
    }
    let ch = TcpCh { pdu_type: ty, flags: fl, hlen: hlen as u8, pdo: pdo as u8, plen: (plen as u32).into() };
    let _ = ch.write_to_prefix(&mut h[..]);
    let mut out = h;
    if hd {
        let c = crc32c(&out);
        out.extend_from_slice(&c.to_le_bytes());
    }
    out.extend_from_slice(data);
    if dd && !data.is_empty() {
        out.extend_from_slice(&crc32c(data).to_le_bytes());
    }
    out
}

impl Ssd {
    // ---- host (socket) API ------------------------------------------------------------------------------

    /// A new TCP connection to the controller; returns its id, or `None` when every slot is in use (refuse the connection).
    #[must_use = "a refused connection must be closed by the caller"]
    pub fn tcp_accept(&self) -> Option<u16> {
        super::put_conn(&mut self.nvme.tcp.conns.borrow_mut(), Rc::new(Self::new_tcp_conn()))
    }

    /// The connection handed over to another controller is gone from this one (the fabrics port moves a connection once its Connect
    /// says which controller it is for, after the other controller adopted it): the slot becomes a closed, free placeholder.
    pub(crate) fn tcp_release_slot(&self, id: u16) {
        if let Some(slot) = self.nvme.tcp.conns.borrow_mut().get_mut(id as usize) {
            let dead = Rc::new(Self::new_tcp_conn());
            dead.closed.set(true);
            dead.released.set(true);
            *slot = dead;
        }
    }

    /// Take over a connection from another controller; `None` when every slot is in use.
    pub(crate) fn tcp_adopt_conn(&self, c: Rc<TcpConn>) -> Option<u16> {
        super::put_conn(&mut self.nvme.tcp.conns.borrow_mut(), c)
    }

    /// Answer the Connect capsule PDU `pdu` that arrived on `id` with `st` without processing it.
    pub(crate) fn tcp_reject_connect(&self, id: u16, pdu: &[u8], st: NvmeStatus) {
        if let (Ok(c), true) = (self.tcp_conn(id), pdu.len() >= 72) {
            self.tcp_respond(&c, le16(pdu, 8 + 2), st, 0, 0);
        }
    }

    fn new_tcp_conn() -> TcpConn {
        TcpConn {
            qid: Cell::new(None),
            ready: Cell::new(false),
            closed: Cell::new(false),
            released: Cell::new(false),
            hdgst: Cell::new(false),
            ddgst: Cell::new(false),
            maxr2t: Cell::new(0),
            rx: RefCell::new(Vec::new()),
            tx: RefCell::new(Vec::new()),
            pending: RefCell::new(Vec::new()),
            next_ttag: Cell::new(1),
            sqhd: Cell::new(0),
            bounce: Cell::new(0),
            aer: RefCell::new(Vec::new()),
            disc: Cell::new(false),
            disc_cc: Cell::new(0),
            auth: RefCell::new(None),
        }
    }

    /// Does a TCP association own the controller?
    #[cfg_attr(not(feature = "rdma"), allow(dead_code))]
    pub(crate) fn tcp_has_assoc(&self) -> bool {
        self.nvme.tcp.assoc.borrow().is_some()
    }

    pub(crate) fn tcp_conn(&self, id: u16) -> Result<Rc<TcpConn>, TcpError> {
        self.nvme.tcp.conns.borrow().get(id as usize).cloned().ok_or(TcpError::NoSuchConn)
    }

    /// Push bytes into the connection; every complete PDU is processed (and answered) before this returns.
    pub async fn tcp_send(&self, id: u16, bytes: &[u8]) -> Result<(), TcpError> {
        let c = self.tcp_conn(id)?;
        if c.closed.get() {
            return Err(TcpError::Closed);
        }
        self.nvme.tcp.bump(|s| s.bytes_in += bytes.len() as u64);
        c.rx.borrow_mut().extend_from_slice(bytes);
        loop {
            if c.closed.get() {
                break;
            }
            self.tcp_check_reset();
            let pdu = {
                let mut rx = c.rx.borrow_mut();
                if rx.len() < 8 {
                    break;
                }
                let plen = le32(&rx, 4) as usize;
                // the largest PDU a host may send: a command capsule with in-capsule data, or H2CData of the MAXH2CDATA the ICResp
                // advertised (headers, padding and digests fit in the margin)
                if !(8..=8 + 128 + 64 + MAX_INCAPSULE.max(MAX_H2C_DATA) + 16).contains(&plen) {
                    drop(rx);
                    let hdr: Vec<u8> = c.rx.borrow()[..8].to_vec();
                    self.tcp_term(&c, FES_INVALID_HEADER, 4, &hdr);
                    break;
                }
                if rx.len() < plen {
                    break;
                }
                rx.drain(..plen).collect::<Vec<u8>>()
            };
            self.nvme.tcp.bump(|s| s.pdus_in += 1);
            self.tcp_pdu(&c, &pdu).await;
        }
        Ok(())
    }

    /// Take the controller's bytes for this connection (also delivers a parked Async Event Request that completed).
    pub async fn tcp_recv(&self, id: u16) -> Result<Vec<u8>, TcpError> {
        let c = self.tcp_conn(id)?;
        // parked AERs: only rebuilt when one of them completed (the bridge calls this on every pass)
        let any_done = c.aer.borrow().iter().any(|(_, t)| self.nvme.admin_cpl[t.0 as usize].signaled());
        let parked: Vec<(u16, AdminTicket)> = if any_done { c.aer.borrow_mut().drain(..).collect() } else { Vec::new() };
        for (cid, t) in parked {
            if self.nvme.admin_cpl[t.0 as usize].signaled() {
                let cqe = self.admin_wait(t).await;
                self.tcp_respond(&c, cid, cqe.status, cqe.dw0, 0);
            } else {
                c.aer.borrow_mut().push((cid, t));
            }
        }
        let out = core::mem::take(&mut *c.tx.borrow_mut());
        Ok(out)
    }

    /// The host closed the socket: an I/O connection deletes its queue pair, the admin connection ends the association.
    pub async fn tcp_close(&self, id: u16) -> Result<(), TcpError> {
        let c = self.tcp_conn(id)?;
        c.released.set(true); // the host will not use the id again (closed by the controller before, or now)
        if c.closed.get() {
            return Ok(());
        }
        c.closed.set(true);
        match c.qid.get() {
            Some(0) if c.disc.get() => {}
            Some(0) => self.tcp_end_association().await,
            Some(q) if self.nvme.tcp.assoc.borrow().is_some() => {
                let _ = self.delete_io_queue_pair(q).await;
            }
            _ => {}
        }
        Ok(())
    }

    pub fn tcp_is_closed(&self, id: u16) -> bool {
        self.tcp_conn(id).map_or(true, |c| c.closed.get())
    }

    /// Queue id the connection was bound to by Connect.
    pub fn tcp_conn_qid(&self, id: u16) -> Option<u16> {
        self.tcp_conn(id).ok().and_then(|c| c.qid.get())
    }

    pub fn tcp_stats(&self) -> TcpStats {
        self.nvme.tcp.stats.get()
    }

    /// Every connection the controller has seen (closed ones stay in the table), for the shell.
    pub fn tcp_conns(&self) -> Vec<TcpConnInfo> {
        self.nvme
            .tcp
            .conns
            .borrow()
            .iter()
            .enumerate()
            .map(|(i, c)| TcpConnInfo { id: i as u16, qid: c.qid.get(), ready: c.ready.get(), closed: c.closed.get(), discovery: c.disc.get(), hdgst: c.hdgst.get(), ddgst: c.ddgst.get(), pending: c.pending.borrow().len() })
            .collect()
    }

    /// The host of the open association (host NQN as text, host id), if there is one.
    pub fn tcp_host(&self) -> Option<(alloc::string::String, [u8; 16])> {
        self.nvme.tcp.assoc.borrow().as_ref().map(|a| (alloc::string::String::from_utf8_lossy(&a.hostnqn).into_owned(), a.hostid))
    }

    // ---- controller side --------------------------------------------------------------------------------

    /// A controller reset behind our back (CC.EN = 0 written elsewhere) kills the association.
    pub(crate) fn tcp_check_reset(&self) {
        let t = &self.nvme.tcp;
        if t.assoc.borrow().is_some() && self.regs.resets() != t.resets.get() {
            t.reset();
        }
    }

    async fn tcp_end_association(&self) {
        let t = &self.nvme.tcp;
        for c in t.conns.borrow().iter() {
            c.closed.set(true);
        }
        *t.assoc.borrow_mut() = None;
        let _ = self.ctrl_disable().await;
        t.resets.set(self.regs.resets());
    }

    fn tcp_out(&self, c: &TcpConn, pdu: Vec<u8>) {
        self.nvme.tcp.bump(|s| {
            s.pdus_out += 1;
            s.bytes_out += pdu.len() as u64;
        });
        c.tx.borrow_mut().extend_from_slice(&pdu);
        self.nvme.tcp.out.signal(());
    }

    /// The controller may have output to collect with [`tcp_recv`](Self::tcp_recv): ready after the next admin completion (an AER) or
    /// PDU the controller queues, counting from this call.  What a socket bridge waits on, with its sockets, when it is idle.
    pub fn tcp_output(&self) -> impl core::future::Future<Output = ()> + '_ {
        self.nvme.tcp.out.reset();
        self.nvme.tcp.out.wait()
    }

    /// An admin completion was posted: a parked AER may now complete (see [`tcp_output`](Self::tcp_output)).
    pub(crate) fn tcp_admin_posted(&self) {
        self.nvme.tcp.out.signal(());
    }

    /// Termination request, then the connection is dead.
    fn tcp_term(&self, c: &TcpConn, fes: u16, fei: u32, offending: &[u8]) {
        let mut f = vec![];
        f.extend_from_slice(&fes.to_le_bytes());
        let fei = fei.to_le_bytes();
        let off = &offending[..offending.len().min(128)];
        let pdu = build_pdu(PDU_C2H_TERM, 0, 24, &[(8, &f), (10, &fei)], off, false, false);
        // a term request carries its offending header as "data" but never a digest; pdo is the header length
        self.tcp_out(c, pdu);
        self.nvme.tcp.bump(|s| s.term_reqs += 1);
        c.closed.set(true);
    }

    async fn tcp_pdu(&self, c: &Rc<TcpConn>, pdu: &[u8]) {
        let Ok((ch, _)) = TcpCh::read_from_prefix(pdu) else { return self.tcp_term(c, FES_INVALID_HEADER, 0, pdu) };
        let (ty, flags, hlen, pdo, plen) = (ch.pdu_type, ch.flags, ch.hlen as usize, ch.pdo as usize, ch.plen.get() as usize);
        let hd = flags & FLAG_HDGST != 0;
        let dd = flags & FLAG_DDGST != 0;
        let bad = |s: &Self, fes: u16, fei: u32| s.tcp_term(c, fes, fei, &pdu[..pdu.len().min(hlen.max(8))]);
        let hdr_end = hlen + if hd { 4 } else { 0 };
        if hlen < 8 || pdu.len() < hdr_end {
            return bad(self, FES_INVALID_HEADER, 2); // the header (and its digest) must be inside the PDU before any field of it is read
        }
        if !c.ready.get() {
            if ty != PDU_ICREQ {
                return bad(self, FES_SEQUENCE, 0);
            }
            if plen != 128 || hlen != 128 || flags != 0 {
                return bad(self, FES_INVALID_HEADER, 2);
            }
            if le16(pdu, 8) != 0 {
                return bad(self, FES_UNSUPPORTED, 8);
            }
            if pdu[10] != 0 {
                return bad(self, FES_UNSUPPORTED, 10); // HPDA: padding is not supported
            }
            let dg = pdu[11];
            {
                let cfg = self.nvme.tcp.cfg.borrow();
                if cfg.require_hdgst && dg & 1 == 0 || cfg.require_ddgst && dg & 2 == 0 {
                    drop(cfg);
                    return bad(self, FES_UNSUPPORTED, 11); // the digest policy
                }
            }
            c.hdgst.set(dg & 1 != 0);
            c.ddgst.set(dg & 2 != 0);
            c.maxr2t.set(le32(pdu, 12));
            let resp = build_pdu(PDU_ICRESP, 0, 128, &[(8, &0u16.to_le_bytes()), (11, &[dg & 3]), (12, &(MAX_H2C_DATA as u32).to_le_bytes())], &[], false, false);
            self.tcp_out(c, resp);
            c.ready.set(true);
            return;
        }
        if ty == PDU_ICREQ {
            return bad(self, FES_SEQUENCE, 0);
        }
        // header digest
        if c.hdgst.get() != hd {
            return bad(self, FES_INVALID_HEADER, 1);
        }
        if hd && crc32c(&pdu[..hlen]) != le32(pdu, hlen) {
            // (the digest is inside the PDU: checked against `hdr_end` above)
            self.nvme.tcp.bump(|s| s.digest_errors += 1);
            return bad(self, FES_HDGST, 0);
        }
        if c.ddgst.get() != dd && pdu.len() > hdr_end {
            return bad(self, FES_INVALID_HEADER, 1);
        }
        // data part
        let (data, data_err): (&[u8], bool) = if pdu.len() > hdr_end {
            if pdo != hdr_end {
                return bad(self, FES_INVALID_HEADER, 3);
            }
            let end = pdu.len() - if dd { 4 } else { 0 };
            if end < pdo {
                return bad(self, FES_INVALID_HEADER, 4);
            }
            let d = &pdu[pdo..end];
            let err = dd && crc32c(d) != le32(pdu, end);
            if err {
                self.nvme.tcp.bump(|s| s.digest_errors += 1);
            }
            (d, err)
        } else {
            (&[], false)
        };
        match ty {
            PDU_CMD => {
                if hlen != 72 {
                    return bad(self, FES_INVALID_HEADER, 2);
                }
                let mut sqe = [0u8; 64];
                sqe.copy_from_slice(&pdu[8..72]);
                self.nvme.tcp.bump(|s| s.commands += 1);
                self.tcp_capsule(c, sqe, data.to_vec(), data_err).await;
            }
            PDU_H2C_DATA => {
                if hlen != 24 {
                    return bad(self, FES_INVALID_HEADER, 2);
                }
                let (cccid, ttag, datao, datal) = (le16(pdu, 8), le16(pdu, 10), le32(pdu, 12) as usize, le32(pdu, 16) as usize);
                // the pending table is borrowed only inside this block, never across the await below
                let finished = {
                let mut pend = c.pending.borrow_mut();
                let Some(ix) = pend.iter().position(|p| p.ttag == ttag && p.cid == cccid) else {
                    drop(pend);
                    return bad(self, FES_INVALID_HEADER, 10);
                };
                let p = &mut pend[ix];
                if datal != data.len() || datal > MAX_H2C_DATA || datao != p.buf.len() || datao + datal > p.want || datal == 0 {
                    drop(pend);
                    return bad(self, FES_DATA_RANGE, 12);
                }
                p.buf.extend_from_slice(data);
                p.data_err |= data_err;
                let done = p.buf.len() == p.want;
                if done != (flags & FLAG_LAST != 0) {
                    drop(pend);
                    return bad(self, FES_DATA_RANGE, 1);
                }
                if done { Some(pend.remove(ix)) } else { None }
                };
                if let Some(p) = finished {
                    self.tcp_run(c, p.sqe, p.buf, p.data_err).await;
                }
            }
            PDU_H2C_TERM => {
                c.closed.set(true);
                if c.qid.get() == Some(0) {
                    self.tcp_end_association().await;
                }
            }
            _ => bad(self, FES_SEQUENCE, 0),
        }
    }

    fn tcp_respond(&self, c: &TcpConn, cid: u16, st: NvmeStatus, dw0: u32, dw1: u32) {
        let qid = c.qid.get().unwrap_or(0);
        let sqhd = c.sqhd.get();
        c.sqhd.set(sqhd.wrapping_add(1));
        let cqe = CqeWire::new(dw0, dw1, sqhd, qid, cid, st.field());
        let pdu = build_pdu(PDU_RESP, 0, 24, &[(8, cqe.as_bytes())], &[], c.hdgst.get(), false);
        self.tcp_out(c, pdu);
    }

    /// A command capsule arrived: decide where its data comes from.
    async fn tcp_capsule(&self, c: &Rc<TcpConn>, sqe: [u8; 64], incap: Vec<u8>, data_err: bool) {
        let w = SqeWire::view(&sqe);
        let cid = w.cid.get();
        let opcode = w.opc;
        let fabrics = opcode == OP_FABRICS;
        if !fabrics && c.qid.get().is_none() {
            return self.tcp_respond(c, cid, NvmeStatus::COMMAND_SEQUENCE_ERROR, 0, 0);
        }
        if fabrics && matches!(sqe[4], FC_AUTH_SEND | FC_AUTH_RECEIVE) {
            // authentication traffic is always let through
        } else if c.auth.borrow().as_ref().is_some_and(|a| !a.authed) {
            return self.tcp_respond(c, cid, NvmeStatus::AUTH_REQUIRED, 0, 0);
        }
        let dlen = w.dptr.len.get() as usize;
        let sgl_id = w.dptr.id;
        let to_ctrl = if fabrics { sqe[4] & 3 == 1 || sqe[4] == FC_CONNECT || sqe[4] == FC_PROPERTY_SET && false } else { opcode & 3 & 1 != 0 };
        let has_data = dlen > 0 && (fabrics && matches!(sqe[4], FC_CONNECT | FC_AUTH_SEND) || !fabrics);
        if has_data {
            if sgl_id != 0x01 && sgl_id != 0x5A {
                return self.tcp_respond(c, cid, NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID, 0, 0);
            }
            let cap = if c.qid.get() == Some(0) || fabrics { ADMIN_BUF_SIZE.max(1024) } else { BOUNCE_SIZE };
            if dlen > cap {
                return self.tcp_respond(c, cid, NvmeStatus::SGL_DATA_LENGTH_INVALID, 0, 0);
            }
        }
        let host_to_ctrl = if fabrics { matches!(sqe[4], FC_CONNECT | FC_AUTH_SEND) } else { opcode & 1 != 0 } && has_data;
        let _ = to_ctrl;
        if sgl_id == 0x01 && has_data {
            if !host_to_ctrl || incap.len() != dlen || dlen > MAX_INCAPSULE {
                return self.tcp_respond(c, cid, NvmeStatus::SGL_DATA_LENGTH_INVALID, 0, 0);
            }
            return self.tcp_run(c, sqe, incap, data_err).await;
        }
        if !incap.is_empty() {
            return self.tcp_respond(c, cid, NvmeStatus::SGL_DATA_LENGTH_INVALID, 0, 0);
        }
        if host_to_ctrl {
            // transport data block: ask the host for it
            // MAXR2T limits R2Ts per command, not commands waiting for data: each gets its one R2T.  More of them waiting than any
            // queue holds is a host that overran its submission queue.
            if c.pending.borrow().len() >= QUEUE_DEPTH {
                return self.tcp_term(c, FES_R2T_LIMIT, 0, &sqe[..8]);
            }
            let ttag = c.next_ttag.get();
            c.next_ttag.set(ttag.wrapping_add(1).max(1));
            c.pending.borrow_mut().push(Pending { cid, sqe, ttag, want: dlen, buf: Vec::new(), data_err: false });
            self.nvme.tcp.bump(|s| s.r2ts += 1);
            let pdu = build_pdu(PDU_R2T, 0, 24, &[(8, &cid.to_le_bytes()), (10, &ttag.to_le_bytes()), (12, &0u32.to_le_bytes()), (16, &(dlen as u32).to_le_bytes())], &[], c.hdgst.get(), false);
            return self.tcp_out(c, pdu);
        }
        self.tcp_run(c, sqe, Vec::new(), data_err).await;
    }

    fn tcp_bounce(&self, c: &TcpConn) -> u64 {
        if c.bounce.get() == 0 {
            c.bounce.set(self.host_alloc(BOUNCE_SIZE));
        }
        c.bounce.get()
    }

    /// Execute a command whose host to controller data (if any) is complete, then answer.
    async fn tcp_run(&self, c: &Rc<TcpConn>, sqe: [u8; 64], data: Vec<u8>, data_err: bool) {
        let w = SqeWire::from_array(&sqe);
        let cid = w.cid.get();
        if data_err {
            return self.tcp_respond(c, cid, NvmeStatus::TRANSIENT_TRANSPORT_ERROR, 0, 0);
        }
        if sqe[0] == OP_FABRICS {
            return self.tcp_fabrics(c, &sqe, &data).await;
        }
        if c.disc.get() {
            return self.tcp_disc_admin(c, &sqe);
        }
        let dlen = w.dptr.len.get() as usize;
        let opcode = w.opc;
        let nsid = w.nsid.get();
        let cdw = |i: usize| w.cdw(i);
        let bounce = self.tcp_bounce(c);
        if !data.is_empty() {
            self.host_copy_in(bounce, &data);
        }
        let (st, result, out_len): (NvmeStatus, u64, usize) = if c.qid.get() == Some(0) {
            if opcode == OP_ASYNC_EVENT_REQUEST {
                match self.admin_submit(AdminCmd { opcode, ..Default::default() }) {
                    Ok(t) => {
                        c.aer.borrow_mut().push((cid, t));
                        return;
                    }
                    Err(_) => return self.tcp_respond(c, cid, NvmeStatus::INTERNAL_ERROR, 0, 0),
                }
            }
            if matches!(opcode, OP_DELETE_IOSQ | OP_CREATE_IOSQ | OP_DELETE_IOCQ | OP_CREATE_IOCQ) {
                // queues come from Connect / Disconnect on a fabric
                return self.tcp_respond(c, cid, NvmeStatus::INVALID_OPCODE, 0, 0);
            }
            let cmd = AdminCmd { opcode, nsid, prp1: if dlen > 0 { bounce } else { 0 }, prp2: 0, cdw10: cdw(10), cdw11: cdw(11), cdw12: cdw(12), cdw13: cdw(13), cdw14: cdw(14), cdw15: cdw(15), ..Default::default() };
            let r = self.admin(cmd).await;
            (r.status, u64::from(r.dw0), if opcode & 2 != 0 { dlen } else { 0 })
        } else {
            // the queue was checked when the capsule arrived, but a queued command can outlive a Disconnect
            let Some(qid) = c.qid.get() else { return self.tcp_respond(c, cid, NvmeStatus::COMMAND_SEQUENCE_ERROR, 0, 0) };
            self.fabric_io(qid, &sqe, bounce, dlen).await
        };
        if st.is_success() && out_len > 0 {
            let d = self.host_copy_out(bounce, out_len);
            let (hd, dd) = (c.hdgst.get(), c.ddgst.get());
            let mut off = 0;
            while off < d.len() {
                let n = (d.len() - off).min(C2H_CHUNK);
                let last = off + n == d.len();
                let pdu = build_pdu(PDU_C2H_DATA, if last { FLAG_LAST } else { 0 }, 24, &[(8, &cid.to_le_bytes()), (12, &(off as u32).to_le_bytes()), (16, &(n as u32).to_le_bytes())], &d[off..off + n], hd, dd);
                self.tcp_out(c, pdu);
                off += n;
            }
        }
        self.tcp_respond(c, cid, st, result as u32, (result >> 32) as u32);
    }

    /// Property Get / Set / Disconnect on a discovery connection: CC and CSTS are the connection's own, the rest reads the controller.
    async fn tcp_disc_fabrics(&self, c: &Rc<TcpConn>, sqe: &[u8; 64]) {
        let cid = le16(sqe, 2);
        let reply = |s: &Self, st: NvmeStatus, dw0: u32, dw1: u32| s.tcp_respond(c, cid, st, dw0, dw1);
        match sqe[4] {
            FC_PROPERTY_GET => {
                let (size8, ofst) = (sqe[40] & 7 == 1, le32(sqe, 48));
                match (ofst, size8) {
                    (REG_CC, false) => reply(self, NvmeStatus::SUCCESS, c.disc_cc.get(), 0),
                    (REG_CSTS, false) => reply(self, NvmeStatus::SUCCESS, c.disc_cc.get() & CC_EN, 0), // RDY follows EN at once
                    _ => {
                        let (st, v) = self.fabric_property_get(sqe);
                        reply(self, st, v as u32, (v >> 32) as u32);
                    }
                }
            }
            FC_PROPERTY_SET => {
                if sqe[40] & 7 == 0 && le32(sqe, 48) == REG_CC {
                    c.disc_cc.set(le64(sqe, 56) as u32);
                    reply(self, NvmeStatus::SUCCESS, 0, 0);
                } else {
                    reply(self, NvmeStatus::INVALID_FIELD, 0, 0);
                }
            }
            _ => {
                reply(self, NvmeStatus::SUCCESS, 0, 0);
                c.closed.set(true);
            }
        }
    }

    /// An admin command on a discovery connection.
    fn tcp_disc_admin(&self, c: &Rc<TcpConn>, sqe: &[u8; 64]) {
        let cid = le16(sqe, 2);
        let (opcode, dlen) = (sqe[0], le32(sqe, 32) as usize);
        let cdw = |i: usize| le32(sqe, i * 4);
        let data: Option<Vec<u8>> = match opcode {
            OP_IDENTIFY if cdw(10) & 0xFF == 1 => Some(crate::discovery::identify_discovery(self.reg_read32(REG_VS))),
            OP_IDENTIFY => Some(alloc::vec![0u8; 4096]), // no namespaces
            OP_GET_LOG_PAGE if cdw(10) & 0xFF == u32::from(crate::discovery::LID_DISCOVERY) => {
                let (addr, svc) = self.nvme.tcp.listen.borrow().clone().unwrap_or(("127.0.0.1".into(), "4420".into()));
                let log = crate::discovery::discovery_log(0, &addr, &svc, SUBNQN);
                let want = ((((cdw(11) & 0xFFFF) as usize) << 16 | (cdw(10) >> 16) as usize) + 1) * 4;
                let lpo = cdw(12) as usize;
                let n = want.min(if dlen > 0 { dlen } else { want });
                let mut out = alloc::vec![0u8; n];
                if let Some(src) = log.get(lpo..) {
                    let k = src.len().min(n);
                    out[..k].copy_from_slice(&src[..k]);
                }
                Some(out)
            }
            OP_KEEP_ALIVE | OP_SET_FEATURES | OP_GET_FEATURES => None,
            OP_ASYNC_EVENT_REQUEST => return, // stays outstanding
            _ => return self.tcp_respond(c, cid, NvmeStatus::INVALID_OPCODE, 0, 0),
        };
        if opcode == OP_GET_LOG_PAGE && cdw(10) & 0xFF != u32::from(crate::discovery::LID_DISCOVERY) {
            return self.tcp_respond(c, cid, NvmeStatus::INVALID_FIELD, 0, 0);
        }
        if let Some(d) = data {
            self.tcp_c2h(c, cid, &d);
        }
        self.tcp_respond(c, cid, NvmeStatus::SUCCESS, 0, 0);
    }

    /// Send `d` to the host as C2HData PDUs of one command.
    fn tcp_c2h(&self, c: &Rc<TcpConn>, cid: u16, d: &[u8]) {
        let (hd, dd) = (c.hdgst.get(), c.ddgst.get());
        let mut off = 0;
        while off < d.len() {
            let n = (d.len() - off).min(C2H_CHUNK);
            let last = off + n == d.len();
            let pdu = build_pdu(PDU_C2H_DATA, if last { FLAG_LAST } else { 0 }, 24, &[(8, &cid.to_le_bytes()), (12, &(off as u32).to_le_bytes()), (16, &(n as u32).to_le_bytes())], &d[off..off + n], hd, dd);
            self.tcp_out(c, pdu);
            off += n;
        }
    }

    /// The socket bridge reports its counters here (accepted, bytes in, bytes out, closed) so the shell can show them.
    pub fn tcp_set_net_stats(&self, s: [u64; 4]) {
        self.nvme.tcp.net.set(s);
    }

    /// The listener address `(address, service id)` and the bridge counters, once a bridge has set them.
    pub fn tcp_listener(&self) -> Option<(crate::discovery::Listen, [u64; 4])> {
        self.nvme.tcp.listen.borrow().clone().map(|l| (l, self.nvme.tcp.net.get()))
    }

    /// The connection policy.
    pub fn fabrics_config(&self) -> FabricsConfig {
        self.nvme.tcp.cfg.borrow().clone()
    }

    /// Replace the connection policy (it applies to connections made afterwards).
    pub fn set_fabrics_config(&self, cfg: FabricsConfig) {
        *self.nvme.tcp.cfg.borrow_mut() = cfg;
    }

    /// Tell the discovery log where the listener is (`addr`, service id as text).
    pub fn tcp_set_listen(&self, addr: &str, svcid: &str) {
        *self.nvme.tcp.listen.borrow_mut() = Some((addr.into(), svcid.into()));
    }

    /// Authentication Send / Receive on a connection that has to authenticate.
    async fn tcp_auth(&self, c: &Rc<TcpConn>, sqe: &[u8; 64], data: &[u8]) {
        use crate::crypto::auth;
        let cid = le16(sqe, 2);
        let t = &self.nvme.tcp;
        if c.auth.borrow().is_none() || c.qid.get().is_none() {
            return self.tcp_respond(c, cid, NvmeStatus::COMMAND_SEQUENCE_ERROR, 0, 0);
        }
        // spsp0 / spsp1 / secp at 41..44, tl / al at 44
        if sqe[43] != auth::AUTH_SECP {
            return self.tcp_respond(c, cid, NvmeStatus::INVALID_FIELD, 0, 0);
        }
        let tl = le32(sqe, 44) as usize;
        let (hostnqn, ok) = match t.assoc.borrow().as_ref() {
            Some(a) => (alloc::string::String::from_utf8_lossy(&a.hostnqn).into_owned(), true),
            None => (alloc::string::String::new(), false),
        };
        if !ok {
            return self.tcp_respond(c, cid, NvmeStatus::COMMAND_SEQUENCE_ERROR, 0, 0);
        }
        let (key, ckey) = {
            let cfg = t.cfg.borrow();
            let k = cfg.auth_secrets.iter().find(|(h, _)| *h == hostnqn).map(|(_, k)| k.clone()).unwrap_or_default();
            (k, cfg.ctrl_secret.clone())
        };
        if sqe[4] == FC_AUTH_SEND {
            if data.len() != tl {
                return self.tcp_respond(c, cid, NvmeStatus::SGL_DATA_LENGTH_INVALID, 0, 0);
            }
            let n = t.auth_ctr.get().wrapping_add(1);
            t.auth_ctr.set(n);
            // the challenge must be unpredictable: the protocol generator (OS entropy, or the board's TRNG)
            let mut rnd = [0u8; 32];
            self.rng.fill(&mut rnd);
            let done = c.auth.borrow_mut().as_mut().is_some_and(|a| {
                a.send(data, &hostnqn, SUBNQN, &key, ckey.as_deref(), n as u32, rnd);
                a.done()
            });
            if done {
                t.bump(|s| s.auth_ok += 1);
            }
            return self.tcp_respond(c, cid, NvmeStatus::SUCCESS, 0, 0);
        }
        // receive
        let msg = c.auth.borrow_mut().as_mut().and_then(|a| a.receive(tl, &hostnqn, SUBNQN, ckey.as_deref()));
        let Some(msg) = msg else {
            return self.tcp_respond(c, cid, NvmeStatus::SGL_DATA_LENGTH_INVALID, 0, 0);
        };
        let (failed, authed) = c.auth.borrow().as_ref().map_or((false, false), |a| (a.failed(), a.authed));
        let (hd, dd) = (c.hdgst.get(), c.ddgst.get());
        let mut off = 0;
        while off < msg.len() {
            let n = (msg.len() - off).min(C2H_CHUNK);
            let last = off + n == msg.len();
            let pdu = build_pdu(PDU_C2H_DATA, if last { FLAG_LAST } else { 0 }, 24, &[(8, &cid.to_le_bytes()), (12, &(off as u32).to_le_bytes()), (16, &(n as u32).to_le_bytes())], &msg[off..off + n], hd, dd);
            self.tcp_out(c, pdu);
            off += n;
        }
        self.tcp_respond(c, cid, NvmeStatus::SUCCESS, 0, 0);
        if failed {
            // a failed exchange ends the connection
            t.bump(|s| s.auth_fail += 1);
            let q = c.qid.get();
            c.closed.set(true);
            match q {
                Some(0) => self.tcp_end_association().await,
                Some(q) => {
                    let _ = self.delete_io_queue_pair(q).await;
                }
                None => {}
            }
        } else if authed && c.auth.borrow().as_ref().is_some_and(auth::AuthSt::done) {
            t.bump(|s| s.auth_ok += 1);
        }
    }

    async fn tcp_fabrics(&self, c: &Rc<TcpConn>, sqe: &[u8; 64], data: &[u8]) {
        let cid = le16(sqe, 2);
        let reply = |s: &Self, st: NvmeStatus, dw0: u32, dw1: u32| s.tcp_respond(c, cid, st, dw0, dw1);
        if c.disc.get() && matches!(sqe[4], FC_PROPERTY_GET | FC_PROPERTY_SET | FC_DISCONNECT) {
            return self.tcp_disc_fabrics(c, sqe).await;
        }
        match sqe[4] {
            FC_CONNECT => {
                if c.qid.get().is_some() {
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
                if subnqn == crate::discovery::DISCOVERY_NQN.as_bytes() {
                    // the discovery controller: an admin queue of its own, no association with the NVM controller
                    if qid != 0 || hostnqn.is_empty() || !(2..=ADMIN_QUEUE_DEPTH).contains(&sqsize) {
                        return reply(self, NvmeStatus::CONNECT_INVALID_PARAMETERS, 0, 0);
                    }
                    c.disc.set(true);
                    c.qid.set(Some(0));
                    self.nvme.tcp.bump(|s| s.connects += 1);
                    return reply(self, NvmeStatus::SUCCESS, 0, 0);
                }
                if subnqn != SUBNQN.as_bytes() || hostnqn.is_empty() {
                    return reply(self, NvmeStatus::CONNECT_INVALID_PARAMETERS, 0, 0);
                }
                let t = &self.nvme.tcp;
                // does this host have to authenticate?  A host without a secret cannot when authentication is required
                let (need_auth, no_secret) = {
                    let cfg = t.cfg.borrow();
                    let has = cfg.auth_secrets.iter().any(|(h, _)| h.as_bytes() == hostnqn);
                    (has || cfg.require_auth, cfg.require_auth && !has)
                };
                if no_secret {
                    return reply(self, NvmeStatus::CONNECT_INVALID_HOST, 0, 0);
                }
                if qid == 0 {
                    let allowed = {
                        let cfg = t.cfg.borrow();
                        cfg.allow_any || cfg.hosts.iter().any(|h| h.as_bytes() == hostnqn)
                    };
                    if !allowed {
                        return reply(self, NvmeStatus::CONNECT_INVALID_HOST, 0, 0);
                    }
                    if cntlid != 0xFFFF && cntlid != self.cntlid() || !(2..=ADMIN_QUEUE_DEPTH).contains(&sqsize) || t.assoc.borrow().is_some() {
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
                    // a fabrics host brings its own I/O queues: the default queue pair 1 would be in its way
                    let _ = self.delete_io_queue_pair(1).await;
                    *t.assoc.borrow_mut() = Some(Assoc { hostnqn: hostnqn.to_vec(), hostid });
                    t.resets.set(self.regs.resets());
                    let kato = le32(sqe, 48);
                    if kato != 0 {
                        self.nvme.ka.set_kato(kato);
                    }
                    c.qid.set(Some(0));
                } else {
                    let ok = {
                        let a = t.assoc.borrow();
                        match a.as_ref() {
                            None => return reply(self, NvmeStatus::COMMAND_SEQUENCE_ERROR, 0, 0),
                            Some(a) => a.hostnqn == hostnqn && a.hostid == hostid,
                        }
                    };
                    let taken = t.conns.borrow().iter().any(|o| !o.closed.get() && o.qid.get() == Some(qid));
                    if !ok || cntlid != self.cntlid() || qid as usize > MAX_IO_QUEUES || taken || !(2..=QUEUE_DEPTH).contains(&sqsize) {
                        return reply(self, NvmeStatus::CONNECT_INVALID_PARAMETERS, 0, 0);
                    }
                    if let Err(s) = self.create_io_queue_pair(qid, sqsize as u16).await {
                        return reply(self, if s == NvmeStatus::INVALID_FIELD { NvmeStatus::CONNECT_INVALID_PARAMETERS } else { s }, 0, 0);
                    }
                    // reservations tell hosts apart by the Host ID of the Connect that created the queue
                    #[cfg(feature = "rsv")]
                    self.rsv_bind_queue(qid, Some(u128::from_le_bytes(hostid)));
                    c.qid.set(Some(qid));
                }
                t.bump(|s| s.connects += 1);
                let mut dw0 = u32::from(self.cntlid());
                if need_auth {
                    *c.auth.borrow_mut() = Some(crate::crypto::auth::AuthSt::new());
                    dw0 |= 1 << 17; // NVME_CONNECT_AUTHREQ_ATR
                }
                reply(self, NvmeStatus::SUCCESS, dw0, 0);
            }
            FC_AUTH_SEND | FC_AUTH_RECEIVE => self.tcp_auth(c, sqe, data).await,
            FC_PROPERTY_GET | FC_PROPERTY_SET if c.qid.get() != Some(0) => reply(self, NvmeStatus::COMMAND_SEQUENCE_ERROR, 0, 0),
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
                            // a controller reset: I/O connections end with it
                            for o in self.nvme.tcp.conns.borrow().iter() {
                                if o.qid.get().is_some_and(|q| q != 0) {
                                    o.closed.set(true);
                                }
                            }
                            self.reg_write32(REG_CC, val);
                            let _ = self.poll_csts(false, |s| s & CSTS_RDY == 0).await;
                            self.nvme.tcp.resets.set(self.regs.resets());
                        } else if val & CC_EN != 0 && !self.regs.operational() {
                            let (asq, acq) = self.nvme.tcp.admin_mem.get().unwrap_or((0, 0));
                            self.reg_write32(REG_AQA, (ADMIN_QUEUE_DEPTH as u32 - 1) | ((ADMIN_QUEUE_DEPTH as u32 - 1) << 16));
                            self.reg_write64(REG_ASQ, asq);
                            self.reg_write64(REG_ACQ, acq);
                            self.reg_write32(REG_CC, val);
                            let _ = self.poll_csts(false, |s| s & CSTS_RDY != 0).await;
                        } else if val & CC_EN != 0 {
                            // already enabled: changing CC fields while enabled is ignored
                        }
                        reply(self, NvmeStatus::SUCCESS, 0, 0);
                    }
                    REG_NSSR if val == NSSR_MAGIC => {
                        for o in self.nvme.tcp.conns.borrow().iter() {
                            o.closed.set(true);
                        }
                        reply(self, NvmeStatus::SUCCESS, 0, 0);
                        *self.nvme.tcp.assoc.borrow_mut() = None;
                        let _ = self.ctrl_subsystem_reset().await;
                    }
                    _ => reply(self, NvmeStatus::INVALID_FIELD, 0, 0),
                }
            }
            FC_DISCONNECT => {
                let q = c.qid.get();
                reply(self, NvmeStatus::SUCCESS, 0, 0);
                c.closed.set(true);
                match q {
                    Some(0) => self.tcp_end_association().await,
                    Some(q) => {
                        let _ = self.delete_io_queue_pair(q).await;
                    }
                    None => {}
                }
            }
            _ => reply(self, NvmeStatus::INVALID_OPCODE, 0, 0),
        }
    }
}

// ---- initiator side: PDU and SQE builders and a command helper (used by tests and by hosts built on the crate) -----

#[cfg(feature = "host")]
/// A decoded PDU from the controller.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Pdu {
    IcResp { dgst: u8, maxh2cdata: u32 },
    Resp { dw0: u32, dw1: u32, sqhd: u16, sqid: u16, cid: u16, status: u16 },
    C2hData { cccid: u16, datao: u32, data: Vec<u8>, last: bool },
    R2t { cccid: u16, ttag: u16, r2to: u32, r2tl: u32 },
    Term { fes: u16, fei: u32 },
}

#[cfg(feature = "host")]
/// Split a byte stream from the controller into PDUs.  Returns `None` on a malformed stream or digest mismatch.
#[must_use]
pub fn parse_pdus(mut b: &[u8], dg: Digests) -> Option<Vec<Pdu>> {
    let (hd, dd) = (dg.header, dg.data);
    let mut out = Vec::new();
    while !b.is_empty() {
        if b.len() < 8 {
            return None;
        }
        let (ch, _) = TcpCh::read_from_prefix(b).ok()?;
        let (ty, flags, hlen, pdo, plen) = (ch.pdu_type, ch.flags, ch.hlen as usize, ch.pdo as usize, ch.plen.get() as usize);
        if plen > b.len() || plen < hlen {
            return None;
        }
        let p = &b[..plen];
        b = &b[plen..];
        let is_term = ty == PDU_C2H_TERM;
        let hde = hd && ty != PDU_ICRESP && !is_term;
        if hde && (flags & FLAG_HDGST == 0 || crc32c(&p[..hlen]) != le32(p, hlen)) {
            return None;
        }
        let data = if pdo != 0 && pdo < plen {
            let end = plen - if dd && flags & FLAG_DDGST != 0 { 4 } else { 0 };
            if flags & FLAG_DDGST != 0 && crc32c(&p[pdo..end]) != le32(p, end) {
                return None;
            }
            p[pdo..end].to_vec()
        } else if is_term && plen > hlen {
            p[hlen..].to_vec()
        } else {
            Vec::new()
        };
        out.push(match ty {
            PDU_ICRESP => Pdu::IcResp { dgst: p[11], maxh2cdata: le32(p, 12) },
            PDU_RESP => {
                let (q, _) = CqeWire::read_from_prefix(p.get(8..)?).ok()?;
                Pdu::Resp { dw0: q.dw0.get(), dw1: q.dw1.get(), sqhd: q.sqhd.get(), sqid: q.sqid.get(), cid: q.cid.get(), status: q.status.get() }
            }
            PDU_C2H_DATA => Pdu::C2hData { cccid: le16(p, 8), datao: le32(p, 12), data, last: flags & FLAG_LAST != 0 },
            PDU_R2T => Pdu::R2t { cccid: le16(p, 8), ttag: le16(p, 10), r2to: le32(p, 12), r2tl: le32(p, 16) },
            PDU_C2H_TERM => Pdu::Term { fes: le16(p, 8), fei: le32(p, 10) },
            _ => return None,
        });
    }
    Some(out)
}

#[cfg(feature = "host")]
/// ICReq PDU.
#[must_use]
pub fn ic_req(dg: Digests, maxr2t: u32) -> Vec<u8> {
    build_pdu(PDU_ICREQ, 0, 128, &[(8, &0u16.to_le_bytes()), (11, &[u8::from(dg.header) | u8::from(dg.data) << 1]), (12, &maxr2t.to_le_bytes())], &[], false, false)
}

#[cfg(feature = "host")]
/// Command capsule PDU with optional in-capsule data.
#[must_use]
pub fn capsule(sqe: &[u8; 64], data: &[u8], dg: Digests) -> Vec<u8> {
    build_pdu(PDU_CMD, 0, 72, &[(8, sqe)], data, dg.header, dg.data)
}

/// Read one PDU from a host-side socket: the 8-byte common header, then the rest of its PLEN (at most 16 MiB).
///
/// # Errors
/// The socket's error, or `InvalidData` for a PLEN under 8 or over 16 MiB.
#[cfg(all(feature = "host", feature = "std"))]
pub fn read_pdu(s: &mut impl std::io::Read) -> std::io::Result<Vec<u8>> {
    let mut h = [0u8; 8];
    s.read_exact(&mut h)?;
    let plen = crate::util::bytes::get_u32(&h, 4) as usize;
    if !(8..=1 << 24).contains(&plen) {
        return Err(std::io::Error::new(std::io::ErrorKind::InvalidData, std::format!("PDU length {plen}")));
    }
    let mut v = h.to_vec();
    v.resize(plen, 0);
    s.read_exact(&mut v[8..])?;
    Ok(v)
}

#[cfg(feature = "host")]
/// H2CData PDU.
#[allow(clippy::too_many_arguments)] // one argument per field of the H2CData PDU it builds
#[must_use]
pub fn h2c_data(cccid: u16, ttag: u16, datao: u32, data: &[u8], last: bool, dg: Digests) -> Vec<u8> {
    build_pdu(PDU_H2C_DATA, if last { FLAG_LAST } else { 0 }, 24, &[(8, &cccid.to_le_bytes()), (10, &ttag.to_le_bytes()), (12, &datao.to_le_bytes()), (16, &(data.len() as u32).to_le_bytes())], data, dg.header, dg.data)
}



#[cfg(feature = "host")]
/// What `tcp_exec` got back.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TcpReply {
    pub status: u16,
    pub dw0: u32,
    pub dw1: u32,
    pub sqid: u16,
    pub data: Vec<u8>,
    pub r2ts: u32,
}

#[cfg(feature = "host")]
impl Ssd {
    /// Initiator helper: complete the Initialize Connection handshake on `conn`.
    pub async fn tcp_init(&self, conn: u16, dg: Digests, maxr2t: u32) -> Result<(), TcpError> {
        self.tcp_send(conn, &ic_req(dg, maxr2t)).await?;
        let r = self.tcp_recv(conn).await?;
        match parse_pdus(&r, Digests::NONE).as_deref() {
            Some([Pdu::IcResp { .. }]) => Ok(()),
            Some([Pdu::Term { fes, .. }]) => Err(TcpError::Terminated(*fes)),
            _ => Err(TcpError::Protocol),
        }
    }

    /// Initiator helper: send a command (its data in the capsule or through R2T / H2CData, chosen by the SGL in the
    /// SQE), collect C2HData, and return the response.  `hd` / `dd` must match what `tcp_init` negotiated.
    pub async fn tcp_exec(&self, conn: u16, sqe: &[u8; 64], data_out: &[u8], dg: Digests) -> Result<TcpReply, TcpError> {
        let in_cap = sqe[39] == 0x01;
        let cap = if in_cap { data_out } else { &[][..] };
        self.tcp_send(conn, &capsule(sqe, cap, dg)).await?;
        let mut reply = TcpReply { status: 0, dw0: 0, dw1: 0, sqid: 0, data: Vec::new(), r2ts: 0 };
        let cid = le16(sqe, 2);
        for _ in 0..4096 {
            let bytes = self.tcp_recv(conn).await?;
            let pdus = parse_pdus(&bytes, dg).ok_or(TcpError::Protocol)?;
            if pdus.is_empty() {
                return Err(TcpError::NoResponse);
            }
            for p in pdus {
                match p {
                    Pdu::R2t { cccid, ttag, r2to, r2tl } if cccid == cid => {
                        reply.r2ts += 1;
                        let (o, l) = (r2to as usize, r2tl as usize);
                        let mut off = 0;
                        while off < l {
                            let n = (l - off).min(4096);
                            self.tcp_send(conn, &h2c_data(cid, ttag, (o + off) as u32, &data_out[o + off..o + off + n], off + n == l, dg)).await?;
                            off += n;
                        }
                    }
                    Pdu::C2hData { cccid, datao, data, .. } if cccid == cid => {
                        let end = datao as usize + data.len();
                        if reply.data.len() < end {
                            reply.data.resize(end, 0);
                        }
                        reply.data[datao as usize..end].copy_from_slice(&data);
                    }
                    Pdu::Resp { dw0, dw1, sqid, cid: rc, status, .. } if rc == cid => {
                        reply.status = status;
                        reply.dw0 = dw0;
                        reply.dw1 = dw1;
                        reply.sqid = sqid;
                        return Ok(reply);
                    }
                    Pdu::Term { fes, .. } => return Err(TcpError::Terminated(fes)),
                    _ => return Err(TcpError::Protocol),
                }
            }
        }
        Err(TcpError::NoResponse)
    }

    /// Initiator helper: Connect on `conn` (admin when `qid` = 0), the data in the capsule.
    #[allow(clippy::too_many_arguments)] // the arguments are the fields of the wire format / command
    pub async fn tcp_connect(&self, conn: u16, qid: u16, sqsize: u16, kato: u32, hostnqn: &str, dg: Digests) -> Result<TcpReply, TcpError> {
        let d = connect_data([7; 16], if qid == 0 { 0xFFFF } else { 0 }, SUBNQN, hostnqn);
        self.tcp_exec(conn, &sqe_connect(0, qid, sqsize, kato), &d, dg).await
    }

    /// Initiator helper: DH-HMAC-CHAP (SHA-256, NULL group) on `conn` after its Connect asked for it.  `Ok(true)` when the
    /// controller accepted the host (and, with `ctrl_secret`, the controller proved itself too); `Ok(false)` when refused.
    pub async fn tcp_authenticate(&self, conn: u16, hostnqn: &str, secret: &[u8], ctrl_secret: Option<&[u8]>, dg: Digests) -> Result<bool, TcpError> {
        use crate::crypto::auth;
        use super::fabrics::{sqe_auth_recv, sqe_auth_send};
        let tid = 0x1234u16;
        let neg = auth::negotiate(tid);
        let r = self.tcp_exec(conn, &sqe_auth_send(0x7A01, neg.len() as u32, false), &neg, dg).await?;
        if r.status != 0 {
            return Ok(false);
        }
        let r = self.tcp_exec(conn, &sqe_auth_recv(0x7A02, 4096), &[], dg).await?;
        let Some((tid, seq, c1)) = auth::parse_challenge(&r.data) else {
            return Ok(false);
        };
        let rval = auth::response(true, secret, &c1, seq, tid, hostnqn, SUBNQN);
        let c2 = ctrl_secret.map(|_| (crate::crypto::sha256::sha256(&[&c1[..], &seq.to_le_bytes()[..]].concat()), 1u32));
        let rep = auth::reply(tid, &rval, c2);
        let r = self.tcp_exec(conn, &sqe_auth_send(0x7A03, rep.len() as u32, false), &rep, dg).await?;
        if r.status != 0 {
            return Ok(false);
        }
        let r = self.tcp_exec(conn, &sqe_auth_recv(0x7A04, 4096), &[], dg).await?;
        let Some(s1) = auth::parse_success1(&r.data) else {
            return Ok(false); // a Failure1 or garbage
        };
        if let (Some(ck), Some((c2, s2))) = (ctrl_secret, c2) {
            let want = auth::response(false, ck, &c2, s2, tid, hostnqn, SUBNQN);
            if s1 != Some(want) {
                return Ok(false);
            }
            let s2m = auth::success2(tid);
            let r = self.tcp_exec(conn, &sqe_auth_send(0x7A05, s2m.len() as u32, false), &s2m, dg).await?;
            return Ok(r.status == 0);
        }
        Ok(true)
    }
}
