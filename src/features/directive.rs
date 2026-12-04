//! Directive Send (admin 19h) and Directive Receive (1Ah): the Identify directive (feature `directives`) and the Streams
//! directive (feature `streams`; without it the Identify directive reports Streams unsupported and DTYPE 1 is Invalid Field).
//!
//! **Common fields**: `CDW10` NUMD (dwords, 0's based; as Linux's `nvme_bytes_to_numd`), `CDW11` DOPER (7:0), DTYPE
//! (15:8), DSPEC (31:16), `CDW12` operation specific.
//!
//! **Identify directive (DTYPE 00h)**, always enabled
//! * Receive DOPER 01h *Return Parameters*: 96 bytes, three 32-byte bitmaps (bit `n` = directive type `n`): supported
//!   (bits 0 and 1), enabled, persistent across controller level reset (none).
//! * Send DOPER 01h *Enable Directive*: `CDW12` ENDIR (bit 0), target DTYPE (15:8).  Only Streams (01h) can be switched.
//!   Enabled directives are cleared by a controller reset.
//!
//! **Streams directive (DTYPE 01h)**, per NVM namespace (`NSID` must be an attached one)
//! * Receive DOPER 01h *Return Parameters* (32 bytes): MSL u16 (maximum streams limit, [`MSL`]), NSSA u16 (streams
//!   allocated to all namespaces), NSSO u16 (streams open in all of them), 10 reserved, SWS u32 (stream write size in
//!   blocks, [`SWS`]), SGS u16 (granularity, 1), NSA u16 (allocated to this namespace), NSO u16 (open in it), reserved.
//! * Receive DOPER 02h *Get Status*: OPENSC u16 then one u16 id per open stream (a stream is open from its first write).
//! * Receive DOPER 03h *Allocate Resources*: `CDW12` NSR (requested streams); completion dword 0 = streams allocated,
//!   which is the request limited by what is left of MSL.  Fails with Command Sequence Error when the namespace already
//!   holds resources, Invalid Field for NSR = 0.
//! * Send DOPER 01h *Release Identifier* (DSPEC = stream id) closes one stream; DOPER 02h *Release Resources* frees all.
//! * A **Write** whose CDW12 DTYPE (bits 23:20) is 1 carries its stream id in CDW13 bits 31:16 (0 = no stream);
//!   ids 1..=NSA are valid and open the stream.  Any other DTYPE, a write with a stream while Streams is disabled, or an
//!   unallocated id is Invalid Field.  **Streams do not change data placement in this emulator**; they are tracked and
//!   counted (`stream_writes`).
//!
//! All layouts are this crate's reading of the specification, from memory, and unverified.

use alloc::vec::Vec;
#[cfg(feature = "streams")]
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::{Op, Sqe};
#[cfg(all(feature = "host", feature = "streams"))]
use crate::types::Status;

#[cfg(feature = "streams")]
/// (nsid, streams allocated, streams open, blocks written)
pub type DirNsRow = (u32, u16, u16, u64);

pub const OP_DIRECTIVE_SEND: u8 = 0x19;
pub const OP_DIRECTIVE_RECEIVE: u8 = 0x1A;
pub const DT_IDENTIFY: u8 = 0;
pub const DT_STREAMS: u8 = 1;
#[cfg(feature = "streams")]
/// Maximum streams the controller can allocate in total.
pub const MSL: u16 = 16;
#[cfg(feature = "streams")]
/// Stream write size, blocks.
pub const SWS: u32 = 8;

#[cfg(feature = "streams")]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct StreamsParams {
    pub msl: u16,
    pub nssa: u16,
    pub nsso: u16,
    pub sws: u32,
    pub sgs: u16,
    pub nsa: u16,
    pub nso: u16,
}

#[cfg(feature = "streams")]
/// Namespace ids a directive can address: every NSID up to the controller's NN.
const NS_SLOTS: usize = (crate::nvme::NS_DYN_FIRST + crate::nvme::NS_DYN_COUNT) as usize;

#[cfg(feature = "streams")]
/// Streams of one namespace.  Stream ids run 1..=[`MSL`]: `open` has bit `id` set for an open stream.
#[derive(Default, Clone, Copy)]
struct NsStreams {
    alloc: u16,
    open: u32,
}

#[cfg(feature = "streams")]
impl NsStreams {
    fn open_count(&self) -> u16 {
        self.open.count_ones() as u16
    }
    /// Open stream ids, ascending.
    fn open_ids(&self) -> impl Iterator<Item = u16> + '_ {
        (1..=MSL).filter(|&i| self.open >> i & 1 != 0)
    }
}

#[cfg(feature = "streams")]
/// Per-namespace stream state in a fixed table indexed by NSID (no heap).
struct NsTable([Option<NsStreams>; NS_SLOTS]);

#[cfg(feature = "streams")]
impl NsTable {
    fn get(&self, nsid: &u32) -> Option<&NsStreams> {
        self.0.get(*nsid as usize)?.as_ref()
    }
    fn get_mut(&mut self, nsid: &u32) -> Option<&mut NsStreams> {
        self.0.get_mut(*nsid as usize)?.as_mut()
    }
    fn insert(&mut self, nsid: u32, s: NsStreams) {
        if let Some(e) = self.0.get_mut(nsid as usize) {
            *e = Some(s);
        }
    }
    fn remove(&mut self, nsid: &u32) {
        if let Some(e) = self.0.get_mut(*nsid as usize) {
            *e = None;
        }
    }
    fn clear(&mut self) {
        self.0 = [None; NS_SLOTS];
    }
    fn values(&self) -> impl Iterator<Item = &NsStreams> {
        self.0.iter().flatten()
    }
}

/// What the subsystem keeps for streams: the resources of each namespace (a namespace has them whichever controller asked) and the write counts.
pub struct DirShared {
    #[cfg(feature = "streams")]
    ns: RefCell<NsTable>,
    /// Blocks written per (namespace, stream id 1..=MSL).
    #[cfg(feature = "streams")]
    writes: RefCell<[[u64; MSL as usize]; NS_SLOTS]>,
    /// Controllers that have the Streams directive enabled.
    #[cfg(feature = "streams")]
    on: Cell<u32>,
}

impl core::fmt::Debug for DirShared {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("DirShared").finish_non_exhaustive()
    }
}

impl DirShared {
    #[must_use]
    pub fn new() -> Self {
        DirShared {
            #[cfg(feature = "streams")]
            ns: RefCell::new(NsTable([None; NS_SLOTS])),
            #[cfg(feature = "streams")]
            writes: RefCell::new([[0; MSL as usize]; NS_SLOTS]),
            #[cfg(feature = "streams")]
            on: Cell::new(0),
        }
    }
}

impl Default for DirShared {
    fn default() -> Self {
        Self::new()
    }
}

/// Per controller: whether the Streams directive is enabled on it.  The resources are the subsystem's ([`DirShared`]).
#[derive(Debug)]
pub struct DirState {
    #[cfg(feature = "streams")]
    streams_on: Cell<bool>,
    #[cfg(feature = "streams")]
    shared: alloc::rc::Rc<DirShared>,
}

impl DirState {
    pub fn new(#[cfg_attr(not(feature = "streams"), allow(unused_variables))] shared: alloc::rc::Rc<DirShared>) -> Self {
        DirState {
            #[cfg(feature = "streams")]
            streams_on: Cell::new(false),
            #[cfg(feature = "streams")]
            shared,
        }
    }
    /// Is the Streams directive enabled on this controller?
    fn streams_on(&self) -> bool {
        #[cfg(feature = "streams")]
        return self.streams_on.get();
        #[cfg(not(feature = "streams"))]
        false
    }
    #[cfg(feature = "streams")]
    fn set_on(&self, en: bool) {
        if self.streams_on.replace(en) != en {
            self.shared.on.set(if en { self.shared.on.get() + 1 } else { self.shared.on.get() - 1 });
        }
        if !en && self.shared.on.get() == 0 {
            self.shared.ns.borrow_mut().clear(); // the last controller turned it off: the streams are released
        }
    }
    /// Controller reset: this controller's directives are off; streams are released when no controller has them on any more.
    pub(crate) fn reset(&self) {
        #[cfg(feature = "streams")]
        {
            self.set_on(false);
            if self.shared.on.get() == 0 {
                *self.shared.writes.borrow_mut() = [[0; MSL as usize]; NS_SLOTS];
            }
        }
    }
    pub(crate) fn forget_ns(&self, #[cfg_attr(not(feature = "streams"), allow(unused_variables))] nsid: u32) {
        #[cfg(feature = "streams")]
        {
            self.shared.ns.borrow_mut().remove(&nsid);
            if let Some(w) = self.shared.writes.borrow_mut().get_mut(nsid as usize) {
                *w = [0; MSL as usize];
            }
        }
    }
    #[cfg(feature = "streams")]
    fn total(&self) -> (u16, u16) {
        let m = self.shared.ns.borrow();
        (m.values().map(|s| s.alloc).sum(), m.values().map(NsStreams::open_count).sum())
    }
}

impl Ssd {
    #[cfg(feature = "streams")]
    fn dir_ns_ok(&self, nsid: u32) -> bool {
        nsid != NSID_ALL && self.ns_io(nsid).is_some_and(|e| e.on(self.cix))
    }

    /// Write with a stream: validate and count.  `Err` = Invalid Field.
    pub(crate) fn stream_check(&self, sqe: &Sqe) -> Result<(), ()> {
        let dtype = (sqe.cdw[12] >> 20) & 0xF;
        if sqe.op != Op::Write || dtype == 0 {
            return Ok(());
        }
        #[cfg(feature = "fdp")]
        if !self.fdp_dtype_ok(dtype) {
            return Err(());
        }
        #[cfg(feature = "fdp")]
        if dtype == crate::fdp::DT_PLACEMENT {
            return Ok(()); // placed by `fdp_place`
        }
        #[cfg(not(feature = "streams"))]
        return Err(());
        #[cfg(feature = "streams")]
        self.stream_count(sqe, dtype)
    }

    /// A write with DTYPE `dtype` (not 0, not FDP's): valid when it is Streams, enabled, with an allocated id; counted.
    #[cfg(feature = "streams")]
    fn stream_count(&self, sqe: &Sqe, dtype: u32) -> Result<(), ()> {
        let d = &self.nvme.dir;
        let sid = (sqe.cdw[13] >> 16) as u16;
        if dtype != u32::from(DT_STREAMS) || !d.streams_on.get() {
            return Err(());
        }
        if sid == 0 {
            return Ok(());
        }
        let mut m = d.shared.ns.borrow_mut();
        let Some(s) = m.get_mut(&sqe.nsid) else { return Err(()) };
        if sid > s.alloc {
            return Err(());
        }
        s.open |= 1 << sid; // (sid <= alloc <= MSL, checked above)
        if let Some(w) = d.shared.writes.borrow_mut().get_mut(sqe.nsid as usize) {
            w[sid as usize - 1] += u64::from(sqe.nblocks);
        }
        Ok(())
    }

    pub(crate) async fn admin_directive_send(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let (doper, dtype) = ((cmd.cdw11 & 0xFF) as u8, (cmd.cdw11 >> 8 & 0xFF) as u8);
        #[cfg(feature = "streams")]
        let (d, dspec) = (&self.nvme.dir, (cmd.cdw11 >> 16) as u16);
        match (dtype, doper) {
            // Enable Directive: Streams is the only one that can be switched (without it, nothing can)
            #[cfg(feature = "streams")]
            (DT_IDENTIFY, 1) => {
                let (en, target) = (cmd.cdw12 & 1 != 0, (cmd.cdw12 >> 8 & 0xFF) as u8);
                if target != DT_STREAMS {
                    return (NvmeStatus::INVALID_FIELD, 0);
                }
                d.set_on(en);
                (NvmeStatus::SUCCESS, 0)
            }
            #[cfg(feature = "streams")]
            (DT_STREAMS, 1 | 2) => {
                if !d.streams_on.get() || !self.dir_ns_ok(cmd.nsid) {
                    return (NvmeStatus::INVALID_FIELD, 0);
                }
                let mut m = d.shared.ns.borrow_mut();
                let Some(s) = m.get_mut(&cmd.nsid) else { return (NvmeStatus::INVALID_FIELD, 0) };
                if doper == 1 {
                    if dspec == 0 || dspec > MSL || s.open >> dspec & 1 == 0 {
                        return (NvmeStatus::INVALID_FIELD, 0); // not open
                    }
                    s.open &= !(1 << dspec);
                } else {
                    m.remove(&cmd.nsid);
                }
                (NvmeStatus::SUCCESS, 0)
            }
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    pub(crate) async fn admin_directive_receive(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let (doper, dtype) = ((cmd.cdw11 & 0xFF) as u8, (cmd.cdw11 >> 8 & 0xFF) as u8);
        let want = ((cmd.cdw10 as usize).saturating_add(1)).saturating_mul(4).min(ADMIN_BUF_SIZE);
        let d = &self.nvme.dir;
        // the returned structure is assembled in a PRP pool page (no heap)
        let page = self.admin_page_begin().await;
        let (n, dw0): (usize, u32) = match (dtype, doper) {
            (DT_IDENTIFY, 1) => {
                let en = d.streams_on();
                self.admin_page_with(&page, |w| {
                    w.skip(96);
                    w.raw()[0] = 1 | u8::from(cfg!(feature = "streams")) << 1;
                    w.raw()[32] = 1 | u8::from(en) << 1;
                });
                (96, 0)
            }
            #[cfg(feature = "streams")]
            (DT_STREAMS, 1..=3) => {
                if !d.streams_on.get() || !self.dir_ns_ok(cmd.nsid) {
                    return (NvmeStatus::INVALID_FIELD, 0);
                }
                match doper {
                    1 => {
                        let (nssa, nsso) = d.total();
                        let m = d.shared.ns.borrow();
                        let (nsa, nso) = m.get(&cmd.nsid).map_or((0, 0), |s| (s.alloc, s.open_count()));
                        self.admin_page_with(&page, |w| {
                            w.skip(32);
                            let b = w.raw();
                            b[0..2].copy_from_slice(&MSL.to_le_bytes());
                            b[2..4].copy_from_slice(&nssa.to_le_bytes());
                            b[4..6].copy_from_slice(&nsso.to_le_bytes());
                            b[16..20].copy_from_slice(&SWS.to_le_bytes());
                            b[20..22].copy_from_slice(&1u16.to_le_bytes());
                            b[22..24].copy_from_slice(&nsa.to_le_bytes());
                            b[24..26].copy_from_slice(&nso.to_le_bytes());
                        });
                        (32, 0)
                    }
                    2 => {
                        let m = d.shared.ns.borrow();
                        let n = self.admin_page_with(&page, |w| {
                            w.skip(2);
                            let mut k = 0u16;
                            if let Some(s) = m.get(&cmd.nsid) {
                                for id in s.open_ids() {
                                    w.u16(id);
                                    k += 1;
                                }
                            }
                            w.written()[0..2].copy_from_slice(&k.to_le_bytes());
                            w.len()
                        });
                        (n, 0)
                    }
                    _ => {
                        let nsr = (cmd.cdw12 & 0xFFFF) as u16;
                        if nsr == 0 {
                            return (NvmeStatus::INVALID_FIELD, 0);
                        }
                        if d.shared.ns.borrow().get(&cmd.nsid).is_some_and(|s| s.alloc != 0) {
                            return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0);
                        }
                        let (used, _) = d.total();
                        let got = nsr.min(MSL - used);
                        d.shared.ns.borrow_mut().insert(cmd.nsid, NsStreams { alloc: got, open: 0 });
                        return (NvmeStatus::SUCCESS, u32::from(got)); // no data
                    }
                }
            }
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        let n = n.min(want);
        match self.admin_page_send(&page, cmd.prp1, cmd.prp2, n).await {
            Ok(()) => (NvmeStatus::SUCCESS, dw0),
            Err(s) => (s, 0),
        }
    }

    // ---- host API ------------------------------------------------------------------------------

    async fn dir_recv(&self, nsid: u32, dtype: u8, doper: u8, cdw12: u32, len: usize) -> Result<(Vec<u8>, u32), NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, len.max(4), 0);
        let cmd = AdminCmd {
            opcode: OP_DIRECTIVE_RECEIVE,
            nsid,
            prp1: buf,
            cdw10: (len as u32 / 4).saturating_sub(1),
            cdw11: u32::from(doper) | u32::from(dtype) << 8,
            cdw12,
            ..Default::default()
        };
        let c = self.admin(cmd).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok((self.host_copy_out(buf, len), c.dw0))
    }

    #[cfg(feature = "streams")]
    async fn dir_send(&self, nsid: u32, dtype: u8, doper: u8, dspec: u16, cdw12: u32) -> NvmeStatus {
        let cmd = AdminCmd { opcode: OP_DIRECTIVE_SEND, nsid, cdw11: u32::from(doper) | u32::from(dtype) << 8 | u32::from(dspec) << 16, cdw12, ..Default::default() };
        self.admin(cmd).await.status
    }

    /// (directives supported, directives enabled) as bitmaps over directive types.
    pub async fn directives(&self) -> Result<(u32, u32), NvmeStatus> {
        let (d, _) = self.dir_recv(0, DT_IDENTIFY, 1, 0, 96).await?;
        Ok((u32::from(d[0]), u32::from(d[32])))
    }

    #[cfg(feature = "streams")]
    /// Enable or disable the Streams directive.
    pub async fn streams_enable(&self, on: bool) -> NvmeStatus {
        self.dir_send(0, DT_IDENTIFY, 1, 0, u32::from(on) | u32::from(DT_STREAMS) << 8).await
    }

    #[cfg(feature = "streams")]
    pub async fn streams_params(&self, nsid: u32) -> Result<StreamsParams, NvmeStatus> {
        let (d, _) = self.dir_recv(nsid, DT_STREAMS, 1, 0, 32).await?;
        let u16_ = |o: usize| u16::from_le_bytes([d[o], d[o + 1]]);
        Ok(StreamsParams {
            msl: u16_(0),
            nssa: u16_(2),
            nsso: u16_(4),
            sws: u32::from_le_bytes([d[16], d[17], d[18], d[19]]),
            sgs: u16_(20),
            nsa: u16_(22),
            nso: u16_(24),
        })
    }

    #[cfg(feature = "streams")]
    /// Ids of the streams open in `nsid`.
    pub async fn streams_status(&self, nsid: u32) -> Result<Vec<u16>, NvmeStatus> {
        let (d, _) = self.dir_recv(nsid, DT_STREAMS, 2, 0, 64).await?;
        let n = u16::from_le_bytes([d[0], d[1]]) as usize;
        Ok((0..n).map(|i| u16::from_le_bytes([d[2 + i * 2], d[3 + i * 2]])).collect())
    }

    #[cfg(feature = "streams")]
    /// Ask for `nsr` streams; returns how many were allocated.
    pub async fn streams_allocate(&self, nsid: u32, nsr: u16) -> Result<u16, NvmeStatus> {
        self.dir_recv(nsid, DT_STREAMS, 3, u32::from(nsr), 4).await.map(|(_, dw0)| dw0 as u16)
    }

    #[cfg(feature = "streams")]
    pub async fn streams_release_id(&self, nsid: u32, sid: u16) -> NvmeStatus {
        self.dir_send(nsid, DT_STREAMS, 1, sid, 0).await
    }

    #[cfg(feature = "streams")]
    pub async fn streams_release_all(&self, nsid: u32) -> NvmeStatus {
        self.dir_send(nsid, DT_STREAMS, 2, 0, 0).await
    }

    #[cfg(all(feature = "host", feature = "streams"))]
    /// Write `n` blocks at `lba` of namespace `nsid` in stream `sid`.
    pub async fn write_stream(&self, nsid: u32, lba: u64, n: u32, addr: u64, sid: u16) -> Status {
        self.write_dtype(nsid, lba, n, addr, DT_STREAMS, sid).await
    }

    #[cfg(feature = "streams")]
    /// For the shell: (Streams on for this controller, controllers with it on, per namespace (nsid, streams allocated, streams open, blocks written)).
    pub fn dir_view(&self) -> (bool, u32, Vec<DirNsRow>) {
        let d = &self.nvme.dir;
        let ns = d.shared.ns.borrow();
        let wr = d.shared.writes.borrow();
        let rows = (0..NS_SLOTS as u32).filter_map(|n| ns.get(&n).map(|s| (n, s.alloc, s.open_count(), wr[n as usize].iter().sum()))).collect();
        (d.streams_on.get(), d.shared.on.get(), rows)
    }

    #[cfg(feature = "streams")]
    /// Blocks written in stream `sid` of `nsid`.
    pub fn stream_writes(&self, nsid: u32, sid: u16) -> u64 {
        let w = self.nvme.dir.shared.writes.borrow();
        w.get(nsid as usize).and_then(|r| r.get((sid as usize).wrapping_sub(1))).copied().unwrap_or(0)
    }
}
