//! Doorbell Buffer Config (admin 7Ch): shadow doorbells and EventIdx.
//!
//! The host gives the controller two page-aligned host-memory pages: the **shadow doorbell buffer** (PRP1) and the
//! **EventIdx buffer** (PRP2).  Both use the doorbell register layout with a stride of 8 bytes per queue pair: queue `y`'s
//! SQ tail at `8y`, its CQ head at `8y + 4` (queue 0 is the admin pair).
//!
//! With the buffers configured the host writes every new SQ tail / CQ head into the shadow page and rings the real
//! doorbell only when `need_event(EventIdx, new, old)` says the controller asked for it,
//! `(u16)(new - event - 1) < (u16)(new - old)` (the same test Linux's `nvme_dbbuf_need_event` uses).  The controller
//! keeps the EventIdx entries up to date: after it fetches an SQ entry it sets that SQ's EventIdx to its new head (so a
//! controller that has caught up wants a real doorbell for the next command, and a busy one does not); after it posts a
//! completion it sets the CQ's EventIdx to the tail minus one (so the host rings when it has consumed the last entry).
//!
//! On success the controller writes the current tails/heads of all queues into both pages (the spec has the host clear
//! them; the controller's values equal that for a fresh queue).  A controller reset disables the buffers.
//!
//! **Modelling note**: commands reach the firmware through an in-memory channel rather than a real SQ ring, so a
//! skipped doorbell does not delay a command (a real controller would find it by polling the shadow tail).  What this
//! models faithfully is the shadow/EventIdx *memory contents* and the *count of real doorbell writes* the host would
//! have made (`DbBufStats`).  Real MMIO doorbell writes through `reg_write32` are unaffected.
//!
//! Host API: `dbbuf_config`, `dbbuf_stats`.  The spec layout and OACS bit 8 are from memory and unverified.

use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;

pub const OP_DBBUF_CONFIG: u8 = 0x7C;
const NQ: usize = MAX_IO_QUEUES + 1;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DbBufStats {
    pub enabled: bool,
    pub sq_rung: u64,
    pub sq_skipped: u64,
    pub cq_rung: u64,
    pub cq_skipped: u64,
}

pub struct DbBuf {
    shadow: Cell<u64>,
    event: Cell<u64>,
    sq_tail: RefCell<[u16; NQ]>,
    sq_head: RefCell<[u16; NQ]>,
    cq_head: RefCell<[u16; NQ]>,
    cq_tail: RefCell<[u16; NQ]>,
    /// `(admin, cid)` -> queue pair it was submitted on.
    cid_q: RefCell<CidMap>,
    stats: Cell<DbBufStats>,
}

impl core::fmt::Debug for DbBuf {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("DbBuf").finish_non_exhaustive()
    }
}

/// Commands in flight at once: every slot of every I/O queue and of the admin queue.
const CID_SLOTS: usize = QUEUE_DEPTH * MAX_IO_QUEUES + ADMIN_QUEUE_DEPTH;

/// `(admin, cid)` -> queue pair, in a fixed table (no heap): the commands in flight are bounded by the queue depths.
struct CidMap {
    e: [Option<(bool, u16, usize)>; CID_SLOTS],
}

impl CidMap {
    fn new() -> Self {
        CidMap { e: [None; CID_SLOTS] }
    }
    fn insert(&mut self, k: (bool, u16), q: usize) {
        let same = self.e.iter().position(|s| matches!(s, Some((a, c, _)) if (*a, *c) == k));
        if let Some(i) = same.or_else(|| self.e.iter().position(Option::is_none)) {
            self.e[i] = Some((k.0, k.1, q));
        } // (a full table cannot happen with a well-behaved host: more commands than queue slots)
    }
    fn get(&self, k: &(bool, u16)) -> Option<&usize> {
        self.e.iter().flatten().find(|(a, c, _)| (*a, *c) == *k).map(|(_, _, q)| q)
    }
    fn remove(&mut self, k: &(bool, u16)) -> Option<usize> {
        let i = self.e.iter().position(|s| matches!(s, Some((a, c, _)) if (*a, *c) == *k))?;
        self.e[i].take().map(|(_, _, q)| q)
    }
    fn clear(&mut self) {
        self.e = [None; CID_SLOTS];
    }
}

impl DbBuf {
    #[must_use]
    pub fn new() -> Self {
        DbBuf {
            shadow: Cell::new(0),
            event: Cell::new(0),
            sq_tail: RefCell::new([0; NQ]),
            sq_head: RefCell::new([0; NQ]),
            cq_head: RefCell::new([0; NQ]),
            cq_tail: RefCell::new([0; NQ]),
            cid_q: RefCell::new(CidMap::new()),
            stats: Cell::new(DbBufStats::default()),
        }
    }
    pub(crate) fn enabled(&self) -> bool {
        self.stats.get().enabled
    }
    pub(crate) fn reset(&self) {
        self.shadow.set(0);
        self.event.set(0);
        for a in [&self.sq_tail, &self.sq_head, &self.cq_head, &self.cq_tail] {
            *a.borrow_mut() = [0; NQ];
        }
        self.cid_q.borrow_mut().clear();
        self.stats.set(DbBufStats::default());
    }
}

impl Default for DbBuf {
    fn default() -> Self {
        Self::new()
    }
}

/// Linux's `nvme_dbbuf_need_event`.
#[must_use]
pub fn need_event(event_idx: u16, new_idx: u16, old: u16) -> bool {
    new_idx.wrapping_sub(event_idx).wrapping_sub(1) < new_idx.wrapping_sub(old)
}

impl Ssd {
    fn db_size(&self, q: usize, cq: bool) -> u16 {
        if q == 0 {
            ADMIN_QUEUE_DEPTH as u16
        } else if cq {
            self.nvme.cqs.borrow()[q].size.max(1)
        } else {
            self.nvme.sqs.borrow()[q].size.max(1)
        }
    }
    fn db_rd(&self, base: u64, off: usize) -> u16 {
        let b = self.host_copy_out(base + off as u64, 4);
        u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as u16
    }
    fn db_wr(&self, base: u64, off: usize, v: u16) {
        self.host_copy_in(base + off as u64, &u32::from(v).to_le_bytes());
    }
    fn cq_of(&self, q: usize) -> usize {
        if q == 0 {
            0
        } else {
            self.nvme.sqs.borrow()[q].cqid as usize
        }
    }

    /// Host side: a command was placed on queue `q`; write the shadow tail, count a real doorbell if one is needed.
    pub(crate) fn dbbuf_sq_submit(&self, q: u16, cid: u16, admin: bool) {
        let d = &self.nvme.dbbuf;
        if !d.enabled() {
            return;
        }
        let q = q as usize;
        let old = d.sq_tail.borrow()[q];
        let new = (old + 1) % self.db_size(q, false);
        d.sq_tail.borrow_mut()[q] = new;
        d.cid_q.borrow_mut().insert((admin, cid), q);
        self.db_wr(d.shadow.get(), q * 8, new);
        let ev = self.db_rd(d.event.get(), q * 8);
        let mut s = d.stats.get();
        if need_event(ev, new, old) {
            s.sq_rung += 1;
        } else {
            s.sq_skipped += 1;
        }
        d.stats.set(s);
    }

    /// Controller side: it fetched a command from queue `q`.
    pub(crate) fn dbbuf_sq_fetch(&self, q: u16) {
        let d = &self.nvme.dbbuf;
        if !d.enabled() {
            return;
        }
        let q = q as usize;
        let h = (d.sq_head.borrow()[q] + 1) % self.db_size(q, false);
        d.sq_head.borrow_mut()[q] = h;
        self.db_wr(d.event.get(), q * 8, h);
    }

    /// Controller side: a completion for `cid` is being posted.
    pub(crate) fn dbbuf_cq_post(&self, cid: u16, admin: bool) {
        let d = &self.nvme.dbbuf;
        if !d.enabled() {
            return;
        }
        let Some(&q) = d.cid_q.borrow().get(&(admin, cid)) else { return };
        let c = self.cq_of(q);
        let t = (d.cq_tail.borrow()[c] + 1) % self.db_size(c, true);
        d.cq_tail.borrow_mut()[c] = t;
        let size = self.db_size(c, true);
        self.db_wr(d.event.get(), c * 8 + 4, (t + size - 1) % size);
    }

    /// Host side: the completion for `cid` was consumed; write the shadow head.
    pub(crate) fn dbbuf_cq_consume(&self, cid: u16, admin: bool) {
        let d = &self.nvme.dbbuf;
        if !d.enabled() {
            return;
        }
        let Some(q) = d.cid_q.borrow_mut().remove(&(admin, cid)) else { return };
        let c = self.cq_of(q);
        let old = d.cq_head.borrow()[c];
        let new = (old + 1) % self.db_size(c, true);
        d.cq_head.borrow_mut()[c] = new;
        self.db_wr(d.shadow.get(), c * 8 + 4, new);
        let ev = self.db_rd(d.event.get(), c * 8 + 4);
        let mut s = d.stats.get();
        if need_event(ev, new, old) {
            s.cq_rung += 1;
        } else {
            s.cq_skipped += 1;
        }
        d.stats.set(s);
    }

    pub(crate) fn admin_dbbuf_config(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let (s, e) = (cmd.prp1, cmd.prp2);
        let ok = |a: u64| a & 0xFFF == 0 && a != 0 && self.mem.borrow().is_mapped(a, 4096);
        if !ok(s) || !ok(e) || s == e || cmd.cdw10 != 0 || cmd.cdw11 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let d = &self.nvme.dbbuf;
        d.shadow.set(s);
        d.event.set(e);
        // start from the controller's view of every queue
        for q in 0..NQ {
            let (t, h) = (d.sq_tail.borrow()[q], d.cq_head.borrow()[q]);
            self.db_wr(s, q * 8, t);
            self.db_wr(s, q * 8 + 4, h);
            self.db_wr(e, q * 8, d.sq_head.borrow()[q]);
            self.db_wr(e, q * 8 + 4, h);
        }
        let mut st = d.stats.get();
        st.enabled = true;
        d.stats.set(st);
        (NvmeStatus::SUCCESS, 0)
    }

    // ---- host API ------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    /// Configure shadow doorbells (`shadow`) and EventIdx (`event`) pages, both from `host_alloc`.
    pub async fn dbbuf_config(&self, shadow: u64, event: u64) -> NvmeStatus {
        let cmd = AdminCmd { opcode: OP_DBBUF_CONFIG, prp1: shadow, prp2: event, ..Default::default() };
        self.admin(cmd).await.status
    }

    pub fn dbbuf_stats(&self) -> DbBufStats {
        self.nvme.dbbuf.stats.get()
    }
}
