//! Live migration support: suspend / resume, controller state export and import, and tracking of user data changes.
//!
//! A migration of a running controller (source) to another one (target) goes like this, driven by the host:
//!
//! 1. **Track Send** (start): from now on every successful Write, Write Zeroes, Write Uncorrectable, Dataset Management
//!    deallocate and Copy (destination) is recorded as an LBA range.  Format NVM, Sanitize and Namespace Management
//!    set the *full resync* flag instead.
//! 2. The host copies the namespace data with ordinary reads from the source and writes to the target, then repeats:
//!    **Track Receive** returns (and by default clears) the ranges changed meanwhile, and those are copied again.
//! 3. **Migration Send, Suspend**: new I/O is refused (`NotReady`), commands in flight finish, the write cache is
//!    drained.  The controller is *suspended*; admin commands still work.
//! 4. The host copies the last changed ranges, then **Migration Receive, Get Controller State** returns the state blob.
//! 5. On the target (suspended too): **Migration Send, Set Controller State** with that blob, then **Resume**.
//!    Resume on the source is also possible (a failed migration).
//!
//! ## Commands (admin, all with the data buffer in PRP1)
//!
//! | Opcode | Command | CDW10[7:0] SEL | CDW11 | CDW12 | Result |
//! |---|---|---|---|---|---|
//! | 41h | Migration Send | 0 Suspend, 1 Resume, 2 Set Controller State | state length in bytes (SEL 2) | | |
//! | 42h | Migration Receive | 0 Get Controller State | allocation length in bytes | | DW0 = full state length |
//! | 3Ah | Track Send | 0 Log User Data Changes | MOS, bits 7:0: 0 start, 1 stop | | |
//! | 3Bh | Track Receive | 0 Log User Data Changes | allocation length in bytes | bit 0: keep the list | DW0 = ranges |
//!
//! Track Receive data: `u32` number of ranges returned, `u32` flags (bit 0 *overflow*: ranges were merged because
//! the list was full; bit 1 *full resync*: everything may have changed), then 16 byte entries
//! `{ nsid: u32, nlb: u32, slba: u64 }`.
//!
//! ## Controller state blob
//!
//! `"NVMEMIG1"`, `u16` format version (1), `u16` reserved, `u32` controller VS, `u32` payload length, `u32` CRC-32C of the
//! payload, then the payload: feature values (arbitration, power state, temperature thresholds, volatile write cache,
//! queue counts, interrupt coalescing, asynchronous event configuration, write atomicity), Keep Alive timeout,
//! APST (enable, the table, the host's operational power state), the timestamp (its value *now* and its origin),
//! the I/O completion and submission queues (size, interrupt vector, priority, pairing) and the attached NVM namespaces
//! (NSID and size, only checked: the target must already have the same ones).
//!
//! Not in the blob: namespace *contents* (copied by the host), the queue memory (the host owns it), pending
//! Asynchronous Event Requests and events, the error log, SMART counters, statistics, an open TCG session, Computational
//! Programs state, Key Value / Zoned state, vendor features.  Set Controller State needs the same controller `VS` and
//! no commands in flight.  Everything is validated before anything is changed.
//!
//! **The command layouts, opcodes (3Ah / 3Bh / 41h / 42h) and the blob are this crate's own design** after the idea of
//! NVMe's live-migration commands (NVMe 2.1); the real ones use Controller Data Queues for the change log and a
//! different state format, none of which is implemented.

use crate::types::SmallVec;
use crate::admin::PageW;
use alloc::collections::BTreeMap;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::admin::{CqInfo, SqInfo};
use crate::nvme::*;
use crate::system::Ssd;

pub const MIG_MAGIC: &[u8; 8] = b"NVMEMIG1";
pub const MIG_VERSION: u16 = 1;
/// Most ranges the change log keeps before it merges.
pub const TRACK_MAX_RANGES: usize = 1024;
pub const SEL_SUSPEND: u8 = 0;
pub const SEL_RESUME: u8 = 1;
pub const SEL_SET_STATE: u8 = 2;
pub const SEL_GET_STATE: u8 = 0;
pub const SEL_LOG_CHANGES: u8 = 0;

/// What Track Receive returned.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Tracked {
    pub overflow: bool,
    pub full_resync: bool,
    /// `(nsid, slba, nlb)`, sorted, non-overlapping.
    pub ranges: Vec<(u32, u64, u32)>,
}

pub struct MigState {
    suspended: Cell<bool>,
    tracking: Cell<bool>,
    /// `(nsid, start) -> end` (exclusive), merged.
    dirty: RefCell<BTreeMap<(u32, u64), u64>>,
    overflow: Cell<bool>,
    full: Cell<bool>,
    suspends: Cell<u32>,
    restores: Cell<u32>,
}

impl MigState {
    pub fn new() -> Self {
        MigState {
            suspended: Cell::new(false),
            tracking: Cell::new(false),
            dirty: RefCell::new(BTreeMap::new()),
            overflow: Cell::new(false),
            full: Cell::new(false),
            suspends: Cell::new(0),
            restores: Cell::new(0),
        }
    }

    pub(crate) fn suspended(&self) -> bool {
        self.suspended.get()
    }

    pub(crate) fn tracking(&self) -> bool {
        self.tracking.get()
    }

    /// Controller reset: running again, tracking off.
    pub(crate) fn reset(&self) {
        self.suspended.set(false);
        self.tracking.set(false);
        self.clear();
    }

    fn clear(&self) {
        self.dirty.borrow_mut().clear();
        self.overflow.set(false);
        self.full.set(false);
    }

    pub(crate) fn log(&self, nsid: u32, lba: u64, n: u64) {
        if n == 0 {
            return;
        }
        let mut d = self.dirty.borrow_mut();
        let (mut s, mut e) = (lba, lba + n);
        // absorb every range that overlaps or touches [s, e)
        let hits: Vec<(u64, u64)> = d.range((nsid, 0)..=(nsid, e)).filter(|(k, v)| **v >= s && k.1 <= e).map(|(k, v)| (k.1, *v)).collect();
        for (hs, he) in hits {
            d.remove(&(nsid, hs));
            s = s.min(hs);
            e = e.max(he);
        }
        d.insert((nsid, s), e);
        if d.len() > TRACK_MAX_RANGES {
            // too many: merge each namespace into one range
            let mut merged: BTreeMap<u32, (u64, u64)> = BTreeMap::new();
            for ((ns, s), e) in d.iter() {
                let m = merged.entry(*ns).or_insert((*s, *e));
                m.0 = m.0.min(*s);
                m.1 = m.1.max(*e);
            }
            d.clear();
            for (ns, (s, e)) in merged {
                d.insert((ns, s), e);
            }
            self.overflow.set(true);
        }
    }
}

impl Default for MigState {
    fn default() -> Self {
        Self::new()
    }
}

// ---- state blob -----------------------------------------------------------------------------------------

struct R<'a>(&'a [u8], usize);
impl R<'_> {
    fn take(&mut self, n: usize) -> Option<&[u8]> {
        let s = self.0.get(self.1..self.1.checked_add(n)?)?;
        self.1 += n;
        Some(s)
    }
    fn u8(&mut self) -> Option<u8> {
        Some(self.take(1)?[0])
    }
    fn u16(&mut self) -> Option<u16> {
        Some(u16::from_le_bytes(self.take(2)?.try_into().ok()?))
    }
    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn u64(&mut self) -> Option<u64> {
        Some(u64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
}

/// Everything parsed out of a blob, not yet applied.
/// Most queues / namespaces a state blob may list (the controller has far fewer; more is refused).
const PARSE_MAX: usize = 16;

struct Parsed {
    f: crate::admin::FeatState,
    kato_ms: u32,
    apste: bool,
    apst: [crate::power::ApstEntry; crate::power::APST_ENTRIES],
    op_ps: u8,
    ts_ms: u64,
    ts_host: bool,
    cqs: SmallVec<(u16, u16, bool, u16), PARSE_MAX>,
    sqs: SmallVec<(u16, u16, u16, u8), PARSE_MAX>,
    nss: SmallVec<(u32, u64), PARSE_MAX>,
}

fn parse(b: &[u8], vs: u32) -> Option<Parsed> {
    if b.len() < 24 || &b[..8] != MIG_MAGIC {
        return None;
    }
    let mut h = R(b, 8);
    let (ver, _rsvd, hvs, len, crc) = (h.u16()?, h.u16()?, h.u32()?, h.u32()? as usize, h.u32()?);
    if ver != MIG_VERSION || hvs != vs || b.len() != 24 + len || crate::util::crc::crc32c(&b[24..]) != crc {
        return None;
    }
    let mut r = R(b, 24);
    let mut f = crate::admin::FeatState { arbitration: r.u32()?, power_state: r.u32()?, ..Default::default() };
    for i in 0..2 {
        f.temp_over[i] = r.u16()?;
    }
    for i in 0..2 {
        f.temp_under[i] = r.u16()?;
    }
    f.vwc = r.u8()? != 0;
    f.nsq = r.u16()?;
    f.ncq = r.u16()?;
    f.irq_coalescing = r.u32()?;
    f.async_event_config = r.u32()?;
    f.write_atomicity_dn = r.u8()? != 0;
    let kato_ms = r.u32()?;
    let apste = r.u8()? != 0;
    let mut apst = [crate::power::ApstEntry::default(); crate::power::APST_ENTRIES];
    for e in apst.iter_mut() {
        *e = crate::power::ApstEntry { itps: r.u8()?, itpt_ms: r.u32()? };
    }
    let op_ps = r.u8()?;
    let (ts_ms, ts_host) = (r.u64()?, r.u8()? != 0);
    let mut cqs = SmallVec::new();
    for _ in 0..r.u8()? {
        if !cqs.push((r.u8()? as u16, r.u16()?, r.u8()? != 0, r.u16()?)) {
            return None;
        }
    }
    let mut sqs = SmallVec::new();
    for _ in 0..r.u8()? {
        if !sqs.push((r.u8()? as u16, r.u16()?, r.u16()?, r.u8()?)) {
            return None;
        }
    }
    let mut nss = SmallVec::new();
    for _ in 0..r.u8()? {
        if !nss.push((r.u32()?, r.u64()?)) {
            return None;
        }
    }
    if r.1 != b.len() {
        return None;
    }
    Some(Parsed { f, kato_ms, apste, apst, op_ps, ts_ms, ts_host, cqs, sqs, nss })
}

impl Ssd {
    fn attached_namespaces(&self) -> impl Iterator<Item = (u32, u64)> + '_ {
        (1..=NS_DYN_FIRST + NS_DYN_COUNT - 1).filter_map(|n| self.ns_io(n).map(|e| (e.nsid, e.nsze)))
    }

    /// The migration state blob (header + body), built in place in the output page: no heap.
    fn write_state(&self, w: &mut PageW<'_>) {
        w.skip(24); // header, patched below
        let f = *self.nvme.features.borrow();
        w.u32(f.arbitration);
        w.u32(f.power_state);
        f.temp_over.iter().for_each(|v| w.u16(*v));
        f.temp_under.iter().for_each(|v| w.u16(*v));
        w.u8(f.vwc as u8);
        w.u16(f.nsq);
        w.u16(f.ncq);
        w.u32(f.irq_coalescing);
        w.u32(f.async_event_config);
        w.u8(f.write_atomicity_dn as u8);
        let (kato, apste, table, op_ps) = self.keepalive_and_power_snapshot();
        w.u32(kato);
        w.u8(apste as u8);
        for e in &table {
            w.u8(e.itps);
            w.u32(e.itpt_ms);
        }
        w.u8(op_ps);
        w.u64(self.nvme.ts.now_ms());
        w.u8(self.nvme.ts.host_set() as u8);
        let cqs = self.nvme.cqs.borrow();
        let sqs = self.nvme.sqs.borrow();
        w.u8(cqs.iter().skip(1).filter(|c| c.exists).count() as u8);
        for (i, c) in cqs.iter().enumerate().skip(1).filter(|(_, c)| c.exists) {
            w.u8(i as u8);
            w.u16(c.size);
            w.u8(c.ien as u8);
            w.u16(c.iv);
        }
        w.u8(sqs.iter().skip(1).filter(|s| s.exists).count() as u8);
        for (i, s) in sqs.iter().enumerate().skip(1).filter(|(_, s)| s.exists) {
            w.u8(i as u8);
            w.u16(s.size);
            w.u16(s.cqid);
            w.u8(s.prio);
        }
        let nn = (1..=NS_DYN_FIRST + NS_DYN_COUNT - 1).filter(|&n| self.ns_io(n).is_some()).count();
        w.u8(nn as u8);
        for n in 1..=NS_DYN_FIRST + NS_DYN_COUNT - 1 {
            if let Some(e) = self.ns_io(n) {
                w.u32(e.nsid);
                w.u64(e.nsze);
            }
        }
        let body_len = (w.len() - 24) as u32;
        let vs = crate::regs::vs_value(self.nvme.version);
        let b = w.written();
        let crc = crate::util::crc::crc32c(&b[24..]);
        b[0..8].copy_from_slice(MIG_MAGIC);
        b[8..10].copy_from_slice(&MIG_VERSION.to_le_bytes());
        b[10..12].copy_from_slice(&[0, 0]);
        b[12..16].copy_from_slice(&vs.to_le_bytes());
        b[16..20].copy_from_slice(&body_len.to_le_bytes());
        b[20..24].copy_from_slice(&crc.to_le_bytes());
    }

    fn apply_state(&self, p: Parsed) -> NvmeStatus {
        if !self.attached_namespaces().eq(p.nss.iter().copied()) {
            return NvmeStatus::INVALID_FIELD; // the target must be set up with the same namespaces
        }
        let nq = crate::config::MAX_IO_QUEUES as u16;
        if p.cqs.iter().any(|c| c.0 == 0 || c.0 > nq || c.1 == 0) || p.sqs.iter().any(|s| s.0 == 0 || s.0 > nq || s.1 == 0 || !p.cqs.iter().any(|c| c.0 == s.2)) {
            return NvmeStatus::INVALID_FIELD;
        }
        if p.apst.iter().enumerate().any(|(n, e)| e.itps != 0 && (e.itps > crate::power::NPSS || e.itps as usize <= n)) || p.op_ps > crate::power::NPSS {
            return NvmeStatus::INVALID_FIELD;
        }
        {
            let mut sqs = self.nvme.sqs.borrow_mut();
            let mut cqs = self.nvme.cqs.borrow_mut();
            if sqs.iter().any(|s| s.outstanding > 0) {
                return NvmeStatus::COMMAND_SEQUENCE_ERROR;
            }
            for s in sqs.iter_mut().skip(1) {
                *s = SqInfo::default();
            }
            for c in cqs.iter_mut().skip(1) {
                *c = CqInfo::default();
            }
            for &(q, size, ien, iv) in &p.cqs {
                cqs[q as usize] = CqInfo { exists: true, size, ien, iv, sq_count: 0 };
            }
            for &(q, size, cqid, prio) in &p.sqs {
                sqs[q as usize] = SqInfo { exists: true, size, cqid, prio, outstanding: 0 };
                cqs[cqid as usize].sq_count += 1;
            }
        }
        *self.nvme.features.borrow_mut() = p.f;
        self.restore_keepalive_and_power(p.kato_ms, p.apste, &p.apst, p.op_ps, p.f.power_state as u8);
        self.nvme.ts.restore(p.ts_ms, p.ts_host);
        self.nvme.mig.restores.set(self.nvme.mig.restores.get() + 1);
        NvmeStatus::SUCCESS
    }

    // ---- firmware side ------------------------------------------------------------------------------------

    pub(crate) async fn admin_migration_send(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let m = &self.nvme.mig;
        match (cmd.cdw10 & 0xFF) as u8 {
            SEL_SUSPEND => {
                if m.suspended.get() {
                    return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0);
                }
                m.suspended.set(true); // no new I/O from here on
                self.quiesce().await;
                while self.fw.writes_in_flight.get() > 0 {
                    crate::time::sleep_ns(1000).await;
                }
                m.suspends.set(m.suspends.get() + 1);
                self.trace("controller suspended");
                (NvmeStatus::SUCCESS, 0)
            }
            SEL_RESUME => {
                if !m.suspended.get() {
                    return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0);
                }
                m.suspended.set(false);
                self.trace("controller resumed");
                (NvmeStatus::SUCCESS, 0)
            }
            SEL_SET_STATE => {
                if !m.suspended.get() {
                    return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0);
                }
                let len = cmd.cdw11 as usize;
                if len == 0 || len > crate::config::ADMIN_BUF_SIZE {
                    return (NvmeStatus::INVALID_FIELD, 0);
                }
                // parsed out of the pool page into a stack struct (fixed-capacity lists), then applied
                let vs = crate::regs::vs_value(self.nvme.version);
                let p = match self.admin_data_in_with(cmd.prp1, cmd.prp2, len, |d| parse(d, vs)).await {
                    Ok(p) => p,
                    Err(s) => return (s, 0),
                };
                match p {
                    Some(p) => (self.apply_state(p), 0),
                    None => (NvmeStatus::INVALID_FIELD, 0),
                }
            }
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    pub(crate) async fn admin_migration_receive(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if (cmd.cdw10 & 0xFF) as u8 != SEL_GET_STATE {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if !self.nvme.mig.suspended.get() {
            return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0);
        }
        let page = self.admin_page_begin().await;
        let total = self.admin_page_with(&page, |w| {
            self.write_state(w);
            w.len()
        });
        let n = (cmd.cdw11 as usize).min(total).min(crate::config::ADMIN_BUF_SIZE);
        if n == 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        match self.admin_page_send(&page, cmd.prp1, cmd.prp2, n).await {
            Ok(()) => (NvmeStatus::SUCCESS, total as u32),
            Err(s) => (s, 0),
        }
    }

    pub(crate) fn admin_track_send(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let m = &self.nvme.mig;
        if (cmd.cdw10 & 0xFF) as u8 != SEL_LOG_CHANGES {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        match cmd.cdw11 & 0xFF {
            0 => {
                if m.tracking.get() {
                    return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0);
                }
                m.clear();
                m.tracking.set(true);
            }
            1 => {
                if !m.tracking.get() {
                    return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0);
                }
                m.tracking.set(false);
                m.clear();
            }
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        }
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) async fn admin_track_receive(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let m = &self.nvme.mig;
        if (cmd.cdw10 & 0xFF) as u8 != SEL_LOG_CHANGES {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if !m.tracking.get() {
            return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0);
        }
        let alloc = (cmd.cdw11 as usize).min(crate::config::ADMIN_BUF_SIZE);
        if alloc < 8 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let keep = cmd.cdw12 & 1 != 0;
        let fit = (alloc - 8) / 16;
        let total = m.dirty.borrow().len();
        let give = total.min(fit);
        let page = self.admin_page_begin().await;
        let n = self.admin_page_with(&page, |w| {
            w.u32(give as u32);
            let flags = (m.overflow.get() as u32) | ((m.full.get() as u32) << 1);
            w.u32(flags);
            for ((ns, s), e) in m.dirty.borrow().iter().take(give) {
                w.u32(*ns);
                w.u32((*e - *s) as u32);
                w.u64(*s);
            }
            w.len()
        });
        match self.admin_page_send(&page, cmd.prp1, cmd.prp2, n).await {
            Ok(()) => {
                if !keep {
                    // only what was handed over is forgotten (the first `give` entries, in key order)
                    let mut d = m.dirty.borrow_mut();
                    for _ in 0..give {
                        if let Some(k) = d.keys().next().copied() {
                            d.remove(&k);
                        }
                    }
                    if give == total {
                        m.overflow.set(false);
                        m.full.set(false);
                    }
                }
                (NvmeStatus::SUCCESS, total as u32)
            }
            Err(s) => (s, 0),
        }
    }

    /// Everything may have changed (Format, Sanitize, Namespace Management).
    pub(crate) fn migrate_mark_full(&self) {
        if self.nvme.mig.tracking.get() {
            self.nvme.mig.full.set(true);
        }
    }

    // ---- host API ---------------------------------------------------------------------------------------

    #[cfg_attr(not(feature = "host"), allow(dead_code))]
    fn mig_cmd(opcode: u8, cdw10: u32, cdw11: u32, cdw12: u32, prp1: u64) -> AdminCmd {
        AdminCmd { opcode, cdw10, cdw11, cdw12, prp1, ..Default::default() }
    }

    #[cfg(feature = "host")]
    pub async fn migration_suspend(&self) -> NvmeStatus {
        self.admin(Self::mig_cmd(OP_MIGRATION_SEND, SEL_SUSPEND as u32, 0, 0, 0)).await.status
    }

    #[cfg(feature = "host")]
    pub async fn migration_resume(&self) -> NvmeStatus {
        self.admin(Self::mig_cmd(OP_MIGRATION_SEND, SEL_RESUME as u32, 0, 0, 0)).await.status
    }

    pub fn is_suspended(&self) -> bool {
        self.nvme.mig.suspended.get()
    }

    #[cfg(feature = "host")]
    pub async fn migration_get_state(&self) -> Result<Vec<u8>, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(Self::mig_cmd(OP_MIGRATION_RECEIVE, SEL_GET_STATE as u32, crate::config::ADMIN_BUF_SIZE as u32, 0, buf)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(self.host_copy_out(buf, c.dw0 as usize))
    }

    #[cfg(feature = "host")]
    pub async fn migration_set_state(&self, state: &[u8]) -> NvmeStatus {
        let buf = self.admin_buf();
        self.host_copy_in(buf, state);
        self.admin(Self::mig_cmd(OP_MIGRATION_SEND, SEL_SET_STATE as u32, state.len() as u32, 0, buf)).await.status
    }

    #[cfg(feature = "host")]
    pub async fn track_start(&self) -> NvmeStatus {
        self.admin(Self::mig_cmd(OP_TRACK_SEND, SEL_LOG_CHANGES as u32, 0, 0, 0)).await.status
    }

    #[cfg(feature = "host")]
    pub async fn track_stop(&self) -> NvmeStatus {
        self.admin(Self::mig_cmd(OP_TRACK_SEND, SEL_LOG_CHANGES as u32, 1, 0, 0)).await.status
    }

    #[cfg(feature = "host")]
    /// Fetch the changed ranges; `keep` leaves them in the list.  Entries that did not fit stay in the list.
    pub async fn track_receive(&self, keep: bool) -> Result<Tracked, NvmeStatus> {
        let buf = self.admin_buf();
        let size = crate::config::ADMIN_BUF_SIZE;
        self.host_fill(buf, size, 0);
        let c = self.admin(Self::mig_cmd(OP_TRACK_RECEIVE, SEL_LOG_CHANGES as u32, size as u32, keep as u32, buf)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let d = self.host_copy_out(buf, size);
        let n = crate::util::bytes::get_u32(&d, 0) as usize;
        let flags = crate::util::bytes::get_u32(&d, 4);
        let ranges = (0..n)
            .map(|i| {
                let e = &d[8 + 16 * i..8 + 16 * i + 16];
                (crate::util::bytes::get_u32(&e, 0), crate::util::bytes::get_u64(&e, 8), crate::util::bytes::get_u32(&e, 4))
            })
            .collect();
        Ok(Tracked { overflow: flags & 1 != 0, full_resync: flags & 2 != 0, ranges })
    }

    /// How many times this controller was suspended / had a state restored.
    pub fn migration_counts(&self) -> (u32, u32) {
        (self.nvme.mig.suspends.get(), self.nvme.mig.restores.get())
    }
}
