//! NVMe Reservations (feature `rsv`): Reservation Register / Report / Acquire / Release, the Host Identifier,
//! Reservation Notification Mask and Reservation Persistence features, and the Reservation Notification log.
//!
//! | Item | Value |
//! |------|-------|
//! | I/O commands | 0Dh Register, 0Eh Report, 11h Acquire, 15h Release (NVM and ZNS namespaces; one namespace, not FFFFFFFFh) |
//! | Features | 81h Host Identifier (data: 8 bytes, or 16 with CDW11.EXHID), 82h Reservation Notification Mask (CDW11 bit 1 REGPRMSK, bit 2 RESREL, bit 3 RESPRE: 1 = masked), 83h Reservation Persistence (CDW11 bit 0 PTPL, per namespace) |
//! | Log page | 80h Reservation Notification: 64 bytes = log page count (u64), type (1 registration preempted, 2 reservation released, 3 reservation preempted), available entries after this one (u8), NSID at byte 12 |
//! | Identify | ONCS bit 5; Identify Namespace RESCAP (byte 31) = FFh: PTPL, all six types, Ignore Existing Key |
//! | Event | Asynchronous Event type 6 (I/O command set specific), information 0 "Reservation Log Page Available", log page 80h |
//! | Status | Reservation Conflict (generic SC 83h) |
//!
//! **Who is a host?**  Hosts are told apart by a 128-bit *host identifier*: the one bound to the command's I/O queue with [`Ssd::rsv_bind_queue`]
//! (the `tcp` / `rdma` Fabrics Connect binds its HOSTID to the queue it creates), else the controller's Host Identifier feature, else 0.  Registrations are per
//! (host identifier, controller): a host registers through each controller it uses, and a report gives each registrant's CNTLID.  The reservations are
//! subsystem-wide; the queue binding, the Host Identifier and Notification Mask features and the notification log are per controller (`docs/RSV.md`).
//!
//! **Types** (RTYPE): 1 Write Exclusive, 2 Exclusive Access, 3 WE - Registrants Only, 4 EA - Registrants Only, 5 WE - All Registrants,
//! 6 EA - All Registrants.  Types 1-2 admit only the holder; 3-6 admit every registrant.  1, 3, 5 refuse writes, 2, 4, 6 refuse reads and
//! writes from everybody else (Write, Write Zeroes, Write Uncorrectable, Dataset Management, Copy destination, Zone Append are writes; Read,
//! Compare, Verify reads; Flush is never refused).
//!
//! **Register** (CDW10 RREGA 2:0 = 0 register, 1 unregister, 2 replace; IEKEY bit 3; CPTPL 31:30 = 2 clear / 3 set PTPL; data CRKEY, NRKEY).
//! Registering again with the same key is a no-op, with a different key a Reservation Conflict (IEKEY replaces it).  Unregister and replace
//! need the host registered and CRKEY equal to its key (or IEKEY).  When the holder unregisters the reservation is released; with all-registrants types
//! it is released when the last registrant leaves.  **Acquire** (RACQA 0 acquire, 1 preempt, 2 preempt and abort; RTYPE bits 15:8; data CRKEY,
//! PRKEY): the host must be registered with CRKEY.  Acquiring what you already hold with the same type succeeds, with another type
//! or against another holder is a Reservation Conflict.  Preempt removes the registrants whose key equals PRKEY (all other registrants if the reservation is an
//! all-registrants one and PRKEY is 0), takes the reservation over with RTYPE and notifies the losers (registration preempted; reservation
//! preempted when the holder lost it); a PRKEY that matches nobody is a Reservation Conflict.  *Abort* records the preempted hosts: their commands that started before and finish after complete with status 1Bh.  **Release** (RRELA 0 release, 1 clear; RTYPE, data CRKEY): a non-holder releasing is a no-op, a wrong RTYPE
//! is Invalid Field; clear removes the reservation and every registration.  Releasing a reservation of type 3-6 notifies the other registrants.
//! **Report**: CDW10 = dwords - 1, CDW11 bit 0 = extended data structure (64 byte header and entries with 128-bit host ids).  GEN counts
//! successful register, unregister, replace, acquire, preempt, release and clear commands.  Notifications are masked by FID 82h of the receiving
//! controller and are delivered to the controllers of the affected registrants.
//!
//! **Persistence.**  A controller reset keeps reservations; a power cycle drops those of namespaces whose PTPL is 0.  Namespace deletion
//! and Format NVM drop the namespace's reservation state.
//!
//! All opcodes, field positions and rules are from memory of the NVMe specification and are unverified.

use core::cell::{Cell, RefCell};

use alloc::boxed::Box;
use alloc::vec::Vec;

use crate::config::*;
use crate::dma_drv::{DMA_CH_D2H, DMA_CH_H2D};
use embassy_sync::signal::Signal;
use crate::fw::Rm;
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::*;

pub const OP_RSV_REGISTER: u8 = 0x0D;
pub const OP_RSV_REPORT: u8 = 0x0E;
pub const OP_RSV_ACQUIRE: u8 = 0x11;
pub const OP_RSV_RELEASE: u8 = 0x15;
pub const FID_HOST_ID: u8 = 0x81;
pub const FID_RSV_NOTIFY_MASK: u8 = 0x82;
pub const FID_RSV_PERSIST: u8 = 0x83;
pub const LID_RSV_NOTIFY: u8 = 0x80;
/// Identify Namespace RESCAP.
pub const RESCAP_VALUE: u8 = 0xFF;
/// Event type 6, information 0.
pub const AET_IO_CMD_SET: u8 = 6;
pub const AEI_RSV_LOG: u8 = 0;

pub const RT_WE: u8 = 1;
pub const RT_EA: u8 = 2;
pub const RT_WE_RO: u8 = 3;
pub const RT_EA_RO: u8 = 4;
pub const RT_WE_AR: u8 = 5;
pub const RT_EA_AR: u8 = 6;

pub const NOTE_REG_PREEMPTED: u8 = 1;
pub const NOTE_RES_RELEASED: u8 = 2;
pub const NOTE_RES_PREEMPTED: u8 = 3;
const MAX_LOG: usize = 255;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Registrant {
    pub hostid: u128,
    /// The controller the host registered through (a host registers on every controller it uses).
    pub cntlid: u16,
    pub key: u64,
}

/// Reservation state of one namespace.
/// Most registrants of one namespace (one more is refused with Capacity Exceeded); the list is reserved at this size.
pub const MAX_REGISTRANTS: usize = 32;

#[derive(Clone, Debug, PartialEq, Eq)]
#[derive(Default)]
pub struct NsRsv {
    pub regs: SmallVec<Registrant, MAX_REGISTRANTS>,
    /// Holder (types 1-4); `None` for all-registrants types or no reservation.
    pub holder: Option<u128>,
    /// 0 = no reservation.
    pub rtype: u8,
    pub gen: u32,
    pub ptpl: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RsvStats {
    pub conflicts: u64,
    pub registers: u64,
    pub acquires: u64,
    pub preempts: u64,
    pub aborts: u64,
    pub releases: u64,
    pub clears: u64,
    pub reports: u64,
    pub notifications: u64,
    pub masked: u64,
}

/// One host's entry in a Reservation Report.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RsvReportEntry {
    pub cntlid: u16,
    pub holds: bool,
    pub hostid: u128,
    pub rkey: u64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RsvReport {
    pub gen: u32,
    pub rtype: u8,
    pub regctl: u16,
    pub ptpl: bool,
    pub entries: Vec<RsvReportEntry>,
}

/// One entry of the Reservation Notification log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RsvNotification {
    pub count: u64,
    pub kind: u8,
    /// Entries still waiting after this one.
    pub available: u8,
    pub nsid: u32,
}

/// Namespace ids reservations can address: every NSID up to the controller's NN.
const RSV_NS_SLOTS: usize = (crate::nvme::NS_DYN_FIRST + crate::nvme::NS_DYN_COUNT) as usize;

/// Reservation state per namespace, in a fixed table indexed by NSID (no heap).
#[derive(Debug)]
pub struct RsvTable(Box<[Option<NsRsv>; RSV_NS_SLOTS]>);

impl RsvTable {
    fn new() -> Self {
        RsvTable(Box::new(core::array::from_fn(|_| None)))
    }
    fn get(&self, nsid: &u32) -> Option<&NsRsv> {
        self.0.get(*nsid as usize)?.as_ref()
    }
    /// The state of `nsid`, created empty if there is none (NSIDs beyond the table share its last slot: they cannot
    /// reach this point, I/O to a namespace that does not exist is refused first).
    fn entry_or_default(&mut self, nsid: u32) -> &mut NsRsv {
        let i = (nsid as usize).min(RSV_NS_SLOTS - 1);
        self.0[i].get_or_insert_with(NsRsv::default)
    }
    fn insert(&mut self, nsid: u32, n: NsRsv) {
        if let Some(e) = self.0.get_mut(nsid as usize) {
            *e = Some(n);
        }
    }
    fn remove(&mut self, nsid: &u32) {
        if let Some(e) = self.0.get_mut(*nsid as usize) {
            *e = None;
        }
    }
    fn clear(&mut self) {
        self.0.iter_mut().for_each(|e| *e = None);
    }
}

/// What each controller of the subsystem keeps for itself: the host binding of its queues, the Host Identifier and Notification Mask
/// features and its Reservation Notification log.  The registrations themselves are subsystem-wide ([`RsvState::ns`]).
struct CtlRsv {
    qhost: RefCell<[Option<u128>; MAX_IO_QUEUES + 1]>,
    host_id: Cell<u128>,
    mask: Cell<u32>,
    log: RefCell<Vec<(u8, u32)>>,
    log_count: Cell<u64>,
    /// An event for this controller was queued by another controller and has not been raised yet.
    aen_due: Cell<bool>,
    /// Wakes the controller's admin task to raise it.
    wake: Signal<Rm, ()>,
}

impl CtlRsv {
    fn new(primary: bool) -> Self {
        CtlRsv {
            qhost: RefCell::new([None; MAX_IO_QUEUES + 1]),
            host_id: Cell::new(0),
            mask: Cell::new(0),
            log: RefCell::new(if primary { Vec::with_capacity(MAX_LOG) } else { Vec::new() }),
            log_count: Cell::new(0),
            aen_due: Cell::new(false),
            wake: Signal::new(),
        }
    }
}

/// Preempt-and-abort remembers this many recent aborts; a command that started before more than this many happened is treated as aborted.
const ABORT_RING: usize = 32;

pub struct RsvState {
    ns: RefCell<RsvTable>,
    ctl: Vec<CtlRsv>,
    stats: Cell<RsvStats>,
    buf: Cell<u64>,
    /// Count of (namespace, host) aborts so far, and the last [`ABORT_RING`] of them.
    abort_seq: Cell<u64>,
    aborted: RefCell<[(u64, u32, u128); ABORT_RING]>,
}

impl core::fmt::Debug for RsvState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RsvState").finish_non_exhaustive()
    }
}

impl RsvState {
    #[must_use]
    pub fn new() -> Self {
        RsvState {
            ns: RefCell::new(RsvTable::new()),
            ctl: (0..crate::subsystem::MAX_CONTROLLERS).map(|i| CtlRsv::new(i == 0)).collect(),
            stats: Cell::new(RsvStats::default()),
            buf: Cell::new(0),
            abort_seq: Cell::new(0),
            aborted: RefCell::new([(0, 0, 0); ABORT_RING]),
        }
    }

    fn bump(&self, f: impl FnOnce(&mut RsvStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }

    /// Controller reset of controller slot `cix`: its Host Identifier and mask are features and go back to their defaults, its queues are
    /// gone; reservations (and other controllers) stay.
    /// Controller `cn` (slot `cix`) is gone: every registration it made is removed as if the host had unregistered, which releases what the host held
    /// and notifies the other registrants (their events are raised by their own admin tasks).  Runs from `Presence::drop`, so it never panics: a
    /// table that is borrowed at that moment (a drop during a panic) is left alone.
    pub(crate) fn controller_gone(&self, cn: u16, cix: usize) {
        let mut notes: Vec<(u32, Vec<u16>)> = Vec::new();
        {
            let Ok(mut all) = self.ns.try_borrow_mut() else { return };
            for (nsid, slot) in all.0.iter_mut().enumerate() {
                let Some(n) = slot.as_mut() else { continue };
                let mut changed = false;
                while let Some(i) = n.regs.iter().position(|r| r.cntlid == cn) {
                    let host = n.regs[i].hostid;
                    let was_holder = n.holds(host);
                    n.regs.remove(i);
                    changed = true;
                    let ar = is_ar(n.rtype);
                    if n.rtype != 0 && (n.regs.is_empty() || (!ar && was_holder && !n.registered(host))) {
                        let others = !n.regs.is_empty() && n.rtype >= RT_WE_RO;
                        n.release();
                        if others {
                            notes.push((nsid as u32, n.others_cntlids(host)));
                        }
                    }
                }
                if changed {
                    n.gen = n.gen.wrapping_add(1);
                }
            }
        }
        self.controller_reset(cix);
        for (nsid, to) in notes {
            for cn2 in to {
                let Some(ix) = crate::subsystem::cntlid_index(cn2) else { continue };
                if ix == cix {
                    continue; // this controller has no registrations left, so it is never a target
                }
                let c = &self.ctl[ix];
                if c.mask.get() & (1 << NOTE_RES_RELEASED) != 0 {
                    self.bump(|s| s.masked += 1);
                    continue;
                }
                let mut l = c.log.borrow_mut();
                if l.len() >= MAX_LOG {
                    continue;
                }
                l.push((NOTE_RES_RELEASED, nsid));
                drop(l);
                c.log_count.set(c.log_count.get() + 1);
                self.bump(|s| s.notifications += 1);
                c.aen_due.set(true);
                c.wake.signal(());
            }
        }
    }

    pub(crate) fn controller_reset(&self, cix: usize) {
        let c = &self.ctl[cix];
        c.host_id.set(0);
        c.mask.set(0);
        *c.qhost.borrow_mut() = [None; MAX_IO_QUEUES + 1];
    }

    /// The wake-up of controller slot `cix`: completes when another controller queued a notification for it.
    pub(crate) async fn wait_wake(&self, cix: usize) {
        self.ctl[cix].wake.wait().await;
    }

    /// Record that the commands of `host` on `nsid` were aborted by a Preempt and Abort.
    fn note_abort(&self, nsid: u32, host: u128) {
        let q = self.abort_seq.get() + 1;
        self.abort_seq.set(q);
        self.aborted.borrow_mut()[(q as usize) % ABORT_RING] = (q, nsid, host);
    }

    /// State carried over a power cycle: only namespaces with PTPL.
    pub(crate) fn into_persist(self) -> Vec<(u32, NsRsv)> {
        let t = self.ns.into_inner();
        t.0.iter().enumerate().filter_map(|(i, n)| n.as_ref().filter(|n| n.ptpl).map(|n| (i as u32, n.clone()))).collect()
    }

    pub(crate) fn restore(&self, v: Vec<(u32, NsRsv)>) {
        let mut m = self.ns.borrow_mut();
        for (k, n) in v {
            m.insert(k, n);
        }
    }

    pub(crate) fn forget_ns(&self, nsid: u32) {
        if nsid == NSID_ALL {
            self.ns.borrow_mut().clear();
        } else {
            self.ns.borrow_mut().remove(&nsid);
        }
    }
}

impl Default for RsvState {
    fn default() -> Self {
        Self::new()
    }
}

fn is_ar(t: u8) -> bool {
    matches!(t, RT_WE_AR | RT_EA_AR)
}

use crate::util::bytes::get_u64 as le64;


impl NsRsv {
    /// The registration of host `h` through controller `c`.
    fn pos(&self, h: u128, c: u16) -> Option<usize> {
        self.regs.iter().position(|r| r.hostid == h && r.cntlid == c)
    }

    /// Is the host registered through any controller?
    fn registered(&self, h: u128) -> bool {
        self.regs.iter().any(|r| r.hostid == h)
    }

    /// Does host `h` hold the reservation?  (A host holds it through every controller it is registered on.)
    fn holds(&self, h: u128) -> bool {
        self.rtype != 0 && if is_ar(self.rtype) { self.registered(h) } else { self.holder == Some(h) }
    }

    /// Would host `h`, commanding through controller `c`, be refused a read / write?
    fn conflicts(&self, h: u128, c: u16, write: bool) -> bool {
        if self.rtype == 0 {
            return false;
        }
        let admitted = match self.rtype {
            RT_WE | RT_EA => self.holder == Some(h),
            _ => self.pos(h, c).is_some(),
        };
        if admitted {
            return false;
        }
        match self.rtype {
            RT_WE | RT_WE_RO | RT_WE_AR => write,
            _ => true,
        }
    }

    fn release(&mut self) {
        self.rtype = 0;
        self.holder = None;
    }

    /// Controllers of the registrants other than host `h`, each once.
    fn others_cntlids(&self, h: u128) -> Vec<u16> {
        let mut v = Vec::new();
        for g in self.regs.iter().filter(|g| g.hostid != h) {
            if !v.contains(&g.cntlid) {
                v.push(g.cntlid);
            }
        }
        v
    }
}

fn cntlids_of(regs: &[Registrant]) -> Vec<u16> {
    let mut v = Vec::new();
    for g in regs {
        if !v.contains(&g.cntlid) {
            v.push(g.cntlid);
        }
    }
    v
}

impl Ssd {
    fn rc(&self) -> &CtlRsv {
        &self.nvme.rsv.ctl[self.cix]
    }

    /// Host identity of a command arriving on queue `qid` of this controller.
    pub(crate) fn rsv_host_of(&self, qid: u16) -> u128 {
        let c = self.rc();
        c.qhost.borrow().get(qid as usize).copied().flatten().unwrap_or(c.host_id.get())
    }

    /// Is this command refused by a reservation?  (Called by the I/O path for commands that read or write media.)
    pub(crate) fn rsv_denies(&self, sqe: &Sqe) -> bool {
        let write = match sqe.op {
            Op::Write | Op::Trim | Op::Dsm | Op::WriteUncorrectable | Op::WriteZeroes | Op::Copy | Op::ZoneAppend => true,
            Op::Read | Op::Compare | Op::Verify => false,
            // KV 1.3 Figure 4: Reservation Conflict for Store, Delete (writes) and Retrieve (a read); not Exist or List
            Op::KvStore | Op::KvDelete => true,
            Op::KvRetrieve => false,
            // SLM 1.2 Figure 5: the memory namespace takes reservations; Memory Read reads, the others write
            Op::MemWrite | Op::MemFill | Op::MemCopy => true,
            Op::MemRead => false,
            // CP 1.2 Figure 15: the compute namespace takes reservations; a program may write
            Op::Execute => true,
            _ => return false,
        };
        self.rsv_conflicts(sqe.qid, sqe.nsid, write)
    }

    /// Would a reservation refuse a read of namespace `nsid` by the host of queue `qid`?  (A cross-namespace Copy's source.)
    pub(crate) fn rsv_read_denied(&self, qid: u16, nsid: u32) -> bool {
        self.rsv_conflicts(qid, nsid, false)
    }

    fn rsv_conflicts(&self, qid: u16, nsid: u32, write: bool) -> bool {
        let r = &self.nvme.rsv;
        let host = self.rsv_host_of(qid);
        let hit = r.ns.borrow().get(&nsid).is_some_and(|n| n.conflicts(host, self.cntlid, write));
        if hit {
            r.bump(|s| s.conflicts += 1);
        }
        hit
    }

    /// Marker taken when a command starts, for [`Ssd::rsv_aborted`].
    pub(crate) fn rsv_mark(&self) -> u64 {
        self.nvme.rsv.abort_seq.get()
    }

    /// Was this command's host aborted (Preempt and Abort) on its namespace since `mark` was taken?
    pub(crate) fn rsv_aborted(&self, sqe: &Sqe, mark: u64) -> bool {
        let r = &self.nvme.rsv;
        let now = r.abort_seq.get();
        if now == mark || !matches!(sqe.op, Op::Read | Op::Write | Op::Trim | Op::Dsm | Op::WriteUncorrectable | Op::WriteZeroes | Op::Compare | Op::Verify | Op::Copy | Op::ZoneAppend) {
            return false;
        }
        if now - mark > ABORT_RING as u64 {
            return true; // too many aborts to tell: be conservative
        }
        let host = self.rsv_host_of(sqe.qid);
        let a = r.aborted.borrow();
        (mark + 1..=now).any(|q| {
            let e = a[(q as usize) % ABORT_RING];
            e.0 == q && e.1 == sqe.nsid && e.2 == host
        })
    }

    /// Queue a notification of `kind` for each of the controllers `to` (those of the affected registrants).  This controller raises its
    /// event at once; for another one the event is raised by its own admin task, which this wakes.
    fn rsv_notify_to(&self, kind: u8, nsid: u32, to: &[u16]) {
        let r = &self.nvme.rsv;
        for &cn in to {
            let Some(ix) = crate::subsystem::cntlid_index(cn) else { continue };
            let c = &r.ctl[ix];
            if c.mask.get() & (1 << kind) != 0 {
                r.bump(|s| s.masked += 1);
                continue;
            }
            let mut l = c.log.borrow_mut();
            if l.len() >= MAX_LOG {
                continue;
            }
            l.push((kind, nsid));
            drop(l);
            c.log_count.set(c.log_count.get() + 1);
            r.bump(|s| s.notifications += 1);
            if ix == self.cix {
                self.raise_event(AET_IO_CMD_SET, AEI_RSV_LOG, LID_RSV_NOTIFY);
            } else {
                c.aen_due.set(true);
                c.wake.signal(());
            }
        }
    }

    /// This controller goes away: its registrations are removed as if each host had unregistered, with the release and notification that follows.
    #[allow(dead_code)] // `Presence` does this on drop; kept for an explicit call
    pub(crate) fn rsv_controller_gone(&self) {
        self.nvme.rsv.controller_gone(self.cntlid, self.cix);
    }

    /// Raise the event another controller queued for this one (called from the admin task).
    pub(crate) fn rsv_flush_aen(&self) {
        let c = self.rc();
        if c.aen_due.replace(false) && !c.log.borrow().is_empty() {
            self.raise_event(AET_IO_CMD_SET, AEI_RSV_LOG, LID_RSV_NOTIFY);
        }
    }

    /// Wait until another controller has a notification for this one.
    pub(crate) async fn rsv_wait_wake(&self) {
        self.nvme.rsv.wait_wake(self.cix).await;
    }

    /// Entries waiting in this controller's notification log.
    pub fn rsv_pending(&self) -> usize {
        self.rc().log.borrow().len()
    }

    /// Log page 80h: returns (and removes) the oldest entry; an empty log reads as a zero entry with the running count.
    pub(crate) fn rsv_log_into(&self, out: &mut [u8]) -> usize {
        let r = self.rc();
        let b = &mut out[..64];
        let first = {
            let mut l = r.log.borrow_mut();
            if l.is_empty() { None } else { Some(l.remove(0)) }
        };
        let remaining = r.log.borrow().len();
        b[0..8].copy_from_slice(&(r.log_count.get() - remaining as u64).to_le_bytes());
        if let Some((k, ns)) = first {
            b[8] = k;
            b[9] = remaining.min(255) as u8;
            b[12..16].copy_from_slice(&ns.to_le_bytes());
        }
        64
    }

    pub(crate) fn rsv_after_log(&self, rae: bool) {
        if !rae && self.rsv_pending() > 0 {
            self.raise_event(AET_IO_CMD_SET, AEI_RSV_LOG, LID_RSV_NOTIFY);
        }
    }

    pub(crate) fn rsv_forget_ns(&self, nsid: u32) {
        self.nvme.rsv.forget_ns(nsid);
    }

    // ---- features -----------------------------------------------------------------------------------------

    pub(crate) async fn admin_set_rsv_feature(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let r = &self.nvme.rsv;
        let c = self.rc();
        match (cmd.cdw10 & 0xFF) as u8 {
            FID_HOST_ID => {
                let n = if cmd.cdw11 & 1 != 0 { 16 } else { 8 };
                let b = match self
                    .admin_data_in_with(cmd.prp1, cmd.prp2, n, |d| {
                        let mut b = [0u8; 16];
                        b[..n].copy_from_slice(&d[..n]);
                        b
                    })
                    .await
                {
                    Ok(b) => b,
                    Err(s) => return (s, 0),
                };
                c.host_id.set(u128::from_le_bytes(b));
                (NvmeStatus::SUCCESS, 0)
            }
            FID_RSV_NOTIFY_MASK => {
                c.mask.set(cmd.cdw11 & 0xE);
                (NvmeStatus::SUCCESS, 0)
            }
            _ => {
                // Reservation Persistence: per namespace
                let mut m = r.ns.borrow_mut();
                if cmd.nsid == 0 || cmd.nsid == NSID_ALL || self.ns_io(cmd.nsid).is_none() {
                    return (NvmeStatus::INVALID_NAMESPACE, 0);
                }
                m.entry_or_default(cmd.nsid).ptpl = cmd.cdw11 & 1 != 0;
                (NvmeStatus::SUCCESS, 0)
            }
        }
    }

    pub(crate) async fn admin_get_rsv_feature(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let r = &self.nvme.rsv;
        let c = self.rc();
        match (cmd.cdw10 & 0xFF) as u8 {
            FID_HOST_ID => {
                let ex = cmd.cdw11 & 1 != 0;
                let b = c.host_id.get().to_le_bytes();
                let n = if ex { 16 } else { 8 };
                if !ex && c.host_id.get() >> 64 != 0 {
                    return (NvmeStatus::INVALID_FIELD, 0); // does not fit the 64 bit form
                }
                match self.admin_data_out(cmd.prp1, cmd.prp2, &b[..n]).await {
                    Ok(()) => (NvmeStatus::SUCCESS, 0),
                    Err(s) => (s, 0),
                }
            }
            FID_RSV_NOTIFY_MASK => (NvmeStatus::SUCCESS, c.mask.get()),
            _ => {
                if cmd.nsid == 0 || cmd.nsid == NSID_ALL || self.ns_io(cmd.nsid).is_none() {
                    return (NvmeStatus::INVALID_NAMESPACE, 0);
                }
                (NvmeStatus::SUCCESS, r.ns.borrow().get(&cmd.nsid).map_or(0, |n| u32::from(n.ptpl)))
            }
        }
    }

    // ---- commands -----------------------------------------------------------------------------------------

    pub(crate) fn is_rsv_op(op: Op) -> bool {
        matches!(op, Op::RsvRegister | Op::RsvReport | Op::RsvAcquire | Op::RsvRelease)
    }

    /// Execute a reservation command.  Returns (status, completion time).
    pub(crate) async fn do_rsv(&self, id: usize, sqe: &Sqe) -> (Status, u64) {
        let now = crate::time::now_ns();
        let invalid = |s: NvmeStatus| (Status::Other(s), now);
        // an attached NVM namespace, or one without LBAs: the key-value namespace takes reservations too (KV 1.3 Figure 5), and so do the
        // compute and SLM namespaces
        use crate::ns::NsKind;
        let ok = match self.ns_kind(sqe.nsid) {
            Some(NsKind::Nvm) => self.ns_io(sqe.nsid).is_some(),
            Some(NsKind::Kv) => cfg!(feature = "kv"),
            Some(NsKind::Compute | NsKind::Memory) => cfg!(feature = "cs"),
            _ => false,
        };
        if !ok {
            return invalid(NvmeStatus::INVALID_NAMESPACE);
        }
        let cdw10 = sqe.cdw[10];
        // data in
        let want = match sqe.op {
            Op::RsvRegister | Op::RsvAcquire => 16,
            Op::RsvRelease => 8,
            _ => 0,
        };
        let mut data = [0u8; 16];
        if want > 0 {
            let pages = match self.sqe_pages(sqe, want).await {
                Ok(p) => p,
                Err(s) => return (s, now),
            };
            if self.dma.transfer(DMA_CH_H2D, &pages.descs_in(0, want, self.buf_dev(id))).await.is_err() {
                return (Status::DmaError, now);
            }
            let m = self.mem.borrow();
            data[..want].copy_from_slice(&m.dev[self.buf_off(id)..self.buf_off(id) + want]);
        }
        let host = self.rsv_host_of(sqe.qid);
        let r = &self.nvme.rsv;
        let iekey = cdw10 >> 3 & 1 != 0;
        let res = match sqe.op {
            Op::RsvRegister => self.rsv_do_register(sqe.nsid, host, cdw10, iekey, le64(&data, 0), le64(&data, 8)),
            Op::RsvAcquire => self.rsv_do_acquire(sqe.nsid, host, cdw10, iekey, le64(&data, 0), le64(&data, 8)),
            Op::RsvRelease => self.rsv_do_release(sqe.nsid, host, cdw10, iekey, le64(&data, 0)),
            _ => return self.rsv_do_report(id, sqe, host).await,
        };
        let _ = r;
        match res {
            Ok(()) => (Status::Success, crate::time::now_ns()),
            Err(s) => {
                if s == NvmeStatus::RESERVATION_CONFLICT {
                    r.bump(|st| st.conflicts += 1);
                }
                invalid(s)
            }
        }
    }

    fn rsv_do_register(&self, nsid: u32, host: u128, cdw10: u32, iekey: bool, crkey: u64, nrkey: u64) -> Result<(), NvmeStatus> {
        let r = &self.nvme.rsv;
        let cn = self.cntlid;
        let cptpl = cdw10 >> 30;
        if cptpl == 1 {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let mut note: Option<(u8, Vec<u16>)> = None;
        let mut all = r.ns.borrow_mut();
        let n = all.entry_or_default(nsid);
        match cdw10 & 7 {
            0 => match n.pos(host, cn) {
                Some(i) if n.regs[i].key == nrkey => {}
                Some(i) if iekey => n.regs[i].key = nrkey,
                Some(_) => return Err(NvmeStatus::RESERVATION_CONFLICT),
                None if n.regs.len() >= MAX_REGISTRANTS => return Err(NvmeStatus::CAPACITY_EXCEEDED),
                None => {
                    n.regs.push(Registrant { hostid: host, cntlid: cn, key: nrkey });
                }
            },
            1 => {
                let i = n.pos(host, cn).ok_or(NvmeStatus::RESERVATION_CONFLICT)?;
                if !iekey && n.regs[i].key != crkey {
                    return Err(NvmeStatus::RESERVATION_CONFLICT);
                }
                let was_holder = n.holds(host);
                n.regs.remove(i);
                let ar = is_ar(n.rtype);
                // the reservation ends when its holder has no registration left, or the last registrant of an all-registrants one leaves
                if n.rtype != 0 && (n.regs.is_empty() || (!ar && was_holder && !n.registered(host))) {
                    let others = !n.regs.is_empty() && n.rtype >= RT_WE_RO;
                    n.release();
                    if others {
                        note = Some((NOTE_RES_RELEASED, n.others_cntlids(host)));
                    }
                }
            }
            2 => {
                let i = n.pos(host, cn).ok_or(NvmeStatus::RESERVATION_CONFLICT)?;
                if !iekey && n.regs[i].key != crkey {
                    return Err(NvmeStatus::RESERVATION_CONFLICT);
                }
                n.regs[i].key = nrkey;
            }
            _ => return Err(NvmeStatus::INVALID_FIELD),
        }
        match cptpl {
            2 => n.ptpl = false,
            3 => n.ptpl = true,
            _ => {}
        }
        n.gen = n.gen.wrapping_add(1);
        drop(all);
        r.bump(|s| s.registers += 1);
        if let Some((k, to)) = note {
            self.rsv_notify_to(k, nsid, &to);
        }
        Ok(())
    }

    fn rsv_do_acquire(&self, nsid: u32, host: u128, cdw10: u32, iekey: bool, crkey: u64, prkey: u64) -> Result<(), NvmeStatus> {
        let r = &self.nvme.rsv;
        let cn = self.cntlid;
        let rtype = (cdw10 >> 8) as u8;
        let act = cdw10 & 7;
        if act > 2 || !(1..=6).contains(&rtype) {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let mut notes: Vec<(u8, Vec<u16>)> = Vec::new();
        let mut aborted: Vec<u128> = Vec::new();
        {
            let mut all = r.ns.borrow_mut();
            let n = all.entry_or_default(nsid);
            let i = n.pos(host, cn).ok_or(NvmeStatus::RESERVATION_CONFLICT)?;
            if !iekey && n.regs[i].key != crkey {
                return Err(NvmeStatus::RESERVATION_CONFLICT);
            }
            if act == 0 {
                if n.rtype != 0 {
                    if n.holds(host) && n.rtype == rtype {
                        return Ok(());
                    }
                    return Err(NvmeStatus::RESERVATION_CONFLICT);
                }
                n.rtype = rtype;
                n.holder = if is_ar(rtype) { None } else { Some(host) };
                r.bump(|s| s.acquires += 1);
            } else {
                let all_regs = n.rtype != 0 && is_ar(n.rtype) && prkey == 0;
                let mut lost: SmallVec<Registrant, MAX_REGISTRANTS> = SmallVec::new();
                for g in n.regs.iter().filter(|g| g.hostid != host && (all_regs || g.key == prkey)) {
                    lost.push(*g);
                }
                if !all_regs && lost.is_empty() && !n.regs.iter().any(|g| g.key == prkey && g.hostid == host) {
                    return Err(NvmeStatus::RESERVATION_CONFLICT);
                }
                let old_type = n.rtype;
                let old_holder = n.holder;
                let holder_lost = old_type != 0 && !is_ar(old_type) && old_holder.is_some_and(|h| lost.iter().any(|g| g.hostid == h));
                let type_changed = old_type != 0 && old_type != rtype;
                // reservation preempted: the previous holder lost it (even without losing its registration)
                let mut res_to: Option<Vec<u16>> = None;
                if old_type != 0 && !is_ar(old_type) && old_holder != Some(host) {
                    let hr: Vec<Registrant> = n.regs.iter().filter(|g| Some(g.hostid) == old_holder).copied().collect();
                    res_to = Some(cntlids_of(&hr));
                }
                let others_before = n.others_cntlids(host);
                let lost_ids: Vec<u128> = lost.iter().map(|g| g.hostid).collect();
                n.regs.retain(|g| !lost.iter().any(|l| l.hostid == g.hostid && l.cntlid == g.cntlid));
                if res_to.is_none() && old_type != 0 && type_changed && !holder_lost {
                    res_to = Some(others_before);
                }
                if let Some(to) = res_to {
                    notes.push((NOTE_RES_PREEMPTED, to));
                }
                if !lost.is_empty() {
                    notes.push((NOTE_REG_PREEMPTED, cntlids_of(&lost)));
                }
                if act == 2 {
                    for h in lost_ids {
                        if !aborted.contains(&h) {
                            aborted.push(h);
                        }
                    }
                }
                n.rtype = rtype;
                n.holder = if is_ar(rtype) { None } else { Some(host) };
                r.bump(|s| {
                    s.preempts += 1;
                    s.aborts += u64::from(act == 2);
                });
            }
            n.gen = n.gen.wrapping_add(1);
        }
        for h in aborted {
            r.note_abort(nsid, h);
        }
        for (k, to) in notes {
            self.rsv_notify_to(k, nsid, &to);
        }
        Ok(())
    }

    fn rsv_do_release(&self, nsid: u32, host: u128, cdw10: u32, iekey: bool, crkey: u64) -> Result<(), NvmeStatus> {
        let r = &self.nvme.rsv;
        let cn = self.cntlid;
        let rtype = (cdw10 >> 8) as u8;
        let act = cdw10 & 7;
        if act > 1 {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let mut note: Option<(u8, Vec<u16>)> = None;
        {
            let mut all = r.ns.borrow_mut();
            let n = all.entry_or_default(nsid);
            let i = n.pos(host, cn).ok_or(NvmeStatus::RESERVATION_CONFLICT)?;
            if !iekey && n.regs[i].key != crkey {
                return Err(NvmeStatus::RESERVATION_CONFLICT);
            }
            if act == 1 {
                let to = n.others_cntlids(host);
                n.regs.clear();
                n.release();
                if !to.is_empty() {
                    note = Some((NOTE_REG_PREEMPTED, to));
                }
                r.bump(|s| s.clears += 1);
            } else {
                if n.rtype == 0 || !n.holds(host) {
                    return Ok(()); // nothing to release / not the holder
                }
                if rtype != n.rtype {
                    return Err(NvmeStatus::INVALID_FIELD);
                }
                let to = n.others_cntlids(host);
                let t = n.rtype;
                n.release();
                if !to.is_empty() && t >= RT_WE_RO {
                    note = Some((NOTE_RES_RELEASED, to));
                }
                r.bump(|s| s.releases += 1);
            }
            n.gen = n.gen.wrapping_add(1);
        }
        if let Some((k, to)) = note {
            self.rsv_notify_to(k, nsid, &to);
        }
        Ok(())
    }

    async fn rsv_do_report(&self, id: usize, sqe: &Sqe, _host: u128) -> (Status, u64) {
        let now = crate::time::now_ns();
        let ext = sqe.cdw[11] & 1 != 0;
        let want = (u64::from(sqe.cdw[10]) + 1) * 4;
        if want > PAGE_SIZE as u64 {
            return (Status::Other(NvmeStatus::INVALID_FIELD), now);
        }
        let (hdr, esz) = if ext { (64, 64) } else { (24, 24) };
        // the report is written straight into the worker's staging buffer (no clone of the state, no temporary buffer)
        {
            let all = self.nvme.rsv.ns.borrow();
            let empty;
            let n = match all.get(&sqe.nsid) {
                Some(n) => n,
                None => {
                    empty = NsRsv::default();
                    &empty
                }
            };
            let total = hdr + esz * n.regs.len();
            let mut m = self.mem.borrow_mut();
            let o = self.buf_off(id);
            let b = &mut m.dev[o..o + total.max(want as usize)]; // the rest of the requested length reads as zeros
            b.fill(0);
            b[0..4].copy_from_slice(&n.gen.to_le_bytes());
            b[4] = n.rtype;
            b[5..7].copy_from_slice(&(n.regs.len() as u16).to_le_bytes());
            b[9] = u8::from(n.ptpl);
            for (i, g) in n.regs.iter().enumerate() {
                let o = hdr + i * esz;
                // CNTLID (bytes o..o+2), RCSTS bit 0, then the key and the host id
                b[o..o + 2].copy_from_slice(&g.cntlid.to_le_bytes());
                b[o + 2] = u8::from(n.holds(g.hostid));
                if ext {
                    b[o + 8..o + 16].copy_from_slice(&g.key.to_le_bytes());
                    b[o + 16..o + 32].copy_from_slice(&g.hostid.to_le_bytes());
                } else {
                    b[o + 8..o + 16].copy_from_slice(&(g.hostid as u64).to_le_bytes());
                    b[o + 16..o + 24].copy_from_slice(&g.key.to_le_bytes());
                }
            }
        }
        let pages = match self.sqe_pages(sqe, want as usize).await {
            Ok(p) => p,
            Err(s) => return (s, now),
        };
        if self.dma.transfer(DMA_CH_D2H, &pages.descs_out(0, want as usize, self.buf_dev(id))).await.is_err() {
            return (Status::DmaError, now);
        }
        self.nvme.rsv.bump(|s| s.reports += 1);
        (Status::Success, crate::time::now_ns())
    }

    // ---- host API -----------------------------------------------------------------------------------------

    /// Commands arriving on I/O queue `qid` belong to host `hostid` (`None` = back to the Host Identifier feature).
    pub fn rsv_bind_queue(&self, qid: u16, hostid: Option<u128>) {
        self.rc().qhost.borrow_mut()[qid as usize] = hostid;
    }

    /// The controller's own view of a namespace's reservation state.
    pub fn rsv_state(&self, nsid: u32) -> Option<NsRsv> {
        self.nvme.rsv.ns.borrow().get(&nsid).cloned()
    }

    /// Namespaces that have reservation state.
    pub fn rsv_nsids(&self) -> Vec<u32> {
        let t = self.nvme.rsv.ns.borrow();
        (0..RSV_NS_SLOTS as u32).filter(|n| t.get(n).is_some()).collect()
    }

    pub fn rsv_stats(&self) -> RsvStats {
        self.nvme.rsv.stats.get()
    }

    fn rsv_buf(&self) -> u64 {
        let r = &self.nvme.rsv;
        if r.buf.get() == 0 {
            r.buf.set(self.host_alloc(PAGE_SIZE));
        }
        r.buf.get()
    }

    async fn rsv_cmd(&self, qid: u16, op: Op, nsid: u32, cdw10: u32, cdw11: u32, data: &[u8]) -> Status {
        let buf = self.rsv_buf();
        self.host_copy_in(buf, data);
        let mut c = [0u32; 16];
        c[10] = cdw10;
        c[11] = cdw11;
        loop {
            match self.submit_raw(qid, op, nsid, 0, 0, buf, c) {
                Ok(t) => return self.wait(t).await.status,
                Err(HostError::QueueFull) => crate::time::sleep_ns(1000).await,
                Err(_) => return Status::InvalidField,
            }
        }
    }

    /// Reservation Register on queue `qid`.  `action`: 0 register, 1 unregister, 2 replace.
    #[allow(clippy::too_many_arguments)] // the arguments are the fields of the wire format / command
    pub async fn rsv_register(&self, qid: u16, nsid: u32, action: u8, iekey: bool, cptpl: u8, crkey: u64, nrkey: u64) -> Status {
        let mut d = [0u8; 16];
        d[0..8].copy_from_slice(&crkey.to_le_bytes());
        d[8..16].copy_from_slice(&nrkey.to_le_bytes());
        self.rsv_cmd(qid, Op::RsvRegister, nsid, u32::from(action) | u32::from(iekey) << 3 | u32::from(cptpl) << 30, 0, &d).await
    }

    /// Reservation Acquire.  `action`: 0 acquire, 1 preempt, 2 preempt and abort.
    #[allow(clippy::too_many_arguments)] // the arguments are the fields of the wire format / command
    pub async fn rsv_acquire(&self, qid: u16, nsid: u32, action: u8, rtype: u8, iekey: bool, crkey: u64, prkey: u64) -> Status {
        let mut d = [0u8; 16];
        d[0..8].copy_from_slice(&crkey.to_le_bytes());
        d[8..16].copy_from_slice(&prkey.to_le_bytes());
        self.rsv_cmd(qid, Op::RsvAcquire, nsid, u32::from(action) | u32::from(iekey) << 3 | u32::from(rtype) << 8, 0, &d).await
    }

    /// Reservation Release.  `action`: 0 release, 1 clear.
    pub async fn rsv_release(&self, qid: u16, nsid: u32, action: u8, rtype: u8, iekey: bool, crkey: u64) -> Status {
        self.rsv_cmd(qid, Op::RsvRelease, nsid, u32::from(action) | u32::from(iekey) << 3 | u32::from(rtype) << 8, 0, &crkey.to_le_bytes()).await
    }

    #[cfg(feature = "host")]
    /// Reservation Report (`extended`: 128-bit host identifiers).
    pub async fn rsv_report(&self, qid: u16, nsid: u32, extended: bool) -> Result<RsvReport, Status> {
        let buf = self.rsv_buf();
        self.host_fill(buf, PAGE_SIZE, 0);
        let mut c = [0u32; 16];
        c[10] = (PAGE_SIZE / 4 - 1) as u32;
        c[11] = u32::from(extended);
        let st = loop {
            match self.submit_raw(qid, Op::RsvReport, nsid, 0, 0, buf, c) {
                Ok(t) => break self.wait(t).await.status,
                Err(HostError::QueueFull) => crate::time::sleep_ns(1000).await,
                Err(_) => return Err(Status::InvalidField),
            }
        };
        if st != Status::Success {
            return Err(st);
        }
        let b = self.host_copy_out(buf, PAGE_SIZE);
        let regctl = u16::from_le_bytes([b[5], b[6]]);
        let (hdr, esz) = if extended { (64, 64) } else { (24, 24) };
        let mut entries = Vec::new();
        for i in 0..regctl as usize {
            let o = hdr + i * esz;
            if o + esz > b.len() {
                break;
            }
            let (hostid, rkey) = if extended {
                (crate::util::bytes::get_u128(&b, o + 16), le64(&b, o + 8))
            } else {
                (u128::from(le64(&b, o + 8)), le64(&b, o + 16))
            };
            entries.push(RsvReportEntry { cntlid: u16::from_le_bytes([b[o], b[o + 1]]), holds: b[o + 2] & 1 != 0, hostid, rkey });
        }
        self.nvme.rsv.bump(|_| {});
        Ok(RsvReport { gen: get_u32(&b, 0), rtype: b[4], regctl, ptpl: b[9] & 1 != 0, entries })
    }

    #[cfg(feature = "host")]
    /// Set Features 81h with a host identifier (`wide`: the 16 byte form).
    pub async fn set_host_id(&self, id: u128, wide: bool) -> NvmeStatus {
        let buf = self.admin_buf();
        self.host_copy_in(buf, &id.to_le_bytes());
        let cmd = AdminCmd { prp1: buf, ..AdminCmd::set_features(FID_HOST_ID, u32::from(wide), false) };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    /// Set Features 82h.
    pub async fn set_rsv_notify_mask(&self, mask: u32) -> NvmeStatus {
        self.set_feature(FID_RSV_NOTIFY_MASK, mask).await.status
    }

    #[cfg(feature = "host")]
    /// Set Features 83h for namespace `nsid`.
    pub async fn set_rsv_persistence(&self, nsid: u32, ptpl: bool) -> NvmeStatus {
        let cmd = AdminCmd { nsid, ..AdminCmd::set_features(FID_RSV_PERSIST, u32::from(ptpl), false) };
        self.admin(cmd).await.status
    }

    /// Read the next Reservation Notification log entry (removes it).
    pub async fn rsv_notification(&self, rae: bool) -> Result<RsvNotification, NvmeStatus> {
        let b = self.get_log_page(LID_RSV_NOTIFY, 64, rae).await?;
        Ok(RsvNotification { count: le64(&b, 0), kind: b[8], available: b[9], nsid: get_u32(&b, 12) })
    }
}
