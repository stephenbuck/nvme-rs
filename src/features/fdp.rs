//! Flexible Data Placement (TP4146, NVMe 2.1): the host steers writes into **reclaim units** so data of similar lifetime shares
//! flash blocks and garbage collection has little to copy.
//!
//! Layouts used here come from the Linux kernel FDP patch (`nvme.h`), libnvme and the SPDK header (config descriptor, RUH
//! status, statistics, events, FID / LID / opcode numbers, placement-handle list in Namespace Management Create at 392 / 512);
//! none is checked against the specification text.  Where those sources did not say, the choice is marked **(assumed)**.
//!
//! **Model**
//! * One Endurance Group (id 1).  Two configurations (Get Log Page 20h): 0 = 2 reclaim groups (one per NAND channel), 4 reclaim
//!   unit handles, initially isolated; 1 = 1 reclaim group, 2 handles, persistently isolated.  RGIF 1 / 0.
//! * A **reclaim unit** is one block on each die of its reclaim group (nominal size = dies x pages-per-block x 4 KiB).  Each
//!   handle keeps one open block per die (`Ftl::wp_ruh`); a write with a placement identifier goes to its handle and reclaim group,
//!   round robin over the group's dies.  Garbage collection is *initially isolated* (survivors share the common GC stream) or
//!   *persistently isolated* (survivors stay in their handle's own stream).
//! * **Feature 1Dh** (FDP: FDPE bit 0, FDPCIDX bits 15:8, ENDGID bits 31:16) can change only while no namespace exists.
//!   **Feature 1Eh** (FDP Events: PHNDL CDW11 15:0, NOET 23:16, FDPEE CDW12 bit 0, event type list in the data buffer) selects the
//!   events a namespace's handle reports.  Events: host 00h RU not written to capacity, 01h RU time limit exceeded (never raised),
//!   02h controller reset modified RUH (never raised), 03h invalid placement identifier; controller 80h media reallocated
//!   (never raised), 81h implicitly modified RUH (raised when a reclaim unit fills and the handle moves on).
//! * Writes: CDW12 DTYPE (bits 23:20) = 2, placement identifier in CDW13 bits 31:16 = (RG << (16 - RGIF)) | placement handle.
//!   DTYPE 0 uses placement handle 0 and any group.  An invalid identifier is not an error: handle 0 is used and event 03h logged.
//!   With FDP enabled the Streams directive is off (DTYPE 1 is Invalid Field); with FDP off DTYPE 2 is Invalid Field.
//! * **Namespace Management Create** with FDP enabled: NPHNDLS (u16 at 392, 0 = all handles) and PHNDL[] (u16 at 512) list the
//!   handles (RUH ids) the namespace may use; placement handle *n* of the namespace is entry *n*.  ENDGID may be 0 or 1.
//! * **I/O Management Receive** (opcode 12h, MO 01h Reclaim Unit Handle Status): header 14 reserved bytes + NRUHSD u16, then
//!   32-byte descriptors {PID u16, RUHID u16, EARUTR u32, RUAMW u64, 16 reserved} per (placement handle, reclaim group); RUAMW =
//!   blocks left in the reclaim unit.  **I/O Management Send** (opcode 1Dh, MO 01h Reclaim Unit Handle Update): the data is a
//!   list of placement identifiers, count = MOS bits 31:16 plus 1 **(assumed)**; each named handle/group closes its open blocks.
//! * Logs (LSI = Endurance Group id, in CDW11 bits 31:16): 20h configurations, 21h reclaim unit handle usage, 22h statistics
//!   (HBMW, MBMW, MBE as 128-bit byte counts), 23h events (LSP bit 0: 1 = host events, 0 = controller events; 16 kept, oldest dropped).
//!
//! **Not modelled**: reclaim unit time limits, namespace deallocation hints beyond Dataset Management, FDP in Copy, saved
//! (non-volatile) feature values (the enable and the configuration survive a controller reset but not a power cycle), per-handle
//! endurance, Async Event notices for FDP events, the 2.1 "namespace in several groups" forms.

use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::dma_drv::{DMA_CH_D2H, DMA_CH_H2D};
use crate::ftl::MAX_RUH;
use crate::ns::{ns_slot, NS_SLOTS};
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::{Op, Sqe, Status};

pub const FID_FDP: u8 = 0x1D;
pub const FID_FDP_EVENTS: u8 = 0x1E;
pub const LID_FDP_CONFIGS: u8 = 0x20;
pub const LID_FDP_RUH_USAGE: u8 = 0x21;
pub const LID_FDP_STATS: u8 = 0x22;
pub const LID_FDP_EVENTS: u8 = 0x23;
pub const OP_IO_MGMT_RECV: u8 = 0x12;
pub const OP_IO_MGMT_SEND: u8 = 0x1D;
/// CTRATT bit 19: FDP supported.
pub const CTRATT_FDPS: u32 = 1 << 19;
/// Write directive type for data placement.
pub const DT_PLACEMENT: u32 = 2;

pub const MO_RUH_STATUS: u32 = 1;
pub const MO_RUH_UPDATE: u32 = 1;

pub const EV_RU_NOT_WRITTEN: u8 = 0x00;
pub const EV_RU_TIME_LIMIT: u8 = 0x01;
pub const EV_RESET_MODIFIED_RUH: u8 = 0x02;
pub const EV_INVALID_PID: u8 = 0x03;
pub const EV_MEDIA_REALLOCATED: u8 = 0x80;
pub const EV_IMPLICIT_RUH: u8 = 0x81;
const EVENT_TYPES: [u8; 6] = [EV_RU_NOT_WRITTEN, EV_RU_TIME_LIMIT, EV_RESET_MODIFIED_RUH, EV_INVALID_PID, EV_MEDIA_REALLOCATED, EV_IMPLICIT_RUH];
const EVENTS_KEPT: usize = 16;

pub const RUHT_INITIALLY_ISOLATED: u8 = 1;
pub const RUHT_PERSISTENTLY_ISOLATED: u8 = 2;
pub const RUHA_UNUSED: u8 = 0;
pub const RUHA_HOST_SPECIFIED: u8 = 1;
pub const RUHA_CTRL_SPECIFIED: u8 = 2;

/// One FDP configuration.
#[derive(Debug)]
pub struct FdpConfig {
    pub nrg: u32,
    pub nruh: u16,
    pub rgif: u8,
    pub persistent: bool,
}

pub const CONFIGS: [FdpConfig; 2] = [
    FdpConfig { nrg: NUM_CHANNELS as u32, nruh: 4, rgif: 1, persistent: false },
    FdpConfig { nrg: 1, nruh: 2, rgif: 0, persistent: true },
];

const _: () = assert!(CONFIGS[0].nruh as usize <= MAX_RUH && NUM_DIES.is_multiple_of(NUM_CHANNELS));

impl FdpConfig {
    #[must_use]
    pub const fn dies_per_rg(&self) -> usize {
        NUM_DIES / self.nrg as usize
    }
    /// Reclaim unit nominal size in logical blocks.
    #[must_use]
    pub const fn ru_blocks(&self) -> u64 {
        (self.dies_per_rg() * PAGES_PER_BLOCK) as u64
    }
    #[must_use]
    pub const fn ruht(&self) -> u8 {
        if self.persistent { RUHT_PERSISTENTLY_ISOLATED } else { RUHT_INITIALLY_ISOLATED }
    }
    fn pid(&self, rg: usize, ph: usize) -> u16 {
        ((rg as u16) << (16 - u32::from(self.rgif))) | ph as u16
    }
}

#[derive(Clone, Copy, Default)]
struct FdpEvent {
    ty: u8,
    flags: u8,
    pid: u16,
    ts: u64,
    nsid: u32,
    rg: u16,
    ruh: u8,
}

pub struct FdpState {
    enabled: Cell<bool>,
    idx: Cell<u8>,
    /// Per namespace slot: number of placement handles and the RUH id of each.
    nph: RefCell<[u8; NS_SLOTS]>,
    ruh_of: RefCell<[[u8; MAX_RUH]; NS_SLOTS]>,
    /// Enabled event types per (namespace slot, handle): bit n of `EVENT_TYPES[n]`.
    ev_en: RefCell<[[u8; MAX_RUH]; NS_SLOTS]>,
    events: RefCell<[FdpEvent; EVENTS_KEPT]>,
    nev: Cell<usize>,
    /// Which handles have been named by a write (usage attribute).
    used_host: Cell<u8>,
    used_ctrl: Cell<u8>,
    /// Writes that carried an invalid placement identifier.
    pub invalid_pids: Cell<u64>,
}

impl core::fmt::Debug for FdpState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("FdpState").finish_non_exhaustive()
    }
}

impl Default for FdpState {
    fn default() -> Self {
        Self::new()
    }
}

impl FdpState {
    #[must_use]
    pub fn new() -> Self {
        FdpState {
            enabled: Cell::new(false),
            idx: Cell::new(0),
            nph: RefCell::new([0; NS_SLOTS]),
            ruh_of: RefCell::new([[0; MAX_RUH]; NS_SLOTS]),
            ev_en: RefCell::new([[0; MAX_RUH]; NS_SLOTS]),
            events: RefCell::new([FdpEvent::default(); EVENTS_KEPT]),
            nev: Cell::new(0),
            used_host: Cell::new(0),
            used_ctrl: Cell::new(0),
            invalid_pids: Cell::new(0),
        }
    }
    pub fn enabled(&self) -> bool {
        self.enabled.get()
    }
    pub fn config(&self) -> &'static FdpConfig {
        &CONFIGS[self.idx.get() as usize]
    }
    pub(crate) fn forget_ns(&self, nsid: u32) {
        if let Some(k) = ns_slot(nsid) {
            self.nph.borrow_mut()[k] = 0;
            self.ruh_of.borrow_mut()[k] = [0; MAX_RUH];
            self.ev_en.borrow_mut()[k] = [0; MAX_RUH];
        }
    }
    fn push(&self, e: FdpEvent) {
        let mut ev = self.events.borrow_mut();
        let n = self.nev.get();
        if n < EVENTS_KEPT {
            ev[n] = e;
            self.nev.set(n + 1);
        } else {
            ev.copy_within(1.., 0);
            ev[EVENTS_KEPT - 1] = e;
        }
    }
}

fn ev_bit(ty: u8) -> Option<u8> {
    EVENT_TYPES.iter().position(|&t| t == ty).map(|p| 1 << p)
}

/// Where a write goes: handle and the dies of its reclaim group.
#[derive(Clone, Copy)]
pub(crate) struct Place {
    pub ruh: usize,
    pub first_die: usize,
    pub ndies: usize,
}

impl Ssd {
    /// Does any managed namespace exist?  (The FDP configuration can change only while none does.)
    pub(crate) fn ns_any_allocated(&self) -> bool {
        // the NVM namespaces (one look at the table): the key-value and zoned ones keep no placement handles
        if self.nvme.version < crate::nvme::NvmeVersion::V2_0 {
            return true; // before 2.0 NSID 1 is always there
        }
        let nn = num_namespaces(self.nvme.version);
        self.ns.list().iter().any(|e| e.nsid <= nn)
    }
}

impl Ssd {
    /// Is a write DTYPE acceptable?  (Streams are off while FDP is on, placement is off while FDP is off.)
    pub(crate) fn fdp_dtype_ok(&self, dtype: u32) -> bool {
        match dtype {
            DT_PLACEMENT => cfg!(feature = "fdp") && self.nvme.fdp.enabled(),
            1 => !(cfg!(feature = "fdp") && self.nvme.fdp.enabled()),
            _ => true,
        }
    }

    /// Placement of a write command (None = FDP off).  Logs the invalid-identifier event.
    pub(crate) fn fdp_place(&self, sqe: &Sqe) -> Option<Place> {
        let f = &self.nvme.fdp;
        if !cfg!(feature = "fdp") || !f.enabled() || sqe.op != Op::Write {
            return None;
        }
        let cfg = f.config();
        let dtype = (sqe.cdw[12] >> 20) & 0xF;
        let k = ns_slot(sqe.nsid)?;
        let nph = f.nph.borrow()[k].max(1) as usize;
        let ruh_of = f.ruh_of.borrow()[k];
        let whole = Place { ruh: ruh_of[0] as usize, first_die: 0, ndies: NUM_DIES };
        if dtype != DT_PLACEMENT {
            return Some(whole);
        }
        let pid = (sqe.cdw[13] >> 16) as u16;
        let rgbits = 16 - u32::from(cfg.rgif);
        let (rg, ph) = ((u32::from(pid) >> rgbits) as usize, (u32::from(pid) & ((1u32 << rgbits) - 1)) as usize);
        if rg >= cfg.nrg as usize || ph >= nph {
            f.invalid_pids.set(f.invalid_pids.get() + 1);
            if f.ev_en.borrow()[k][0] & ev_bit(EV_INVALID_PID).expect("a defined event type") != 0 {
                f.push(FdpEvent { ty: EV_INVALID_PID, flags: 0b011, pid, ts: now_ts(), nsid: sqe.nsid, rg: 0, ruh: 0 });
            }
            return Some(whole);
        }
        let h = ruh_of[ph] as usize;
        f.used_host.set(f.used_host.get() | 1 << h);
        let dpg = cfg.dies_per_rg();
        Some(Place { ruh: h, first_die: rg * dpg, ndies: dpg })
    }

}

fn now_ts() -> u64 {
    crate::time::now_ns() / 1_000_000 // milliseconds, as the timestamp feature counts
}

// ---- Set / Get Features 1Dh, 1Eh ----------------------------------------------------------------------------------------

impl Ssd {
    pub(crate) fn admin_set_fdp(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let v = cmd.cdw11;
        let (en, idx, eg) = (v & 1 != 0, (v >> 8) as u8, (v >> 16) as u16);
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        if v & 0xFE != 0 || eg != crate::idlists::ENDURANCE_GROUP_ID || idx as usize >= CONFIGS.len() {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let f = &self.nvme.fdp;
        if (en != f.enabled.get() || idx != f.idx.get()) && self.ns_any_allocated() {
            return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0); // only while the group holds no namespace
        }
        f.enabled.set(en);
        f.idx.set(idx);
        self.ftl.get().fdp_configure(en.then(|| CONFIGS[idx as usize].persistent));
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) fn admin_get_fdp(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let sel = (cmd.cdw10 >> 8) & 7;
        if sel > 3 || (cmd.cdw11 >> 16) as u16 != crate::idlists::ENDURANCE_GROUP_ID {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let f = &self.nvme.fdp;
        (NvmeStatus::SUCCESS, match sel {
            0 => u32::from(f.enabled.get()) | u32::from(f.idx.get()) << 8,
            3 => 0b100,
            _ => 0,
        })
    }

    pub(crate) async fn admin_set_fdp_events(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let f = &self.nvme.fdp;
        let (ph, noet, on) = ((cmd.cdw11 & 0xFFFF) as usize, (cmd.cdw11 >> 16 & 0xFF) as usize, cmd.cdw12 & 1 != 0);
        let Some(k) = ns_slot(cmd.nsid).filter(|_| f.enabled() && self.ns.get(cmd.nsid).is_some()) else {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        };
        if ph >= f.nph.borrow()[k].max(1) as usize || noet == 0 || noet > EVENT_TYPES.len() {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let mask = match self
            .admin_data_in_with(cmd.prp1, cmd.prp2, noet, |d| {
                let mut m = 0u8;
                for &t in d {
                    m |= ev_bit(t)?; // an unknown type
                }
                Some(m)
            })
            .await
        {
            Ok(Some(m)) => m,
            Ok(None) => return (NvmeStatus::INVALID_FIELD, 0),
            Err(s) => return (s, 0),
        };
        let mut e = f.ev_en.borrow_mut();
        if on {
            e[k][ph] |= mask;
        } else {
            e[k][ph] &= !mask;
        }
        (NvmeStatus::SUCCESS, 0)
    }

    /// Get Features 1Eh: one 4-byte descriptor {event type, attributes (bit 0 = enabled), 2 reserved} per supported type;
    /// DW0 = number of descriptors.
    pub(crate) async fn admin_get_fdp_events(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let f = &self.nvme.fdp;
        if !f.enabled() {
            return (NvmeStatus::SUCCESS, 0); // FDP off: no event descriptors
        }
        let (ph, noet) = ((cmd.cdw11 & 0xFFFF) as usize, (cmd.cdw11 >> 16 & 0xFF) as usize);
        let Some(k) = ns_slot(cmd.nsid).filter(|_| f.enabled() && self.ns.get(cmd.nsid).is_some()) else {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        };
        if ph >= f.nph.borrow()[k].max(1) as usize {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let n = noet.min(EVENT_TYPES.len());
        let en = f.ev_en.borrow()[k][ph];
        let r = self
            .admin_page_out(cmd.prp1, cmd.prp2, |w| {
                for &t in &EVENT_TYPES[..n] {
                    w.bytes(&[t, u8::from(en & ev_bit(t).expect("t is from EVENT_TYPES") != 0), 0, 0]);
                }
                Ok(())
            })
            .await;
        match r {
            Ok(()) => (NvmeStatus::SUCCESS, n as u32),
            Err(s) => (s, 0),
        }
    }
}

// ---- Namespace placement handles -----------------------------------------------------------------------------------------

impl Ssd {
    /// Namespace Management Create: validate and (for a successful create) record the placement handle list read from the
    /// 4 KiB create data.  Returns the list as (count, RUH ids).
    pub(crate) fn fdp_parse_handles(&self, d: &[u8]) -> Result<(u8, [u8; MAX_RUH]), NvmeStatus> {
        let f = &self.nvme.fdp;
        if !cfg!(feature = "fdp") || !f.enabled() {
            return Ok((0, [0; MAX_RUH]));
        }
        let nruh = f.config().nruh as usize;
        let n = get_u16(d, 392) as usize;
        let mut ids = [0u8; MAX_RUH];
        if n == 0 {
            for (i, id) in ids.iter_mut().enumerate().take(nruh) {
                *id = i as u8;
            }
            return Ok((nruh as u8, ids));
        }
        if n > nruh {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        for i in 0..n {
            let h = get_u16(d, 512 + 2 * i) as usize;
            if h >= nruh || ids[..i].contains(&(h as u8)) {
                return Err(NvmeStatus::INVALID_FIELD);
            }
            ids[i] = h as u8;
        }
        Ok((n as u8, ids))
    }

    pub(crate) fn fdp_set_handles(&self, nsid: u32, n: u8, ids: [u8; MAX_RUH]) {
        if let Some(k) = ns_slot(nsid) {
            self.nvme.fdp.nph.borrow_mut()[k] = n;
            self.nvme.fdp.ruh_of.borrow_mut()[k] = ids;
            self.nvme.fdp.ev_en.borrow_mut()[k] = [0; MAX_RUH];
        }
    }
}

// ---- log pages 20h - 23h -------------------------------------------------------------------------------------------------

impl Ssd {
    pub(crate) fn fdp_log_into(&self, lid: u8, cmd: &AdminCmd, o: &mut [u8]) -> Result<usize, NvmeStatus> {
        if (cmd.cdw11 >> 16) as u16 != crate::idlists::ENDURANCE_GROUP_ID {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let f = &self.nvme.fdp;
        Ok(match lid {
            LID_FDP_CONFIGS => {
                let mut p = 16;
                for c in &CONFIGS {
                    let sz = 64 + 4 * c.nruh as usize;
                    put_u16(o, p, sz as u16);
                    o[p + 2] = c.rgif | 1 << 4 | 1 << 7; // FDPA: RGIF, volatile write cache present, configuration valid (bit positions assumed)
                    put_u32(o, p + 4, c.nrg);
                    put_u16(o, p + 8, c.nruh);
                    put_u16(o, p + 10, c.nruh * c.nrg as u16 * 2); // MAXPIDS
                    put_u32(o, p + 12, NS_SLOTS as u32 - 1); // NNSS
                    put_u64(o, p + 16, c.ru_blocks() * PAGE_SIZE as u64); // RUNS
                    put_u32(o, p + 24, 0); // ERUTL: no time limit
                    for h in 0..c.nruh as usize {
                        o[p + 64 + 4 * h] = c.ruht();
                    }
                    p += sz;
                }
                put_u16(o, 0, CONFIGS.len() as u16 - 1); // N: 0's based
                o[2] = 0; // version
                put_u32(o, 4, p as u32);
                p
            }
            LID_FDP_RUH_USAGE => {
                let n = if f.enabled() { f.config().nruh as usize } else { 0 };
                put_u16(o, 0, n as u16);
                for h in 0..n {
                    let a = if f.used_host.get() >> h & 1 != 0 {
                        RUHA_HOST_SPECIFIED
                    } else if f.used_ctrl.get() >> h & 1 != 0 || h == 0 {
                        RUHA_CTRL_SPECIFIED // handle 0 takes the writes that name none
                    } else {
                        RUHA_UNUSED
                    };
                    o[8 + 8 * h] = a;
                }
                8 + 8 * n
            }
            LID_FDP_STATS => {
                let s = self.ftl.summary();
                let hbmw = u128::from(s.host_writes) * PAGE_SIZE as u128;
                let mbmw = u128::from(self.nand_page_progs()) * PAGE_SIZE as u128;
                let mbe = u128::from(s.block_erases) * (PAGES_PER_BLOCK * PAGE_SIZE) as u128;
                o[0..16].copy_from_slice(&hbmw.to_le_bytes());
                o[16..32].copy_from_slice(&mbmw.to_le_bytes());
                o[32..48].copy_from_slice(&mbe.to_le_bytes());
                64
            }
            _ => {
                let host = cmd.cdw10 >> 8 & 1 != 0;
                let ev = f.events.borrow();
                let mut n = 0;
                for e in ev[..f.nev.get()].iter().filter(|e| (e.ty < 0x80) == host) {
                    let b = 64 + 64 * n;
                    o[b] = e.ty;
                    o[b + 1] = e.flags;
                    put_u16(o, b + 2, e.pid);
                    put_u64(o, b + 4, e.ts);
                    put_u32(o, b + 12, e.nsid);
                    put_u16(o, b + 32, e.rg);
                    o[b + 34] = e.ruh;
                    n += 1;
                }
                put_u32(o, 0, n as u32);
                64 + 64 * n
            }
        })
    }

    fn nand_page_progs(&self) -> u64 {
        self.ftl.summary().page_progs
    }
}

// ---- I/O Management Receive / Send ---------------------------------------------------------------------------------------

impl Ssd {
    pub(crate) fn is_io_mgmt_op(op: Op) -> bool {
        matches!(op, Op::IoMgmtRecv | Op::IoMgmtSend)
    }

    /// I/O Management Receive / Send.  Returns (status, completion time).
    pub(crate) async fn do_io_mgmt(&self, id: usize, sqe: &Sqe) -> (Status, u64) {
        let now = crate::time::now_ns();
        let bad = |s: NvmeStatus| (Status::Other(s), now);
        let f = &self.nvme.fdp;
        if !f.enabled() {
            return bad(NvmeStatus::INVALID_OPCODE);
        }
        if self.ns_io(sqe.nsid).is_none() {
            return bad(NvmeStatus::INVALID_NAMESPACE);
        }
        let (mo, mos) = (sqe.cdw[10] & 0xFF, (sqe.cdw[10] >> 16) as usize);
        let cfg = f.config();
        let k = ns_slot(sqe.nsid).expect("ns_io accepted it: an I/O namespace has a slot");
        let (nph, ruh_of) = (f.nph.borrow()[k].max(1) as usize, f.ruh_of.borrow()[k]);
        if sqe.op == Op::IoMgmtRecv {
            if mo != MO_RUH_STATUS {
                return bad(NvmeStatus::INVALID_FIELD);
            }
            let want = (sqe.cdw[11] as usize + 1) * 4;
            let nd = nph * cfg.nrg as usize;
            let total = 16 + 32 * nd;
            if want > PAGE_SIZE {
                return bad(NvmeStatus::INVALID_FIELD);
            }
            {
                let ftl = self.ftl.lock().await;
                let mut m = self.mem.borrow_mut();
                let o = self.buf_off(id);
                let b = &mut m.dev[o..o + total.max(want)];
                b.fill(0);
                put_u16(b, 14, nd as u16);
                let mut i = 0;
                for (ph, &ruh) in ruh_of.iter().enumerate().take(nph) {
                    for rg in 0..cfg.nrg as usize {
                        let p = 16 + 32 * i;
                        put_u16(b, p, cfg.pid(rg, ph));
                        put_u16(b, p + 2, u16::from(ruh));
                        put_u32(b, p + 4, 0); // EARUTR: no time limit
                        put_u64(b, p + 8, ftl.ruh_available(ruh as usize, rg * cfg.dies_per_rg(), cfg.dies_per_rg()));
                        i += 1;
                    }
                }
            }
            let pages = match self.sqe_pages(sqe, want).await {
                Ok(p) => p,
                Err(s) => return (s, now),
            };
            if self.dma.transfer(DMA_CH_D2H, &pages.descs_out(0, want, self.buf_dev(id))).await.is_err() {
                return (Status::DmaError, now);
            }
            return (Status::Success, crate::time::now_ns());
        }
        // Send: Reclaim Unit Handle Update
        if mo != MO_RUH_UPDATE {
            return bad(NvmeStatus::INVALID_FIELD);
        }
        let count = mos + 1;
        if count * 2 > PAGE_SIZE {
            return bad(NvmeStatus::INVALID_FIELD);
        }
        let pages = match self.sqe_pages(sqe, count * 2).await {
            Ok(p) => p,
            Err(s) => return (s, now),
        };
        if self.dma.transfer(DMA_CH_H2D, &pages.descs_in(0, count * 2, self.buf_dev(id))).await.is_err() {
            return (Status::DmaError, now);
        }
        let rgbits = 16 - u32::from(cfg.rgif);
        let mut targets = [(0usize, 0usize); 64];
        {
            let m = self.mem.borrow();
            let d = &m.dev[self.buf_off(id)..self.buf_off(id) + count * 2];
            for (i, c) in d.as_chunks::<2>().0.iter().enumerate() {
                let pid = u32::from(u16::from_le_bytes([c[0], c[1]]));
                let (rg, ph) = ((pid >> rgbits) as usize, (pid & ((1 << rgbits) - 1)) as usize);
                if rg >= cfg.nrg as usize || ph >= nph || i >= targets.len() {
                    return bad(NvmeStatus::INVALID_FIELD);
                }
                targets[i] = (rg, ruh_of[ph] as usize);
            }
        }
        let en = f.ev_en.borrow()[k];
        for &(rg, ruh) in &targets[..count] {
            let partial = self.ftl.lock().await.ruh_update(ruh, rg * cfg.dies_per_rg(), cfg.dies_per_rg());
            if partial && en.iter().any(|m| m & ev_bit(EV_RU_NOT_WRITTEN).expect("a defined event type") != 0) {
                f.push(FdpEvent { ty: EV_RU_NOT_WRITTEN, flags: 0b110, pid: cfg.pid(rg, 0), ts: now_ts(), nsid: sqe.nsid, rg: rg as u16, ruh: ruh as u8 });
            }
        }
        (Status::Success, crate::time::now_ns())
    }
}

// ---- host side -------------------------------------------------------------------------------------------------------------

/// A decoded RUH status descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RuhStatus {
    pub pid: u16,
    pub ruhid: u16,
    pub earutr: u32,
    /// Blocks that can still be written to the reclaim unit.
    pub ruamw: u64,
}

/// One FDP event as the log page reports it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FdpEventInfo {
    pub ty: u8,
    pub flags: u8,
    pub pid: u16,
    pub nsid: u32,
    pub rg: u16,
    pub ruh: u8,
}

/// Statistics log (bytes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FdpStats {
    pub hbmw: u128,
    pub mbmw: u128,
    pub mbe: u128,
}

/// Build the Namespace Management create data of `blocks` blocks with a placement handle list (empty = all handles).
#[cfg(feature = "host")]
#[must_use]
pub fn build_ns_create_data_fdp(blocks: u64, handles: &[u16]) -> Vec<u8> {
    let mut d = crate::ns::build_ns_create_data(blocks, blocks);
    put_u16(&mut d, 102, crate::idlists::ENDURANCE_GROUP_ID);
    put_u16(&mut d, 392, handles.len() as u16);
    for (i, h) in handles.iter().enumerate() {
        put_u16(&mut d, 512 + 2 * i, *h);
    }
    d
}

impl Ssd {
    async fn io_mgmt_cmd(&self, op: Op, nsid: u32, cdw10: u32, cdw11: u32, host: u64) -> Status {
        let mut cdw = [0u32; 16];
        cdw[10] = cdw10;
        cdw[11] = cdw11;
        loop {
            match self.submit_raw(1, op, nsid, 0, 0, host, cdw) {
                Ok(t) => return self.wait(t).await.status,
                Err(crate::types::HostError::QueueFull) => crate::time::sleep_ns(1000).await,
                Err(_) => return Status::InvalidField,
            }
        }
    }

    #[cfg(feature = "host")]
    /// Set Features FDP.
    pub async fn fdp_set(&self, enable: bool, config_index: u8) -> NvmeStatus {
        let c = AdminCmd { opcode: OP_SET_FEATURES, cdw10: u32::from(FID_FDP), cdw11: u32::from(enable) | u32::from(config_index) << 8 | u32::from(crate::idlists::ENDURANCE_GROUP_ID) << 16, ..Default::default() };
        self.admin(c).await.status
    }

    #[cfg(feature = "host")]
    /// Get Features FDP: (enabled, configuration index).
    pub async fn fdp_get(&self) -> Result<(bool, u8), NvmeStatus> {
        let c = AdminCmd { opcode: OP_GET_FEATURES, cdw10: u32::from(FID_FDP), cdw11: u32::from(crate::idlists::ENDURANCE_GROUP_ID) << 16, ..Default::default() };
        let r = self.admin(c).await;
        if r.status.is_success() { Ok((r.dw0 & 1 != 0, (r.dw0 >> 8) as u8)) } else { Err(r.status) }
    }

    #[cfg(feature = "host")]
    /// Enable (or disable) FDP event types for a namespace's placement handle.
    pub async fn fdp_set_events(&self, nsid: u32, phndl: u16, types: &[u8], enable: bool) -> NvmeStatus {
        let buf = self.admin_buf();
        self.host_copy_in(buf, types);
        let c = AdminCmd { opcode: OP_SET_FEATURES, nsid, prp1: buf, cdw10: u32::from(FID_FDP_EVENTS), cdw11: u32::from(phndl) | (types.len() as u32) << 16, cdw12: u32::from(enable), ..Default::default() };
        self.admin(c).await.status
    }

    #[cfg(feature = "host")]
    /// Get Features FDP Events: (type, enabled) for each supported type.
    pub async fn fdp_get_events(&self, nsid: u32, phndl: u16) -> Result<Vec<(u8, bool)>, NvmeStatus> {
        let buf = self.admin_buf();
        let c = AdminCmd { opcode: OP_GET_FEATURES, nsid, prp1: buf, cdw10: u32::from(FID_FDP_EVENTS), cdw11: u32::from(phndl) | 255 << 16, ..Default::default() };
        let r = self.admin(c).await;
        if !r.status.is_success() {
            return Err(r.status);
        }
        let d = self.host_copy_out(buf, r.dw0 as usize * 4);
        Ok(d.as_chunks::<4>().0.iter().map(|c| (c[0], c[1] & 1 != 0)).collect())
    }

    async fn fdp_log(&self, lid: u8, lsp: u8, len: usize) -> Result<Vec<u8>, NvmeStatus> {
        let buf = self.admin_buf();
        let numd = (len / 4 - 1) as u32;
        let c = AdminCmd { opcode: OP_GET_LOG_PAGE, nsid: 0, prp1: buf, cdw10: u32::from(lid) | u32::from(lsp) << 8 | (numd & 0xFFFF) << 16, cdw11: (numd >> 16) | u32::from(crate::idlists::ENDURANCE_GROUP_ID) << 16, ..Default::default() };
        let r = self.admin(c).await;
        if r.status.is_success() { Ok(self.host_copy_out(buf, len)) } else { Err(r.status) }
    }

    /// FDP Configurations log: (nrg, nruh, rgif, ruh type, RU size in bytes) per configuration.
    pub async fn fdp_configs(&self) -> Result<Vec<(u32, u16, u8, u8, u64)>, NvmeStatus> {
        let b = self.fdp_log(LID_FDP_CONFIGS, 0, 512).await?;
        let n = get_u16(&b, 0) as usize + 1;
        let mut p = 16;
        let mut v = Vec::new();
        for _ in 0..n {
            let sz = get_u16(&b, p) as usize;
            v.push((get_u32(&b, p + 4), get_u16(&b, p + 8), b[p + 2] & 0xF, b[p + 64], get_u64(&b, p + 16)));
            p += sz;
        }
        Ok(v)
    }

    /// Reclaim Unit Handle Usage log: the attribute of each handle.
    pub async fn fdp_usage(&self) -> Result<Vec<u8>, NvmeStatus> {
        let b = self.fdp_log(LID_FDP_RUH_USAGE, 0, 256).await?;
        let n = get_u16(&b, 0) as usize;
        Ok((0..n).map(|h| b[8 + 8 * h]).collect())
    }

    /// FDP Statistics log.
    pub async fn fdp_stats(&self) -> Result<FdpStats, NvmeStatus> {
        let b = self.fdp_log(LID_FDP_STATS, 0, 64).await?;
        let r = |o: usize| crate::util::bytes::get_u128(&b, o);
        Ok(FdpStats { hbmw: r(0), mbmw: r(16), mbe: r(32) })
    }

    /// FDP Events log (`host`: host events, else controller events).
    pub async fn fdp_events(&self, host: bool) -> Result<Vec<FdpEventInfo>, NvmeStatus> {
        let b = self.fdp_log(LID_FDP_EVENTS, u8::from(host), 4096).await?;
        let n = get_u32(&b, 0) as usize;
        Ok((0..n.min(EVENTS_KEPT)).map(|i| {
            let o = 64 + 64 * i;
            FdpEventInfo { ty: b[o], flags: b[o + 1], pid: get_u16(&b, o + 2), nsid: get_u32(&b, o + 12), rg: get_u16(&b, o + 32), ruh: b[o + 34] }
        }).collect())
    }

    #[cfg(feature = "host")]
    /// Write `n` blocks with a placement identifier.
    pub async fn write_placed(&self, nsid: u32, lba: u64, n: u32, addr: u64, pid: u16) -> Status {
        self.write_dtype(nsid, lba, n, addr, DT_PLACEMENT as u8, pid).await
    }

    /// Placement identifier of (reclaim group, placement handle) in the active configuration.
    pub fn fdp_pid(&self, rg: usize, ph: usize) -> u16 {
        self.nvme.fdp.config().pid(rg, ph)
    }

    /// I/O Management Receive, Reclaim Unit Handle Status.
    pub async fn ruh_status(&self, nsid: u32) -> Result<Vec<RuhStatus>, Status> {
        let buf = self.admin_buf();
        self.host_fill(buf, PAGE_SIZE, 0);
        let st = self.io_mgmt_cmd(Op::IoMgmtRecv, nsid, MO_RUH_STATUS, (PAGE_SIZE / 4 - 1) as u32, buf).await;
        if st != Status::Success {
            return Err(st);
        }
        let b = self.host_copy_out(buf, PAGE_SIZE);
        let n = get_u16(&b, 14) as usize;
        Ok((0..n).map(|i| {
            let p = 16 + 32 * i;
            RuhStatus { pid: get_u16(&b, p), ruhid: get_u16(&b, p + 2), earutr: get_u32(&b, p + 4), ruamw: get_u64(&b, p + 8) }
        }).collect())
    }

    /// I/O Management Send, Reclaim Unit Handle Update for the placement identifiers `pids`.
    pub async fn ruh_update(&self, nsid: u32, pids: &[u16]) -> Status {
        let buf = self.admin_buf();
        let mut d = Vec::new();
        for p in pids {
            d.extend_from_slice(&p.to_le_bytes());
        }
        self.host_copy_in(buf, &d);
        self.io_mgmt_cmd(Op::IoMgmtSend, nsid, MO_RUH_UPDATE | (pids.len().saturating_sub(1) as u32) << 16, 0, buf).await
    }

    #[cfg(feature = "host")]
    /// Create a namespace of `blocks` blocks with the given placement handle list (empty = all).
    pub async fn ns_create_fdp(&self, blocks: u64, handles: &[u16]) -> Result<u32, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_copy_in(buf, &build_ns_create_data_fdp(blocks, handles));
        let c = self.admin(AdminCmd::ns_create(buf)).await;
        if c.status.is_success() { Ok(c.dw0) } else { Err(c.status) }
    }
}

/// Is `fid` one of this module's feature identifiers?
#[must_use]
pub const fn is_fdp_fid(fid: u8) -> bool {
    fid == FID_FDP || fid == FID_FDP_EVENTS
}

/// LIDs of this module.
pub fn for_each_fdp_lid(f: &mut dyn FnMut(u8)) {
    for l in [LID_FDP_CONFIGS, LID_FDP_RUH_USAGE, LID_FDP_STATS, LID_FDP_EVENTS] {
        f(l);
    }
}
