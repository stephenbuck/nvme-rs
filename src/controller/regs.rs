//! Controller registers (NVMe Base Specification, "Controller Registers", the PCIe BAR0 layout).
//!
//! | Offset | Register | |
//! |---|---|---|
//! | 00h | CAP (64 bit) | MQES, CQR, TO, DSTRD, NSSRS, CSS, MPSMIN / MPSMAX |
//! | 08h | VS | the claimed revision |
//! | 0Ch / 10h | INTMS / INTMC | interrupt vector mask set / clear (vectors 0-31) |
//! | 14h | CC | EN, CSS, MPS, AMS, SHN, IOSQES, IOCQES |
//! | 1Ch | CSTS | RDY, CFS, SHST, NSSRO |
//! | 20h | NSSR | `4E564D45h` = NVM Subsystem Reset |
//! | 24h / 28h / 30h | AQA / ASQ / ACQ | admin queue attributes and base addresses |
//! | 38h, 3Ch, 40h, 44h, 48h, 4Ch... | CMBLOC / CMBSZ / BPINFO / ... | read as 0 (no CMB, boot partition) |
//! | E00h .. E18h | PMRCAP .. PMRMSCU | the Persistent Memory Region (feature `pmr`, `hw/pmr.rs`); 0 without it |
//! | 1000h + | doorbells | SQ y tail at 1000h + 8y, CQ y head at 1004h + 8y (DSTRD = 0) |
//!
//! `Ssd::reg_read32/64` and `reg_write32/64` are the MMIO accesses.  Everything the host does with the
//! emulator goes through Rust calls, not through queue memory, so the registers are the *control plane*:
//!
//! * **Enable** (CC.EN 0 to 1) validates CC / AQA / ASQ / ACQ, then CSTS.RDY rises at the next read of CSTS
//!   (CAP.TO says 500 ms).  A bad value sets CSTS.CFS and the controller never becomes ready.
//! * **Disable** (CC.EN 1 to 0) is a controller reset: running commands finish, then I/O queues are
//!   deleted, features go back to their defaults (saved ones are applied), parked Asynchronous Event
//!   Requests are aborted, interrupt masks clear; then RDY falls.  Media, namespaces,
//!   SMART and logs are kept.
//! * **Shutdown** (CC.SHN) finishes the commands, drains the write cache, stores the clean-shutdown mark
//!   in NOR if attached, and ends with CSTS.SHST = 2.  A following power cycle is then not an unsafe shutdown.
//! * **NVM Subsystem Reset** (NSSR) is a controller reset with CSTS.NSSRO set and CC cleared.
//! * While the controller is not operational (not enabled / not ready / shutting down) the host API
//!   refuses commands: `HostError::NotReady`, admin commands complete with Internal Error.
//! * `Ssd::new()` starts **already enabled and ready** (as if the boot firmware had done it) so the rest of the
//!   crate and its tests need no bring-up; `Ssd::hold_in_reset()` gives the power-on state (CC.EN = 0).
//!
//! The admin queue memory named by ASQ / ACQ is checked (aligned, inside host memory) but not used.
//! Doorbell writes are validated (non-existent queue / value beyond the queue: Error event, "Invalid
//! Doorbell Register" / "Invalid Doorbell Write Value") but do nothing else.  Layouts are from memory.

use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use embassy_sync::signal::Signal;

use crate::admin::{CqInfo, SqInfo};
use crate::config::*;
use crate::fw::Rm;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns};
use crate::types::*;

pub const REG_CAP: u32 = 0x00;
pub const REG_VS: u32 = 0x08;
pub const REG_INTMS: u32 = 0x0C;
pub const REG_INTMC: u32 = 0x10;
pub const REG_CC: u32 = 0x14;
pub const REG_CSTS: u32 = 0x1C;
pub const REG_NSSR: u32 = 0x20;
pub const REG_AQA: u32 = 0x24;
pub const REG_ASQ: u32 = 0x28;
pub const REG_ACQ: u32 = 0x30;
pub const REG_DOORBELL: u32 = 0x1000;

/// CC bits.
pub const CC_EN: u32 = 1;
pub const CC_SHN_NORMAL: u32 = 1 << 14;
pub const CC_SHN_ABRUPT: u32 = 2 << 14;
/// CSTS bits.
pub const CSTS_RDY: u32 = 1;
pub const CSTS_CFS: u32 = 2;
pub const CSTS_SHST_SHIFT: u32 = 2;
pub const CSTS_NSSRO: u32 = 1 << 4;
/// "NVMe" written to NSSR.
pub const NSSR_MAGIC: u32 = 0x4E56_4D45;

/// CAP.TO in units of 500 ms.
const CAP_TO: u64 = 1;
/// Error event info codes for doorbell misuse.
const AEI_INVALID_DB_REG: u8 = 0;
const AEI_INVALID_DB_VALUE: u8 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum RegError {
    /// CSTS.CFS was set (an unsupported CC / AQA / ASQ / ACQ value).
    Fatal,
    /// CSTS.RDY / SHST did not change within CAP.TO.
    Timeout,
}

impl core::fmt::Display for RegError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            RegError::Fatal => f.write_str("controller fatal status (CSTS.CFS) set"),
            RegError::Timeout => f.write_str("controller did not change state within CAP.TO"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for RegError {}

#[repr(C)]
pub struct RegState {
    cc: Cell<u32>,
    aqa: Cell<u32>,
    asq: Cell<u64>,
    acq: Cell<u64>,
    intms: Cell<u32>,
    cfs: Cell<bool>,
    nssro: Cell<bool>,
    shst: Cell<u8>,
    rdy: Cell<bool>,
    resetting: Cell<bool>,
    /// Shutdown complete and nothing happened since.
    clean: Cell<bool>,
    reset_req: Cell<bool>,
    nssr_req: Cell<bool>,
    shutdown_req: Cell<bool>,
    kick: Signal<Rm, ()>,
    /// Completions held back by a masked vector: (completion, submit time, vector).
    held: RefCell<Vec<(Cqe, u64, u16)>>,
    resets: Cell<u32>,
    bad_doorbells: Cell<u32>,
}

impl core::fmt::Debug for RegState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RegState").finish_non_exhaustive()
    }
}

impl RegState {
    /// Power-on state of a controller whose boot firmware has already enabled it.
    #[must_use]
    pub fn new(ver: NvmeVersion) -> Self {
        let n = (ADMIN_QUEUE_DEPTH - 1) as u32;
        let css: u32 = if ver >= NvmeVersion::V2_0 { 6 } else { 0 };
        RegState {
            cc: Cell::new(CC_EN | (css << 4) | (6 << 16) | (4 << 20)),
            aqa: Cell::new(n | (n << 16)),
            asq: Cell::new(0),
            acq: Cell::new(0),
            intms: Cell::new(0),
            cfs: Cell::new(false),
            nssro: Cell::new(false),
            shst: Cell::new(0),
            rdy: Cell::new(true),
            resetting: Cell::new(false),
            clean: Cell::new(false),
            reset_req: Cell::new(false),
            nssr_req: Cell::new(false),
            shutdown_req: Cell::new(false),
            kick: Signal::new(),
            held: RefCell::new(Vec::new()),
            resets: Cell::new(0),
            bad_doorbells: Cell::new(0),
        }
    }

    fn en(&self) -> bool {
        self.cc.get() & CC_EN != 0
    }

    /// CSTS.RDY, with the enable delay applied.
    fn rdy_now(&self) -> bool {
        if !self.rdy.get() && self.en() && !self.cfs.get() && !self.resetting.get() {
            self.rdy.set(true);
        }
        self.rdy.get()
    }

    #[cfg(feature = "arb")]
    pub(crate) fn cc_value(&self) -> u32 {
        self.cc.get()
    }

    /// Commands may be submitted.
    pub(crate) fn operational(&self) -> bool {
        self.en() && self.rdy_now() && !self.cfs.get() && !self.resetting.get() && self.shst.get() == 0
    }

    /// I/O queue entry sizes in CC match what this controller implements (64 B SQ entries, 16 B CQ entries).
    pub(crate) fn iosqes_ok(&self) -> bool {
        (self.cc.get() >> 16) & 0xF == 6
    }

    pub(crate) fn iocqes_ok(&self) -> bool {
        (self.cc.get() >> 20) & 0xF == 4
    }

    /// CC.CSS: 0 = NVM command set only, 6 = every supported I/O command set.
    pub(crate) fn css(&self) -> u32 {
        (self.cc.get() >> 4) & 7
    }

    pub(crate) fn clean_shutdown(&self) -> bool {
        self.clean.get()
    }

    pub fn resets(&self) -> u32 {
        self.resets.get()
    }
    pub fn bad_doorbells(&self) -> u32 {
        self.bad_doorbells.get()
    }

    /// Is the interrupt of vector `iv` masked (INTMS)?
    pub(crate) fn vector_masked(&self, iv: u16) -> bool {
        iv < 32 && self.intms.get() & (1 << iv) != 0
    }
    pub(crate) fn hold(&self, c: Cqe, submit_ns: u64, iv: u16) {
        self.held.borrow_mut().push((c, submit_ns, iv));
    }
}

#[must_use]
pub fn vs_value(v: NvmeVersion) -> u32 {
    match v {
        NvmeVersion::V1_4 => 0x0001_0400,
        NvmeVersion::V2_0 => 0x0002_0000,
        NvmeVersion::V2_1 => 0x0002_0100,
        NvmeVersion::V2_2 => 0x0002_0200,
        NvmeVersion::V2_3 => 0x0002_0300,
        NvmeVersion::V2_4 => 0x0002_0400,
    }
}

impl Ssd {
    /// Power-on state before the host has touched the controller: CC.EN = 0, CSTS.RDY = 0, commands refused.
    pub fn hold_in_reset(&self) {
        let r = &self.regs;
        r.cc.set(0);
        r.rdy.set(false);
        r.cfs.set(false);
        r.shst.set(0);
        r.clean.set(false);
        r.aqa.set(0);
        r.asq.set(0);
        r.acq.set(0);
        self.controller_reset(); // queues, features and events are as after power-on
    }

    pub fn reg_read64(&self, off: u32) -> u64 {
        match off {
            REG_CAP => {
                let v = self.nvme.version;
                let mut cap = (QUEUE_DEPTH.min(65536) as u64 - 1) // MQES
                    | (1 << 16) // CQR: queues are physically contiguous
                    | (CAP_TO << 24) // TO
                    | if cfg!(feature = "arb") { 1 << 17 } else { 0 } // AMS: weighted round robin with urgent priority class
                    | (1 << 36) // NSSRS
                    | (1 << 37); // CSS: NVM command set
                if v >= NvmeVersion::V2_0 {
                    cap |= 1 << 43; // CSS: I/O command sets (CC.CSS = 6)
                }
                if cfg!(feature = "cmb") {
                    cap |= 1 << 57; // CMBS
                }
                if cfg!(feature = "bootpart") {
                    cap |= 1 << 45; // BPS
                }
                if cfg!(feature = "pmr") {
                    cap |= 1 << 56; // PMRS
                }
                cap
            }
            REG_ASQ => self.regs.asq.get(),
            REG_ACQ => self.regs.acq.get(),
            _ => u64::from(self.reg_read32(off)) | u64::from(self.reg_read32(off + 4)) << 32,
        }
    }

    /// Controller fatal status (used by the keep alive timer).
    /// The boot ROM found nothing it trusts: the controller that was brought up is fatal and not ready.
    #[cfg(feature = "rot")]
    pub(crate) fn regs_boot_failed(&self) {
        self.regs.cfs.set(true);
        self.regs.rdy.set(false);
    }

    /// (CC.EN, CSTS.RDY, CSTS.CFS, CSTS.SHST) for the status LED.
    #[cfg(feature = "led")]
    pub(crate) fn regs_status(&self) -> (bool, bool, bool, u8) {
        (self.regs.en(), self.regs.rdy_now(), self.regs.cfs.get(), self.regs.shst.get())
    }

    /// Controller Fatal Status: the keep alive timer ran out, or a PCIe fatal error.
    #[cfg_attr(not(any(feature = "keepalive", feature = "pcie")), allow(dead_code))] // its callers are in those features
    pub(crate) fn regs_set_cfs(&self) {
        self.regs.cfs.set(true);
    }

    pub fn reg_read32(&self, off: u32) -> u32 {
        self.ka_poll();
        let r = &self.regs;
        match off {
            o if o & 3 != 0 => 0,
            REG_CAP => self.reg_read64(REG_CAP) as u32,
            0x04 => (self.reg_read64(REG_CAP) >> 32) as u32,
            REG_VS => vs_value(self.nvme.version),
            REG_INTMS | REG_INTMC => r.intms.get(),
            REG_CC => r.cc.get(),
            REG_CSTS => {
                u32::from(r.rdy_now()) | (u32::from(r.cfs.get()) << 1) | (u32::from(r.shst.get()) << CSTS_SHST_SHIFT) | (u32::from(r.nssro.get()) << 4)
            }
            REG_AQA => r.aqa.get(),
            REG_ASQ => r.asq.get() as u32,
            0x2C => (r.asq.get() >> 32) as u32,
            REG_ACQ => r.acq.get() as u32,
            0x34 => (r.acq.get() >> 32) as u32,
            // optional register blocks in turn (CMB, boot partition, PMR); else reserved, or doorbells (write only)
            o => {
                let blocks: &[fn(&Ssd, u32) -> Option<u32>] = &[
                    #[cfg(feature = "cmb")]
                    Ssd::cmb_reg_read,
                    #[cfg(feature = "bootpart")]
                    Ssd::bp_reg_read,
                    #[cfg(feature = "pmr")]
                    Ssd::pmr_reg_read,
                ];
                blocks.iter().find_map(|f| f(self, o)).unwrap_or(0)
            }
        }
    }

    pub fn reg_write64(&self, off: u32, v: u64) {
        match off {
            REG_ASQ | REG_ACQ if !self.regs.en() => {
                if off == REG_ASQ { self.regs.asq.set(v) } else { self.regs.acq.set(v) }
            }
            _ => {
                self.reg_write32(off, v as u32);
                self.reg_write32(off + 4, (v >> 32) as u32);
            }
        }
    }

    pub fn reg_write32(&self, off: u32, v: u32) {
        let r = &self.regs;
        match off {
            o if o & 3 != 0 => {}
            REG_INTMS => r.intms.set(r.intms.get() | v),
            REG_INTMC => {
                r.intms.set(r.intms.get() & !v);
                self.release_held(false);
            }
            REG_CC => self.write_cc(v),
            REG_CSTS => {
                if v & CSTS_NSSRO != 0 {
                    r.nssro.set(false); // write 1 to clear
                }
            }
            REG_NSSR => {
                if v == NSSR_MAGIC && !r.resetting.get() {
                    #[cfg(feature = "pmr")]
                    self.pmr_power_loss(); // an abrupt subsystem reset: writes that were not persistent are lost (when the region is lossy)
                    r.cc.set(r.cc.get() & !CC_EN);
                    r.nssro.set(true);
                    r.nssr_req.set(true);
                    r.resetting.set(true);
                    r.reset_req.set(true);
                    r.kick.signal(());
                }
            }
            // admin queue attributes and addresses can only change while disabled
            REG_AQA if !r.en() => r.aqa.set(v & 0x0FFF_0FFF),
            REG_ASQ if !r.en() => r.asq.set(r.asq.get() & !0xFFFF_FFFF | u64::from(v)),
            0x2C if !r.en() => r.asq.set(r.asq.get() & 0xFFFF_FFFF | u64::from(v) << 32),
            REG_ACQ if !r.en() => r.acq.set(r.acq.get() & !0xFFFF_FFFF | u64::from(v)),
            0x34 if !r.en() => r.acq.set(r.acq.get() & 0xFFFF_FFFF | u64::from(v) << 32),
            #[cfg(feature = "cmb")]
            0x38 | 0x3C | 0x50 | 0x54 | 0x58 => {
                self.cmb_reg_write(off, v);
            }
            #[cfg(feature = "pmr")]
            0xE00..=0xE18 => {
                self.pmr_reg_write(off, v);
            }
            #[cfg(feature = "bootpart")]
            0x40 | 0x44 | 0x48 | 0x4C => {
                self.bp_reg_write(off, v);
            }
            o if o >= REG_DOORBELL => self.doorbell(o, v),
            _ => {}
        }
    }

    /// CC write: enable, disable (reset), shutdown, and the fields that can change while disabled.
    fn write_cc(&self, v: u32) {
        let r = &self.regs;
        if r.resetting.get() {
            return; // the host must wait for CSTS.RDY = 0 before touching CC again
        }
        let was = r.en();
        let now_en = v & CC_EN != 0;
        if was && !now_en && !r.rdy_now() {
            // never became ready (bad values, or reset again within the enable delay): nothing runs, reset at once
            r.cc.set(v & !CC_EN & !(3 << 14));
            r.cfs.set(false);
            r.shst.set(0);
            r.resets.set(r.resets.get() + 1);
            self.controller_reset();
            return;
        }
        if was && !now_en {
            // controller reset
            r.cc.set(v & !CC_EN & !(3 << 14));
            r.resetting.set(true);
            r.reset_req.set(true);
            r.kick.signal(());
            return;
        }
        if !was {
            r.cc.set(v & !(3 << 14));
            if now_en {
                if self.cc_valid() {
                    r.shst.set(0);
                    r.clean.set(false);
                    self.trace("CC.EN = 1");
                } else {
                    r.cfs.set(true);
                    self.trace("CC.EN = 1 with unsupported values: CSTS.CFS");
                    self.telemetry_capture_ctrl("controller fatal status");
                }
            }
            return;
        }
        // enabled: only the shutdown notification can change
        let shn = (v >> 14) & 3;
        r.cc.set(r.cc.get() & !(3 << 14) | (shn << 14));
        if shn != 0 && r.shst.get() == 0 && r.operational() {
            r.shst.set(1);
            r.shutdown_req.set(true);
            r.kick.signal(());
        }
    }

    /// Values the controller accepts at enable time.
    fn cc_valid(&self) -> bool {
        let r = &self.regs;
        let cc = r.cc.get();
        let css = (cc >> 4) & 7;
        let css_ok = css == 0 || (css == 6 && self.nvme.version >= NvmeVersion::V2_0);
        let mps = (cc >> 7) & 0xF;
        let ams = (cc >> 11) & 7;
        let (asqs, acqs) = ((r.aqa.get() & 0xFFF) as usize + 1, ((r.aqa.get() >> 16) & 0xFFF) as usize + 1);
        let aligned = |a: u64| a != 0 && a.is_multiple_of(PAGE_SIZE as u64);
        #[cfg(feature = "rot")]
        if self.rot_boot_failed() {
            return false; // secure boot found nothing it can trust
        }
        let mem = self.mem.borrow();
        css_ok
            && mps == 0
            && ams <= u32::from(cfg!(feature = "arb")) // round robin, or (feature `arb`) weighted round robin with urgent priority class
            && asqs >= 2
            && acqs >= 2
            && aligned(r.asq.get())
            && aligned(r.acq.get())
            && mem.is_mapped(r.asq.get(), asqs * 64)
            && mem.is_mapped(r.acq.get(), acqs * 16)
    }

    /// Doorbell write at `off`: SQ y tail at 1000h + 8y, CQ y head at 1004h + 8y.
    fn doorbell(&self, off: u32, v: u32) {
        if !self.regs.operational() {
            return;
        }
        let i = ((off - REG_DOORBELL) / 4) as usize;
        let (qid, is_cq) = (i / 2, i % 2 == 1);
        let size = if qid == 0 {
            Some(if is_cq { (self.regs.aqa.get() >> 16) & 0xFFF } else { self.regs.aqa.get() & 0xFFF } as usize + 1)
        } else if qid <= MAX_IO_QUEUES {
            if is_cq {
                let q = self.nvme.cqs.borrow()[qid];
                q.exists.then_some(q.size as usize)
            } else {
                let q = self.nvme.sqs.borrow()[qid];
                q.exists.then_some(q.size as usize)
            }
        } else {
            None
        };
        match size {
            None => {
                self.regs.bad_doorbells.set(self.regs.bad_doorbells.get() + 1);
                self.raise_event(AET_ERROR, AEI_INVALID_DB_REG, LID_ERROR);
            }
            Some(n) if v as usize >= n => {
                self.regs.bad_doorbells.set(self.regs.bad_doorbells.get() + 1);
                self.raise_event(AET_ERROR, AEI_INVALID_DB_VALUE, LID_ERROR);
            }
            Some(_) => {}
        }
    }

    /// Deliver completions whose vector is no longer masked (`force`: all of them).
    pub(crate) fn release_held(&self, force: bool) {
        let items = core::mem::take(&mut *self.regs.held.borrow_mut());
        for (c, s, iv) in items {
            if force || !self.vector_masked(iv & !crate::msix::NO_IRQ) {
                self.deliver_completion_iv(c, s, iv);
            } else {
                self.regs.held.borrow_mut().push((c, s, iv));
            }
        }
    }

    // ---- the background part: reset and shutdown ---------------------------------------------------

    /// Firmware task: carries out controller resets and shutdowns requested through CC / NSSR.
    pub async fn regs_task(&self) -> core::convert::Infallible {
        loop {
            self.regs.kick.wait().await;
            if self.regs.reset_req.replace(false) {
                self.regs.shutdown_req.set(false);
                self.trace("controller reset");
                self.wait_idle().await;
                self.controller_reset();
                let r = &self.regs;
                r.rdy.set(false);
                r.cfs.set(false);
                r.shst.set(0);
                r.nssr_req.set(false);
                r.resets.set(r.resets.get() + 1);
                r.resetting.set(false);
            } else if self.regs.shutdown_req.replace(false) {
                self.wait_idle().await;
                let _ = self.ftl.lock().await.flush_meta().await; // the TRIM journal
                if self.nor.attached() {
                    let _ = self.nor_clean_shutdown().await;
                }
                self.trace("shutdown complete");
                self.regs.shst.set(2);
                self.regs.clean.set(true);
            }
        }
    }

    /// No command is queued or running.
    async fn wait_idle(&self) {
        let mut quiet = 0;
        while quiet < 2 {
            // parked Asynchronous Event Requests would never finish: abort them (also those still on their way)
            let parked = core::mem::take(&mut *self.nvme.aer_waiting.borrow_mut());
            for (cid, submitted) in parked {
                self.admin_post(cid, NvmeStatus::ABORT_REQUESTED, 0, submitted);
            }
            if self.nvme.arb.len() == 0 && self.fw.inflight.get() == 0 && self.fw.writes_in_flight.get() == 0 && self.nvme.admin_sq.is_empty() && !self.nvme.admin_busy.get() {
                quiet += 1;
            } else {
                quiet = 0;
            }
            sleep_ns(1000).await;
        }
    }

    /// The state a controller level reset clears (the media and the identity of the drive are kept).
    pub(crate) fn controller_reset(&self) {
        info!("controller reset");
        {
            let mut sqs = self.nvme.sqs.borrow_mut();
            let mut cqs = self.nvme.cqs.borrow_mut();
            for q in sqs.iter_mut() {
                *q = SqInfo::default();
            }
            for q in cqs.iter_mut() {
                *q = CqInfo::default();
            }
        }
        {
            let mut f = self.nvme.features.borrow_mut();
            *f = crate::admin::FeatState::default();
            f.nsq = f.nsq.min(self.nvme.qmax.get());
            f.ncq = f.ncq.min(self.nvme.qmax.get());
            crate::nor::apply_saved(&mut f, &self.nor.saved()); // saved values are what a reset returns to
        }
        self.vendor_reset_features();
        self.nvme.err.reset();
        self.nvme.lsi_last_alert.set(None);
        self.nvme.eg_event_pending.set(false);
        self.nvme.ts.reset(); // the timestamp counts from 0 again
        #[cfg(feature = "rsv")]
        self.nvme.rsv.controller_reset(self.cix);
        #[cfg(feature = "cmb")]
        self.cmb_reset();
        #[cfg(feature = "pmr")]
        self.pmr_reset();
        #[cfg(feature = "hmb")]
        self.nvme.hmb.reset(); // the host takes its memory back
        self.nvme.ka.reset(); // keep alive is off again
        self.nvme.ps.reset(); // PS0, APST off
        self.nvme.mig.reset(); // running, not tracking
        #[cfg(feature = "ratelimit")]
        self.nvme.rate.reset(); // no limits
        #[cfg(feature = "bootpart")]
        self.nvme.bp.reset(); // a boot partition read does not survive; the images do
        self.nvme.dbbuf.reset(); // shadow doorbells are off
        self.nvme.arb.reset(); // nothing waiting, round robin
        self.nvme.thermal.reset();
        self.nvme.dir.reset(); // directives off, streams released
        self.nvme.ivcd.set(0); // coalescing on every vector
        #[cfg(feature = "hbs")]
        self.nvme.hbs.reset(); // the host says again what it understands
        self.replay_saved_features(); // saved Set Features commands run again
        self.opal_stack_reset(); // a TCG session does not survive a controller reset
        self.selftest_abort(crate::selftest::DST_ABORT_RESET);
        self.nvme.reset_events();
        self.regs.intms.set(0);
        // completions still held back (INTMS / coalescing) go out now: nobody could wait for them otherwise
        self.release_held(true);
        self.flush_irq();
        self.led.kick();
        #[cfg(feature = "pel")]
        self.pel_power_on(true);
    }

    // ---- host helpers -----------------------------------------------------------------------------

    pub(crate) async fn poll_csts(&self, ignore_cfs: bool, until: impl Fn(u32) -> bool) -> Result<(), RegError> {
        let deadline = now_ns() + (self.reg_read64(REG_CAP) >> 24 & 0xFF) * 500_000_000;
        loop {
            let s = self.reg_read32(REG_CSTS);
            if s & CSTS_CFS != 0 && !ignore_cfs {
                return Err(RegError::Fatal);
            }
            if until(s) {
                return Ok(());
            }
            if now_ns() > deadline {
                return Err(RegError::Timeout);
            }
            sleep_ns(1_000_000).await;
        }
    }

    /// The bring-up sequence of a host driver: program AQA / ASQ / ACQ and CC, wait for CSTS.RDY.
    /// `asq` / `acq` are host buffers of 64 B x `entries` and 16 B x `entries`, page aligned.
    pub async fn ctrl_enable(&self, entries: u16, asq: u64, acq: u64) -> Result<(), RegError> {
        self.ctrl_enable_ams(0, entries, asq, acq).await
    }

    /// `ctrl_enable` with CC.AMS = `ams` (0 round robin, 1 weighted round robin with urgent priority class).
    pub async fn ctrl_enable_ams(&self, ams: u32, entries: u16, asq: u64, acq: u64) -> Result<(), RegError> {
        self.reg_write32(REG_AQA, (u32::from(entries) - 1) | ((u32::from(entries) - 1) << 16));
        self.reg_write64(REG_ASQ, asq);
        self.reg_write64(REG_ACQ, acq);
        let css = if self.nvme.version >= NvmeVersion::V2_0 { 6 } else { 0 };
        self.reg_write32(REG_CC, CC_EN | (css << 4) | (ams << 11) | (6 << 16) | (4 << 20));
        self.poll_csts(false, |s| s & CSTS_RDY != 0).await
    }

    /// CC.EN = 0 and wait for CSTS.RDY = 0 (a controller reset).
    pub async fn ctrl_disable(&self) -> Result<(), RegError> {
        self.reg_write32(REG_CC, self.reg_read32(REG_CC) & !CC_EN);
        self.poll_csts(true, |s| s & CSTS_RDY == 0).await
    }

    /// Shutdown notification (normal or abrupt) and wait for CSTS.SHST = complete.
    pub async fn ctrl_shutdown(&self, normal: bool) -> Result<(), RegError> {
        let shn = if normal { CC_SHN_NORMAL } else { CC_SHN_ABRUPT };
        self.reg_write32(REG_CC, self.reg_read32(REG_CC) & !(3 << 14) | shn);
        self.poll_csts(false, |s| (s >> CSTS_SHST_SHIFT) & 3 == 2).await
    }

    /// Write NSSR and wait for the reset to finish (RDY = 0).
    pub async fn ctrl_subsystem_reset(&self) -> Result<(), RegError> {
        self.reg_write32(REG_NSSR, NSSR_MAGIC);
        self.poll_csts(true, |s| s & CSTS_RDY == 0).await
    }
}
