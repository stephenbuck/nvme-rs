//! MSI-X: the PCIe interrupt capability of the controller (vector table, pending bit array, enable and function
//! mask), and the delivery of completion interrupts through it.
//!
//! * [`NVEC`] = `MAX_IO_QUEUES + 1` vectors.  Admin completions use vector 0, I/O completions the vector their completion queue was
//!   created with (`IV`); a queue created without interrupts (`IEN` = 0) never raises one.  A vector number
//!   outside the table is counted in [`Ssd::msix_bad_vectors`] and dropped.
//! * **Message control**: `enable` (bit 15) and `function mask` (bit 14) as in the capability structure; the table size
//!   is 16.  Everything is masked at power-on (every vector's mask bit resets to 1) and MSI-X is disabled.
//! * **Delivery**: while MSI-X is enabled an interrupt for vector `v` becomes a *message* (address, data, time),
//!   recorded in a log the test host drains with [`Ssd::msix_take_messages`].  If the function mask or the vector's mask
//!   bit is set, the **pending bit** is set instead (several interrupts while masked merge into one) and the message goes
//!   out when both masks are clear.  Interrupt coalescing (Set Features 08h) still applies in front of it and now
//!   produces **one message per vector per flush**.
//! * While MSI-X is **enabled** the NVMe `INTMS` / `INTMC` registers have no effect (the NVMe spec leaves them undefined
//!   for MSI-X): completions are never held back by them.  With MSI-X disabled nothing changes: the old path
//!   (`INTMS`, completions as interrupts) is as before and no message is produced.
//! * Completions are posted whether or not the interrupt is masked; only the *message* waits.
//! * The state belongs to the PCIe function: a **controller reset does not touch it**; a power cycle resets it.
//!
//! No real interrupt reaches anything: "delivery" is the log.  The table, PBA and control register are Rust calls,
//! not a memory-mapped BAR region.

use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;

pub const NVEC: usize = crate::config::MAX_IO_QUEUES + 1; // vector 0 for the admin queue, one per I/O queue pair
/// Set in the interrupt tag of a completion that must not raise an interrupt (`IEN` = 0).
pub const NO_IRQ: u16 = 0x8000;
const LOG_MAX: usize = 1024;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MsixEntry {
    pub addr: u64,
    pub data: u32,
    pub masked: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MsixMessage {
    pub vector: u16,
    pub addr: u64,
    pub data: u32,
    pub at_ns: u64,
}

#[derive(Debug)]
pub struct MsixState {
    enabled: Cell<bool>,
    fmask: Cell<bool>,
    table: RefCell<[MsixEntry; NVEC]>,
    pba: RefCell<[bool; NVEC]>,
    log: RefCell<Vec<MsixMessage>>,
    sent: RefCell<[u32; NVEC]>,
    bad: Cell<u32>,
}

impl MsixState {
    #[must_use]
    pub fn new() -> Self {
        MsixState {
            enabled: Cell::new(false),
            fmask: Cell::new(false),
            table: RefCell::new([MsixEntry { addr: 0, data: 0, masked: true }; NVEC]),
            pba: RefCell::new([false; NVEC]),
            log: RefCell::new(Vec::with_capacity(LOG_MAX)), // reserved: sending a message never allocates
            sent: RefCell::new([0; NVEC]),
            bad: Cell::new(0),
        }
    }

    pub(crate) fn enabled(&self) -> bool {
        self.enabled.get()
    }

    fn deliverable(&self, v: usize) -> bool {
        self.enabled.get() && !self.fmask.get() && !self.table.borrow()[v].masked
    }

    fn send(&self, v: usize) {
        let e = self.table.borrow()[v];
        let mut l = self.log.borrow_mut();
        if l.len() >= LOG_MAX {
            l.remove(0);
        }
        l.push(MsixMessage { vector: v as u16, addr: e.addr, data: e.data, at_ns: now_ns() });
        self.sent.borrow_mut()[v] += 1;
    }

    /// Send what became deliverable.
    fn flush_pending(&self) {
        for v in 0..NVEC {
            if self.pba.borrow()[v] && self.deliverable(v) {
                self.pba.borrow_mut()[v] = false;
                self.send(v);
            }
        }
    }
}

impl MsixState {
    /// Function level reset: the capability returns to its power-on state.
    #[allow(dead_code)] // called with the `pcie` feature only
    pub(crate) fn flr_reset(&self) {
        self.enabled.set(false);
        self.fmask.set(false);
        *self.table.borrow_mut() = [MsixEntry { addr: 0, data: 0, masked: true }; NVEC];
        *self.pba.borrow_mut() = [false; NVEC];
    }
}

impl Default for MsixState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// An interrupt for the vector in `tag` (see [`NO_IRQ`]).
    pub(crate) fn msix_fire(&self, tag: u16) {
        let m = &self.nvme.msix;
        if tag & NO_IRQ != 0 || !m.enabled() {
            return;
        }
        let v = tag as usize;
        if v >= NVEC {
            m.bad.set(m.bad.get() + 1);
            return;
        }
        if m.deliverable(v) {
            m.send(v);
        } else {
            m.pba.borrow_mut()[v] = true;
        }
    }

    /// Is the NVMe `INTMS` mask in force for this vector?  Not while MSI-X is enabled.
    pub(crate) fn vector_masked(&self, iv: u16) -> bool {
        !self.nvme.msix.enabled() && self.regs.vector_masked(iv)
    }

    // ---- host API (the capability, table and PBA, as plain calls) --------------------------------------

    /// `(enable, function mask, table size)`.
    pub fn msix_control(&self) -> (bool, bool, usize) {
        (self.nvme.msix.enabled.get(), self.nvme.msix.fmask.get(), NVEC)
    }

    pub fn msix_set_enable(&self, on: bool) {
        self.nvme.msix.enabled.set(on);
        if on {
            self.release_held(false); // completions INTMS was holding
            self.nvme.msix.flush_pending();
        }
    }

    pub fn msix_set_function_mask(&self, on: bool) {
        self.nvme.msix.fmask.set(on);
        self.nvme.msix.flush_pending();
    }

    /// Write one table entry.  `false` if the vector does not exist.
    pub fn msix_table_write(&self, vector: usize, addr: u64, data: u32, masked: bool) -> bool {
        if vector >= NVEC {
            return false;
        }
        self.nvme.msix.table.borrow_mut()[vector] = MsixEntry { addr, data, masked };
        self.nvme.msix.flush_pending();
        true
    }

    pub fn msix_table_read(&self, vector: usize) -> Option<MsixEntry> {
        self.nvme.msix.table.borrow().get(vector).copied()
    }

    /// The pending bit array as a bit mask (bit `v` = vector `v`).
    pub fn msix_pba(&self) -> u32 {
        self.nvme.msix.pba.borrow().iter().enumerate().fold(0, |a, (v, p)| a | (u32::from(*p) << v))
    }

    /// Messages sent since the last call.
    pub fn msix_take_messages(&self) -> Vec<MsixMessage> {
        self.nvme.msix.log.borrow_mut().drain(..).collect() // (keeps the reserved capacity)
    }

    /// Messages sent on `vector` since power-on.
    pub fn msix_sent(&self, vector: usize) -> u32 {
        self.nvme.msix.sent.borrow().get(vector).copied().unwrap_or(0)
    }

    pub fn msix_bad_vectors(&self) -> u32 {
        self.nvme.msix.bad.get()
    }
}

// ---- Interrupt Vector Configuration (FID 09h) ----------------------------------------------------------

impl Ssd {
    /// Set Features 09h: `CDW11` = IV (15:0), CD (bit 16).  CD = 1 turns interrupt coalescing off for that vector: its
    /// completions are delivered at once even when FID 08h has an aggregation time.  Not saveable.
    pub(crate) fn admin_set_ivc(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let (iv, cd) = ((cmd.cdw11 & 0xFFFF) as usize, cmd.cdw11 >> 16 & 1);
        if iv >= NVEC || cmd.cdw11 >> 17 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let m = self.nvme.ivcd.get();
        self.nvme.ivcd.set(if cd != 0 { m | 1 << iv } else { m & !(1 << iv) });
        (NvmeStatus::SUCCESS, 0)
    }

    /// Get Features 09h for the vector in `CDW11`; returns IV | CD << 16.
    pub(crate) fn admin_get_ivc(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let sel = (cmd.cdw10 >> 8) & 7;
        let iv = (cmd.cdw11 & 0xFFFF) as usize;
        if iv >= NVEC || cmd.cdw11 >> 16 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        match sel {
            0 => (NvmeStatus::SUCCESS, iv as u32 | (self.nvme.ivcd.get() >> iv & 1) << 16),
            1 => (NvmeStatus::SUCCESS, iv as u32),
            2 => (NvmeStatus::SUCCESS, self.nvme.sf.value(FID_IRQ_VECTOR_CONFIG, iv as u32).unwrap_or(iv as u32)),
            3 => (NvmeStatus::SUCCESS, 0b101), // saveable, changeable
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    #[cfg(feature = "host")]
    /// Interrupt Vector Configuration of vector `iv`: is coalescing disabled?
    pub async fn get_irq_vector_config(&self, iv: u16) -> Result<bool, NvmeStatus> {
        let c = self.admin(AdminCmd { cdw11: u32::from(iv), ..AdminCmd::get_features(FID_IRQ_VECTOR_CONFIG, 0) }).await;
        if c.status.is_success() { Ok(c.dw0 >> 16 & 1 != 0) } else { Err(c.status) }
    }

    #[cfg(feature = "host")]
    pub async fn set_irq_vector_config(&self, iv: u16, coalescing_disabled: bool) -> NvmeStatus {
        let cmd = AdminCmd { cdw11: u32::from(iv) | u32::from(coalescing_disabled) << 16, ..AdminCmd::set_features(FID_IRQ_VECTOR_CONFIG, 0, false) };
        self.admin(cmd).await.status
    }
}
