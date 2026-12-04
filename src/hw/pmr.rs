//! Persistent Memory Region (feature `pmr`): memory the host reaches through a PCIe BAR (BAR4) and that keeps its contents when the power goes.
//!
//! | Register | Offset | Value / behaviour |
//! |----------|--------|-------------------|
//! | CAP.PMRS | bit 56 | 1 |
//! | PMRCAP | E00h | RDS (bit 3) and WDS (bit 4) = 1, BIR (7:5) = 4, PMRTU (9:8) = 0 (500 ms units), PMRWBM (13:10) = [`PMRWBM_READ`], PMRTO (23:16) = 1, CMSS (24) = 0 |
//! | PMRCTL | E04h | EN (bit 0).  Writing 1 makes the region ready, writing 0 not ready, at once |
//! | PMRSTS | E08h | ERR (7:0) = 0, NRDY (8), HSTS (11:9) = 0 (healthy), CBAI (12): CMSE was set with an unusable base address |
//! | PMREBS | E0Ch | PMRSZU (3:0) = 1 (KiB), RBB (4) = 0, PMRWBZ (31:8) = 0: there is no elasticity buffer to report; the host flushes explicitly |
//! | PMRSWTP | E10h | PMRSWTU (3:0) = 2 (MB/s), PMRSWTV (31:8) = [`PMR_MBPS`] |
//! | PMRMSCL / PMRMSCU | E14h / E18h | CMSE (bit 1, PMRMSCL), CBA (bits 31:12 and the upper dword): where the host mapped BAR4 |
//!
//! **Host access.**  Through BAR4 (feature `pcie`: config space 20h / 24h, 64-bit prefetchable, [`PMR_SIZE`] bytes, default [`BAR4_DEFAULT`]) with
//! [`Ssd::pcie_mem_read`] / [`Ssd::pcie_mem_write`] (1, 2, 4 or 8 bytes), or [`Ssd::pmr_write`] / [`Ssd::pmr_read`].  A BAR access needs memory space
//! enabled and PMRCTL.EN = 1 with the region ready; otherwise it is an Unsupported Request.  CMSE does not gate it (as for the CMB).
//!
//! **Persistence and the write barrier.**  The contents survive a controller reset, a subsystem reset and [`Ssd::power_cycle`] (and, with a
//! backing, the process).  A write is *persistent* once the host has made it so by the write barrier the controller advertises in PMRWBM:
//! here **a memory read of any PMR location** (a read is ordered behind all earlier writes and the controller makes them durable before it
//! answers; [`Ssd::pmr_flush`] does the same).  By default writes are durable at once, so a power cut loses nothing.  With
//! [`Ssd::pmr_set_lossy`] the model keeps an undo log of the writes that were not yet made persistent, and a power loss ([`Ssd::power_cycle`] or an
//! abrupt `NSSR`, the shell's `powerfail nssr confirm`) rolls them back (the log holds [`UNDO_MAX`] writes; older ones are made durable, as an elasticity buffer that
//! overflowed would).  A controller reset alone loses nothing.
//!
//! **Backing.**  [`PmrBacking`] is where the durable bytes are kept outside the process (`hw/file_pmr.rs`: a file, `pmr.img` in a drive directory).  It is
//! loaded when attached and written through whenever bytes become durable.
//!
//! **Not modelled**: the PMR as a DMA target for command data (RDS / WDS are advertised so a host may place data there, but a data pointer in the PMR is not
//! in the controller's address map), the elasticity buffer, PMRSTS.HSTS other than healthy, the Persistent Memory Region Flush and the
//! other barrier mechanisms of PMRWBM, and CMSS.  **Layouts and bit positions are from memory of the NVMe specification and are unverified.**

use core::cell::{Cell, RefCell};

use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;

use crate::config::*;
use crate::system::Ssd;

pub const REG_PMRCAP: u32 = 0xE00;
pub const REG_PMRCTL: u32 = 0xE04;
pub const REG_PMRSTS: u32 = 0xE08;
pub const REG_PMREBS: u32 = 0xE0C;
pub const REG_PMRSWTP: u32 = 0xE10;
pub const REG_PMRMSCL: u32 = 0xE14;
pub const REG_PMRMSCU: u32 = 0xE18;
pub const PMRCTL_EN: u32 = 1;
pub const PMRSTS_NRDY: u32 = 1 << 8;
pub const PMRSTS_CBAI: u32 = 1 << 12;
pub const PMRMSC_CMSE: u32 = 1 << 1;
/// PMRWBM value: a read of any location makes the earlier writes persistent.
pub const PMRWBM_READ: u32 = 2;
pub const PMRCAP_VALUE: u32 = (1 << 3) | (1 << 4) | (4 << 5) | (PMRWBM_READ << 10) | (1 << 16);
/// The size of the region, bytes (BAR4).
pub const PMR_SIZE: usize = 128 * 1024;
/// Sustained write throughput advertised in PMRSWTP, MB/s.
pub const PMR_MBPS: u32 = 2_000;
/// BAR4 before the host assigns it.
pub const BAR4_DEFAULT: u64 = 0xF008_0000;
/// Un-persisted writes remembered when the region is lossy.
pub const UNDO_MAX: usize = 256;
/// Old bytes one undo entry holds; a longer write takes one entry per this many bytes.
pub const UNDO_BYTES: usize = 64;

/// One remembered write: where, how many bytes, and what was there.
#[derive(Clone, Copy)]
struct Undo {
    off: usize,
    len: usize,
    old: [u8; UNDO_BYTES],
}

/// The undo log: a ring of [`UNDO_MAX`] entries allocated once (with the log), so a write allocates nothing.  Oldest first.
struct UndoLog {
    e: Box<[Undo]>,
    head: usize,
    len: usize,
}

impl UndoLog {
    fn new() -> Self {
        UndoLog { e: vec![Undo { off: 0, len: 0, old: [0; UNDO_BYTES] }; UNDO_MAX].into_boxed_slice(), head: 0, len: 0 }
    }
    /// Append an entry; when the ring is full the oldest entry is dropped and returned (it becomes durable).
    fn push(&mut self, u: Undo) -> Option<Undo> {
        let evicted = (self.len == UNDO_MAX).then(|| {
            let o = self.e[self.head];
            self.head = (self.head + 1) % UNDO_MAX;
            self.len -= 1;
            o
        });
        let at = (self.head + self.len) % UNDO_MAX;
        self.e[at] = u;
        self.len += 1;
        evicted
    }
    /// The entry `i` places from the oldest.
    fn nth(&self, i: usize) -> &Undo {
        &self.e[(self.head + i) % UNDO_MAX]
    }
    fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }
}

impl Default for UndoLog {
    fn default() -> Self {
        Self::new()
    }
}

/// Where the durable bytes of the region live outside the process.
pub trait PmrBacking {
    /// The stored contents, or `None` when the backing is new.  A stored image of another size is an error.
    #[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
    fn load(&mut self) -> Result<Option<Vec<u8>>, ()>;
    /// Make `data` the contents of the region at `off`.
    #[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
    fn store(&mut self, off: usize, data: &[u8]) -> Result<(), ()>;
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PmrStats {
    pub mmio_reads: u64,
    pub mmio_writes: u64,
    /// Barriers (a read of the region, or `pmr_flush`) that made un-persisted writes durable.
    pub flushes: u64,
    /// Writes rolled back by a power loss, and bytes they covered.
    pub lost_writes: u64,
    pub lost_bytes: u64,
    /// Backing stores that failed (the bytes stay in memory).
    pub backing_errors: u64,
}

pub struct PmrState {
    mem: RefCell<Vec<u8>>,
    /// Old bytes of writes not yet persistent, oldest first.
    undo: RefCell<UndoLog>,
    lossy: Cell<bool>,
    ctl: Cell<u32>,
    /// Virtual time at which the region becomes ready (0 = not enabled).
    msc: Cell<u64>,
    sts: Cell<u32>,
    bar_lo: Cell<u32>,
    bar_hi: Cell<u32>,
    sizing: Cell<(bool, bool)>,
    stats: Cell<PmrStats>,
    backing: RefCell<Option<Box<dyn PmrBacking>>>,
}

impl core::fmt::Debug for PmrState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PmrState").finish_non_exhaustive()
    }
}

/// What a power cycle keeps: the contents (as they are now, with the log of what is not persistent yet), the setting and the backing.
pub struct PmrPersist {
    mem: Vec<u8>,
    undo: UndoLog,
    lossy: bool,
    stats: PmrStats,
    bar: (u32, u32),
    backing: Option<Box<dyn PmrBacking>>,
}

impl core::fmt::Debug for PmrPersist {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PmrPersist").finish_non_exhaustive()
    }
}

impl PmrState {
    #[must_use]
    pub fn new() -> Self {
        PmrState {
            mem: RefCell::new(vec![0; PMR_SIZE]),
            undo: RefCell::new(UndoLog::new()),
            lossy: Cell::new(false),
            ctl: Cell::new(0),
            msc: Cell::new(0),
            sts: Cell::new(0),
            bar_lo: Cell::new(BAR4_DEFAULT as u32),
            bar_hi: Cell::new((BAR4_DEFAULT >> 32) as u32),
            sizing: Cell::new((false, false)),
            stats: Cell::new(PmrStats::default()),
            backing: RefCell::new(None),
        }
    }

    pub(crate) fn persist(&self) -> PmrPersist {
        PmrPersist {
            mem: self.mem.take(),
            undo: self.undo.take(),
            lossy: self.lossy.get(),
            stats: self.stats.get(),
            bar: (self.bar_lo.get(), self.bar_hi.get()),
            backing: self.backing.take(),
        }
    }

    pub(crate) fn restore(&self, p: PmrPersist) {
        *self.mem.borrow_mut() = p.mem;
        *self.undo.borrow_mut() = p.undo;
        self.lossy.set(p.lossy);
        self.stats.set(p.stats);
        self.bar_lo.set(p.bar.0);
        self.bar_hi.set(p.bar.1);
        *self.backing.borrow_mut() = p.backing;
    }

    fn bump(&self, f: impl FnOnce(&mut PmrStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }

    fn bar_base(&self) -> u64 {
        (u64::from(self.bar_hi.get()) << 32 | u64::from(self.bar_lo.get())) & !(PMR_SIZE as u64 - 1) & !0xF
    }

    fn store(&self, off: usize, len: usize) {
        if let Some(b) = self.backing.borrow_mut().as_mut() {
            let m = self.mem.borrow();
            if b.store(off, &m[off..off + len]).is_err() {
                self.bump(|s| s.backing_errors += 1);
            }
        }
    }

    /// Write `data` at `off` (checked by the caller).  A lossy region remembers the old bytes in the (preallocated) undo ring, `UNDO_BYTES` per entry.
    fn put(&self, off: usize, data: &[u8]) {
        if self.lossy.get() {
            let mut at = off;
            for chunk in data.chunks(UNDO_BYTES) {
                let mut u = Undo { off: at, len: chunk.len(), old: [0; UNDO_BYTES] };
                u.old[..chunk.len()].copy_from_slice(&self.mem.borrow()[at..at + chunk.len()]);
                let evicted = self.undo.borrow_mut().push(u); // the oldest write overflows the buffer: it becomes durable
                if let Some(o) = evicted {
                    self.store(o.off, o.len);
                }
                at += chunk.len();
            }
            self.mem.borrow_mut()[off..off + data.len()].copy_from_slice(data);
        } else {
            self.mem.borrow_mut()[off..off + data.len()].copy_from_slice(data);
            self.store(off, data.len());
        }
    }

    /// Make every write durable.
    fn barrier(&self) {
        let n = self.undo.borrow().len;
        if n == 0 {
            return;
        }
        for i in 0..n {
            let (o, l) = {
                let u = self.undo.borrow();
                let e = u.nth(i);
                (e.off, e.len)
            };
            self.store(o, l);
        }
        self.undo.borrow_mut().clear();
        self.bump(|s| s.flushes += 1);
    }

    /// A power loss: writes that were not persistent are rolled back (newest first).
    fn lose_unflushed(&self) {
        let n = self.undo.borrow().len;
        let mut bytes = 0u64;
        for i in (0..n).rev() {
            let u = self.undo.borrow();
            let e = u.nth(i);
            self.mem.borrow_mut()[e.off..e.off + e.len].copy_from_slice(&e.old[..e.len]);
            bytes += e.len as u64;
        }
        self.undo.borrow_mut().clear();
        if n != 0 {
            self.bump(|s| {
                s.lost_writes += n as u64;
                s.lost_bytes += bytes;
            });
        }
    }

    #[cfg_attr(not(feature = "shell"), allow(dead_code))]
    pub(crate) fn lossy(&self) -> bool {
        self.lossy.get()
    }

    pub(crate) fn power_loss(&self) {
        self.lose_unflushed();
    }

    fn ready(&self) -> bool {
        self.ctl.get() & PMRCTL_EN != 0
    }
}

impl Default for PmrState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    pub(crate) fn pmr_reg_read(&self, off: u32) -> Option<u32> {
        let p = &self.nvme.pmr;
        Some(match off {
            REG_PMRCAP => PMRCAP_VALUE,
            REG_PMRCTL => p.ctl.get(),
            REG_PMRSTS => p.sts.get() | if p.ready() { 0 } else { PMRSTS_NRDY },
            REG_PMREBS => 1, // PMRSZU = KiB, no elasticity buffer
            REG_PMRSWTP => 2 | PMR_MBPS << 8,
            REG_PMRMSCL => p.msc.get() as u32,
            REG_PMRMSCU => (p.msc.get() >> 32) as u32,
            _ => return None,
        })
    }

    /// `true` when `off` is a PMR register (the write was handled).
    pub(crate) fn pmr_reg_write(&self, off: u32, v: u32) -> bool {
        let p = &self.nvme.pmr;
        match off {
            REG_PMRCAP | REG_PMRSTS | REG_PMREBS | REG_PMRSWTP => {} // read only
            REG_PMRCTL => {
                p.ctl.set(v & PMRCTL_EN);
            }
            REG_PMRMSCL => self.pmr_set_msc(p.msc.get() & !0xFFFF_FFFF | u64::from(v & (PMRMSC_CMSE | 0xFFFF_F000))),
            REG_PMRMSCU => self.pmr_set_msc(p.msc.get() & 0xFFFF_FFFF | u64::from(v) << 32),
            _ => return false,
        }
        true
    }

    fn pmr_set_msc(&self, v: u64) {
        let p = &self.nvme.pmr;
        p.msc.set(v);
        p.sts.set(0);
        if v & u64::from(PMRMSC_CMSE) != 0 {
            let (cba, len) = (v & !0xFFF, PMR_SIZE as u64);
            let overlaps = |base: u64, size: u64| cba < base + size && base < cba + len;
            if cba == 0 || cba.checked_add(len).is_none() || overlaps(HOST_MEM_BASE, HOST_MEM_SIZE as u64) || overlaps(DEV_DRAM_BASE, DEV_DRAM_SIZE as u64) {
                p.sts.set(PMRSTS_CBAI);
            }
        }
    }

    /// Controller reset: PMRCTL, PMRMSC and PMRSTS clear (the region is not ready until the host enables it again); the contents stay.
    pub(crate) fn pmr_reset(&self) {
        let p = &self.nvme.pmr;
        p.ctl.set(0);
        p.msc.set(0);
        p.sts.set(0);
    }

    /// Power was lost: writes that were not persistent are rolled back (when the region is lossy).
    pub(crate) fn pmr_power_loss(&self) {
        self.nvme.pmr.lose_unflushed();
    }

    // ---- BAR4 ---------------------------------------------------------------------------------------------

    #[cfg(feature = "pcie")]
    pub(crate) fn pmr_cfg_read(&self, off: u16) -> u32 {
        let c = &self.nvme.pmr;
        match off {
            0x20 => {
                if c.sizing.get().0 {
                    (!(PMR_SIZE as u32 - 1) & !0xF) | 0xC
                } else {
                    (c.bar_lo.get() & !(PMR_SIZE as u32 - 1) & !0xF) | 0xC // 64-bit, prefetchable
                }
            }
            _ => {
                if c.sizing.get().1 {
                    (!(PMR_SIZE as u64 - 1) >> 32) as u32
                } else {
                    c.bar_hi.get()
                }
            }
        }
    }

    #[cfg(feature = "pcie")]
    pub(crate) fn pmr_cfg_write(&self, off: u16, v: u32) {
        let c = &self.nvme.pmr;
        let (s0, s1) = c.sizing.get();
        match off {
            0x20 if v == 0xFFFF_FFFF => c.sizing.set((true, s1)),
            0x20 => {
                c.sizing.set((false, s1));
                c.bar_lo.set(v & !(PMR_SIZE as u32 - 1) & !0xF);
            }
            _ if v == 0xFFFF_FFFF => c.sizing.set((s0, true)),
            _ => {
                c.sizing.set((s0, false));
                c.bar_hi.set(v);
            }
        }
    }

    /// Where BAR4 (the PMR) currently is.
    #[cfg(feature = "pcie")]
    pub fn pcie_bar4(&self) -> u64 {
        self.nvme.pmr.bar_base()
    }

    /// BAR4 memory read; it is also the write barrier.  `None` = not a BAR4 address; `Some(None)` = unsupported request.
    #[cfg(feature = "pcie")]
    pub(crate) fn pmr_bar_read(&self, addr: u64, len: usize) -> Option<Option<u64>> {
        let c = &self.nvme.pmr;
        let base = c.bar_base();
        if base == 0 || addr < base || addr >= base + PMR_SIZE as u64 {
            return None;
        }
        if !self.pcie_mem_enabled() || !c.ready() || !matches!(len, 1 | 2 | 4 | 8) || addr + len as u64 > base + PMR_SIZE as u64 {
            return Some(None);
        }
        c.bump(|s| s.mmio_reads += 1);
        c.barrier();
        let o = (addr - base) as usize;
        let mut b = [0u8; 8];
        b[..len].copy_from_slice(&c.mem.borrow()[o..o + len]);
        Some(Some(u64::from_le_bytes(b)))
    }

    #[cfg(feature = "pcie")]
    pub(crate) fn pmr_bar_write(&self, addr: u64, len: usize, val: u64) -> Option<bool> {
        let c = &self.nvme.pmr;
        let base = c.bar_base();
        if base == 0 || addr < base || addr >= base + PMR_SIZE as u64 {
            return None;
        }
        if !self.pcie_mem_enabled() || !c.ready() || !matches!(len, 1 | 2 | 4 | 8) || addr + len as u64 > base + PMR_SIZE as u64 {
            return Some(false);
        }
        c.bump(|s| s.mmio_writes += 1);
        c.put((addr - base) as usize, &val.to_le_bytes()[..len]);
        Some(true)
    }

    // ---- host API -----------------------------------------------------------------------------------------

    /// Enable the region (PMRCTL.EN) and map it at the host's BAR4 address (PMRMSC.CMSE and CBA).  `false` = CBAI (unusable address).
    pub fn pmr_enable(&self, cba: u64) -> bool {
        self.reg_write32(REG_PMRMSCU, (cba >> 32) as u32);
        self.reg_write32(REG_PMRMSCL, (cba as u32 & 0xFFFF_F000) | PMRMSC_CMSE);
        self.reg_write32(REG_PMRCTL, PMRCTL_EN);
        self.reg_read32(REG_PMRSTS) & PMRSTS_CBAI == 0
    }

    /// Write `data` at `off` of the region (skips the PCIe checks and the enable).  `false` = out of range.
    pub fn pmr_write(&self, off: usize, data: &[u8]) -> bool {
        if off.checked_add(data.len()).is_none_or(|e| e > PMR_SIZE) {
            return false;
        }
        self.nvme.pmr.put(off, data);
        true
    }

    /// Read `len` bytes at `off` (what the host would see now, persistent or not).  Does not act as a barrier.
    pub fn pmr_read(&self, off: usize, len: usize) -> Option<Vec<u8>> {
        let m = self.nvme.pmr.mem.borrow();
        (off.checked_add(len)? <= PMR_SIZE).then(|| m[off..off + len].to_vec())
    }

    /// The write barrier: everything written so far becomes persistent.
    pub fn pmr_flush(&self) {
        self.nvme.pmr.barrier();
    }

    /// With `true`, writes that were not made persistent are lost at a power loss (default `false`: writes are durable at once).
    pub fn pmr_set_lossy(&self, lossy: bool) {
        if !lossy {
            self.nvme.pmr.barrier(); // what the log holds is durable from now on
        }
        self.nvme.pmr.lossy.set(lossy);
    }

    /// Writes since the last barrier that a power loss would take back.
    pub fn pmr_unflushed(&self) -> usize {
        self.nvme.pmr.undo.borrow().len
    }

    /// Keep the durable bytes in `backing`: its contents (if any) become the region, and what becomes durable is written to it.
    #[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
    pub fn pmr_attach_backing(&self, mut backing: Box<dyn PmrBacking>) -> Result<(), ()> {
        if let Some(b) = backing.load()? {
            if b.len() != PMR_SIZE {
                return Err(());
            }
            *self.nvme.pmr.mem.borrow_mut() = b;
            self.nvme.pmr.undo.borrow_mut().clear();
        } else {
            backing.store(0, &self.nvme.pmr.mem.borrow())?;
        }
        *self.nvme.pmr.backing.borrow_mut() = Some(backing);
        Ok(())
    }

    pub fn pmr_stats(&self) -> PmrStats {
        self.nvme.pmr.stats.get()
    }
}
