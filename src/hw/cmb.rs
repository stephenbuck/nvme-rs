//! Controller Memory Buffer (feature `cmb`): a piece of the controller's own RAM that the host can reach through a PCIe
//! BAR, and that the controller can use for command data (and, as far as validation goes, queues).
//!
//! | Register | Offset | Value / behaviour |
//! |----------|--------|-------------------|
//! | CAP.CMBS | bit 57 | 1 |
//! | CMBLOC | 38h | BIR = 2 (BAR2), no CQ/data placement restrictions, OFST = 0 |
//! | CMBSZ | 3Ch | SQS = 1, CQS = 1, LISTS = 0, RDS = 1, WDS = 1 (changeable with [`Ssd::cmb_set_support`]), SZU = 0 (4 KiB), SZ = [`CMB_SIZE`] / 4 KiB |
//! | CMBMSC | 50h (64 bit) | bit 0 CRE (capabilities registers enable), bit 1 CMSE (CMB space enable, only settable with CRE), bits 63:12 CBA (controller base address: where the host mapped BAR2) |
//! | CMBSTS | 58h | bit 0 CBAI: CMSE was set with an unusable CBA |
//!
//! **Enabling.**  The host writes CMBMSC with CRE, CBA (the BAR2 address it assigned) and CMSE.  An unusable CBA (zero, or overlapping host
//! memory or controller DRAM) sets CBAI and leaves the CMB unmapped.  Clearing CMSE unmaps it.  A controller reset
//! clears CMBMSC and CMBSTS and forgets queue placement; the contents of the memory are *not* cleared by any reset the model has.
//!
//! **Host access.**  Through BAR2 (feature `pcie`: config space 18h / 1Ch, 64-bit prefetchable, [`CMB_SIZE`] bytes, default
//! [`BAR2_DEFAULT`]; memory reads and writes of any size 1..=8 through [`Ssd::pcie_mem_read`] / [`Ssd::pcie_mem_write`], independent of CMSE),
//! or the plain functions [`Ssd::cmb_write`] / [`Ssd::cmb_read`] (which skip the PCIe checks).
//!
//! **Controller access.**  With CMSE set the CMB sits in the DMA engine's address map at CBA.  A PRP / contiguous data pointer inside it is
//! a data buffer in the CMB: a Read command's data goes there if RDS, a Write command's data comes from there if WDS (otherwise the
//! chain ends in a bus error and the command completes with Data Transfer Error).  Such transfers do **not** cross the host link:
//! they run at [`CMB_MBPS`], need no bus mastering and are not hurt by a narrow or retraining link.  PRP *lists* and SGL segments
//! must stay in host memory (LISTS = 0).
//!
//! **Queues.**  Create I/O Submission / Completion Queue with PRP1 inside the mapped CMB is accepted (SQS / CQS = 1) and the placement is
//! recorded ([`Ssd::cmb_queue_in_cmb`]).  The model's queue entries live in the host API's channels, so placement changes no latency.
//! Without CMSE a queue address in the CMB window is simply unmapped and is refused as before.
//!
//! Layouts and bit positions are from memory of the NVMe specification and are unverified.

use core::cell::{Cell, RefCell};

use alloc::vec::Vec;

use crate::config::*;
use crate::system::Ssd;

pub const REG_CMBLOC: u32 = 0x38;
pub const REG_CMBSZ: u32 = 0x3C;
pub const REG_CMBMSC: u32 = 0x50;
pub const REG_CMBSTS: u32 = 0x58;
pub const CMBMSC_CRE: u64 = 1;
pub const CMBMSC_CMSE: u64 = 2;
pub const CMBSTS_CBAI: u32 = 1;
pub const CMBLOC_VALUE: u32 = 2;
pub const CMBSZ_SQS: u32 = 1;
pub const CMBSZ_CQS: u32 = 1 << 1;
pub const CMBSZ_LISTS: u32 = 1 << 2;
pub const CMBSZ_RDS: u32 = 1 << 3;
pub const CMBSZ_WDS: u32 = 1 << 4;
/// What the CMB supports (CMBSZ bits 4:0) unless [`Ssd::cmb_set_support`] says otherwise.
pub const CMBSZ_DEFAULT_SUPPORT: u32 = CMBSZ_SQS | CMBSZ_CQS | CMBSZ_RDS | CMBSZ_WDS;
const CMBSZ_SIZE_FIELD: u32 = ((CMB_SIZE / 4096) as u32) << 12;
/// BAR2 (feature `pcie`) before the host assigns it.
pub const BAR2_DEFAULT: u64 = 0xF004_0000;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CmbStats {
    /// Bytes the controller's DMA moved into / out of the CMB.
    pub dma_in_bytes: u64,
    pub dma_out_bytes: u64,
    /// Copies refused because RDS / WDS did not allow them.
    pub denied: u64,
    pub mmio_reads: u64,
    pub mmio_writes: u64,
    pub queues_placed: u64,
}

pub struct CmbState {
    support: Cell<u32>,
    msc: Cell<u64>,
    sts: Cell<u32>,
    bar_lo: Cell<u32>,
    bar_hi: Cell<u32>,
    sizing: Cell<(bool, bool)>,
    sq_in: RefCell<[bool; MAX_IO_QUEUES + 1]>,
    cq_in: RefCell<[bool; MAX_IO_QUEUES + 1]>,
    stats: Cell<CmbStats>,
}

impl CmbState {
    pub fn new() -> Self {
        CmbState {
            support: Cell::new(CMBSZ_DEFAULT_SUPPORT),
            msc: Cell::new(0),
            sts: Cell::new(0),
            bar_lo: Cell::new(BAR2_DEFAULT as u32),
            bar_hi: Cell::new((BAR2_DEFAULT >> 32) as u32),
            sizing: Cell::new((false, false)),
            sq_in: RefCell::new([false; MAX_IO_QUEUES + 1]),
            cq_in: RefCell::new([false; MAX_IO_QUEUES + 1]),
            stats: Cell::new(CmbStats::default()),
        }
    }

    fn bump(&self, f: impl FnOnce(&mut CmbStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }

    fn bar_base(&self) -> u64 {
        ((self.bar_hi.get() as u64) << 32 | self.bar_lo.get() as u64) & !(CMB_SIZE as u64 - 1) & !0xF
    }
}

impl Default for CmbState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    pub(crate) fn cmb_reg_read(&self, off: u32) -> Option<u32> {
        let c = &self.nvme.cmb;
        Some(match off {
            REG_CMBLOC => CMBLOC_VALUE,
            REG_CMBSZ => c.support.get() | CMBSZ_SIZE_FIELD,
            REG_CMBMSC => c.msc.get() as u32,
            0x54 => (c.msc.get() >> 32) as u32,
            REG_CMBSTS => c.sts.get(),
            _ => return None,
        })
    }

    /// Returns `true` when `off` is a CMB register (the write was handled).
    pub(crate) fn cmb_reg_write(&self, off: u32, v: u32) -> bool {
        let c = &self.nvme.cmb;
        match off {
            REG_CMBLOC | REG_CMBSZ | REG_CMBSTS => {} // read only
            REG_CMBMSC => self.cmb_set_msc(c.msc.get() & !0xFFFF_FFFF | v as u64),
            0x54 => self.cmb_set_msc(c.msc.get() & 0xFFFF_FFFF | (v as u64) << 32),
            _ => return false,
        }
        true
    }

    fn cmb_set_msc(&self, v: u64) {
        let c = &self.nvme.cmb;
        let cre = v & CMBMSC_CRE;
        let cmse = if cre != 0 { v & CMBMSC_CMSE } else { 0 };
        let cba = v & !0xFFF;
        c.msc.set(cre | cmse | cba);
        let mut mem = self.mem.borrow_mut();
        mem.cmb_on = false;
        c.sts.set(0);
        if cmse != 0 {
            let len = CMB_SIZE as u64;
            let overlaps = |base: u64, size: u64| cba < base + size && base < cba + len;
            if cba == 0 || overlaps(HOST_MEM_BASE, HOST_MEM_SIZE as u64) || overlaps(DEV_DRAM_BASE, DEV_DRAM_SIZE as u64) || cba.checked_add(len).is_none() {
                c.sts.set(CMBSTS_CBAI);
            } else {
                mem.cmb_on = true;
                mem.cmb_base = cba;
                mem.cmb_rds = c.support.get() & CMBSZ_RDS != 0;
                mem.cmb_wds = c.support.get() & CMBSZ_WDS != 0;
            }
        }
    }

    /// Controller reset: CMBMSC / CMBSTS clear, queue placement is forgotten, the memory keeps its contents.
    pub(crate) fn cmb_reset(&self) {
        let c = &self.nvme.cmb;
        c.msc.set(0);
        c.sts.set(0);
        *c.sq_in.borrow_mut() = [false; MAX_IO_QUEUES + 1];
        *c.cq_in.borrow_mut() = [false; MAX_IO_QUEUES + 1];
        let mut mem = self.mem.borrow_mut();
        mem.cmb_on = false;
    }

    /// May a queue be created with its memory at `prp1`?  Inside the mapped CMB it needs SQS / CQS.
    pub(crate) fn cmb_queue_allowed(&self, sq: bool, prp1: u64) -> bool {
        if !self.mem.borrow().in_cmb(prp1, 1) {
            return true;
        }
        self.nvme.cmb.support.get() & if sq { CMBSZ_SQS } else { CMBSZ_CQS } != 0
    }

    /// Record where a freshly created queue lives.
    pub(crate) fn cmb_note_queue(&self, sq: bool, qid: usize, prp1: u64) {
        let c = &self.nvme.cmb;
        let inside = self.mem.borrow().in_cmb(prp1, 1);
        if sq { c.sq_in.borrow_mut()[qid] = inside } else { c.cq_in.borrow_mut()[qid] = inside }
        if inside {
            c.bump(|s| s.queues_placed += 1);
        }
    }

    pub(crate) fn cmb_forget_queue(&self, sq: bool, qid: usize) {
        let c = &self.nvme.cmb;
        if sq { c.sq_in.borrow_mut()[qid] = false } else { c.cq_in.borrow_mut()[qid] = false }
    }

    // ---- BAR2 ---------------------------------------------------------------------------------------------

    #[cfg(feature = "pcie")]
    pub(crate) fn cmb_cfg_read(&self, off: u16) -> u32 {
        let c = &self.nvme.cmb;
        match off {
            0x18 => {
                if c.sizing.get().0 {
                    (!(CMB_SIZE as u32 - 1) & !0xF) | 0xC
                } else {
                    (c.bar_lo.get() & !(CMB_SIZE as u32 - 1) & !0xF) | 0xC // 64-bit, prefetchable
                }
            }
            _ => {
                if c.sizing.get().1 {
                    (!(CMB_SIZE as u64 - 1) >> 32) as u32
                } else {
                    c.bar_hi.get()
                }
            }
        }
    }

    #[cfg(feature = "pcie")]
    pub(crate) fn cmb_cfg_write(&self, off: u16, v: u32) {
        let c = &self.nvme.cmb;
        let (s0, s1) = c.sizing.get();
        match off {
            0x18 if v == 0xFFFF_FFFF => c.sizing.set((true, s1)),
            0x18 => {
                c.sizing.set((false, s1));
                c.bar_lo.set(v & !(CMB_SIZE as u32 - 1) & !0xF);
            }
            _ if v == 0xFFFF_FFFF => c.sizing.set((s0, true)),
            _ => {
                c.sizing.set((s0, false));
                c.bar_hi.set(v);
            }
        }
    }

    /// Where BAR2 (the CMB) currently is.
    #[cfg(feature = "pcie")]
    pub fn pcie_bar2(&self) -> u64 {
        self.nvme.cmb.bar_base()
    }

    /// BAR2 memory read.  `None` = not a BAR2 address (try BAR0); `Some(None)` = unsupported request.
    #[cfg(feature = "pcie")]
    pub(crate) fn cmb_bar_read(&self, addr: u64, len: usize) -> Option<Option<u64>> {
        let c = &self.nvme.cmb;
        let base = c.bar_base();
        if base == 0 || addr < base || addr >= base + CMB_SIZE as u64 {
            return None;
        }
        if !self.pcie_mem_enabled() || !matches!(len, 1 | 2 | 4 | 8) || addr + len as u64 > base + CMB_SIZE as u64 {
            return Some(None);
        }
        c.bump(|s| s.mmio_reads += 1);
        let o = (addr - base) as usize;
        let m = self.mem.borrow();
        let mut b = [0u8; 8];
        b[..len].copy_from_slice(&m.cmb[o..o + len]);
        Some(Some(u64::from_le_bytes(b)))
    }

    #[cfg(feature = "pcie")]
    pub(crate) fn cmb_bar_write(&self, addr: u64, len: usize, val: u64) -> Option<bool> {
        let c = &self.nvme.cmb;
        let base = c.bar_base();
        if base == 0 || addr < base || addr >= base + CMB_SIZE as u64 {
            return None;
        }
        if !self.pcie_mem_enabled() || !matches!(len, 1 | 2 | 4 | 8) || addr + len as u64 > base + CMB_SIZE as u64 {
            return Some(false);
        }
        c.bump(|s| s.mmio_writes += 1);
        let o = (addr - base) as usize;
        self.mem.borrow_mut().cmb[o..o + len].copy_from_slice(&val.to_le_bytes()[..len]);
        Some(true)
    }

    // ---- host API -----------------------------------------------------------------------------------------

    /// Enable the CMB with the host's BAR2 address as controller base address.  `false` = CBAI (unusable address).
    pub fn cmb_enable(&self, cba: u64) -> bool {
        self.reg_write64(REG_CMBMSC, CMBMSC_CRE | CMBMSC_CMSE | (cba & !0xFFF));
        self.reg_read32(REG_CMBSTS) & CMBSTS_CBAI == 0
    }

    /// Clear CMSE (CRE stays set).
    pub fn cmb_disable(&self) {
        let v = self.reg_read64(REG_CMBMSC) & !CMBMSC_CMSE;
        self.reg_write64(REG_CMBMSC, v);
    }

    /// (mapped, controller base address) as the controller sees it.
    pub fn cmb_mapped(&self) -> (bool, u64) {
        let m = self.mem.borrow();
        (m.cmb_on, m.cmb_base)
    }

    /// Bus address of byte `off` of the CMB (valid while mapped).
    pub fn cmb_addr(&self, off: usize) -> u64 {
        self.mem.borrow().cmb_base + off as u64
    }

    pub fn cmb_write(&self, off: usize, data: &[u8]) -> bool {
        let mut m = self.mem.borrow_mut();
        if off + data.len() > m.cmb.len() {
            return false;
        }
        m.cmb[off..off + data.len()].copy_from_slice(data);
        true
    }

    pub fn cmb_read(&self, off: usize, len: usize) -> Option<Vec<u8>> {
        let m = self.mem.borrow();
        (off + len <= m.cmb.len()).then(|| m.cmb[off..off + len].to_vec())
    }

    /// Choose what CMBSZ advertises (any of `CMBSZ_SQS`, `CQS`, `RDS`, `WDS`; `LISTS` is not supported and ignored).
    /// Takes effect at the next enable.
    pub fn cmb_set_support(&self, flags: u32) {
        self.nvme.cmb.support.set(flags & (CMBSZ_SQS | CMBSZ_CQS | CMBSZ_RDS | CMBSZ_WDS));
    }

    /// Is queue `qid` (submission if `sq`) placed in the CMB?
    pub fn cmb_queue_in_cmb(&self, sq: bool, qid: usize) -> bool {
        let c = &self.nvme.cmb;
        if sq { c.sq_in.borrow()[qid] } else { c.cq_in.borrow()[qid] }
    }

    pub fn cmb_stats(&self) -> CmbStats {
        let m = self.mem.borrow();
        CmbStats { dma_in_bytes: m.cmb_in_bytes, dma_out_bytes: m.cmb_out_bytes, denied: m.cmb_denied, ..self.nvme.cmb.stats.get() }
    }
}
