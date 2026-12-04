//! PCIe function model (feature `pcie`): what the host sees of the controller as a PCI Express endpoint.
//!
//! **Config space** (type 0 header, 4 KiB; [`Ssd::pcie_cfg_read`] / [`Ssd::pcie_cfg_write`], dword access):
//!
//! | Offset | Content |
//! |---|---|
//! | 00h | vendor / device ID (vendor from Identify Controller, device [`DEVICE_ID`]) |
//! | 04h | command (I/O space 0, **memory space enable** bit 1, **bus master enable** bit 2, INTx disable bit 10) and status (capability list) |
//! | 08h | revision 1, class code 010802h (NVM Express) |
//! | 10h / 14h | BAR0: 64-bit non-prefetchable memory, [`BAR0_SIZE`] bytes, with the all-ones sizing protocol; preset to [`BAR0_DEFAULT`] |
//! | 2Ch | subsystem IDs;  34h capability pointer (40h);  3Ch interrupt line, pin INTA |
//! | 40h | Power Management capability: PMCSR power state D0 or D3hot (1 and 2 are not supported and ignored), NoSoftReset set |
//! | 50h | MSI-X capability, wired to `src/features/msix.rs`: table size, function mask, enable; table at BAR0 + 2000h, PBA at BAR0 + 3000h |
//! | 60h | PCI Express capability (endpoint): MPS 128 / 256 / 512, MRRS, FLR, link capabilities and status, ASPM control |
//! | 100h | SR-IOV extended capability (`src/virtualization/sriov.rs`), next pointer to AER |
//! | 180h | Advanced Error Reporting: uncorrectable / correctable status (write 1 to clear), masks, severity, first error pointer |
//!
//! **BAR0 MMIO** ([`Ssd::pcie_mem_read`] / [`Ssd::pcie_mem_write`], 1, 2, 4 or 8 byte accesses): 0000h registers (the
//! controller registers of `src/controller/regs.rs`), 1000h doorbells (write only, validated by the same code as before), 2000h MSI-X table
//! (16 bytes per vector), 3000h pending bit array.  An access is a *Unsupported Request* (reads return `None`, writes `false`) when memory
//! space is disabled, the function is not in D0, the address misses BAR0, or it is malformed (crosses a dword with size < 8).
//!
//! **Link.**  The link trains to Gen3 x4 ([`LINK_MAX_SPEED`] / [`LINK_MAX_WIDTH`] are the capabilities: Gen4 x4).  Usable bandwidth is
//! `lanes x per-lane rate x MPS / (MPS + 26)` (8b/10b for Gen1/2, 128b/130b above, 26 bytes of TLP, framing and DLLP overhead per
//! TLP); it is reported, transfers take no modelled time.  [`Ssd::pcie_set_target_link`] + [`Ssd::pcie_retrain`] (or Link Control bit 5)
//! change the link at once.  Read request size (MRRS) and completion credits are reported and change nothing.
//!
//! **Bus mastering.**  With command bit 2 clear, or in D3hot, a DMA chain that touches host memory ends in a bus error, so the
//! command completes with Data Transfer Error.  The function starts enumerated (memory space and bus master on) because the other
//! test hosts of this crate never configure it.
//!
//! **Errors.**  [`Ssd::pcie_inject`] sets an AER status bit and the Device Status bit.  Poisoned TLP, completion timeout, completer abort and unsupported
//! request also fail the next DMA chain that touches host memory.  An unmasked uncorrectable error with severity *fatal* sets
//! `CSTS.CFS`.  Default severity makes DLP, surprise down, flow control, receiver overflow and malformed TLP fatal.
//!
//! **FLR** (Device Control bit 15, or [`Ssd::pcie_flr`]): the controller returns to its power-on state (`hold_in_reset`), MSI-X is cleared,
//! command and power state are reset; BAR0, AER and the link survive.  SR-IOV is not touched.
//!
//! Not modelled: INTx, MSI (single), ASPM timing, Link Control 2, ATS / PASID, TLP-level flow control, surprise removal, hot reset.
//! All offsets and bit positions are from memory of the PCIe and NVMe specifications and are unverified.

use core::cell::Cell;

use crate::msix::NVEC;
use crate::regs::*;
use crate::system::Ssd;

pub const DEVICE_ID: u16 = 0x5F00;
pub const BAR0_SIZE: u64 = 16 * 1024;
pub const BAR0_DEFAULT: u64 = 0xF000_0000;
pub const MSIX_TABLE_OFFSET: u64 = 0x2000;
pub const MSIX_PBA_OFFSET: u64 = 0x3000;
pub const AER_OFFSET: u16 = 0x180;
pub const CAP_PM: u16 = 0x40;
pub const CAP_MSIX: u16 = 0x50;
pub const CAP_PCIE: u16 = 0x60;
pub const LINK_MAX_SPEED: u8 = 4;
pub const LINK_MAX_WIDTH: u8 = 4;
pub const LINK_DEFAULT_SPEED: u8 = 3;
pub const MPS_SUPPORTED: u16 = 2; // 512 bytes
pub const CMD_MSE: u16 = 1 << 1;
pub const CMD_BME: u16 = 1 << 2;

const CMD_WRITABLE: u16 = 0x0546;
const AER_UC_DEFAULT_SEVERITY: u32 = 0x0046_2030;

/// An error the test host can inject.  `U*` are uncorrectable (AER bit), `C*` correctable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum PcieError {
    DataLinkProtocol,
    SurpriseDown,
    PoisonedTlp,
    FlowControlProtocol,
    CompletionTimeout,
    CompleterAbort,
    UnexpectedCompletion,
    ReceiverOverflow,
    MalformedTlp,
    Ecrc,
    UnsupportedRequest,
    ReceiverError,
    BadTlp,
    BadDllp,
    ReplayRollover,
    ReplayTimeout,
}

impl core::fmt::Display for PcieError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "PCIe error: {self:?}")
    }
}

#[cfg(feature = "std")]
impl std::error::Error for PcieError {}

impl PcieError {
    /// (is uncorrectable, AER status bit)
    #[must_use]
    pub fn bit(self) -> (bool, u32) {
        use PcieError::*;
        match self {
            DataLinkProtocol => (true, 4),
            SurpriseDown => (true, 5),
            PoisonedTlp => (true, 12),
            FlowControlProtocol => (true, 13),
            CompletionTimeout => (true, 14),
            CompleterAbort => (true, 15),
            UnexpectedCompletion => (true, 16),
            ReceiverOverflow => (true, 17),
            MalformedTlp => (true, 18),
            Ecrc => (true, 19),
            UnsupportedRequest => (true, 20),
            ReceiverError => (false, 0),
            BadTlp => (false, 6),
            BadDllp => (false, 7),
            ReplayRollover => (false, 8),
            ReplayTimeout => (false, 12),
        }
    }
    fn fails_dma(self) -> bool {
        matches!(self, PcieError::PoisonedTlp | PcieError::CompletionTimeout | PcieError::CompleterAbort | PcieError::UnsupportedRequest)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PcieStats {
    pub mmio_reads: u64,
    pub mmio_writes: u64,
    /// Unsupported Requests: accesses that hit nothing.
    pub unsupported: u64,
    pub flrs: u64,
    pub retrains: u64,
    pub errors: u64,
}

#[derive(Debug)]
pub struct PcieState {
    cmd: Cell<u16>,
    bar_lo: Cell<u32>,
    bar_hi: Cell<u32>,
    sizing: Cell<(bool, bool)>,
    int_line: Cell<u8>,
    pmcsr: Cell<u16>,
    devctl: Cell<u16>,
    devsta: Cell<u16>,
    linkctl: Cell<u16>,
    speed: Cell<u8>,
    width: Cell<u8>,
    tgt_speed: Cell<u8>,
    tgt_width: Cell<u8>,
    uc_status: Cell<u32>,
    uc_mask: Cell<u32>,
    uc_sev: Cell<u32>,
    ce_status: Cell<u32>,
    ce_mask: Cell<u32>,
    first_err: Cell<u8>,
    stats: Cell<PcieStats>,
}

impl PcieState {
    #[must_use]
    pub fn new() -> Self {
        PcieState {
            cmd: Cell::new(CMD_MSE | CMD_BME),
            bar_lo: Cell::new(BAR0_DEFAULT as u32),
            bar_hi: Cell::new((BAR0_DEFAULT >> 32) as u32),
            sizing: Cell::new((false, false)),
            int_line: Cell::new(0xFF),
            pmcsr: Cell::new(0),
            devctl: Cell::new(1 << 5), // MPS 256, MRRS 128
            devsta: Cell::new(0),
            linkctl: Cell::new(0),
            speed: Cell::new(LINK_DEFAULT_SPEED),
            width: Cell::new(LINK_MAX_WIDTH),
            tgt_speed: Cell::new(LINK_DEFAULT_SPEED),
            tgt_width: Cell::new(LINK_MAX_WIDTH),
            uc_status: Cell::new(0),
            uc_mask: Cell::new(0),
            uc_sev: Cell::new(AER_UC_DEFAULT_SEVERITY),
            ce_status: Cell::new(0),
            ce_mask: Cell::new(0),
            first_err: Cell::new(0),
            stats: Cell::new(PcieStats::default()),
        }
    }
    fn bump(&self, f: impl FnOnce(&mut PcieStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }
    fn d0(&self) -> bool {
        self.pmcsr.get() & 3 == 0
    }
    fn mps(&self) -> usize {
        128usize << ((self.devctl.get() >> 5) & 7)
    }
    fn bar_base(&self) -> u64 {
        (u64::from(self.bar_hi.get()) << 32 | u64::from(self.bar_lo.get())) & !(BAR0_SIZE - 1) & !0xF
    }
}

impl Default for PcieState {
    fn default() -> Self {
        Self::new()
    }
}

/// Usable host bandwidth in MB/s of a link.
#[must_use]
pub fn link_bandwidth_mbps(speed: u8, width: u8, mps: usize) -> u32 {
    let per_lane_x1000: u64 = match speed {
        1 => 250_000,
        2 => 500_000,
        3 => 984_600,
        4 => 1_969_200,
        _ => 3_938_400,
    };
    (per_lane_x1000 * u64::from(width) * mps as u64 / (mps as u64 + 26) / 1000) as u32
}

impl Ssd {
    // ---- config space ---------------------------------------------------------------------------------

    pub fn pcie_cfg_read(&self, off: u16) -> u32 {
        let p = &self.nvme.pcie;
        if off >= 0x1000 || !off.is_multiple_of(4) {
            return 0;
        }
        if off >= 0x100 {
            return if (AER_OFFSET..AER_OFFSET + 0x30).contains(&off) { self.aer_read(off - AER_OFFSET) } else { self.pci_ext_read(off) };
        }
        let (vid, svid) = self.pcie_ids();
        match off {
            0x00 => u32::from(vid) | u32::from(DEVICE_ID) << 16,
            0x04 => u32::from(p.cmd.get()) | 0x0010 << 16, // status: capability list
            0x08 => 1 | 0x01_08_02 << 8,
            0x0C => 0,
            0x10 => {
                if p.sizing.get().0 {
                    (!(BAR0_SIZE as u32 - 1) & !0xF) | 4
                } else {
                    (p.bar_lo.get() & !(BAR0_SIZE as u32 - 1) & !0xF) | 4
                }
            }
            0x14 => {
                if p.sizing.get().1 {
                    (!(BAR0_SIZE - 1) >> 32) as u32
                } else {
                    p.bar_hi.get()
                }
            }
            #[cfg(feature = "cmb")]
            0x18 | 0x1C => self.cmb_cfg_read(off),
            #[cfg(feature = "pmr")]
            0x20 | 0x24 => self.pmr_cfg_read(off),
            0x2C => u32::from(svid) | u32::from(DEVICE_ID) << 16,
            0x34 => u32::from(CAP_PM),
            0x3C => u32::from(p.int_line.get()) | 1 << 8,
            o if o == CAP_PM => 0x01 | u32::from(CAP_MSIX) << 8 | (3 | 1 << 3) << 16, // PMC: version 3, DSI no
            o if o == CAP_PM + 4 => u32::from(p.pmcsr.get()) | 1 << 3, // NoSoftReset
            o if o == CAP_MSIX => {
                let (en, mask, size) = self.msix_control();
                0x11 | u32::from(CAP_PCIE) << 8 | ((size as u32 - 1) | u32::from(mask) << 14 | u32::from(en) << 15) << 16
            }
            o if o == CAP_MSIX + 4 => MSIX_TABLE_OFFSET as u32, // BIR 0
            o if o == CAP_MSIX + 8 => MSIX_PBA_OFFSET as u32,
            o if o == CAP_PCIE => 0x10 | 2 << 16, // version 2, endpoint
            o if o == CAP_PCIE + 4 => u32::from(MPS_SUPPORTED) | 1 << 28, // FLR capable
            o if o == CAP_PCIE + 8 => u32::from(p.devctl.get()) | u32::from(p.devsta.get()) << 16,
            o if o == CAP_PCIE + 0xC => u32::from(LINK_MAX_SPEED) | u32::from(LINK_MAX_WIDTH) << 4 | 3 << 10, // ASPM L0s and L1
            o if o == CAP_PCIE + 0x10 => {
                let training = false; // retraining is instant
                u32::from(p.linkctl.get()) | ((u32::from(p.speed.get()) | u32::from(p.width.get()) << 4 | u32::from(training) << 11 | 1 << 13) << 16)
            }
            _ => 0,
        }
    }

    pub fn pcie_cfg_write(&self, off: u16, v: u32) {
        let p = &self.nvme.pcie;
        if off >= 0x1000 || !off.is_multiple_of(4) {
            return;
        }
        if off >= 0x100 {
            if (AER_OFFSET..AER_OFFSET + 0x30).contains(&off) {
                self.aer_write(off - AER_OFFSET, v);
            } else {
                self.pci_ext_write(off, v);
            }
            return;
        }
        match off {
            0x04 => {
                p.cmd.set(v as u16 & CMD_WRITABLE);
                self.pcie_apply();
            }
            0x10 => {
                if v == 0xFFFF_FFFF {
                    p.sizing.set((true, p.sizing.get().1));
                } else {
                    p.sizing.set((false, p.sizing.get().1));
                    p.bar_lo.set(v & !(BAR0_SIZE as u32 - 1) & !0xF);
                }
            }
            0x14 => {
                if v == 0xFFFF_FFFF {
                    p.sizing.set((p.sizing.get().0, true));
                } else {
                    p.sizing.set((p.sizing.get().0, false));
                    p.bar_hi.set(v);
                }
            }
            #[cfg(feature = "cmb")]
            0x18 | 0x1C => self.cmb_cfg_write(off, v),
            #[cfg(feature = "pmr")]
            0x20 | 0x24 => self.pmr_cfg_write(off, v),
            0x3C => p.int_line.set(v as u8),
            o if o == CAP_PM + 4 => {
                let st = (v & 3) as u16;
                if st == 0 || st == 3 {
                    p.pmcsr.set(st); // D1 and D2 are not supported: the write is ignored
                    self.pcie_apply();
                }
            }
            o if o == CAP_MSIX => {
                self.msix_set_enable(v >> 31 & 1 != 0);
                self.msix_set_function_mask(v >> 30 & 1 != 0);
            }
            o if o == CAP_PCIE + 8 => {
                let ctl = v as u16;
                if (ctl >> 5) & 7 <= MPS_SUPPORTED {
                    p.devctl.set(ctl & 0x7FFF & !(1 << 15) | (p.devctl.get() & 0xFFE0 & !0x7FFF)); // bit 15 is the FLR trigger, reads 0
                    self.pcie_apply();
                }
                p.devsta.set(p.devsta.get() & !((v >> 16) as u16 & 0xF)); // error bits write-1-to-clear
                if ctl & 1 << 15 != 0 {
                    self.pcie_flr();
                }
            }
            o if o == CAP_PCIE + 0x10 => {
                p.linkctl.set(v as u16 & 0x3 | (p.linkctl.get() & !0x3));
                if v & 1 << 5 != 0 {
                    self.pcie_retrain();
                }
            }
            _ => {}
        }
    }

    pub fn pcie_cfg_read16(&self, off: u16) -> u16 {
        (self.pcie_cfg_read(off & !3) >> ((off & 2) * 8)) as u16
    }

    fn pcie_ids(&self) -> (u16, u16) {
        (crate::nvme::PCI_VID, crate::nvme::PCI_SSVID)
    }

    /// Push command, power state, MPS and link into the DMA block.
    pub(crate) fn pcie_apply(&self) {
        let p = &self.nvme.pcie;
        let mut hw = self.dma.hw.borrow_mut();
        hw.bus_master = p.cmd.get() & CMD_BME != 0 && p.d0();
        hw.link_mbps = link_bandwidth_mbps(p.speed.get(), p.width.get(), p.mps());
    }

    // ---- BAR0 -----------------------------------------------------------------------------------------

    fn bar_offset(&self, addr: u64, len: usize) -> Option<u64> {
        let p = &self.nvme.pcie;
        let base = p.bar_base();
        let ok = p.cmd.get() & CMD_MSE != 0 && p.d0() && base != 0 && matches!(len, 1 | 2 | 4 | 8) && addr >= base && addr + len as u64 <= base + BAR0_SIZE;
        let off = addr.wrapping_sub(base);
        let aligned = len == 8 && off.is_multiple_of(4) || len < 8 && (off % 4) as usize + len <= 4;
        (ok && aligned).then_some(off)
    }

    /// Memory read of BAR0.  `None` = Unsupported Request (the host reads all ones).
    pub fn pcie_mem_read(&self, addr: u64, len: usize) -> Option<u64> {
        let p = &self.nvme.pcie;
        #[cfg(feature = "pmr")]
        if let Some(r) = self.pmr_bar_read(addr, len) {
            if r.is_none() {
                p.bump(|s| s.unsupported += 1);
            }
            return r;
        }
        #[cfg(feature = "cmb")]
        if let Some(r) = self.cmb_bar_read(addr, len) {
            if r.is_none() {
                p.bump(|s| s.unsupported += 1);
            }
            return r;
        }
        let Some(off) = self.bar_offset(addr, len) else {
            p.bump(|s| s.unsupported += 1);
            return None;
        };
        p.bump(|s| s.mmio_reads += 1);
        let dw = |o: u64| -> u32 {
            match o {
                o if o < 0x1000 => self.reg_read32(o as u32),
                o if o >= MSIX_TABLE_OFFSET && o < MSIX_TABLE_OFFSET + NVEC as u64 * 16 => {
                    let rel = o - MSIX_TABLE_OFFSET;
                    let e = self.msix_table_read((rel / 16) as usize).expect("the offset is inside the table: the vector is below NVEC");
                    match (rel % 16) / 4 {
                        0 => e.addr as u32,
                        1 => (e.addr >> 32) as u32,
                        2 => e.data,
                        _ => u32::from(e.masked),
                    }
                }
                o if (MSIX_PBA_OFFSET..MSIX_PBA_OFFSET + 8).contains(&o)
                    && o == MSIX_PBA_OFFSET => { self.msix_pba() }
                _ => 0, // doorbells (write only) and reserved space
            }
        };
        let v = if len == 8 { u64::from(dw(off)) | u64::from(dw(off + 4)) << 32 } else { u64::from(dw(off & !3)) >> ((off % 4) * 8) };
        Some(if len == 8 { v } else { v & ((1u64 << (len * 8)) - 1) })
    }

    /// Memory write to BAR0.  `false` = Unsupported Request (dropped).
    pub fn pcie_mem_write(&self, addr: u64, len: usize, val: u64) -> bool {
        let p = &self.nvme.pcie;
        #[cfg(feature = "pmr")]
        if let Some(r) = self.pmr_bar_write(addr, len, val) {
            if !r {
                p.bump(|s| s.unsupported += 1);
            }
            return r;
        }
        #[cfg(feature = "cmb")]
        if let Some(r) = self.cmb_bar_write(addr, len, val) {
            if !r {
                p.bump(|s| s.unsupported += 1);
            }
            return r;
        }
        let Some(off) = self.bar_offset(addr, len) else {
            p.bump(|s| s.unsupported += 1);
            return false;
        };
        p.bump(|s| s.mmio_writes += 1);
        if len == 8 && off < 0x1000 && matches!(off as u32, REG_ASQ | REG_ACQ) {
            self.reg_write64(off as u32, val);
            return true;
        }
        let write_dw = |o: u64, v: u32| match o {
            o if o < 0x1000 => self.reg_write32(o as u32, v),
            o if o < 0x2000 => self.reg_write32(o as u32, v), // doorbells
            o if o >= MSIX_TABLE_OFFSET && o < MSIX_TABLE_OFFSET + NVEC as u64 * 16 => {
                let rel = o - MSIX_TABLE_OFFSET;
                let vec = (rel / 16) as usize;
                let mut e = self.msix_table_read(vec).expect("the offset is inside the table: the vector is below NVEC");
                match (rel % 16) / 4 {
                    0 => e.addr = e.addr & !0xFFFF_FFFF | u64::from(v),
                    1 => e.addr = e.addr & 0xFFFF_FFFF | u64::from(v) << 32,
                    2 => e.data = v,
                    _ => e.masked = v & 1 != 0,
                }
                self.msix_table_write(vec, e.addr, e.data, e.masked);
            }
            _ => {} // PBA is read only, the rest is reserved
        };
        if len == 8 {
            write_dw(off, val as u32);
            write_dw(off + 4, (val >> 32) as u32);
        } else if len == 4 {
            write_dw(off, val as u32);
        } else {
            // sub-dword: read-modify-write of the register (not for write-only doorbells, which take whole dwords)
            let cur = self.pcie_mem_read(addr & !3, 4).unwrap_or(0) as u32;
            let sh = (off % 4) * 8;
            let mask = (((1u64 << (len * 8)) - 1) as u32) << sh;
            write_dw(off & !3, cur & !mask | ((val as u32) << sh) & mask);
        }
        true
    }

    /// Memory space enabled and the function in D0 (the common part of every BAR access check).
    #[cfg_attr(not(any(feature = "cmb", feature = "pmr")), allow(dead_code))] // only the CMB and PMR check it
    pub(crate) fn pcie_mem_enabled(&self) -> bool {
        let p = &self.nvme.pcie;
        p.cmd.get() & CMD_MSE != 0 && p.d0()
    }

    /// Where BAR0 currently is (0 if it is not mapped).
    pub fn pcie_bar0(&self) -> u64 {
        self.nvme.pcie.bar_base()
    }

    // ---- link -----------------------------------------------------------------------------------------

    /// (current speed generation, current width).
    pub fn pcie_link(&self) -> (u8, u8) {
        let p = &self.nvme.pcie;
        (p.speed.get(), p.width.get())
    }

    /// Request a different link; takes effect at the next retrain.  Clamped to the capabilities.
    pub fn pcie_set_target_link(&self, speed: u8, width: u8) {
        let p = &self.nvme.pcie;
        p.tgt_speed.set(speed.clamp(1, LINK_MAX_SPEED));
        p.tgt_width.set(match width {
            0 | 1 => 1,
            2 | 3 => 2,
            _ => LINK_MAX_WIDTH,
        });
    }

    /// Retrain to the target link.
    pub fn pcie_retrain(&self) {
        let p = &self.nvme.pcie;
        p.speed.set(p.tgt_speed.get());
        p.width.set(p.tgt_width.get());
        p.bump(|s| s.retrains += 1);
        self.pcie_apply();
    }

    /// Usable host bandwidth now, MB/s.
    pub fn pcie_bandwidth_mbps(&self) -> u32 {
        self.dma.hw.borrow().link_mbps
    }

    // ---- errors and reset -----------------------------------------------------------------------------

    fn aer_read(&self, rel: u16) -> u32 {
        let p = &self.nvme.pcie;
        match rel {
            0x00 => 0x0001 | 2 << 16, // ID 1, version 2, next 0
            0x04 => p.uc_status.get(),
            0x08 => p.uc_mask.get(),
            0x0C => p.uc_sev.get(),
            0x10 => p.ce_status.get(),
            0x14 => p.ce_mask.get(),
            0x18 => u32::from(p.first_err.get()),
            _ => 0,
        }
    }

    fn aer_write(&self, rel: u16, v: u32) {
        let p = &self.nvme.pcie;
        match rel {
            0x04 => {
                p.uc_status.set(p.uc_status.get() & !v);
                if p.uc_status.get() == 0 {
                    p.first_err.set(0);
                }
            }
            0x08 => p.uc_mask.set(v),
            0x0C => p.uc_sev.set(v),
            0x10 => p.ce_status.set(p.ce_status.get() & !v),
            0x14 => p.ce_mask.set(v),
            _ => {}
        }
    }

    /// Inject a PCIe error (see the module header for the effects).
    pub fn pcie_inject(&self, e: PcieError) {
        let p = &self.nvme.pcie;
        p.bump(|s| s.errors += 1);
        let (unc, bit) = e.bit();
        if e.fails_dma() {
            self.dma.hw.borrow_mut().fail_host_next += 1;
        }
        if !unc {
            p.ce_status.set(p.ce_status.get() | 1 << bit);
            if p.ce_mask.get() & 1 << bit == 0 {
                p.devsta.set(p.devsta.get() | 1);
            }
            return;
        }
        let first = p.uc_status.get() == 0;
        p.uc_status.set(p.uc_status.get() | 1 << bit);
        if p.uc_mask.get() & 1 << bit != 0 {
            return;
        }
        if first {
            p.first_err.set(bit as u8);
        }
        if e == PcieError::UnsupportedRequest {
            p.devsta.set(p.devsta.get() | 1 << 3);
        }
        if p.uc_sev.get() & 1 << bit != 0 {
            p.devsta.set(p.devsta.get() | 1 << 2);
            self.regs_set_cfs();
        } else {
            p.devsta.set(p.devsta.get() | 1 << 1);
        }
    }

    /// Function level reset.
    pub fn pcie_flr(&self) {
        let p = &self.nvme.pcie;
        p.bump(|s| s.flrs += 1);
        self.hold_in_reset();
        self.nvme.msix.flr_reset();
        p.cmd.set(0);
        p.pmcsr.set(0);
        p.int_line.set(0xFF);
        p.devctl.set(1 << 5);
        self.pcie_apply();
    }

    pub fn pcie_stats(&self) -> PcieStats {
        self.nvme.pcie.stats.get()
    }

    /// AER first error pointer (bit number of the first uncorrectable error since the status was last clear).
    pub fn pcie_first_error(&self) -> u8 {
        self.nvme.pcie.first_err.get()
    }

    /// Device Status error bits: 0 correctable, 1 non-fatal, 2 fatal, 3 unsupported request detected.
    pub fn pcie_device_status(&self) -> u16 {
        self.nvme.pcie.devsta.get() & 0xF
    }

}
