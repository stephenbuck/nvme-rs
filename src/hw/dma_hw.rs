//! Register-level model of the DMA controller *hardware*.
//!
//! On a real SoC this module is the vendor register map plus the DMA
//! peripheral; here it is a plain state machine.  The *timing* (sleeping
//! until the chain finishes) and the *interrupt* are provided by the engine
//! task in [`crate::dma_drv`].
//!
//! Programming model (scatter-gather descriptor chains):
//!  1. The driver places a chain of [`DmaDesc`] in descriptor memory.
//!  2. It writes `CTRL = ENABLE | START`.
//!  3. The engine walks the chain, moving data between bus addresses.
//!  4. At the end it sets `STATUS.DONE` (or `ERR`) and raises an interrupt if
//!     enabled; software acknowledges with write-1-to-clear on `IRQ_STATUS`.
//!
//! The bytes of each descriptor are moved by a [`DmaCopy`] backend once the
//! engine has resolved the bus addresses to memory: [`CpuCopy`] (a memcpy) in
//! the simulator, an Embassy DMA channel on a board (the RP2040 / RP2350 boards
//! use `embassy_rp::dma::copy`).  The model keeps the address checks, the CMB
//! permissions, the error injection and the timing.

use alloc::vec;
use alloc::vec::Vec;

use crate::config::*;

pub const DMA_NUM_CHANNELS: usize = 2;

// CTRL register bits
pub const CTRL_ENABLE: u32 = 1 << 0;
pub const CTRL_START: u32 = 1 << 1; // self-clearing
pub const CTRL_RESET: u32 = 1 << 31;
// STATUS register bits
pub const ST_BUSY: u32 = 1 << 0;
pub const ST_DONE: u32 = 1 << 1;
pub const ST_ERR: u32 = 1 << 2;
// IRQ_ENABLE / IRQ_STATUS bits
pub const IRQ_DONE: u32 = 1 << 0;
pub const IRQ_ERR: u32 = 1 << 1;
// GLOBAL_STATUS bits
pub const GST_READY: u32 = 1 << 0;

/// Per-descriptor status written back by the engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DescStatus {
    Pending,
    Done,
    Error,
}

/// One scatter-gather element.  Addresses are *bus* addresses.
#[derive(Clone, Copy, Debug)]
pub struct DmaDesc {
    pub src: u64,
    pub dst: u64,
    pub len: u32,
    pub status: DescStatus,
}

/// Descriptors one channel's descriptor memory holds.  A longer chain is refused (the driver reports a DMA error).
pub const DMA_CHAIN_MAX: usize = 48;

impl DmaDesc {
    const IDLE: DmaDesc = DmaDesc { src: 0, dst: 0, len: 0, status: DescStatus::Pending };
}

/// A chain of descriptors in fixed storage: the channel's descriptor memory, and what the page-list code builds chains in.
/// No heap: it holds [`DMA_CHAIN_MAX`] descriptors, and pushing more sets a flag that makes the transfer fail instead.
#[derive(Clone)]
pub struct DescChain {
    d: [DmaDesc; DMA_CHAIN_MAX],
    n: usize,
    overflow: bool,
}

impl Default for DescChain {
    fn default() -> Self {
        Self::new()
    }
}

impl DescChain {
    pub const fn new() -> Self {
        DescChain { d: [DmaDesc::IDLE; DMA_CHAIN_MAX], n: 0, overflow: false }
    }
    /// A chain of one descriptor.
    pub fn one(d: DmaDesc) -> Self {
        let mut c = Self::new();
        c.push(d);
        c
    }
    pub fn push(&mut self, d: DmaDesc) {
        if self.n == DMA_CHAIN_MAX {
            self.overflow = true;
        } else {
            self.d[self.n] = d;
            self.n += 1;
        }
    }
    pub fn clear(&mut self) {
        self.n = 0;
        self.overflow = false;
    }
    /// More descriptors were pushed than fit (the extra ones were dropped).
    pub fn overflowed(&self) -> bool {
        self.overflow
    }
}

impl core::ops::Deref for DescChain {
    type Target = [DmaDesc];
    fn deref(&self) -> &[DmaDesc] {
        &self.d[..self.n]
    }
}

impl core::ops::DerefMut for DescChain {
    fn deref_mut(&mut self) -> &mut [DmaDesc] {
        &mut self.d[..self.n]
    }
}

impl core::iter::FromIterator<DmaDesc> for DescChain {
    fn from_iter<I: IntoIterator<Item = DmaDesc>>(it: I) -> Self {
        let mut c = Self::new();
        for d in it {
            c.push(d);
        }
        c
    }
}

/// By-value iterator over a chain.
pub struct DescChainIter {
    c: DescChain,
    i: usize,
}

impl Iterator for DescChainIter {
    type Item = DmaDesc;
    fn next(&mut self) -> Option<DmaDesc> {
        if self.i < self.c.n {
            self.i += 1;
            Some(self.c.d[self.i - 1])
        } else {
            None
        }
    }
}

impl IntoIterator for DescChain {
    type Item = DmaDesc;
    type IntoIter = DescChainIter;
    fn into_iter(self) -> DescChainIter {
        DescChainIter { c: self, i: 0 }
    }
}

#[derive(Clone, Copy, Debug)]
enum Region {
    Host,
    Dev,
    Cmb,
}

/// Moves the bytes of one descriptor after the engine resolved its bus addresses: `src` and `dst` have the same length and do
/// not overlap (an overlapping move within one window is done by the CPU).  Synchronous: the bus memory is borrowed for the
/// copy, which must be complete when this returns (a board runs its DMA channel's transfer to completion).
pub trait DmaCopy {
    fn copy(&mut self, src: &[u8], dst: &mut [u8]);
}

/// The CPU moves the bytes: the simulator, and the default until a board installs its DMA channel ([`DmaSystem::set_copier`]).
///
/// [`DmaSystem::set_copier`]: crate::dma_drv::DmaSystem::set_copier
pub struct CpuCopy;

impl DmaCopy for CpuCopy {
    fn copy(&mut self, src: &[u8], dst: &mut [u8]) {
        dst.copy_from_slice(src);
    }
}

/// The two bus windows the DMA engine can reach: host system memory and
/// controller DRAM (per-command staging buffers).
pub struct BusMemory {
    /// The host is a real one behind an external bus (feature `pciem`): queue and data addresses are not checked against
    /// the simulated host window.
    pub ext_host: bool,
    pub host: Vec<u8>,
    pub dev: Vec<u8>,
    /// Controller memory buffer (feature `cmb`; empty otherwise) and where the host mapped it.
    pub cmb: Vec<u8>,
    pub cmb_base: u64,
    pub cmb_on: bool,
    /// CMBSZ.RDS / WDS: the controller may write command data to / read it from the CMB.
    pub cmb_rds: bool,
    pub cmb_wds: bool,
    /// Bytes the DMA engine moved into / out of the CMB, and copies refused for lack of RDS / WDS.
    pub cmb_in_bytes: u64,
    pub cmb_out_bytes: u64,
    pub cmb_denied: u64,
}

impl Default for BusMemory {
    fn default() -> Self {
        Self::new()
    }
}

impl BusMemory {
    pub fn new() -> Self {
        Self {
            ext_host: false,
            host: vec![0; HOST_MEM_SIZE],
            dev: vec![0; DEV_DRAM_SIZE],
            cmb: vec![0; if cfg!(feature = "cmb") { crate::config::CMB_SIZE } else { 0 }],
            cmb_base: 0,
            cmb_on: false,
            cmb_rds: false,
            cmb_wds: false,
            cmb_in_bytes: 0,
            cmb_out_bytes: 0,
            cmb_denied: 0,
        }
    }

    /// Translate a bus address range to (region, offset); `None` if unmapped.
    fn locate(&self, addr: u64, len: usize) -> Option<(Region, usize)> {
        let len = len as u64;
        if addr >= HOST_MEM_BASE && addr + len <= HOST_MEM_BASE + self.host.len() as u64 {
            return Some((Region::Host, (addr - HOST_MEM_BASE) as usize));
        }
        if addr >= DEV_DRAM_BASE && addr + len <= DEV_DRAM_BASE + self.dev.len() as u64 {
            return Some((Region::Dev, (addr - DEV_DRAM_BASE) as usize));
        }
        if self.cmb_on && addr >= self.cmb_base && addr + len <= self.cmb_base + self.cmb.len() as u64 {
            return Some((Region::Cmb, (addr - self.cmb_base) as usize));
        }
        None
    }

    /// Does the range lie in the (mapped) controller memory buffer?
    pub fn in_cmb(&self, addr: u64, len: usize) -> bool {
        matches!(self.locate(addr, len), Some((Region::Cmb, _)))
    }

    /// Is the whole range inside a mapped window?
    pub fn is_mapped(&self, addr: u64, len: usize) -> bool {
        self.ext_host || self.locate(addr, len).is_some()
    }

    /// Bus-to-bus copy through `dma`.  Returns `false` (bus error) if either range is unmapped, or the CMB may not be used
    /// that way (RDS / WDS).
    pub fn copy(&mut self, src: u64, dst: u64, len: usize, dma: &mut dyn DmaCopy) -> bool {
        let (sr, so) = match self.locate(src, len) {
            Some(x) => x,
            None => return false,
        };
        let (dr, d_o) = match self.locate(dst, len) {
            Some(x) => x,
            None => return false,
        };
        let (s_cmb, d_cmb) = (matches!(sr, Region::Cmb), matches!(dr, Region::Cmb));
        // Command data in the CMB: writing it needs RDS (a Read command's data), reading it WDS.
        if d_cmb && !s_cmb && !self.cmb_rds || s_cmb && !d_cmb && !self.cmb_wds {
            self.cmb_denied += 1;
            return false;
        }
        match self.split(sr, so, dr, d_o, len) {
            Some((s, d)) => dma.copy(s, d),
            None => self.region_mut(dr).copy_within(so..so + len, d_o), // overlapping, same window: memmove
        }
        if d_cmb {
            self.cmb_in_bytes += len as u64;
        }
        if s_cmb {
            self.cmb_out_bytes += len as u64;
        }
        true
    }

    /// `[so, so + len)` of `sr` and `[d_o, d_o + len)` of `dr` as two slices; `None` if they overlap.
    fn split(&mut self, sr: Region, so: usize, dr: Region, d_o: usize, len: usize) -> Option<(&[u8], &mut [u8])> {
        let BusMemory { host, dev, cmb, .. } = self;
        if core::mem::discriminant(&sr) != core::mem::discriminant(&dr) {
            let (s, d): (&[u8], &mut [u8]) = match (sr, dr) {
                (Region::Host, Region::Dev) => (host, dev),
                (Region::Host, Region::Cmb) => (host, cmb),
                (Region::Dev, Region::Host) => (dev, host),
                (Region::Dev, Region::Cmb) => (dev, cmb),
                (Region::Cmb, Region::Host) => (cmb, host),
                (Region::Cmb, Region::Dev) => (cmb, dev),
                _ => unreachable!("different windows"),
            };
            return Some((&s[so..so + len], &mut d[d_o..d_o + len]));
        }
        // same window: split it
        let buf: &mut [u8] = match sr {
            Region::Host => host,
            Region::Dev => dev,
            Region::Cmb => cmb,
        };
        if so + len <= d_o {
            let (a, b) = buf.split_at_mut(d_o);
            Some((&a[so..so + len], &mut b[..len]))
        } else if d_o + len <= so {
            let (a, b) = buf.split_at_mut(so);
            Some((&b[..len], &mut a[d_o..d_o + len]))
        } else {
            None
        }
    }

    fn region_mut(&mut self, r: Region) -> &mut [u8] {
        match r {
            Region::Host => &mut self.host,
            Region::Dev => &mut self.dev,
            Region::Cmb => &mut self.cmb,
        }
    }
}

/// Per-channel register block.
#[derive(Clone, Copy, Default, Debug)]
pub struct ChanRegs {
    pub ctrl: u32,
    pub status: u32,
    pub irq_enable: u32,
    pub irq_status: u32, // write-1-to-clear
    pub bytes_moved: u64,
}

/// The DMA controller registers and engine datapath.
///
/// Timing of one chain: `T = DMA_SETUP_NS + sum(DMA_DESC_NS + len / HOST_LINK_MBPS)`.
/// Data is copied when the chain starts; completion is reported `T` later by
/// the engine task.  Channels are independent (full duplex).
pub struct DmaHw {
    pub global_ctrl: u32,
    pub global_status: u32,
    pub ch: [ChanRegs; DMA_NUM_CHANNELS],
    chain_result: [u32; DMA_NUM_CHANNELS],
    /// Usable host link bandwidth in MB/s (the PCIe model changes it with speed, width and payload size).
    pub link_mbps: u32,
    /// Bus mastering: with it off, a chain that touches host memory ends in a bus error.
    pub bus_master: bool,
    /// Chains touching host memory that fail with a bus error (PCIe error injection).
    pub fail_host_next: u32,
    /// The link is retraining until this time: transfers wait.
    pub hold_until_ns: u64,
}

impl Default for DmaHw {
    fn default() -> Self {
        Self::new()
    }
}

impl DmaHw {
    pub fn new() -> Self {
        Self {
            global_ctrl: 0,
            global_status: 0,
            ch: [ChanRegs::default(); DMA_NUM_CHANNELS],
            chain_result: [0; DMA_NUM_CHANNELS],
            link_mbps: HOST_LINK_MBPS,
            bus_master: true,
            fail_host_next: 0,
            hold_until_ns: 0,
        }
    }

    /// Controller reset: clears all registers, then reports READY.
    pub fn reset(&mut self) {
        let (l, b, f, h) = (self.link_mbps, self.bus_master, self.fail_host_next, self.hold_until_ns);
        *self = Self::new();
        (self.link_mbps, self.bus_master, self.fail_host_next, self.hold_until_ns) = (l, b, f, h); // the link is not the DMA block's
        self.global_status = GST_READY;
    }

    pub fn reset_channel(&mut self, ch: usize) {
        self.ch[ch] = ChanRegs::default();
    }

    /// Write-1-to-clear on `IRQ_STATUS`.
    pub fn clear_irq(&mut self, ch: usize, bits: u32) {
        self.ch[ch].irq_status &= !bits;
    }

    /// MMIO write to `CHn.CTRL`.  Returns `true` if this started the engine
    /// (the caller then kicks the engine task).
    pub fn write_ctrl(&mut self, ch: usize, v: u32) -> bool {
        if v & CTRL_RESET != 0 {
            self.reset_channel(ch);
            return false;
        }
        self.ch[ch].ctrl = v;
        if (v & CTRL_ENABLE) != 0 && (v & CTRL_START) != 0 {
            self.ch[ch].ctrl &= !CTRL_START; // START is self-clearing
            if self.ch[ch].status & ST_BUSY != 0 {
                self.ch[ch].status |= ST_ERR; // software bug: double start
                return false;
            }
            self.ch[ch].status = ST_BUSY;
            return true;
        }
        false
    }

    /// Run the chain: copy the data now, return the completion time (ns).
    pub fn engine_run(
        &mut self,
        ch: usize,
        chain: &mut [DmaDesc],
        now_ns: u64,
        mem: &mut BusMemory,
        dma: &mut dyn DmaCopy,
    ) -> u64 {
        let mut t = now_ns + DMA_SETUP_NS;
        self.chain_result[ch] = ST_DONE;
        let in_host = |a: u64, n: u32| a >= HOST_MEM_BASE && a < HOST_MEM_BASE + mem.host.len() as u64 + n as u64;
        let touches_host = chain.iter().any(|d| in_host(d.src, d.len) || in_host(d.dst, d.len));
        let mut forced_fail = false;
        if touches_host {
            if !self.bus_master {
                forced_fail = true; // the function may not master the bus: the request is not a memory write or read at all
            } else if self.fail_host_next > 0 {
                self.fail_host_next -= 1;
                forced_fail = true;
            }
        }
        for d in chain.iter_mut() {
            if forced_fail || !mem.copy(d.src, d.dst, d.len as usize, dma) {
                d.status = DescStatus::Error; // bus error: abort the chain
                self.chain_result[ch] = ST_ERR;
                break;
            }
            d.status = DescStatus::Done;
            self.ch[ch].bytes_moved += d.len as u64;
            // CMB data stays on the device: it does not cross the host link
            let mbps = if mem.in_cmb(d.src, d.len as usize) || mem.in_cmb(d.dst, d.len as usize) { CMB_MBPS } else { self.link_mbps };
            t += DMA_DESC_NS + xfer_ns(d.len as usize, mbps);
        }
        t
    }

    /// End of chain: update status, latch the interrupt.
    /// Returns `true` if an interrupt is raised (enabled in `IRQ_ENABLE`).
    pub fn chain_complete(&mut self, ch: usize) -> bool {
        let result = self.chain_result[ch];
        let irq = if result == ST_ERR { IRQ_ERR } else { IRQ_DONE };
        let r = &mut self.ch[ch];
        r.status = result; // clears BUSY
        r.irq_status |= irq;
        (r.irq_enable & irq) != 0
    }
}
