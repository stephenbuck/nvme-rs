//! NVMe **Subsystem Local Memory** command set (CSI 03h, revision 1.3), NSID 3: byte-addressed memory that the host reads and writes, and
//! that computational programs (`compute.rs`) work on through memory ranges.
//!
//! ```text
//!   Memory Read 02h, Write 05h, Fill 04h, Copy 01h (descriptor format 4: byte ranges)
//!   Identify Namespace (CNS 05h, CSI 03h); listed in the Host Addressable Namespaces log (85h, compute.rs)
//! ```
//!
//! ## The memory: a pluggable backend
//!
//! The commands and the programs reach the memory only through [`SlmMemory`], so where the bytes live is a backend:
//!
//! | Backend | Memory |
//! |---|---|
//! | [`RamSlm`] (default) | `SLM_SIZE` bytes of the controller's heap |
//! | [`SlmBackend::External`] | anything outside this crate: a board's CXL.mem window (a Type-3 device's host-managed memory), a PCIe BAR, a test double |
//!
//! [`SlmBackend`] is the enum of what a build has; `Default` is the RAM backend.  An external backend is installed at run time with
//! [`Ssd::slm_install`] (subsystem wide; the old backend is returned).  The namespace's size is the backend's [`SlmMemory::len`]:
//! Identify Namespace, the Host Addressable Namespaces log and every range check follow it.
//!
//! A backend may fail an access ([`SlmFault`]: a poisoned line, a link that went down).  The commands then fail: Memory Read with
//! Unrecovered Read Error, the writing commands with Write Fault; a program's access fails as an out-of-bounds access does (the Execute
//! fails with Internal Error), a device-defined program's as a memory fault.  Ranges are checked before the backend is called, so a
//! backend sees only accesses inside `0..len()`.
//!
//! To add a compiled-in backend (say a CXL driver with feature `slm-cxl`): implement [`SlmMemory`], add a variant behind the feature,
//! extend `each_slm!`, and pick it in `SlmBackend::default`.
//!
//! All of it is volatile: the contents are lost at power-on reset and zeroed by Sanitize and an Opal erase of NSID 3 ([`SlmMemory::erase`]).

use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::controller::fw::{fail, IoRes};
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;
use crate::types::*;

// ---- the backend seam ---------------------------------------------------------------------------------------------------

/// A failed access to the memory behind the SLM namespace (the backend's own error: poison, a lost link, ...).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlmFault;

impl core::fmt::Display for SlmFault {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("local memory access failed")
    }
}

/// Bytes moved per step by the provided methods (a stack bounce buffer).
const CHUNK: usize = 256;

/// The memory behind the SLM namespace (see the module).  Offsets are bytes from 0; the callers keep every access inside `0..len()`.
pub trait SlmMemory {
    /// A short name for the shell.
    fn name(&self) -> &'static str;
    /// Size in bytes (a multiple of 4).
    fn len(&self) -> usize;
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// `out.len()` bytes from `off`.
    ///
    /// # Errors
    /// The backend could not read them.
    fn read(&self, off: usize, out: &mut [u8]) -> Result<(), SlmFault>;
    /// `data` at `off`.
    ///
    /// # Errors
    /// The backend could not write them (some may have been written).
    fn write(&mut self, off: usize, data: &[u8]) -> Result<(), SlmFault>;
    /// `len` bytes from `off` with `pattern` repeated (byte `i` of the range is `pattern[i % 4]`).
    ///
    /// # Errors
    /// As [`SlmMemory::write`].
    fn fill(&mut self, off: usize, len: usize, pattern: [u8; 4]) -> Result<(), SlmFault> {
        let mut buf = [0u8; CHUNK];
        for (i, b) in buf.iter_mut().enumerate() {
            *b = pattern[i % 4];
        }
        let mut at = 0;
        while at < len {
            let n = (len - at).min(CHUNK); // CHUNK is a multiple of 4: the pattern stays in phase
            self.write(off + at, &buf[..n])?;
            at += n;
        }
        Ok(())
    }
    /// `len` bytes from `src` to `dst`, as if read whole before written (the two may overlap).
    ///
    /// # Errors
    /// As [`SlmMemory::read`] and [`SlmMemory::write`].
    fn copy_within(&mut self, src: usize, len: usize, dst: usize) -> Result<(), SlmFault> {
        let mut buf = [0u8; CHUNK];
        let mut step = |me: &mut Self, at: usize, n: usize| -> Result<(), SlmFault> {
            me.read(src + at, &mut buf[..n])?;
            me.write(dst + at, &buf[..n])
        };
        if dst <= src {
            let mut at = 0;
            while at < len {
                let n = (len - at).min(CHUNK);
                step(self, at, n)?;
                at += n;
            }
        } else {
            let mut end = len; // backwards, so an overlapping source is read before it is overwritten
            while end > 0 {
                let n = end.min(CHUNK);
                step(self, end - n, n)?;
                end -= n;
            }
        }
        Ok(())
    }
    /// Every byte to zero (power-on, Sanitize, Opal erase).
    ///
    /// # Errors
    /// As [`SlmMemory::write`].
    fn erase(&mut self) -> Result<(), SlmFault> {
        let n = self.len();
        self.fill(0, n, [0; 4])
    }
}

/// The default backend: a heap buffer.
#[derive(Debug)]
pub struct RamSlm {
    mem: Vec<u8>,
}

impl RamSlm {
    /// `bytes` of zeroed memory (rounded down to a multiple of 4).
    #[must_use]
    pub fn new(bytes: usize) -> Self {
        RamSlm { mem: vec![0; bytes & !3] }
    }
}

impl SlmMemory for RamSlm {
    fn name(&self) -> &'static str {
        "ram"
    }
    fn len(&self) -> usize {
        self.mem.len()
    }
    fn read(&self, off: usize, out: &mut [u8]) -> Result<(), SlmFault> {
        out.copy_from_slice(&self.mem[off..off + out.len()]);
        Ok(())
    }
    fn write(&mut self, off: usize, data: &[u8]) -> Result<(), SlmFault> {
        self.mem[off..off + data.len()].copy_from_slice(data);
        Ok(())
    }
    fn fill(&mut self, off: usize, len: usize, pattern: [u8; 4]) -> Result<(), SlmFault> {
        for (i, b) in self.mem[off..off + len].iter_mut().enumerate() {
            *b = pattern[i % 4];
        }
        Ok(())
    }
    fn copy_within(&mut self, src: usize, len: usize, dst: usize) -> Result<(), SlmFault> {
        self.mem.copy_within(src..src + len, dst);
        Ok(())
    }
}

/// The SLM backends (see the module).
#[non_exhaustive]
pub enum SlmBackend {
    Ram(RamSlm),
    /// A backend from outside this crate (a board's CXL.mem window, a test double), installed with [`Ssd::slm_install`].
    External(Box<dyn SlmMemory>),
}

impl core::fmt::Debug for SlmBackend {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SlmBackend").field("name", &self.name()).field("len", &self.len()).finish()
    }
}

impl Default for SlmBackend {
    /// `SLM_SIZE` bytes of RAM.
    fn default() -> Self {
        SlmBackend::Ram(RamSlm::new(SLM_SIZE))
    }
}

macro_rules! each_slm {
    ($s:expr, $m:ident => $x:expr) => {
        match $s {
            SlmBackend::Ram($m) => $x,
            SlmBackend::External($m) => $x,
        }
    };
}

impl SlmMemory for SlmBackend {
    fn name(&self) -> &'static str {
        each_slm!(self, m => m.name())
    }
    fn len(&self) -> usize {
        each_slm!(self, m => m.len())
    }
    fn read(&self, off: usize, out: &mut [u8]) -> Result<(), SlmFault> {
        each_slm!(self, m => m.read(off, out))
    }
    fn write(&mut self, off: usize, data: &[u8]) -> Result<(), SlmFault> {
        each_slm!(self, m => m.write(off, data))
    }
    fn fill(&mut self, off: usize, len: usize, pattern: [u8; 4]) -> Result<(), SlmFault> {
        each_slm!(self, m => m.fill(off, len, pattern))
    }
    fn copy_within(&mut self, src: usize, len: usize, dst: usize) -> Result<(), SlmFault> {
        each_slm!(self, m => m.copy_within(src, len, dst))
    }
    fn erase(&mut self) -> Result<(), SlmFault> {
        each_slm!(self, m => m.erase())
    }
}

// ---- state --------------------------------------------------------------------------------------------------------------

/// Counters of the SLM commands (since power-on; [`Ssd::slm_stats`], shell `slm`).  Refused commands are not counted.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct SlmStats {
    pub reads: u64,
    pub writes: u64,
    pub fills: u64,
    pub copies: u64,
    /// Bytes moved (a Copy counts its bytes once).
    pub bytes: u64,
    /// Commands the backend failed ([`SlmFault`]).
    pub faults: u64,
}

/// The SLM namespace's memory and counters (one per subsystem, in `CsState`).
#[derive(Debug, Default)]
pub struct SlmState {
    pub(crate) mem: RefCell<SlmBackend>,
    pub(crate) stats: Cell<SlmStats>,
}

impl SlmState {
    /// Size of the namespace in bytes.
    #[must_use]
    pub fn size(&self) -> u64 {
        self.mem.borrow().len() as u64
    }

    /// Zero the memory (Sanitize, an Opal erase of NSID 3).  A backend fault is counted; nothing else can be done about it here.
    pub(crate) fn erase(&self) {
        if self.mem.borrow_mut().erase().is_err() {
            self.count(|s| s.faults += 1);
        }
    }

    fn count(&self, f: impl FnOnce(&mut SlmStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }

    /// `sb..sb + len` is a non-empty, dword-aligned range inside the memory.
    pub(crate) fn in_range(&self, sb: u64, len: u64) -> bool {
        len != 0 && len.is_multiple_of(4) && sb.is_multiple_of(4) && sb.checked_add(len).is_some_and(|e| e <= self.size())
    }
}

// ---- Identify -----------------------------------------------------------------------------------------------------------

/// Subsystem Local Memory Identify Namespace (CNS 05h, CSI 03h).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlmIdNs {
    /// Size in bytes.
    pub nsze: u64,
    pub nf: u8,
    /// Optimal write granularity, power of two, in dwords.
    pub nowg: u32,
    /// Max total bytes / bytes per source range / source ranges (0's based) of a Memory Copy.
    pub mcmcl: u64,
    pub mcmssrl: u32,
    pub mcmsrc: u8,
    /// Format 0 descriptor: valid bit and data size (log2 bytes).
    pub f0_val: bool,
    pub f0_ds: u8,
}

/// Memory Copy descriptor formats this namespace accepts, as a bit mask (bit n = format n): 2h (logical blocks of an NVM namespace),
/// 3h (the same with the 40-byte descriptor, with `pi`) and 4h (byte ranges of the memory).  Reported in the Identify Controller's
/// CDFS; each must also be enabled by the host in Host Behavior Support (CDFE) before a Memory Copy may use it (SLM 1.2 section 3.2.1).
pub const SLM_COPY_FORMATS: u16 = 1 << 2 | if cfg!(feature = "pi") { 1 << 3 } else { 0 } | 1 << 4;
/// Source ranges as logical blocks (32-byte descriptors).
pub const COPY_FMT_LBA: u32 = 2;
/// Source ranges as logical blocks (40-byte descriptors).
pub const COPY_FMT_LBA_WIDE: u32 = 3;
/// Source ranges as bytes of a memory namespace.
pub const COPY_FMT_BYTES: u32 = 4;

/// Specification Version Descriptor of the SLM command set: revision 1.2.0 (SLM 1.2 Figure 28).
pub const SLM_SPEC_VERSION: u32 = 0x0001_0200;

/// SLM Identify Controller (CNS 06h, CSI 03h): the version (SLM 1.2 Figure 27).
pub fn write_slm_identify_controller(out: &mut [u8]) {
    put_u32(&mut out[..4096], 0, SLM_SPEC_VERSION);
}

#[cfg(feature = "host")]
/// Identify Namespace of the default (RAM, `SLM_SIZE`) memory.
#[must_use]
pub fn build_slm_identify_namespace() -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_slm_identify_namespace(SLM_SIZE as u64, &mut v);
    v
}

/// Identify Namespace of a memory of `size` bytes into `out` (zero filled, at least 4096 bytes).
pub fn write_slm_identify_namespace(size: u64, out: &mut [u8]) {
    let b = &mut out[..4096];
    put_u64(b, 0, size); // NSZE
    b[8] = 0; // NF: one format
    put_u32(b, 9, 16); // NOWG: 16 dwords (64 bytes)
    put_u64(b, 13, SLM_MAX_XFER as u64); // MCMCL
    put_u32(b, 21, SLM_MAX_XFER as u32); // MCMSSRL
    b[25] = (SLM_MAX_COPY_RANGES - 1) as u8; // MCMSRC (0's based)
    b[512] = 0; // F0.DS: 2^0 = 1 byte
    b[527] |= 0x80; // F0.VAL (bit 127)
}

#[must_use]
pub fn parse_slm_identify_namespace(b: &[u8]) -> SlmIdNs {
    SlmIdNs {
        nsze: get_u64(b, 0),
        nf: b[8],
        nowg: get_u32(b, 9),
        mcmcl: get_u64(b, 13),
        mcmssrl: get_u32(b, 21),
        mcmsrc: b[25],
        f0_val: b[527] & 0x80 != 0,
        f0_ds: b[512],
    }
}

// ---- the commands -------------------------------------------------------------------------------------------------------

impl Ssd {
    fn slm(&self) -> &SlmState {
        &self.nvme.cs.slm
    }

    /// Size of the SLM namespace in bytes (its backend's).
    #[must_use]
    pub fn slm_size(&self) -> u64 {
        self.slm().size()
    }

    /// Counters of the SLM commands.
    #[must_use]
    pub fn slm_stats(&self) -> SlmStats {
        self.slm().stats.get()
    }

    /// Name of the SLM backend.
    #[must_use]
    pub fn slm_backend(&self) -> &'static str {
        self.slm().mem.borrow().name()
    }

    /// Put `backend` behind the SLM namespace (for the whole subsystem) and return the one it replaces.  Its size becomes the
    /// namespace's.  Range sets made for a larger memory stay; an Execute on one that no longer fits fails with Invalid Field.
    ///
    /// # Panics
    /// If the backend is empty or its size is not a multiple of 4.
    pub fn slm_install(&self, backend: SlmBackend) -> SlmBackend {
        let n = backend.len();
        assert!(n != 0 && n.is_multiple_of(4), "SLM backend of {n} bytes (must be a non-zero multiple of 4)");
        self.slm().mem.replace(backend)
    }

    /// Subsystem Local Memory commands (CSI 03h).
    pub(crate) async fn do_slm(&self, id: usize, sqe: &Sqe) -> IoRes {
        let c = &sqe.cdw;
        let sb = u64::from(c[10]) | (u64::from(c[11]) << 32);
        let len = c[12] as usize;
        let slm = self.slm();
        if matches!(sqe.op, Op::MemRead | Op::MemWrite | Op::MemFill) && len > SLM_MAX_XFER {
            return fail(NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED); // as a Memory Copy that is too long
        }
        if sqe.op != Op::MemCopy && !slm.in_range(sb, len as u64) {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        let sb = sb as usize;
        match sqe.op {
            Op::MemRead => {
                let r = {
                    let mut mem = self.mem.borrow_mut();
                    let o = self.buf_off(id);
                    slm.mem.borrow().read(sb, &mut mem.dev[o..o + len])
                };
                if r.is_err() {
                    slm.count(|s| s.faults += 1);
                    return fail(NvmeStatus::UNRECOVERED_READ);
                }
                slm.count(|s| {
                    s.reads += 1;
                    s.bytes += len as u64;
                });
                if let Err(s) = self.dma_out(id, sqe, len).await {
                    return (s, 0, 0);
                }
                (Status::Success, 0, 0)
            }
            Op::MemWrite => {
                if let Err(s) = self.dma_in(id, sqe, len).await {
                    return (s, 0, 0);
                }
                let r = {
                    let m = self.mem.borrow();
                    let o = self.buf_off(id);
                    slm.mem.borrow_mut().write(sb, &m.dev[o..o + len])
                };
                self.slm_done(r, |s| s.writes += 1, len as u64)
            }
            Op::MemFill => {
                // zeros (SLM 1.2 section 3.2.2); CDW13 is reserved
                let r = slm.mem.borrow_mut().fill(sb, len, [0; 4]);
                self.slm_done(r, |s| s.fills += 1, len as u64)
            }
            _ => self.do_slm_copy(id, sqe).await,
        }
    }

    /// The completion of a writing command: counted, or Write Fault if the backend failed.
    fn slm_done(&self, r: Result<(), SlmFault>, f: impl FnOnce(&mut SlmStats), bytes: u64) -> IoRes {
        let slm = self.slm();
        if r.is_err() {
            slm.count(|s| s.faults += 1);
            return fail(NvmeStatus::WRITE_FAULT);
        }
        slm.count(|s| {
            f(s);
            s.bytes += bytes;
        });
        (Status::Success, now_ns(), 0)
    }

    /// Is Copy Descriptor Format `f` enabled by the host?  Without Host Behavior Support (feature `hbs`) there is no way to enable
    /// one, so every supported format counts as enabled.
    fn copy_format_enabled(&self, f: u32) -> bool {
        #[cfg(feature = "hbs")]
        return self.hbs_copy_format_enabled(f);
        #[cfg(not(feature = "hbs"))]
        {
            let _ = f;
            true
        }
    }

    /// A source namespace that is not the right kind, by SLM 1.2 section 3.2.1: 0, FFFFFFFFh, an invalid or inactive NSID is Invalid
    /// Field; a namespace that exists but holds the other kind of data is Invalid Namespace or Format (the recommended code).
    fn copy_wrong_source(&self, snsid: u32) -> IoRes {
        if snsid != 0 && snsid != NSID_ALL && (self.ns_io(snsid).is_some() || self.ns_active_csi(snsid).is_some()) {
            fail(NvmeStatus::INVALID_NAMESPACE)
        } else {
            fail(NvmeStatus::INVALID_FIELD)
        }
    }

    /// Memory Copy: gather source ranges to consecutive destination bytes.  Format 4h: byte ranges of this memory; 2h and 3h: logical
    /// blocks of NVM namespaces.  Every copy is done inside the subsystem, so Fast Copy Only (SOPT bit 15) is always met.
    async fn do_slm_copy(&self, id: usize, sqe: &Sqe) -> IoRes {
        let c = &sqe.cdw;
        let total = u64::from(c[2]) | (u64::from(c[3]) << 32);
        let dst = u64::from(c[10]) | (u64::from(c[11]) << 32);
        let nr = (c[12] & 0xFF) as usize + 1;
        let desfmt = (c[12] >> 8) & 0xF;
        if SLM_COPY_FORMATS & (1 << desfmt) == 0 || !self.copy_format_enabled(desfmt) || total == 0 || total % 4 != 0 || dst % 4 != 0 {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        if total > SLM_MAX_XFER as u64 || nr > SLM_MAX_COPY_RANGES {
            return fail(NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED);
        }
        let dsz = if desfmt == COPY_FMT_LBA_WIDE { 40 } else { 32 };
        if let Err(s) = self.dma_in(id, sqe, nr * dsz).await {
            return (s, 0, 0);
        }
        if desfmt == COPY_FMT_BYTES {
            self.slm_copy_bytes(id, nr, total, dst)
        } else {
            self.slm_copy_blocks(id, sqe, nr, dsz, total, dst).await
        }
    }

    /// Memory Copy from logical blocks (formats 2h and 3h): each range names an NVM namespace, a starting LBA and a 0's based count.
    /// The PI fields of the 40-byte descriptor are not used (Memory Copy has no PRINFO).
    async fn slm_copy_blocks(&self, id: usize, sqe: &Sqe, nr: usize, dsz: usize, total: u64, dst: u64) -> IoRes {
        let slm = self.slm();
        let mut src: SmallVec<(u64, u64), SLM_MAX_COPY_RANGES> = SmallVec::new(); // (first LBA in the FTL's space, blocks)
        let mut sum = 0u64;
        for r in 0..nr {
            let (snsid, slba, nlb) = {
                let m = self.mem.borrow();
                let e = &m.dev[self.buf_off(id) + r * dsz..self.buf_off(id) + (r + 1) * dsz];
                (get_u32(e, 0), get_u64(e, 8), u64::from(get_u16(e, 16)) + 1)
            };
            if snsid == NSID_SLM {
                return fail(NvmeStatus::INCOMPATIBLE_NS_OR_FORMAT); // the destination itself
            }
            if self.ns_io(snsid).is_none() {
                return self.copy_wrong_source(snsid);
            }
            let bytes = nlb * PAGE_SIZE as u64;
            if bytes > SLM_MAX_XFER as u64 {
                return fail(NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED); // MCMSSRL
            }
            let (base, size) = match self.copy_source(sqe, snsid, slba, nlb) {
                Ok(b) => b,
                Err(s) => return (s, 0, 0),
            };
            if slba > size || nlb > size - slba {
                return fail(NvmeStatus::LBA_OUT_OF_RANGE);
            }
            sum += bytes;
            src.push((base + slba, nlb));
        }
        if sum > SLM_MAX_XFER as u64 {
            return fail(NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED); // MCMCL
        }
        if sum != total || !slm.in_range(dst, total) {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        let now = now_ns();
        let mut at = dst as usize;
        for &(start, nlb) in &src {
            for i in 0..nlb {
                let mut page = self.fw.page_take();
                let r = self.media_block((start + i) as u32, now, &mut page).await;
                let w = r.map(|_| slm.mem.borrow_mut().write(at, &page[..PAGE_SIZE]));
                self.fw.page_give(page);
                match w {
                    Err(s) => return (s, 0, 0), // nothing more is written
                    Ok(Err(f)) => return self.slm_done(Err(f), |_| {}, 0),
                    Ok(Ok(())) => {}
                }
                at += PAGE_SIZE;
            }
        }
        self.slm_done(Ok(()), |s| s.copies += 1, total)
    }

    /// Memory Copy within the memory (format 4h): the descriptors are in the worker's buffer.
    fn slm_copy_bytes(&self, id: usize, nr: usize, total: u64, dst: u64) -> IoRes {
        let slm = self.slm();
        let mut src: SmallVec<(u64, usize), SLM_MAX_COPY_RANGES> = SmallVec::new(); // (start, len)
        let mut sum = 0u64;
        {
            let m = self.mem.borrow();
            let d = &m.dev[self.buf_off(id)..self.buf_off(id) + nr * 32];
            for e in d.as_chunks::<32>().0 {
                let (snsid, saddr, nbyte) = (get_u32(e, 0), get_u64(e, 8), get_u32(e, 16));
                if snsid != NSID_SLM {
                    return self.copy_wrong_source(snsid);
                }
                if !slm.in_range(saddr, u64::from(nbyte)) {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                sum += u64::from(nbyte);
                src.push((saddr, nbyte as usize));
            }
        }
        if sum != total || !slm.in_range(dst, total) {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        if src.iter().any(|&(s, n)| dst < s + n as u64 && s < dst + total) {
            return fail(NvmeStatus::OVERLAPPING_IO_RANGE);
        }
        // the destination overlaps no source (checked above), so the ranges can be copied one after the other
        let r = {
            let mut mem = slm.mem.borrow_mut();
            let mut at = dst as usize;
            src.iter().try_for_each(|&(s, n)| {
                let r = mem.copy_within(s as usize, n, at);
                at += n;
                r
            })
        };
        self.slm_done(r, |s| s.copies += 1, total)
    }
}

// ---- host side API ------------------------------------------------------------------------------------------------------

impl Ssd {
    #[cfg_attr(not(feature = "host"), allow(dead_code))]
    fn slm_cdw(sb: u64, len: usize) -> [u32; 16] {
        let mut c = [0u32; 16];
        c[10] = sb as u32;
        c[11] = (sb >> 32) as u32;
        c[12] = len as u32;
        c
    }

    #[cfg(feature = "host")]
    /// Memory Write of `data` at byte `sb`.
    ///
    /// # Errors
    /// The command's status.
    pub async fn slm_write(&self, sb: u64, data: &[u8]) -> Result<(), NvmeStatus> {
        if data.len() > SLM_MAX_XFER {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let host = self.cs_host_buf();
        self.host_copy_in(host, data);
        let r = self.execute_cmd(1, Op::MemWrite, NSID_SLM, Self::slm_cdw(sb, data.len()), host).await;
        self.cs_result(r).map(|_| ())
    }

    #[cfg(feature = "host")]
    /// Memory Read of `len` bytes at `sb`.
    ///
    /// # Errors
    /// The command's status.
    pub async fn slm_read(&self, sb: u64, len: usize) -> Result<Vec<u8>, NvmeStatus> {
        if len > SLM_MAX_XFER {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let host = self.cs_host_buf();
        self.host_fill(host, len, 0xEE);
        let r = self.execute_cmd(1, Op::MemRead, NSID_SLM, Self::slm_cdw(sb, len), host).await;
        self.cs_result(r)?;
        Ok(self.host_copy_out(host, len))
    }

    #[cfg(feature = "host")]
    /// Memory Fill (fills with zeros).
    ///
    /// # Errors
    /// The command's status.
    pub async fn slm_fill(&self, sb: u64, len: usize) -> Result<(), NvmeStatus> {
        let r = self.execute_cmd(1, Op::MemFill, NSID_SLM, Self::slm_cdw(sb, len), 0).await;
        self.cs_result(r).map(|_| ())
    }

    /// Enable the Memory Copy descriptor formats (2h, 3h, 4h) in Host Behavior Support (CDFE), keeping its other fields: a host must
    /// do this before its first Memory Copy.
    ///
    /// # Errors
    /// The Set Features status.
    #[cfg(feature = "hbs")]
    pub async fn slm_enable_copy_formats(&self) -> Result<(), NvmeStatus> {
        let h = crate::hbs::HostBehavior { cdfe: self.hbs_get().cdfe | 0x1C, ..self.hbs_get() };
        match self.hbs_set(&h).await {
            NvmeStatus::SUCCESS => Ok(()),
            e => Err(e),
        }
    }

    /// [`Ssd::slm_copy`] after enabling the copy formats (where Host Behavior Support exists): the shell's copy.
    ///
    /// # Errors
    /// The Set Features or the command's status.
    pub async fn slm_copy_enabled(&self, dst: u64, srcs: &[(u64, u32)]) -> Result<(), NvmeStatus> {
        #[cfg(feature = "hbs")]
        self.slm_enable_copy_formats().await?;
        self.slm_copy(dst, srcs).await
    }

    /// Memory Copy from logical blocks (descriptor format 2h): `(source NSID, starting LBA, blocks)` ranges to `dst`.
    ///
    /// # Errors
    /// The command's status.
    pub async fn slm_copy_blocks_from(&self, dst: u64, srcs: &[(u32, u64, u16)]) -> Result<(), NvmeStatus> {
        let host = self.cs_host_buf();
        let mut buf = Vec::new();
        for &(ns, slba, nlb) in srcs {
            let mut e = [0u8; 32];
            e[0..4].copy_from_slice(&ns.to_le_bytes());
            e[8..16].copy_from_slice(&slba.to_le_bytes());
            e[16..18].copy_from_slice(&nlb.saturating_sub(1).to_le_bytes());
            buf.extend_from_slice(&e);
        }
        self.host_copy_in(host, &buf);
        let total: u64 = srcs.iter().map(|&(_, _, n)| u64::from(n) * PAGE_SIZE as u64).sum();
        let mut c = [0u32; 16];
        c[2] = total as u32;
        c[3] = (total >> 32) as u32;
        c[10] = dst as u32;
        c[11] = (dst >> 32) as u32;
        c[12] = (srcs.len().max(1) as u32 - 1) | (COPY_FMT_LBA << 8);
        let r = self.execute_cmd(1, Op::MemCopy, NSID_SLM, c, host).await;
        self.cs_result(r).map(|_| ())
    }

    /// Memory Copy: gather `(source start, bytes)` ranges to `dst`.
    ///
    /// # Errors
    /// The command's status.
    pub async fn slm_copy(&self, dst: u64, srcs: &[(u64, u32)]) -> Result<(), NvmeStatus> {
        self.slm_copy_fmt(dst, srcs, COPY_FMT_BYTES, None).await
    }

    /// Memory Copy with an explicit descriptor format and, optionally, a forced total length.
    ///
    /// # Errors
    /// The command's status.
    pub async fn slm_copy_fmt(&self, dst: u64, srcs: &[(u64, u32)], desfmt: u32, total_override: Option<u64>) -> Result<(), NvmeStatus> {
        let host = self.cs_host_buf();
        let mut buf = Vec::new();
        let mut total = 0u64;
        for &(s, n) in srcs {
            let mut e = [0u8; 32];
            e[0..4].copy_from_slice(&NSID_SLM.to_le_bytes());
            e[8..16].copy_from_slice(&s.to_le_bytes());
            e[16..20].copy_from_slice(&n.to_le_bytes());
            buf.extend_from_slice(&e);
            total += u64::from(n);
        }
        self.host_copy_in(host, &buf);
        let total = total_override.unwrap_or(total);
        let mut c = [0u32; 16];
        c[2] = total as u32;
        c[3] = (total >> 32) as u32;
        c[10] = dst as u32;
        c[11] = (dst >> 32) as u32;
        c[12] = (srcs.len().max(1) as u32 - 1) | (desfmt << 8);
        let r = self.execute_cmd(1, Op::MemCopy, NSID_SLM, c, host).await;
        self.cs_result(r).map(|_| ())
    }

    #[cfg(feature = "host")]
    /// Identify Namespace of the SLM namespace.
    ///
    /// # Errors
    /// The command's status.
    pub async fn slm_identify_namespace(&self) -> Result<SlmIdNs, NvmeStatus> {
        Ok(parse_slm_identify_namespace(&self.identify_csi(CNS_NVM_NAMESPACE, NSID_SLM, CSI_SLM).await?))
    }
}
