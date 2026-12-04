//! NVMe **Computational Programs** (CSI 04h) and **Subsystem Local Memory**
//! (CSI 03h) command sets, as of their 1.3 revisions.
//!
//! ```text
//!   NSID 1  NVM command set          the SSD
//!   NSID 2  Compute namespace        runs programs      (Computational Programs CS)
//!   NSID 3  Memory namespace (SLM)   SLM_SIZE bytes     (Subsystem Local Memory CS)
//! ```
//! Programs work on *memory ranges* of the SLM namespace.  A program is either
//! **device-defined** (indexes `0..CP_DEVICE_PROGRAMS`, built in: CRC-32, count
//! byte, fill, sum of words) or **downloadable** (indexes above; type 01h, an
//! eBPF image, see `ebpf.rs`, feature `cs-ebpf`).  Life cycle: Load Program (in pieces) ->
//! Program Activation Management (activate) -> Execute Program (any number of
//! times, on a Memory Range Set created with Memory Range Set Management, or on
//! ranges listed in the command's own data buffer) -> deactivate / unload.
//!
//! Commands implemented
//! * admin  : Load Program 85h, Program Activation Management 88h, Memory Range Set Management 89h
//! * I/O    : Execute Program 01h (CSI 04h); Memory Read 02h, Write 05h, Fill 04h, Copy 01h (CSI 03h)
//! * Identify: CNS 05h / 06h / 07h / 08h for both command sets, CNS 03h descriptors
//! * Logs   : Program List 82h, Downloadable Program Types 83h, Memory Range Set List 84h
//!
//! The compute engine: a program runs when its Execute is dispatched (its effects are on the memory at once); its completion
//! joins one queue shared by all controllers, in the order the arbitration of the submission queues gives (`cs_reschedule`),
//! and `cs_task` posts the completions from the head.  Abort takes a queued Execute out.  [`Ssd::cs_hold_engine`] holds the
//! queue (tests stack commands with it and read the order with [`Ssd::cs_queue`]).  Nothing here takes modelled time.
//!
//! Everything here exists from NVMe revision 2.0 on (`NvmeVersion::V2_0`).

use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;
use crate::types::*;

/// The memory a program sees: byte addressable, offsets from 0.
pub trait Mem {
    fn len(&self) -> u64;
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    fn load(&self, off: u64) -> Option<u8>;
    fn store(&mut self, off: u64, v: u8) -> bool;
}

/// Specification Version Descriptor of both command sets: revision 1.3.0.
pub const CS_SPEC_VERSION: u32 = 0x0001_0300;
/// Program type: eBPF (see [`crate::ebpf`]).
pub const PTYPE_EBPF: u8 = 0x01;

pub const PEOCC_EMPTY: u8 = 0;
pub const PEOCC_DOWNLOADABLE: u8 = 1;
pub const PEOCC_DEVICE: u8 = 2;

// Device-defined programs (program index = number)
pub const DP_CRC32: usize = 0;
pub const DP_COUNT_BYTE: usize = 1;
pub const DP_FILL: usize = 2;
pub const DP_SUM32: usize = 3;
const _: () = assert!(CP_DEVICE_PROGRAMS == 4 && CP_DEVICE_PROGRAMS < CP_MAX_PROGRAMS);

/// Bytes of one Memory Range descriptor.
pub const MRD_LEN: usize = 32;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// One memory range of a Memory Range Set / Execute Program data buffer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MemRange {
    /// Memory namespace (must be the SLM namespace).
    pub mnsid: u32,
    /// Length in bytes (dword multiple).
    pub len: u32,
    /// Starting byte (dword aligned).
    pub sb: u64,
}

impl MemRange {
    #[must_use]
    pub fn slm(sb: u64, len: u32) -> Self {
        MemRange { mnsid: NSID_SLM, len, sb }
    }
    #[must_use]
    pub fn to_bytes(&self) -> [u8; MRD_LEN] {
        let mut b = [0u8; MRD_LEN];
        b[0..4].copy_from_slice(&self.mnsid.to_le_bytes());
        b[4..8].copy_from_slice(&self.len.to_le_bytes());
        b[8..16].copy_from_slice(&self.sb.to_le_bytes());
        b
    }
    #[must_use]
    pub fn from_bytes(b: &[u8]) -> Self {
        MemRange { mnsid: get_u32(b, 0), len: get_u32(b, 4), sb: get_u64(b, 8) }
    }
}

#[derive(Clone, Default, Debug)]
pub struct ProgramSlot {
    pub peocc: u8,
    pub ptype: u8,
    pub pit: u8,
    pub pid: u64,
    pub psize: u32,
    pub image: Vec<u8>,
    /// Which 2^LPG-byte granules of the image have arrived.
    pub filled: Vec<bool>,
    /// Fully received, validated and decoded.
    pub loaded: bool,
    /// The program as its runtime loaded it (see [`super::runtime`]).
    pub prog: super::runtime::Loaded,
    pub active: bool,
    /// Executions in progress (a program in use cannot be deactivated / unloaded).
    pub running: u16,
}

/// At most `CP_MAX_RANGES` ranges, inline: a set takes no heap.
#[derive(Clone, Copy, Default, Debug)]
pub struct RangeSet {
    pub rsid: u16,
    pub ranges: SmallVec<MemRange, CP_MAX_RANGES>,
    pub running: u16,
}

/// Counters of the computational command sets (since power-on; `Ssd::cs_stats`, shell `compute`).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct CsStats {
    /// Execute Program commands that ran a program, and how many of them faulted (bad access, endless loop).
    pub executes: u64,
    pub faults: u64,
    /// Of the faults, the runaway programs (stopped at the step limit); the rest were bad accesses or helper arguments.
    pub runaways: u64,
    /// Steps run.
    pub steps: u64,
    /// Subsystem Local Memory commands and the bytes they moved (a Copy counts its bytes once).
    pub slm_reads: u64,
    pub slm_writes: u64,
    pub slm_fills: u64,
    pub slm_copies: u64,
    pub slm_bytes: u64,
}

/// Controller state of the computational command sets.  All of it is volatile:
/// programs, range sets, activation and SLM contents are lost at power-on reset.
/// An Execute whose program has run (its effects are on the memory) and whose completion waits in the engine's queue.  The worker
/// that took the command is already free; `cs_task` posts the completion, and Abort can cancel it before then.
#[derive(Debug)]
pub struct Parked {
    pub sqe: Sqe,
    /// Aborted: posted next (with Command Abort Requested), even while the engine is held.
    pub aborted: bool,
    pub status: Status,
    pub value: u64,
    pub pind: usize,
    pub rsid: u16,
    /// The controller the command came through, whose `cs_task` posts the completion.
    pub cix: usize,
    /// Arbitration class of its submission queue: 0 = round robin (or urgent), 1 high, 2 medium, 3 low.
    pub class: u8,
    /// Weights `HPW+1, MPW+1, LPW+1` of that controller at the time (weighted round robin only).
    pub weights: [u32; 3],
}

/// The compute engine's VM backend, by name (the shell's `compute`): what runs downloaded programs.  Device-defined programs are native
/// code in every build.
pub const ENGINE_BACKEND: &str = if cfg!(feature = "cs-ebpf") {
    "eBPF interpreter (src/cmdset/cs/ebpf.rs, through the ProgramRuntime trait)"
} else {
    "none: device-defined programs only (feature cs-ebpf is off)"
};

/// `do_execute` returns this completion time when it has parked the command (the caller must not complete it).
pub(crate) const PARKED: u64 = u64::MAX;

pub struct CsState {
    /// Programs that have run, their completions in the order the engine posts them.
    pub parked: RefCell<Vec<Parked>>,
    /// The engine is held: nothing is posted from the queue but aborted commands (`Ssd::cs_hold_engine`).
    pub hold: Cell<bool>,
    /// One wake-up signal per controller (each has its own `cs_task`).
    pub park_sig: [embassy_sync::signal::Signal<crate::fw::Rm, ()>; crate::subsystem::MAX_CONTROLLERS],
    /// The queue (controller, qid) whose program started last: round robin goes on from there.
    pub last_q: Cell<(usize, u16)>,
    /// Scratch for `cs_reschedule`: the entries left to place, and the new order (kept so that it allocates only while they grow).
    pub scratch: RefCell<[Vec<usize>; 2]>,
    pub programs: RefCell<Vec<ProgramSlot>>,
    pub sets: RefCell<SmallVec<RangeSet, CP_MAX_RANGE_SETS>>,
    pub slm: RefCell<Vec<u8>>,
    /// Host scratch buffer for the convenience API.
    pub host_buf: Cell<Option<u64>>,
    pub stats: Cell<CsStats>,
    /// Values the last downloaded program's run traced (the eBPF `trace` helper).
    pub trace: RefCell<Vec<u64>>,
}

impl core::fmt::Debug for CsState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("CsState").finish_non_exhaustive()
    }
}

impl Default for CsState {
    fn default() -> Self {
        Self::new()
    }
}

impl CsState {
    #[must_use]
    pub fn new() -> Self {
        let mut programs = vec![ProgramSlot::default(); CP_MAX_PROGRAMS];
        for p in programs.iter_mut().take(CP_DEVICE_PROGRAMS) {
            p.peocc = PEOCC_DEVICE;
        }
        CsState {
            parked: RefCell::new(Vec::new()),
            hold: Cell::new(false),
            park_sig: core::array::from_fn(|_| embassy_sync::signal::Signal::new()),
            last_q: Cell::new((0, 0)),
            scratch: RefCell::new([Vec::new(), Vec::new()]),
            programs: RefCell::new(programs),
            sets: RefCell::new(SmallVec::new()),
            slm: RefCell::new(vec![0; if cfg!(feature = "cs") { SLM_SIZE } else { 0 }]), // not allocated without the feature
            host_buf: Cell::new(None),
            stats: Cell::new(CsStats::default()),
            trace: RefCell::new(Vec::new()),
        }
    }

    /// Effect of a Sanitize: downloaded programs and their indexes are deleted,
    /// SLM is cleared to zero; memory range sets and device-defined programs
    /// (and their activation) are not affected.
    pub(crate) fn count(&self, f: impl FnOnce(&mut CsStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }

    pub fn sanitize(&self) {
        self.erase_programs();
        self.erase_slm();
    }

    /// The downloaded programs are deleted (a cryptographic erase of the compute namespace).
    pub(crate) fn erase_programs(&self) {
        for p in self.programs.borrow_mut().iter_mut().skip(CP_DEVICE_PROGRAMS) {
            *p = ProgramSlot::default();
        }
    }

    /// SLM is cleared to zero (a cryptographic erase of the SLM namespace).
    pub(crate) fn erase_slm(&self) {
        self.slm.borrow_mut().fill(0);
    }
}

// ---------------------------------------------------------------------------
// Range checking
// ---------------------------------------------------------------------------

/// `n <= CP_MAX_RANGES` descriptors from `b`.
fn parse_range_descs(b: &[u8], n: usize) -> SmallVec<MemRange, CP_MAX_RANGES> {
    let mut v = SmallVec::new();
    for i in 0..n.min(CP_MAX_RANGES) {
        v.push(MemRange::from_bytes(&b[i * MRD_LEN..]));
    }
    v
}

/// Validate a list of memory ranges: all in the SLM namespace, dword aligned,
/// non-empty, inside the memory, and no two overlapping.
fn check_ranges(rs: &[MemRange]) -> Result<(), NvmeStatus> {
    for r in rs {
        if r.mnsid != NSID_SLM {
            return Err(NvmeStatus::INVALID_MEMORY_NAMESPACE);
        }
        if r.len == 0 || r.len % 4 != 0 || r.sb % 4 != 0 || r.sb + u64::from(r.len) > SLM_SIZE as u64 {
            return Err(NvmeStatus::INVALID_FIELD);
        }
    }
    for (i, a) in rs.iter().enumerate() {
        for b in &rs[i + 1..] {
            if a.sb < b.sb + u64::from(b.len) && b.sb < a.sb + u64::from(a.len) {
                return Err(NvmeStatus::OVERLAPPING_MEMORY_RANGES);
            }
        }
    }
    Ok(())
}

/// The memory a program sees: the ranges concatenated, addressed from 0.
struct RangeMem<'a> {
    slm: &'a mut [u8],
    ranges: &'a [MemRange],
    total: u64,
}

impl<'a> RangeMem<'a> {
    fn new(slm: &'a mut [u8], ranges: &'a [MemRange]) -> Self {
        let total = ranges.iter().map(|r| u64::from(r.len)).sum();
        RangeMem { slm, ranges, total }
    }
    fn locate(&self, off: u64) -> Option<usize> {
        let mut base = 0u64;
        for r in self.ranges {
            if off < base + u64::from(r.len) {
                return Some((r.sb + (off - base)) as usize);
            }
            base += u64::from(r.len);
        }
        None
    }
    fn bytes(&self) -> impl Iterator<Item = u8> + '_ {
        self.ranges
            .iter()
            .flat_map(move |r| self.slm[r.sb as usize..r.sb as usize + r.len as usize].iter().copied())
    }
}

impl Mem for RangeMem<'_> {
    fn len(&self) -> u64 {
        self.total
    }
    fn load(&self, off: u64) -> Option<u8> {
        self.locate(off).map(|i| self.slm[i])
    }
    fn store(&mut self, off: u64, v: u8) -> bool {
        match self.locate(off) {
            Some(i) => {
                self.slm[i] = v;
                true
            }
            None => false,
        }
    }
}

/// Run a device-defined program: `(return value, steps)`.
fn run_builtin(pind: usize, mem: &mut RangeMem, p1: u64) -> (u64, u64) {
    let steps = mem.total / 4 + 8;
    let value = match pind {
        DP_CRC32 => {
            // CRC-32 (IEEE 802.3, reflected, init FFFFFFFFh, final xor FFFFFFFFh)
            let mut crc = !0u32;
            for b in mem.bytes() {
                crc ^= u32::from(b);
                for _ in 0..8 {
                    crc = if crc & 1 != 0 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
                }
            }
            u64::from(!crc)
        }
        DP_COUNT_BYTE => mem.bytes().filter(|&b| b == p1 as u8).count() as u64,
        DP_FILL => {
            for r in mem.ranges {
                mem.slm[r.sb as usize..r.sb as usize + r.len as usize].fill(p1 as u8);
            }
            mem.total
        }
        DP_SUM32 => {
            let mut sum = 0u64;
            for r in mem.ranges {
                for w in mem.slm[r.sb as usize..r.sb as usize + r.len as usize].as_chunks::<4>().0.iter() {
                    sum = sum.wrapping_add(u64::from(u32::from_le_bytes([w[0], w[1], w[2], w[3]])));
                }
            }
            sum
        }
        _ => 0,
    };
    (value, steps)
}


// ---------------------------------------------------------------------------
// Identify structures and log pages (byte-exact, pure)
// ---------------------------------------------------------------------------

/// I/O command set specific Identify Namespace of a Compute namespace (CNS 05h, CSI 04h).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CpIdNs {
    pub maxact: u16,
    pub maxmemrs: u16,
    pub mrsg: u16,
    pub maxmemr: u8,
    /// MiB; 0 = no limit.
    pub maxpb: u64,
    pub lpg: u8,
}

#[cfg(feature = "host")]
#[must_use]
pub fn build_cp_identify_namespace() -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_cp_identify_namespace(&mut v);
    v
}

/// build_cp_identify_namespace into `out` (zero filled, at least 4096 bytes).
pub fn write_cp_identify_namespace(out: &mut [u8]) {
    let b = &mut out[..4096];
    put_u16(b, 0, CP_MAX_ACTIVE as u16); // MAXACT
    put_u16(b, 2, CP_MAX_RANGE_SETS as u16); // MAXMEMRS
    put_u16(b, 4, 2); // MRSG: 2^2 = 4-byte (dword) granularity
    b[6] = CP_MAX_RANGES as u8; // MAXMEMR
    put_u64(b, 8, 1); // MAXPB: 1 MiB (the real limit is smaller; see docs)
    b[16] = CP_LOAD_GRANULARITY_LOG2; // LPG
}


#[must_use]
pub fn parse_cp_identify_namespace(b: &[u8]) -> CpIdNs {
    CpIdNs {
        maxact: get_u16(b, 0),
        maxmemrs: get_u16(b, 2),
        mrsg: get_u16(b, 4),
        maxmemr: b[6],
        maxpb: get_u64(b, 8),
        lpg: b[16],
    }
}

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
    /// Copy descriptor formats supported, a bit mask: bit n = format n (bytes 27:26; the position is assumed).
    pub mcdfs: u16,
    /// Format 0 descriptor: valid bit and data size (log2 bytes).
    pub f0_val: bool,
    pub f0_ds: u8,
}

/// Memory Copy descriptor formats this namespace accepts, as a bit mask (bit n = format n): format 4 (byte addressed ranges) only.
pub const SLM_COPY_FORMATS: u16 = 1 << 4;

#[cfg(feature = "host")]
#[must_use]
pub fn build_slm_identify_namespace() -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_slm_identify_namespace(&mut v);
    v
}

/// build_slm_identify_namespace into `out` (zero filled, at least 4096 bytes).
pub fn write_slm_identify_namespace(out: &mut [u8]) {
    let b = &mut out[..4096];
    put_u64(b, 0, SLM_SIZE as u64); // NSZE
    b[8] = 0; // NF: one format
    put_u32(b, 9, 16); // NOWG: 16 dwords (64 bytes)
    put_u64(b, 13, SLM_MAX_XFER as u64); // MCMCL
    put_u32(b, 21, SLM_MAX_XFER as u32); // MCMSSRL
    b[25] = (SLM_MAX_COPY_RANGES - 1) as u8; // MCMSRC (0's based)
    put_u16(b, 26, SLM_COPY_FORMATS); // copy descriptor formats supported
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
        mcdfs: get_u16(b, 26),
        f0_val: b[527] & 0x80 != 0,
        f0_ds: b[512],
    }
}

/// I/O command set specific Identify Controller (CNS 06h) of CSI 03h / 04h:
/// only the specification version.
#[cfg(feature = "host")]
#[must_use]
pub fn build_cs_identify_controller() -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_cs_identify_controller(&mut v);
    v
}

/// build_cs_identify_controller into `out` (zero filled, at least 4096 bytes).
pub fn write_cs_identify_controller(out: &mut [u8]) {
    let b = &mut out[..4096];
    put_u32(b, 0, CS_SPEC_VERSION);
}


#[must_use]
pub fn parse_cs_identify_controller(b: &[u8]) -> u32 {
    get_u32(b, 0)
}

/// One entry of the Program List log page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProgramInfo {
    pub pind: u16,
    pub peocc: u8,
    pub act: bool,
    pub pit: u8,
    pub pid: u64,
    /// Index into the Downloadable Program Types list.
    pub ptype_index: u8,
}

/// Program List (LID 82h): 64-byte header (NUMD = valid dwords), then one
/// 64-byte descriptor per program index, ascending.
#[cfg(feature = "host")]
#[must_use]
pub fn build_program_list(v: &[ProgramInfo]) -> Vec<u8> {
    let mut b = vec![0u8; 64 + 64 * v.len()];
    let dw = (b.len() / 4) as u32;
    put_u32(&mut b, 0, dw);
    for (i, p) in v.iter().enumerate() {
        let o = 64 + 64 * i;
        b[o] = ((p.pit & 7) << 3) | (u8::from(p.act) << 2) | (p.peocc & 3);
        b[o + 1] = p.ptype_index & 3;
        put_u64(&mut b, o + 8, p.pid);
    }
    b
}

#[must_use]
pub fn parse_program_list(b: &[u8]) -> Vec<ProgramInfo> {
    let total = (get_u32(b, 0) as usize * 4).min(b.len());
    let n = total.saturating_sub(64) / 64;
    (0..n)
        .map(|i| {
            let o = 64 + 64 * i;
            ProgramInfo {
                pind: i as u16,
                peocc: b[o] & 3,
                act: b[o] & 4 != 0,
                pit: (b[o] >> 3) & 7,
                pid: get_u64(b, o + 8),
                ptype_index: b[o + 1] & 3,
            }
        })
        .collect()
}

/// Downloadable Program Types (LID 83h): 32-byte header, 32-byte descriptors
/// `(PTYPE, VER, type specific)`.  The type-specific dword carries the eBPF instruction set revision.
#[cfg(feature = "host")]
#[must_use]
pub fn build_program_types() -> Vec<u8> {
    let mut b = vec![0u8; 32 + 32 * N_PROGRAM_TYPES];
    write_program_types(&mut b);
    b
}

/// Downloadable program types compiled in: one per runtime (see [`super::runtime::RUNTIMES`]).
pub const N_PROGRAM_TYPES: usize = super::runtime::RUNTIMES.len();

/// Fill the Program Types log page (header and one descriptor per compiled-in type); returns its length.
pub(crate) fn write_program_types(b: &mut [u8]) -> usize {
    let total = 32 + 32 * N_PROGRAM_TYPES;
    put_u32(b, 0, (total / 4) as u32);
    for (i, &(ptype, info)) in super::runtime::RUNTIMES.iter().enumerate() {
        let d = 32 + 32 * i;
        b[d] = ptype;
        b[d + 1] = 0;
        put_u32(b, d + 4, info);
    }
    total
}

/// Host Addressable Namespaces log (85h): the namespaces whose memory the host reads and writes with the Subsystem Local Memory commands (here the one
/// SLM namespace).  Layout (**invented from memory of the idea, unverified**): dword 0 = total dwords of the page; from byte 32 one 32-byte entry per
/// namespace: NSID (3:0), CSI (4), flags (5; bit 0 = Memory Read / Write / Fill / Copy accepted), size in bytes (15:8), copy descriptor formats
/// supported (17:16, as in Identify Namespace).
pub(crate) fn write_host_addressable(b: &mut [u8]) -> usize {
    let total = 32 + 32;
    put_u32(b, 0, (total / 4) as u32);
    put_u32(b, 32, NSID_SLM);
    b[36] = CSI_SLM;
    b[37] = 1;
    put_u64(b, 40, SLM_SIZE as u64);
    put_u16(b, 48, SLM_COPY_FORMATS);
    total
}

/// One entry of the Host Addressable Namespaces log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HostAddressableNs {
    pub nsid: u32,
    pub csi: u8,
    pub flags: u8,
    pub size: u64,
    pub copy_formats: u16,
}

#[must_use]
pub fn parse_host_addressable(b: &[u8]) -> Vec<HostAddressableNs> {
    let total = (get_u32(b, 0) as usize * 4).min(b.len());
    (0..total.saturating_sub(32) / 32)
        .map(|i| {
            let o = 32 + 32 * i;
            HostAddressableNs { nsid: get_u32(b, o), csi: b[o + 4], flags: b[o + 5], size: get_u64(b, o + 8), copy_formats: get_u16(b, o + 16) }
        })
        .collect()
}

#[must_use]
pub fn parse_program_types(b: &[u8]) -> Vec<(u8, u8, u32)> {
    let total = (get_u32(b, 0) as usize * 4).min(b.len());
    (0..total.saturating_sub(32) / 32)
        .map(|i| {
            let o = 32 + 32 * i;
            (b[o], b[o + 1], get_u32(b, o + 4))
        })
        .collect()
}

/// Memory Range Set List (LID 84h): 4-byte header (NUMD), then per set a 32-byte
/// descriptor (RSID u16, NMR u32) followed by NMR 32-byte memory range
/// descriptors.  Set 0 (the Execute Program data buffer set) is always first;
/// `rio` = Return Identifiers Only (NMR = 0, no range descriptors).
#[cfg(feature = "host")]
#[must_use]
pub fn build_mrs_list(sets: &[(u16, Vec<MemRange>)], rio: bool) -> Vec<u8> {
    let mut b = vec![0u8; 4];
    let put_set = |b: &mut Vec<u8>, rsid: u16, ranges: &[MemRange]| {
        let o = b.len();
        b.resize(o + 32, 0);
        put_u16(b, o, rsid);
        put_u32(b, o + 2, if rio { 0 } else { ranges.len() as u32 });
        if !rio {
            for r in ranges {
                b.extend_from_slice(&r.to_bytes());
            }
        }
    };
    put_set(&mut b, 0, &[]);
    for (rsid, ranges) in sets {
        put_set(&mut b, *rsid, ranges);
    }
    let dw = (b.len() / 4) as u32;
    put_u32(&mut b, 0, dw);
    b
}

#[must_use]
pub fn parse_mrs_list(b: &[u8]) -> Vec<(u16, Vec<MemRange>)> {
    let total = (get_u32(b, 0) as usize * 4).min(b.len());
    let mut out = Vec::new();
    let mut o = 4;
    while o + 32 <= total {
        let rsid = get_u16(b, o);
        let nmr = get_u32(b, o + 2) as usize;
        o += 32;
        let mut v = Vec::new();
        for _ in 0..nmr {
            if o + MRD_LEN > total {
                break;
            }
            v.push(MemRange::from_bytes(&b[o..]));
            o += MRD_LEN;
        }
        out.push((rsid, v));
    }
    out
}

/// CDW2-CDW13 of an Execute Program command.
#[must_use]
pub fn exec_cdw(pind: u16, rsid: u16, numr: u32, dlen: u32, cparam1: u64, cparam2: u64) -> [u32; 16] {
    let mut c = [0u32; 16];
    c[2] = u32::from(pind) | (u32::from(rsid) << 16);
    c[3] = numr;
    c[4] = dlen;
    c[10] = cparam1 as u32;
    c[11] = (cparam1 >> 32) as u32;
    c[12] = cparam2 as u32;
    c[13] = (cparam2 >> 32) as u32;
    c
}

// ---------------------------------------------------------------------------
// Controller side: admin commands
// ---------------------------------------------------------------------------

type Res = (NvmeStatus, u32);

impl Ssd {
    /// Load Program (85h): load a piece of a program image, or unload (SEL = 1).
    pub(crate) async fn cp_admin_load(&self, cmd: &AdminCmd) -> Res {
        if self.nvme.sanitize_active() {
            return (NvmeStatus::SANITIZE_IN_PROGRESS, 0);
        }
        if cmd.nsid != NSID_COMPUTE {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        let pind = (cmd.cdw10 & 0xFFFF) as usize;
        let ptype = ((cmd.cdw10 >> 16) & 0xFF) as u8;
        let unload = (cmd.cdw10 >> 24) & 1 != 0;
        let pit = ((cmd.cdw10 >> 25) & 7) as u8;
        if unload {
            return self.cp_unload(pind);
        }
        let psize = cmd.cdw11;
        let pid = u64::from(cmd.cdw12) | (u64::from(cmd.cdw13) << 32);
        let (numb, loff) = (cmd.cdw14, cmd.cdw15);
        let gran = 1u32 << CP_LOAD_GRANULARITY_LOG2;

        if pind >= CP_MAX_PROGRAMS {
            return (NvmeStatus::INVALID_PROGRAM_INDEX, 0); // includes FFFFh
        }
        if pit > 1 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if pind < CP_DEVICE_PROGRAMS {
            return (NvmeStatus::PROGRAM_INDEX_NOT_DOWNLOADABLE, 0);
        }
        if !super::runtime::supported(ptype) {
            return (NvmeStatus::INVALID_PROGRAM_TYPE, 0);
        }
        if psize == 0 || !psize.is_multiple_of(gran) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if psize as usize > CP_MAX_PROGRAM_BYTES {
            return (NvmeStatus::PROGRAM_TOO_BIG, 0);
        }
        if numb == 0 || numb % gran != 0 || loff % gran != 0 || numb as usize > ADMIN_BUF_SIZE {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if u64::from(loff) + u64::from(numb) > u64::from(psize) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        {
            let progs = self.nvme.cs.programs.borrow();
            let s = &progs[pind];
            if s.active || s.running > 0 {
                return (NvmeStatus::PROGRAM_IN_USE, 0);
            }
            if loff != 0 {
                if s.peocc != PEOCC_DOWNLOADABLE || s.image.is_empty() {
                    return (NvmeStatus::NO_PROGRAM, 0); // the first piece must come first
                }
                if s.psize != psize {
                    return (NvmeStatus::INVALID_FIELD, 0);
                }
            }
        }
        // The piece is DMAed into a pool page and used from there (no heap copy); everything below runs without an await.
        let r = self.admin_data_in_with(cmd.prp1, cmd.prp2, numb as usize, |data| -> Res {
            // Re-check after the DMA (no await below).
            let mut progs = self.nvme.cs.programs.borrow_mut();
            let s = &mut progs[pind];
            if s.active || s.running > 0 {
                return (NvmeStatus::PROGRAM_IN_USE, 0);
            }
            if loff == 0 {
                // First piece: (re)start the program at this index.
                *s = ProgramSlot {
                    peocc: PEOCC_DOWNLOADABLE,
                    ptype,
                    pit,
                    pid,
                    psize,
                    image: vec![0; psize as usize],
                    filled: vec![false; (psize / gran) as usize],
                    ..Default::default()
                };
            } else if s.peocc != PEOCC_DOWNLOADABLE || s.image.len() != psize as usize {
                return (NvmeStatus::NO_PROGRAM, 0);
            }
            let o = loff as usize;
            s.image[o..o + data.len()].copy_from_slice(data);
            for g in (o / gran as usize)..((o + data.len()) / gran as usize) {
                s.filled[g] = true;
            }
            if s.filled.iter().all(|f| *f) {
                if let Some(prog) = super::runtime::load(ptype, &s.image) {
                    s.prog = prog;
                    s.loaded = true;
                } else {
                    *s = ProgramSlot::default(); // rejected: the index is empty again
                    return (NvmeStatus::INVALID_PROGRAM_DATA, 0);
                }
            }
            (NvmeStatus::SUCCESS, 0)
        }).await;
        match r {
            Ok(r) => r,
            Err(s) => (s, 0),
        }
    }

    fn cp_unload(&self, pind: usize) -> Res {
        let mut progs = self.nvme.cs.programs.borrow_mut();
        if pind == 0xFFFF {
            // all downloadable programs
            if progs.iter().skip(CP_DEVICE_PROGRAMS).any(|p| p.active || p.running > 0) {
                return (NvmeStatus::PROGRAM_IN_USE, 0);
            }
            for p in progs.iter_mut().skip(CP_DEVICE_PROGRAMS) {
                *p = ProgramSlot::default();
            }
            return (NvmeStatus::SUCCESS, 0);
        }
        if pind >= CP_MAX_PROGRAMS {
            return (NvmeStatus::INVALID_PROGRAM_INDEX, 0);
        }
        if pind < CP_DEVICE_PROGRAMS {
            return (NvmeStatus::PROGRAM_INDEX_NOT_DOWNLOADABLE, 0);
        }
        let p = &mut progs[pind];
        if p.peocc == PEOCC_EMPTY {
            return (NvmeStatus::NO_PROGRAM, 0);
        }
        if p.active || p.running > 0 {
            return (NvmeStatus::PROGRAM_IN_USE, 0);
        }
        *p = ProgramSlot::default();
        (NvmeStatus::SUCCESS, 0)
    }

    /// Program Activation Management (88h).
    pub(crate) fn cp_admin_activation(&self, cmd: &AdminCmd) -> Res {
        if self.nvme.sanitize_active() {
            return (NvmeStatus::SANITIZE_IN_PROGRESS, 0);
        }
        if cmd.nsid != NSID_COMPUTE {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        let pind = (cmd.cdw10 & 0xFFFF) as usize;
        let sel = (cmd.cdw10 >> 16) & 0xF;
        let mut progs = self.nvme.cs.programs.borrow_mut();
        match sel {
            0 => {
                // deactivate
                if pind == 0xFFFF {
                    if progs.iter().any(|p| p.running > 0) {
                        return (NvmeStatus::PROGRAM_IN_USE, 0);
                    }
                    for p in progs.iter_mut() {
                        p.active = false;
                    }
                    return (NvmeStatus::SUCCESS, 0);
                }
                if pind >= CP_MAX_PROGRAMS {
                    return (NvmeStatus::INVALID_PROGRAM_INDEX, 0);
                }
                if progs[pind].running > 0 {
                    return (NvmeStatus::PROGRAM_IN_USE, 0);
                }
                progs[pind].active = false; // deactivating an inactive program succeeds
                (NvmeStatus::SUCCESS, 0)
            }
            1 => {
                if pind >= CP_MAX_PROGRAMS {
                    return (NvmeStatus::INVALID_PROGRAM_INDEX, 0); // includes FFFFh
                }
                let (peocc, loaded, active) = {
                    let p = &progs[pind];
                    (p.peocc, p.loaded, p.active)
                };
                if peocc == PEOCC_EMPTY {
                    return (NvmeStatus::NO_PROGRAM, 0);
                }
                if peocc == PEOCC_DOWNLOADABLE && !loaded {
                    return (NvmeStatus::INVALID_PROGRAM_DATA, 0); // incomplete image
                }
                if active {
                    return (NvmeStatus::SUCCESS, 0);
                }
                if progs.iter().filter(|p| p.active).count() >= CP_MAX_ACTIVE {
                    return (NvmeStatus::MAX_PROGRAMS_ACTIVATED, 0);
                }
                progs[pind].active = true;
                (NvmeStatus::SUCCESS, 0)
            }
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    /// Memory Range Set Management (89h): create (SEL 0) / delete (SEL 1).
    pub(crate) async fn cp_admin_mrs(&self, cmd: &AdminCmd) -> Res {
        if self.nvme.sanitize_active() {
            return (NvmeStatus::SANITIZE_IN_PROGRESS, 0);
        }
        if cmd.nsid != NSID_COMPUTE {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        let sel = cmd.cdw10 & 0xF;
        let rsid = (cmd.cdw10 >> 16) as u16;
        match sel {
            0 => {
                let numr = (cmd.cdw11 & 0xFF) as usize;
                if numr == 0 || numr > 128 {
                    return (NvmeStatus::INVALID_FIELD, 0);
                }
                if numr > CP_MAX_RANGES {
                    return (NvmeStatus::MAX_MEMORY_RANGES_EXCEEDED, 0);
                }
                if self.nvme.cs.sets.borrow().len() >= CP_MAX_RANGE_SETS {
                    return (NvmeStatus::MAX_MEMORY_RANGE_SETS_EXCEEDED, 0);
                }
                let ranges = match self.admin_data_in_with(cmd.prp1, cmd.prp2, numr * MRD_LEN, |d| parse_range_descs(d, numr)).await {
                    Ok(r) => r,
                    Err(s) => return (s, 0),
                };
                if let Err(s) = check_ranges(&ranges) {
                    return (s, 0);
                }
                let mut sets = self.nvme.cs.sets.borrow_mut();
                if sets.len() >= CP_MAX_RANGE_SETS {
                    return (NvmeStatus::MAX_MEMORY_RANGE_SETS_EXCEEDED, 0);
                }
                let id = (1..=0xFFFEu16).find(|i| !sets.iter().any(|s| s.rsid == *i)).expect("fewer range sets than identifiers");
                sets.push(RangeSet { rsid: id, ranges, running: 0 });
                (NvmeStatus::SUCCESS, u32::from(id))
            }
            1 => {
                let mut sets = self.nvme.cs.sets.borrow_mut();
                if rsid == 0xFFFF {
                    if sets.iter().any(|s| s.running > 0) {
                        return (NvmeStatus::MEMORY_RANGE_SET_IN_USE, 0);
                    }
                    sets.clear();
                    return (NvmeStatus::SUCCESS, 0);
                }
                match sets.iter().position(|s| s.rsid == rsid) {
                    None => (NvmeStatus::INVALID_MEMORY_RANGE_SET_ID, 0),
                    Some(i) if sets[i].running > 0 => (NvmeStatus::MEMORY_RANGE_SET_IN_USE, 0),
                    Some(i) => {
                        sets.remove(i);
                        (NvmeStatus::SUCCESS, 0)
                    }
                }
            }
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    /// Log pages 82h-84h into `out` (zero filled, a 4096 byte pool page); returns the length.  Lists that would not fit one page are cut.
    pub(crate) fn cs_log_into(&self, lid: u8, cmd: &AdminCmd, out: &mut [u8]) -> Result<usize, NvmeStatus> {
        if cmd.nsid != 0 && cmd.nsid != NSID_ALL && cmd.nsid != NSID_COMPUTE {
            return Err(NvmeStatus::INVALID_NAMESPACE); // scoped to the compute namespace
        }
        let cap = PAGE_SIZE;
        let b = &mut out[..cap];
        Ok(match lid {
            LID_PROGRAM_LIST => {
                let progs = self.nvme.cs.programs.borrow();
                let n = progs.len().min((cap - 64) / 64);
                for (i, p) in progs.iter().take(n).enumerate() {
                    let o = 64 + 64 * i;
                    b[o] = ((p.pit & 7) << 3) | (u8::from(p.active) << 2) | (p.peocc & 3);
                    b[o + 1] = 0; // program type index
                    put_u64(b, o + 8, p.pid);
                }
                let total = 64 + 64 * n;
                put_u32(b, 0, (total / 4) as u32);
                total
            }
            LID_PROGRAM_TYPES => write_program_types(b),
            LID_HOST_ADDRESSABLE_NS => write_host_addressable(b),
            _ => {
                let rio = (cmd.cdw10 >> 8) & 1 != 0; // LSP bit 0
                let sets = self.nvme.cs.sets.borrow();
                let mut o = 4;
                // set 0 (the Execute Program data buffer set) first, then the others by ascending RSID
                let put_set = |b: &mut [u8], o: &mut usize, rsid: u16, ranges: &[MemRange]| {
                    let need = 32 + if rio { 0 } else { 32 * ranges.len() };
                    if *o + need > cap {
                        return;
                    }
                    put_u16(b, *o, rsid);
                    put_u32(b, *o + 2, if rio { 0 } else { ranges.len() as u32 });
                    *o += 32;
                    if !rio {
                        for r in ranges {
                            b[*o..*o + 32].copy_from_slice(&r.to_bytes());
                            *o += 32;
                        }
                    }
                };
                put_set(b, &mut o, 0, &[]);
                let mut last: Option<u16> = None;
                while let Some(s) = sets.iter().filter(|s| last.is_none_or(|l| s.rsid > l)).min_by_key(|s| s.rsid) {
                    put_set(b, &mut o, s.rsid, &s.ranges);
                    last = Some(s.rsid);
                }
                put_u32(b, 0, (o / 4) as u32);
                o
            }
        })
    }
}

// ---------------------------------------------------------------------------
// Controller side: I/O commands
// ---------------------------------------------------------------------------

use crate::controller::fw::{fail, IoRes};

impl Ssd {
    /// Execute Program (CSI 04h, opcode 01h).
    pub(crate) async fn do_execute(&self, id: usize, sqe: &Sqe) -> IoRes {
        let c = &sqe.cdw;
        let pind = (c[2] & 0xFFFF) as usize;
        let rsid = (c[2] >> 16) as u16;
        let numr = c[3] as usize;
        let dlen = c[4] as usize;
        let p1 = u64::from(c[10]) | (u64::from(c[11]) << 32);
        let p2 = u64::from(c[12]) | (u64::from(c[13]) << 32);

        if (rsid != 0 && numr != 0) || dlen > SLM_MAX_XFER || (dlen as u64) < (MRD_LEN * numr) as u64 {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        if numr > CP_MAX_RANGES {
            return fail(NvmeStatus::MAX_MEMORY_RANGES_EXCEEDED);
        }
        if let Err(s) = self.dma_in(id, sqe, dlen).await {
                return (s, 0, 0);
        }
        // The data sits in the worker's staging buffer of controller DRAM: it is read in place under this borrow (nothing is copied).  From here to the
        // end of the run there is no await, and nothing below (programs run on the SLM cell and on slices) touches `Ssd::mem`, so the borrow is safe.
        let dram = self.mem.borrow();
        let buf = &dram.dev[self.buf_off(id)..self.buf_off(id) + dlen];

        // ---- from here to the end of the run there is no await: nothing can change under us
        let ranges: SmallVec<MemRange, CP_MAX_RANGES> = if rsid != 0 {
            match self.nvme.cs.sets.borrow().iter().find(|s| s.rsid == rsid) {
                Some(s) => s.ranges,
                None => return fail(NvmeStatus::INVALID_MEMORY_RANGE_SET_ID),
            }
        } else {
            let r = parse_range_descs(buf, numr);
            if let Err(s) = check_ranges(&r) {
                return fail(s);
            }
            r
        };
        {
            let progs = self.nvme.cs.programs.borrow();
            if pind >= CP_MAX_PROGRAMS {
                return fail(NvmeStatus::INVALID_PROGRAM_INDEX);
            }
            let p = &progs[pind];
            if p.peocc == PEOCC_EMPTY {
                return fail(NvmeStatus::NO_PROGRAM);
            }
            if !p.active {
                return fail(NvmeStatus::PROGRAM_NOT_ACTIVATED);
            }
        }
        let pdata = &buf[MRD_LEN * numr..];

        self.nvme.cs.programs.borrow_mut()[pind].running += 1;
        if rsid != 0 {
            if let Some(s) = self.nvme.cs.sets.borrow_mut().iter_mut().find(|s| s.rsid == rsid) {
                s.running += 1;
            }
        }

        // the value, or the fault (`None`: no program loaded); and the steps run
        let (outcome, steps): (Result<u64, Option<super::runtime::RunFault>>, u64) = {
            let progs = self.nvme.cs.programs.borrow();
            let mut slm = self.nvme.cs.slm.borrow_mut();
            let mut mem = RangeMem::new(slm.as_mut_slice(), &ranges);
            if pind < CP_DEVICE_PROGRAMS {
                let (v, steps) = run_builtin(pind, &mut mem, p1);
                (Ok(v), steps)
            } else {
                let ctx = super::runtime::ExecCtx { pdata, p1, p2, time_ns: now_ns(), max_steps: CP_MAX_STEPS };
                match super::runtime::run(&progs[pind].prog, &mut mem, &ctx) {
                    Some(o) => {
                        *self.nvme.cs.trace.borrow_mut() = o.trace;
                        (o.value.map_err(Some), o.steps)
                    }
                    None => (Err(None), 0), // (an active downloadable program is always loaded)
                }
            }
        };
        drop(dram); // the program data is no longer needed
        if let Err(fault) = outcome {
            debug!("Execute Program {}: {}", pind, fault.map_or("no program loaded", super::runtime::RunFault::as_str));
        }
        self.nvme.cs.count(|s| {
            s.executes += 1;
            s.faults += u64::from(outcome.is_err());
            s.runaways += u64::from(outcome == Err(Some(super::runtime::RunFault::StepLimit)));
            s.steps += steps;
        });
        // The program has run; the worker is not held: the completion joins the engine's queue (`cs_task`).
        let (status, value) = match outcome {
            Ok(v) => (Status::Success, v),
            // a faulting program (bad access, endless loop) fails the command
            Err(_) => (Status::Other(NvmeStatus::INTERNAL_ERROR), 0),
        };
        let (class, weights) = self.cs_class(sqe.qid);
        self.nvme.cs.parked.borrow_mut().push(Parked { sqe: *sqe, aborted: false, status, value, pind, rsid, cix: self.cix, class, weights });
        self.cs_reschedule(); // the arbitration may put it ahead of what is queued
        (Status::Success, PARKED, 0)
    }

    /// Posts the completions of this controller's Execute commands: an aborted one at once, the others from the head of the engine's
    /// queue unless the engine is held.
    pub async fn cs_task(&self) -> core::convert::Infallible {
        loop {
            let next = {
                let cs = &self.nvme.cs;
                let mut p = cs.parked.borrow_mut();
                let i = p.iter().position(|e| e.cix == self.cix && e.aborted).or_else(|| (!cs.hold.get() && p.first().is_some_and(|e| e.cix == self.cix)).then_some(0));
                i.map(|i| p.remove(i))
            };
            let Some(e) = next else {
                self.nvme.cs.park_sig[self.cix].wait().await;
                continue;
            };
            if !e.aborted {
                self.nvme.cs.last_q.set((e.cix, e.sqe.qid)); // round robin goes on after this queue
            }
            {
                let mut progs = self.nvme.cs.programs.borrow_mut();
                progs[e.pind].running = progs[e.pind].running.saturating_sub(1);
            }
            if e.rsid != 0 {
                if let Some(s) = self.nvme.cs.sets.borrow_mut().iter_mut().find(|s| s.rsid == e.rsid) {
                    s.running = s.running.saturating_sub(1);
                }
            }
            for s in &self.nvme.cs.park_sig {
                s.signal(()); // the head moved: it may be another controller's
            }
            self.complete_r(&e.sqe, e.status, now_ns(), e.value).await;
        }
    }

    /// Abort of an Execute still in the engine's queue.  Its effects on the memory stay (the program ran when it was dispatched); the
    /// command completes with Command Abort Requested now.  False: no such command (or it is already done).
    pub(crate) fn cs_abort(&self, sqid: u16, cid: u16) -> bool {
        let mut p = self.nvme.cs.parked.borrow_mut();
        let Some(e) = p.iter_mut().find(|e| e.cix == self.cix && e.sqe.qid == sqid && e.sqe.cid == cid && !e.aborted) else { return false };
        e.aborted = true;
        e.status = Status::Other(NvmeStatus::ABORT_REQUESTED);
        e.value = 0;
        drop(p);
        self.nvme.cs.park_sig[self.cix].signal(());
        true
    }

    /// Hold the compute engine (`true`): Execute commands still run when dispatched, but their completions stay queued until it is released.
    /// For tests and the shell: stack commands, look at the order ([`Ssd::cs_queue`]), abort one.
    pub fn cs_hold_engine(&self, hold: bool) {
        self.nvme.cs.hold.set(hold);
        for s in &self.nvme.cs.park_sig {
            s.signal(());
        }
    }

    /// The engine's queue, in the order the completions will be posted: (controller slot, submission queue, command id).
    pub fn cs_queue(&self) -> Vec<(usize, u16, u16)> {
        self.nvme.cs.parked.borrow().iter().filter(|e| !e.aborted).map(|e| (e.cix, e.sqe.qid, e.sqe.cid)).collect()
    }

    /// Arbitration class and weights of submission queue `qid` of this controller: (0, _) in round robin mode and for urgent queues.
    fn cs_class(&self, qid: u16) -> (u8, [u32; 3]) {
        // `#[cfg]`, not `cfg!`: `cc_value` exists only with `arb`, and `cfg!` would still compile the call
        #[cfg(not(feature = "arb"))]
        {
            let _ = qid;
            (0, [1; 3])
        }
        #[cfg(feature = "arb")]
        {
            if (self.regs.cc_value() >> 11) & 7 != 1 {
                return (0, [1; 3]);
            }
            let arb = self.nvme.features.borrow().arbitration;
            let w = |sh: u32| ((arb >> sh) & 0xFF) + 1;
            (self.nvme.sqs.borrow()[qid as usize].prio.min(3), [w(24), w(16), w(8)])
        }
    }

    /// Put the queued completions in the order the arbitration of the queues they came through gives.
    ///
    /// Order: urgent queues first; then, in weighted round robin, `HPW+1` programs of the high class, `MPW+1` of the medium and `LPW+1` of the low
    /// per round (an empty class gives up its turn); within a class (and in plain round robin, where there is one class) the queues take turns, one
    /// program each, going on after the queue whose program was posted last.  A queue's own programs stay in order.
    pub(crate) fn cs_reschedule(&self) {
        let cs = &self.nvme.cs;
        let mut p = cs.parked.borrow_mut();
        let [mut left, mut order] = core::mem::take(&mut *cs.scratch.borrow_mut());
        left.clear();
        left.extend(0..p.len());
        order.clear();
        let (mut cls, mut credit) = (1usize, 0u32);
        let mut last = cs.last_q.get();
        while !left.is_empty() {
            // urgent (and, in round robin mode, everything) is class 0; otherwise weighted round robin over the classes 1..=3
            let class: u8 = if left.iter().any(|&i| p[i].class == 0) {
                0
            } else {
                loop {
                    if credit == 0 {
                        credit = left.iter().map(|&i| p[i].weights[cls - 1]).next().unwrap_or(1);
                    }
                    if left.iter().any(|&i| p[i].class as usize == cls) {
                        credit -= 1;
                        let chosen = cls as u8;
                        if credit == 0 {
                            cls = cls % 3 + 1;
                        }
                        break chosen;
                    }
                    credit = 0;
                    cls = cls % 3 + 1;
                }
            };
            // round robin among the queues of the class: the first queue after `last` (in controller, queue order) that has a program waiting
            let key = |i: usize| (p[i].cix, p[i].sqe.qid);
            let pick = left
                .iter()
                .copied()
                .filter(|&i| p[i].class == class)
                .min_by_key(|&i| {
                    let k = key(i);
                    // queues after `last` come first, then the ones up to and including it; ties (the same queue) keep arrival order
                    (k <= last, k, i)
                })
                .expect("the class was chosen because one of its programs is waiting");
            left.retain(|&i| i != pick);
            last = key(pick);
            order.push(pick);
        }
        // permute the queue into that order in place (entry k becomes the old entry order[k]), one cycle at a time, marking the placed
        // positions with usize::MAX: no allocation per Execute
        for start in 0..order.len() {
            let mut j = start;
            while order[j] != usize::MAX {
                let src = order[j];
                order[j] = usize::MAX;
                if src == start {
                    break; // the entry that started the cycle has travelled to j
                }
                p.swap(j, src);
                j = src;
            }
        }
        drop(p);
        *cs.scratch.borrow_mut() = [left, order];
        for s in &cs.park_sig {
            s.signal(()); // the order changed: every controller's cs_task looks again
        }
    }

    /// Subsystem Local Memory commands (CSI 03h).
    pub(crate) async fn do_slm(&self, id: usize, sqe: &Sqe) -> IoRes {
        let c = &sqe.cdw;
        let sb = u64::from(c[10]) | (u64::from(c[11]) << 32);
        let len = c[12] as usize;
        let in_range = |sb: u64, len: usize| len != 0 && len.is_multiple_of(4) && sb.is_multiple_of(4) && sb + len as u64 <= SLM_SIZE as u64;
        if matches!(sqe.op, Op::MemRead | Op::MemWrite | Op::MemFill) && len > SLM_MAX_XFER {
            return fail(NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED); // as a Memory Copy that is too long
        }
        match sqe.op {
            Op::MemRead => {
                if !in_range(sb, len) {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                {
                    let slm = self.nvme.cs.slm.borrow();
                    let mut mem = self.mem.borrow_mut();
                    let o = self.buf_off(id);
                    mem.dev[o..o + len].copy_from_slice(&slm[sb as usize..sb as usize + len]);
                }
                self.nvme.cs.count(|s| {
                    s.slm_reads += 1;
                    s.slm_bytes += len as u64;
                });
                if let Err(s) = self.dma_out(id, sqe, len).await {
                        return (s, 0, 0);
                }
                (Status::Success, 0, 0)
            }
            Op::MemWrite => {
                if !in_range(sb, len) {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                if let Err(s) = self.dma_in(id, sqe, len).await {
                        return (s, 0, 0);
                }
                // staging buffer -> memory directly (two different cells)
                let m = self.mem.borrow();
                self.nvme.cs.slm.borrow_mut()[sb as usize..sb as usize + len].copy_from_slice(&m.dev[self.buf_off(id)..self.buf_off(id) + len]);
                drop(m);
                self.nvme.cs.count(|s| {
                    s.slm_writes += 1;
                    s.slm_bytes += len as u64;
                });
                (Status::Success, now_ns(), 0)
            }
            Op::MemFill => {
                if !in_range(sb, len) {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                // CDW13: a 32-bit pattern repeated through the range (0 = zeroes, the default of a command that leaves it clear)
                let pat = c[13].to_le_bytes();
                for (i, b) in self.nvme.cs.slm.borrow_mut()[sb as usize..sb as usize + len].iter_mut().enumerate() {
                    *b = pat[i % 4];
                }
                self.nvme.cs.count(|s| {
                    s.slm_fills += 1;
                    s.slm_bytes += len as u64;
                });
                (Status::Success, now_ns(), 0)
            }
            _ => self.do_slm_copy(id, sqe).await,
        }
    }

    /// Memory Copy: gather source ranges (byte-addressed descriptor format 4h)
    /// to consecutive destination bytes.
    async fn do_slm_copy(&self, id: usize, sqe: &Sqe) -> IoRes {
        let c = &sqe.cdw;
        let total = u64::from(c[2]) | (u64::from(c[3]) << 32);
        let dst = u64::from(c[10]) | (u64::from(c[11]) << 32);
        let nr = (c[12] & 0xFF) as usize + 1;
        let desfmt = (c[12] >> 8) & 0xF;
        if SLM_COPY_FORMATS & (1 << desfmt) == 0 || desfmt != 4 || total == 0 || total % 4 != 0 || dst % 4 != 0 {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        if total > SLM_MAX_XFER as u64 || nr > SLM_MAX_COPY_RANGES {
            return fail(NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED);
        }
        if let Err(s) = self.dma_in(id, sqe, nr * 32).await {
                return (s, 0, 0);
        }
        let mut src: SmallVec<(u64, usize), SLM_MAX_COPY_RANGES> = SmallVec::new(); // (start, len)
        let mut sum = 0u64;
        let m = self.mem.borrow();
        let d = &m.dev[self.buf_off(id)..self.buf_off(id) + nr * 32];
        for i in 0..nr {
            let e = &d[i * 32..];
            let (snsid, saddr, nbyte) = (get_u32(e, 0), get_u64(e, 8), get_u32(e, 16));
            if snsid != NSID_SLM {
                return fail(NvmeStatus::INCOMPATIBLE_NS_OR_FORMAT);
            }
            if nbyte == 0 || nbyte % 4 != 0 || saddr % 4 != 0 || saddr + u64::from(nbyte) > SLM_SIZE as u64 {
                return fail(NvmeStatus::INVALID_FIELD);
            }
            sum += u64::from(nbyte);
            src.push((saddr, nbyte as usize));
        }
        drop(m);
        if sum != total || dst + total > SLM_SIZE as u64 {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        for &(s, n) in &src {
            if dst < s + n as u64 && s < dst + total {
                return fail(NvmeStatus::OVERLAPPING_IO_RANGE);
            }
        }
        {
            let mut slm = self.nvme.cs.slm.borrow_mut();
            // the destination overlaps no source (checked above), so the ranges can be copied one after the other
            let mut at = dst as usize;
            for &(s, n) in &src {
                slm.copy_within(s as usize..s as usize + n, at);
                at += n;
            }
        }
        self.nvme.cs.count(|s| {
            s.slm_copies += 1;
            s.slm_bytes += total;
        });
        (Status::Success, now_ns(), 0)
    }
}

// ---------------------------------------------------------------------------
// Host side API
// ---------------------------------------------------------------------------

/// Memory ranges for Execute Program.
#[derive(Clone, Copy, Debug)]
pub enum RangeSel<'a> {
    /// A Memory Range Set created earlier (RSID).
    Set(u16),
    /// `(starting byte, length)` ranges of the SLM namespace, listed in the command.
    Ranges(&'a [(u64, u32)]),
    /// Raw descriptors (for testing invalid ones).
    Descs(&'a [MemRange]),
}

impl Ssd {
    fn cs_host_buf(&self) -> u64 {
        match self.nvme.cs.host_buf.get() {
            Some(a) => a,
            None => {
                let a = self.host_alloc(SLM_MAX_XFER + 4096);
                self.nvme.cs.host_buf.set(Some(a));
                a
            }
        }
    }

    /// Build the Execute Program data buffer: range list followed by program data.
    /// Returns `(rsid, numr, buffer)`.
    #[must_use]
    pub fn build_exec_buffer(sel: RangeSel<'_>, data: &[u8]) -> (u16, u32, Vec<u8>) {
        let (rsid, descs): (u16, Vec<MemRange>) = match sel {
            RangeSel::Set(id) => (id, Vec::new()),
            RangeSel::Ranges(r) => (0, r.iter().map(|&(sb, len)| MemRange::slm(sb, len)).collect()),
            RangeSel::Descs(d) => (0, d.to_vec()),
        };
        let mut buf = Vec::new();
        for d in &descs {
            buf.extend_from_slice(&d.to_bytes());
        }
        buf.extend_from_slice(data);
        (rsid, descs.len() as u32, buf)
    }

    /// Execute program `pind` over `sel`, with `data` as program data; returns the
    /// 64-bit program return value.  Uses a shared scratch buffer: one call at a time
    /// (concurrent callers use `build_exec_buffer` + `execute_cmd`).
    pub async fn cp_execute(
        &self,
        pind: u16,
        sel: RangeSel<'_>,
        data: &[u8],
        cparam1: u64,
        cparam2: u64,
    ) -> Result<u64, NvmeStatus> {
        let (rsid, numr, buf) = Self::build_exec_buffer(sel, data);
        if buf.len() > SLM_MAX_XFER {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let host = self.cs_host_buf();
        self.host_copy_in(host, &buf);
        let cdw = exec_cdw(pind, rsid, numr, buf.len() as u32, cparam1, cparam2);
        self.cs_result(self.execute_cmd(1, Op::Execute, NSID_COMPUTE, cdw, host).await)
    }

    fn cs_result(&self, r: Result<Cqe, HostError>) -> Result<u64, NvmeStatus> {
        match r {
            Ok(c) if c.status == Status::Success => Ok(c.result),
            Ok(c) => Err(c.status.to_nvme()),
            Err(_) => Err(NvmeStatus::INVALID_QID),
        }
    }

    #[cfg_attr(not(feature = "host"), allow(dead_code))]
    fn slm_cdw(sb: u64, len: usize) -> [u32; 16] {
        let mut c = [0u32; 16];
        c[10] = sb as u32;
        c[11] = (sb >> 32) as u32;
        c[12] = len as u32;
        c
    }

    #[cfg(feature = "host")]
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
    pub async fn slm_fill(&self, sb: u64, len: usize) -> Result<(), NvmeStatus> {
        self.slm_fill_pattern(sb, len, 0).await
    }

    /// Memory Fill with a 32-bit pattern (little endian, repeated through the range; CDW13).
    pub async fn slm_fill_pattern(&self, sb: u64, len: usize, pattern: u32) -> Result<(), NvmeStatus> {
        let mut c = Self::slm_cdw(sb, len);
        c[13] = pattern;
        let r = self.execute_cmd(1, Op::MemFill, NSID_SLM, c, 0).await;
        self.cs_result(r).map(|_| ())
    }

    /// Memory Copy: gather `(source start, bytes)` ranges to `dst`.
    pub async fn slm_copy(&self, dst: u64, srcs: &[(u64, u32)]) -> Result<(), NvmeStatus> {
        self.slm_copy_fmt(dst, srcs, 4, None).await
    }

    /// Memory Copy with an explicit descriptor format and, optionally, a forced total length.
    pub async fn slm_copy_fmt(
        &self,
        dst: u64,
        srcs: &[(u64, u32)],
        desfmt: u32,
        total_override: Option<u64>,
    ) -> Result<(), NvmeStatus> {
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

    // ---- admin ------------------------------------------------------------------------------

    /// Load a downloadable program image in `ADMIN_BUF_SIZE` pieces.
    /// `puid`: program identifier (PIT = 001b) or `None` (PIT = 000b).
    pub async fn cp_load_program(
        &self,
        pind: u16,
        ptype: u8,
        puid: Option<u64>,
        image: &[u8],
    ) -> Result<(), NvmeStatus> {
        let buf = self.admin_buf();
        let mut off = 0usize;
        while off < image.len() {
            let n = (image.len() - off).min(ADMIN_BUF_SIZE);
            self.host_copy_in(buf, &image[off..off + n]);
            let pid = puid.unwrap_or(0);
            let cmd = AdminCmd {
                opcode: OP_LOAD_PROGRAM,
                nsid: NSID_COMPUTE,
                prp1: buf,
                cdw10: u32::from(pind) | (u32::from(ptype) << 16) | (u32::from(puid.is_some()) << 25),
                cdw11: image.len() as u32,
                cdw12: pid as u32,
                cdw13: (pid >> 32) as u32,
                cdw14: n as u32,
                cdw15: off as u32,
                ..Default::default()
            };
            let c = self.admin(cmd).await;
            if !c.status.is_success() {
                return Err(c.status);
            }
            off += n;
        }
        Ok(())
    }

    #[cfg(feature = "host")]
    /// Send one raw Load Program piece (for exercising error handling).
    pub async fn cp_load_piece(&self, cdw10: u32, psize: u32, piece: &[u8], loff: u32) -> AdminCqe {
        let buf = self.admin_buf();
        self.host_copy_in(buf, piece);
        self.admin(AdminCmd {
            opcode: OP_LOAD_PROGRAM,
            nsid: NSID_COMPUTE,
            prp1: buf,
            cdw10,
            cdw11: psize,
            cdw14: piece.len() as u32,
            cdw15: loff,
            ..Default::default()
        })
        .await
    }

    #[cfg(feature = "host")]
    pub async fn cp_unload_program(&self, pind: u16) -> Result<(), NvmeStatus> {
        let cmd = AdminCmd {
            opcode: OP_LOAD_PROGRAM,
            nsid: NSID_COMPUTE,
            cdw10: u32::from(pind) | (1 << 24),
            ..Default::default()
        };
        let c = self.admin(cmd).await;
        if c.status.is_success() { Ok(()) } else { Err(c.status) }
    }

    async fn cp_activation(&self, pind: u16, sel: u32) -> Result<(), NvmeStatus> {
        let cmd = AdminCmd {
            opcode: OP_PROGRAM_ACTIVATION,
            nsid: NSID_COMPUTE,
            cdw10: u32::from(pind) | (sel << 16),
            ..Default::default()
        };
        let c = self.admin(cmd).await;
        if c.status.is_success() { Ok(()) } else { Err(c.status) }
    }

    pub async fn cp_activate(&self, pind: u16) -> Result<(), NvmeStatus> {
        self.cp_activation(pind, 1).await
    }
    /// `pind` = FFFFh deactivates every program.
    pub async fn cp_deactivate(&self, pind: u16) -> Result<(), NvmeStatus> {
        self.cp_activation(pind, 0).await
    }

    #[cfg(feature = "host")]
    /// Create a Memory Range Set from `(start, length)` ranges; returns its RSID.
    pub async fn cp_create_range_set(&self, ranges: &[(u64, u32)]) -> Result<u16, NvmeStatus> {
        let descs: Vec<MemRange> = ranges.iter().map(|&(sb, len)| MemRange::slm(sb, len)).collect();
        self.cp_create_range_set_raw(&descs).await
    }

    #[cfg(feature = "host")]
    pub async fn cp_create_range_set_raw(&self, descs: &[MemRange]) -> Result<u16, NvmeStatus> {
        let buf = self.admin_buf();
        let mut bytes = Vec::new();
        for d in descs {
            bytes.extend_from_slice(&d.to_bytes());
        }
        bytes.resize(bytes.len().max(4), 0);
        self.host_copy_in(buf, &bytes[..bytes.len().min(ADMIN_BUF_SIZE)]);
        let cmd = AdminCmd {
            opcode: OP_MEMORY_RANGE_SET_MGMT,
            nsid: NSID_COMPUTE,
            prp1: buf,
            cdw10: 0,
            cdw11: descs.len() as u32 & 0xFF,
            ..Default::default()
        };
        let c = self.admin(cmd).await;
        if c.status.is_success() { Ok((c.dw0 & 0xFFFF) as u16) } else { Err(c.status) }
    }

    #[cfg(feature = "host")]
    /// Delete a Memory Range Set (`rsid` = FFFFh: all of them).
    pub async fn cp_delete_range_set(&self, rsid: u16) -> Result<(), NvmeStatus> {
        let cmd = AdminCmd {
            opcode: OP_MEMORY_RANGE_SET_MGMT,
            nsid: NSID_COMPUTE,
            cdw10: 1 | (u32::from(rsid) << 16),
            ..Default::default()
        };
        let c = self.admin(cmd).await;
        if c.status.is_success() { Ok(()) } else { Err(c.status) }
    }

    // ---- logs ---------------------------------------------------------------------------------

    pub async fn cp_program_list(&self) -> Result<Vec<ProgramInfo>, NvmeStatus> {
        Ok(parse_program_list(&self.get_log_page(LID_PROGRAM_LIST, 64 + 64 * CP_MAX_PROGRAMS, true).await?))
    }

    /// Values the most recent eBPF execution passed to the `trace` helper.
    #[cfg(feature = "cs-ebpf")]
    pub fn cp_ebpf_trace(&self) -> Vec<u64> {
        self.nvme.cs.trace.borrow().clone()
    }

    /// Host Addressable Namespaces log (85h).
    pub async fn cp_host_addressable(&self) -> Result<Vec<HostAddressableNs>, NvmeStatus> {
        Ok(parse_host_addressable(&self.get_log_page(LID_HOST_ADDRESSABLE_NS, 96, true).await?))
    }

    pub async fn cp_program_types(&self) -> Result<Vec<(u8, u8, u32)>, NvmeStatus> {
        Ok(parse_program_types(&self.get_log_page(LID_PROGRAM_TYPES, 96, true).await?))
    }

    #[cfg(feature = "host")]
    /// Memory Range Set List; `rio` = identifiers only.
    pub async fn cp_range_set_list(&self, rio: bool) -> Result<Vec<(u16, Vec<MemRange>)>, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, 4096, 0);
        let mut cmd = AdminCmd::get_log_page(LID_MEMORY_RANGE_SETS, NSID_COMPUTE, buf, 4096, true, 0);
        cmd.cdw10 |= u32::from(rio) << 8; // LSP bit 0 = RIO
        let c = self.admin(cmd).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(parse_mrs_list(&self.host_copy_out(buf, 4096)))
    }

    #[cfg(feature = "host")]
    /// Commands Supported and Effects for command set `csi`: `(admin, io)`.
    pub async fn commands_effects_csi(
        &self,
        csi: u8,
    ) -> Result<(Vec<(u8, u32)>, Vec<(u8, u32)>), NvmeStatus> {
        let buf = self.admin_buf();
        let mut cmd = AdminCmd::get_log_page(LID_CMD_EFFECTS, NSID_ALL, buf, 4096, true, 0);
        cmd.cdw14 = u32::from(csi) << 24;
        let c = self.admin(cmd).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(parse_cmd_effects(&self.host_copy_out(buf, 4096)))
    }

    // ---- identify -------------------------------------------------------------------------------

    /// Counters of the computational command sets.
    pub fn cs_stats(&self) -> CsStats {
        self.nvme.cs.stats.get()
    }

    #[cfg(feature = "host")]
    pub async fn cp_identify_namespace(&self) -> Result<CpIdNs, NvmeStatus> {
        Ok(parse_cp_identify_namespace(&self.identify_csi(CNS_NVM_NAMESPACE, NSID_COMPUTE, CSI_COMPUTE).await?))
    }

    #[cfg(feature = "host")]
    pub async fn slm_identify_namespace(&self) -> Result<SlmIdNs, NvmeStatus> {
        Ok(parse_slm_identify_namespace(&self.identify_csi(CNS_NVM_NAMESPACE, NSID_SLM, CSI_SLM).await?))
    }

    #[cfg(feature = "host")]
    /// Specification version descriptor of command set `csi`.
    pub async fn cs_spec_version(&self, csi: u8) -> Result<u32, NvmeStatus> {
        Ok(parse_cs_identify_controller(&self.identify_csi(CNS_NVM_CONTROLLER, 0, csi).await?))
    }

    #[cfg(feature = "host")]
    /// Active NSIDs above `after` using command set `csi` (CNS 07h).
    pub async fn identify_io_ns_list(&self, csi: u8, after: u32) -> Result<Vec<u32>, NvmeStatus> {
        Ok(parse_ns_list(&self.identify_csi(CNS_IO_ACTIVE_NS_LIST, after, csi).await?))
    }
}
