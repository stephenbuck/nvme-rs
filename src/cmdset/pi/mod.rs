//! Metadata and end-to-end data protection (Protection Information, PI) for NVM namespaces.
//!
//! **LBA formats** (Identify Namespace, `NLBAF` = 2): 0 = 4096 B data, no metadata; 1 = 4096 + 8 B; 2 = 4096 + 64 B.
//! Metadata is carried in a **separate buffer** (MPTR, command dwords 4-5) or, with **extended LBAs** (MSET = 1, FLBAS bit 4), after
//! each block's data in the data buffer (`MC` = 3; see [`NsFmt::stride`]).  Format NVM (`CDW10` LBAF 3:0, MSET 4, PI 7:5, PIL 8) chooses format, PI type
//! (1, 2 or 3) and where the 8 byte PI sits in the metadata (PIL: 0 first, 1 last).  Formats with PI need metadata of at least 8 B.
//! The formats are stored in NOR (`KEY_LBAF`) and restored at boot.  Each block's metadata is stored with its NAND page (`Media::md_next_write`,
//! `Media::read_md`): moved with it by GC, lost with it; the media keeps as much per page as the largest format in use needs, and formats it
//! cannot store (`Media::md_capacity`) are not offered.
//!
//! **PI tuple** (big endian): guard (CRC-16, polynomial 8BB7h, over the data, and with PIL = 1 also over the metadata before the PI),
//! application tag, reference tag.  Type 1: reference tag = initial reference tag (CDW14) + block index, checked; Type 2: the same,
//! the command's reference tag; Type 3: no reference tag check.  An application tag of FFFFh (Type 3: with reference tag FFFFFFFFh) turns
//! the checks of that block off, which is what a never written (deallocated) block returns: all-ones metadata.
//!
//! **Commands** (CDW12 bit 29 PRACT, bits 28 / 27 / 26 PRCHK guard / application / reference, CDW14 initial reference tag,
//! CDW15 application tag (15:0) and mask (31:16)):
//! * **Write**: PRACT = 0: the host's metadata is checked (PRCHK) and stored.  PRACT = 1: with 8 B metadata the controller generates the PI
//!   (no metadata buffer); with more, it fills in the PI of the host's metadata.
//! * **Read**: the stored PI is checked (PRCHK).  PRACT = 1 with 8 B metadata: checked and stripped (nothing transferred); otherwise the metadata
//!   is transferred to MPTR.
//! * **Verify**: checks the stored PI (PRCHK) without a transfer.  **Write Zeroes**: stores zero data with a valid PI (guard 0, application tag 0, reference tag
//!   CDW14 + index).  **Write Uncorrectable**, **Dataset Management**, Format, Sanitize and namespace create / delete drop the metadata of the blocks.
//! * Errors (SCT 2): 82h End-to-end Guard Check, 83h Application Tag Check, 84h Reference Tag Check.
//! * A write with metadata format and no metadata buffer (and not PRACT with 8 B) fails with Invalid Field when PI is on; without PI the metadata is stored as zeros.
//!
//! Gaps: **Copy fails with Invalid Field on a namespace with metadata**; **Compare** ignores metadata; metadata is
//! copied to / from host memory directly (no DMA descriptors); it is not encrypted.  PI Type 2 storage tags (64-bit PI formats) are not implemented.


use crate::config::*;
use crate::fw::scratch_off;
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::*;

pub const LBAF_COUNT: usize = 6;
/// Metadata size of each LBA format.  The media offers the formats in this order while it can store their metadata (`lbaf_count`),
/// so the 16 byte formats of the wider guards come after the first three.
pub const LBAF_MS: [usize; LBAF_COUNT] = [0, 8, 64, 16, 16, 64];
/// Protection information format of each LBA format (the PIF of its Extended LBA Format entry); format 0 has no metadata.
pub const LBAF_PIF: [Pif; LBAF_COUNT] = [Pif::G16, Pif::G16, Pif::G16, Pif::G64, Pif::G32, Pif::G64];
/// Size of the 16b Guard PI tuple (formats 1 and 2); `Pif::size` for every format.
pub const PI_SIZE: usize = 8;

/// Protection information format (NVM Command Set 5.3.1): the guard width, and with it the tuple's layout.
///
/// | | guard | application tag | storage and reference space | tuple |
/// |---|---|---|---|---|
/// | 16b | CRC-16 T10-DIF, 2 B | 2 B | 4 B (32 bits) | 8 B |
/// | 32b | CRC-32C, 4 B | 2 B | 10 B (80 bits) | 16 B |
/// | 64b | CRC-64/NVME, 8 B | 2 B | 6 B (48 bits) | 16 B |
///
/// The storage and reference space holds a storage tag in its top STS bits and the reference tag below.  This drive's STS is 0 for the
/// 16b and 64b formats (no storage tag) and 16 for the 32b one (the least the specification allows): a 64 bit reference tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pif {
    G16,
    G32,
    G64,
}

impl Pif {
    /// Bytes of the PI tuple.
    #[must_use]
    pub const fn size(self) -> usize {
        match self {
            Pif::G16 => 8,
            Pif::G32 | Pif::G64 => 16,
        }
    }
    const fn guard_len(self) -> usize {
        match self {
            Pif::G16 => 2,
            Pif::G32 => 4,
            Pif::G64 => 8,
        }
    }
    /// Bits of the storage and reference space.
    const fn space_bits(self) -> u32 {
        match self {
            Pif::G16 => 32,
            Pif::G32 => 80,
            Pif::G64 => 48,
        }
    }
    /// Storage Tag Size of this drive's formats with this PI format (ELBAF STS).
    #[must_use]
    pub const fn sts(self) -> u32 {
        match self {
            Pif::G32 => 16,
            Pif::G16 | Pif::G64 => 0,
        }
    }
    /// Bits of the reference tag (the space below the storage tag).
    #[must_use]
    pub const fn ref_bits(self) -> u32 {
        self.space_bits() - self.sts()
    }
    /// The ELBAF PIF code.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Pif::G16 => 0,
            Pif::G32 => 1,
            Pif::G64 => 2,
        }
    }
}

const fn mask(bits: u32) -> u128 {
    if bits >= 128 {
        u128::MAX
    } else {
        (1u128 << bits) - 1
    }
}
/// Largest metadata size of any LBA format (a stack buffer for one block's metadata).
pub const MD_MAX: usize = 64;
const _: () = assert!(MD_MAX * MAX_XFER_BLOCKS <= PAGE_SIZE, "one command's metadata must fit a scratch page");

pub const PRACT: u32 = 1 << 29;
pub const PRCHK_GUARD: u32 = 1 << 28;
pub const PRCHK_APP: u32 = 1 << 27;
pub const PRCHK_REF: u32 = 1 << 26;
/// CDW12 bit 24 of Read, Write, Compare and Verify: check the storage tag (STC); of Copy: check it on the write side (STCW).
pub const STC: u32 = 1 << 24;
/// Copy CDW12 bit 25: check the storage tag on the read side (STCR).
pub const STCR: u32 = 1 << 25;
/// Copy CDW12 bit 15: PRACT of PRINFOR (bits 15:12), the read side's PRACT.
pub const PRACT_R: u32 = 1 << 15;

/// Format of one namespace.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct NsFmt {
    pub lbaf: u8,
    /// PI type, 0 = none.
    pub pit: u8,
    /// PI in the last 8 bytes of the metadata (PIL = 1).
    pub pil_last: bool,
    /// Extended LBAs (MSET = 1): each block's metadata follows its data in the data buffer, instead of going to MPTR.
    pub ext: bool,
}

impl NsFmt {
    /// The NOR record of one namespace's format (`KEY_LBAF`): LBAF (3:0), MSET (4), PIL (5); PI type.
    #[must_use]
    pub fn to_bytes(self) -> [u8; 2] {
        [self.lbaf & 0xF | u8::from(self.ext) << 4 | u8::from(self.pil_last) << 5, self.pit]
    }
    /// The format a NOR record holds, if it is one this build offers.
    #[must_use]
    pub fn from_bytes(b: [u8; 2]) -> Option<Self> {
        let f = NsFmt { lbaf: b[0] & 0xF, ext: b[0] & 0x10 != 0, pil_last: b[0] & 0x20 != 0, pit: b[1] };
        let ok = usize::from(f.lbaf) < LBAF_COUNT && f.pit <= 3 && (f.pit == 0 || f.ms() >= f.pi_size());
        ok.then_some(f)
    }

    #[must_use]
    pub fn ms(&self) -> usize {
        LBAF_MS[self.lbaf as usize % LBAF_COUNT]
    }
    /// The PI format of the LBA format.
    #[must_use]
    pub fn pif(&self) -> Pif {
        LBAF_PIF[self.lbaf as usize % LBAF_COUNT]
    }
    /// Bytes of the PI tuple.
    #[must_use]
    pub fn pi_size(&self) -> usize {
        self.pif().size()
    }
    #[must_use]
    pub fn pi_on(&self) -> bool {
        self.pit != 0 && self.ms() >= self.pi_size()
    }
    /// Metadata bytes that follow each block's data in the data buffer of a command with `cdw12`: none with a separate metadata
    /// buffer, and none when the controller makes or strips the whole of it (PRACT with metadata that is only the PI).
    #[must_use]
    pub fn xfer_ms(&self, cdw12: u32) -> usize {
        if !self.ext || cdw12 & PRACT != 0 && self.pi_on() && self.ms() == self.pi_size() {
            0
        } else {
            self.ms()
        }
    }
    /// Bytes of the data buffer per block: the data, and with extended LBAs the metadata after it.
    #[must_use]
    pub fn stride(&self, cdw12: u32) -> usize {
        PAGE_SIZE + self.xfer_ms(cdw12)
    }
    fn pi_off(&self) -> usize {
        if self.pil_last {
            self.ms() - self.pi_size()
        } else {
            0
        }
    }
}

/// The subsystem's LBA format state.  The metadata itself is on the media, with each block's page (`Media::md_next_write` /
/// `read_md`): written in the same program as the data, moved by garbage collection with it, gone when the block is deallocated.
#[derive(Debug)]
pub struct MdState {
    /// Format per namespace slot (NSID 1, then the dynamic ones).
    pub(crate) fmt: core::cell::RefCell<[NsFmt; crate::ns::NS_SLOTS]>,
    /// The most metadata bytes the media stores per block (0: no format with metadata is offered).
    pub(crate) md_cap: core::cell::Cell<usize>,
    /// Where the commands in flight that failed a PI check failed, until their completion logs it ([`Ssd::pi_err_take`]).
    err_at: core::cell::RefCell<[Option<ErrAt>; ERR_AT_SLOTS]>,
}

/// The block a command's protection information check failed on: its namespace (a Copy's source may be another) and LBA in it.
#[derive(Clone, Copy, Debug)]
struct ErrAt {
    qid: u16,
    cid: u16,
    nsid: u32,
    lba: u64,
}

/// One per command a worker can run: each records at most one failure before it completes.
const ERR_AT_SLOTS: usize = SSD_NUM_CTX;

fn ns_slot(nsid: u32) -> Option<usize> {
    crate::ns::ns_slot(nsid)
}

impl MdState {
    #[must_use]
    pub fn new() -> Self {
        MdState {
            fmt: core::cell::RefCell::new([NsFmt::default(); crate::ns::NS_SLOTS]),
            md_cap: core::cell::Cell::new(0),
            err_at: core::cell::RefCell::new([None; ERR_AT_SLOTS]),
        }
    }
}

impl Default for MdState {
    fn default() -> Self {
        Self::new()
    }
}

// ---- guards: CRC-16 T10-DIF, CRC-32C, CRC-64/NVME ---------------------------------------------------------

static T10_DIF: ::crc::Crc<u16> = ::crc::Crc::<u16>::new(&::crc::CRC_16_T10_DIF);
/// CRC-32C (Castagnoli, polynomial 1EDC6F41h), the 32b guard.
static CRC32C: ::crc::Crc<u32> = ::crc::Crc::<u32>::new(&::crc::CRC_32_ISCSI);
/// CRC-64/NVME (polynomial AD93D23594C93659h, reflected, initial and final value all ones), the 64b guard.
static CRC64_NVME: ::crc::Crc<u64> = ::crc::Crc::<u64>::new(&::crc::CRC_64_NVME);

/// Continue a CRC-16 (polynomial 8BB7h, initial value 0, no reflection, no final xor).
#[must_use]
pub fn crc16_update(crc: u16, data: &[u8]) -> u16 {
    let mut d = T10_DIF.digest_with_initial(crc);
    d.update(data);
    d.finalize()
}

/// The guard of format `pif` over `parts`, one after the other (the low bits of the result: 16, 32 or 64 of them).
#[must_use]
pub fn guard_over(pif: Pif, parts: &[&[u8]]) -> u64 {
    match pif {
        Pif::G16 => {
            let mut d = T10_DIF.digest();
            parts.iter().for_each(|p| d.update(p));
            u64::from(d.finalize())
        }
        Pif::G32 => {
            let mut d = CRC32C.digest();
            parts.iter().for_each(|p| d.update(p));
            u64::from(d.finalize())
        }
        Pif::G64 => {
            let mut d = CRC64_NVME.digest();
            parts.iter().for_each(|p| d.update(p));
            d.finalize()
        }
    }
}

/// The guard of a block: over the data (and, with the PI last, the metadata before the PI).
#[must_use]
pub fn guard_of(data: &[u8], md: &[u8], fmt: NsFmt) -> u64 {
    let before: &[u8] = if fmt.pil_last { &md[..md.len() - fmt.pi_size()] } else { &[] };
    guard_over(fmt.pif(), &[data, before])
}

/// One PI tuple.  `st` is the storage tag (0 without one), `rf` the reference tag, each in its width for the format.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pi {
    pub guard: u64,
    pub app: u16,
    pub st: u64,
    pub rf: u64,
}

fn get_be(b: &[u8]) -> u128 {
    b.iter().fold(0u128, |a, &x| a << 8 | u128::from(x))
}

fn put_be(b: &mut [u8], mut v: u128) {
    for x in b.iter_mut().rev() {
        *x = v as u8;
        v >>= 8;
    }
}

/// Split a storage and reference space value of format `pif` into (storage tag, reference tag).
#[must_use]
pub fn split_space(pif: Pif, space: u128) -> (u64, u64) {
    let space = space & mask(pif.space_bits());
    ((space >> pif.ref_bits()) as u64, (space & mask(pif.ref_bits())) as u64)
}

fn join_space(pif: Pif, st: u64, rf: u64) -> u128 {
    (u128::from(st) & mask(pif.sts())) << pif.ref_bits() | u128::from(rf) & mask(pif.ref_bits())
}

/// Write the PI tuple of a block into its metadata (big endian, as the specification draws it).
pub fn set_pi(md: &mut [u8], fmt: NsFmt, pi: Pi) {
    let (pif, o) = (fmt.pif(), fmt.pi_off());
    let t = &mut md[o..o + pif.size()];
    let g = pif.guard_len();
    put_be(&mut t[..g], u128::from(pi.guard));
    t[g..g + 2].copy_from_slice(&pi.app.to_be_bytes());
    put_be(&mut t[g + 2..], join_space(pif, pi.st, pi.rf));
}

/// The PI tuple in a block's metadata.
#[must_use]
pub fn get_pi(md: &[u8], fmt: NsFmt) -> Pi {
    let (pif, o) = (fmt.pif(), fmt.pi_off());
    let t = &md[o..o + pif.size()];
    let g = pif.guard_len();
    let (st, rf) = split_space(pif, get_be(&t[g + 2..]));
    Pi { guard: get_be(&t[..g]) as u64, app: u16::from_be_bytes([t[g], t[g + 1]]), st, rf }
}

/// What a command expects of (or writes into) the PI of its blocks: the tags of its first block, the application tag mask, and
/// whether the storage tag is checked.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PiExpect {
    pub st: u64,
    /// Reference tag of the first block; block `i` has `rf + i` (in the tag's width).
    pub rf: u64,
    pub app: u16,
    pub app_mask: u16,
    /// Check the storage tag (STC, or a Copy's STCR / STCW).
    pub stc: bool,
}

impl PiExpect {
    /// From a command's storage and reference space (`space`, as the command carries it) and CDW15 (tag, mask).
    #[must_use]
    pub fn new(fmt: NsFmt, space: u128, cdw15: u32, stc: bool) -> Self {
        let (st, rf) = split_space(fmt.pif(), space);
        PiExpect { st, rf, app: cdw15 as u16, app_mask: (cdw15 >> 16) as u16, stc }
    }
    /// The reference tag of block `i`.
    #[must_use]
    pub fn rf_at(&self, fmt: NsFmt, i: u64) -> u64 {
        (u128::from(self.rf.wrapping_add(i)) & mask(fmt.pif().ref_bits())) as u64
    }
    /// The PI the controller makes for block `i` (PRACT), with guard `guard`.
    #[must_use]
    pub fn make(&self, fmt: NsFmt, i: u64, guard: u64) -> Pi {
        Pi { guard, app: self.app, st: self.st, rf: self.rf_at(fmt, i) }
    }
}

/// The storage and reference space of a Read, Write, Compare, Verify or Write Zeroes (5.3.1.4.1): bits 79:64 in CDW2 15:00, 63:32 in
/// CDW3, 31:00 in CDW14; the 16b format uses CDW14 only and the 64b one CDW3 15:00 and CDW14.
#[must_use]
pub fn cmd_space(pif: Pif, cdw2: u32, cdw3: u32, cdw14: u32) -> u128 {
    let space = u128::from(cdw2 & 0xFFFF) << 64 | u128::from(cdw3) << 32 | u128::from(cdw14);
    space & mask(pif.space_bits())
}

/// The tags a Read, Write, Compare, Verify or Write Zeroes carries for format `fmt`.
#[must_use]
pub fn expect_of(sqe: &Sqe, fmt: NsFmt) -> PiExpect {
    PiExpect::new(fmt, cmd_space(fmt.pif(), sqe.cdw[2], sqe.cdw[3], sqe.cdw[14]), sqe.cdw[15], sqe.cdw[12] & STC != 0)
}

/// Check block `i` of a command against what it expects: `prinfo` holds PRCHK in CDW12's bits (28: guard, 27: application tag,
/// 26: reference tag).
pub fn check_block(data: &[u8], md: &[u8], fmt: NsFmt, prinfo: u32, e: &PiExpect, i: u64) -> Result<(), NvmeStatus> {
    let pi = get_pi(md, fmt);
    let pif = fmt.pif();
    // application tag FFFFh (Type 3: and the reference tag all ones): the block carries no valid PI
    if pi.app == 0xFFFF && (fmt.pit != 3 || u128::from(pi.rf) == mask(pif.ref_bits())) {
        return Ok(());
    }
    if prinfo & PRCHK_GUARD != 0 && pi.guard != guard_of(data, md, fmt) {
        return Err(NvmeStatus::E2E_GUARD_ERROR);
    }
    if prinfo & PRCHK_APP != 0 && pi.app & e.app_mask != e.app & e.app_mask {
        return Err(NvmeStatus::E2E_APP_TAG_ERROR);
    }
    // the storage tag, where the format has one (LBSTM is all ones: every bit of it is compared)
    if e.stc && pif.sts() > 0 && pi.st != e.st {
        return Err(NvmeStatus::E2E_STORAGE_TAG_ERROR);
    }
    if prinfo & PRCHK_REF != 0 && fmt.pit != 3 && pi.rf != e.rf_at(fmt, i) {
        return Err(NvmeStatus::E2E_REF_TAG_ERROR);
    }
    Ok(())
}

/// Whether `s` is one of the end-to-end protection check errors (counted with the media and data integrity errors in SMART).
#[must_use]
pub fn is_e2e_error(s: NvmeStatus) -> bool {
    [NvmeStatus::E2E_GUARD_ERROR, NvmeStatus::E2E_APP_TAG_ERROR, NvmeStatus::E2E_REF_TAG_ERROR, NvmeStatus::E2E_STORAGE_TAG_ERROR].contains(&s)
}

/// 4 KiB of zeros: the data of a Write Zeroes block, for its guard.
pub(crate) static ZERO_PAGE: [u8; PAGE_SIZE] = [0; PAGE_SIZE];

// ---- the controller side ---------------------------------------------------------------------------------

#[cfg(feature = "shell")]
/// What the shell's `lba` shows of a block's metadata ([`Ssd::md_peek`]).
#[derive(Debug)]
pub(crate) struct MdPeek {
    pub fmt: NsFmt,
    /// `fmt.ms()` bytes: what the media stored, or blank.
    pub md: [u8; MD_MAX],
    /// The media had metadata for the block (not blank because deallocated, never written, or stored without).
    pub stored: bool,
    /// With PI on and the data readable: the guard of the data (to compare with the stored one).
    pub guard: Option<u64>,
}

/// The metadata of a block that has none stored (deallocated, never written): all ones with PI on (its checks are off), zeros otherwise.
pub fn md_blank(fmt: NsFmt, out: &mut [u8]) {
    out.fill(if fmt.pi_on() { 0xFF } else { 0 });
}

/// The metadata the media returned for a block (`n` bytes of `got`) as `fmt.ms()` bytes in `out`: blank if there was none.
pub fn md_from_media(fmt: NsFmt, got: &[u8], n: usize, out: &mut [u8]) {
    let ms = fmt.ms();
    if n == 0 {
        md_blank(fmt, &mut out[..ms]);
    } else {
        let k = n.min(ms);
        out[..k].copy_from_slice(&got[..k]);
        out[k..ms].fill(0);
    }
}

/// Where the host's metadata of a command that sends it (Write, Compare) is: host memory (MPTR, offset into it), or the scratch page
/// (extended LBAs: DMA'd with the data).
#[derive(Clone, Copy)]
pub(crate) enum MdSrc {
    Host(usize),
    Scratch,
}

fn mptr_of(sqe: &Sqe) -> u64 {
    u64::from(sqe.cdw[4]) | u64::from(sqe.cdw[5]) << 32
}

impl Ssd {
    /// Format of namespace `nsid` (format 0 unless a Format NVM changed it).
    pub(crate) fn ns_fmt(&self, nsid: u32) -> NsFmt {
        ns_slot(nsid).map(|i| self.fw.mdst.fmt.borrow()[i]).unwrap_or_default()
    }

    /// Whether `addr..addr + len` lies inside host memory.
    fn md_host_ok(addr: u64, len: usize) -> bool {
        addr >= HOST_MEM_BASE && addr + len as u64 <= HOST_MEM_BASE + HOST_MEM_SIZE as u64
    }

    /// Where the metadata of a command that sends `n` blocks of `fmt` comes from: `None` when there is none to take (the controller
    /// makes all of it with `generate`, or no MPTR on a namespace without PI).  Invalid Field without the MPTR PI needs; a DMA error
    /// for one outside host memory.
    pub(crate) fn host_md_src(sqe: &Sqe, fmt: NsFmt, n: usize, generate: bool) -> Result<Option<MdSrc>, Status> {
        if generate && fmt.ms() == fmt.pi_size() {
            return Ok(None); // the controller makes it all
        }
        if fmt.ext {
            return Ok(Some(MdSrc::Scratch)); // it came with the data
        }
        let mptr = mptr_of(sqe);
        if mptr == 0 {
            return if fmt.pi_on() { Err(Status::InvalidField) } else { Ok(None) };
        }
        if !Self::md_host_ok(mptr, n * fmt.ms()) {
            return Err(Status::DmaError);
        }
        Ok(Some(MdSrc::Host((mptr - HOST_MEM_BASE) as usize)))
    }

    /// The host's metadata of block `i` (`fmt.ms()` bytes into `out`; zeros with nothing to take).
    pub(crate) fn host_md(&self, id: usize, src: Option<MdSrc>, fmt: NsFmt, i: usize, out: &mut [u8]) {
        let ms = fmt.ms();
        let m = self.mem.borrow();
        match src {
            Some(MdSrc::Host(h)) => out[..ms].copy_from_slice(&m.host[h + i * ms..h + (i + 1) * ms]),
            Some(MdSrc::Scratch) => out[..ms].copy_from_slice(&m.dev[scratch_off(id) + i * ms..scratch_off(id) + (i + 1) * ms]),
            None => out[..ms].fill(0),
        }
    }

    /// Write: the data is in the staging buffer `id`; with extended LBAs the host's metadata of block `i` is in the worker's scratch page
    /// at `i * ms` (`do_write` moved it there).  Generates or checks the PI of every block and stores nothing yet: the metadata of block
    /// `i` is left in the scratch page at `i * ms` (at most `MAX_XFER_BLOCKS * MD_MAX` bytes), for `do_write` to program with block `i`.  No heap.
    pub(crate) fn pi_write_prepare(&self, id: usize, sqe: &Sqe, fmt: NsFmt) -> Result<(), Status> {
        let n = sqe.nblocks as usize;
        let ms = fmt.ms();
        let c12 = sqe.cdw[12];
        let generate = c12 & PRACT != 0 && fmt.pi_on();
        let src = Self::host_md_src(sqe, fmt, n, generate)?;
        let e = expect_of(sqe, fmt);
        let so = scratch_off(id);
        for i in 0..n {
            let mut md = [0u8; MD_MAX];
            self.host_md(id, src, fmt, i, &mut md);
            let mut m = self.mem.borrow_mut();
            let m = &mut *m;
            let data = &m.dev[self.buf_off(id) + i * PAGE_SIZE..self.buf_off(id) + (i + 1) * PAGE_SIZE];
            if fmt.pi_on() {
                if generate {
                    let g = guard_of(data, &md[..ms], fmt);
                    set_pi(&mut md[..ms], fmt, e.make(fmt, i as u64, g));
                } else if let Err(s) = check_block(data, &md[..ms], fmt, c12, &e, i as u64) {
                    self.pi_err_note_abs(sqe, sqe.lba + i as u64);
                    return Err(Status::Other(s));
                }
            }
            m.dev[so + i * ms..so + (i + 1) * ms].copy_from_slice(&md[..ms]);
        }
        Ok(())
    }

    /// Read: the data is in the staging buffer `id`, each block's metadata (from the media, or blank) in the worker's scratch page at
    /// `i * ms`.  Checks the PI and transfers the metadata to MPTR, or with extended LBAs leaves it there for `do_read` to send after each
    /// block's data.
    pub(crate) fn pi_read_finish(&self, id: usize, sqe: &Sqe, fmt: NsFmt) -> Status {
        let n = sqe.nblocks as usize;
        let ms = fmt.ms();
        let c12 = sqe.cdw[12];
        let strip = c12 & PRACT != 0 && fmt.pi_on() && ms == fmt.pi_size();
        let mptr = if fmt.ext { 0 } else { mptr_of(sqe) };
        if !strip && mptr == 0 && fmt.pi_on() && !fmt.ext {
            return Status::InvalidField;
        }
        let to_host = !strip && mptr != 0;
        if to_host && !Self::md_host_ok(mptr, n * ms) {
            return Status::DmaError;
        }
        let e = expect_of(sqe, fmt);
        let mut status = Status::Success;
        let mut m = self.mem.borrow_mut();
        let m = &mut *m;
        for i in 0..n {
            let data = &m.dev[self.buf_off(id) + i * PAGE_SIZE..self.buf_off(id) + (i + 1) * PAGE_SIZE];
            let mut md = [0u8; MD_MAX];
            let so = scratch_off(id) + i * ms;
            md[..ms].copy_from_slice(&m.dev[so..so + ms]);
            if fmt.pi_on() && status == Status::Success {
                if let Err(s) = check_block(data, &md[..ms], fmt, c12, &e, i as u64) {
                    status = Status::Other(s);
                    self.pi_err_note_abs(sqe, sqe.lba + i as u64);
                }
            }
            if to_host {
                let o = (mptr - HOST_MEM_BASE) as usize + i * ms;
                m.host[o..o + ms].copy_from_slice(&md[..ms]);
            }
        }
        status
    }

    /// Verify (and Compare's media side): check the PI of block `i`, just read into `data` with its metadata `md` (`fmt.ms()` bytes,
    /// blank if none was stored).
    pub(crate) fn pi_verify_block(&self, i: u64, data: &[u8], md: &[u8], sqe: &Sqe, fmt: NsFmt) -> Result<(), Status> {
        if !fmt.pi_on() {
            return Ok(());
        }
        check_block(data, &md[..fmt.ms()], fmt, sqe.cdw[12], &expect_of(sqe, fmt), i).map_err(|s| {
            self.pi_err_note_abs(sqe, sqe.lba + i);
            Status::Other(s)
        })
    }

    /// Write Zeroes on a namespace with metadata: the metadata of block `i` of the command (zero data): a valid PI (guard of the zeros,
    /// the command's application tag, storage tag and reference tag + `i`), zeros around it; without PI all zeros.  Its length (`fmt.ms()`).
    pub(crate) fn pi_zero_block_md(sqe: &Sqe, fmt: NsFmt, i: usize, md: &mut [u8; MD_MAX]) -> usize {
        let ms = fmt.ms();
        md[..ms].fill(0);
        if fmt.pi_on() {
            let g = guard_of(&ZERO_PAGE, &md[..ms], fmt);
            set_pi(&mut md[..ms], fmt, expect_of(sqe, fmt).make(fmt, i as u64, g));
        }
        ms
    }

    // ---- where a check failed, for the Error Information log ----------------------------------

    /// A PI check of command `sqe` failed on block `lba` of namespace `nsid`: kept for the error log entry of its completion.
    pub(crate) fn pi_err_note(&self, sqe: &Sqe, nsid: u32, lba: u64) {
        let mut t = self.fw.mdst.err_at.borrow_mut();
        let at = ErrAt { qid: sqe.qid, cid: sqe.cid, nsid, lba };
        let i = t.iter().position(|e| e.is_some_and(|e| e.qid == sqe.qid && e.cid == sqe.cid)).or_else(|| t.iter().position(Option::is_none)).unwrap_or(0);
        t[i] = Some(at);
    }

    /// [`Self::pi_err_note`] with the block's LBA in the FTL's LBA space (as the I/O paths have it).
    pub(crate) fn pi_err_note_abs(&self, sqe: &Sqe, abs: u64) {
        let base = self.ns_io(sqe.nsid).map_or(0, |e| e.base);
        self.pi_err_note(sqe, sqe.nsid, abs - base);
    }

    /// The (namespace, LBA) a failed command's PI check failed on, if one did (taken: the next command with its identifiers starts afresh).
    pub(crate) fn pi_err_take(&self, sqe: &Sqe) -> Option<(u32, u64)> {
        let mut t = self.fw.mdst.err_at.borrow_mut();
        let i = t.iter().position(|e| e.is_some_and(|e| e.qid == sqe.qid && e.cid == sqe.cid))?;
        t[i].take().map(|e| (e.nsid, e.lba))
    }

    // ---- Identify ----------------------------------------------------------------------

    /// Identify Namespace: NLBAF, FLBAS, MC, DPC, DPS and the LBA format table.
    pub(crate) fn pi_patch_identify(&self, nsid: u32, b: &mut [u8]) {
        let f = self.ns_fmt(nsid);
        b[25] = (self.lbaf_count() - 1) as u8; // NLBAF (0's based): the formats whose metadata the media can store
        b[26] = f.lbaf & 0xF | u8::from(f.ext) << 4; // FLBAS: format; bit 4 = extended LBAs (else metadata in a separate buffer)
        b[27] = if cfg!(feature = "pi") { 0x03 } else { 0x02 }; // MC: extended LBAs (bit 0), separate metadata buffer (MPTR, bit 1)
        b[28] = 0x07 | 0x08 | 0x10; // DPC: types 1, 2, 3, PI first or last
        b[29] = if f.pi_on() { f.pit | (u8::from(f.pil_last) << 3) } else { 0 }; // DPS
        for (i, ms) in LBAF_MS.iter().enumerate().take(self.lbaf_count()) {
            put_u32(b, 128 + 4 * i, (*ms as u32) | (12 << 16)); // MS, LBADS = 2^12, RP best
        }
    }

    /// The NVM command set specific Identify Namespace (CNS 05h, CSI 00h), the same for every NVM namespace: LBSTM (all ones: every bit
    /// of a storage tag is checked), PIC (16b PI storage tag support, which the wider formats require, and the Copy STCR bit) and the
    /// Extended LBA Format of each format offered (STS, PIF).  Without `pi`, all zero.
    pub(crate) fn pi_patch_nvm_identify(&self, b: &mut [u8]) {
        if !cfg!(feature = "pi") {
            return;
        }
        put_u64(b, 0, u64::MAX); // LBSTM
        b[8] = 0x01 | 0x04; // PIC: PISTS16B, STCRS
        for (i, pif) in LBAF_PIF.iter().enumerate().take(self.lbaf_count()) {
            put_u32(b, 12 + 4 * i, pif.sts() | pif.code() << 7); // ELBAF: STS (6:0), PIF (8:7)
        }
    }

    /// LBA formats offered: those whose metadata the media stores, in `LBAF_MS` order (a format the media cannot store ends the list);
    /// format 0 at least; only format 0 without `pi`.
    fn lbaf_count(&self) -> usize {
        if !cfg!(feature = "pi") {
            return 1;
        }
        let cap = self.fw.mdst.md_cap.get();
        LBAF_MS.iter().take_while(|&&ms| ms <= cap).count().max(1)
    }

    /// Format NVM: LBA format / PI selection for `targets` (NSIDs).  Validates first.
    pub(crate) fn pi_format_check(&self, cdw10: u32) -> Result<NsFmt, NvmeStatus> {
        let lbaf = (cdw10 & 0xF) as usize;
        if !cfg!(feature = "pi") && lbaf != 0 {
            return Err(NvmeStatus::INVALID_FORMAT);
        }
        let mset = (cdw10 >> 4) & 1;
        let pit = ((cdw10 >> 5) & 7) as u8;
        let pil = (cdw10 >> 8) & 1;
        if lbaf >= self.lbaf_count() {
            return Err(NvmeStatus::INVALID_FORMAT); // no such format, or the media cannot store its metadata
        }
        if pit > 3 || (pit != 0 && LBAF_MS[lbaf] < LBAF_PIF[lbaf].size()) {
            return Err(NvmeStatus::INVALID_FORMAT);
        }
        // MSET = 1: extended LBAs (meaningless without metadata)
        Ok(NsFmt { lbaf: lbaf as u8, pit, pil_last: pil != 0 && pit != 0, ext: mset != 0 && LBAF_MS[lbaf] != 0 })
    }

    /// Namespaces `nsids` are (re)formatted to `f`; the media keeps as much metadata per block as the largest format in use needs.
    pub(crate) async fn pi_set_format(&self, nsids: &[u32], f: NsFmt) {
        {
            let mut m = self.fw.mdst.fmt.borrow_mut();
            for n in nsids {
                if let Some(i) = ns_slot(*n) {
                    m[i] = f;
                }
            }
        }
        let ms = self.md_size_needed();
        self.ftl.lock().await.set_md_size(ms);
        if self.nor_attached() {
            let _ = self.nor_sync().await; // the format is durable before the command completes (`KEY_LBAF`)
        }
    }

    /// The formats of every namespace slot for NOR (`KEY_LBAF`); its length.
    pub(crate) fn lbaf_record(&self, out: &mut [u8]) -> usize {
        for (i, f) in self.fw.mdst.fmt.borrow().iter().enumerate() {
            out[2 * i..2 * i + 2].copy_from_slice(&f.to_bytes());
        }
        2 * crate::ns::NS_SLOTS
    }

    /// At boot: the formats from NOR (a slot whose record is not one this drive offers, or whose metadata the media cannot store, keeps
    /// format 0).
    pub(crate) fn lbaf_restore(&self, b: &[u8]) {
        let cap = self.fw.mdst.md_cap.get();
        let mut m = self.fw.mdst.fmt.borrow_mut();
        for (i, f) in m.iter_mut().enumerate() {
            *f = b.get(2 * i..2 * i + 2).and_then(|x| NsFmt::from_bytes([x[0], x[1]])).filter(|f| f.ms() <= cap).unwrap_or_default();
        }
    }

    /// The metadata bytes per block the namespaces' formats need: the largest of them.
    pub(crate) fn md_size_needed(&self) -> usize {
        self.fw.mdst.fmt.borrow().iter().map(NsFmt::ms).max().unwrap_or(0)
    }

    /// At power-up, once the formats are known: size the media's metadata to them (set-up code: the media is idle).
    pub(crate) fn md_mount(&self) {
        self.ftl.get().set_md_size(self.md_size_needed());
    }

    #[cfg(feature = "shell")]
    /// The metadata of block `lba` (absolute) as namespace `nsid` reads it, for the shell's `lba`; `None` if the namespace has no metadata.
    pub(crate) async fn md_peek(&self, nsid: u32, lba: u32) -> Option<MdPeek> {
        let fmt = self.ns_fmt(nsid);
        if fmt.ms() == 0 {
            return None;
        }
        let mut page = self.fw.page_take();
        let mut got = [0u8; MD_MAX];
        let (ok, n) = {
            let mut m = self.ftl.lock().await;
            let ok = m.read(lba, &mut page).await.is_ok();
            (ok, if ok { m.read_md(lba, &mut got) } else { 0 })
        };
        let mut md = [0u8; MD_MAX];
        md_from_media(fmt, &got, n, &mut md);
        let guard = (ok && fmt.pi_on()).then(|| guard_of(&page, &md[..fmt.ms()], fmt));
        self.fw.page_give(page);
        Some(MdPeek { fmt, md, stored: n > 0, guard })
    }

    // ---- host API ------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    /// Format NVM with an LBA format (0..=2), PI type (0..=3) and PI location; `ses` as for `format_nvm`.
    pub async fn format_nvm_pi(&self, nsid: u32, lbaf: u8, pit: u8, pil_last: bool, ses: u8) -> NvmeStatus {
        let mut c = AdminCmd::format_nvm(nsid, lbaf, ses);
        c.cdw10 |= u32::from(pit & 7) << 5 | u32::from(pil_last) << 8;
        self.admin(c).await.status
    }

    #[cfg(feature = "host")]
    /// [`Self::format_nvm_pi`] with extended LBAs (MSET = 1): the metadata of each block follows its data in the data buffer.
    pub async fn format_nvm_ext(&self, nsid: u32, lbaf: u8, pit: u8, pil_last: bool, ses: u8) -> NvmeStatus {
        let mut c = AdminCmd::format_nvm(nsid, lbaf, ses);
        c.cdw10 |= 1 << 4 | u32::from(pit & 7) << 5 | u32::from(pil_last) << 8;
        self.admin(c).await.status
    }

    /// Whether namespace `nsid` uses extended LBAs (metadata interleaved with the data).
    pub fn ns_extended(&self, nsid: u32) -> bool {
        self.ns_fmt(nsid).ext
    }

    /// Write with metadata (`md` = host buffer of `n * ms` bytes, 0 for none) and PI controls.
    pub async fn write_md(&self, nsid: u32, lba: u64, n: u32, data: u64, md: u64, p: PiParams) -> Status {
        self.md_io(Op::Write, nsid, lba, n, data, md, p).await
    }

    /// Read with metadata.
    pub async fn read_md(&self, nsid: u32, lba: u64, n: u32, data: u64, md: u64, p: PiParams) -> Status {
        self.md_io(Op::Read, nsid, lba, n, data, md, p).await
    }

    /// Verify with PI checks.
    pub async fn verify_md(&self, nsid: u32, lba: u64, n: u32, p: PiParams) -> Status {
        self.md_io(Op::Verify, nsid, lba, n, 0, 0, p).await
    }

    #[allow(clippy::too_many_arguments)] // the arguments are the fields of the wire format / command
    async fn md_io(&self, op: Op, nsid: u32, lba: u64, n: u32, data: u64, md: u64, p: PiParams) -> Status {
        let mut c = p.cdws();
        c[4] = md as u32;
        c[5] = (md >> 32) as u32;
        self.execute_nvm(op, nsid, lba, n, data, c).await
    }

    /// Compare with metadata (`md` = host buffer of `n * ms` bytes, 0 for none) and PI checks (PRACT must be clear).
    pub async fn compare_md(&self, nsid: u32, lba: u64, n: u32, data: u64, md: u64, p: PiParams) -> Status {
        self.md_io(Op::Compare, nsid, lba, n, data, md, p).await
    }

    #[cfg(feature = "host")]
    /// Copy (19h) into namespace `nsid` at `dest` with protection information: descriptor format `desfmt` (0 or 2: 32 byte
    /// descriptors for the 16b guard formats; 1 or 3: 40 bytes for the 32b and 64b ones; 2 and 3 name each range's namespace), built at
    /// `desc_addr`.  `read` gives PRINFOR and STCR (its tags are each range's), `write` PRINFOW, STCW and the destination's tags.
    #[allow(clippy::too_many_arguments)] // one per command field
    pub async fn copy_pi(&self, nsid: u32, dest: u64, ranges: &[CopyRange], desfmt: u32, read: PiParams, write: PiParams, desc_addr: u64) -> Status {
        let wide = desfmt & 1 != 0;
        let sz = if wide { crate::nvmcmd::COPY_DESC_BYTES_16B } else { crate::nvmcmd::COPY_DESC_BYTES };
        let mut d = alloc::vec![0u8; ranges.len().max(1) * sz];
        for (r, b) in ranges.iter().zip(d.chunks_mut(sz)) {
            b[0..4].copy_from_slice(&r.nsid.to_le_bytes());
            b[8..16].copy_from_slice(&r.slba.to_le_bytes());
            b[16..18].copy_from_slice(&(r.nlb.saturating_sub(1) as u16).to_le_bytes());
            let t = if wide { 26 } else { 24 };
            if wide {
                let space = u128::from(r.stag) << 64 | u128::from(r.reftag);
                b[t..t + 10].copy_from_slice(&space.to_le_bytes()[..10]);
            } else {
                b[t..t + 4].copy_from_slice(&(r.reftag as u32).to_le_bytes());
            }
            b[t + 4 + 6 * usize::from(wide)..][..2].copy_from_slice(&r.apptag.to_le_bytes());
            b[t + 6 + 6 * usize::from(wide)..][..2].copy_from_slice(&r.appmask.to_le_bytes());
        }
        self.host_copy_in(desc_addr, &d);
        let mut c = [0u32; 16];
        c[12] = (ranges.len().saturating_sub(1) as u32 & 0xFF)
            | (desfmt & 0xF) << 8
            | (read.prinfo() >> 26) << 12
            | write.prinfo()
            | (u32::from(read.chk_stag) * STCR)
            | (u32::from(write.chk_stag) * STC);
        // the write side's tags: LBTL (CDW14) and LBTU (CDW2: bits 63:32 of the space, CDW3 15:00: bits 79:64)
        c[14] = write.reftag;
        c[2] = write.reftag_hi;
        c[3] = u32::from(write.stag);
        c[15] = u32::from(write.apptag) | u32::from(write.appmask) << 16;
        self.execute_nvm(Op::Copy, nsid, dest, 0, desc_addr, c).await
    }

    /// Format state of a namespace as Identify reports it: (LBA format, metadata bytes, PI type, PI last).
    pub fn ns_format(&self, nsid: u32) -> (u8, usize, u8, bool) {
        let f = self.ns_fmt(nsid);
        (f.lbaf, f.ms(), if f.pi_on() { f.pit } else { 0 }, f.pil_last)
    }

    /// The PI format of namespace `nsid`'s LBA format.
    pub fn ns_pif(&self, nsid: u32) -> Pif {
        self.ns_fmt(nsid).pif()
    }
}

/// One source range of [`Ssd::copy_pi`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CopyRange {
    /// Source namespace (descriptor formats 2 and 3; ignored by 0 and 1).
    pub nsid: u32,
    pub slba: u64,
    pub nlb: u32,
    /// Expected initial reference tag (32 bits with the 16b guard).
    pub reftag: u64,
    /// Expected storage tag (the 32b guard formats).
    pub stag: u16,
    pub apptag: u16,
    pub appmask: u16,
}

/// PRINFO and tags of a command.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PiParams {
    pub pract: bool,
    pub chk_guard: bool,
    pub chk_app: bool,
    pub chk_ref: bool,
    /// Check the storage tag (STC, CDW12 bit 24).
    pub chk_stag: bool,
    /// Initial reference tag (CDW14).
    pub reftag: u32,
    /// Bits 63:32 of the reference tag of the 32b and 64b guard formats (CDW3; the 64b format uses its low 16 bits).
    pub reftag_hi: u32,
    /// Storage tag of the 32b guard formats (CDW2 15:00).
    pub stag: u16,
    /// Application tag and mask (CDW15).
    pub apptag: u16,
    pub appmask: u16,
}

impl PiParams {
    /// Check everything, no generation.
    #[must_use]
    pub fn check_all(reftag: u32, apptag: u16) -> Self {
        PiParams { chk_guard: true, chk_app: true, chk_ref: true, reftag, apptag, appmask: 0xFFFF, ..Default::default() }
    }
    /// The controller generates (Write) or checks and strips (Read) the PI.
    #[must_use]
    pub fn act(reftag: u32, apptag: u16) -> Self {
        PiParams { pract: true, ..Self::check_all(reftag, apptag) }
    }
    /// With a reference tag wider than 32 bits (the 32b and 64b guard formats).
    #[must_use]
    pub fn reftag64(self, rf: u64) -> Self {
        PiParams { reftag: rf as u32, reftag_hi: (rf >> 32) as u32, ..self }
    }
    /// With storage tag `st`, checked when `check`.
    #[must_use]
    pub fn storage_tag(self, st: u16, check: bool) -> Self {
        PiParams { stag: st, chk_stag: check, ..self }
    }
    fn prinfo(&self) -> u32 {
        (u32::from(self.pract) * PRACT) | (u32::from(self.chk_guard) * PRCHK_GUARD) | (u32::from(self.chk_app) * PRCHK_APP) | (u32::from(self.chk_ref) * PRCHK_REF)
    }
    /// The command dwords of a Read, Write, Compare or Verify carrying these (CDW2, 3, 12, 14, 15).
    fn cdws(&self) -> [u32; 16] {
        let mut c = [0u32; 16];
        c[2] = u32::from(self.stag);
        c[3] = self.reftag_hi;
        c[12] = self.prinfo() | (u32::from(self.chk_stag) * STC);
        c[14] = self.reftag;
        c[15] = u32::from(self.apptag) | u32::from(self.appmask) << 16;
        c
    }
}

/// Build the 8 byte PI of one block as a host would (for tests and host software).
#[cfg(feature = "host")]
#[must_use]
pub fn host_pi(data: &[u8], app: u16, rf: u32) -> [u8; 8] {
    let mut o = [0u8; 8];
    o[..2].copy_from_slice(&crc16_update(0, data).to_be_bytes());
    o[2..4].copy_from_slice(&app.to_be_bytes());
    o[4..].copy_from_slice(&rf.to_be_bytes());
    o
}

/// Build the PI tuple of one block of LBA format `lbaf` as a host would (PI first: the guard over the data only): `pif.size()` bytes.
#[cfg(feature = "host")]
#[must_use]
pub fn host_pi_fmt(lbaf: u8, data: &[u8], app: u16, st: u64, rf: u64) -> alloc::vec::Vec<u8> {
    let fmt = NsFmt { lbaf, pit: 1, ..Default::default() };
    let mut o = alloc::vec![0u8; fmt.pi_size()];
    set_pi(&mut o, fmt, Pi { guard: guard_over(fmt.pif(), &[data]), app, st, rf });
    o
}
