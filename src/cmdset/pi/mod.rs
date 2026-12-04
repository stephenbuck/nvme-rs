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

pub const LBAF_COUNT: usize = 3;
/// Metadata size of each LBA format.
pub const LBAF_MS: [usize; LBAF_COUNT] = [0, 8, 64];
pub const PI_SIZE: usize = 8;
/// Largest metadata size of any LBA format (a stack buffer for one block's metadata).
pub const MD_MAX: usize = 64;
const _: () = assert!(MD_MAX * MAX_XFER_BLOCKS <= PAGE_SIZE, "one command's metadata must fit a scratch page");

pub const PRACT: u32 = 1 << 29;
pub const PRCHK_GUARD: u32 = 1 << 28;
pub const PRCHK_APP: u32 = 1 << 27;
pub const PRCHK_REF: u32 = 1 << 26;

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
        let ok = usize::from(f.lbaf) < LBAF_COUNT && f.pit <= 3 && (f.pit == 0 || f.ms() >= PI_SIZE);
        ok.then_some(f)
    }

    #[must_use]
    pub fn ms(&self) -> usize {
        LBAF_MS[self.lbaf as usize % LBAF_COUNT]
    }
    #[must_use]
    pub fn pi_on(&self) -> bool {
        self.pit != 0 && self.ms() >= PI_SIZE
    }
    /// Metadata bytes that follow each block's data in the data buffer of a command with `cdw12`: none with a separate metadata
    /// buffer, and none when the controller makes or strips the whole of it (PRACT with 8 bytes of metadata, which is only the PI).
    #[must_use]
    pub fn xfer_ms(&self, cdw12: u32) -> usize {
        if !self.ext || cdw12 & PRACT != 0 && self.pi_on() && self.ms() == PI_SIZE {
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
            self.ms() - PI_SIZE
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
}

fn ns_slot(nsid: u32) -> Option<usize> {
    if nsid == NSID {
        Some(0)
    } else if (NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT).contains(&nsid) {
        Some(1 + (nsid - NS_DYN_FIRST) as usize)
    } else {
        None
    }
}

impl MdState {
    #[must_use]
    pub fn new() -> Self {
        MdState { fmt: core::cell::RefCell::new([NsFmt::default(); crate::ns::NS_SLOTS]), md_cap: core::cell::Cell::new(0) }
    }
}

impl Default for MdState {
    fn default() -> Self {
        Self::new()
    }
}

// ---- CRC-16 T10-DIF ---------------------------------------------------------------------------------

const T10_DIF: ::crc::Crc<u16> = ::crc::Crc::<u16>::new(&::crc::CRC_16_T10_DIF);

/// Continue a CRC-16 (polynomial 8BB7h, initial value 0, no reflection, no final xor).
#[must_use]
pub fn crc16_update(crc: u16, data: &[u8]) -> u16 {
    let mut d = T10_DIF.digest_with_initial(crc);
    d.update(data);
    d.finalize()
}

/// The guard of a block: CRC-16 of the data (and, with the PI last, of the metadata before it).
#[must_use]
pub fn guard_of(data: &[u8], md: &[u8], fmt: NsFmt) -> u16 {
    let c = crc16_update(0, data);
    if fmt.pil_last {
        crc16_update(c, &md[..md.len() - PI_SIZE])
    } else {
        c
    }
}

/// Write the PI tuple of a block into its metadata.
pub fn set_pi(md: &mut [u8], fmt: NsFmt, guard: u16, app: u16, rf: u32) {
    let o = fmt.pi_off();
    md[o..o + 2].copy_from_slice(&guard.to_be_bytes());
    md[o + 2..o + 4].copy_from_slice(&app.to_be_bytes());
    md[o + 4..o + 8].copy_from_slice(&rf.to_be_bytes());
}

/// (guard, application tag, reference tag) of a block's metadata.
#[must_use]
pub fn get_pi(md: &[u8], fmt: NsFmt) -> (u16, u16, u32) {
    let o = fmt.pi_off();
    (u16::from_be_bytes([md[o], md[o + 1]]), u16::from_be_bytes([md[o + 2], md[o + 3]]), u32::from_be_bytes([md[o + 4], md[o + 5], md[o + 6], md[o + 7]]))
}

/// Check one block.  `prinfo` = CDW12, `ref_expected` / `app_expected` / `app_mask` from CDW14 / CDW15.
pub fn check_block(data: &[u8], md: &[u8], fmt: NsFmt, prinfo: u32, ref_expected: u32, app_expected: u16, app_mask: u16) -> Result<(), NvmeStatus> {
    let (guard, app, rf) = get_pi(md, fmt);
    // application tag FFFFh (Type 3: and reference tag FFFFFFFFh): the block carries no valid PI
    if app == 0xFFFF && (fmt.pit != 3 || rf == 0xFFFF_FFFF) {
        return Ok(());
    }
    if prinfo & PRCHK_GUARD != 0 && guard != guard_of(data, md, fmt) {
        return Err(NvmeStatus::E2E_GUARD_ERROR);
    }
    if prinfo & PRCHK_APP != 0 && app & app_mask != app_expected & app_mask {
        return Err(NvmeStatus::E2E_APP_TAG_ERROR);
    }
    if prinfo & PRCHK_REF != 0 && fmt.pit != 3 && rf != ref_expected {
        return Err(NvmeStatus::E2E_REF_TAG_ERROR);
    }
    Ok(())
}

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
    pub guard: Option<u16>,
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

/// Where a write's metadata comes from: host memory (MPTR, offset into it), or the scratch page (extended LBAs: DMA'd with the data).
#[derive(Clone, Copy)]
enum MdSrc {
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

    /// Write: the data is in the staging buffer `id`; with extended LBAs the host's metadata of block `i` is in the worker's scratch page
    /// at `i * ms` (`do_write` moved it there).  Generates or checks the PI of every block and stores nothing yet: the metadata of block
    /// `i` is left in the scratch page at `i * ms` (at most `MAX_XFER_BLOCKS * MD_MAX` bytes), for `do_write` to program with block `i`.  No heap.
    pub(crate) fn pi_write_prepare(&self, id: usize, sqe: &Sqe, fmt: NsFmt) -> Result<(), Status> {
        let n = sqe.nblocks as usize;
        let ms = fmt.ms();
        let (c12, c14, c15) = (sqe.cdw[12], sqe.cdw[14], sqe.cdw[15]);
        let generate = c12 & PRACT != 0 && fmt.pi_on();
        let host = if generate && ms == PI_SIZE {
            None // the controller makes it all
        } else if fmt.ext {
            Some(MdSrc::Scratch) // it came with the data
        } else {
            let mptr = mptr_of(sqe);
            if mptr == 0 {
                if fmt.pi_on() {
                    return Err(Status::InvalidField);
                }
                None
            } else if Self::md_host_ok(mptr, n * ms) {
                Some(MdSrc::Host((mptr - HOST_MEM_BASE) as usize))
            } else {
                return Err(Status::DmaError);
            }
        };
        let mut m = self.mem.borrow_mut();
        let m = &mut *m;
        let so = scratch_off(id);
        for i in 0..n {
            let data = &m.dev[self.buf_off(id) + i * PAGE_SIZE..self.buf_off(id) + (i + 1) * PAGE_SIZE];
            let mut md = [0u8; MD_MAX];
            match host {
                Some(MdSrc::Host(h)) => md[..ms].copy_from_slice(&m.host[h + i * ms..h + (i + 1) * ms]),
                Some(MdSrc::Scratch) => md[..ms].copy_from_slice(&m.dev[so + i * ms..so + (i + 1) * ms]),
                None => {}
            }
            if fmt.pi_on() {
                let rf = c14.wrapping_add(i as u32);
                if generate {
                    let g = guard_of(data, &md[..ms], fmt);
                    set_pi(&mut md[..ms], fmt, g, c15 as u16, rf);
                } else if let Err(e) = check_block(data, &md[..ms], fmt, c12, rf, c15 as u16, (c15 >> 16) as u16) {
                    return Err(Status::Other(e));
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
        let (c12, c14, c15) = (sqe.cdw[12], sqe.cdw[14], sqe.cdw[15]);
        let strip = c12 & PRACT != 0 && fmt.pi_on() && ms == PI_SIZE;
        let mptr = if fmt.ext { 0 } else { mptr_of(sqe) };
        if !strip && mptr == 0 && fmt.pi_on() && !fmt.ext {
            return Status::InvalidField;
        }
        let to_host = !strip && mptr != 0;
        if to_host && !Self::md_host_ok(mptr, n * ms) {
            return Status::DmaError;
        }
        let mut status = Status::Success;
        let mut m = self.mem.borrow_mut();
        let m = &mut *m;
        for i in 0..n {
            let data = &m.dev[self.buf_off(id) + i * PAGE_SIZE..self.buf_off(id) + (i + 1) * PAGE_SIZE];
            let mut md = [0u8; MD_MAX];
            let so = scratch_off(id) + i * ms;
            md[..ms].copy_from_slice(&m.dev[so..so + ms]);
            if fmt.pi_on() && status == Status::Success {
                if let Err(e) = check_block(data, &md[..ms], fmt, c12, c14.wrapping_add(i as u32), c15 as u16, (c15 >> 16) as u16) {
                    status = Status::Other(e);
                }
            }
            if to_host {
                let o = (mptr - HOST_MEM_BASE) as usize + i * ms;
                m.host[o..o + ms].copy_from_slice(&md[..ms]);
            }
        }
        status
    }

    /// Verify: check the PI of block `i`, just read into `data` with its metadata `md` (`fmt.ms()` bytes, blank if none was stored).
    pub(crate) fn pi_verify_block(i: u64, data: &[u8], md: &[u8], sqe: &Sqe, fmt: NsFmt) -> Result<(), Status> {
        if !fmt.pi_on() {
            return Ok(());
        }
        let (c12, c14, c15) = (sqe.cdw[12], sqe.cdw[14], sqe.cdw[15]);
        check_block(data, &md[..fmt.ms()], fmt, c12, c14.wrapping_add(i as u32), c15 as u16, (c15 >> 16) as u16).map_err(Status::Other)
    }

    /// Write Zeroes on a namespace with metadata: the metadata of block `i` of the command (zero data): a valid PI (guard of the zeros,
    /// the command's application tag, reference tag CDW14 + `i`), zeros around it; without PI all zeros.  Its length (`fmt.ms()`).
    pub(crate) fn pi_zero_block_md(sqe: &Sqe, fmt: NsFmt, i: usize, md: &mut [u8; MD_MAX]) -> usize {
        let ms = fmt.ms();
        md[..ms].fill(0);
        if fmt.pi_on() {
            // the guard of 4096 zero bytes: CRC-16 over a small stack block of zeros, repeated
            let zero = [0u8; 256];
            let mut g = 0u16;
            for _ in 0..PAGE_SIZE / zero.len() {
                g = crc16_update(g, &zero);
            }
            if fmt.pil_last {
                g = crc16_update(g, &md[..ms - PI_SIZE]);
            }
            set_pi(&mut md[..ms], fmt, g, sqe.cdw[15] as u16, sqe.cdw[14].wrapping_add(i as u32));
        }
        ms
    }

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

    /// LBA formats offered: those whose metadata the media stores (`LBAF_MS` grows), format 0 at least; only format 0 without `pi`.
    fn lbaf_count(&self) -> usize {
        if !cfg!(feature = "pi") {
            return 1;
        }
        let cap = self.fw.mdst.md_cap.get();
        LBAF_MS.iter().filter(|&&ms| ms <= cap).count().max(1)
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
        if pit > 3 || (pit != 0 && LBAF_MS[lbaf] < PI_SIZE) {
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
        let mut c = [0u32; 16];
        c[4] = md as u32;
        c[5] = (md >> 32) as u32;
        c[12] = p.prinfo();
        c[14] = p.reftag;
        c[15] = u32::from(p.apptag) | u32::from(p.appmask) << 16;
        self.execute_nvm(op, nsid, lba, n, data, c).await
    }

    /// Format state of a namespace as Identify reports it: (LBA format, metadata bytes, PI type, PI last).
    pub fn ns_format(&self, nsid: u32) -> (u8, usize, u8, bool) {
        let f = self.ns_fmt(nsid);
        (f.lbaf, f.ms(), if f.pi_on() { f.pit } else { 0 }, f.pil_last)
    }
}

/// PRINFO and tags of a command.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PiParams {
    pub pract: bool,
    pub chk_guard: bool,
    pub chk_app: bool,
    pub chk_ref: bool,
    /// Initial reference tag (CDW14).
    pub reftag: u32,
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
    fn prinfo(&self) -> u32 {
        (u32::from(self.pract) * PRACT) | (u32::from(self.chk_guard) * PRCHK_GUARD) | (u32::from(self.chk_app) * PRCHK_APP) | (u32::from(self.chk_ref) * PRCHK_REF)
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
