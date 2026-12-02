//! Metadata and end-to-end data protection (Protection Information, PI) for NVM namespaces.
//!
//! **LBA formats** (Identify Namespace, `NLBAF` = 2): 0 = 4096 B data, no metadata; 1 = 4096 + 8 B; 2 = 4096 + 64 B.
//! Metadata is carried in a **separate buffer** (MPTR, command dwords 4-5): `MC` = 2, no extended LBAs (a Format with MSET = 1 and
//! a metadata format fails with Invalid Field).  Format NVM (`CDW10` LBAF 3:0, MSET 4, PI 7:5, PIL 8) chooses format, PI type
//! (1, 2 or 3) and where the 8 byte PI sits in the metadata (PIL: 0 first, 1 last).  Formats with PI need metadata of at least 8 B.
//! Per-namespace format state survives `power_cycle` and is **not** stored in NOR.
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
//! Gaps: no extended LBAs; **Copy fails with Invalid Field on a namespace with metadata**; **Compare** ignores metadata; metadata is
//! copied to / from host memory directly (no DMA descriptors, no DMA timing); the metadata is not stored in NAND or NOR, only carried over a power cycle with the
//! controller state (like the Write Uncorrectable marks).  PI Type 2 storage tags (64-bit PI formats) are not implemented.

use alloc::boxed::Box;
use alloc::vec;

use crate::config::*;
use crate::fw::{buf_off, scratch_off};
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::*;

pub const LBAF_COUNT: usize = 3;
/// Metadata size of each LBA format.
pub const LBAF_MS: [usize; LBAF_COUNT] = [0, 8, 64];
pub const PI_SIZE: usize = 8;
/// Largest metadata size of any LBA format (a stack buffer for one block's metadata).
pub const MD_MAX: usize = 64;
/// LBAs that can carry metadata.  With the `pi` feature off there are none (and only LBA format 0 exists), so the store takes no RAM.
pub const MD_BLOCKS: usize = if cfg!(feature = "pi") { LOGICAL_BLOCKS } else { 0 };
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
}

impl NsFmt {
    pub fn ms(&self) -> usize {
        LBAF_MS[self.lbaf as usize % LBAF_COUNT]
    }
    pub fn pi_on(&self) -> bool {
        self.pit != 0 && self.ms() >= PI_SIZE
    }
    fn pi_off(&self) -> usize {
        if self.pil_last {
            self.ms() - PI_SIZE
        } else {
            0
        }
    }
}

/// Metadata of every block that has any: one `MD_MAX`-byte slot per LBA in a single boxed array (allocated once, at construction)
/// plus a bit per LBA saying whether the slot holds anything (blocks without a mark read as the blank pattern).
#[derive(Default)]
pub struct MdStore {
    data: Box<[u8]>,
    present: crate::util::bits::BitSet,
}

impl MdStore {
    fn new() -> Self {
        MdStore { data: vec![0u8; MD_BLOCKS * MD_MAX].into_boxed_slice(), present: crate::util::bits::BitSet::new(MD_BLOCKS) }
    }
    /// Metadata of `lba` into `out[..fmt.ms()]`: what was stored, or the blank pattern (all ones with PI on, zeros otherwise).
    fn get(&self, lba: u32, fmt: NsFmt, out: &mut [u8; MD_MAX]) {
        let ms = fmt.ms();
        if self.present.contains(lba) {
            let o = lba as usize * MD_MAX;
            out[..ms].copy_from_slice(&self.data[o..o + ms]);
        } else {
            out[..ms].fill(if fmt.pi_on() { 0xFF } else { 0 });
        }
    }
    fn put(&mut self, lba: u32, md: &[u8]) {
        if (lba as usize) < MD_BLOCKS {
            let o = lba as usize * MD_MAX;
            self.data[o..o + md.len()].copy_from_slice(md);
            self.present.insert(lba);
        }
    }
    fn drop_range(&mut self, base: u32, hi: u32) {
        self.present.clear_range(base, hi);
    }
    pub(crate) fn clear(&mut self) {
        self.present.clear();
    }
}

/// Per-controller metadata state (RAM, carried over power cycles).
pub struct MdState {
    /// Format per namespace slot (NSID 1, then the dynamic ones).
    pub(crate) fmt: core::cell::RefCell<[NsFmt; crate::ns::NS_SLOTS]>,
    pub(crate) md: core::cell::RefCell<MdStore>,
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
    pub fn new() -> Self {
        MdState { fmt: core::cell::RefCell::new([NsFmt::default(); crate::ns::NS_SLOTS]), md: core::cell::RefCell::new(MdStore::new()) }
    }
}

impl Default for MdState {
    fn default() -> Self {
        Self::new()
    }
}

// ---- CRC-16 T10-DIF ---------------------------------------------------------------------------------

const fn crc_table() -> [u16; 256] {
    let mut t = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = (i as u16) << 8;
        let mut k = 0;
        while k < 8 {
            c = if c & 0x8000 != 0 { (c << 1) ^ 0x8BB7 } else { c << 1 };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
}
static CRC_TABLE: [u16; 256] = crc_table();

/// Continue a CRC-16 (polynomial 8BB7h, initial value 0, no reflection, no final xor).
pub fn crc16_update(mut crc: u16, data: &[u8]) -> u16 {
    for &b in data {
        crc = (crc << 8) ^ CRC_TABLE[((crc >> 8) as u8 ^ b) as usize];
    }
    crc
}

/// The guard of a block: CRC-16 of the data (and, with the PI last, of the metadata before it).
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

impl crate::fw::FwState {
    /// Drop the stored metadata of `n` blocks from `base`.
    pub(crate) fn md_drop(&self, base: u64, n: u64) {
        self.mdst.md.borrow_mut().drop_range(base as u32, (base + n) as u32);
    }
}

fn mptr_of(sqe: &Sqe) -> u64 {
    sqe.cdw[4] as u64 | (sqe.cdw[5] as u64) << 32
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

    /// Write: the data is in the staging buffer `id`.  Generates or checks the PI of every block and stores nothing yet: the metadata of
    /// block `i` is left in the worker's scratch page at `i * ms` (at most `MAX_XFER_BLOCKS * MD_MAX` bytes), for [`Self::md_commit`].
    /// No heap.
    pub(crate) fn pi_write_prepare(&self, id: usize, sqe: &Sqe, fmt: NsFmt) -> Result<(), Status> {
        let n = sqe.nblocks as usize;
        let ms = fmt.ms();
        let (c12, c14, c15) = (sqe.cdw[12], sqe.cdw[14], sqe.cdw[15]);
        let generate = c12 & PRACT != 0 && fmt.pi_on();
        let host = if generate && ms == PI_SIZE {
            None // the controller makes it all
        } else {
            let mptr = mptr_of(sqe);
            if mptr == 0 {
                if fmt.pi_on() {
                    return Err(Status::InvalidField);
                }
                None
            } else if Self::md_host_ok(mptr, n * ms) {
                Some((mptr - HOST_MEM_BASE) as usize)
            } else {
                return Err(Status::DmaError);
            }
        };
        let mut m = self.mem.borrow_mut();
        let m = &mut *m;
        let so = scratch_off(id);
        for i in 0..n {
            let data = &m.dev[buf_off(id) + i * PAGE_SIZE..buf_off(id) + (i + 1) * PAGE_SIZE];
            let mut md = [0u8; MD_MAX];
            if let Some(h) = host {
                md[..ms].copy_from_slice(&m.host[h + i * ms..h + (i + 1) * ms]);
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

    /// Store the metadata that [`Self::pi_write_prepare`] left in the scratch page of worker `id`, for `n` blocks from `lba` (absolute).
    pub(crate) fn md_commit(&self, id: usize, lba: u64, n: usize, fmt: NsFmt) {
        let ms = fmt.ms();
        let m = self.mem.borrow();
        let mut st = self.fw.mdst.md.borrow_mut();
        for i in 0..n {
            let o = scratch_off(id) + i * ms;
            st.put((lba + i as u64) as u32, &m.dev[o..o + ms]);
        }
    }

    fn md_get(&self, lba: u32, fmt: NsFmt, out: &mut [u8; MD_MAX]) {
        self.fw.mdst.md.borrow().get(lba, fmt, out);
    }

    /// Read: the data is in the staging buffer `id`.  Checks the PI and transfers the metadata to MPTR.
    pub(crate) fn pi_read_finish(&self, id: usize, sqe: &Sqe, fmt: NsFmt) -> Status {
        let n = sqe.nblocks as usize;
        let ms = fmt.ms();
        let (c12, c14, c15) = (sqe.cdw[12], sqe.cdw[14], sqe.cdw[15]);
        let strip = c12 & PRACT != 0 && fmt.pi_on() && ms == PI_SIZE;
        let mptr = mptr_of(sqe);
        if !strip && mptr == 0 && fmt.pi_on() {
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
            let data = &m.dev[buf_off(id) + i * PAGE_SIZE..buf_off(id) + (i + 1) * PAGE_SIZE];
            let mut md = [0u8; MD_MAX];
            self.md_get((sqe.lba + i as u64) as u32, fmt, &mut md);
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

    /// Verify: check the PI of one block that was just read into `data`.
    pub(crate) fn pi_verify_block(&self, lba: u64, i: u64, data: &[u8], sqe: &Sqe, fmt: NsFmt) -> Result<(), Status> {
        if !fmt.pi_on() {
            return Ok(());
        }
        let (c12, c14, c15) = (sqe.cdw[12], sqe.cdw[14], sqe.cdw[15]);
        let mut md = [0u8; MD_MAX];
        self.md_get((lba + i) as u32, fmt, &mut md);
        check_block(data, &md[..fmt.ms()], fmt, c12, c14.wrapping_add(i as u32), c15 as u16, (c15 >> 16) as u16).map_err(Status::Other)
    }

    /// Write Zeroes on a namespace with metadata: zero data with a valid PI (or zero metadata without PI).
    pub(crate) fn pi_zero_md(&self, sqe: &Sqe, fmt: NsFmt) {
        let ms = fmt.ms();
        if ms == 0 {
            return;
        }
        // the guard of 4096 zero bytes: CRC-16 over a small stack block of zeros, repeated
        let zero = [0u8; 256];
        let mut g0 = 0u16;
        for _ in 0..PAGE_SIZE / zero.len() {
            g0 = crc16_update(g0, &zero);
        }
        let mut st = self.fw.mdst.md.borrow_mut();
        for i in 0..sqe.nblocks as usize {
            let mut md = [0u8; MD_MAX];
            if fmt.pi_on() {
                let g = if fmt.pil_last { crc16_update(g0, &md[..ms - PI_SIZE]) } else { g0 };
                set_pi(&mut md[..ms], fmt, g, sqe.cdw[15] as u16, sqe.cdw[14].wrapping_add(i as u32));
            }
            st.put((sqe.lba + i as u64) as u32, &md[..ms]);
        }
    }

    /// Identify Namespace: NLBAF, FLBAS, MC, DPC, DPS and the LBA format table.
    pub(crate) fn pi_patch_identify(&self, nsid: u32, b: &mut [u8]) {
        let f = self.ns_fmt(nsid);
        b[25] = if cfg!(feature = "pi") { (LBAF_COUNT - 1) as u8 } else { 0 }; // NLBAF (0's based)
        b[26] = f.lbaf & 0xF; // FLBAS: format, metadata in a separate buffer (bit 4 = 0)
        b[27] = 0x02; // MC: separate metadata buffer (MPTR)
        b[28] = 0x07 | 0x08 | 0x10; // DPC: types 1, 2, 3, PI first or last
        b[29] = if f.pi_on() { f.pit | ((f.pil_last as u8) << 3) } else { 0 }; // DPS
        for (i, ms) in LBAF_MS.iter().enumerate() {
            put_u32(b, 128 + 4 * i, (*ms as u32) | (12 << 16)); // MS, LBADS = 2^12, RP best
        }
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
        if lbaf >= LBAF_COUNT {
            return Err(NvmeStatus::INVALID_FORMAT);
        }
        if pit > 3 || (pit != 0 && LBAF_MS[lbaf] < PI_SIZE) {
            return Err(NvmeStatus::INVALID_FORMAT);
        }
        if mset != 0 && LBAF_MS[lbaf] != 0 {
            return Err(NvmeStatus::INVALID_FIELD); // extended LBAs are not supported
        }
        Ok(NsFmt { lbaf: lbaf as u8, pit, pil_last: pil != 0 && pit != 0 })
    }

    pub(crate) fn pi_set_format(&self, nsids: &[u32], f: NsFmt) {
        let mut m = self.fw.mdst.fmt.borrow_mut();
        for n in nsids {
            if let Some(i) = ns_slot(*n) {
                m[i] = f;
            }
        }
    }

    // ---- host API ------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    /// Format NVM with an LBA format (0..=2), PI type (0..=3) and PI location; `ses` as for `format_nvm`.
    pub async fn format_nvm_pi(&self, nsid: u32, lbaf: u8, pit: u8, pil_last: bool, ses: u8) -> NvmeStatus {
        let mut c = AdminCmd::format_nvm(nsid, lbaf, ses);
        c.cdw10 |= ((pit & 7) as u32) << 5 | (pil_last as u32) << 8;
        self.admin(c).await.status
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
        c[15] = p.apptag as u32 | (p.appmask as u32) << 16;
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
    pub fn check_all(reftag: u32, apptag: u16) -> Self {
        PiParams { chk_guard: true, chk_app: true, chk_ref: true, reftag, apptag, appmask: 0xFFFF, ..Default::default() }
    }
    /// The controller generates (Write) or checks and strips (Read) the PI.
    pub fn act(reftag: u32, apptag: u16) -> Self {
        PiParams { pract: true, ..Self::check_all(reftag, apptag) }
    }
    fn prinfo(&self) -> u32 {
        ((self.pract as u32) * PRACT) | ((self.chk_guard as u32) * PRCHK_GUARD) | ((self.chk_app as u32) * PRCHK_APP) | ((self.chk_ref as u32) * PRCHK_REF)
    }
}

/// Build the 8 byte PI of one block as a host would (for tests and host software).
#[cfg(feature = "host")]
pub fn host_pi(data: &[u8], app: u16, rf: u32) -> [u8; 8] {
    let mut o = [0u8; 8];
    o[..2].copy_from_slice(&crc16_update(0, data).to_be_bytes());
    o[2..4].copy_from_slice(&app.to_be_bytes());
    o[4..].copy_from_slice(&rf.to_be_bytes());
    o
}
