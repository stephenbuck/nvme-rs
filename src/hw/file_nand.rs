//! A NAND driver over an ordinary file (feature `file-media`): the drive's flash is a file on the host, so a simulated or emulated drive keeps its data
//! between runs, and a test can look at, damage and reopen the "flash".
//!
//! It is an [`AsyncNandDriver`] (stateless I/O), put under the FTL by [`Cached`]:
//!
//! ```ignore
//! let nand = Cached::attach(FileNand::open_or_create("drive.img")?).await;
//! let ssd = Ssd::with_media(AnyMedia::other(Ftl::new(nand)), NvmeVersion::default());
//! ```
//!
//! The FTL on top does the translation, garbage collection and wear leveling, and its checkpoint and journal (`docs/POWER_SAFETY.md`) are stored in the
//! file like any other page, so the drive survives being closed and reopened; `Ftl::mount` finds its state again.  A flat file with no FTL (every logical
//! block at a fixed offset) is a different, simpler thing and is not built (`docs/MEDIA.md`).
//!
//! ## File layout
//!
//! ```text
//! 0               header (4096 B)  magic "SSDFNAN1", version, page size, spare size, pages per block, blocks, CRC-32
//! 4096            block table      8 B per block: program / erase count (u32), flags (bit 0 = bad), check byte
//! data_off        page slots       per page PAGE_SIZE data bytes + a 64 B record: magic, lba, seq, write group (id, index, count), CRC-32 over data and record
//! ```
//!
//! A slot of all zero bytes is an **erased** page (reads as all ones, like NAND).  A page is programmed with one write of data and record together.  A slot
//! that is not all zero but whose record does not check out is a **torn** page (a program cut short): `read` returns `Uncorrectable`, `read_oob` reports
//! `torn`, the FTL skips it at mount.  Erase writes zeros over the block's slots and bumps its count.  There are no read errors to correct: the file does
//! not flip bits (`corrected_bits` is always 0).
//!
//! ## Durability
//!
//! [`SyncPolicy`] says when the file is flushed to the disk (`File::sync_data`): never (the host's cache decides), after every erase, or after every
//! operation.  `sync()` flushes now.  Without a sync, a crash of the *host* can lose or tear what the drive thought was on flash; a crash of only the
//! process cannot (the writes are in the host's cache).  Single opener: nothing locks the file against a second process.
//!
//! Timing: the operations complete in the time the file takes, which the simulated clock does not see.

use std::fs::{File, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::Path;
use std::string::String;
use std::vec;
use std::vec::Vec;

use crate::config::*;
use crate::nand::{NandStatus, Oob, PAGE_MD_MAX};
use crate::nand_async::{AsyncNandDriver, ReadOutcome};
use crate::util::crc::crc32_parts;

const MAGIC: &[u8; 8] = b"SSDFNAN1";
const VERSION: u32 = 1;
const HEADER: u64 = 4096;
/// Spare bytes of a slot: the 32-byte record, then the page's metadata (`PAGE_MD_MAX` bytes; its length is record byte 24).
const SPARE: usize = 32 + PAGE_MD_MAX;
/// Where the metadata starts in the spare area.
const MD_OFF: usize = 32;
const SLOT: usize = PAGE_SIZE + SPARE;
const REC_MAGIC: u32 = 0x4650_4731; // "FPG1"
const TABLE_BYTES: u64 = ((TOTAL_BLOCKS * 8) as u64).div_ceil(4096) * 4096;
const DATA_OFF: u64 = HEADER + TABLE_BYTES;

/// When the file is flushed to the disk.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SyncPolicy {
    Never,
    OnErase,
    EveryOp,
}

#[derive(Debug)]
#[non_exhaustive]
pub enum FileNandError {
    Io(String),
    /// The file is not a drive image of this firmware, or was made for another geometry (`config.rs`): what it says is in the message.
    Format(String),
    /// `open` of a file that does not exist.
    Missing,
}

impl core::fmt::Display for FileNandError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            FileNandError::Io(m) => write!(f, "drive image I/O failed: {m}"),
            FileNandError::Format(m) => write!(f, "not a drive image of this firmware: {m}"),
            FileNandError::Missing => f.write_str("drive image does not exist"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for FileNandError {}

impl From<std::io::Error> for FileNandError {
    fn from(e: std::io::Error) -> Self {
        if e.kind() == std::io::ErrorKind::NotFound {
            FileNandError::Missing
        } else {
            FileNandError::Io(std::format!("{e}"))
        }
    }
}

/// Counters of the file operations.
#[derive(Clone, Copy, Default, Debug)]
pub struct FileStats {
    pub reads: u64,
    pub programs: u64,
    pub erases: u64,
    pub syncs: u64,
    pub torn_pages_seen: u64,
}

pub struct FileNand {
    f: File,
    table: Vec<(u32, bool)>, // program / erase count, bad
    endurance: u32,
    policy: SyncPolicy,
    slot: Vec<u8>,
    /// The page whose slot `slot` holds (after a read), for `page_md`.
    slot_ppn: Option<u32>,
    /// Metadata for the next program.
    pending_md: Option<([u8; PAGE_MD_MAX], u8)>,
    md_size: usize,
    pub stats: FileStats,
}

fn crc(parts: &[&[u8]]) -> u32 {
    crc32_parts(parts)
}

fn entry_check(b: &[u8]) -> u8 {
    b[0] ^ b[1] ^ b[2] ^ b[3] ^ b[4] ^ 0x5A
}

impl FileNand {
    /// Open an existing drive image.
    pub fn open(path: impl AsRef<Path>) -> Result<Self, FileNandError> {
        let f = OpenOptions::new().read(true).write(true).open(path)?;
        Self::from_file(f)
    }

    /// Create a new, erased drive image (an existing file is replaced).
    pub fn create(path: impl AsRef<Path>) -> Result<Self, FileNandError> {
        let mut f = OpenOptions::new().read(true).write(true).create(true).truncate(true).open(path)?;
        let mut h = [0u8; 4096];
        h[0..8].copy_from_slice(MAGIC);
        h[8..12].copy_from_slice(&VERSION.to_le_bytes());
        h[12..16].copy_from_slice(&(PAGE_SIZE as u32).to_le_bytes());
        h[16..20].copy_from_slice(&(SPARE as u32).to_le_bytes());
        h[20..24].copy_from_slice(&(PAGES_PER_BLOCK as u32).to_le_bytes());
        h[24..28].copy_from_slice(&(TOTAL_BLOCKS as u32).to_le_bytes());
        let c = crc(&[&h[..28]]);
        h[28..32].copy_from_slice(&c.to_le_bytes());
        f.write_all(&h)?;
        f.set_len(DATA_OFF + (TOTAL_PAGES * SLOT) as u64)?; // sparse: zero bytes are erased pages
        Self::from_file(f)
    }

    /// `open`, or `create` if the file is not there.
    pub fn open_or_create(path: impl AsRef<Path>) -> Result<Self, FileNandError> {
        match Self::open(path.as_ref()) {
            Err(FileNandError::Missing) => Self::create(path),
            r => r,
        }
    }

    fn from_file(mut f: File) -> Result<Self, FileNandError> {
        let mut h = [0u8; 4096];
        f.seek(SeekFrom::Start(0))?;
        f.read_exact(&mut h).map_err(|_| FileNandError::Format("shorter than a header".into()))?;
        if &h[0..8] != MAGIC {
            return Err(FileNandError::Format("not a drive image (bad magic)".into()));
        }
        if u32::from_le_bytes([h[28], h[29], h[30], h[31]]) != crc(&[&h[..28]]) {
            return Err(FileNandError::Format("header CRC".into()));
        }
        let g = |o: usize| u32::from_le_bytes([h[o], h[o + 1], h[o + 2], h[o + 3]]) as usize;
        if g(8) != VERSION as usize {
            return Err(FileNandError::Format(std::format!("version {} (this firmware writes {VERSION})", g(8))));
        }
        let (ps, sp, ppb, tb) = (g(12), g(16), g(20), g(24));
        if (ps, sp, ppb, tb) != (PAGE_SIZE, SPARE, PAGES_PER_BLOCK, TOTAL_BLOCKS) {
            return Err(FileNandError::Format(std::format!(
                "geometry: the image has page {ps} B, spare {sp} B, {ppb} pages per block, {tb} blocks; this build has {PAGE_SIZE}, {SPARE}, {PAGES_PER_BLOCK}, {TOTAL_BLOCKS}"
            )));
        }
        let need = DATA_OFF + (TOTAL_PAGES * SLOT) as u64;
        if f.metadata()?.len() < need {
            return Err(FileNandError::Format("file shorter than its geometry".into()));
        }
        let mut raw = vec![0u8; TOTAL_BLOCKS * 8];
        f.seek(SeekFrom::Start(HEADER))?;
        f.read_exact(&mut raw)?;
        let table = raw
            .chunks(8)
            .map(|e| {
                if e.iter().all(|&b| b == 0) || entry_check(&e[..5]) != e[5] {
                    (0, false) // fresh, or a torn entry: the count restarts, the block is not condemned for it
                } else {
                    (u32::from_le_bytes([e[0], e[1], e[2], e[3]]), e[4] & 1 != 0)
                }
            })
            .collect();
        Ok(FileNand { f, table, endurance: PE_ENDURANCE, policy: SyncPolicy::OnErase, slot: vec![0; SLOT], slot_ppn: None, pending_md: None, md_size: 0, stats: FileStats::default() })
    }

    pub fn set_sync_policy(&mut self, p: SyncPolicy) {
        self.policy = p;
    }

    /// Flush the file to the disk now.
    pub fn sync(&mut self) -> Result<(), FileNandError> {
        self.f.sync_data()?;
        self.stats.syncs += 1;
        Ok(())
    }

    /// The raw bytes of page `ppn`'s slot (data and record), for tests that look at or damage the image.
    pub fn slot_offset(ppn: u32) -> u64 {
        DATA_OFF + ppn as u64 * SLOT as u64
    }

    /// Write `bytes` into the file at `offset` (tests: damage the flash).
    pub fn poke(&mut self, offset: u64, bytes: &[u8]) -> Result<(), FileNandError> {
        self.f.seek(SeekFrom::Start(offset))?;
        self.f.write_all(bytes)?;
        Ok(())
    }

    fn after_op(&mut self, erase: bool) {
        let now = match self.policy {
            SyncPolicy::Never => false,
            SyncPolicy::OnErase => erase,
            SyncPolicy::EveryOp => true,
        };
        if now {
            let _ = self.sync();
        }
    }

    fn write_entry(&mut self, gb: usize) -> std::io::Result<()> {
        let (pe, bad) = self.table[gb];
        let mut e = [0u8; 8];
        e[..4].copy_from_slice(&pe.to_le_bytes());
        e[4] = bad as u8;
        e[5] = entry_check(&e[..5]);
        self.f.seek(SeekFrom::Start(HEADER + gb as u64 * 8))?;
        self.f.write_all(&e)
    }

    /// Read page `ppn`'s slot into `self.slot`; `true` if it is erased (all zero).
    fn load_slot(&mut self, ppn: u32) -> std::io::Result<bool> {
        self.slot_ppn = None;
        self.f.seek(SeekFrom::Start(Self::slot_offset(ppn)))?;
        self.f.read_exact(&mut self.slot)?;
        self.slot_ppn = Some(ppn);
        Ok(self.slot.iter().all(|&b| b == 0))
    }

    /// The record of the loaded slot: `Some(oob)` if it checks out.
    fn check_slot(&self) -> Option<Oob> {
        let r = &self.slot[PAGE_SIZE..];
        let m = u32::from_le_bytes([r[0], r[1], r[2], r[3]]);
        let stored = u32::from_le_bytes([r[28], r[29], r[30], r[31]]);
        let md_len = usize::from(r[24]);
        if m != REC_MAGIC || md_len > PAGE_MD_MAX || stored != crc(&[&self.slot[..PAGE_SIZE], &r[..28], &r[MD_OFF..MD_OFF + md_len]]) {
            return None;
        }
        let mut seq = [0u8; 8];
        seq.copy_from_slice(&r[8..16]);
        Some(Oob {
            lba: u32::from_le_bytes([r[4], r[5], r[6], r[7]]),
            seq: u64::from_le_bytes(seq),
            programmed: true,
            torn: false,
            grp: u32::from_le_bytes([r[16], r[17], r[18], r[19]]),
            grp_idx: u16::from_le_bytes([r[20], r[21]]),
            grp_n: u16::from_le_bytes([r[22], r[23]]),
            md_len: md_len as u8,
        })
    }
}

#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
impl AsyncNandDriver for FileNand {
    fn kind(&self) -> &'static str {
        "NAND image in a host file"
    }
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadOutcome {
        self.stats.reads += 1;
        let Ok(erased) = self.load_slot(ppn) else {
            return ReadOutcome { status: NandStatus::Uncorrectable, corrected_bits: 0 };
        };
        if erased {
            buf[..PAGE_SIZE].fill(0xFF);
            return ReadOutcome { status: NandStatus::Ok, corrected_bits: 0 };
        }
        if self.check_slot().is_none() {
            self.stats.torn_pages_seen += 1;
            buf[..PAGE_SIZE].fill(0);
            return ReadOutcome { status: NandStatus::Uncorrectable, corrected_bits: 0 };
        }
        buf[..PAGE_SIZE].copy_from_slice(&self.slot[..PAGE_SIZE]);
        ReadOutcome { status: NandStatus::Ok, corrected_bits: 0 }
    }

    async fn program(&mut self, ppn: u32, data: &[u8], oob: Oob) -> NandStatus {
        self.slot[..PAGE_SIZE].copy_from_slice(&data[..PAGE_SIZE]);
        let r = &mut self.slot[PAGE_SIZE..];
        r.fill(0);
        r[0..4].copy_from_slice(&REC_MAGIC.to_le_bytes());
        r[4..8].copy_from_slice(&oob.lba.to_le_bytes());
        r[8..16].copy_from_slice(&oob.seq.to_le_bytes());
        r[16..20].copy_from_slice(&oob.grp.to_le_bytes());
        r[20..22].copy_from_slice(&oob.grp_idx.to_le_bytes());
        r[22..24].copy_from_slice(&oob.grp_n.to_le_bytes());
        // the metadata, in the same slot write as the data: both or neither survive a crash
        if let Some((b, n)) = self.pending_md.take() {
            let n = usize::from(n).min(self.md_size);
            r[24] = n as u8;
            r[MD_OFF..MD_OFF + n].copy_from_slice(&b[..n]);
        }
        let n = usize::from(self.slot[PAGE_SIZE + 24]);
        let c = crc(&[&self.slot[..PAGE_SIZE], &self.slot[PAGE_SIZE..PAGE_SIZE + 28], &self.slot[PAGE_SIZE + MD_OFF..PAGE_SIZE + MD_OFF + n]]);
        self.slot[PAGE_SIZE + 28..PAGE_SIZE + 32].copy_from_slice(&c.to_le_bytes());
        let ok = self.f.seek(SeekFrom::Start(Self::slot_offset(ppn))).and_then(|_| self.f.write_all(&self.slot)).is_ok();
        self.stats.programs += 1;
        self.after_op(false);
        if ok {
            NandStatus::Ok
        } else {
            NandStatus::ProgramFail
        }
    }

    async fn erase(&mut self, gb: usize) -> NandStatus {
        if self.table[gb].1 {
            return NandStatus::BadBlock;
        }
        self.table[gb].0 += 1;
        self.stats.erases += 1;
        let worn = self.table[gb].0 > self.endurance;
        if worn {
            self.table[gb].1 = true;
        }
        let zeros = vec![0u8; SLOT * PAGES_PER_BLOCK];
        let ok = self.f.seek(SeekFrom::Start(Self::slot_offset((gb * PAGES_PER_BLOCK) as u32))).and_then(|_| self.f.write_all(&zeros)).and_then(|_| self.write_entry(gb)).is_ok();
        self.after_op(true);
        if worn || !ok {
            NandStatus::EraseFail
        } else {
            NandStatus::Ok
        }
    }

    fn md_capacity(&self) -> usize {
        PAGE_MD_MAX
    }
    fn set_md_size(&mut self, ms: usize) {
        self.md_size = ms.min(PAGE_MD_MAX); // the slot always has room for the most; the size only limits what is stored
    }
    fn md_size(&self) -> usize {
        self.md_size
    }
    fn md_next_program(&mut self, md: &[u8]) {
        let n = md.len().min(PAGE_MD_MAX);
        let mut b = [0u8; PAGE_MD_MAX];
        b[..n].copy_from_slice(&md[..n]);
        self.pending_md = Some((b, n as u8));
    }
    fn page_md(&mut self, ppn: u32, out: &mut [u8]) -> usize {
        // the slot of the last read: the metadata came with its data
        if self.slot_ppn != Some(ppn) || self.check_slot().is_none() {
            return 0;
        }
        let r = &self.slot[PAGE_SIZE..];
        let n = usize::from(r[24]).min(self.md_size).min(out.len());
        out[..n].copy_from_slice(&r[MD_OFF..MD_OFF + n]);
        n
    }
    async fn read_oob(&mut self, ppn: u32) -> Option<Oob> {
        match self.load_slot(ppn) {
            Ok(true) => None,
            Ok(false) => Some(self.check_slot().unwrap_or(Oob { programmed: true, torn: true, ..Oob::default() })),
            Err(_) => Some(Oob { programmed: true, torn: true, ..Oob::default() }),
        }
    }

    async fn block_state(&mut self, gb: usize) -> (bool, u32) {
        (self.table[gb].1, self.table[gb].0)
    }

    fn set_endurance(&mut self, pe_cycles: u32) {
        self.endurance = pe_cycles;
    }
}
