//! Bad-block table (BBT): factory and grown bad blocks of a NAND array.
//!
//! **What this is.**  [`BbtNand<N>`] wraps any [`NandDriver`] and gives the FTL above it the bad-block knowledge a NAND controller has:
//!
//! * **Factory bad blocks** are found once, by reading the *marker byte* of every block (on real flash: byte 0 of the spare area of the first and
//!   last page; anything other than `0xFF` marks a bad block, and the marker must never be erased: a block marked bad at the factory is not
//!   erased, ever).  The driver reports it with [`NandDriver::block_marker`].
//! * The result is a **table** with one byte per block (`0` good, `1` factory bad, `2` grown bad, `3` reserved for the table itself), written into
//!   two reserved blocks (the last two good blocks of die 0) as a log of table pages: each page carries a signature, a version, the CRC-32 and the
//!   table.  An update appends a page with the next version; when a block is full the *other* block is erased and the table continues there, so
//!   the newest valid version is always on the flash (ping-pong).  A torn page fails its CRC (or is flagged torn) and the previous version wins.
//! * At the next start the table is **read, not rebuilt**: the markers of the whole array are not scanned again (a scan costs two page reads per
//!   block; the table costs the search for the reserved blocks and one page read).
//! * **Grown bad blocks** (a block the FTL retires after a program failure, or that fails an erase) are recorded with
//!   [`NandDriver::mark_block_bad`]: the table is updated and rewritten, and the marker is written into the block so a rebuilt table agrees.
//! * An **erase of a block the table lists as bad is refused** without touching the flash.
//! * [`BbtNand::attach`] fails with [`BbtError::TooManyBad`] when a die keeps fewer than [`MIN_GOOD_PERCENT`] percent good blocks, and with
//!   [`BbtError::NoTableBlocks`] when there is no room for the table.
//!
//! The FTL sees the reserved table blocks as bad blocks (they are not available to it); [`BbtStats`] reports them apart.
//!
//! **Tested only on the simulated array** (`Nand`, which models the marker byte and power-cut tearing).  Real parts differ: the marker position
//! (first page, last page, or both; some vendors use page 1), the pattern ("0x00 in the first byte", "not 0xFF in the first two bytes"), blocks that
//! are bad in one plane only (multi-plane operation then loses the pair), and the rule that block 0 of a die is guaranteed good, which this code does
//! not rely on.  Markers read through the controller's ECC can look bad when the spare area is not protected: the table, not the marker, is the
//! authority after the first scan.

use alloc::vec;
use alloc::vec::Vec;

use crate::config::*;
use crate::nand::{NandStats, NandStatus, Oob, PowerCutReport, ReadResult};
use crate::nand_driver::NandDriver;

/// `lba` value of the out-of-band record of a table page (the FTL's own metadata uses `0xFFFF_FF00..`).
pub const BBT_LBA: u32 = 0xFFFF_FE00;
const MAGIC: u32 = 0x3154_4242; // "BBT1"
const HDR: usize = 16;
/// Blocks (counted from the end of die 0) searched for the table at start-up.
const SEARCH: usize = 8;
/// A die must keep at least this share of good blocks.
pub const MIN_GOOD_PERCENT: usize = 75;

pub const GOOD: u8 = 0;
pub const FACTORY: u8 = 1;
pub const GROWN: u8 = 2;
pub const RESERVED: u8 = 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum BbtError {
    /// A die has too few good blocks left.
    TooManyBad { die: usize, good: usize },
    /// No two good blocks for the table (at the end of die 0).
    NoTableBlocks,
    /// The flash failed while writing the table.
    Io,
}

impl core::fmt::Display for BbtError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            BbtError::TooManyBad { die, good } => write!(f, "die {die} has only {good} good blocks left"),
            BbtError::NoTableBlocks => f.write_str("no two good blocks for the bad block table"),
            BbtError::Io => f.write_str("flash failed while writing the bad block table"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for BbtError {}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BbtStats {
    pub factory_bad: u32,
    pub grown_bad: u32,
    /// Blocks holding the table.
    pub reserved: u32,
    /// The table was read from flash at attach (otherwise the markers were scanned).
    pub loaded: bool,
    /// Blocks whose marker was read by the scan at attach.
    pub markers_scanned: u32,
    /// Version of the table in use, table pages written since attach, and table page writes that failed.
    pub version: u32,
    pub table_writes: u32,
    pub table_write_failures: u32,
    /// Erases refused because the table lists the block as bad.
    pub erases_refused: u32,
}

#[derive(Debug)]
pub struct BbtNand<N: NandDriver> {
    pub inner: N,
    tab: Vec<u8>,
    /// The two table blocks and the one being appended to: (index into `blocks`, next page).
    blocks: [usize; 2],
    cur: (usize, usize),
    version: u32,
    pub bbt: BbtStats,
    view: NandStats,
}

fn crc(b: &[u8]) -> u32 {
    crate::util::crc::crc32_parts(&[b])
}

impl<N: NandDriver> BbtNand<N> {
    /// Attach to `inner`: read the table, or scan the markers of every block and write a new table.
    pub async fn attach(inner: N) -> Result<Self, BbtError> {
        let mut s = BbtNand { inner, tab: vec![GOOD; TOTAL_BLOCKS], blocks: [0; 2], cur: (0, 0), version: 0, bbt: BbtStats::default(), view: NandStats::default() };
        if s.load().await {
            s.bbt.loaded = true;
        } else {
            s.scan_and_create().await?;
        }
        s.finish_counts();
        Ok(s)
    }

    /// The table blocks are the last good blocks of die 0 (by marker); find the newest valid table page in them.
    async fn load(&mut self) -> bool {
        let mut cands = Vec::new();
        for gb in (0..BLOCKS_PER_DIE.min(TOTAL_BLOCKS)).rev().take(SEARCH) {
            let o = *self.inner.oob(ppn(gb, 0));
            if o.programmed && o.lba == BBT_LBA {
                cands.push(gb);
            }
        }
        let mut best: Option<(u32, Vec<u8>)> = None;
        let mut buf = vec![0u8; PAGE_SIZE];
        for &gb in &cands {
            for p in 0..self.inner.next_page(gb) {
                let o = *self.inner.oob(ppn(gb, p));
                if !o.programmed || o.torn || o.lba != BBT_LBA {
                    continue;
                }
                self.inner.peek(ppn(gb, p), &mut buf).await;
                if let Some((v, tab)) = parse(&buf) {
                    if best.as_ref().is_none_or(|(bv, _)| v > *bv) {
                        best = Some((v, tab));
                    }
                }
            }
        }
        let Some((v, tab)) = best else { return false };
        // the two reserved blocks are the ones the table marks `RESERVED`
        let res: Vec<usize> = (0..TOTAL_BLOCKS).filter(|&g| tab[g] == RESERVED).collect();
        if res.len() != 2 {
            return false;
        }
        self.tab = tab;
        self.blocks = [res[0], res[1]];
        self.version = v;
        // append to the block holding the newest version, after its last page
        let at = cands.iter().copied().find(|&gb| self.newest_in(gb) == Some(v)).unwrap_or(res[0]);
        let idx = usize::from(at == self.blocks[1]);
        self.cur = (idx, self.inner.next_page(at));
        true
    }

    fn newest_in(&self, gb: usize) -> Option<u32> {
        let mut v = None;
        for p in 0..self.inner.next_page(gb) {
            let o = self.inner.oob(ppn(gb, p));
            if o.programmed && !o.torn && o.lba == BBT_LBA {
                v = Some(v.map_or(o.seq as u32, |x: u32| x.max(o.seq as u32)));
            }
        }
        v
    }

    async fn scan_and_create(&mut self) -> Result<(), BbtError> {
        for gb in 0..TOTAL_BLOCKS {
            self.bbt.markers_scanned += 1;
            self.tab[gb] = if self.inner.block_marker(gb) != 0xFF { FACTORY } else { GOOD };
        }
        // enough good blocks everywhere?
        for die in 0..NUM_DIES {
            let good = (die * BLOCKS_PER_DIE..(die + 1) * BLOCKS_PER_DIE).filter(|&g| self.tab[g] == GOOD).count();
            if good * 100 < BLOCKS_PER_DIE * MIN_GOOD_PERCENT {
                return Err(BbtError::TooManyBad { die, good });
            }
        }
        // the last two good blocks of die 0 hold the table
        let mut res = (0..BLOCKS_PER_DIE.min(TOTAL_BLOCKS)).rev().filter(|&g| self.tab[g] == GOOD);
        let (Some(a), Some(b)) = (res.next(), res.next()) else { return Err(BbtError::NoTableBlocks) };
        self.tab[a] = RESERVED;
        self.tab[b] = RESERVED;
        self.blocks = [a, b];
        for gb in [a, b] {
            if self.inner.erase(gb).await != NandStatus::Ok {
                return Err(BbtError::NoTableBlocks);
            }
        }
        self.cur = (0, 0);
        self.version = 0;
        self.persist().await
    }

    /// Append the table to the log (a new version).
    async fn persist(&mut self) -> Result<(), BbtError> {
        self.version += 1;
        let mut page = vec![0xFFu8; PAGE_SIZE];
        page[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        page[4..8].copy_from_slice(&self.version.to_le_bytes());
        page[8..12].copy_from_slice(&(TOTAL_BLOCKS as u32).to_le_bytes());
        page[HDR..HDR + TOTAL_BLOCKS].copy_from_slice(&self.tab);
        let c = crc(&page[HDR..HDR + TOTAL_BLOCKS]);
        page[12..16].copy_from_slice(&c.to_le_bytes());
        for _ in 0..6 {
            if self.cur.1 >= PAGES_PER_BLOCK {
                // the other block takes over: erase it (it holds only older versions), the full one keeps the newest until this page is written
                let other = 1 - self.cur.0;
                if self.inner.erase(self.blocks[other]).await != NandStatus::Ok {
                    self.bbt.table_write_failures += 1;
                    return Err(BbtError::Io);
                }
                self.cur = (other, 0);
            }
            let gb = self.blocks[self.cur.0];
            let st = self.inner.program(ppn(gb, self.cur.1), &page, BBT_LBA, u64::from(self.version)).await;
            self.cur.1 += 1;
            if st == NandStatus::Ok {
                self.bbt.table_writes += 1;
                return Ok(());
            }
            self.bbt.table_write_failures += 1; // a burnt page: the next one
        }
        Err(BbtError::Io)
    }

    fn finish_counts(&mut self) {
        let c = |v: u8| self.tab.iter().filter(|&&x| x == v).count() as u32;
        self.bbt.factory_bad = c(FACTORY);
        self.bbt.grown_bad = c(GROWN);
        self.bbt.reserved = c(RESERVED);
        self.bbt.version = self.version;
        self.view = self.inner.stats().clone();
        self.view.bad_blocks = self.tab.iter().filter(|&&x| x != GOOD).count() as u32;
    }

    /// The table: `GOOD`, `FACTORY`, `GROWN` or `RESERVED` for block `gb`.
    pub fn kind(&self, gb: usize) -> u8 {
        self.tab[gb]
    }

    /// Usable blocks (not bad, not reserved) of die `die`.
    pub fn good_in_die(&self, die: usize) -> usize {
        (die * BLOCKS_PER_DIE..(die + 1) * BLOCKS_PER_DIE).filter(|&g| self.tab[g] == GOOD).count()
    }

    /// Record a grown bad block and make the table durable.
    pub async fn record_grown(&mut self, gb: usize) -> Result<(), BbtError> {
        if self.tab[gb] != GOOD {
            return Ok(());
        }
        self.tab[gb] = GROWN;
        self.inner.mark_block_bad(gb).await;
        let r = self.persist().await;
        self.finish_counts();
        r
    }
}

fn ppn(gb: usize, page: usize) -> u32 {
    (gb * PAGES_PER_BLOCK + page) as u32
}

fn parse(b: &[u8]) -> Option<(u32, Vec<u8>)> {
    if b.len() < HDR + TOTAL_BLOCKS || crate::util::bytes::get_u32(b, 0) != MAGIC {
        return None;
    }
    let v = crate::util::bytes::get_u32(b, 4);
    if crate::util::bytes::get_u32(b, 8) as usize != TOTAL_BLOCKS {
        return None;
    }
    let tab = b[HDR..HDR + TOTAL_BLOCKS].to_vec();
    (crc(&tab) == crate::util::bytes::get_u32(b, 12) && tab.iter().all(|&x| x <= RESERVED)).then_some((v, tab))
}

impl<N: NandDriver> NandDriver for BbtNand<N> {
    fn kind(&self) -> &'static str {
        self.inner.kind()
    }
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadResult {
        self.inner.read(ppn, buf).await
    }
    async fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64) -> NandStatus {
        self.inner.program(ppn, data, lba, seq).await
    }
    async fn erase(&mut self, gb: usize) -> NandStatus {
        if self.tab[gb] != GOOD {
            self.bbt.erases_refused += 1;
            return NandStatus::BadBlock;
        }
        let st = self.inner.erase(gb).await;
        if st != NandStatus::Ok {
            // a block that cannot be erased any more: bad from now on, and the table says so
            let _ = self.record_grown(gb).await;
            self.finish_counts();
        }
        st
    }
    async fn peek(&mut self, ppn: u32, buf: &mut [u8]) {
        self.inner.peek(ppn, buf).await;
    }
    fn oob(&self, ppn: u32) -> &Oob {
        self.inner.oob(ppn)
    }
    fn is_bad(&self, gb: usize) -> bool {
        self.tab[gb] != GOOD
    }
    fn pe_cycles(&self, gb: usize) -> u32 {
        self.inner.pe_cycles(gb)
    }
    fn next_page(&self, gb: usize) -> usize {
        self.inner.next_page(gb)
    }
    fn stats(&self) -> &NandStats {
        &self.view
    }
    fn stats_reset(&mut self) {
        self.inner.stats_reset();
        self.finish_counts();
    }
    fn power_cut(&mut self) -> PowerCutReport {
        self.inner.power_cut()
    }
    fn arm_cut(&mut self, n: u32) {
        self.inner.arm_cut(n);
    }
    fn cut_gone(&self) -> bool {
        self.inner.cut_gone()
    }
    fn block_marker(&self, gb: usize) -> u8 {
        self.inner.block_marker(gb)
    }
    async fn mark_block_bad(&mut self, gb: usize) {
        let _ = self.record_grown(gb).await;
    }
    fn md_capacity(&self) -> usize {
        self.inner.md_capacity()
    }
    fn set_md_size(&mut self, ms: usize) {
        self.inner.set_md_size(ms);
    }
    fn md_size(&self) -> usize {
        self.inner.md_size()
    }
    fn md_next_program(&mut self, md: &[u8]) {
        self.inner.md_next_program(md);
    }
    fn page_md(&mut self, ppn: u32, out: &mut [u8]) -> usize {
        self.inner.page_md(ppn, out)
    }
    fn tag_next_program(&mut self, id: u32, idx: u16, n: u16) {
        self.inner.tag_next_program(id, idx, n);
    }
    fn inject_read_errors(&mut self, ppn: u32, bits: u16) {
        self.inner.inject_read_errors(ppn, bits);
    }
    fn inject_program_fail(&mut self, gb: usize) {
        self.inner.inject_program_fail(gb);
    }
    fn set_endurance(&mut self, pe: u32) {
        self.inner.set_endurance(pe);
    }
}
