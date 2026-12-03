//! A [`NandDriver`] over a NOR flash: the flash chip of a small board (RP2350: 4 to 16 MiB of QSPI flash) as the drive's media.
//!
//! NOR is not NAND (bytes can be programmed in 256 B pages, erase is in 4 KiB sectors, reads are random), so this is a *mapping*, not a
//! flash controller: it presents the geometry of `config.rs` (use the `size-tiny` set, `docs/PICO2.md`) and keeps the shape the FTL relies on
//! (erase a block, program its pages in order, an out-of-band record per page).
//!
//! ## Layout (per block, blocks back to back from `base`)
//!
//! ```text
//! PAGES_PER_BLOCK data sectors   one NAND page (4 KiB) = one flash sector, programmed once after the block's erase
//! OOB sectors                    ceil((PAGES_PER_BLOCK + 2) * 256 / 4096) sectors made of 256 B slots, each slot programmed once:
//!   slot 0                       header  { magic, pe cycles, crc }, written right after the erase
//!   slot 1 + p                   page p  { magic, lba, seq, crc }, written after the page's data (the commit record)
//!   last slot                    bad marker { magic }
//! ```
//!
//! A slot is a whole flash page so nothing is ever programmed twice (some parts do not allow it).  A page counts as programmed only if its
//! record has a valid CRC, so a power cut during the data write leaves the page unprogrammed.  A cut during the record write or the erase
//! is handled in [`NorNand::open`]: a block without a valid header is erased again (its program / erase count restarts at 0), and the page
//! after the last committed one is skipped when its data sector is not blank.
//!
//! The RAM cache holds one `Oob` (16 B), the bad flag and the program / erase count per block; `open` rebuilds it by reading the OOB
//! sectors (and one data sector per block), so mounting costs `TOTAL_BLOCKS * OOB sectors` flash reads.
//!
//! Timing: the flash is blocking (the CPU is stalled during a program or erase, and on the RP chips XIP is interrupted too), so the
//! completion time returned is simply the clock after the operation.  No ECC: NOR does not need it, `corrected_bits` is always 0.

use alloc::vec;
use alloc::vec::Vec;

use crate::config::*;
use crate::fwupdate::crc32;
use crate::nand::{NandStats, NandStatus, Oob, ReadResult};
use crate::nand_driver::NandDriver;

/// A blocking NOR flash (what `embedded_storage::nor_flash::NorFlash` is, with the sizes as constants).
pub trait BlockingNor {
    /// Program page: `write` offsets and lengths are multiples of this.
    const WRITE_SIZE: usize = 256;
    /// Erase sector: a multiple of 4096, and `erase` ranges are aligned to it.
    const ERASE_SIZE: usize = 4096;
    /// The chip's own program unit (`WRITE_SIZE` may be raised above it for the media): what a region used as the NOR record log
    /// reports (`flash_part::NorPart`), so records are not padded to whole pages.
    const RAW_WRITE_SIZE: usize = Self::WRITE_SIZE;
    fn capacity(&self) -> usize;
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NorFail>;
    fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail>;
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail>;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NorFail;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OpenError {
    /// The flash is too small for the geometry.
    TooSmall,
    /// No valid header on any block: use [`NorNand::format`].
    Blank,
    Io,
}

const SLOT: usize = 256;
const MAGIC_HDR: u32 = 0x4E4F_5231; // "NOR1"
const MAGIC_OOB: u32 = 0x4F4F_4231;
const MAGIC_BAD: u32 = 0x4241_4442;
const SECTOR: usize = 4096;
const OOB_SLOTS: usize = PAGES_PER_BLOCK + 2;
const OOB_SECTORS: usize = (OOB_SLOTS * SLOT).div_ceil(SECTOR);
const BLOCK_SECTORS: usize = PAGES_PER_BLOCK + OOB_SECTORS;
const BLOCK_BYTES: usize = BLOCK_SECTORS * SECTOR;
/// Flash bytes the geometry needs.
pub const NOR_NAND_BYTES: usize = TOTAL_BLOCKS * BLOCK_BYTES;
const _: () = assert!(PAGE_SIZE == SECTOR, "one NAND page is one flash sector");

fn put(b: &mut [u8], o: usize, v: u32) {
    b[o..o + 4].copy_from_slice(&v.to_le_bytes());
}
fn get(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

pub struct NorNand<F: BlockingNor> {
    nor: F,
    base: u32,
    oob: Vec<Oob>,
    bad: Vec<bool>,
    pe: Vec<u32>,
    next: Vec<u16>,
    endurance: u32,
    stats: NandStats,
}

impl<F: BlockingNor> NorNand<F> {
    fn blank(nor: F, base: u32) -> Self {
        NorNand {
            nor,
            base,
            oob: vec![Oob::default(); TOTAL_PAGES],
            bad: vec![false; TOTAL_BLOCKS],
            pe: vec![0; TOTAL_BLOCKS],
            next: vec![0; TOTAL_BLOCKS],
            endurance: 100_000,
            stats: NandStats::default(),
        }
    }

    fn check(nor: &F, base: u32) -> Result<(), OpenError> {
        assert!(F::ERASE_SIZE % SECTOR == 0 && F::WRITE_SIZE <= SLOT && SLOT % F::WRITE_SIZE == 0);
        if base as usize % F::ERASE_SIZE != 0 {
            return Err(OpenError::TooSmall);
        }
        if base as usize + NOR_NAND_BYTES > nor.capacity() {
            return Err(OpenError::TooSmall);
        }
        Ok(())
    }

    fn blk_addr(&self, gb: usize) -> u32 {
        self.base + (gb * BLOCK_BYTES) as u32
    }
    fn slot_addr(&self, gb: usize, slot: usize) -> u32 {
        self.blk_addr(gb) + (PAGES_PER_BLOCK * SECTOR + slot * SLOT) as u32
    }
    fn data_addr(&self, ppn: u32) -> u32 {
        let (gb, p) = (ppn as usize / PAGES_PER_BLOCK, ppn as usize % PAGES_PER_BLOCK);
        self.blk_addr(gb) + (p * SECTOR) as u32
    }

    fn write_slot(&mut self, gb: usize, slot: usize, rec: &[u8; SLOT]) -> Result<(), NorFail> {
        let a = self.slot_addr(gb, slot);
        self.nor.write(a, rec)
    }

    fn write_header(&mut self, gb: usize, pe: u32) -> Result<(), NorFail> {
        let mut r = [0xFFu8; SLOT];
        put(&mut r, 0, MAGIC_HDR);
        put(&mut r, 4, pe);
        let c = crc32(&r[..8]);
        put(&mut r, 8, c);
        self.write_slot(gb, 0, &r)
    }

    /// Erase every block and write the headers.  Destroys the drive's contents.
    pub fn format(nor: F, base: u32) -> Result<Self, OpenError> {
        Self::check(&nor, base)?;
        let mut s = Self::blank(nor, base);
        for gb in 0..TOTAL_BLOCKS {
            s.erase_block(gb).map_err(|_| OpenError::Io)?;
            s.write_header(gb, 0).map_err(|_| OpenError::Io)?;
        }
        Ok(s)
    }

    /// Mount: rebuild the RAM cache from the flash.  `Blank` if no block has a header (a new chip).
    pub fn open(nor: F, base: u32) -> Result<Self, OpenError> {
        Self::check(&nor, base)?;
        let mut s = Self::blank(nor, base);
        let mut headers = 0usize;
        let mut oobs = vec![0u8; OOB_SECTORS * SECTOR];
        let mut sec = vec![0u8; SECTOR];
        for gb in 0..TOTAL_BLOCKS {
            let a = s.slot_addr(gb, 0);
            s.nor.read(a, &mut oobs).map_err(|_| OpenError::Io)?;
            let rec = |i: usize| &oobs[i * SLOT..(i + 1) * SLOT];
            if get(rec(OOB_SLOTS - 1), 0) == MAGIC_BAD {
                s.bad[gb] = true;
                s.stats.bad_blocks += 1;
                continue;
            }
            let h = rec(0);
            if get(h, 0) != MAGIC_HDR || crc32(&h[..8]) != get(h, 8) {
                // torn erase, or never formatted: erase again (the count is lost)
                s.erase_block(gb).map_err(|_| OpenError::Io)?;
                s.write_header(gb, 0).map_err(|_| OpenError::Io)?;
                continue;
            }
            headers += 1;
            s.pe[gb] = get(h, 4);
            let mut last = None;
            for p in 0..PAGES_PER_BLOCK {
                let r = rec(1 + p);
                if get(r, 0) == MAGIC_OOB && crc32(&r[..16]) == get(r, 16) {
                    let lba = get(r, 4);
                    let seq = get(r, 8) as u64 | (get(r, 12) as u64) << 32;
                    s.oob[gb * PAGES_PER_BLOCK + p] = Oob { lba, seq, programmed: true, ..Oob::default() };
                    last = Some(p);
                }
            }
            let mut nx = last.map_or(0, |p| p + 1);
            // a torn program: data written, record not
            if nx < PAGES_PER_BLOCK {
                let a = s.data_addr((gb * PAGES_PER_BLOCK + nx) as u32);
                s.nor.read(a, &mut sec).map_err(|_| OpenError::Io)?;
                if sec.iter().any(|&b| b != 0xFF) {
                    nx += 1;
                }
            }
            s.next[gb] = nx as u16;
        }
        if headers == 0 && s.stats.bad_blocks == 0 {
            return Err(OpenError::Blank);
        }
        Ok(s)
    }

    pub fn into_flash(self) -> F {
        self.nor
    }

    /// Erase a block, the OOB sectors first: a power cut then leaves either the old block intact or no valid header (so `open` erases it again),
    /// never a valid header and records over erased data.
    fn erase_block(&mut self, gb: usize) -> Result<(), NorFail> {
        let a = self.blk_addr(gb);
        let mid = a + (PAGES_PER_BLOCK * SECTOR) as u32;
        self.nor.erase(mid, a + BLOCK_BYTES as u32)?;
        self.nor.erase(a, mid)
    }

    fn mark_bad(&mut self, gb: usize) {
        if !self.bad[gb] {
            self.bad[gb] = true;
            self.stats.bad_blocks += 1;
        }
        let mut r = [0xFFu8; SLOT];
        put(&mut r, 0, MAGIC_BAD);
        let _ = self.write_slot(gb, OOB_SLOTS - 1, &r);
    }
}

impl<F: BlockingNor> NandDriver for NorNand<F> {
    fn kind(&self) -> &'static str {
        "NOR flash used as NAND"
    }
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadResult {
        let gb = ppn as usize / PAGES_PER_BLOCK;
        self.stats.page_senses += 1;
        let a = self.data_addr(ppn);
        let st = if self.bad[gb] {
            NandStatus::BadBlock
        } else if self.nor.read(a, &mut buf[..PAGE_SIZE]).is_ok() {
            NandStatus::Ok
        } else {
            self.stats.uncorrectable += 1;
            NandStatus::Uncorrectable
        };
        ReadResult { status: st, corrected_bits: 0 }
    }

    async fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64) -> NandStatus {
        let (gb, p) = (ppn as usize / PAGES_PER_BLOCK, ppn as usize % PAGES_PER_BLOCK);
        if self.bad[gb] {
            return NandStatus::BadBlock;
        }
        if p != self.next[gb] as usize {
            return NandStatus::ProgramFail;
        }
        self.stats.page_progs += 1;
        self.next[gb] += 1; // a failed program burns the page as well
        let a = self.data_addr(ppn);
        let mut r = [0xFFu8; SLOT];
        put(&mut r, 0, MAGIC_OOB);
        put(&mut r, 4, lba);
        put(&mut r, 8, seq as u32);
        put(&mut r, 12, (seq >> 32) as u32);
        let c = crc32(&r[..16]);
        put(&mut r, 16, c);
        let ok = self.nor.write(a, &data[..PAGE_SIZE]).is_ok() && self.write_slot(gb, 1 + p, &r).is_ok();
        if !ok {
            self.stats.program_fails += 1;
            return NandStatus::ProgramFail;
        }
        self.oob[ppn as usize] = Oob { lba, seq, programmed: true, ..Oob::default() };
        NandStatus::Ok
    }

    async fn erase(&mut self, gb: usize) -> NandStatus {
        if self.bad[gb] {
            return NandStatus::BadBlock;
        }
        if self.pe[gb] >= self.endurance {
            self.mark_bad(gb);
            self.stats.erase_fails += 1;
            return NandStatus::EraseFail;
        }
        let n = self.pe[gb] + 1;
        let ok = self.erase_block(gb).is_ok() && self.write_header(gb, n).is_ok();
        if !ok {
            self.mark_bad(gb);
            self.stats.erase_fails += 1;
            return NandStatus::EraseFail;
        }
        self.stats.block_erases += 1;
        self.pe[gb] = n;
        self.next[gb] = 0;
        for o in &mut self.oob[gb * PAGES_PER_BLOCK..(gb + 1) * PAGES_PER_BLOCK] {
            *o = Oob::default();
        }
        NandStatus::Ok
    }

    async fn peek(&mut self, ppn: u32, buf: &mut [u8]) {
        let a = self.data_addr(ppn);
        if self.nor.read(a, &mut buf[..PAGE_SIZE]).is_err() {
            buf[..PAGE_SIZE].fill(0xFF);
        }
    }
    fn oob(&self, ppn: u32) -> &Oob {
        &self.oob[ppn as usize]
    }
    fn is_bad(&self, gb: usize) -> bool {
        self.bad[gb]
    }
    fn pe_cycles(&self, gb: usize) -> u32 {
        self.pe[gb]
    }
    fn next_page(&self, gb: usize) -> usize {
        self.next[gb] as usize
    }
    fn stats(&self) -> &NandStats {
        &self.stats
    }
    fn stats_reset(&mut self) {
        let bad = self.stats.bad_blocks;
        self.stats = NandStats { bad_blocks: bad, ..Default::default() };
    }
    fn set_endurance(&mut self, pe_cycles: u32) {
        self.endurance = pe_cycles;
    }
}

/// Adapter for `embedded_storage_async::nor_flash::NorFlash` (the Embassy HAL flash drivers, e.g. `embassy_rp::flash::Flash`).
///
/// The driver interface is synchronous, so each flash call is run to completion with `embassy_futures::block_on`, which polls in a loop.
/// That is right for flash whose async methods just call the blocking ones (embassy-rp: the program / erase runs from RAM with the
/// other core paused and interrupts off anyway) and wasteful for a DMA or interrupt driven flash (it works, but the executor is held
/// for the duration).  Written from memory of the crate's API; compiled only against a stand-in.
#[cfg(feature = "embedded-storage")]
pub struct EmbeddedBlocking<T>(pub T);

/// A HAL's blocking flash (`embedded_storage::nor_flash::NorFlash`, e.g. embassy-rp's `Flash<_, Blocking, N>`) as a [`BlockingNor`]
/// (feature `embedded-storage`).  The sizes are the HAL's, raised to at least 256 B writes and 4 KiB erases: a HAL that accepts 1-byte
/// writes still gets whole program pages.
#[cfg(feature = "embedded-storage")]
pub struct HalNor<T>(pub T);

#[cfg(feature = "embedded-storage")]
const fn at_least(v: usize, min: usize) -> usize {
    if v > min { v } else { min }
}

#[cfg(feature = "embedded-storage")]
impl<T: embedded_storage::nor_flash::NorFlash> BlockingNor for HalNor<T> {
    const WRITE_SIZE: usize = at_least(T::WRITE_SIZE, 256);
    const ERASE_SIZE: usize = at_least(T::ERASE_SIZE, 4096);
    const RAW_WRITE_SIZE: usize = at_least(T::WRITE_SIZE, 4);
    fn capacity(&self) -> usize {
        embedded_storage::nor_flash::ReadNorFlash::capacity(&self.0)
    }
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NorFail> {
        embedded_storage::nor_flash::ReadNorFlash::read(&mut self.0, offset, buf).map_err(|_| NorFail)
    }
    /// One HAL call per erase sector, in ascending order (as the HAL would erase the range itself).  A HAL that erases from RAM with
    /// interrupts off (embassy-rp: the whole range under one critical section) then keeps them off for one sector at a time, tens of
    /// ms, not for a block's worth (16 sectors, most of a second).
    fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail> {
        let step = Self::ERASE_SIZE as u32; // a flash sector (4 KiB or so): far below u32::MAX
        let mut a = from;
        while a < to {
            let b = (a + step).min(to);
            self.0.erase(a, b).map_err(|_| NorFail)?;
            a = b;
        }
        Ok(())
    }
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail> {
        self.0.write(offset, data).map_err(|_| NorFail)
    }
}

#[cfg(feature = "embedded-storage")]
impl<T: embedded_storage_async::nor_flash::NorFlash> BlockingNor for EmbeddedBlocking<T> {
    const WRITE_SIZE: usize = T::WRITE_SIZE;
    const ERASE_SIZE: usize = T::ERASE_SIZE;
    fn capacity(&self) -> usize {
        embedded_storage_async::nor_flash::ReadNorFlash::capacity(&self.0)
    }
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NorFail> {
        embassy_futures::block_on(embedded_storage_async::nor_flash::ReadNorFlash::read(&mut self.0, offset, buf)).map_err(|_| NorFail)
    }
    fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail> {
        embassy_futures::block_on(self.0.erase(from, to)).map_err(|_| NorFail)
    }
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail> {
        embassy_futures::block_on(self.0.write(offset, data)).map_err(|_| NorFail)
    }
}
