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
//! The media awaits every flash operation ([`AsyncNor`]): a blocking flash ([`BlockingNor`], e.g. [`HalNor`]) completes at once, an async
//! HAL flash ([`AsyncHalNor`]) lets the other tasks run while it is busy.  No ECC: NOR does not need it, `corrected_bits` is always 0.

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

/// A NOR flash as the media uses it: every operation is awaited, so a flash that is busy for a while (an erase) does not hold up the
/// executor.  Every [`BlockingNor`] is one (its operations complete at once); [`AsyncHalNor`] adapts an async HAL flash.
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait AsyncNor {
    /// Program page: `write` offsets and lengths are multiples of this.
    const WRITE_SIZE: usize;
    /// Erase sector: a multiple of 4096, and `erase` ranges are aligned to it.
    const ERASE_SIZE: usize;
    fn capacity(&self) -> usize;
    async fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NorFail>;
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail>;
    async fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail>;
}

impl<T: BlockingNor> AsyncNor for T {
    const WRITE_SIZE: usize = <T as BlockingNor>::WRITE_SIZE;
    const ERASE_SIZE: usize = <T as BlockingNor>::ERASE_SIZE;
    fn capacity(&self) -> usize {
        BlockingNor::capacity(self)
    }
    async fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NorFail> {
        BlockingNor::read(self, offset, buf)
    }
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail> {
        BlockingNor::erase(self, from, to)
    }
    async fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail> {
        BlockingNor::write(self, offset, data)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NorFail;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum OpenError {
    /// The flash is too small for the geometry.
    TooSmall,
    /// No valid header on any block: use [`NorNand::format`].
    Blank,
    Io,
}

impl core::fmt::Display for OpenError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            OpenError::TooSmall => f.write_str("flash too small for the geometry"),
            OpenError::Blank => f.write_str("no valid header on the flash (format it first)"),
            OpenError::Io => f.write_str("flash read failed"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for OpenError {}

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

#[derive(Debug)]
pub struct NorNand<F: AsyncNor> {
    nor: F,
    base: u32,
    oob: Vec<Oob>,
    bad: Vec<bool>,
    pe: Vec<u32>,
    next: Vec<u16>,
    endurance: u32,
    stats: NandStats,
    /// The OOB record being written (`write_slot`): one buffer here, not one in every program / erase future.
    rec: [u8; SLOT],
}

impl<F: AsyncNor> NorNand<F> {
    fn blank(nor: F, base: u32) -> Self {
        NorNand {
            nor,
            base,
            oob: vec![Oob::default(); TOTAL_PAGES],
            bad: vec![false; TOTAL_BLOCKS],
            pe: vec![0; TOTAL_BLOCKS],
            next: vec![0; TOTAL_BLOCKS],
            endurance: 100_000,
            rec: [0xFF; SLOT],
            stats: NandStats::default(),
        }
    }

    fn check(nor: &F, base: u32) -> Result<(), OpenError> {
        assert!(F::ERASE_SIZE % SECTOR == 0 && F::WRITE_SIZE <= SLOT && SLOT.is_multiple_of(F::WRITE_SIZE));
        if !(base as usize).is_multiple_of(F::ERASE_SIZE) {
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

    /// A blank record in `rec`, to be filled and written with [`write_slot`](Self::write_slot).
    fn new_rec(&mut self, magic: u32) -> &mut [u8; SLOT] {
        self.rec.fill(0xFF);
        put(&mut self.rec, 0, magic);
        &mut self.rec
    }

    /// Write the record in `rec` to a slot.
    async fn write_slot(&mut self, gb: usize, slot: usize) -> Result<(), NorFail> {
        let a = self.slot_addr(gb, slot);
        self.nor.write(a, &self.rec).await
    }

    async fn write_header(&mut self, gb: usize, pe: u32) -> Result<(), NorFail> {
        let r = self.new_rec(MAGIC_HDR);
        put(r, 4, pe);
        let c = crc32(&r[..8]);
        put(r, 8, c);
        self.write_slot(gb, 0).await
    }

    /// [`format`](Self::format) for any flash, awaiting each operation (an async HAL flash: the executor runs other tasks meanwhile).
    pub async fn format_async(nor: F, base: u32) -> Result<Self, OpenError> {
        Self::check(&nor, base)?;
        let mut s = Self::blank(nor, base);
        for gb in 0..TOTAL_BLOCKS {
            s.erase_block(gb).await.map_err(|_| OpenError::Io)?;
            s.write_header(gb, 0).await.map_err(|_| OpenError::Io)?;
        }
        Ok(s)
    }

    /// [`open`](Self::open) for any flash, awaiting each read (an async HAL flash: the executor runs other tasks meanwhile).
    pub async fn open_async(nor: F, base: u32) -> Result<Self, OpenError> {
        Self::check(&nor, base)?;
        let mut s = Self::blank(nor, base);
        let mut headers = 0usize;
        let mut oobs = vec![0u8; OOB_SECTORS * SECTOR];
        let mut sec = vec![0u8; SECTOR];
        for gb in 0..TOTAL_BLOCKS {
            let a = s.slot_addr(gb, 0);
            s.nor.read(a, &mut oobs).await.map_err(|_| OpenError::Io)?;
            let rec = |i: usize| &oobs[i * SLOT..(i + 1) * SLOT];
            if get(rec(OOB_SLOTS - 1), 0) == MAGIC_BAD {
                s.bad[gb] = true;
                s.stats.bad_blocks += 1;
                continue;
            }
            let h = rec(0);
            if get(h, 0) != MAGIC_HDR || crc32(&h[..8]) != get(h, 8) {
                // torn erase, or never formatted: erase again (the count is lost)
                s.erase_block(gb).await.map_err(|_| OpenError::Io)?;
                s.write_header(gb, 0).await.map_err(|_| OpenError::Io)?;
                continue;
            }
            headers += 1;
            s.pe[gb] = get(h, 4);
            let mut last = None;
            for p in 0..PAGES_PER_BLOCK {
                let r = rec(1 + p);
                if get(r, 0) == MAGIC_OOB && crc32(&r[..16]) == get(r, 16) {
                    let lba = get(r, 4);
                    let seq = u64::from(get(r, 8)) | u64::from(get(r, 12)) << 32;
                    s.oob[gb * PAGES_PER_BLOCK + p] = Oob { lba, seq, programmed: true, ..Oob::default() };
                    last = Some(p);
                }
            }
            let mut nx = last.map_or(0, |p| p + 1);
            // a torn program: data written, record not
            if nx < PAGES_PER_BLOCK {
                let a = s.data_addr((gb * PAGES_PER_BLOCK + nx) as u32);
                s.nor.read(a, &mut sec).await.map_err(|_| OpenError::Io)?;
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
    async fn erase_block(&mut self, gb: usize) -> Result<(), NorFail> {
        let a = self.blk_addr(gb);
        let mid = a + (PAGES_PER_BLOCK * SECTOR) as u32;
        self.nor.erase(mid, a + BLOCK_BYTES as u32).await?;
        self.nor.erase(a, mid).await
    }

    async fn mark_bad(&mut self, gb: usize) {
        if !self.bad[gb] {
            self.bad[gb] = true;
            self.stats.bad_blocks += 1;
        }
        self.new_rec(MAGIC_BAD);
        let _ = self.write_slot(gb, OOB_SLOTS - 1).await;
    }
}

impl<F: BlockingNor> NorNand<F> {
    /// Erase every block and write the headers.  Destroys the drive's contents.  (A blocking flash: every operation completes at once.)
    pub fn format(nor: F, base: u32) -> Result<Self, OpenError> {
        embassy_futures::block_on(Self::format_async(nor, base))
    }

    /// Mount: rebuild the RAM cache from the flash.  `Blank` if no block has a header (a new chip).  (A blocking flash: every operation
    /// completes at once.)
    pub fn open(nor: F, base: u32) -> Result<Self, OpenError> {
        embassy_futures::block_on(Self::open_async(nor, base))
    }
}

impl<F: AsyncNor> NandDriver for NorNand<F> {
    fn kind(&self) -> &'static str {
        "NOR flash used as NAND"
    }
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadResult {
        let gb = ppn as usize / PAGES_PER_BLOCK;
        self.stats.page_senses += 1;
        let a = self.data_addr(ppn);
        let st = if self.bad[gb] {
            NandStatus::BadBlock
        } else if self.nor.read(a, &mut buf[..PAGE_SIZE]).await.is_ok() {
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
        let r = self.new_rec(MAGIC_OOB);
        put(r, 4, lba);
        put(r, 8, seq as u32);
        put(r, 12, (seq >> 32) as u32);
        let c = crc32(&r[..16]);
        put(r, 16, c);
        let ok = self.nor.write(a, &data[..PAGE_SIZE]).await.is_ok() && self.write_slot(gb, 1 + p).await.is_ok();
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
            self.mark_bad(gb).await;
            self.stats.erase_fails += 1;
            return NandStatus::EraseFail;
        }
        let n = self.pe[gb] + 1;
        let ok = self.erase_block(gb).await.is_ok() && self.write_header(gb, n).await.is_ok();
        if !ok {
            self.mark_bad(gb).await;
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
        if self.nor.read(a, &mut buf[..PAGE_SIZE]).await.is_err() {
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

/// An async HAL flash (`embedded_storage_async::nor_flash::NorFlash`, e.g. `embassy_rp::flash::Flash<_, Async, N>`) as a synchronous
/// [`BlockingNor`]: [`AsyncHalNor`] (its sizes, its erase one sector per HAL call) with each call run to completion by
/// `embassy_futures::block_on`, which holds up the executor meanwhile.  For what has to be synchronous: [`flash_part`](crate::flash_part)
/// partitions and the small NOR record stores; the media should use [`AsyncHalNor`] itself, which awaits.  Written from memory of the
/// crate's API; compiled only against a stand-in.
#[cfg(feature = "embedded-storage")]
#[derive(Debug)]
pub struct EmbeddedBlocking<T>(pub AsyncHalNor<T>);

#[cfg(feature = "embedded-storage")]
impl<T> EmbeddedBlocking<T> {
    pub fn new(flash: T) -> Self {
        EmbeddedBlocking(AsyncHalNor(flash))
    }
}

/// An async HAL flash (`embedded_storage_async::nor_flash::NorFlash`) as the media's [`AsyncNor`]: every operation is awaited, and an
/// erase range goes one sector per HAL call, so the executor runs other tasks (the watchdog among them) between and during them.  Sizes
/// as [`HalNor`]: at least 256 B writes and 4 KiB erases.
#[cfg(feature = "embedded-storage")]
#[derive(Debug)]
pub struct AsyncHalNor<T>(pub T);

#[cfg(feature = "embedded-storage")]
impl<T: embedded_storage_async::nor_flash::NorFlash> AsyncNor for AsyncHalNor<T> {
    const WRITE_SIZE: usize = at_least(T::WRITE_SIZE, 256);
    const ERASE_SIZE: usize = at_least(T::ERASE_SIZE, 4096);
    fn capacity(&self) -> usize {
        embedded_storage_async::nor_flash::ReadNorFlash::capacity(&self.0)
    }
    async fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NorFail> {
        embedded_storage_async::nor_flash::ReadNorFlash::read(&mut self.0, offset, buf).await.map_err(|_| NorFail)
    }
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail> {
        for (a, b) in sectors(from, to, <Self as AsyncNor>::ERASE_SIZE) {
            self.0.erase(a, b).await.map_err(|_| NorFail)?;
        }
        Ok(())
    }
    async fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail> {
        self.0.write(offset, data).await.map_err(|_| NorFail)
    }
}

/// A HAL's blocking flash (`embedded_storage::nor_flash::NorFlash`, e.g. embassy-rp's `Flash<_, Blocking, N>`) as a [`BlockingNor`]
/// (feature `embedded-storage`).  The sizes are the HAL's, raised to at least 256 B writes and 4 KiB erases: a HAL that accepts 1-byte
/// writes still gets whole program pages.
#[cfg(feature = "embedded-storage")]
#[derive(Debug)]
pub struct HalNor<T>(pub T);

#[cfg(feature = "embedded-storage")]
const fn at_least(v: usize, min: usize) -> usize {
    if v > min { v } else { min }
}

/// `[from, to)` as the erase sectors (`step` bytes) a HAL is called with, in ascending order.  One HAL call per sector: a HAL that erases
/// from RAM with interrupts off (embassy-rp: the whole range under one critical section) then keeps them off for one sector at a time,
/// tens of ms, not for a block's worth (16 sectors, most of a second); an async one lets other tasks run in between.
#[cfg(feature = "embedded-storage")]
fn sectors(from: u32, to: u32, step: usize) -> impl Iterator<Item = (u32, u32)> {
    let step = u32::try_from(step).unwrap_or(u32::MAX);
    let mut a = from;
    core::iter::from_fn(move || {
        (a < to).then(|| {
            let b = a.saturating_add(step).min(to);
            let r = (a, b);
            a = b;
            r
        })
    })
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
    /// One HAL call per erase sector ([`sectors`]).
    fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail> {
        for (a, b) in sectors(from, to, <Self as BlockingNor>::ERASE_SIZE) {
            self.0.erase(a, b).map_err(|_| NorFail)?;
        }
        Ok(())
    }
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail> {
        self.0.write(offset, data).map_err(|_| NorFail)
    }
}

#[cfg(feature = "embedded-storage")]
impl<T: embedded_storage_async::nor_flash::NorFlash> BlockingNor for EmbeddedBlocking<T> {
    const WRITE_SIZE: usize = <AsyncHalNor<T> as AsyncNor>::WRITE_SIZE;
    const ERASE_SIZE: usize = <AsyncHalNor<T> as AsyncNor>::ERASE_SIZE;
    const RAW_WRITE_SIZE: usize = at_least(T::WRITE_SIZE, 4);
    fn capacity(&self) -> usize {
        AsyncNor::capacity(&self.0)
    }
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NorFail> {
        embassy_futures::block_on(AsyncNor::read(&mut self.0, offset, buf))
    }
    fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail> {
        embassy_futures::block_on(AsyncNor::erase(&mut self.0, from, to))
    }
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail> {
        embassy_futures::block_on(AsyncNor::write(&mut self.0, offset, data))
    }
}
