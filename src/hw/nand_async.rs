//! Asynchronous NAND drivers (feature `nand-async`): the interface for a NAND controller that completes by interrupt or DMA, and the adapter that
//! puts one under the synchronous FTL.
//!
//! **What this is.**  [`AsyncNandDriver`] is the shape a hardware driver has: `read` / `program` / `erase` are `async` and resolve when the controller's
//! completion interrupt fires.  The FTL (`Ftl<N: NandDriver>`) is asynchronous too: each NAND wait is an `.await`, so the executor runs the other tasks (USB, the
//! doorbells, other commands' DMA) while a program or erase is in flight; the FTL itself is held by one operation at a time (`MediaCell::lock`, src/hw/media.rs).
//! [`Cached`] turns a stateless I/O driver into a [`NandDriver`]: it owns the cache the FTL needs without I/O (`oob`, bad flags, erase counts, next page,
//! statistics), the driver only does the operations and, at [`Cached::attach`], reports the state of the medium (`block_state`, `read_oob`).
//!
//! Operations are serialised (one at a time), so the die and channel parallelism of the model is not used by a real driver here: a driver that wants it has to
//! queue operations itself behind one `await`.  Written without a controller to test against: only the simulated array behind a "completes after a few polls" wrapper.

use alloc::vec;
use alloc::vec::Vec;

use crate::config::*;
use crate::nand::{NandStats, NandStatus, Oob, ReadResult};
use crate::nand_driver::NandDriver;

/// What a page read returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReadOutcome {
    pub status: NandStatus,
    /// Bit errors the controller's ECC corrected.
    pub corrected_bits: u32,
}

/// A NAND controller driver whose operations complete asynchronously.  Geometry is the compile-time constants of `config.rs`.
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait AsyncNandDriver {
    /// What this driver is (the shell's `nand`).
    fn kind(&self) -> &'static str {
        "asynchronous NAND driver"
    }
    /// Read page `ppn` (`PAGE_SIZE` bytes) into `buf`, ECC and read retry done by the controller.
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadOutcome;
    /// Program page `ppn` with `data` and store `oob` (lba, sequence) in its spare area.
    async fn program(&mut self, ppn: u32, data: &[u8], oob: Oob) -> NandStatus;
    /// Erase global block `gb`; the driver counts the cycle.  A block that cannot be erased any more is marked bad by the driver.
    async fn erase(&mut self, gb: usize) -> NandStatus;
    /// The page's out-of-band record, `None` for an erased page.  Used to rebuild the cache at attach.
    async fn read_oob(&mut self, ppn: u32) -> Option<Oob>;
    /// `(bad, program / erase cycles)` of block `gb`.  Used at attach.
    async fn block_state(&mut self, gb: usize) -> (bool, u32);
    /// Set the endurance limit (simulation only; default: nothing).
    fn set_endurance(&mut self, _pe_cycles: u32) {}
    /// Per-page metadata, as [`NandDriver`]'s methods of the same names (default: none).
    fn md_capacity(&self) -> usize {
        0
    }
    fn set_md_size(&mut self, _ms: usize) {}
    fn md_size(&self) -> usize {
        0
    }
    fn md_next_program(&mut self, _md: &[u8]) {}
    /// Valid right after a `read` of `ppn`.
    fn page_md(&mut self, _ppn: u32, _out: &mut [u8]) -> usize {
        0
    }
}

/// Adapter: an [`AsyncNandDriver`] (stateless I/O) as the [`NandDriver`] the FTL takes: it owns the cache (OOB, bad flags, erase counts, next page,
/// statistics) and awaits the driver for every operation.
pub struct Cached<D: AsyncNandDriver> {
    drv: D,
    oob: Vec<Oob>,
    bad: Vec<bool>,
    pe: Vec<u32>,
    next: Vec<u16>,
    stats: NandStats,
}

impl<D: AsyncNandDriver> Cached<D> {
    /// Mount: read the state of every block and the OOB of every page to build the cache.
    pub async fn attach(drv: D) -> Self {
        let mut s = Cached {
            drv,
            oob: vec![Oob::default(); TOTAL_PAGES],
            bad: vec![false; TOTAL_BLOCKS],
            pe: vec![0; TOTAL_BLOCKS],
            next: vec![0; TOTAL_BLOCKS],
            stats: NandStats::default(),
        };
        for gb in 0..TOTAL_BLOCKS {
            let (bad, pe) = s.drv.block_state(gb).await;
            s.bad[gb] = bad;
            s.pe[gb] = pe;
            if bad {
                s.stats.bad_blocks += 1;
                continue;
            }
            for p in 0..PAGES_PER_BLOCK {
                let ppn = gb * PAGES_PER_BLOCK + p;
                if let Some(o) = s.drv.read_oob(ppn as u32).await {
                    s.oob[ppn] = Oob { programmed: true, ..o };
                    s.next[gb] = (p + 1) as u16;
                }
            }
        }
        s
    }

    pub fn into_driver(self) -> D {
        self.drv
    }
}

impl<D: AsyncNandDriver> NandDriver for Cached<D> {
    fn md_capacity(&self) -> usize {
        self.drv.md_capacity()
    }
    fn set_md_size(&mut self, ms: usize) {
        self.drv.set_md_size(ms);
    }
    fn md_size(&self) -> usize {
        self.drv.md_size()
    }
    fn md_next_program(&mut self, md: &[u8]) {
        self.drv.md_next_program(md);
    }
    fn page_md(&mut self, ppn: u32, out: &mut [u8]) -> usize {
        self.drv.page_md(ppn, out)
    }
    fn kind(&self) -> &'static str {
        self.drv.kind()
    }
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadResult {
        self.stats.page_senses += 1;
        let o = self.drv.read(ppn, &mut buf[..PAGE_SIZE]).await;
        match o.status {
            NandStatus::Uncorrectable => self.stats.uncorrectable += 1,
            NandStatus::Ok if o.corrected_bits > 0 => {
                self.stats.ecc_corrected_pages += 1;
                self.stats.ecc_corrected_bits += o.corrected_bits as u64;
            }
            _ => {}
        }
        ReadResult { status: o.status, corrected_bits: o.corrected_bits }
    }

    async fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64) -> NandStatus {
        let gb = ppn as usize / PAGES_PER_BLOCK;
        if self.bad[gb] {
            return NandStatus::BadBlock;
        }
        self.stats.page_progs += 1;
        let oob = Oob { lba, seq, programmed: true, ..Oob::default() };
        let st = self.drv.program(ppn, &data[..PAGE_SIZE], oob).await;
        self.next[gb] = (ppn as usize % PAGES_PER_BLOCK + 1) as u16; // a failed program burns the page
        if st == NandStatus::Ok {
            self.oob[ppn as usize] = oob;
        } else {
            self.stats.program_fails += 1;
        }
        st
    }

    async fn erase(&mut self, gb: usize) -> NandStatus {
        if self.bad[gb] {
            return NandStatus::BadBlock;
        }
        let st = self.drv.erase(gb).await;
        if st == NandStatus::Ok {
            self.stats.block_erases += 1;
            self.pe[gb] += 1;
            self.next[gb] = 0;
            for o in &mut self.oob[gb * PAGES_PER_BLOCK..(gb + 1) * PAGES_PER_BLOCK] {
                *o = Oob::default();
            }
        } else {
            self.stats.erase_fails += 1;
            if !self.bad[gb] {
                self.bad[gb] = true;
                self.stats.bad_blocks += 1;
            }
        }
        st
    }

    async fn peek(&mut self, ppn: u32, buf: &mut [u8]) {
        let o = self.drv.read(ppn, &mut buf[..PAGE_SIZE]).await;
        if o.status != NandStatus::Ok {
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
        self.drv.set_endurance(pe_cycles);
    }
}
