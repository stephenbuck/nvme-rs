//! A RAM disk as the drive's media: logical blocks stored directly in memory, no flash translation layer.
//!
//! [`RamMedia`] implements [`Media`] without an FTL or a NAND model: no mapping table, no garbage collection, no wear, no bad blocks, no metadata, no ECC.
//! A write copies the page into a slot, a read copies it out, a trim returns the slot.  What it models is only *time*: a fixed latency per read and per
//! program (`RamTiming`, default zero), which the controller sleeps for like it does for a NAND's busy time.
//!
//! * Pages are allocated on first write.  A page given back (trim, format) goes to a pool and is reused by the next write, so a steady workload allocates
//!   nothing after warm-up.
//! * `power_cycle` loses the data by default (it is DRAM); `RamMedia::persistent` keeps it, to stand in for battery-backed memory or a persistent-memory module.
//! * Fault injection and FDP are not modelled: the trait's default bodies apply (`inject_*` do nothing, `fdp_mode` is `None`).
//! * Use: `Ssd::with_media(RamMedia::new().boxed(), NvmeVersion::default())`, or `Ssd::new_ram()`; the shell binary takes `--ram`.

use alloc::boxed::Box;
use alloc::vec::Vec;

use crate::config::{LOGICAL_BLOCKS, PAGES_PER_BLOCK, PAGE_SIZE};
use crate::ftl::{FtlError, FtlStats};
use crate::media::{MFut, Media};
use crate::nand::NandStats;

/// Time the medium takes, in virtual nanoseconds.  Zero: the data is there when the call returns.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RamTiming {
    pub read_ns: u64,
    pub write_ns: u64,
}

/// The RAM disk.  See the module documentation.
pub struct RamMedia {
    /// Page of each logical block; `None` = never written or trimmed.
    pages: Vec<Option<Box<[u8]>>>,
    /// Pages given back, kept for reuse (all `PAGE_SIZE` bytes, contents stale).
    pool: Vec<Box<[u8]>>,
    mapped: u32,
    timing: RamTiming,
    persistent: bool,
    stats: FtlStats,
    nand: NandStats,
}

impl RamMedia {
    /// A RAM disk of the drive's full logical capacity (`LOGICAL_BLOCKS` pages), allocated as it is written.
    pub fn new() -> Self {
        Self::with_blocks(LOGICAL_BLOCKS)
    }

    /// A RAM disk of `blocks` logical blocks.
    pub fn with_blocks(blocks: usize) -> Self {
        RamMedia {
            pages: (0..blocks).map(|_| None).collect(),
            pool: Vec::new(),
            mapped: 0,
            timing: RamTiming::default(),
            persistent: false,
            stats: FtlStats::default(),
            nand: NandStats::default(),
        }
    }

    /// Latency per read and per write.
    #[must_use]
    pub fn with_timing(mut self, timing: RamTiming) -> Self {
        self.timing = timing;
        self
    }

    /// Keep the data over a power cycle (battery-backed RAM, persistent memory).
    #[must_use]
    pub fn persistent(mut self, yes: bool) -> Self {
        self.persistent = yes;
        self
    }

    /// For `Ssd::with_media`.
    #[must_use]
    pub fn boxed(self) -> Box<dyn Media> {
        Box::new(self)
    }

    /// Capacity in logical blocks.
    pub fn blocks(&self) -> usize {
        self.pages.len()
    }

    /// Give every page back to the pool.
    fn clear(&mut self) {
        for p in &mut self.pages {
            if let Some(b) = p.take() {
                self.pool.push(b);
            }
        }
        self.mapped = 0;
    }

    fn store(&mut self, lba: u32, data: &[u8]) -> Result<(), FtlError> {
        let slot = self.pages.get_mut(lba as usize).ok_or(FtlError::Media)?;
        let page = match slot {
            Some(p) => p,
            None => {
                self.mapped += 1;
                let fresh = self.pool.pop().unwrap_or_else(|| alloc::vec![0u8; PAGE_SIZE].into_boxed_slice());
                slot.insert(fresh)
            }
        };
        let n = data.len().min(PAGE_SIZE);
        page[..n].copy_from_slice(&data[..n]);
        page[n..].fill(0); // a short write leaves zeros, like a full page programmed with a short buffer
        self.stats.host_writes += 1;
        self.nand.page_progs += 1;
        Ok(())
    }

    fn load(&self, lba: u32, buf: &mut [u8]) -> bool {
        let n = buf.len().min(PAGE_SIZE);
        match self.pages.get(lba as usize) {
            Some(Some(p)) => {
                buf[..n].copy_from_slice(&p[..n]);
                true
            }
            _ => {
                buf[..n].fill(0); // unmapped (or out of range): zeros
                false
            }
        }
    }
}

impl Default for RamMedia {
    fn default() -> Self {
        Self::new()
    }
}

impl Media for RamMedia {
    fn backend(&self) -> (&'static str, Option<&'static str>) {
        ("RAM disk (no FTL)", None)
    }
    fn read<'a>(&'a mut self, lba: u32, buf: &'a mut [u8], t: u64) -> MFut<'a, (u64, Result<(), FtlError>)> {
        Box::pin(async move {
            self.stats.host_reads += 1;
            self.nand.page_senses += 1;
            let ok = (lba as usize) < self.pages.len();
            self.load(lba, buf);
            (t + self.timing.read_ns, if ok { Ok(()) } else { Err(FtlError::Media) })
        })
    }
    fn write<'a>(&'a mut self, lba: u32, data: &'a [u8], t: u64) -> MFut<'a, Result<u64, FtlError>> {
        Box::pin(async move { self.store(lba, data).map(|()| t + self.timing.write_ns) })
    }
    /// Placement hints do nothing: the data goes to its slot.
    fn write_ruh<'a>(&'a mut self, lba: u32, data: &'a [u8], t: u64, _ruh: usize, _first_die: usize, _ndies: usize) -> MFut<'a, Result<u64, FtlError>> {
        self.write(lba, data, t)
    }
    fn trim(&mut self, lba: u32) {
        if let Some(slot) = self.pages.get_mut(lba as usize) {
            if let Some(b) = slot.take() {
                self.pool.push(b);
                self.mapped -= 1;
            }
        }
        self.stats.host_trims += 1;
    }
    fn peek<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, ()> {
        Box::pin(async move {
            self.load(lba, buf);
        })
    }
    fn is_mapped(&self, lba: u32) -> bool {
        matches!(self.pages.get(lba as usize), Some(Some(_)))
    }
    /// There is no physical layout: a mapped block is "stored at" its own number.
    fn lookup(&self, lba: u32) -> Option<u32> {
        self.is_mapped(lba).then_some(lba)
    }

    fn bg_needed(&self) -> bool {
        false
    }
    fn background(&mut self, _t: u64) -> MFut<'_, Option<u64>> {
        Box::pin(async { None })
    }
    fn format_namespace(&mut self, t: u64, _erase: bool) -> MFut<'_, u64> {
        Box::pin(async move {
            self.clear();
            t
        })
    }
    fn set_wl_params(&mut self, _enabled: bool, _delta: u32, _interval: u32) {}

    /// Free space in erase-block units, so the figures the shell and SMART derive from it look like a drive's.
    fn free_blocks(&self) -> usize {
        (self.pages.len() - self.mapped as usize) / PAGES_PER_BLOCK
    }
    fn erase_spread(&self) -> (u32, u32, u32) {
        (0, 0, 0)
    }
    fn valid_pages(&self) -> u32 {
        self.mapped
    }

    fn fdp_configure(&mut self, _mode: Option<bool>) {}
    fn fdp_mode(&self) -> Option<bool> {
        None
    }
    fn ruh_update(&mut self, _ruh: usize, _first_die: usize, _ndies: usize) -> bool {
        false
    }
    fn ruh_available(&self, _ruh: usize, _first_die: usize, _ndies: usize) -> u64 {
        0
    }
    fn ruh_pages(&self, _ruh: usize) -> u64 {
        0
    }
    fn ruh_blocks(&self, _ruh: usize) -> usize {
        0
    }

    fn stats(&self) -> &FtlStats {
        &self.stats
    }
    fn stats_reset(&mut self) {
        self.stats = FtlStats::default();
    }
    fn nand_stats(&self) -> &NandStats {
        &self.nand
    }
    fn nand_stats_reset(&mut self) {
        self.nand = NandStats::default();
    }

    fn power_cycle(mut self: Box<Self>) -> Box<dyn Media> {
        if !self.persistent {
            self.clear();
        }
        self
    }
}
