//! The media interface the controller firmware uses: logical-block read / write / trim, background work, and the counters.
//!
//! Everything the controller does with flash goes through [`Media`]; nothing outside `hw/` names `Ftl` or `Nand`.  The implementations are
//! `Ftl` over a NAND driver and `RamMedia`; a real NAND driver, or a proxy that forwards these calls to another core, implements the same
//! trait (docs/MEDIA.md).
//!
//! The controller holds the media as an [`AnyMedia`]: an enum of the media this crate provides (the NAND model, the RAM disk, and with
//! `file-media` the file-backed NAND), dispatched statically, plus [`AnyMedia::Other`] for a media the crate cannot name (a board's flash
//! driver, a test wrapper), dispatched through `dyn Media`.
//!
//! The operations that reach the flash (`read`, `write`, `write_ruh`, `peek`, `background`, `format_namespace`) are **asynchronous**: they
//! resolve when the NAND driver's operations have completed.  The trait's methods return a boxed future (it is object safe, for `Other`);
//! `AnyMedia`'s own methods await the built-in media's futures directly, with no box.  The model's driver completes at once; a driver for
//! real flash suspends until its completion interrupt, and the executor runs other tasks meanwhile.  Everything else (mapping lookups, trim,
//! counters) is synchronous.
//!
//! The controller holds the media in a [`MediaCell`]: an operation that reaches the flash takes it with `lock().await` and keeps it until it is done, so
//! two operations never interleave inside the FTL; synchronous readers use `try_get()` and see `None` while an operation is in flight.

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell, RefMut};
use core::future::Future;
use core::ops::{Deref, DerefMut};
use core::pin::Pin;
use core::task::{Context, Poll, Waker};

use crate::ftl::{FtlError, FtlStats, MetaStats, MountStats};
use crate::nand::NandStats;

/// The future of an asynchronous media operation.
pub type MFut<'a, T> = Pin<Box<dyn Future<Output = T> + 'a>>;

pub trait Media {
    // ---- data path ---------------------------------------------------------------
    /// Read logical block `lba` into `buf` (one page).
    fn read<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, Result<(), FtlError>>;
    /// Write one page; resolves when it is programmed.
    fn write<'a>(&'a mut self, lba: u32, data: &'a [u8]) -> MFut<'a, Result<(), FtlError>>;
    /// Write into reclaim unit handle `ruh` across `ndies` dies from `first_die` (Flexible Data Placement).
    fn write_ruh<'a>(&'a mut self, lba: u32, data: &'a [u8], ruh: usize, first_die: usize, ndies: usize) -> MFut<'a, Result<(), FtlError>>;
    /// Write one page to die `die` (zone-to-die mapping).  A medium without placement control writes it anywhere.
    fn write_die<'a>(&'a mut self, lba: u32, data: &'a [u8], _die: usize) -> MFut<'a, Result<(), FtlError>> {
        self.write(lba, data)
    }
    /// Deallocate one logical block.
    fn trim(&mut self, lba: u32);

    // ---- per-page metadata (the host's metadata / protection information; docs/PI.md) ----------
    /// The most metadata bytes stored with a block (0: none; LBA formats with more are not offered).
    fn md_capacity(&self) -> usize {
        0
    }
    /// Keep `ms` bytes of metadata per block (the largest metadata size of the LBA formats in use); the memory follows it.
    fn set_md_size(&mut self, _ms: usize) {}
    fn md_size(&self) -> usize {
        0
    }
    /// The next write (any of `write`, `write_ruh`, `write_die`) stores `md` with its block, in the same program.
    fn md_next_write(&mut self, _md: &[u8]) {}
    /// The metadata of `lba` into `out`, called right after a `read` of it; its length (0: unmapped or stored without metadata).
    fn read_md(&mut self, _lba: u32, _out: &mut [u8]) -> usize {
        0
    }
    /// The stored data of `lba` without error injection (zeros if unmapped).
    fn peek<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, ()>;
    fn is_mapped(&self, lba: u32) -> bool;
    /// Physical page holding `lba`.
    fn lookup(&self, lba: u32) -> Option<u32>;

    // ---- background work and maintenance ----------------------------------------------
    fn bg_needed(&self) -> bool;
    /// One step of garbage collection / wear leveling / refresh; `false` if there was nothing to do.
    fn background(&mut self) -> MFut<'_, bool>;
    /// Format NVM / Sanitize: forget every mapping (and optionally erase).
    fn format_namespace(&mut self, erase: bool) -> MFut<'_, ()>;
    fn set_wl_params(&mut self, enabled: bool, delta: u32, interval: u32);

    // ---- state the controller reports -------------------------------------------------
    fn free_blocks(&self) -> usize;
    /// The garbage-collection policy: (name, background GC while fewer blocks than this are free, foreground GC at this many or fewer).
    /// Media without GC report the drive's defaults.
    fn gc_info(&self) -> (&'static str, usize, usize) {
        ("none", crate::config::GC_FREE_HIGH, crate::config::GC_FREE_MIN)
    }
    /// (min, max, mean) erase count.
    fn erase_spread(&self) -> (u32, u32, u32);
    fn valid_pages(&self) -> u32;
    /// `(erase count, bad)` of global block `gb`, or `None` when the media does not report it (the shell's `wear` and `bad`).
    fn block_info(&self, _gb: usize) -> Option<(u32, bool)> {
        None
    }

    /// `(state letter, valid pages, holds metadata)` of global block `gb` (F free, O open, U full, B bad); `None` when not reported.
    fn block_state(&self, _gb: usize) -> Option<(char, u16, bool)> {
        None
    }

    // ---- flexible data placement ------------------------------------------------------
    fn fdp_configure(&mut self, mode: Option<bool>);
    fn fdp_mode(&self) -> Option<bool>;
    fn ruh_update(&mut self, ruh: usize, first_die: usize, ndies: usize) -> bool;
    fn ruh_available(&self, ruh: usize, first_die: usize, ndies: usize) -> u64;
    fn ruh_pages(&self, ruh: usize) -> u64;
    fn ruh_blocks(&self, ruh: usize) -> usize;

    // ---- counters ----------------------------------------------------------------
    fn stats(&self) -> &FtlStats;
    fn stats_reset(&mut self);
    fn nand_stats(&self) -> &NandStats;
    /// What the media is, and the NAND driver under it (`None`: no NAND), for the shell's `nand`.
    fn backend(&self) -> (&'static str, Option<&'static str>) {
        ("media", None)
    }
    fn nand_stats_reset(&mut self);

    // ---- power ---------------------------------------------------------------------
    /// Power cycle: what is on the flash survives, everything volatile (caches) is rebuilt, the mapping is recovered from the flash.  An armed
    /// power cut ([`Media::arm_cut`]) has torn the operation it fell in; the later ones are undone.
    fn power_cycle(self: Box<Self>) -> AnyMedia;

    // ---- metadata on flash (checkpoint, journal; `hw/ftl/meta.rs`) --------------------
    /// Make the metadata durable (pending TRIM journal records).  A medium without metadata has nothing to do.
    fn flush_meta(&mut self) -> MFut<'_, Result<(), FtlError>> {
        Box::pin(async { Ok(()) })
    }
    /// Write a complete checkpoint of the mapping now.
    fn checkpoint(&mut self) -> MFut<'_, Result<(), FtlError>> {
        Box::pin(async { Ok(()) })
    }
    fn meta_stats(&self) -> MetaStats {
        MetaStats::default()
    }
    /// The next `n` host page writes are one atomic group (see `Ftl::begin_group`); `end_group` closes it.  Default: no grouping.
    fn begin_group(&mut self, _n: usize) {}
    fn end_group(&mut self) {}
    /// What the last mount (power-up) did.
    fn mount_stats(&self) -> MountStats {
        MountStats::default()
    }

    // ---- simulation hooks (the shell's `inject` commands and the tests) ------------------
    // The default bodies do nothing: a driver for real flash cannot inject faults.
    /// Add `bits` raw bit errors to physical page `ppn` until its block is erased.
    fn inject_read_errors(&mut self, _ppn: u32, _bits: u16) {}
    /// Make the next program in global block `block` fail.
    fn inject_program_fail(&mut self, _block: usize) {}
    /// Set the program / erase endurance limit of every block.
    fn set_endurance(&mut self, _pe_cycles: u32) {}
    /// Arm a power cut after `n` more programs / erases of the flash: the next power cycle finds that operation torn and the later ones undone.
    fn arm_cut(&mut self, _n: u32) {}
    /// Has the armed power cut happened (the flash lost power; what is programmed from now on is undone)?
    fn cut_gone(&self) -> bool {
        false
    }
    /// Test hook: let `n` more page writes through, then fail every write with `NoSpace` until called with `None`.  Media without an
    /// FTL of their own ignore it.
    fn fail_writes_after(&mut self, _n: Option<u32>) {}
}

use crate::ftl::{Ftl, GcPolicy};
use crate::nand_driver::NandDriver;

/// The simulated media: the flash translation layer over the NAND model.
impl<N: NandDriver + 'static, G: GcPolicy + 'static> Media for Ftl<N, G> {
    fn backend(&self) -> (&'static str, Option<&'static str>) {
        ("FTL", Some(self.nand.kind()))
    }
    fn read<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, Result<(), FtlError>> {
        Box::pin(Ftl::<N, G>::read(self, lba, buf))
    }
    fn write<'a>(&'a mut self, lba: u32, data: &'a [u8]) -> MFut<'a, Result<(), FtlError>> {
        Box::pin(Ftl::<N, G>::write(self, lba, data))
    }
    fn write_ruh<'a>(&'a mut self, lba: u32, data: &'a [u8], ruh: usize, first_die: usize, ndies: usize) -> MFut<'a, Result<(), FtlError>> {
        Box::pin(Ftl::<N, G>::write_ruh(self, lba, data, ruh, first_die, ndies))
    }
    fn write_die<'a>(&'a mut self, lba: u32, data: &'a [u8], die: usize) -> MFut<'a, Result<(), FtlError>> {
        Box::pin(Ftl::<N, G>::write_die(self, lba, data, die))
    }
    fn trim(&mut self, lba: u32) {
        Ftl::<N, G>::trim(self, lba);
    }
    fn md_capacity(&self) -> usize {
        Ftl::<N, G>::md_capacity(self)
    }
    fn set_md_size(&mut self, ms: usize) {
        Ftl::<N, G>::set_md_size(self, ms);
    }
    fn md_size(&self) -> usize {
        Ftl::<N, G>::md_size(self)
    }
    fn md_next_write(&mut self, md: &[u8]) {
        Ftl::<N, G>::md_next_write(self, md);
    }
    fn read_md(&mut self, lba: u32, out: &mut [u8]) -> usize {
        Ftl::<N, G>::read_md(self, lba, out)
    }
    fn peek<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, ()> {
        Box::pin(Ftl::<N, G>::peek(self, lba, buf))
    }
    fn is_mapped(&self, lba: u32) -> bool {
        Ftl::<N, G>::is_mapped(self, lba)
    }
    fn block_info(&self, gb: usize) -> Option<(u32, bool)> {
        Ftl::<N, G>::block_info(self, gb)
    }
    fn lookup(&self, lba: u32) -> Option<u32> {
        Ftl::<N, G>::lookup(self, lba)
    }
    fn block_state(&self, gb: usize) -> Option<(char, u16, bool)> {
        Ftl::<N, G>::block_state(self, gb)
    }
    fn bg_needed(&self) -> bool {
        Ftl::<N, G>::bg_needed(self)
    }
    fn background(&mut self) -> MFut<'_, bool> {
        Box::pin(Ftl::<N, G>::background(self))
    }
    fn format_namespace(&mut self, erase: bool) -> MFut<'_, ()> {
        Box::pin(Ftl::<N, G>::format_namespace(self, erase))
    }
    fn set_wl_params(&mut self, enabled: bool, delta: u32, interval: u32) {
        Ftl::<N, G>::set_wl_params(self, enabled, delta, interval);
    }
    fn free_blocks(&self) -> usize {
        Ftl::<N, G>::free_blocks(self)
    }
    fn gc_info(&self) -> (&'static str, usize, usize) {
        Ftl::<N, G>::gc_info(self)
    }
    fn erase_spread(&self) -> (u32, u32, u32) {
        Ftl::<N, G>::erase_spread(self)
    }
    fn valid_pages(&self) -> u32 {
        Ftl::<N, G>::valid_pages(self)
    }
    fn fdp_configure(&mut self, mode: Option<bool>) {
        Ftl::<N, G>::fdp_configure(self, mode);
    }
    fn fdp_mode(&self) -> Option<bool> {
        Ftl::<N, G>::fdp_mode(self)
    }
    fn ruh_update(&mut self, ruh: usize, first_die: usize, ndies: usize) -> bool {
        Ftl::<N, G>::ruh_update(self, ruh, first_die, ndies)
    }
    fn ruh_available(&self, ruh: usize, first_die: usize, ndies: usize) -> u64 {
        Ftl::<N, G>::ruh_available(self, ruh, first_die, ndies)
    }
    fn ruh_pages(&self, ruh: usize) -> u64 {
        Ftl::<N, G>::ruh_pages(self, ruh)
    }
    fn ruh_blocks(&self, ruh: usize) -> usize {
        Ftl::<N, G>::ruh_blocks(self, ruh)
    }
    fn stats(&self) -> &FtlStats {
        &self.stats
    }
    fn stats_reset(&mut self) {
        Ftl::<N, G>::stats_reset(self);
    }
    fn nand_stats(&self) -> &NandStats {
        self.nand.stats()
    }
    fn nand_stats_reset(&mut self) {
        self.nand.stats_reset();
    }
    fn power_cycle(self: Box<Self>) -> AnyMedia {
        AnyMedia::other((*self).power_cycled())
    }
    fn flush_meta(&mut self) -> MFut<'_, Result<(), FtlError>> {
        Box::pin(Ftl::<N, G>::flush_meta(self))
    }
    fn checkpoint(&mut self) -> MFut<'_, Result<(), FtlError>> {
        Box::pin(Ftl::<N, G>::checkpoint(self))
    }
    fn meta_stats(&self) -> MetaStats {
        Ftl::<N, G>::meta_stats(self)
    }
    fn begin_group(&mut self, n: usize) {
        Ftl::<N, G>::begin_group(self, n);
    }
    fn end_group(&mut self) {
        Ftl::<N, G>::end_group(self);
    }
    fn mount_stats(&self) -> MountStats {
        Ftl::<N, G>::mount_stats(self)
    }
    fn inject_read_errors(&mut self, ppn: u32, bits: u16) {
        self.nand.inject_read_errors(ppn, bits);
    }
    fn inject_program_fail(&mut self, block: usize) {
        self.nand.inject_program_fail(block);
    }
    fn set_endurance(&mut self, pe_cycles: u32) {
        self.nand.set_endurance(pe_cycles);
    }
    fn arm_cut(&mut self, n: u32) {
        self.nand.arm_cut(n);
    }
    fn cut_gone(&self) -> bool {
        self.nand.cut_gone()
    }
    fn fail_writes_after(&mut self, n: Option<u32>) {
        Ftl::fail_writes_after(self, n);
    }
}

impl<N: NandDriver, G: GcPolicy> Ftl<N, G> {
    /// Power cycle: what is on the flash survives, the mapping is rebuilt from it.
    #[must_use = "the FTL after the power cycle replaces this one"]
    pub fn power_cycled(self) -> Self {
        let (mut nand, gc) = self.into_parts();
        // power is lost: an armed cut tore its operation and the later ones never reached the cells
        nand.power_cut();
        let mut ftl = Ftl::with_gc(nand, gc);
        ftl.rebuild();
        ftl
    }
}

/// A RAM disk of the full logical capacity (`RamMedia`): no FTL, no flash model.
#[must_use]
pub fn ram() -> AnyMedia {
    AnyMedia::Ram(crate::ram_media::RamMedia::new())
}

/// A new drive on the simulated media (fixed seed, `INITIAL_BAD_BLOCKS` factory bad blocks).  The only place the default
/// implementation is chosen: to put another driver under the firmware, pass it to `Ssd::with_media`.
#[must_use]
pub fn model() -> AnyMedia {
    AnyMedia::Model(Ftl::new(crate::nand::Nand::new(0xC0FFEE, crate::config::INITIAL_BAD_BLOCKS)))
}

/// The file-backed NAND under the FTL (`file_drive.rs`).
#[cfg(feature = "file-media")]
pub type FileFtl = Ftl<crate::nand_async::Cached<crate::file_nand::FileNand>>;

/// The drive's media: the ones this crate provides, dispatched statically, or any other behind `dyn Media`.
#[allow(clippy::large_enum_variant)] // one per subsystem, in a `RefCell` behind an `Rc`: boxing the FTL would add an indirection to every call for nothing
pub enum AnyMedia {
    /// The simulated NAND array under the FTL.
    Model(Ftl<crate::nand::Nand>),
    /// The RAM disk.
    Ram(crate::ram_media::RamMedia),
    /// The file-backed NAND under the FTL.
    #[cfg(feature = "file-media")]
    File(FileFtl),
    /// A media the crate cannot name: a board's flash driver, a test wrapper.
    Other(Box<dyn Media>),
}

impl core::fmt::Debug for AnyMedia {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("AnyMedia").finish_non_exhaustive()
    }
}

impl From<Ftl<crate::nand::Nand>> for AnyMedia {
    fn from(f: Ftl<crate::nand::Nand>) -> Self {
        AnyMedia::Model(f)
    }
}

impl From<crate::ram_media::RamMedia> for AnyMedia {
    fn from(r: crate::ram_media::RamMedia) -> Self {
        AnyMedia::Ram(r)
    }
}

#[cfg(feature = "file-media")]
impl From<FileFtl> for AnyMedia {
    fn from(f: FileFtl) -> Self {
        AnyMedia::File(f)
    }
}

impl From<Box<dyn Media>> for AnyMedia {
    fn from(b: Box<dyn Media>) -> Self {
        AnyMedia::Other(b)
    }
}

/// Run `$e` with `$m` bound to the media inside, whichever it is.
macro_rules! each {
    ($s:expr, $m:ident => $e:expr) => {
        match $s {
            AnyMedia::Model($m) => $e,
            AnyMedia::Ram($m) => $e,
            #[cfg(feature = "file-media")]
            AnyMedia::File($m) => $e,
            AnyMedia::Other($m) => $e,
        }
    };
}

/// The `Media` operations, without a box around the built-in media's futures (inherent methods: they are found before the trait's).
impl AnyMedia {
    /// Any other media (dynamic dispatch).
    pub fn other(m: impl Media + 'static) -> Self {
        AnyMedia::Other(Box::new(m))
    }

    pub async fn read(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), FtlError> {
        each!(self, m => m.read(lba, buf).await)
    }
    pub async fn write(&mut self, lba: u32, data: &[u8]) -> Result<(), FtlError> {
        each!(self, m => m.write(lba, data).await)
    }
    pub async fn write_ruh(&mut self, lba: u32, data: &[u8], ruh: usize, first_die: usize, ndies: usize) -> Result<(), FtlError> {
        each!(self, m => m.write_ruh(lba, data, ruh, first_die, ndies).await)
    }
    pub async fn write_die(&mut self, lba: u32, data: &[u8], die: usize) -> Result<(), FtlError> {
        each!(self, m => m.write_die(lba, data, die).await)
    }
    pub async fn peek(&mut self, lba: u32, buf: &mut [u8]) {
        each!(self, m => m.peek(lba, buf).await);
    }
    pub async fn background(&mut self) -> bool {
        each!(self, m => m.background().await)
    }
    pub async fn format_namespace(&mut self, erase: bool) {
        each!(self, m => m.format_namespace(erase).await);
    }
    pub async fn flush_meta(&mut self) -> Result<(), FtlError> {
        each!(self, m => m.flush_meta().await)
    }
    pub async fn checkpoint(&mut self) -> Result<(), FtlError> {
        each!(self, m => m.checkpoint().await)
    }

    // ---- the synchronous rest of the trait ----
    pub fn trim(&mut self, lba: u32) {
        each!(self, m => m.trim(lba));
    }
    #[must_use]
    pub fn md_capacity(&self) -> usize {
        each!(self, m => m.md_capacity())
    }
    pub fn set_md_size(&mut self, ms: usize) {
        each!(self, m => m.set_md_size(ms));
    }
    #[must_use]
    pub fn md_size(&self) -> usize {
        each!(self, m => m.md_size())
    }
    pub fn md_next_write(&mut self, md: &[u8]) {
        each!(self, m => m.md_next_write(md));
    }
    pub fn read_md(&mut self, lba: u32, out: &mut [u8]) -> usize {
        each!(self, m => m.read_md(lba, out))
    }
    #[must_use]
    pub fn is_mapped(&self, lba: u32) -> bool {
        each!(self, m => m.is_mapped(lba))
    }
    #[must_use]
    pub fn lookup(&self, lba: u32) -> Option<u32> {
        each!(self, m => m.lookup(lba))
    }
    #[must_use]
    pub fn bg_needed(&self) -> bool {
        each!(self, m => m.bg_needed())
    }
    pub fn set_wl_params(&mut self, enabled: bool, delta: u32, interval: u32) {
        each!(self, m => m.set_wl_params(enabled, delta, interval));
    }
    #[must_use]
    pub fn free_blocks(&self) -> usize {
        each!(self, m => m.free_blocks())
    }
    #[must_use]
    pub fn gc_info(&self) -> (&'static str, usize, usize) {
        each!(self, m => m.gc_info())
    }
    #[must_use]
    pub fn erase_spread(&self) -> (u32, u32, u32) {
        each!(self, m => m.erase_spread())
    }
    #[must_use]
    pub fn valid_pages(&self) -> u32 {
        each!(self, m => m.valid_pages())
    }
    #[must_use]
    pub fn block_info(&self, gb: usize) -> Option<(u32, bool)> {
        each!(self, m => m.block_info(gb))
    }
    #[must_use]
    pub fn block_state(&self, gb: usize) -> Option<(char, u16, bool)> {
        each!(self, m => m.block_state(gb))
    }
    pub fn fdp_configure(&mut self, mode: Option<bool>) {
        each!(self, m => m.fdp_configure(mode));
    }
    #[must_use]
    pub fn fdp_mode(&self) -> Option<bool> {
        each!(self, m => m.fdp_mode())
    }
    pub fn ruh_update(&mut self, ruh: usize, first_die: usize, ndies: usize) -> bool {
        each!(self, m => m.ruh_update(ruh, first_die, ndies))
    }
    #[must_use]
    pub fn ruh_available(&self, ruh: usize, first_die: usize, ndies: usize) -> u64 {
        each!(self, m => m.ruh_available(ruh, first_die, ndies))
    }
    #[must_use]
    pub fn ruh_pages(&self, ruh: usize) -> u64 {
        each!(self, m => m.ruh_pages(ruh))
    }
    #[must_use]
    pub fn ruh_blocks(&self, ruh: usize) -> usize {
        each!(self, m => m.ruh_blocks(ruh))
    }
    #[must_use]
    pub fn stats(&self) -> &FtlStats {
        each!(self, m => m.stats())
    }
    pub fn stats_reset(&mut self) {
        each!(self, m => m.stats_reset());
    }
    #[must_use]
    pub fn nand_stats(&self) -> &NandStats {
        each!(self, m => m.nand_stats())
    }
    #[must_use]
    pub fn backend(&self) -> (&'static str, Option<&'static str>) {
        each!(self, m => m.backend())
    }
    pub fn nand_stats_reset(&mut self) {
        each!(self, m => m.nand_stats_reset());
    }
    #[must_use]
    pub fn meta_stats(&self) -> MetaStats {
        each!(self, m => m.meta_stats())
    }
    pub fn begin_group(&mut self, n: usize) {
        each!(self, m => m.begin_group(n));
    }
    pub fn end_group(&mut self) {
        each!(self, m => m.end_group());
    }
    #[must_use]
    pub fn mount_stats(&self) -> MountStats {
        each!(self, m => m.mount_stats())
    }
    pub fn inject_read_errors(&mut self, ppn: u32, bits: u16) {
        each!(self, m => m.inject_read_errors(ppn, bits));
    }
    pub fn inject_program_fail(&mut self, block: usize) {
        each!(self, m => m.inject_program_fail(block));
    }
    pub fn set_endurance(&mut self, pe_cycles: u32) {
        each!(self, m => m.set_endurance(pe_cycles));
    }
    pub fn arm_cut(&mut self, n: u32) {
        each!(self, m => m.arm_cut(n));
    }
    #[must_use]
    pub fn cut_gone(&self) -> bool {
        each!(self, m => m.cut_gone())
    }
    pub fn fail_writes_after(&mut self, n: Option<u32>) {
        each!(self, m => m.fail_writes_after(n));
    }

    /// Power cycle (see [`Media::power_cycle`]); the built-in media stay what they are.
    #[must_use]
    pub fn power_cycle(self) -> AnyMedia {
        match self {
            AnyMedia::Model(f) => AnyMedia::Model(f.power_cycled()),
            AnyMedia::Ram(r) => Box::new(r).power_cycle(),
            #[cfg(feature = "file-media")]
            AnyMedia::File(f) => AnyMedia::File(f.power_cycled()),
            AnyMedia::Other(b) => b.power_cycle(),
        }
    }
}

/// `AnyMedia` is a media itself, so a wrapper (a test spy) can hold one.
impl Media for AnyMedia {
    fn read<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, Result<(), FtlError>> {
        Box::pin(AnyMedia::read(self, lba, buf))
    }
    fn write<'a>(&'a mut self, lba: u32, data: &'a [u8]) -> MFut<'a, Result<(), FtlError>> {
        Box::pin(AnyMedia::write(self, lba, data))
    }
    fn write_ruh<'a>(&'a mut self, lba: u32, data: &'a [u8], ruh: usize, first_die: usize, ndies: usize) -> MFut<'a, Result<(), FtlError>> {
        Box::pin(AnyMedia::write_ruh(self, lba, data, ruh, first_die, ndies))
    }
    fn write_die<'a>(&'a mut self, lba: u32, data: &'a [u8], die: usize) -> MFut<'a, Result<(), FtlError>> {
        Box::pin(AnyMedia::write_die(self, lba, data, die))
    }
    fn trim(&mut self, lba: u32) {
        AnyMedia::trim(self, lba);
    }
    fn md_capacity(&self) -> usize {
        AnyMedia::md_capacity(self)
    }
    fn set_md_size(&mut self, ms: usize) {
        AnyMedia::set_md_size(self, ms);
    }
    fn md_size(&self) -> usize {
        AnyMedia::md_size(self)
    }
    fn md_next_write(&mut self, md: &[u8]) {
        AnyMedia::md_next_write(self, md);
    }
    fn read_md(&mut self, lba: u32, out: &mut [u8]) -> usize {
        AnyMedia::read_md(self, lba, out)
    }
    fn peek<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, ()> {
        Box::pin(AnyMedia::peek(self, lba, buf))
    }
    fn is_mapped(&self, lba: u32) -> bool {
        AnyMedia::is_mapped(self, lba)
    }
    fn lookup(&self, lba: u32) -> Option<u32> {
        AnyMedia::lookup(self, lba)
    }
    fn bg_needed(&self) -> bool {
        AnyMedia::bg_needed(self)
    }
    fn background(&mut self) -> MFut<'_, bool> {
        Box::pin(AnyMedia::background(self))
    }
    fn format_namespace(&mut self, erase: bool) -> MFut<'_, ()> {
        Box::pin(AnyMedia::format_namespace(self, erase))
    }
    fn set_wl_params(&mut self, enabled: bool, delta: u32, interval: u32) {
        AnyMedia::set_wl_params(self, enabled, delta, interval);
    }
    fn free_blocks(&self) -> usize {
        AnyMedia::free_blocks(self)
    }
    fn gc_info(&self) -> (&'static str, usize, usize) {
        AnyMedia::gc_info(self)
    }
    fn erase_spread(&self) -> (u32, u32, u32) {
        AnyMedia::erase_spread(self)
    }
    fn valid_pages(&self) -> u32 {
        AnyMedia::valid_pages(self)
    }
    fn block_info(&self, gb: usize) -> Option<(u32, bool)> {
        AnyMedia::block_info(self, gb)
    }
    fn block_state(&self, gb: usize) -> Option<(char, u16, bool)> {
        AnyMedia::block_state(self, gb)
    }
    fn fdp_configure(&mut self, mode: Option<bool>) {
        AnyMedia::fdp_configure(self, mode);
    }
    fn fdp_mode(&self) -> Option<bool> {
        AnyMedia::fdp_mode(self)
    }
    fn ruh_update(&mut self, ruh: usize, first_die: usize, ndies: usize) -> bool {
        AnyMedia::ruh_update(self, ruh, first_die, ndies)
    }
    fn ruh_available(&self, ruh: usize, first_die: usize, ndies: usize) -> u64 {
        AnyMedia::ruh_available(self, ruh, first_die, ndies)
    }
    fn ruh_pages(&self, ruh: usize) -> u64 {
        AnyMedia::ruh_pages(self, ruh)
    }
    fn ruh_blocks(&self, ruh: usize) -> usize {
        AnyMedia::ruh_blocks(self, ruh)
    }
    fn stats(&self) -> &FtlStats {
        AnyMedia::stats(self)
    }
    fn stats_reset(&mut self) {
        AnyMedia::stats_reset(self);
    }
    fn nand_stats(&self) -> &NandStats {
        AnyMedia::nand_stats(self)
    }
    fn backend(&self) -> (&'static str, Option<&'static str>) {
        AnyMedia::backend(self)
    }
    fn nand_stats_reset(&mut self) {
        AnyMedia::nand_stats_reset(self);
    }
    fn power_cycle(self: Box<Self>) -> AnyMedia {
        AnyMedia::power_cycle(*self)
    }
    fn flush_meta(&mut self) -> MFut<'_, Result<(), FtlError>> {
        Box::pin(AnyMedia::flush_meta(self))
    }
    fn checkpoint(&mut self) -> MFut<'_, Result<(), FtlError>> {
        Box::pin(AnyMedia::checkpoint(self))
    }
    fn meta_stats(&self) -> MetaStats {
        AnyMedia::meta_stats(self)
    }
    fn begin_group(&mut self, n: usize) {
        AnyMedia::begin_group(self, n);
    }
    fn end_group(&mut self) {
        AnyMedia::end_group(self);
    }
    fn mount_stats(&self) -> MountStats {
        AnyMedia::mount_stats(self)
    }
    fn inject_read_errors(&mut self, ppn: u32, bits: u16) {
        AnyMedia::inject_read_errors(self, ppn, bits);
    }
    fn inject_program_fail(&mut self, block: usize) {
        AnyMedia::inject_program_fail(self, block);
    }
    fn set_endurance(&mut self, pe_cycles: u32) {
        AnyMedia::set_endurance(self, pe_cycles);
    }
    fn arm_cut(&mut self, n: u32) {
        AnyMedia::arm_cut(self, n);
    }
    fn cut_gone(&self) -> bool {
        AnyMedia::cut_gone(self)
    }
    fn fail_writes_after(&mut self, n: Option<u32>) {
        AnyMedia::fail_writes_after(self, n);
    }
}


/// The media as the firmware reaches it: the [`AnyMedia`], and with the `encryption` feature the inline cipher in front of it.  Its
/// `read` / `write` / `write_ruh` / `write_die` / `peek` encrypt and decrypt every block (see `crypto/sed.rs`); everything else reaches the
/// media through `Deref`, so garbage collection and wear levelling only ever move ciphertext.  Code that takes the media from a
/// [`MediaGuard`] must take `&mut SealedMedia`, not `&mut AnyMedia`, or it would bypass the cipher.
#[derive(Debug)]
pub struct SealedMedia {
    media: AnyMedia,
    #[cfg(feature = "encryption")]
    pub(crate) crypt: Option<alloc::rc::Rc<crate::crypto::sed::Crypt>>,
}

impl Deref for SealedMedia {
    type Target = AnyMedia;
    fn deref(&self) -> &AnyMedia {
        &self.media
    }
}

impl DerefMut for SealedMedia {
    fn deref_mut(&mut self) -> &mut AnyMedia {
        &mut self.media
    }
}

#[cfg(feature = "encryption")]
impl SealedMedia {
    pub async fn read(&mut self, lba: u32, buf: &mut [u8]) -> Result<(), FtlError> {
        self.media.read(lba, buf).await?;
        match &self.crypt {
            Some(c) if self.media.is_mapped(lba) => c.open(lba, buf),
            _ => Ok(()),
        }
    }
    pub async fn peek(&mut self, lba: u32, buf: &mut [u8]) {
        self.media.peek(lba, buf).await;
        if let Some(c) = &self.crypt {
            if self.media.is_mapped(lba) && c.open(lba, buf).is_err() {
                buf.fill(0);
            }
        }
    }
    pub async fn write(&mut self, lba: u32, data: &[u8]) -> Result<(), FtlError> {
        self.sealed_write(lba, data, Place::Any).await
    }
    pub async fn write_ruh(&mut self, lba: u32, data: &[u8], ruh: usize, first_die: usize, ndies: usize) -> Result<(), FtlError> {
        self.sealed_write(lba, data, Place::Ruh { ruh, first_die, ndies }).await
    }
    pub async fn write_die(&mut self, lba: u32, data: &[u8], die: usize) -> Result<(), FtlError> {
        self.sealed_write(lba, data, Place::Die(die)).await
    }

    /// Encrypt (when there is a cipher) and write, where `place` says.
    async fn sealed_write(&mut self, lba: u32, data: &[u8], place: Place) -> Result<(), FtlError> {
        let crypt = self.crypt.clone();
        let sealed = match &crypt {
            Some(c) => Some(c.seal(lba, data)?),
            None => None,
        };
        let d = sealed.as_deref().unwrap_or(data);
        let r = match place {
            Place::Any => self.media.write(lba, d).await,
            Place::Ruh { ruh, first_die, ndies } => self.media.write_ruh(lba, d, ruh, first_die, ndies).await,
            Place::Die(die) => self.media.write_die(lba, d, die).await,
        };
        if let (Some(c), Some(buf)) = (crypt, sealed) {
            c.give_back(buf);
        }
        r
    }
}

/// Where a [`SealedMedia`] write goes.
#[cfg(feature = "encryption")]
#[derive(Clone, Copy)]
enum Place {
    Any,
    /// A reclaim unit handle's die range (FDP).
    Ruh { ruh: usize, first_die: usize, ndies: usize },
    Die(usize),
}

/// The media shared by the controllers of a subsystem: an asynchronous exclusive lock around an [`AnyMedia`].
///
/// * `lock().await` for anything that reaches the flash (and for mutations that must not interleave with it): the guard is held across the
///   awaits of the operation, other lockers wait (FIFO is not promised, wake-ups go to all waiters).
/// * `try_get()` for synchronous readers (counters, the shell): `None` while an operation is in flight.  Nothing blocks.
#[derive(Debug)]
pub struct MediaCell {
    inner: RefCell<SealedMedia>,
    waiters: RefCell<Vec<Waker>>,
    /// The figures SMART, the log pages and telemetry report, as they were the last time the media was free: they stay available while an operation is in flight.
    summary: Cell<Summary>,
    /// How many times `lock()` was granted: lets a writer see that another operation used the media in the meantime.
    grants: Cell<u64>,
}

/// What the reporting paths read without taking the media.
#[derive(Clone, Copy, Default, Debug)]
pub struct Summary {
    pub bad_blocks: u32,
    /// (min, max, mean) erase count.
    pub erase: (u32, u32, u32),
    pub page_progs: u64,
    pub block_erases: u64,
    pub host_writes: u64,
}

#[derive(Debug)]
pub struct MediaGuard<'a> {
    g: Option<RefMut<'a, SealedMedia>>,
    cell: &'a MediaCell,
}

impl MediaCell {
    #[must_use]
    pub fn new(media: AnyMedia) -> Self {
        let media = SealedMedia {
            media,
            #[cfg(feature = "encryption")]
            crypt: None,
        };
        MediaCell { inner: RefCell::new(media), waiters: RefCell::new(Vec::new()), summary: Cell::new(Summary::default()), grants: Cell::new(0) }
    }

    /// How many times `lock()` has been granted so far.
    pub fn grants(&self) -> u64 {
        self.grants.get()
    }

    /// Wait for exclusive access.
    pub fn lock(&self) -> LockFuture<'_> {
        LockFuture { cell: self }
    }

    pub fn into_inner(self) -> AnyMedia {
        self.inner.into_inner().media
    }

    /// Put the inline cipher in front of the media (the subsystem does, when it is built).
    #[cfg(feature = "encryption")]
    pub(crate) fn set_crypt(&self, c: alloc::rc::Rc<crate::crypto::sed::Crypt>) {
        self.inner.borrow_mut().crypt = Some(c);
    }

    /// Exclusive access now, or `None` if an operation holds it.
    pub fn try_get(&self) -> Option<MediaGuard<'_>> {
        self.inner.try_borrow_mut().ok().map(|g| MediaGuard { g: Some(g), cell: self })
    }

    /// Access for a synchronous caller that has no business being here while an operation is in flight (tests, set-up code): panics if the media is busy.
    pub fn get(&self) -> MediaGuard<'_> {
        self.try_get().expect("media is busy (an operation is in flight)")
    }

    /// Live figures when the media is free, the last seen ones while an operation is in flight.
    pub fn summary(&self) -> Summary {
        if let Some(m) = self.try_get() {
            let n = m.nand_stats();
            let s = Summary { bad_blocks: n.bad_blocks, erase: m.erase_spread(), page_progs: n.page_progs, block_erases: n.block_erases, host_writes: m.stats().host_writes };
            self.summary.set(s);
        }
        self.summary.get()
    }

    /// `get()` under the names the tests and set-up code used when this was a `RefCell`.
    #[doc(hidden)]
    pub fn borrow(&self) -> MediaGuard<'_> {
        self.get()
    }

    #[doc(hidden)]
    pub fn borrow_mut(&self) -> MediaGuard<'_> {
        self.get()
    }

    /// (bad blocks, mean erase count) from [`summary`](Self::summary).
    pub fn wear(&self) -> (u32, u32) {
        let s = self.summary();
        (s.bad_blocks, s.erase.2)
    }
}

#[derive(Debug)]
pub struct LockFuture<'a> {
    cell: &'a MediaCell,
}

impl<'a> Future for LockFuture<'a> {
    type Output = MediaGuard<'a>;
    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<MediaGuard<'a>> {
        match self.cell.try_get() {
            Some(g) => {
                self.cell.grants.set(self.cell.grants.get() + 1);
                Poll::Ready(g)
            }
            None => {
                let mut w = self.cell.waiters.borrow_mut();
                if !w.iter().any(|x| x.will_wake(cx.waker())) {
                    w.push(cx.waker().clone());
                }
                Poll::Pending
            }
        }
    }
}

impl Deref for MediaGuard<'_> {
    type Target = SealedMedia;
    fn deref(&self) -> &Self::Target {
        self.g.as_ref().expect("the guard holds the media until it is dropped")
    }
}

impl DerefMut for MediaGuard<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.g.as_mut().expect("the guard holds the media until it is dropped")
    }
}

impl Drop for MediaGuard<'_> {
    fn drop(&mut self) {
        self.g = None; // release the borrow first, then wake
        let ws: Vec<Waker> = core::mem::take(&mut *self.cell.waiters.borrow_mut());
        for w in ws {
            w.wake();
        }
    }
}

/// A small asynchronous mutual-exclusion gate (for a shared staging area that is used across media waits).
#[derive(Debug)]
pub struct Gate {
    busy: Cell<bool>,
    waiters: RefCell<Vec<Waker>>,
}

#[derive(Debug)]
pub struct GateGuard<'a>(&'a Gate);

impl Default for Gate {
    fn default() -> Self {
        Self::new()
    }
}

impl Gate {
    #[must_use]
    pub fn new() -> Self {
        Gate { busy: Cell::new(false), waiters: RefCell::new(Vec::new()) }
    }
    pub fn enter(&self) -> GateFuture<'_> {
        GateFuture(self)
    }
}

#[derive(Debug)]
pub struct GateFuture<'a>(&'a Gate);

impl<'a> Future for GateFuture<'a> {
    type Output = GateGuard<'a>;
    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<GateGuard<'a>> {
        let g = self.0;
        if !g.busy.get() {
            g.busy.set(true);
            Poll::Ready(GateGuard(g))
        } else {
            let mut w = g.waiters.borrow_mut();
            if !w.iter().any(|x| x.will_wake(cx.waker())) {
                w.push(cx.waker().clone());
            }
            Poll::Pending
        }
    }
}

impl Drop for GateGuard<'_> {
    fn drop(&mut self) {
        self.0.busy.set(false);
        let ws: Vec<Waker> = core::mem::take(&mut *self.0.waiters.borrow_mut());
        for w in ws {
            w.wake();
        }
    }
}
