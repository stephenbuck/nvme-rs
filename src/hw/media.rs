//! The media interface the controller firmware uses: logical-block read / write / trim, background work, and the counters.
//!
//! Everything the controller does with flash goes through [`Media`]; nothing outside `hw/` names `Ftl` or `Nand`.  The model
//! (`Ftl` over `Nand`, with a virtual clock) is the only implementation.  A real NAND driver, or a proxy that forwards
//! these calls to another core, implements the same trait (docs/MEDIA.md).
//!
//! The operations that reach the flash (`read`, `write`, `write_ruh`, `peek`, `background`, `format_namespace`) are **asynchronous**: they return a boxed
//! future (the trait is used as `dyn Media`), which resolves when the NAND driver's operations have completed.  The model's driver completes at once
//! and reports the virtual time at which the flash would be done (the caller sleeps until then); a driver for real flash suspends until its completion
//! interrupt, and the executor runs other tasks meanwhile.  Everything else (mapping lookups, trim, counters) is synchronous.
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
    /// Read logical block `lba` into `buf` (one page); returns (time the data is ready, result).
    fn read<'a>(&'a mut self, lba: u32, buf: &'a mut [u8], t: u64) -> MFut<'a, (u64, Result<(), FtlError>)>;
    /// Write one page; returns the time the program completes.
    fn write<'a>(&'a mut self, lba: u32, data: &'a [u8], t: u64) -> MFut<'a, Result<u64, FtlError>>;
    /// Write into reclaim unit handle `ruh` across `ndies` dies from `first_die` (Flexible Data Placement).
    fn write_ruh<'a>(&'a mut self, lba: u32, data: &'a [u8], t: u64, ruh: usize, first_die: usize, ndies: usize) -> MFut<'a, Result<u64, FtlError>>;
    /// Write one page to die `die` (zone-to-die mapping).  A medium without placement control writes it anywhere.
    fn write_die<'a>(&'a mut self, lba: u32, data: &'a [u8], t: u64, _die: usize) -> MFut<'a, Result<u64, FtlError>> {
        self.write(lba, data, t)
    }
    /// Deallocate one logical block.
    fn trim(&mut self, lba: u32);
    /// The stored data of `lba` without timing or error injection (zeros if unmapped).
    fn peek<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, ()>;
    fn is_mapped(&self, lba: u32) -> bool;
    /// Physical page holding `lba`.
    fn lookup(&self, lba: u32) -> Option<u32>;

    // ---- background work and maintenance ----------------------------------------------
    fn bg_needed(&self) -> bool;
    /// One step of garbage collection / wear leveling / refresh; the time it ends, or `None` if there was nothing to do.
    fn background(&mut self, t: u64) -> MFut<'_, Option<u64>>;
    /// Format NVM / Sanitize: forget every mapping (and optionally erase); returns the completion time.
    fn format_namespace(&mut self, t: u64, erase: bool) -> MFut<'_, u64>;
    fn set_wl_params(&mut self, enabled: bool, delta: u32, interval: u32);

    // ---- state the controller reports -------------------------------------------------
    fn free_blocks(&self) -> usize;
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
    /// When die `die` finishes the work it has (virtual ns); `None` when the medium does not report it.
    fn die_free_at(&self, _die: usize) -> Option<u64> {
        None
    }
    fn nand_stats_reset(&mut self);

    // ---- power ---------------------------------------------------------------------
    /// Power cycle: what is on the flash survives, everything volatile (timing, caches) is rebuilt, the mapping is recovered from the flash.
    fn power_cycle(self: Box<Self>) -> Box<dyn Media>;

    // ---- metadata on flash (checkpoint, journal; `hw/ftl/meta.rs`) --------------------
    /// Make the metadata durable (pending TRIM journal records); returns the time they are on the flash.  A medium without metadata returns `t`.
    fn flush_meta<'a>(&'a mut self, t: u64) -> MFut<'a, Result<u64, FtlError>> {
        Box::pin(async move { Ok(t) })
    }
    /// Write a complete checkpoint of the mapping now; returns the time it is durable.
    fn checkpoint<'a>(&'a mut self, t: u64) -> MFut<'a, Result<u64, FtlError>> {
        Box::pin(async move { Ok(t) })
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
}

use crate::ftl::Ftl;
use crate::nand_driver::NandDriver;

/// The simulated media: the flash translation layer over the NAND model.
impl<N: NandDriver + 'static> Media for Ftl<N> {
    fn backend(&self) -> (&'static str, Option<&'static str>) {
        ("FTL", Some(self.nand.kind()))
    }
    fn read<'a>(&'a mut self, lba: u32, buf: &'a mut [u8], t: u64) -> MFut<'a, (u64, Result<(), FtlError>)> {
        Box::pin(Ftl::<N>::read(self, lba, buf, t))
    }
    fn write<'a>(&'a mut self, lba: u32, data: &'a [u8], t: u64) -> MFut<'a, Result<u64, FtlError>> {
        Box::pin(Ftl::<N>::write(self, lba, data, t))
    }
    fn write_ruh<'a>(&'a mut self, lba: u32, data: &'a [u8], t: u64, ruh: usize, first_die: usize, ndies: usize) -> MFut<'a, Result<u64, FtlError>> {
        Box::pin(Ftl::<N>::write_ruh(self, lba, data, t, ruh, first_die, ndies))
    }
    fn write_die<'a>(&'a mut self, lba: u32, data: &'a [u8], t: u64, die: usize) -> MFut<'a, Result<u64, FtlError>> {
        Box::pin(Ftl::<N>::write_die(self, lba, data, t, die))
    }
    fn trim(&mut self, lba: u32) {
        Ftl::<N>::trim(self, lba)
    }
    fn peek<'a>(&'a mut self, lba: u32, buf: &'a mut [u8]) -> MFut<'a, ()> {
        Box::pin(Ftl::<N>::peek(self, lba, buf))
    }
    fn is_mapped(&self, lba: u32) -> bool {
        Ftl::<N>::is_mapped(self, lba)
    }
    fn block_info(&self, gb: usize) -> Option<(u32, bool)> {
        Ftl::<N>::block_info(self, gb)
    }
    fn lookup(&self, lba: u32) -> Option<u32> {
        Ftl::<N>::lookup(self, lba)
    }
    fn block_state(&self, gb: usize) -> Option<(char, u16, bool)> {
        Ftl::<N>::block_state(self, gb)
    }
    fn bg_needed(&self) -> bool {
        Ftl::<N>::bg_needed(self)
    }
    fn background(&mut self, t: u64) -> MFut<'_, Option<u64>> {
        Box::pin(Ftl::<N>::background(self, t))
    }
    fn format_namespace(&mut self, t: u64, erase: bool) -> MFut<'_, u64> {
        Box::pin(Ftl::<N>::format_namespace(self, t, erase))
    }
    fn set_wl_params(&mut self, enabled: bool, delta: u32, interval: u32) {
        Ftl::<N>::set_wl_params(self, enabled, delta, interval)
    }
    fn free_blocks(&self) -> usize {
        Ftl::<N>::free_blocks(self)
    }
    fn erase_spread(&self) -> (u32, u32, u32) {
        Ftl::<N>::erase_spread(self)
    }
    fn valid_pages(&self) -> u32 {
        Ftl::<N>::valid_pages(self)
    }
    fn fdp_configure(&mut self, mode: Option<bool>) {
        Ftl::<N>::fdp_configure(self, mode)
    }
    fn fdp_mode(&self) -> Option<bool> {
        Ftl::<N>::fdp_mode(self)
    }
    fn ruh_update(&mut self, ruh: usize, first_die: usize, ndies: usize) -> bool {
        Ftl::<N>::ruh_update(self, ruh, first_die, ndies)
    }
    fn ruh_available(&self, ruh: usize, first_die: usize, ndies: usize) -> u64 {
        Ftl::<N>::ruh_available(self, ruh, first_die, ndies)
    }
    fn ruh_pages(&self, ruh: usize) -> u64 {
        Ftl::<N>::ruh_pages(self, ruh)
    }
    fn ruh_blocks(&self, ruh: usize) -> usize {
        Ftl::<N>::ruh_blocks(self, ruh)
    }
    fn stats(&self) -> &FtlStats {
        &self.stats
    }
    fn stats_reset(&mut self) {
        Ftl::<N>::stats_reset(self)
    }
    fn nand_stats(&self) -> &NandStats {
        self.nand.stats()
    }
    fn die_free_at(&self, die: usize) -> Option<u64> {
        self.nand.die_free_at(die)
    }
    fn nand_stats_reset(&mut self) {
        self.nand.stats_reset()
    }
    fn power_cycle(self: Box<Self>) -> Box<dyn Media> {
        let mut nand = (*self).into_nand();
        // power is lost now: the operations still running on the flash are cut short (torn pages, interrupted erases)
        nand.power_cut(crate::time::now_ns());
        nand.reset_timing();
        let mut ftl = Ftl::new(nand);
        ftl.rebuild();
        Box::new(ftl)
    }
    fn flush_meta<'a>(&'a mut self, t: u64) -> MFut<'a, Result<u64, FtlError>> {
        Box::pin(Ftl::<N>::flush_meta(self, t))
    }
    fn checkpoint<'a>(&'a mut self, t: u64) -> MFut<'a, Result<u64, FtlError>> {
        Box::pin(Ftl::<N>::checkpoint(self, t))
    }
    fn meta_stats(&self) -> MetaStats {
        Ftl::<N>::meta_stats(self)
    }
    fn begin_group(&mut self, n: usize) {
        Ftl::<N>::begin_group(self, n)
    }
    fn end_group(&mut self) {
        Ftl::<N>::end_group(self)
    }
    fn mount_stats(&self) -> MountStats {
        Ftl::<N>::mount_stats(self)
    }
    fn inject_read_errors(&mut self, ppn: u32, bits: u16) {
        self.nand.inject_read_errors(ppn, bits)
    }
    fn inject_program_fail(&mut self, block: usize) {
        self.nand.inject_program_fail(block)
    }
    fn set_endurance(&mut self, pe_cycles: u32) {
        self.nand.set_endurance(pe_cycles)
    }
}

/// A new drive on the simulated media (fixed seed, `INITIAL_BAD_BLOCKS` factory bad blocks).  The only place the default
/// implementation is chosen: to put a driver under the firmware, pass your own `Box<dyn Media>` to `Ssd::with_media`.
/// A RAM disk of the full logical capacity (`RamMedia`): no FTL, no flash model.
pub fn ram() -> Box<dyn Media> {
    crate::ram_media::RamMedia::new().boxed()
}

pub fn model() -> Box<dyn Media> {
    Box::new(Ftl::new(crate::nand::Nand::new(0xC0FFEE, crate::config::INITIAL_BAD_BLOCKS)))
}


/// The media shared by the controllers of a subsystem: an asynchronous exclusive lock around `Box<dyn Media>`.
///
/// * `lock().await` for anything that reaches the flash (and for mutations that must not interleave with it): the guard is held across the
///   awaits of the operation, other lockers wait (FIFO is not promised, wake-ups go to all waiters).
/// * `try_get()` for synchronous readers (counters, the shell): `None` while an operation is in flight.  Nothing blocks.
pub struct MediaCell {
    inner: RefCell<Box<dyn Media>>,
    waiters: RefCell<Vec<Waker>>,
    /// The figures SMART, the log pages and telemetry report, as they were the last time the media was free: they stay available while an operation is in flight.
    summary: Cell<Summary>,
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

pub struct MediaGuard<'a> {
    g: Option<RefMut<'a, Box<dyn Media>>>,
    cell: &'a MediaCell,
}

impl MediaCell {
    pub fn new(media: Box<dyn Media>) -> Self {
        MediaCell { inner: RefCell::new(media), waiters: RefCell::new(Vec::new()), summary: Cell::new(Summary::default()) }
    }

    /// Wait for exclusive access.
    pub fn lock(&self) -> LockFuture<'_> {
        LockFuture { cell: self }
    }

    pub fn into_inner(self) -> Box<dyn Media> {
        self.inner.into_inner()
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

pub struct LockFuture<'a> {
    cell: &'a MediaCell,
}

impl<'a> Future for LockFuture<'a> {
    type Output = MediaGuard<'a>;
    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<MediaGuard<'a>> {
        match self.cell.try_get() {
            Some(g) => Poll::Ready(g),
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
    type Target = Box<dyn Media>;
    fn deref(&self) -> &Self::Target {
        self.g.as_ref().unwrap()
    }
}

impl DerefMut for MediaGuard<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.g.as_mut().unwrap()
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
pub struct Gate {
    busy: Cell<bool>,
    waiters: RefCell<Vec<Waker>>,
}

pub struct GateGuard<'a>(&'a Gate);

impl Default for Gate {
    fn default() -> Self {
        Self::new()
    }
}

impl Gate {
    pub fn new() -> Self {
        Gate { busy: Cell::new(false), waiters: RefCell::new(Vec::new()) }
    }
    pub fn enter(&self) -> GateFuture<'_> {
        GateFuture(self)
    }
}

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
