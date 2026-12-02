//! The NAND driver interface: what the flash translation layer needs from the flash, and nothing else.
//!
//! `Ftl<N: NandDriver>` (src/hw/ftl.rs) does the translation, allocation, garbage collection and wear leveling on top of this;
//! the controller firmware talks to the FTL through [`Media`](crate::media::Media).  The simulated array (`hw/nand.rs`, `Nand`) is the
//! only implementation; a driver for a real NAND controller or for a file-backed array (docs/MEDIA.md) implements the same trait.
//!
//! Like the model, the interface is **synchronous and returns completion times** (the operation is accounted on the driver's own
//! die / channel clocks; the caller sleeps until the returned time).  A driver for real flash completes by interrupt and needs an
//! asynchronous form of `read` / `program` / `erase`; that is not done here.  The geometry (channels, dies, blocks, pages, page size)
//! is the compile-time constants of `config.rs`, shared by both sides: a driver must match them.

use crate::nand::{NandStats, NandStatus, Oob, PowerCutReport, ReadResult};

#[allow(async_fn_in_trait)]
pub trait NandDriver {
    /// What this driver is (the shell's `nand`).
    fn kind(&self) -> &'static str {
        "NAND driver"
    }

    // ---- operations -------------------------------------------------------------------------------
    /// Timed page read with ECC and read retry.  The data is returned in `buf` even for an unprogrammed (erased, all ones) page.
    async fn read(&mut self, ppn: u32, buf: &mut [u8], t: u64) -> ReadResult;
    /// Timed page program of `data` with the page's out-of-band record (`lba`, write sequence `seq`).  Pages in a block are
    /// programmed in order; programming an already programmed page is a bug of the caller.  Returns `(completion time, status)`.
    async fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64, t: u64) -> (u64, NandStatus);
    /// Timed block erase (global block number).  A block over its endurance becomes bad and the erase fails.
    async fn erase(&mut self, gb: usize, t: u64) -> (u64, NandStatus);

    // ---- untimed access and block state ---------------------------------------------------------------
    /// The stored page data without timing, ECC or error injection.
    async fn peek(&mut self, ppn: u32, buf: &mut [u8]);
    /// The page's out-of-band record (`programmed` is false for an erased page).
    fn oob(&self, ppn: u32) -> &Oob;
    fn is_bad(&self, gb: usize) -> bool;
    /// Program / erase cycles the block has seen.
    fn pe_cycles(&self, gb: usize) -> u32;
    /// The next page of the block that may be programmed (`PAGES_PER_BLOCK` when full).
    fn next_page(&self, gb: usize) -> usize;

    // ---- counters and power ---------------------------------------------------------------------------
    /// When die `die` is free again (all its planes); `None` when the driver does not track it.
    fn die_free_at(&self, _die: usize) -> Option<u64> {
        None
    }
    fn stats(&self) -> &NandStats;
    fn stats_reset(&mut self);
    /// Power cycle: the array contents stay, the per-die / per-channel busy times are forgotten.
    fn reset_timing(&mut self);
    /// Power is lost at time `t`: the operations still running are cut short (torn pages, interrupted erases).  The model does it to its array;
    /// a driver for real flash has nothing to do, the flash does it by itself.
    fn power_cut(&mut self, _t: u64) -> PowerCutReport {
        PowerCutReport::default()
    }

    /// The next program belongs to write group `id` (page `idx` of `n`): the driver stores the tag in the page's out-of-band record, where
    /// mount finds it.  A driver that cannot (the default) gives no atomicity across a power loss for multi-block writes.
    fn tag_next_program(&mut self, _id: u32, _idx: u16, _n: u16) {}

    // ---- bad blocks (`hw/bbt.rs`) -----------------------------------------------------------------------
    /// The bad-block marker byte of block `gb` (what the spare area of its first page holds): `0xFF` for a good block, anything else for a block marked
    /// bad at the factory or since.  The default derives it from `is_bad`.
    fn block_marker(&self, gb: usize) -> u8 {
        if self.is_bad(gb) {
            0x00
        } else {
            0xFF
        }
    }
    /// Write the grown-bad marker into block `gb` (the FTL retired it).  A driver without markers has nothing to do.
    async fn mark_block_bad(&mut self, _gb: usize) {}

    // ---- simulation hooks (default: nothing; hardware cannot inject faults) -------------------------------
    /// Add `bits` raw bit errors to page `ppn` until its block is erased.
    fn inject_read_errors(&mut self, _ppn: u32, _bits: u16) {}
    /// Make the next program in global block `gb` fail.
    fn inject_program_fail(&mut self, _gb: usize) {}
    /// Set the program / erase endurance limit of every block.
    fn set_endurance(&mut self, _pe_cycles: u32) {}
}
