//! The NAND driver interface: what the flash translation layer needs from the flash, and nothing else.
//!
//! `Ftl<N: NandDriver>` (src/hw/ftl.rs) does the translation, allocation, garbage collection and wear leveling on top of this;
//! the controller firmware talks to the FTL through [`Media`](crate::media::Media).  The simulated array (`hw/nand.rs`, `Nand`) is the
//! only implementation; a driver for a real NAND controller or for a file-backed array (docs/MEDIA.md) implements the same trait.
//!
//! `read` / `program` / `erase` are asynchronous: they resolve when the operation is done (the model's at once, a driver for real flash when its
//! completion interrupt fires; `nand_async.rs` adapts a stateless one).  The geometry (channels, dies, blocks, pages, page size)
//! is the compile-time constants of `config.rs`, shared by both sides: a driver must match them.

use crate::nand::{NandStats, NandStatus, Oob, PowerCutReport, ReadResult};

#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait NandDriver {
    /// What this driver is (the shell's `nand`).
    fn kind(&self) -> &'static str {
        "NAND driver"
    }

    // ---- operations -------------------------------------------------------------------------------
    /// Page read with ECC and read retry.  The data is returned in `buf` even for an unprogrammed (erased, all ones) page.
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadResult;
    /// Page program of `data` with the page's out-of-band record (`lba`, write sequence `seq`).  Pages in a block are
    /// programmed in order; programming an already programmed page is a bug of the caller.
    async fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64) -> NandStatus;
    /// Block erase (global block number).  A block over its endurance becomes bad and the erase fails.
    async fn erase(&mut self, gb: usize) -> NandStatus;

    // ---- direct access and block state ---------------------------------------------------------------
    /// The stored page data without ECC or error injection.
    async fn peek(&mut self, ppn: u32, buf: &mut [u8]);
    /// The page's out-of-band record (`programmed` is false for an erased page).
    fn oob(&self, ppn: u32) -> &Oob;
    fn is_bad(&self, gb: usize) -> bool;
    /// Program / erase cycles the block has seen.
    fn pe_cycles(&self, gb: usize) -> u32;
    /// The next page of the block that may be programmed (`PAGES_PER_BLOCK` when full).
    fn next_page(&self, gb: usize) -> usize;

    // ---- counters and power ---------------------------------------------------------------------------
    fn stats(&self) -> &NandStats;
    fn stats_reset(&mut self);
    /// Power is lost: an armed cut ([`NandDriver::arm_cut`]) tears the operation it fell in and undoes the later ones.  The model does it to
    /// its array; a driver for real flash has nothing to do, the flash does it by itself.
    fn power_cut(&mut self) -> PowerCutReport {
        PowerCutReport::default()
    }
    /// Simulation: arm a power cut after `n` more programs / erases (see `nand.rs`).  Default: nothing (no cut is simulated).
    fn arm_cut(&mut self, _n: u32) {}
    /// Simulation: has the armed cut happened (later operations will be undone)?
    fn cut_gone(&self) -> bool {
        false
    }

    /// The next program belongs to write group `id` (page `idx` of `n`): the driver stores the tag in the page's out-of-band record, where
    /// mount finds it.  A driver that cannot (the default) gives no atomicity across a power loss for multi-block writes.
    fn tag_next_program(&mut self, _id: u32, _idx: u16, _n: u16) {}

    // ---- per-page metadata (the host's metadata / protection information of the block the page holds) -----------------------
    /// The most metadata bytes the driver stores with a page, beside the data and the record (0: none; the drive then offers no LBA
    /// format with metadata).  At most [`PAGE_MD_MAX`](crate::nand::PAGE_MD_MAX).
    fn md_capacity(&self) -> usize {
        0
    }
    /// Keep `ms` bytes of metadata per page from now on (at most [`Self::md_capacity`]): the largest metadata size of the LBA formats in use,
    /// so a drive without metadata formats keeps none.  Pages programmed before keep their first `min(old, ms)` bytes.  Called when a
    /// format changes, never on the I/O path.
    fn set_md_size(&mut self, _ms: usize) {}
    /// The metadata size set by [`Self::set_md_size`].
    fn md_size(&self) -> usize {
        0
    }
    /// The next program stores `md` (at most the metadata size; longer is cut) with its page, in the same operation: a power loss
    /// keeps both or neither.
    fn md_next_program(&mut self, _md: &[u8]) {}
    /// The metadata stored with page `ppn` into `out`; its length (0: none: erased, torn, or programmed without metadata).  Valid at any
    /// time for an array the driver holds, and for one it reads through, right after a `read` of that page.
    fn page_md(&mut self, _ppn: u32, _out: &mut [u8]) -> usize {
        0
    }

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
