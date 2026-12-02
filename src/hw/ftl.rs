//! Flash Translation Layer: page-level mapping, garbage collection, wear
//! leveling, bad-block management, read-refresh, power-loss mapping rebuild.
//!
//! * L2P table maps each 4 KiB LBA to a physical page (out-of-place updates).
//! * Host writes go to one open block per die (round-robin -> parallelism).
//! * GC relocations use separate open blocks (hot/cold separation), striped
//!   across all dies so relocation programs run in parallel.
//! * Dynamic WL: a new block is the least-worn free block.
//! * Static  WL: when the erase-count spread is large, the coldest data is
//!   moved onto the most-worn free block so young blocks rejoin the pool.
//! * Blocks that fail program/erase or show high ECC load are relocated and
//!   retired / refreshed.
//!
//! All timed calls take the issue time `t` and return the completion time.

use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;

use crate::util::bits::BitSet;

use crate::config::*;
use crate::nand::*;
use crate::nand_driver::NandDriver;

mod meta;
pub use meta::{MetaStats, MountStats, JREC_PER_PAGE, META_LBA};
use meta::MetaState;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum BlkState {
    Free,
    Open,
    Full,
    Bad,
}

#[derive(Clone, Copy)]
struct Blk {
    state: BlkState,
    reloc: bool,  // ECC load high: relocate (refresh) this block
    retire: bool, // program failure: relocate, then retire
    valid: u16,   // number of valid pages
    ruh: u8,      // reclaim unit handle the block was opened for (`NO_RUH` = not placed by FDP)
    meta: bool,   // holds checkpoint / journal pages (`meta.rs`): never garbage collected
    dep: u64,     // the block may be erased once the programs that replaced its pages (`program_lba`) are done: the latest of their completion times
}

/// The die of a lane: lanes go round the dies first, so neighbouring writes use different dies (and channels), then the next plane.
fn lane_die(lane: usize) -> usize {
    lane % NUM_DIES
}

/// The plane of a lane.
fn lane_plane(lane: usize) -> usize {
    lane / NUM_DIES
}

/// Blocks not opened by an FDP write point.
pub const NO_RUH: u8 = 0xFF;
/// Reclaim unit handles the FTL can keep write points for.
pub const MAX_RUH: usize = 4;

/// A write point: the block currently being filled by one write stream.
#[derive(Clone, Copy)]
struct Wp {
    gb: Option<usize>,
    next: usize,
}

impl Wp {
    const NONE: Wp = Wp { gb: None, next: 0 };
}

/// Which write stream a program belongs to.
#[derive(Clone, Copy)]
enum Stream {
    Host(usize), // one per lane (die, plane): see `lane_die` / `lane_plane`
    Gc(usize),   // one per lane (striped relocation)
    Ruh(usize, usize), // FDP: (reclaim unit handle, die)
    GcRuh(usize, usize), // FDP, persistently isolated: relocation of a handle's data stays in the handle
    Zone(usize), // zoned namespace with zone-to-die mapping: one write point per die

    Wl,          // static wear leveling (most-worn blocks)
}

#[derive(Clone, Copy)]
enum RelocDst {
    Gc,
    Wl,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FtlError {
    /// Uncorrectable media error.
    Media,
    /// Out of free flash.
    NoSpace,
}

#[derive(Clone, Default, Debug)]
pub struct FtlStats {
    pub host_writes: u64,
    pub host_reads: u64,
    pub host_trims: u64,
    pub gc_runs: u64,
    pub gc_pages_moved: u64,
    pub fg_gc_stalls: u64,
    pub wl_runs: u64,
    pub wl_pages_moved: u64,
    pub program_failures: u64,
    pub lost_pages: u64,
    pub blocks_retired: u64,
    pub refresh_flagged: u64,
}

pub struct Ftl<N: NandDriver = Nand> {
    /// The NAND driver this FTL manages (public for inspection).
    pub nand: N,
    l2p: L2p,
    page_valid: BitSet, // set = this PPN is the live copy of its LBA (one bit per page)
    /// One page of scratch for relocation (allocated once; GC / wear leveling / refresh never allocate).
    bounce: Box<[u8]>,
    blk: Vec<Blk>,
    free_blocks: usize,
    wp_host: [Wp; NUM_LANES],
    wp_gc: [Wp; NUM_LANES],
    wp_wl: Wp,
    /// FDP write points, per reclaim unit handle and die (used only while `fdp` is set).
    wp_ruh: [[Wp; NUM_DIES]; MAX_RUH],
    wp_gcr: [[Wp; NUM_DIES]; MAX_RUH],
    wp_zone: [Wp; NUM_DIES],
    /// FDP mode: `Some(persistently_isolated)`.
    fdp: Option<bool>,
    ruh_pages: [u64; MAX_RUH],
    seq_counter: u64,
    rr_die: usize,
    gc_rr: usize,
    wl_enabled: bool,
    wl_delta: u32,
    wl_interval: u32,
    erases_since_wl: u32,
    pub stats: FtlStats,
    meta: MetaState,
    /// When the last program issued so far completes.  A block is erased, and a checkpoint committed, only after this time: an old copy
    /// must outlive the new copy it is replaced by until that one is on the flash (a power loss in between must not lose both).
    prog_done: u64,
    /// An atomic multi-block host write in progress: (group id, index of the next page, pages in the group).  Its pages are tagged in the
    /// out-of-band area so mount can tell a group a power loss cut in two; no checkpoint is taken while one is open.
    grp: Option<(u32, u16, u16)>,
}

impl<N: NandDriver> Ftl<N> {
    /// Take ownership of a NAND driver and format it (all good blocks free).
    pub fn new(nand: N) -> Self {
        let mut f = Ftl {
            nand,
            l2p: L2p::new(FTL_LBAS),
            page_valid: BitSet::new(TOTAL_PAGES),
            bounce: vec![0u8; PAGE_SIZE].into_boxed_slice(),
            blk: vec![Blk { state: BlkState::Free, reloc: false, retire: false, valid: 0, ruh: NO_RUH, meta: false, dep: 0 }; TOTAL_BLOCKS],
            free_blocks: 0,
            wp_host: [Wp::NONE; NUM_LANES],
            wp_gc: [Wp::NONE; NUM_LANES],
            wp_wl: Wp::NONE,
            wp_ruh: [[Wp::NONE; NUM_DIES]; MAX_RUH],
            wp_gcr: [[Wp::NONE; NUM_DIES]; MAX_RUH],
            wp_zone: [Wp::NONE; NUM_DIES],
            fdp: None,
            ruh_pages: [0; MAX_RUH],
            seq_counter: 1,
            rr_die: 0,
            gc_rr: 0,
            wl_enabled: true,
            wl_delta: WL_DELTA,
            wl_interval: WL_ERASE_INTERVAL,
            erases_since_wl: 0,
            stats: FtlStats::default(),
            meta: MetaState::new(),
            prog_done: 0,
            grp: None,
        };
        f.format();
        f
    }

    /// Give the NAND array back (used to emulate a power cycle: the media
    /// survives, all FTL RAM state is dropped).
    pub fn into_nand(self) -> N {
        self.nand
    }

    /// Fresh drive: empty mapping, every good block free.
    pub fn format(&mut self) {
        self.l2p.clear();
        self.page_valid.clear();
        self.free_blocks = 0;
        for gb in 0..TOTAL_BLOCKS {
            let bad = self.nand.is_bad(gb);
            self.blk[gb] = Blk {
                state: if bad { BlkState::Bad } else { BlkState::Free },
                reloc: false,
                retire: false,
                valid: 0,
                ruh: NO_RUH,
                meta: false,
                dep: 0,
            };
            if !bad {
                self.free_blocks += 1;
            }
        }
        self.reset_write_points();
        self.meta = MetaState::new();
        self.prog_done = 0;
        self.grp = None;
        self.seq_counter = 1;
        self.rr_die = 0;
        self.gc_rr = 0;
        self.erases_since_wl = 0;
        self.stats = FtlStats::default();
    }

    fn reset_write_points(&mut self) {
        self.wp_host = [Wp::NONE; NUM_LANES];
        self.wp_gc = [Wp::NONE; NUM_LANES];
        self.wp_wl = Wp::NONE;
        self.wp_ruh = [[Wp::NONE; NUM_DIES]; MAX_RUH];
        self.wp_gcr = [[Wp::NONE; NUM_DIES]; MAX_RUH];
        self.wp_zone = [Wp::NONE; NUM_DIES];
    }

    /// Power-loss recovery, synchronously (the simulator's flash answers at once): see [`Ftl::mount`].  The mapping is rebuilt from the
    /// newest complete checkpoint, the journal and the pages programmed since (`meta.rs`); torn pages are skipped.  The retire / refresh
    /// flags are not persistent.
    pub fn rebuild(&mut self) {
        embassy_futures::block_on(self.mount());
    }

    // ---- write points & allocation ----------------------------------------

    fn wp(&self, s: Stream) -> Wp {
        match s {
            Stream::Host(d) => self.wp_host[d],
            Stream::Gc(d) => self.wp_gc[d],
            Stream::Ruh(h, d) => self.wp_ruh[h][d],
            Stream::GcRuh(h, d) => self.wp_gcr[h][d],
            Stream::Zone(d) => self.wp_zone[d],
            Stream::Wl => self.wp_wl,
        }
    }

    fn set_wp(&mut self, s: Stream, w: Wp) {
        match s {
            Stream::Host(d) => self.wp_host[d] = w,
            Stream::Gc(d) => self.wp_gc[d] = w,
            Stream::Ruh(h, d) => self.wp_ruh[h][d] = w,
            Stream::GcRuh(h, d) => self.wp_gcr[h][d] = w,
            Stream::Zone(d) => self.wp_zone[d] = w,
            Stream::Wl => self.wp_wl = w,
        }
    }

    fn pick_free(&self, lo: usize, hi: usize, plane: Option<usize>, worn: bool) -> Option<usize> {
        let mut best: Option<(usize, u32)> = None;
        for gb in lo..hi {
            if self.blk[gb].state != BlkState::Free || plane.is_some_and(|p| gb_to_plane(gb) != p) {
                continue;
            }
            let pe = self.nand.pe_cycles(gb);
            let better = match best {
                None => true,
                Some((_, bp)) => (worn && pe > bp) || (!worn && pe < bp),
            };
            if better {
                best = Some((gb, pe));
            }
        }
        best.map(|(gb, _)| gb)
    }

    /// Take a free block.  Normal streams get the LEAST-worn block (dynamic
    /// wear leveling); the static-WL stream asks for the MOST-worn so cold
    /// data parks there.  A die hint spreads host streams over dies; it falls
    /// back to any die when that die has no free block.
    fn alloc_block(&mut self, die_hint: Option<usize>, plane_hint: Option<usize>, worn: bool) -> Option<usize> {
        let mut gb = None;
        if let Some(d) = die_hint {
            // the lane's own plane first, then any plane of the die
            gb = self.pick_free(d * BLOCKS_PER_DIE, (d + 1) * BLOCKS_PER_DIE, plane_hint, worn);
            if gb.is_none() && plane_hint.is_some() {
                gb = self.pick_free(d * BLOCKS_PER_DIE, (d + 1) * BLOCKS_PER_DIE, None, worn);
            }
        }
        if gb.is_none() {
            gb = self.pick_free(0, TOTAL_BLOCKS, None, worn);
        }
        let g = gb?;
        self.blk[g].state = BlkState::Open;
        self.blk[g].valid = 0;
        self.blk[g].ruh = NO_RUH;
        self.free_blocks -= 1;
        Some(g)
    }

    /// Next physical page of a stream, opening a new block if needed.
    fn wp_get(&mut self, s: Stream, die_hint: Option<usize>, worn: bool) -> Option<u32> {
        let mut w = self.wp(s);
        if w.gb.is_none() {
            // a lane stream is tied to one plane of its die; the other streams take any plane
            let (die_hint, plane) = match s {
                Stream::Host(l) | Stream::Gc(l) => (Some(lane_die(l)), Some(lane_plane(l))),
                _ => (die_hint, None),
            };
            let gb = self.alloc_block(die_hint, plane, worn)?;
            if let Stream::Ruh(h, _) | Stream::GcRuh(h, _) = s {
                self.blk[gb].ruh = h as u8;
            }
            w = Wp { gb: Some(gb), next: 0 };
            self.set_wp(s, w);
        }
        Some((w.gb? * PAGES_PER_BLOCK + w.next) as u32)
    }

    fn wp_advance(&mut self, s: Stream) {
        let mut w = self.wp(s);
        w.next += 1;
        if w.next >= PAGES_PER_BLOCK {
            if let Some(g) = w.gb {
                self.blk[g].state = BlkState::Full;
            }
            w = Wp::NONE;
        }
        self.set_wp(s, w);
    }

    fn wp_abandon(&mut self, s: Stream) {
        let w = self.wp(s);
        if let Some(g) = w.gb {
            self.blk[g].state = BlkState::Full;
        }
        self.set_wp(s, Wp::NONE);
    }

    fn invalidate(&mut self, ppn: u32) {
        let p = ppn as usize;
        if self.page_valid.contains(p as u32) {
            self.page_valid.remove(p as u32);
            let gb = ppn_to_gb(ppn);
            assert!(self.blk[gb].valid > 0);
            self.blk[gb].valid -= 1;
        }
    }

    /// Program one LBA via a write stream.  Handles program failure: the
    /// failing block is closed and flagged for retirement, and the write is
    /// retried in another block.  Returns the program completion time.
    async fn program_lba(
        &mut self,
        lba: u32,
        data: &[u8],
        s: Stream,
        die_hint: Option<usize>,
        worn: bool,
        mut t: u64,
    ) -> Result<u64, FtlError> {
        for _ in 0..4 {
            let ppn = self.wp_get(s, die_hint, worn).ok_or(FtlError::NoSpace)?;
            let gb = ppn_to_gb(ppn);
            let seq = self.seq_counter;
            self.seq_counter += 1;
            let tagged = matches!(s, Stream::Host(_) | Stream::Ruh(..));
            if let (true, Some((id, idx, n))) = (tagged, self.grp) {
                self.nand.tag_next_program(id, idx, n);
            }
            let (done, st) = self.nand.program(ppn, data, lba, seq, t).await;
            if st == NandStatus::Ok {
                if let (true, Some(g)) = (tagged, self.grp.as_mut()) {
                    g.1 += 1;
                }
                if let Some(old) = self.l2p.get(lba as usize) {
                    self.invalidate(old); // out-of-place update
                    let og = ppn_to_gb(old);
                    self.blk[og].dep = self.blk[og].dep.max(done); // the old copy must outlive this program
                }
                self.l2p.set(lba as usize, Some(ppn));
                self.page_valid.insert(ppn);
                self.blk[gb].valid += 1;
                self.meta.since_ckpt += 1;
                self.prog_done = self.prog_done.max(done);
                self.wp_advance(s);
                return Ok(done);
            }
            self.stats.program_failures += 1; // bad-block handling
            self.blk[gb].retire = true;
            self.wp_abandon(s);
            t = done;
        }
        Err(FtlError::NoSpace)
    }

    // ---- garbage collection / relocation -----------------------------------

    /// Move all valid pages out of block `gb` into the destination stream(s)
    /// (round-robin across dies for GC so programs run in parallel), then
    /// erase it (or retire it).  Reads are issued back-to-back (the die
    /// timelines model the overlap); each program starts when its own read
    /// completes.  Returns `(completed_ok, done_time, pages_moved)`;
    /// `completed_ok == false` means relocation aborted (no space).
    async fn relocate_block(&mut self, gb: usize, dst: RelocDst, t: u64) -> (bool, u64, u32) {
        let mut buf = core::mem::take(&mut self.bounce); // the preallocated page; `program_lba` needs `&mut self`
        let r = self.relocate_with(gb, dst, t, &mut buf).await;
        self.bounce = buf;
        r
    }

    async fn relocate_with(&mut self, gb: usize, dst: RelocDst, t: u64, buf: &mut [u8]) -> (bool, u64, u32) {
        let mut t_all = t;
        let mut t_reads = t;
        let mut moved = 0u32;

        for p in 0..PAGES_PER_BLOCK {
            let ppn = (gb * PAGES_PER_BLOCK + p) as u32;
            if !self.page_valid.contains(ppn) {
                continue;
            }
            let lba = self.nand.oob(ppn).lba;
            let r = self.nand.read(ppn, buf, t).await;
            t_reads = t_reads.max(r.done);
            if r.status != NandStatus::Ok {
                // Data lost: unmap it so the host sees zeros, not stale data.
                self.invalidate(ppn);
                self.l2p.set(lba as usize, None);
                self.stats.lost_pages += 1;
                t_all = t_all.max(r.done);
                continue;
            }
            let (stream, hint, worn) = match dst {
                RelocDst::Gc => {
                    let lane = self.gc_rr % NUM_LANES; // stripe relocation writes over dies, then planes
                    self.gc_rr += 1;
                    let di = lane_die(lane);
                    match (self.fdp, self.blk[gb].ruh) {
                        // persistently isolated: survivors stay with their handle
                        (Some(true), h) if h != NO_RUH => (Stream::GcRuh(h as usize, di), Some(di), false),
                        _ => (Stream::Gc(lane), Some(di), false),
                    }
                }
                RelocDst::Wl => (Stream::Wl, None, true),
            };
            match self.program_lba(lba, buf, stream, hint, worn, r.done).await {
                Ok(pd) => {
                    moved += 1;
                    t_all = t_all.max(pd);
                }
                Err(_) => return (false, t_all.max(r.done), moved),
            }
        }

        assert_eq!(self.blk[gb].valid, 0);
        if self.blk[gb].retire {
            // Retire instead of erase.
            self.blk[gb].state = BlkState::Bad;
            self.blk[gb].retire = false;
            self.stats.blocks_retired += 1;
            self.nand.mark_block_bad(gb).await;
        } else {
            // the victim goes only when every copy of its pages is on the flash (a power loss in between must not lose the data)
            let (ed, st) = self.nand.erase(gb, t_all.max(self.blk[gb].dep)).await;
            t_all = t_all.max(ed);
            if st == NandStatus::Ok {
                self.blk[gb].state = BlkState::Free;
                self.blk[gb].reloc = false;
                self.blk[gb].dep = 0;
                self.free_blocks += 1;
                self.erases_since_wl += 1;
            } else {
                self.blk[gb].state = BlkState::Bad; // wore out
                self.blk[gb].reloc = false;
            }
        }
        (true, t_all, moved)
    }

    /// Victim policy: flagged (refresh/retire) blocks first, else greedy
    /// (fewest valid pages).  A block with no invalid pages is never chosen.
    fn pick_victim(&self) -> Option<usize> {
        let mut best: Option<usize> = None;
        let mut best_v = PAGES_PER_BLOCK + 1;
        for gb in 0..TOTAL_BLOCKS {
            let b = &self.blk[gb];
            if b.state != BlkState::Full || b.meta {
                continue;
            }
            if b.reloc || b.retire {
                return Some(gb);
            }
            if (b.valid as usize) < best_v {
                best = Some(gb);
                best_v = b.valid as usize;
            }
        }
        if best.is_some() && best_v >= PAGES_PER_BLOCK {
            return None; // nothing to gain
        }
        best
    }

    /// One GC job.  `Some(done_time)` on success, `None` if nothing to do or
    /// relocation had to be aborted.
    async fn gc_one(&mut self, t: u64) -> Option<u64> {
        let v = self.pick_victim()?;
        self.stats.gc_runs += 1;
        let (ok, done, moved) = self.relocate_block(v, RelocDst::Gc, t).await;
        self.stats.gc_pages_moved += moved as u64;
        if ok {
            Some(done)
        } else {
            None
        }
    }

    // ---- static wear leveling ------------------------------------------------

    fn wl_candidate(&self) -> Option<usize> {
        if !self.wl_enabled || self.erases_since_wl < self.wl_interval {
            return None;
        }
        let mut max_pe = 0u32;
        let mut min_pe = u32::MAX;
        let mut cold = None;
        for gb in 0..TOTAL_BLOCKS {
            let b = &self.blk[gb];
            if b.state == BlkState::Bad {
                continue;
            }
            let pe = self.nand.pe_cycles(gb);
            max_pe = max_pe.max(pe);
            if b.state == BlkState::Full && b.valid > 0 && pe < min_pe {
                min_pe = pe;
                cold = Some(gb);
            }
        }
        let c = cold?;
        if max_pe - min_pe < self.wl_delta {
            return None;
        }
        Some(c)
    }

    async fn wl_one(&mut self, t: u64) -> Option<u64> {
        let v = self.wl_candidate()?;
        self.stats.wl_runs += 1;
        let (ok, done, moved) = self.relocate_block(v, RelocDst::Wl, t).await;
        self.stats.wl_pages_moved += moved as u64;
        self.erases_since_wl = 0;
        if ok {
            Some(done)
        } else {
            None
        }
    }

    fn has_flagged(&self) -> bool {
        self.blk
            .iter()
            .any(|b| b.state == BlkState::Full && (b.reloc || b.retire))
    }

    /// Is any background work pending (GC pool low, flagged block, WL)?
    pub fn bg_needed(&self) -> bool {
        self.free_blocks < GC_FREE_HIGH || self.has_flagged() || self.wl_candidate().is_some()
    }

    /// One unit of background work.  `Some(done_time)` if work was done.
    pub async fn background(&mut self, t: u64) -> Option<u64> {
        if self.free_blocks < GC_FREE_HIGH || self.has_flagged() {
            self.gc_one(t).await
        } else {
            self.wl_one(t).await
        }
    }

    // ---- host-facing operations ----------------------------------------------

    /// Write one LBA (`data` is one page).  Returns the program completion
    /// time.  If the free pool is nearly empty the write first waits for
    /// foreground GC.
    pub async fn write(&mut self, lba: u32, data: &[u8], t: u64) -> Result<u64, FtlError> {
        if self.fdp.is_some() {
            return self.write_ruh(lba, data, t, 0, 0, NUM_DIES).await; // no placement given: handle 0, any die
        }
        self.write_plain(lba, data, t).await
    }

    /// Write with FDP placement: `ruh` is the reclaim unit handle, the data goes to one of the `ndies` dies starting at die
    /// `first_die` (the reclaim group), round robin.
    pub async fn write_ruh(&mut self, lba: u32, data: &[u8], mut t: u64, ruh: usize, first_die: usize, ndies: usize) -> Result<u64, FtlError> {
        assert!((lba as usize) < FTL_LBAS && ruh < MAX_RUH && ndies > 0 && first_die + ndies <= NUM_DIES);
        t = self.foreground_gc(t).await;
        t = self.maybe_checkpoint(t).await;
        self.stats.host_writes += 1;
        self.ruh_pages[ruh] += 1;
        let die = first_die + self.rr_die % ndies;
        self.rr_die += 1;
        self.program_lba(lba, data, Stream::Ruh(ruh, die), Some(die), false, t).await
    }

    /// Write one LBA to die `die` (zone-to-die mapping: the zoned namespace keeps a zone's blocks on one die).  Garbage collection may
    /// later move survivors to other dies.
    pub async fn write_die(&mut self, lba: u32, data: &[u8], mut t: u64, die: usize) -> Result<u64, FtlError> {
        assert!((lba as usize) < FTL_LBAS && die < NUM_DIES);
        t = self.foreground_gc(t).await;
        t = self.maybe_checkpoint(t).await;
        self.stats.host_writes += 1;
        self.program_lba(lba, data, Stream::Zone(die), Some(die), false, t).await
    }

    async fn foreground_gc(&mut self, mut t: u64) -> u64 {
        let mut guard = 0;
        while self.free_blocks <= GC_FREE_MIN && guard < 8 {
            guard += 1;
            match self.gc_one(t).await {
                Some(d) => {
                    t = t.max(d);
                    self.stats.fg_gc_stalls += 1;
                }
                None => break,
            }
        }
        t
    }

    /// The next `n` host page writes form one atomic group (a multi-block write that must survive a power loss all or nothing).  The caller
    /// issues them without letting another writer in, and calls [`end_group`](Self::end_group) after the last one.
    pub fn begin_group(&mut self, n: usize) {
        if FTL_META && (2..=32).contains(&n) {
            self.grp = Some((self.seq_counter as u32, 0, n as u16));
        }
    }

    pub fn end_group(&mut self) {
        self.grp = None;
    }

    async fn write_plain(&mut self, lba: u32, data: &[u8], mut t: u64) -> Result<u64, FtlError> {
        assert!((lba as usize) < FTL_LBAS);
        let mut guard = 0;
        while self.free_blocks <= GC_FREE_MIN && guard < 8 {
            guard += 1;
            match self.gc_one(t).await {
                Some(d) => {
                    t = t.max(d);
                    self.stats.fg_gc_stalls += 1;
                }
                None => break,
            }
        }
        t = self.maybe_checkpoint(t).await;
        self.stats.host_writes += 1;
        let lane = self.rr_die % NUM_LANES; // consecutive writes go to different dies first, then to the other plane of each
        self.rr_die += 1;
        self.program_lba(lba, data, Stream::Host(lane), Some(lane_die(lane)), false, t).await
    }

    /// Timed read of one LBA into `buf`.  Returns `(completion_time, result)`.
    /// Unmapped LBAs read as zeros immediately.
    pub async fn read(&mut self, lba: u32, buf: &mut [u8], t: u64) -> (u64, Result<(), FtlError>) {
        assert!((lba as usize) < FTL_LBAS);
        self.stats.host_reads += 1;
        let ppn = match self.l2p.get(lba as usize) {
            Some(p) => p,
            None => {
                buf[..PAGE_SIZE].fill(0);
                return (t, Ok(()));
            }
        };
        let r = self.nand.read(ppn, buf, t).await;
        let gb = ppn_to_gb(ppn);
        if r.corrected_bits >= ECC_REFRESH_BITS && !self.blk[gb].reloc {
            self.blk[gb].reloc = true; // read-disturb / retention refresh
            self.stats.refresh_flagged += 1;
        }
        let res = if r.status == NandStatus::Ok { Ok(()) } else { Err(FtlError::Media) };
        (r.done, res)
    }

    /// Untimed read, no ECC side effects (used for write-cache hits).
    pub async fn peek(&mut self, lba: u32, buf: &mut [u8]) {
        match self.l2p.get(lba as usize) {
            None => buf[..PAGE_SIZE].fill(0),
            Some(ppn) => self.nand.peek(ppn, buf).await,
        }
    }

    /// Unmap an LBA so GC can reclaim its page sooner.
    pub fn trim(&mut self, lba: u32) {
        assert!((lba as usize) < FTL_LBAS);
        if let Some(ppn) = self.l2p.take(lba as usize) {
            self.invalidate(ppn);
            self.journal_trim(lba); // a TRIM of an unmapped block changes nothing and needs no record
        }
        self.stats.host_trims += 1;
    }

    pub fn is_mapped(&self, lba: u32) -> bool {
        self.l2p.get(lba as usize).is_some()
    }

    /// Physical page currently holding `lba`.
    pub fn lookup(&self, lba: u32) -> Option<u32> {
        self.l2p.get(lba as usize)
    }

    /// Format NVM: drop every mapping.  With `erase` all used blocks are
    /// physically erased (secure-erase style) and returned to the free pool;
    /// otherwise pages are just invalidated and GC reclaims the space later.
    /// Blocks flagged for retirement are retired.  Returns the completion
    /// time.  The caller must have quiesced host I/O.
    pub async fn format_namespace(&mut self, t: u64, erase: bool) -> u64 {
        if FTL_LBAS == LOGICAL_BLOCKS {
            self.l2p.clear();
            self.page_valid.clear();
            for b in self.blk.iter_mut() {
                b.valid = 0;
            }
        } else {
            // the hidden LBAs of the key-value log are not host data: Format NVM of the block namespace leaves them (and the blocks holding them) alone
            for lba in 0..LOGICAL_BLOCKS {
                if let Some(ppn) = self.l2p.take(lba) {
                    self.invalidate(ppn);
                }
            }
        }
        for b in self.blk.iter_mut() {
            if b.state == BlkState::Open {
                b.state = BlkState::Full; // close open blocks; their pages are now invalid
            }
        }
        self.reset_write_points();

        let mut done = t;
        if erase {
            for gb in 0..TOTAL_BLOCKS {
                if self.blk[gb].state != BlkState::Full || self.blk[gb].meta || self.blk[gb].valid > 0 {
                    continue; // (valid pages left: the key-value log's)
                }
                if self.blk[gb].retire {
                    self.blk[gb].state = BlkState::Bad;
                    self.blk[gb].retire = false;
                    self.stats.blocks_retired += 1;
                    self.nand.mark_block_bad(gb).await;
                    continue;
                }
                let (d, st) = self.nand.erase(gb, t.max(self.prog_done)).await;
                done = done.max(d);
                if st == NandStatus::Ok {
                    self.blk[gb].state = BlkState::Free;
                    self.blk[gb].reloc = false;
                    self.free_blocks += 1;
                    self.erases_since_wl += 1;
                } else {
                    self.blk[gb].state = BlkState::Bad;
                    self.blk[gb].reloc = false;
                }
            }
        }
        // the mapping is empty now: make that durable, or the old data would come back at the next mount
        if FTL_META {
            if let Ok(d) = self.checkpoint(done).await {
                done = done.max(d);
            }
        }
        done
    }

    // ---- introspection -----------------------------------------------------------

    pub fn set_wl_params(&mut self, enabled: bool, delta: u32, interval: u32) {
        self.wl_enabled = enabled;
        self.wl_delta = delta;
        self.wl_interval = interval;
    }

    pub fn free_blocks(&self) -> usize {
        self.free_blocks
    }

    /// `(min, max, avg)` erase count over all non-bad blocks.
    pub fn erase_spread(&self) -> (u32, u32, u32) {
        let (mut lo, mut hi, mut sum, mut n) = (u32::MAX, 0u32, 0u64, 0u64);
        for gb in 0..TOTAL_BLOCKS {
            if self.blk[gb].state == BlkState::Bad {
                continue;
            }
            let pe = self.nand.pe_cycles(gb);
            lo = lo.min(pe);
            hi = hi.max(pe);
            sum += pe as u64;
            n += 1;
        }
        match sum.checked_div(n) {
            Some(avg) => (lo, hi, avg as u32),
            None => (0, 0, 0),
        }
    }

    /// `(erase count, bad)` of global block `gb`.
    pub fn block_info(&self, gb: usize) -> Option<(u32, bool)> {
        (gb < TOTAL_BLOCKS).then(|| (self.nand.pe_cycles(gb), self.blk[gb].state == BlkState::Bad))
    }

    /// `(state, valid pages)` of global block `gb`: state 'F' free, 'O' open, 'U' full (in use), 'B' bad; `+` is added by the caller for meta.
    pub fn block_state(&self, gb: usize) -> Option<(char, u16, bool)> {
        self.blk.get(gb).map(|b| {
            let c = match b.state {
                BlkState::Free => 'F',
                BlkState::Open => 'O',
                BlkState::Full => 'U',
                BlkState::Bad => 'B',
            };
            (c, b.valid, b.meta)
        })
    }

    pub fn valid_pages(&self) -> u32 {
        self.blk.iter().map(|b| b.valid as u32).sum()
    }

    pub fn stats_reset(&mut self) {
        self.stats = FtlStats::default();
    }
}

/// Logical-to-physical table: one `u32` per logical block, `u32::MAX` meaning unmapped (half the size of `Vec<Option<u32>>`).
struct L2p(Vec<u32>);

const UNMAPPED: u32 = u32::MAX;

impl L2p {
    fn new(n: usize) -> Self {
        L2p(vec![UNMAPPED; n])
    }
    #[inline]
    fn get(&self, i: usize) -> Option<u32> {
        match self.0[i] {
            UNMAPPED => None,
            p => Some(p),
        }
    }
    #[inline]
    fn set(&mut self, i: usize, v: Option<u32>) {
        self.0[i] = v.unwrap_or(UNMAPPED);
    }
    #[inline]
    fn take(&mut self, i: usize) -> Option<u32> {
        let v = self.get(i);
        self.0[i] = UNMAPPED;
        v
    }
    fn clear(&mut self) {
        self.0.fill(UNMAPPED);
    }
}

// ---- Flexible Data Placement ---------------------------------------------------------------------------------------

impl<N: NandDriver> Ftl<N> {
    /// Switch FDP on (`Some(persistently_isolated)`) or off.  Open write points are closed; data stays where it is.
    pub fn fdp_configure(&mut self, mode: Option<bool>) {
        self.close_all_write_points();
        self.fdp = mode;
        self.ruh_pages = [0; MAX_RUH];
    }

    pub fn fdp_mode(&self) -> Option<bool> {
        self.fdp
    }

    fn close_all_write_points(&mut self) {
        for h in 0..MAX_RUH {
            for d in 0..NUM_DIES {
                for s in [Stream::Ruh(h, d), Stream::GcRuh(h, d)] {
                    self.wp_abandon(s);
                }
            }
        }
        for d in 0..NUM_DIES {
            self.wp_abandon(Stream::Zone(d));
        }
    }

    /// Reclaim Unit Handle Update: the handle's open blocks in the dies `first_die..first_die + ndies` are closed, and the next
    /// write opens new ones.  Returns whether any of them had been partly written (the "RU not fully written" case).
    pub fn ruh_update(&mut self, ruh: usize, first_die: usize, ndies: usize) -> bool {
        let mut partial = false;
        for d in first_die..first_die + ndies {
            for s in [Stream::Ruh(ruh, d), Stream::GcRuh(ruh, d)] {
                let w = self.wp(s);
                if w.gb.is_some() {
                    partial |= w.next > 0 && w.next < PAGES_PER_BLOCK;
                    self.wp_abandon(s);
                }
            }
        }
        partial
    }

    /// Logical blocks that can still be written to the handle's reclaim unit in the dies of the group before it is full.
    pub fn ruh_available(&self, ruh: usize, first_die: usize, ndies: usize) -> u64 {
        (first_die..first_die + ndies)
            .map(|d| {
                let w = self.wp_ruh[ruh][d];
                (PAGES_PER_BLOCK - if w.gb.is_some() { w.next } else { 0 }) as u64
            })
            .sum()
    }

    /// Pages written through each handle since FDP was configured.
    pub fn ruh_pages(&self, ruh: usize) -> u64 {
        self.ruh_pages[ruh]
    }

    /// Blocks tagged with `ruh` that are not free (diagnostics).
    pub fn ruh_blocks(&self, ruh: usize) -> usize {
        self.blk.iter().filter(|b| b.ruh == ruh as u8 && b.state != BlkState::Free && b.state != BlkState::Bad).count()
    }
}
