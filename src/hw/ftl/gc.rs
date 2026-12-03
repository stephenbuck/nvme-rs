//! Garbage-collection policy: which block to collect next, and when to collect.
//!
//! The FTL keeps the mechanics (relocation, where the survivors go, erase, retirement, the counters) and the rules that keep data
//! safe; a [`GcPolicy`] only chooses.  `Ftl<N, G>` takes the policy as a type parameter, [`DefaultGc`] by default (`Ftl::new`), any
//! other with `Ftl::with_gc`.
//!
//! * Blocks flagged for refresh (read disturb) or retirement (program failure) are collected first, before the policy is asked.
//! * The policy sees only [`BlockView::candidates`]: full blocks that hold no metadata and have at least one invalid page.  A victim
//!   it returns that is not a candidate is ignored (no collection this round), so a policy cannot pick a free, open, bad or metadata
//!   block, or one with nothing to reclaim.
//! * Thresholds: background collection runs while fewer than [`GcPolicy::bg_threshold`] blocks are free; a host write first collects in
//!   the foreground while [`GcPolicy::fg_threshold`] or fewer are free.
//!
//! Policies here: [`Greedy`] (fewest valid pages; the default) and [`CostBenefit`] (the LFS rule; the default with feature
//! `gc-cost-benefit`).  docs/GC.md compares them.

use crate::config::{GC_FREE_HIGH, GC_FREE_MIN, PAGES_PER_BLOCK};

use super::{BlkState, Blk};

/// What a policy may know about a block it could collect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BlockInfo {
    /// Valid pages (`< PAGES_PER_BLOCK`: a candidate always has something to reclaim).
    pub valid: u16,
    /// Write sequence number of the block's last program: smaller is older.
    pub last_seq: u64,
}

/// Read-only view of the blocks, for [`GcPolicy::pick_victim`].
pub struct BlockView<'a> {
    pub(super) blk: &'a [Blk],
    pub(super) seq_now: u64,
}

impl<'a> core::fmt::Debug for BlockView<'a> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("BlockView").finish_non_exhaustive()
    }
}

impl BlockView<'_> {
    /// Number of blocks (global block numbers are `0..blocks()`).
    #[must_use]
    pub fn blocks(&self) -> usize {
        self.blk.len()
    }

    /// The write sequence number the next program will get: `seq_now() - last_seq` is a block's age in programs.
    #[must_use]
    pub fn seq_now(&self) -> u64 {
        self.seq_now
    }

    /// Block `gb` if it is a candidate.
    #[must_use]
    pub fn candidate(&self, gb: usize) -> Option<BlockInfo> {
        let b = self.blk.get(gb)?;
        (b.state == BlkState::Full && !b.meta && (b.valid as usize) < PAGES_PER_BLOCK).then_some(BlockInfo { valid: b.valid, last_seq: b.last_seq })
    }

    /// Every candidate, in block order.
    pub fn candidates(&self) -> impl Iterator<Item = (usize, BlockInfo)> + '_ {
        (0..self.blk.len()).filter_map(|gb| self.candidate(gb).map(|i| (gb, i)))
    }
}

/// A garbage-collection policy (see the module documentation).
pub trait GcPolicy {
    /// Short name (the shell's `gc` and `gcstat`).
    fn name(&self) -> &'static str;
    /// The next victim among [`BlockView::candidates`], or `None` to collect nothing now.
    fn pick_victim(&mut self, blocks: &BlockView<'_>) -> Option<usize>;
    /// Background collection runs while fewer blocks than this are free.
    fn bg_threshold(&self) -> usize {
        GC_FREE_HIGH
    }
    /// A host write collects in the foreground first while this many blocks or fewer are free.
    fn fg_threshold(&self) -> usize {
        GC_FREE_MIN
    }
    /// The FTL's state was rebuilt (power cycle, format): forget what was learned about the blocks.
    fn reset(&mut self) {}
}

/// Fewest valid pages first (the first such block on a tie): the least copying now.
#[derive(Clone, Copy, Debug, Default)]
pub struct Greedy;

impl GcPolicy for Greedy {
    fn name(&self) -> &'static str {
        "greedy"
    }
    fn pick_victim(&mut self, blocks: &BlockView<'_>) -> Option<usize> {
        let mut best: Option<(usize, u16)> = None;
        for (gb, b) in blocks.candidates() {
            if best.map_or(true, |(_, v)| b.valid < v) {
                best = Some((gb, b.valid));
            }
        }
        best.map(|(gb, _)| gb)
    }
}

/// Cost-benefit (Rosenblum and Ousterhout, LFS): the largest `(1 - u) * age / (1 + u)`, `u` the valid fraction and `age` the programs
/// since the block was last written.  Old, mostly-invalid blocks go first; a young block whose data may still be overwritten waits, so
/// cold data is not copied again and again.  Ties go to fewer valid pages, then the lower block number.
#[derive(Clone, Copy, Debug, Default)]
pub struct CostBenefit;

impl CostBenefit {
    /// The score, scaled to an integer: `(P - v) * age * 1024 / (P + v)` with `P` pages per block and `v` valid pages.
    #[must_use]
    pub fn score(b: BlockInfo, seq_now: u64) -> u128 {
        let p = PAGES_PER_BLOCK as u128;
        let v = u128::from(b.valid);
        let age = u128::from(seq_now.saturating_sub(b.last_seq).max(1));
        (p - v) * age * 1024 / (p + v)
    }
}

impl GcPolicy for CostBenefit {
    fn name(&self) -> &'static str {
        "cost-benefit"
    }
    fn pick_victim(&mut self, blocks: &BlockView<'_>) -> Option<usize> {
        let now = blocks.seq_now();
        let mut best: Option<(usize, u128, u16)> = None;
        for (gb, b) in blocks.candidates() {
            let s = Self::score(b, now);
            if best.map_or(true, |(_, bs, bv)| s > bs || (s == bs && b.valid < bv)) {
                best = Some((gb, s, b.valid));
            }
        }
        best.map(|(gb, _, _)| gb)
    }
}

/// The policy `Ftl::new` uses: [`CostBenefit`] with feature `gc-cost-benefit`, else [`Greedy`].
#[cfg(feature = "gc-cost-benefit")]
pub type DefaultGc = CostBenefit;
/// The policy `Ftl::new` uses: [`CostBenefit`] with feature `gc-cost-benefit`, else [`Greedy`].
#[cfg(not(feature = "gc-cost-benefit"))]
pub type DefaultGc = Greedy;
