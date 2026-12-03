# Pluggable garbage collection

The FTL's garbage collection is split in two (`src/hw/ftl/gc.rs`):

- **The policy** chooses: which block to collect next, and when collection runs.
- **The FTL** does the work and keeps data safe: relocation, where the survivors go (GC lanes, FDP reclaim unit handles, the wear-levelling stream), erase and retirement, metadata blocks, the counters.

## The interface

```rust
pub trait GcPolicy {
    fn name(&self) -> &'static str;
    fn pick_victim(&mut self, blocks: &BlockView<'_>) -> Option<usize>;
    fn bg_threshold(&self) -> usize { GC_FREE_HIGH } // background GC while fewer blocks are free
    fn fg_threshold(&self) -> usize { GC_FREE_MIN }  // a host write collects first at this many or fewer
    fn reset(&mut self) {}                           // after format and mount
}
```

- `BlockView::candidates()` yields `(block, BlockInfo { valid, last_seq })` for every block a policy may collect: full, no metadata, at least one invalid page.
- `last_seq` is the write sequence number of the block's last program, and `BlockView::seq_now()` the next one: their difference is the block's age in programs.
  - **Mount:** the mount scan restores `last_seq` from the out-of-band sequence numbers of each block's first and last page, so ages survive a power cycle.

`Ftl<N, G = DefaultGc>` takes the policy as a type parameter:
- `Ftl::new(nand)` uses `DefaultGc`;
- `Ftl::with_gc(nand, policy)` uses any other;
- a power cycle (`power_cycled`, `into_parts`) keeps the policy and calls its `reset`.

Static dispatch: no allocation, and no `dyn` on the firmware's hot path.

## What a policy cannot change

- **Flagged blocks go first.** Blocks marked for refresh (high ECC load) or retirement (program failure) are collected before the policy is asked.
- **Bad picks are ignored.** A pick that is not a candidate (free, open, bad, metadata, nothing to reclaim, out of range) means no collection this round.
- **Destinations are not the policy's choice.** Survivors go where the FTL sends them: the zone-to-die mapping and FDP isolation are unaffected.

`tests/gc_policy_tests.rs` checks this with a policy that returns arbitrary block numbers: no data is lost.

## Policies

| Policy | Victim | Default |
|---|---|---|
| `Greedy` | fewest valid pages (first on a tie): the least copying now | yes |
| `CostBenefit` | largest `(1 − u) · age / (1 + u)`, `u` the valid fraction (Rosenblum and Ousterhout, LFS): an old, mostly-invalid block first; a young block whose hot data may still be overwritten waits | with feature `gc-cost-benefit` |

The firmware (`bg_task`'s "urgent" test) and the shell (`gcstat`, `gc`) read the policy's name and thresholds through `Media::gc_info()`.

## Measured

Write amplification (flash programs per host write, static wear levelling off) on the default geometry:
- **Workload:** fill the drive, then 60,000 overwrites.
- **Measured by:** `cargo test --release --features sim --test gc_policy_tests -- --nocapture`.

| Writes | Greedy | Cost-benefit |
|---|---|---|
| 90 % to 10 % of the LBAs | 2.15 | **1.52** (−30 %) |
| 80 % to 20 % of the LBAs | 2.23 | **1.93** (−13 %) |
| 50 % to 50 % of the LBAs | 2.07 | 2.06 |

Cost-benefit wins when the data is skewed and costs nothing when it is not.

## Adding a policy

1. Implement `GcPolicy`.
2. Pass it to `Ftl::with_gc`. To make it the drive default, add a feature and a `DefaultGc` alias in `gc.rs`.

**Ideas:**
- **d-choices:** sample `d` candidates and take the best. That is O(d) instead of the O(blocks) scan every policy does now.
- **Windowed greedy / FIFO:** bounded work per pick.
- **Valid-count buckets:** an incremental index, so picking is not a scan.
