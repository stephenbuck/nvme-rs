//! Pluggable garbage collection (`src/hw/ftl/gc.rs`): a policy chooses victims and thresholds, the FTL keeps the mechanics and the
//! safety rules.  Custom policies plug in with `Ftl::with_gc`; Greedy and Cost-Benefit are compared on a hot/cold workload.
//!
//! Run:  cargo test --release --features sim --test gc_policy_tests -- --nocapture

use std::cell::Cell;
use std::rc::Rc;

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::ftl::{BlockView, CostBenefit, DefaultGc, Ftl, GcPolicy, Greedy};
use ssd_dma_fw_embassy::nand::Nand;

mod common;
use common::bo;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }
}

fn page(lba: u32, epoch: u32) -> Vec<u8> {
    let mut p = vec![0u8; PAGE_SIZE];
    p[..4].copy_from_slice(&lba.to_le_bytes());
    p[4..8].copy_from_slice(&epoch.to_le_bytes());
    p[PAGE_SIZE - 4..].copy_from_slice(&(lba ^ epoch).to_le_bytes());
    p
}

/// The result of a hot/cold run.
struct Run {
    host: u64,
    moved: u64,
    gc_runs: u64,
    stalls: u64,
}

impl Run {
    /// Write amplification: flash programs per host write (GC copies included; static wear leveling is off).
    fn waf(&self) -> f64 {
        (self.host + self.moved) as f64 / self.host as f64
    }
}

/// Fill the drive, then `writes` overwrites: `hot_pct` % of them go to the first `hot_lba_pct` % of the LBAs, the rest anywhere.
/// Background work runs every 64 writes; static wear leveling is off, so every copy is GC.  Every LBA is checked at the end.
fn hot_cold<G: GcPolicy>(mut ftl: Ftl<Nand, G>, writes: u32, hot_pct: u32, hot_lba_pct: u32) -> (Ftl<Nand, G>, Run) {
    ftl.set_wl_params(false, 8, 4);
    let n = LOGICAL_BLOCKS as u32;
    let hot = n * hot_lba_pct / 100;
    let mut epoch = vec![1u32; n as usize];
    for lba in 0..n {
        bo(ftl.write(lba, &page(lba, 1))).unwrap();
    }
    let s0 = ftl.stats.clone();
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    for k in 0..writes {
        let lba = if rng.next() % 100 < hot_pct { rng.next() % hot } else { rng.next() % n };
        epoch[lba as usize] = 2 + k;
        bo(ftl.write(lba, &page(lba, 2 + k))).unwrap();
        if k & 63 == 63 {
            while ftl.bg_needed() && bo(ftl.background()) {}
        }
    }
    let mut buf = vec![0u8; PAGE_SIZE];
    for lba in 0..n {
        bo(ftl.peek(lba, &mut buf));
        assert_eq!(buf, page(lba, epoch[lba as usize]), "lba {lba}");
    }
    let s = &ftl.stats;
    let run = Run {
        host: s.host_writes - s0.host_writes,
        moved: s.gc_pages_moved - s0.gc_pages_moved,
        gc_runs: s.gc_runs - s0.gc_runs,
        stalls: s.fg_gc_stalls - s0.fg_gc_stalls,
    };
    (ftl, run)
}

fn nand() -> Nand {
    Nand::new(0xBEEF, INITIAL_BAD_BLOCKS)
}

#[test]
fn the_default_policy_is_named_and_reports_the_drive_thresholds() {
    let ftl = Ftl::new(nand());
    let want = if cfg!(feature = "gc-cost-benefit") { "cost-benefit" } else { "greedy" };
    assert_eq!(ftl.gc_info(), (want, GC_FREE_HIGH, GC_FREE_MIN));
    assert_eq!(DefaultGc::default().name(), want);
}

/// Wraps a policy and checks what it is shown: every candidate is a block with something to reclaim.
struct Watch<G> {
    inner: G,
    asked: Rc<Cell<u64>>,
}

impl<G: GcPolicy> GcPolicy for Watch<G> {
    fn name(&self) -> &'static str {
        "watch"
    }
    fn pick_victim(&mut self, blocks: &BlockView<'_>) -> Option<usize> {
        self.asked.set(self.asked.get() + 1);
        let mut n = 0;
        for (gb, b) in blocks.candidates() {
            assert!(gb < blocks.blocks() && (b.valid as usize) < PAGES_PER_BLOCK && b.last_seq < blocks.seq_now());
            n += 1;
        }
        assert!(n > 0, "GC is asked only when it is needed, and then some block has invalid pages");
        self.inner.pick_victim(blocks)
    }
}

#[test]
fn a_custom_policy_plugs_in_and_sees_only_candidates() {
    let asked = Rc::new(Cell::new(0));
    let ftl = Ftl::with_gc(nand(), Watch { inner: Greedy, asked: asked.clone() });
    assert_eq!(ftl.gc_info().0, "watch");
    let (_, r) = hot_cold(ftl, 20_000, 90, 10);
    assert!(r.gc_runs > 0 && asked.get() >= r.gc_runs, "the policy chose every victim ({} asked, {} runs)", asked.get(), r.gc_runs);
}

/// Returns arbitrary block numbers, most of them not candidates (free, open, bad, metadata, out of range).
struct Wild(Rng);

impl GcPolicy for Wild {
    fn name(&self) -> &'static str {
        "wild"
    }
    fn pick_victim(&mut self, blocks: &BlockView<'_>) -> Option<usize> {
        let r = self.0.next() as usize;
        if r % 4 == 0 {
            Greedy.pick_victim(blocks) // now and then a good one, so the drive keeps going
        } else {
            Some(r % (blocks.blocks() + 8))
        }
    }
}

#[test]
fn a_policy_that_picks_wrong_blocks_cannot_lose_data() {
    let (_, r) = hot_cold(Ftl::with_gc(nand(), Wild(Rng(7))), 20_000, 90, 10);
    assert!(r.gc_runs > 0);
}

/// Greedy with its own thresholds.
struct Thresholds(usize, usize);

impl GcPolicy for Thresholds {
    fn name(&self) -> &'static str {
        "thresholds"
    }
    fn pick_victim(&mut self, blocks: &BlockView<'_>) -> Option<usize> {
        Greedy.pick_victim(blocks)
    }
    fn bg_threshold(&self) -> usize {
        self.0
    }
    fn fg_threshold(&self) -> usize {
        self.1
    }
}

#[test]
fn the_policy_sets_when_gc_runs() {
    // background GC never wanted: every collection happens in the foreground, in the write path
    let (ftl, r) = hot_cold(Ftl::with_gc(nand(), Thresholds(0, GC_FREE_MIN)), 20_000, 90, 10);
    assert!(r.gc_runs > 0 && r.stalls == r.gc_runs, "{} runs, {} in the foreground", r.gc_runs, r.stalls);
    assert!(ftl.free_blocks() <= GC_FREE_MIN + NUM_LANES * 2, "the pool is kept near the foreground threshold: {}", ftl.free_blocks());
    // a high background threshold keeps more blocks free, and the writes rarely wait
    let hi = GC_FREE_HIGH * 2;
    let (ftl, r) = hot_cold(Ftl::with_gc(nand(), Thresholds(hi, GC_FREE_MIN)), 20_000, 90, 10);
    assert!(r.stalls * 10 < r.gc_runs, "{} of {} collections in the foreground", r.stalls, r.gc_runs);
    assert!(ftl.free_blocks() + NUM_LANES * 2 >= hi, "free {}", ftl.free_blocks());
}

#[test]
fn the_policy_survives_a_power_cycle_and_block_ages_come_back() {
    let (ftl, _) = hot_cold(Ftl::with_gc(nand(), CostBenefit), 20_000, 90, 10);
    let ftl = ftl.power_cycled();
    assert_eq!(ftl.gc_info().0, "cost-benefit");
    // the hot/cold run fills the drive again on top of what is there: ages from the mount scan steer the collection
    let (_, r) = hot_cold(ftl, 20_000, 90, 10);
    assert!(r.gc_runs > 0);
}

/// Write amplification of both policies on skewed workloads.  Cost-benefit leaves young blocks (whose hot data may still be
/// overwritten) alone and so copies less when the skew is high.
#[test]
fn cost_benefit_copies_less_than_greedy_on_hot_and_cold_data() {
    for (hot_pct, hot_lba) in [(90, 10), (80, 20), (50, 50)] {
        let (_, g) = hot_cold(Ftl::with_gc(nand(), Greedy), 60_000, hot_pct, hot_lba);
        let (_, c) = hot_cold(Ftl::with_gc(nand(), CostBenefit), 60_000, hot_pct, hot_lba);
        println!(
            "{hot_pct:>2}% of writes to {hot_lba:>2}% of LBAs: WAF greedy {:.3} ({} GC runs)  cost-benefit {:.3} ({} GC runs)",
            g.waf(),
            g.gc_runs,
            c.waf(),
            c.gc_runs
        );
        // measured: 2.15 / 1.52, 2.23 / 1.93, 2.07 / 2.06
        if hot_pct >= 80 {
            assert!(c.waf() < g.waf() * 0.9, "cost-benefit should copy clearly less with skew");
        } else {
            assert!(c.waf() < g.waf() * 1.02, "and no more without");
        }
    }
}
