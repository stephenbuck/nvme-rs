//! Power safety: torn programs and erases, the L2P checkpoint and TRIM journal, bounded mount, and the power-fail protection sequence.
//!
//! The FTL tests run a random workload on the simulated flash, cut the power at a chosen time (the operations still running are torn by the
//! flash model), mount again and compare what the drive returns with what the host was promised:
//!
//! * a write whose program had finished by the cut is there (the latest such one for each block);
//! * a write still being programmed vanishes, and its block keeps the previous content (never garbage, never a torn page);
//! * a TRIM is gone for good once a journal flush covering it has finished; before that either outcome is allowed.
//!
//! Run:  cargo test --release --features sim --test powersafe_tests

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::ftl::{Ftl, MountStats};
use ssd_dma_fw_embassy::nand::{Nand, NandStatus};
use ssd_dma_fw_embassy::sim;
use ssd_dma_fw_embassy::time::sleep_until_ns;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::bo;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(2685821657736338717)
    }
    fn below(&mut self, n: u64) -> u64 {
        (self.next() >> 11) % n
    }
}

/// A page that says which block and which version it is.
fn pat(lba: u32, ver: u64) -> Vec<u8> {
    let mut p = vec![0u8; PAGE_SIZE];
    for c in p.chunks_mut(16) {
        c[0..4].copy_from_slice(&lba.to_le_bytes());
        c[4..12].copy_from_slice(&ver.to_le_bytes());
        c[12..16].copy_from_slice(&0xA5A5_A5A5u32.to_le_bytes());
    }
    p
}

/// `None` if the page is not a well-formed pattern (garbage), `Some(None)` if it is all zeros (unmapped), `Some(Some((lba, ver)))` otherwise.
fn decode(p: &[u8]) -> Option<Option<(u32, u64)>> {
    if p.iter().all(|&b| b == 0) {
        return Some(None);
    }
    let lba = u32::from_le_bytes(p[0..4].try_into().unwrap());
    let ver = u64::from_le_bytes(p[4..12].try_into().unwrap());
    (p == pat(lba, ver).as_slice()).then_some(Some((lba, ver)))
}

#[derive(Clone, Copy, Debug)]
enum Ev {
    /// A write: version, time its program finished.
    W(u64, u64),
    /// A TRIM; the time a journal flush covering it finished, if one did.
    T(Option<u64>),
}

struct Trace {
    ev: Vec<Vec<Ev>>,
    /// (time of the call, time it returned) of every write, and the checkpoint counter after it.
    calls: Vec<(u64, u64, u64)>,
    ops: u64,
}

struct Cfg {
    seed: u64,
    hot: u32,
    ops: u64,
    step_ns: u64,
    trims: bool,
}

/// Run the workload on a fresh flash until the host's clock reaches `t_cut`, cut the power then and mount again.
fn run_cut(cfg: &Cfg, t_cut: u64) -> (Ftl<Nand>, Trace, MountStats) {
    let (ftl, tr) = sim::run(async {
        let mut ftl = Ftl::new(Nand::new(7, INITIAL_BAD_BLOCKS));
        let mut rng = Rng(cfg.seed | 1);
        let mut tr = Trace { ev: vec![Vec::new(); cfg.hot as usize], calls: Vec::new(), ops: 0 };
        let mut t = 1_000_000u64;
        let mut ver = 1u64;
        for i in 0..cfg.ops {
            if t >= t_cut {
                break;
            }
            sleep_until_ns(t).await;
            let lba = rng.below(cfg.hot as u64) as u32;
            if cfg.trims && rng.below(10) == 0 {
                ftl.trim(lba);
                tr.ev[lba as usize].push(Ev::T(None));
            } else {
                let c0 = ftl.meta_stats().checkpoints;
                let done = ftl.write(lba, &pat(lba, ver), t).await.expect("write");
                tr.ev[lba as usize].push(Ev::W(ver, done));
                tr.calls.push((t, done, ftl.meta_stats().checkpoints - c0));
                ver += 1;
            }
            if cfg.trims && i % 37 == 36 {
                let d = ftl.flush_meta(t).await.expect("flush");
                for evs in tr.ev.iter_mut() {
                    for e in evs.iter_mut() {
                        if let Ev::T(x @ None) = e {
                            *x = Some(d);
                        }
                    }
                }
            }
            if i % 50 == 49 {
                while ftl.bg_needed() && ftl.background(t).await.is_some() {}
            }
            tr.ops += 1;
            t += cfg.step_ns;
        }
        (ftl, tr)
    });
    let mut nand = ftl.into_nand();
    let rep = nand.power_cut(t_cut);
    if std::env::var("PS_DBG").is_ok() { eprintln!("cut {t_cut}: {rep:?}"); }
    nand.reset_timing();
    let mut f = Ftl::new(nand);
    let ms = bo(f.mount());
    (f, tr, ms)
}

/// What the host may find at `lba` after a cut at `t_cut`: `None` entries stand for "unmapped".
fn allowed(evs: &[Ev], t_cut: u64) -> Vec<Option<u64>> {
    let mut a: Vec<Option<u64>> = vec![None];
    for e in evs {
        match *e {
            Ev::W(v, done) if done <= t_cut => a = vec![Some(v)],
            // not acknowledged yet: the host may find either the old content or the new
            Ev::W(v, _) => {
                if !a.contains(&Some(v)) {
                    a.push(Some(v));
                }
            }
            Ev::T(Some(d)) if d <= t_cut => a = vec![None],
            Ev::T(_) => {
                if !a.contains(&None) {
                    a.push(None);
                }
            }
        }
    }
    a
}

fn check(f: &mut Ftl<Nand>, tr: &Trace, t_cut: u64, what: &str) {
    let mut page = vec![0u8; PAGE_SIZE];
    for (lba, evs) in tr.ev.iter().enumerate() {
        bo(f.peek(lba as u32, &mut page));
        let got = match decode(&page) {
            None => panic!("{what}: lba {lba} returns garbage after the cut at {t_cut}"),
            Some(None) => None,
            Some(Some((l, v))) => {
                assert_eq!(l as usize, lba, "{what}: lba {lba} returns the content of block {l}");
                Some(v)
            }
        };
        let ok = allowed(evs, t_cut);
        assert!(ok.contains(&got), "{what}: lba {lba} after a cut at {t_cut}: got {got:?}, allowed {ok:?}, events {evs:?}");
    }
}

#[test]
fn acknowledged_writes_survive_a_power_cut_at_any_time() {
    for seed in [1u64, 2, 3] {
        let cfg = Cfg { seed, hot: 300, ops: 1500, step_ns: 120_000, trims: false };
        let mut t_cut = 3_000_000u64;
        while t_cut < 190_000_000 {
            let (mut f, tr, ms) = run_cut(&cfg, t_cut);
            check(&mut f, &tr, t_cut, "writes");
            let _ = ms;
            t_cut += 4_700_000 + seed * 130_000;
        }
        // with no cut at all the workload has passed the checkpoint interval, so a checkpoint is what mount loads
        let (mut f, tr, ms) = run_cut(&cfg, u64::MAX / 2);
        check(&mut f, &tr, u64::MAX / 2, "uncut");
        assert!(tr.ops > CKPT_INTERVAL_PAGES as u64 && ms.used_checkpoint, "checkpoint after {} writes", tr.ops);
    }
}

#[test]
fn trims_are_durable_after_a_flush_and_never_corrupt_anything() {
    for seed in [11u64, 12] {
        let cfg = Cfg { seed, hot: 300, ops: 1500, step_ns: 120_000, trims: true };
        let mut t_cut = 3_000_000u64;
        while t_cut < 190_000_000 {
            let (mut f, tr, _) = run_cut(&cfg, t_cut);
            check(&mut f, &tr, t_cut, "trims");
            t_cut += 5_300_000 + seed * 100_000;
        }
    }
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_cut_inside_a_checkpoint_leaves_a_complete_one() {
    let cfg = Cfg { seed: 5, hot: 300, ops: 4000, step_ns: 120_000, trims: false };
    // find the writes that wrote a checkpoint
    let (_, tr, _) = run_cut(&cfg, u64::MAX / 2);
    let windows: Vec<(u64, u64)> = tr.calls.iter().filter(|c| c.2 > 0).map(|c| (c.0, c.1)).collect();
    assert!(windows.len() >= 2, "the workload writes several checkpoints, found {}", windows.len());
    let mut cuts = 0;
    for &(t0, t1) in windows.iter().take(3) {
        let mut t = t0;
        while t < t1 {
            let (mut f, tr, ms) = run_cut(&cfg, t);
            check(&mut f, &tr, t, "checkpoint window");
            assert!(ms.used_checkpoint || tr.ops < CKPT_INTERVAL_PAGES as u64 + 300, "a complete checkpoint is found or none was finished yet");
            cuts += 1;
            t += 150_000;
        }
    }
    assert!(cuts > 10, "{cuts} cuts inside checkpoints");
}

#[test]
fn mount_time_does_not_grow_with_the_data_on_the_drive() {
    let mut scanned = Vec::new();
    for passes in [1u64, 3, 6] {
        let cfg = Cfg { seed: 21, hot: LOGICAL_BLOCKS as u32 / 2, ops: passes * 3000, step_ns: 120_000, trims: false };
        let (mut f, tr, ms) = run_cut(&cfg, u64::MAX / 2);
        check(&mut f, &tr, u64::MAX / 2, "bounded mount");
        let programs = f.nand.stats.page_progs;
        assert!(ms.used_checkpoint);
        assert!(ms.blocks_probed as usize <= TOTAL_BLOCKS);
        assert!(ms.data_pages_scanned <= CKPT_INTERVAL_PAGES, "scanned {} pages, interval {}", ms.data_pages_scanned, CKPT_INTERVAL_PAGES);
        scanned.push((programs, ms.data_pages_scanned, ms.meta_pages_read));
    }
    // 6 passes wrote six times what 1 pass did, the mount did not read six times as much
    assert!(scanned[2].0 > 4 * scanned[0].0, "{scanned:?}");
    assert!(scanned[2].1 + scanned[2].2 < 4 * (scanned[0].1 + scanned[0].2 + 1) + 20, "{scanned:?}");
}

#[test]
fn a_format_without_erase_stays_formatted() {
    sim::run(async {
        let mut ftl = Ftl::new(Nand::new(3, 0));
        let mut t = 1_000_000u64;
        for lba in 0..200u32 {
            sleep_until_ns(t).await;
            ftl.write(lba, &pat(lba, 1), t).await.unwrap();
            t += 120_000;
        }
        let done = ftl.format_namespace(t, false).await;
        sleep_until_ns(done).await;
        let mut nand = ftl.into_nand();
        nand.power_cut(done + 1_000_000);
        nand.reset_timing();
        let mut f = Ftl::new(nand);
        let ms = f.mount().await;
        assert!(ms.used_checkpoint);
        assert!((0..200).all(|l| !f.is_mapped(l)), "the formatted data came back");
    });
}

// ---- the flash model ----------------------------------------------------------------------------------

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_program_cut_short_is_torn_and_one_that_never_started_is_erased() {
    let mut n = Nand::new(1, 0);
    let data = vec![0x3Cu8; PAGE_SIZE];
    // two programs queued on the same die: the first is in its tPROG at the cut, the second has not begun
    let (d0, s0) = n.program(0, &data, 5, 1, 0);
    let (d1, s1) = n.program(1, &data, 6, 2, 0);
    assert_eq!((s0, s1), (NandStatus::Ok, NandStatus::Ok));
    assert!(d1 > d0);
    let rep = n.power_cut(d0 - 100_000);
    assert_eq!((rep.torn_programs, rep.reverted_programs), (1, 1));
    assert!(n.oob(0).torn && n.oob(0).programmed);
    assert!(!n.oob(1).programmed, "the second page is erased again");
    assert_eq!(n.next_page(0), 1, "the torn page stays used, the next one is free");
    let mut b = vec![0u8; PAGE_SIZE];
    assert_eq!(n.read(0, &mut b, 0).status, NandStatus::Uncorrectable);
    // finished before the cut: intact
    let mut m = Nand::new(1, 0);
    let (d, _) = m.program(0, &data, 5, 1, 0);
    assert_eq!(m.power_cut(d).torn_programs, 0);
    assert_eq!(m.read(0, &mut b, d).status, NandStatus::Ok);
    assert_eq!(b, data);
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn an_erase_cut_short_tears_the_block_and_one_that_never_started_is_undone() {
    let data = vec![0x11u8; PAGE_SIZE];
    // an erase queued behind a program of the same die never starts: the block keeps its page
    let mut n = Nand::new(1, 0);
    let (d, _) = n.program(0, &data, 9, 1, 0);
    let (e, _) = n.erase(0, 0);
    assert!(e > d);
    let rep = n.power_cut(d);
    assert_eq!((rep.reverted_erases, rep.torn_erases), (1, 0));
    assert!(n.oob(0).programmed && !n.oob(0).torn);
    assert_eq!(n.pe_cycles(0), 0);
    // an erase in progress tears the block
    let mut m = Nand::new(1, 0);
    m.program(0, &data, 9, 1, 0);
    let (_, _) = m.erase(0, 1_000_000);
    let rep = m.power_cut(1_000_000 + T_ERASE_NS / 2);
    assert_eq!((rep.torn_erases, rep.reverted_erases), (1, 0));
    assert!(m.oob(0).torn && m.oob(5).torn);
    assert_eq!(m.next_page(0), PAGES_PER_BLOCK);
}

// ---- the power-fail signal ----------------------------------------------------------------------------

async fn write_pages(ssd: &Ssd, n: u32, byte: u8) {
    let buf = ssd.host_alloc(PAGE_SIZE);
    for lba in 0..n {
        ssd.host_fill(buf, PAGE_SIZE, byte.wrapping_add(lba as u8));
        assert_eq!(ssd.write(lba as u64, 1, buf).await, ssd_dma_fw_embassy::Status::Success);
    }
}

fn mapped_count(ssd: &Ssd, n: u32) -> u32 {
    let f = ssd.ftl.get();
    (0..n).filter(|&l| f.is_mapped(l)).count() as u32
}

#[test]
fn power_fail_with_hold_up_flushes_the_buffered_writes_and_is_clean() {
    let ssd = Ssd::new();
    ssd.set_plp(true);
    let rep = sim::run(ssd.drive(async {
        write_pages(&ssd, 24, 0x40).await;
        let r = ssd.power_fail().await;
        // I/O is refused once the signal was handled
        let buf = ssd.host_alloc(PAGE_SIZE);
        assert_ne!(ssd.write(30, 1, buf).await, ssd_dma_fw_embassy::Status::Success);
        r
    }));
    assert!(rep.plp && rep.in_budget, "{rep:?}");
    let ssd = ssd.power_cycle(); // power goes at the end of the sequence
    assert_eq!(mapped_count(&ssd, 24), 24, "every acknowledged write is on the flash");
    sim::run(ssd.drive(async {
        assert_eq!(ssd.smart_log(false).await.unwrap().unsafe_shutdowns, 0, "a flush within the budget is a clean shutdown");
        let buf = ssd.host_alloc(PAGE_SIZE);
        for lba in 0..24u64 {
            assert_eq!(ssd.read(lba, 1, buf).await, ssd_dma_fw_embassy::Status::Success);
            assert_eq!(ssd.host_copy_out(buf, PAGE_SIZE), vec![0x40u8.wrapping_add(lba as u8); PAGE_SIZE]);
        }
    }));
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn without_hold_up_the_buffered_writes_are_lost_and_the_shutdown_is_unsafe() {
    let ssd = Ssd::new();
    let rep = sim::run(ssd.drive(async {
        write_pages(&ssd, 24, 0x40).await;
        ssd.power_fail().await
    }));
    assert!(!rep.plp);
    let ssd = ssd.power_cycle();
    let kept = mapped_count(&ssd, 24);
    assert!(kept < 24, "writes still in the buffer cannot survive without hold-up energy (kept {kept})");
    sim::run(ssd.drive(async {
        assert_eq!(ssd.smart_log(false).await.unwrap().unsafe_shutdowns, 1);
    }));
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_hold_up_budget_that_is_too_short_is_reported_and_costs_the_tail() {
    let ssd = Ssd::new();
    ssd.set_plp(true);
    ssd.set_plp_budget_ns(40_000); // 40 us: less than one program
    let rep = sim::run(ssd.drive(async {
        write_pages(&ssd, 24, 0x40).await;
        ssd.power_fail().await
    }));
    assert!(rep.plp && !rep.in_budget, "{rep:?}");
    let ssd = ssd.power_cycle();
    assert!(mapped_count(&ssd, 24) < 24);
    sim::run(ssd.drive(async {
        assert_eq!(ssd.smart_log(false).await.unwrap().unsafe_shutdowns, 1);
    }));
}

#[test]
fn a_flush_without_hold_up_makes_the_data_and_the_trims_durable() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        write_pages(&ssd, 16, 0x10).await;
        assert_eq!(ssd.trim(3, 4).await, ssd_dma_fw_embassy::Status::Success);
        assert_eq!(ssd.flush().await, ssd_dma_fw_embassy::Status::Success);
    }));
    let ssd = ssd.power_cycle();
    let f = ssd.ftl.get();
    assert!((0..16).all(|l| f.is_mapped(l) == !(3..7).contains(&l)), "the trimmed blocks stay trimmed");
}

#[cfg(feature = "shell")]
#[test]
fn the_shell_power_fail_command_runs_the_sequence() {
    let ssd = Ssd::new();
    let out = sim::run(ssd.drive(async {
        write_pages(&ssd, 8, 0x20).await;
        let a = ssd.shell_exec("powerfail").await.to_string();
        let b = ssd.shell_exec("powerfail plp on").await.to_string();
        let c = ssd.shell_exec("powerfail budget 5000").await.to_string();
        let d = ssd.shell_exec("powerfail status").await.to_string();
        (a, b, c, d)
    }));
    assert!(out.0.contains("no hold-up hardware"), "{}", out.0);
    assert!(out.1.contains("declared present"), "{}", out.1);
    assert!(out.2.contains("5000 us"), "{}", out.2);
    assert!(out.3.contains("hold-up budget 5000 us") && out.3.contains("metadata: checkpoint id"), "{}", out.3);
}
