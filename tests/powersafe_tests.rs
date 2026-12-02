//! Power safety: torn programs and erases, the L2P checkpoint and TRIM journal, bounded mount, and the power-fail protection sequence.
//!
//! The FTL tests run a random workload on the simulated flash with a power cut armed at the k-th flash operation (that program or erase is torn,
//! the later ones are undone), mount again and compare what the drive returns with what the host was promised:
//!
//! * a write that returned before the cut is there (the latest such one for each block);
//! * the write the cut fell in may be there or not, and its block keeps either the new or the previous content (never garbage, never a torn page);
//! * a TRIM is gone for good once a journal flush covering it has returned before the cut; before that either outcome is allowed.
//!
//! Run:  cargo test --release --features sim --test powersafe_tests

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::ftl::{Ftl, MountStats};
use ssd_dma_fw_embassy::nand::{Nand, NandStatus, PowerCutReport};
use ssd_dma_fw_embassy::sim;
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
    /// A write: version, whether it returned before the cut.
    W(u64, bool),
    /// A TRIM; whether a journal flush covering it returned before the cut.
    T(bool),
}

struct Trace {
    ev: Vec<Vec<Ev>>,
    /// The flash operations (programs + erases) before and after each write that wrote a checkpoint.
    ckpts: Vec<(u64, u64)>,
    /// Host operations done.
    ops: u64,
    /// Flash operations of the whole run.
    flash_ops: u64,
}

struct Cfg {
    seed: u64,
    hot: u32,
    ops: u64,
    trims: bool,
}

fn flash_ops(f: &Ftl<Nand>) -> u64 {
    f.nand.stats.page_progs + f.nand.stats.block_erases
}

/// Run the workload on a fresh flash with a power cut armed at flash operation `cut` (`None`: no cut), then power-cycle and mount.
fn run_cut(cfg: &Cfg, cut: Option<u32>) -> (Ftl<Nand>, Trace, MountStats, PowerCutReport) {
    let (ftl, tr) = bo(async {
        let mut ftl = Ftl::new(Nand::new(7, INITIAL_BAD_BLOCKS));
        if let Some(k) = cut {
            ftl.nand.arm_cut(k);
        }
        let mut rng = Rng(cfg.seed | 1);
        let mut tr = Trace { ev: vec![Vec::new(); cfg.hot as usize], ckpts: Vec::new(), ops: 0, flash_ops: 0 };
        let mut ver = 1u64;
        for i in 0..cfg.ops {
            if ftl.nand.cut_gone() {
                break; // the power is gone: the host sees nothing more
            }
            let lba = rng.below(cfg.hot as u64) as u32;
            if cfg.trims && rng.below(10) == 0 {
                ftl.trim(lba);
                tr.ev[lba as usize].push(Ev::T(false));
            } else {
                let (c0, f0) = (ftl.meta_stats().checkpoints, flash_ops(&ftl));
                ftl.write(lba, &pat(lba, ver)).await.expect("write");
                tr.ev[lba as usize].push(Ev::W(ver, !ftl.nand.cut_gone()));
                if ftl.meta_stats().checkpoints > c0 {
                    tr.ckpts.push((f0, flash_ops(&ftl)));
                }
                ver += 1;
            }
            if cfg.trims && i % 37 == 36 {
                ftl.flush_meta().await.expect("flush");
                if !ftl.nand.cut_gone() {
                    for evs in tr.ev.iter_mut() {
                        for e in evs.iter_mut() {
                            if let Ev::T(x @ false) = e {
                                *x = true;
                            }
                        }
                    }
                }
            }
            if i % 50 == 49 {
                while ftl.bg_needed() && !ftl.nand.cut_gone() && ftl.background().await {}
            }
            tr.ops += 1;
        }
        tr.flash_ops = flash_ops(&ftl);
        (ftl, tr)
    });
    let mut nand = ftl.into_nand();
    let rep = nand.power_cut();
    if std::env::var("PS_DBG").is_ok() {
        eprintln!("cut {cut:?}: {rep:?}");
    }
    let mut f = Ftl::new(nand);
    let ms = bo(f.mount());
    (f, tr, ms, rep)
}

/// What the host may find at `lba` after the cut: `None` entries stand for "unmapped".
fn allowed(evs: &[Ev]) -> Vec<Option<u64>> {
    let mut a: Vec<Option<u64>> = vec![None];
    for e in evs {
        match *e {
            Ev::W(v, true) => a = vec![Some(v)],
            // not acknowledged: the host may find either the old content or the new
            Ev::W(v, false) => {
                if !a.contains(&Some(v)) {
                    a.push(Some(v));
                }
            }
            Ev::T(true) => a = vec![None],
            Ev::T(false) => {
                if !a.contains(&None) {
                    a.push(None);
                }
            }
        }
    }
    a
}

fn check(f: &mut Ftl<Nand>, tr: &Trace, cut: Option<u32>, what: &str) {
    let mut page = vec![0u8; PAGE_SIZE];
    for (lba, evs) in tr.ev.iter().enumerate() {
        bo(f.peek(lba as u32, &mut page));
        let got = match decode(&page) {
            None => panic!("{what}: lba {lba} returns garbage after the cut at {cut:?}"),
            Some(None) => None,
            Some(Some((l, v))) => {
                assert_eq!(l as usize, lba, "{what}: lba {lba} returns the content of block {l}");
                Some(v)
            }
        };
        let ok = allowed(evs);
        assert!(ok.contains(&got), "{what}: lba {lba} after a cut at {cut:?}: got {got:?}, allowed {ok:?}, events {evs:?}");
    }
}

/// Cut at about `n` points spread over the flash operations of the uncut run; returns how many cuts tore an operation.
fn sweep(cfg: &Cfg, n: u64, what: &str) -> u32 {
    let (_, full, _, _) = run_cut(cfg, None);
    let step = (full.flash_ops / n).max(1);
    let mut torn = 0;
    let mut k = cfg.seed % step;
    while k < full.flash_ops {
        let (mut f, tr, _, rep) = run_cut(cfg, Some(k as u32));
        check(&mut f, &tr, Some(k as u32), what);
        torn += (rep.torn_programs + rep.torn_erases > 0) as u32;
        k += step;
    }
    torn
}

#[test]
fn acknowledged_writes_survive_a_power_cut_at_any_time() {
    for seed in [1u64, 2, 3] {
        let cfg = Cfg { seed, hot: 300, ops: 1500, trims: false };
        assert!(sweep(&cfg, 40, "writes") > 30, "the cuts tear operations");
        // with no cut at all the workload has passed the checkpoint interval, so a checkpoint is what mount loads
        let (mut f, tr, ms, rep) = run_cut(&cfg, None);
        check(&mut f, &tr, None, "uncut");
        assert_eq!(rep, PowerCutReport::default(), "no armed cut, nothing torn");
        assert!(tr.ops > CKPT_INTERVAL_PAGES as u64 && ms.used_checkpoint, "checkpoint after {} writes", tr.ops);
    }
}

#[test]
fn trims_are_durable_after_a_flush_and_never_corrupt_anything() {
    for seed in [11u64, 12] {
        let cfg = Cfg { seed, hot: 300, ops: 1500, trims: true };
        assert!(sweep(&cfg, 35, "trims") > 25);
    }
}

#[test]
fn a_cut_inside_a_checkpoint_leaves_a_complete_one() {
    let cfg = Cfg { seed: 5, hot: 300, ops: 4000, trims: false };
    // find the flash operations that wrote a checkpoint
    let (_, tr, _, _) = run_cut(&cfg, None);
    assert!(tr.ckpts.len() >= 2, "the workload writes several checkpoints, found {}", tr.ckpts.len());
    let mut cuts = 0;
    for &(f0, f1) in tr.ckpts.iter().take(3) {
        for k in (f0..f1).step_by(2) {
            let (mut f, tr, ms, rep) = run_cut(&cfg, Some(k as u32));
            check(&mut f, &tr, Some(k as u32), "checkpoint window");
            assert!(rep.torn_programs + rep.torn_erases == 1, "cut {k}: {rep:?}");
            assert!(ms.used_checkpoint || tr.ops < CKPT_INTERVAL_PAGES as u64 + 300, "a complete checkpoint is found or none was finished yet");
            cuts += 1;
        }
    }
    assert!(cuts > 10, "{cuts} cuts inside checkpoints");
}

#[test]
fn mount_time_does_not_grow_with_the_data_on_the_drive() {
    let mut scanned = Vec::new();
    for passes in [1u64, 3, 6] {
        let cfg = Cfg { seed: 21, hot: LOGICAL_BLOCKS as u32 / 2, ops: passes * 3000, trims: false };
        let (mut f, tr, ms, _) = run_cut(&cfg, None);
        check(&mut f, &tr, None, "bounded mount");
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
    bo(async {
        let mut ftl = Ftl::new(Nand::new(3, 0));
        for lba in 0..200u32 {
            ftl.write(lba, &pat(lba, 1)).await.unwrap();
        }
        ftl.format_namespace(false).await;
        let mut nand = ftl.into_nand();
        nand.power_cut();
        let mut f = Ftl::new(nand);
        let ms = f.mount().await;
        assert!(ms.used_checkpoint);
        assert!((0..200).all(|l| !f.is_mapped(l)), "the formatted data came back");
    });
}

// ---- the flash model ----------------------------------------------------------------------------------

#[test]
fn a_program_cut_short_is_torn_and_one_after_the_cut_is_undone() {
    let mut n = Nand::new(1, 0);
    let data = vec![0x3Cu8; PAGE_SIZE];
    // the cut falls in the first program; the second comes after it and never reaches the cells
    n.arm_cut(0);
    let s0 = n.program(0, &data, 5, 1);
    assert!(n.cut_gone());
    let s1 = n.program(1, &data, 6, 2);
    assert_eq!((s0, s1), (NandStatus::Ok, NandStatus::Ok), "the firmware does not know yet");
    let rep = n.power_cut();
    assert_eq!((rep.torn_programs, rep.reverted_programs), (1, 1));
    assert!(n.oob(0).torn && n.oob(0).programmed);
    assert!(!n.oob(1).programmed, "the second page is erased again");
    assert_eq!(n.next_page(0), 1, "the torn page stays used, the next one is free");
    let mut b = vec![0u8; PAGE_SIZE];
    assert_eq!(n.read(0, &mut b).status, NandStatus::Uncorrectable);
    // finished before the cut: intact
    let mut m = Nand::new(1, 0);
    m.arm_cut(1);
    m.program(0, &data, 5, 1);
    assert!(!m.cut_gone());
    assert_eq!(m.power_cut().torn_programs, 0);
    assert_eq!(m.read(0, &mut b).status, NandStatus::Ok);
    assert_eq!(b, data);
}

#[test]
fn an_erase_cut_short_tears_the_block_and_one_after_the_cut_is_undone() {
    let data = vec![0x11u8; PAGE_SIZE];
    // an erase after the cut never happens: the block keeps its page
    let mut n = Nand::new(1, 0);
    n.arm_cut(0);
    n.program(1 * PAGES_PER_BLOCK as u32, &data, 8, 1); // torn: the cut falls here
    n.erase(0);
    let rep = n.power_cut();
    assert_eq!((rep.reverted_erases, rep.torn_erases), (1, 0));
    assert_eq!(n.pe_cycles(0), 0);
    // an erase the cut falls in tears the block
    let mut m = Nand::new(1, 0);
    m.program(0, &data, 9, 1);
    m.arm_cut(0);
    m.erase(0);
    let rep = m.power_cut();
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
