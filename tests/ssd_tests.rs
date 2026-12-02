//! Self-checking test suite (port of the C / std-Rust suites): DMA path,
//! queues, latency model, FTL (GC / wear leveling / bad blocks), ECC & error
//! handling, recovery.  The firmware runs as async tasks on the deterministic
//! virtual-time driver (`sim::run`).
//!
//! Run:  cargo test --release --features sim
//! (add `-- --test-threads=4` on small machines: each test owns a ~36 MiB drive)


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::dma_hw::{GST_READY, IRQ_DONE, IRQ_ERR};
use ssd_dma_fw_embassy::ftl::Ftl;
use ssd_dma_fw_embassy::nand::{ppn_to_gb, Nand};
use ssd_dma_fw_embassy::workload::{self, WlCfg};
use ssd_dma_fw_embassy::{Op, Ssd, Status};

// ---- helpers ---------------------------------------------------------------

/// Run host-side `body` with the firmware tasks running alongside.
mod common;
use common::{bo, run};

/// Deterministic per-(lba, epoch) page pattern.
fn fill(p: &mut [u8], lba: u32, epoch: u32) {
    let mut x = lba
        .wrapping_mul(2654435761)
        .wrapping_add(epoch.wrapping_mul(40503))
        .wrapping_add(1);
    for b in p.iter_mut().take(PAGE_SIZE) {
        x = x.wrapping_mul(1664525).wrapping_add(1013904223);
        *b = (x >> 24) as u8;
    }
}

fn verify(p: &[u8], lba: u32, epoch: u32) -> bool {
    let mut r = vec![0u8; PAGE_SIZE];
    fill(&mut r, lba, epoch);
    r[..] == p[..PAGE_SIZE]
}

struct Rng(u64);
impl Rng {
    fn new() -> Self {
        Rng(0x9E3779B97F4A7C15)
    }
    fn next(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        (x.wrapping_mul(2685821657736338717) >> 32) as u32
    }
}

fn page_addr(base: u64, i: u32) -> u64 {
    base + (i as usize * PAGE_SIZE) as u64
}

fn verify_at(ssd: &Ssd, addr: u64, lba: u32, epoch: u32) -> bool {
    ssd.host_with(addr, PAGE_SIZE, |s| verify(s, lba, epoch))
}

fn all_zero_at(ssd: &Ssd, addr: u64) -> bool {
    ssd.host_with(addr, PAGE_SIZE, |s| s.iter().all(|&b| b == 0))
}

/// Fill `n` host pages with the pattern and write them.
async fn write_epoch(ssd: &Ssd, lba: u32, n: u32, epoch: u32, hb: u64) -> Status {
    for i in 0..n {
        ssd.host_with(page_addr(hb, i), PAGE_SIZE, |s| fill(s, lba + i, epoch));
    }
    ssd.write(lba as u64, n, hb).await
}

async fn read_ok(ssd: &Ssd, lba: u32, n: u32, hb: u64) -> bool {
    ssd.read(lba as u64, n, hb).await == Status::Success
}

// ---- tests -------------------------------------------------------------------

#[test]
fn init_and_geometry() {
    let ssd = Ssd::new();
    assert_eq!(ssd.ftl.borrow().free_blocks(), TOTAL_BLOCKS - INITIAL_BAD_BLOCKS);
    assert_eq!(ssd.ftl.borrow().nand_stats().bad_blocks as usize, INITIAL_BAD_BLOCKS);
    let hw = ssd.dma.hw.borrow();
    assert!(hw.global_status & GST_READY != 0);
    assert_eq!(hw.global_ctrl, 1);
    assert_eq!(hw.ch[0].irq_enable, IRQ_DONE | IRQ_ERR);
    println!(
        "capacity={} LBAs ({} MiB), raw={} pages",
        LOGICAL_BLOCKS,
        (LOGICAL_BLOCKS * PAGE_SIZE) >> 20,
        TOTAL_PAGES
    );
}

#[test]
fn write_read_integrity() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(MAX_XFER_BLOCKS * PAGE_SIZE);
    run(&ssd, async {
        let epoch = 7;
        let mut lba = 0u32;
        for n in 1..=MAX_XFER_BLOCKS as u32 {
            // variable-length commands
            assert_eq!(write_epoch(&ssd, lba, n, epoch, hb).await, Status::Success);
            lba += n;
        }
        lba = 0;
        for n in 1..=MAX_XFER_BLOCKS as u32 {
            ssd.host_fill(hb, MAX_XFER_BLOCKS * PAGE_SIZE, 0);
            assert!(read_ok(&ssd, lba, n, hb).await);
            for i in 0..n {
                assert!(verify_at(&ssd, page_addr(hb, i), lba + i, epoch));
            }
            lba += n;
        }
    });
    assert_eq!(ssd.dma.stats.borrow().errors, 0);
}

#[test]
fn unmapped_reads_zero() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(hb, PAGE_SIZE, 0xAA);
    run(&ssd, async {
        assert!(read_ok(&ssd, LOGICAL_BLOCKS as u32 - 100, 1, hb).await);
    });
    assert!(all_zero_at(&ssd, hb));
}

#[test]
fn invalid_commands() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(MAX_XFER_BLOCKS * PAGE_SIZE);
    let last = LOGICAL_BLOCKS as u64;
    run(&ssd, async {
        assert_eq!(ssd.read(last - 1, 2, hb).await, Status::InvalidField);
        assert_eq!(ssd.read(0, 0, hb).await, Status::InvalidField);
        assert_eq!(ssd.write(0, MAX_XFER_BLOCKS as u32 + 1, hb).await, Status::InvalidField);
        assert_eq!(ssd.trim(last, 1).await, Status::InvalidField);
    });
    assert_eq!(ssd.fw.stats.borrow().errors, 4);
}

#[test]
fn dma_bus_error() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    let bad = HOST_MEM_BASE + HOST_MEM_SIZE as u64; // one past the end of host RAM
    run(&ssd, async {
        assert_eq!(write_epoch(&ssd, 200, 1, 1, hb).await, Status::Success);
        assert_eq!(ssd.read(200, 1, bad).await, Status::DmaError); // D2H bus error
        assert!(ssd.dma.stats.borrow().errors >= 1);
        assert_eq!(ssd.write(201, 1, bad).await, Status::DmaError); // H2D bus error
        assert!(!ssd.ftl.borrow().is_mapped(201)); // a failed write must not map
        assert!(read_ok(&ssd, 200, 1, hb).await); // controller still healthy
        assert!(verify_at(&ssd, hb, 200, 1));
    });
}

#[test]
fn queue_full_and_completion_notification() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE * 40);
    let mut tickets = Vec::new();
    let mut rejected = 0usize;
    for i in 0..40u64 {
        match ssd.submit(Op::Read, i, 1, hb + i * PAGE_SIZE as u64) {
            Ok(t) => tickets.push(t),
            Err(_) => rejected += 1,
        }
    }
    assert_eq!(tickets.len(), QUEUE_DEPTH - 1);
    assert_eq!(rejected, 40 - tickets.len());

    run(&ssd, async {
        // every accepted command completes exactly once
        for t in &tickets {
            assert_eq!(ssd.wait(*t).await.status, Status::Success);
        }
        assert_eq!(ssd.host_outstanding(), 0);
        // command ids are recycled: many more commands than QUEUE_DEPTH
        for i in 0..200u64 {
            assert!(read_ok(&ssd, (i % 100) as u32, 1, hb).await);
        }
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn idle_latencies() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        assert_eq!(write_epoch(&ssd, 10, 1, 1, hb).await, Status::Success);
        let wl = ssd.host_last_latency_ns();
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        assert!(read_ok(&ssd, 10, 1, hb).await);
        let rl = ssd.host_last_latency_ns();
        println!(
            "idle 4K write latency = {:.1} us (buffered), idle 4K read latency = {:.1} us (NAND)",
            wl as f64 / 1e3,
            rl as f64 / 1e3
        );
        assert!(wl > 2000 && wl < 20000); // write-back cache: a few us
        assert!(rl > 60000 && rl < 90000); // tR + bus + ECC + DMA + firmware
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn write_buffer_hit_and_backpressure() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        assert_eq!(write_epoch(&ssd, 77, 1, 3, hb).await, Status::Success);
        assert!(read_ok(&ssd, 77, 1, hb).await); // immediately: DRAM hit
        assert!(verify_at(&ssd, hb, 77, 3));
        assert!(ssd.host_last_latency_ns() < 15000); // far below tR

        let (mut first, mut last) = (0u64, 0u64);
        for i in 0..600u32 {
            assert_eq!(write_epoch(&ssd, 1000 + i, 1, 1, hb).await, Status::Success);
            if i == 0 {
                first = ssd.host_last_latency_ns();
            }
            last = ssd.host_last_latency_ns();
        }
        println!(
            "write latency: first={:.1} us, after cache fills={:.1} us",
            first as f64 / 1e3,
            last as f64 / 1e3
        );
        assert!(last > 10 * first); // sustained writes are limited by NAND, not DRAM
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn flush_waits_for_nand() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        for i in 0..64 {
            assert_eq!(write_epoch(&ssd, i, 1, 1, hb).await, Status::Success);
        }
        assert_eq!(ssd.flush().await, Status::Success);
        println!("flush latency after 64 buffered writes = {:.2} ms", ssd.host_last_latency_ns() as f64 / 1e6);
        assert!(ssd.host_last_latency_ns() > 1_000_000); // > 1 ms: waits for programs
    });
}

#[test]
fn trim() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(4 * PAGE_SIZE);
    run(&ssd, async {
        assert_eq!(write_epoch(&ssd, 40, 4, 1, hb).await, Status::Success);
        let v0 = ssd.ftl.borrow().valid_pages();
        assert_eq!(ssd.trim(41, 2).await, Status::Success);
        assert_eq!(ssd.ftl.borrow().valid_pages(), v0 - 2);
        assert!(read_ok(&ssd, 40, 4, hb).await);
        assert!(verify_at(&ssd, page_addr(hb, 0), 40, 1));
        assert!(all_zero_at(&ssd, page_addr(hb, 1)));
        assert!(all_zero_at(&ssd, page_addr(hb, 2)));
        assert!(verify_at(&ssd, page_addr(hb, 3), 43, 1));
    });
}

/// Garbage collection under a full-drive random-overwrite workload.
#[test]
fn gc_integrity_under_overwrites() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(MAX_XFER_BLOCKS * PAGE_SIZE);
    run(&ssd, async {
        let mut epoch_of = vec![0u32; LOGICAL_BLOCKS];
        let mut rng = Rng::new();

        // fill 100 % of the logical space
        for lba in (0..LOGICAL_BLOCKS as u32).step_by(MAX_XFER_BLOCKS) {
            let n = (LOGICAL_BLOCKS as u32 - lba).min(MAX_XFER_BLOCKS as u32);
            assert_eq!(write_epoch(&ssd, lba, n, 1, hb).await, Status::Success);
            for i in 0..n {
                epoch_of[(lba + i) as usize] = 1;
            }
        }
        // random overwrites
        for k in 0..30000u32 {
            let lba = rng.next() % LOGICAL_BLOCKS as u32;
            let epoch = 2 + k;
            assert_eq!(write_epoch(&ssd, lba, 1, epoch, hb).await, Status::Success);
            epoch_of[lba as usize] = epoch;
            assert!(ssd.ftl.borrow().free_blocks() >= 1);
        }
        ssd.quiesce().await;

        {
            let ftl = ssd.ftl.borrow();
            let f = &ftl.stats();
            let waf = ftl.nand_stats().page_progs as f64 / f.host_writes as f64;
            println!(
                "GC runs={} pages moved={} fg-stalls={}  WAF={:.2}  erases={}",
                f.gc_runs, f.gc_pages_moved, f.fg_gc_stalls, waf, ftl.nand_stats().block_erases
            );
            assert!(f.gc_runs > 100);
            assert!(waf > 1.0 && waf < 5.0);
        }

        // verify everything
        for lba in (0..LOGICAL_BLOCKS as u32).step_by(MAX_XFER_BLOCKS) {
            let n = (LOGICAL_BLOCKS as u32 - lba).min(MAX_XFER_BLOCKS as u32);
            assert!(read_ok(&ssd, lba, n, hb).await);
            for i in 0..n {
                assert!(
                    verify_at(&ssd, page_addr(hb, i), lba + i, epoch_of[(lba + i) as usize]),
                    "data mismatch at lba {}",
                    lba + i
                );
            }
        }
    });
}

/// Wear leveling: hot/cold workload at FTL level (no tasks needed), with and without WL.
fn run_hotcold(wl: bool) -> (u32, u64) {
    let mut ftl = Ftl::new(Nand::new(0xBEEF, INITIAL_BAD_BLOCKS));
    ftl.set_wl_params(wl, 8, 4);
    let mut rng = Rng(0x1234_5678_9ABC_DEF1);
    let mut page = vec![0u8; PAGE_SIZE];
    let mut t = 0u64;

    for lba in 0..LOGICAL_BLOCKS as u32 {
        // cold data, written once
        fill(&mut page, lba, 1);
        bo(ftl.write(lba, &page, t)).unwrap();
        t += 1000;
    }
    let hot = (LOGICAL_BLOCKS / 20) as u32; // 5 % of LBAs get ~all the writes
    let mut epoch = vec![1u32; LOGICAL_BLOCKS];
    for k in 0..150_000u32 {
        let lba = rng.next() % hot;
        epoch[lba as usize] = 2 + k;
        fill(&mut page, lba, epoch[lba as usize]);
        bo(ftl.write(lba, &page, t)).unwrap();
        t += 10_000;
        if (k & 63) == 63 {
            // "idle" background work
            while ftl.bg_needed() {
                if bo(ftl.background(t)).is_none() {
                    break;
                }
            }
        }
    }
    for lba in (0..LOGICAL_BLOCKS as u32).step_by(7) {
        bo(ftl.peek(lba, &mut page));
        assert!(verify(&page, lba, epoch[lba as usize]), "mismatch at lba {}", lba);
    }
    let (mn, mx, avg) = ftl.erase_spread();
    println!(
        "WL {:<3}: erase counts min={} avg={} max={}  spread={}  (wl moves={})",
        if wl { "ON" } else { "OFF" },
        mn,
        avg,
        mx,
        mx - mn,
        ftl.stats.wl_runs
    );
    (mx - mn, ftl.stats.wl_runs)
}

#[test]
fn wear_leveling() {
    let (s_off, runs_off) = run_hotcold(false);
    let (s_on, runs_on) = run_hotcold(true);
    assert_eq!(runs_off, 0);
    assert!(runs_on > 0);
    assert!(s_on < s_off); // static WL must narrow the spread ...
    assert!(s_on * 2 <= s_off); // ... substantially
}

/// ECC, read retry, refresh, uncorrectable errors.
#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn ecc_error_handling() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        for lba in 0..256 {
            // fills 4 blocks
            assert_eq!(write_epoch(&ssd, lba, 1, 1, hb).await, Status::Success);
        }
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;

        let ppn_of = |lba: u32| ssd.ftl.borrow().lookup(lba).unwrap();

        // 1) correctable: 4 bits <= ECC_T, data intact, counters move
        let cb0 = ssd.ftl.borrow().nand_stats().ecc_corrected_bits;
        let p = ppn_of(3);
        ssd.ftl.borrow_mut().inject_read_errors(p, 4);
        assert!(read_ok(&ssd, 3, 1, hb).await);
        assert!(verify_at(&ssd, hb, 3, 1));
        assert!(ssd.ftl.borrow().nand_stats().ecc_corrected_bits >= cb0 + 4);

        // 2) needs read-retry: 20 raw bits -> 10 -> 5 (<= 8) on the 3rd sense; slower but OK
        let rr0 = ssd.ftl.borrow().nand_stats().read_retries;
        let p = ppn_of(5);
        ssd.ftl.borrow_mut().inject_read_errors(p, 20);
        assert!(read_ok(&ssd, 5, 1, hb).await);
        assert!(verify_at(&ssd, hb, 5, 1));
        assert!(ssd.ftl.borrow().nand_stats().read_retries >= rr0 + 2);
        println!("read-retry latency = {:.1} us (vs ~67 us normal)", ssd.host_last_latency_ns() as f64 / 1e3);
        assert!(ssd.host_last_latency_ns() > 150_000);

        // 3) uncorrectable: 100 raw bits can't be recovered -> media error
        let un0 = ssd.ftl.borrow().nand_stats().uncorrectable;
        let p = ppn_of(9);
        ssd.ftl.borrow_mut().inject_read_errors(p, 100);
        assert_eq!(ssd.read(9, 1, hb).await, Status::MediaError);
        assert_eq!(ssd.ftl.borrow().nand_stats().uncorrectable, un0 + 1);
        assert!(ssd.fw.stats.borrow().errors >= 1);

        // 4) read-refresh: 7 corrected bits >= ECC_REFRESH_BITS -> block relocated in background
        let old_gb = ppn_to_gb(ppn_of(17));
        let p = ppn_of(17);
        ssd.ftl.borrow_mut().inject_read_errors(p, 7);
        assert!(read_ok(&ssd, 17, 1, hb).await);
        ssd.quiesce().await;
        assert!(ssd.ftl.borrow().stats().refresh_flagged >= 1);
        assert_ne!(ppn_to_gb(ppn_of(17)), old_gb); // moved to a fresh block
        assert!(read_ok(&ssd, 17, 1, hb).await);
        assert!(verify_at(&ssd, hb, 17, 1));
    });
}

/// Program failure -> retry elsewhere -> block retired.
#[test]
fn program_failure_and_bad_block_retirement() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        let mut epoch_of = vec![0u32; LOGICAL_BLOCKS];
        let mut rng = Rng::new();

        assert_eq!(write_epoch(&ssd, 0, 1, 1, hb).await, Status::Success); // die 0 write point
        epoch_of[0] = 1;
        let gb = ppn_to_gb(ssd.ftl.borrow().lookup(0).unwrap());
        ssd.ftl.borrow_mut().inject_program_fail(gb);
        for lba in 1..=4u32 {
            // the 4th write lands on die 0 again and hits the failure
            assert_eq!(write_epoch(&ssd, lba, 1, 1, hb).await, Status::Success);
            epoch_of[lba as usize] = 1;
        }
        assert_eq!(ssd.ftl.borrow().nand_stats().program_fails, 1);
        assert_eq!(ssd.ftl.borrow().stats().program_failures, 1);
        assert!(read_ok(&ssd, 4, 1, hb).await); // the write was transparently retried
        assert!(verify_at(&ssd, hb, 4, 1));

        // keep writing; GC relocates the suspect block and retires it
        for k in 0..4000u32 {
            let lba = rng.next() % 2000;
            epoch_of[lba as usize] = 2 + k;
            assert_eq!(write_epoch(&ssd, lba, 1, epoch_of[lba as usize], hb).await, Status::Success);
        }
        ssd.quiesce().await;
        assert_eq!(ssd.ftl.borrow().stats().blocks_retired, 1);
        for lba in 0..2000u32 {
            if epoch_of[lba as usize] != 0 {
                assert!(read_ok(&ssd, lba, 1, hb).await);
                assert!(verify_at(&ssd, hb, lba, epoch_of[lba as usize]), "mismatch at lba {}", lba);
            }
        }
    });
}

/// End of life: blocks wear out and the drive degrades gracefully.
#[test]
fn endurance_exhaustion() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.ftl.borrow_mut().set_endurance(3); // absurdly low to reach end-of-life quickly
    run(&ssd, async {
        let mut epoch_of = vec![0u32; LOGICAL_BLOCKS];
        let mut rng = Rng::new();
        let (mut ok, mut nospace, mut other) = (0u32, 0u32, 0u32);
        let mut k = 0u32;
        while k < 60000 && nospace < 5 {
            let lba = rng.next() % 3000;
            match write_epoch(&ssd, lba, 1, 2 + k, hb).await {
                Status::Success => {
                    epoch_of[lba as usize] = 2 + k;
                    ok += 1;
                }
                Status::NoSpace => nospace += 1,
                _ => other += 1,
            }
            k += 1;
        }
        ssd.quiesce().await;
        let bad = ssd.ftl.borrow().nand_stats().bad_blocks;
        println!("writes ok={}, out-of-space={}, bad blocks={} (factory {})", ok, nospace, bad, INITIAL_BAD_BLOCKS);
        assert_eq!(other, 0);
        assert!(nospace > 0); // degraded to NO_SPACE, not a crash
        assert!(bad as usize > INITIAL_BAD_BLOCKS + 10);
        for lba in 0..3000u32 {
            // acknowledged data must survive
            if epoch_of[lba as usize] != 0 {
                assert!(read_ok(&ssd, lba, 1, hb).await);
                assert!(verify_at(&ssd, hb, lba, epoch_of[lba as usize]), "mismatch at lba {}", lba);
            }
        }
    });
}

/// Power cycle: the firmware tasks are dropped, the mapping is rebuilt from OOB.
#[test]
fn power_cycle_recovery() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    let mut epoch_of = vec![0u32; LOGICAL_BLOCKS];
    run(&ssd, async {
        let mut rng = Rng::new();
        for k in 0..3000u32 {
            let lba = rng.next() % 600;
            epoch_of[lba as usize] = 1 + k;
            assert_eq!(write_epoch(&ssd, lba, 1, epoch_of[lba as usize], hb).await, Status::Success);
        }
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
    });
    let valid_before = ssd.ftl.borrow().valid_pages();

    let ssd = ssd.power_cycle(); // RAM state lost, NAND kept
    assert_eq!(ssd.ftl.borrow().valid_pages(), valid_before);
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        for lba in 0..600u32 {
            if epoch_of[lba as usize] != 0 {
                assert!(read_ok(&ssd, lba, 1, hb).await);
                assert!(verify_at(&ssd, hb, lba, epoch_of[lba as usize]), "mismatch at lba {}", lba);
            }
        }
        assert_eq!(write_epoch(&ssd, 700, 1, 9, hb).await, Status::Success); // usable afterwards
    });
}

/// Performance model sanity.
#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn parallelism_and_throughput() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let pre = WlCfg {
            op: Op::Write,
            random: false,
            nblocks: MAX_XFER_BLOCKS as u32,
            qd: 4,
            total: (2048 / MAX_XFER_BLOCKS) as u64,
            span: 2048,
            seed: 1,
        };
        workload::run(&ssd, &pre).await;
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;

        let r1 = WlCfg { op: Op::Read, random: true, nblocks: 1, qd: 1, total: 2000, span: 2048, seed: 5 };
        let r8 = WlCfg { op: Op::Read, random: true, nblocks: 1, qd: 8, total: 8000, span: 2048, seed: 5 };
        let a = workload::run(&ssd, &r1).await;
        let b = workload::run(&ssd, &r8).await;
        println!(
            "4K random read: QD1 = {:.0} IOPS ({:.0} MB/s), QD8 = {:.0} IOPS ({:.0} MB/s)",
            a.iops, a.mbps, b.iops, b.mbps
        );
        assert!(a.iops > 10000.0 && a.iops < 20000.0); // ~ 1 / 70 us
        assert!(b.iops > 2.5 * a.iops); // die/channel parallelism
        assert!(b.iops < 70000.0); // ceiling: 4 dies x 1 / ~62 us

        ssd.fw.stats.borrow_mut().reset();
        let h = ssd.host_alloc(PAGE_SIZE);
        let mut rng = Rng::new();
        for _ in 0..300 {
            ssd.read((rng.next() % 2048) as u64, 1, h).await;
        }
        let st = ssd.fw.stats.borrow();
        let p50 = st.latency_pct_ns(false, 50);
        let p99 = st.latency_pct_ns(false, 99);
        assert!(p50 > 0 && p50 <= p99 && p99 <= st.lat_max[0]);
    });
}
