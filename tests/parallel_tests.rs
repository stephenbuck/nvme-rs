//! NAND parallelism: throughput of the simulated drive at several queue depths (numbers are printed with `--nocapture`).
//!
//! Run:  cargo test --release --features sim --test parallel_tests -- --nocapture

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::workload::{self, WlCfg};
use ssd_dma_fw_embassy::{Op, Ssd, Status};

mod common;
use common::run;

fn cfg(op: Op, random: bool, nblocks: u32, qd: u32, total: u64) -> WlCfg {
    WlCfg { op, random, nblocks, qd, total, span: 2048, seed: 9 }
}

#[test]
fn throughput_report() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let pre = cfg(Op::Write, false, MAX_XFER_BLOCKS as u32, 4, (2048 / MAX_XFER_BLOCKS) as u64);
        workload::run(&ssd, &pre).await;
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        for (name, c) in [
            ("4K rand read  QD1 ", cfg(Op::Read, true, 1, 1, 2000)),
            ("4K rand read  QD8 ", cfg(Op::Read, true, 1, 8, 8000)),
            ("4K rand read  QD31", cfg(Op::Read, true, 1, 31, 8000)),
            ("4K rand write QD1 ", cfg(Op::Write, true, 1, 1, 2000)),
            ("4K rand write QD8 ", cfg(Op::Write, true, 1, 8, 8000)),
            ("4K rand write QD31", cfg(Op::Write, true, 1, 31, 8000)),
            ("128K seq read QD8 ", cfg(Op::Read, false, MAX_XFER_BLOCKS as u32, 8, 400)),
            ("128K seq write QD1", cfg(Op::Write, false, MAX_XFER_BLOCKS as u32, 1, 200)),
            ("128K seq write QD2", cfg(Op::Write, false, MAX_XFER_BLOCKS as u32, 2, 200)),
            ("128K seq write QD4", cfg(Op::Write, false, MAX_XFER_BLOCKS as u32, 4, 400)),
            ("128K seq write QD8", cfg(Op::Write, false, MAX_XFER_BLOCKS as u32, 8, 400)),
        ] {
            let (p0, e0, s0, g0) = {
                let f = ssd.ftl.borrow();
                let st = f.nand_stats();
                (st.page_progs, st.block_erases, f.stats().fg_gc_stalls, f.stats().gc_runs)
            };
            let sense0 = {
                let f = ssd.ftl.borrow();
                f.nand_stats().page_senses
            };
            let r = workload::run(&ssd, &c).await;
            let f = ssd.ftl.borrow();
            let st = f.nand_stats();
            println!(
                "PERF {name}: {:>8.0} IOPS {:>7.1} MB/s  (programs {} for {} cmds x {} blocks, erases {}, GC runs {}, foreground GC stalls {}, die busy {:.0}%)",
                r.iops, r.mbps, st.page_progs - p0, c.total, c.nblocks, st.block_erases - e0, f.stats().gc_runs - g0, f.stats().fg_gc_stalls - s0,
                ((st.page_progs - p0) * T_PROG_NS + (st.block_erases - e0) * T_ERASE_NS + (st.page_senses - sense0) * T_READ_NS) as f64 * 100.0 / (r.elapsed_ns as f64 * NUM_DIES as f64)
            );
        }
    });
}

/// The FTL alone: pages issued back to back at one instant finish at the rate the dies allow.
#[test]
fn ftl_writes_spread_over_all_dies() {
    use ssd_dma_fw_embassy::ftl::Ftl;
    use ssd_dma_fw_embassy::nand::Nand;
    common::bo(async {
        let mut ftl = Ftl::new(Nand::new(7, INITIAL_BAD_BLOCKS));
        let page = vec![0x5Au8; PAGE_SIZE];
        let n = 2000u32;
        let mut last = 0u64;
        for lba in 0..n {
            last = last.max(ftl.write(lba % 1500, &page, 1_000_000).await.unwrap());
        }
        let ideal = n as u64 * T_PROG_NS / NUM_DIES as u64;
        println!("PERF ftl: {n} writes at one instant done after {} us, ideal {} us ({:.0}%)", (last - 1_000_000) / 1000, ideal / 1000, ideal as f64 * 100.0 / (last - 1_000_000) as f64);
    });
}

/// The FTL with a write buffer of `WRITE_BUF_SLOTS` pages in front of it, as the firmware uses it: a page is issued when the slot it takes frees.
#[test]
fn ftl_behind_a_write_buffer_keeps_the_dies_busy() {
    use ssd_dma_fw_embassy::ftl::Ftl;
    use ssd_dma_fw_embassy::nand::Nand;
    common::bo(async {
        let mut ftl = Ftl::new(Nand::new(7, INITIAL_BAD_BLOCKS));
        let page = vec![0x5Au8; PAGE_SIZE];
        let mut slots = vec![0u64; WRITE_BUF_SLOTS];
        let n = 8000u32;
        let mut x = 12345u64;
        let mut last = 0u64;
        for i in 0..n {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let lba = if i < 2048 { i } else { (x % 2048) as u32 };
            let (s, free) = slots.iter().copied().enumerate().min_by_key(|&(_, f)| f).unwrap();
            let issue = free.max(1_000_000);
            let done = ftl.write(lba, &page, issue).await.unwrap();
            slots[s] = done;
            last = last.max(done);
            if i % 50 == 49 {
                while ftl.bg_needed() && ftl.background(issue).await.is_some() {}
            }
        }
        let st = ftl.nand.stats;
        let busy = (st.page_progs * T_PROG_NS + st.block_erases * T_ERASE_NS) as f64 * 100.0 / ((last - 1_000_000) as f64 * NUM_DIES as f64);
        println!("PERF ftl+buffer: {n} writes in {} ms = {:.0} IOPS, die busy {busy:.0}% (programs {}, erases {})", (last - 1_000_000) / 1_000_000, n as f64 * 1e9 / (last - 1_000_000) as f64, st.page_progs, st.block_erases);
    });
}

/// The channel schedule books transfers into gaps: a program queued behind a busy die takes its bus slot later, and a program on the other die of
/// the channel is not made to wait for it.
#[test]
fn a_queued_transfer_does_not_block_the_other_die_on_the_channel() {
    use ssd_dma_fw_embassy::nand::{die_to_ch, Nand};
    const _: () = assert!(DIES_PER_CHANNEL >= 2);
    let mut n = Nand::new(3, 0);
    let first_good = |n: &Nand, die: usize| (die * BLOCKS_PER_DIE..(die + 1) * BLOCKS_PER_DIE).find(|&g| !n.is_bad(g)).unwrap();
    let (a, b) = (first_good(&n, 0), first_good(&n, 1));
    assert_eq!(die_to_ch(0), die_to_ch(1));
    let page = vec![1u8; PAGE_SIZE];
    let (d1, _) = n.program((a * PAGES_PER_BLOCK) as u32, &page, 0, 0, 0);
    let (d2, _) = n.program((a * PAGES_PER_BLOCK + 1) as u32, &page, 1, 1, 0); // waits for die 0: its transfer is booked at about d1
    let (d3, _) = n.program((b * PAGES_PER_BLOCK) as u32, &page, 2, 2, 0); // die 1 is idle: it goes at once
    assert!(d2 >= d1 + T_PROG_NS, "{d2} {d1}");
    assert!(d3 < d1 + 100_000, "the other die waited for a transfer booked far ahead: {d3} vs {d1}");
}
