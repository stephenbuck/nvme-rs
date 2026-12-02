//! Benchmark demo on virtual time: throughput, latency, write-cache effects,
//! steady-state GC, write amplification and wear.
//!
//! Run:  cargo run --release --features sim --bin demo

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::workload::{self, WlCfg, WlResult};
use ssd_dma_fw_embassy::{sim, Op, Ssd};

fn report(ssd: &Ssd, name: &str, r: &WlResult, write_lat: bool) {
    let st = ssd.fw.stats.borrow();
    println!(
        "  {:<38} {:8.1} MB/s {:9.0} IOPS   lat p50={:7.1} us  p99={:8.1} us  max={:8.1} us",
        name,
        r.mbps,
        r.iops,
        st.latency_pct_ns(write_lat, 50) as f64 / 1e3,
        st.latency_pct_ns(write_lat, 99) as f64 / 1e3,
        st.lat_max[write_lat as usize] as f64 / 1e3
    );
}

/// Let the drive go idle: drain the write cache and background GC.
async fn settle(ssd: &Ssd) {
    ssd.flush().await;
    ssd.quiesce().await;
}

fn main() {
    let ssd = Ssd::new();
    println!(
        "Emulated SSD: {} ch x {} dies, {} blocks/die, {} pages/block, {} B pages",
        NUM_CHANNELS, DIES_PER_CHANNEL, BLOCKS_PER_DIE, PAGES_PER_BLOCK, PAGE_SIZE
    );
    println!(
        "  raw {} MiB, user {} MiB ({}% OP), tR={} us tPROG={} us tBERS={} us, host link {} MB/s\n",
        (TOTAL_PAGES * PAGE_SIZE) >> 20,
        (LOGICAL_BLOCKS * PAGE_SIZE) >> 20,
        OP_PERCENT,
        T_READ_NS / 1000,
        T_PROG_NS / 1000,
        T_ERASE_NS / 1000,
        HOST_LINK_MBPS
    );

    sim::run(ssd.drive(async {
        let span = LOGICAL_BLOCKS as u64;
        let x = MAX_XFER_BLOCKS as u32;

        println!("Fresh drive");
        ssd.fw.stats.borrow_mut().reset();
        let seqw = WlCfg { op: Op::Write, random: false, nblocks: x, qd: 4, total: (WRITE_BUF_SLOTS / 16) as u64, span, seed: 1 };
        let r = workload::run(&ssd, &seqw).await;
        report(&ssd, "seq write 64K  QD4 (fits write cache)", &r, true);
        settle(&ssd).await;

        ssd.fw.stats.borrow_mut().reset();
        let seqw2 = WlCfg { total: span / 16, ..seqw };
        let r = workload::run(&ssd, &seqw2).await;
        report(&ssd, "seq write 64K  QD4 (sustained)", &r, true);
        settle(&ssd).await;

        ssd.fw.stats.borrow_mut().reset();
        let seqr = WlCfg { op: Op::Read, random: false, nblocks: x, qd: 8, total: span / 16 * 2, span, seed: 1 };
        let r = workload::run(&ssd, &seqr).await;
        report(&ssd, "seq read  64K  QD8", &r, false);

        ssd.fw.stats.borrow_mut().reset();
        let rr1 = WlCfg { op: Op::Read, random: true, nblocks: 1, qd: 1, total: 3000, span, seed: 7 };
        let r = workload::run(&ssd, &rr1).await;
        report(&ssd, "rand read  4K   QD1", &r, false);

        ssd.fw.stats.borrow_mut().reset();
        let rr8 = WlCfg { qd: 8, total: 20000, ..rr1 };
        let r = workload::run(&ssd, &rr8).await;
        report(&ssd, "rand read  4K   QD8", &r, false);

        println!("\nSteady state (drive 100% full, random 4K overwrites -> garbage collection active)");
        ssd.fw.stats.borrow_mut().reset();
        ssd.ftl.borrow_mut().stats_reset();
        ssd.ftl.borrow_mut().nand_stats_reset();
        let rw8 = WlCfg { op: Op::Write, random: true, nblocks: 1, qd: 8, total: 60000, span, seed: 9 };
        let r = workload::run(&ssd, &rw8).await;
        report(&ssd, "rand write 4K   QD8", &r, true);
        {
            let ftl = ssd.ftl.borrow();
            let f = &ftl.stats();
            println!(
                "    write amplification = {:.2}   GC runs={} (foreground stalls={})   pages moved by GC={}",
                ftl.nand_stats().page_progs as f64 / f.host_writes as f64,
                f.gc_runs,
                f.fg_gc_stalls,
                f.gc_pages_moved
            );
        }

        ssd.fw.stats.borrow_mut().reset();
        let mix = WlCfg { op: Op::Read, random: true, nblocks: 1, qd: 8, total: 20000, span, seed: 11 };
        let r = workload::run(&ssd, &mix).await;
        report(&ssd, "rand read  4K   QD8 (after GC load)", &r, false);
        settle(&ssd).await;

        let ftl = ssd.ftl.borrow();
        let (mn, mx, avg) = ftl.erase_spread();
        let n = &ftl.nand_stats();
        println!(
            "\nNAND: senses={} programs={} erases={}  ECC-corrected pages={}  retries={}  bad blocks={}",
            n.page_senses, n.page_progs, n.block_erases, n.ecc_corrected_pages, n.read_retries, n.bad_blocks
        );
        println!("Wear: erase count min={} avg={} max={}   free blocks={}", mn, avg, mx, ftl.free_blocks());
        let d = ssd.dma.stats.borrow();
        println!("DMA : transfers={} bytes={} MiB errors={}", d.xfers, d.bytes >> 20, d.errors);
    }));
}
