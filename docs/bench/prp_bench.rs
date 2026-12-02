//! Criterion benchmark template for `prp.rs`.
//!
//! Setup (not wired into `Cargo.toml`, so offline builds keep working):
//!
//! ```toml
//! [dev-dependencies]
//! criterion = "0.5"
//!
//! [[bench]]
//! name = "prp_bench"
//! harness = false
//! required-features = ["sim"]
//! ```
//!
//! Copy this file to `benches/prp_bench.rs`, then compare before and after a change with a saved baseline:
//!
//! ```text
//! git stash                      # or check out the old prp.rs
//! cargo bench --features sim --bench prp_bench -- --save-baseline before
//! git stash pop                  # the new prp.rs
//! cargo bench --features sim --bench prp_bench -- --baseline before
//! ```
//!
//! Time here is wall-clock CPU time of the code under test.  The firmware's own delays (`sleep_ns`, DMA) are *virtual* time in the simulator and cost
//! almost nothing, so what is measured is the decode / bookkeeping work: the list walk, the page-list building, the host-side helpers.
//! Each sample runs its loop inside one `drive`, and only the loop is timed (`iter_custom`).

use criterion::{black_box, criterion_group, criterion_main, BenchmarkId, Criterion, Throughput};
use ssd_dma_fw_embassy::config::PAGE_SIZE;
use ssd_dma_fw_embassy::{sim, Ssd};
use std::time::{Duration, Instant};

/// Transfer sizes in pages: one page (no list), two (PRP2 is data), a short list, and the largest commands.
const PAGES: [usize; 5] = [1, 2, 3, 8, 16];

fn timed<F, Fut>(ssd: &Ssd, iters: u64, mut one: F) -> Duration
where
    F: FnMut() -> Fut,
    Fut: std::future::Future,
{
    sim::run(ssd.drive(async {
        let t = Instant::now();
        for _ in 0..iters {
            black_box(one().await);
        }
        t.elapsed()
    }))
}

/// `prp_resolve`: PRP1/PRP2 -> `PageList`, fetching the list pages through the pool.
fn resolve(c: &mut Criterion) {
    let mut g = c.benchmark_group("prp_resolve");
    for &n in &PAGES {
        let ssd = Ssd::new();
        let b = ssd.host_prp_buf(n * PAGE_SIZE, 0);
        g.throughput(Throughput::Bytes((n * PAGE_SIZE) as u64));
        g.bench_with_input(BenchmarkId::new("pages", n), &n, |bch, &n| {
            bch.iter_custom(|iters| timed(&ssd, iters, || ssd.prp_resolve(b.prp1, b.prp2, n * PAGE_SIZE)));
        });
    }
    // an unaligned start and a list that starts mid-page, so it must chain
    let ssd = Ssd::new();
    let pages = ssd.host_alloc_pages(17);
    let b = ssd.prp_build_at(&pages, 512, 16 * PAGE_SIZE, 4096 - 64);
    g.bench_function("chained_unaligned", |bch| {
        bch.iter_custom(|iters| timed(&ssd, iters, || ssd.prp_resolve(b.prp1, b.prp2, 16 * PAGE_SIZE)));
    });
    g.finish();
}

/// `PageList` building blocks: `push` with merging, `range`, and the descriptor chains.
fn page_list(c: &mut Criterion) {
    use ssd_dma_fw_embassy::prp::PageList;
    let mut g = c.benchmark_group("page_list");
    g.bench_function("push_scattered_16", |bch| {
        bch.iter(|| {
            let mut p = PageList::new();
            for i in 0..16u64 {
                p.push(black_box(0x1000_0000 + i * 0x2000), PAGE_SIZE);
            }
            p
        });
    });
    g.bench_function("push_contiguous_16", |bch| {
        bch.iter(|| {
            let mut p = PageList::new();
            for i in 0..16u64 {
                p.push(black_box(0x1000_0000 + i * PAGE_SIZE as u64), PAGE_SIZE);
            }
            p
        });
    });
    let mut p = PageList::new();
    for i in 0..16u64 {
        p.push(0x1000_0000 + i * 0x2000, PAGE_SIZE);
    }
    g.bench_function("descs_in_16", |bch| bch.iter(|| p.descs_in(black_box(0), 16 * PAGE_SIZE, 0x8000_0000)));
    g.bench_function("range_middle", |bch| bch.iter(|| p.range(black_box(5 * PAGE_SIZE + 100), 6 * PAGE_SIZE).count()));
    g.finish();
}

/// Host-side helpers used by tests and tools: building PRPs and gathering / scattering data.
fn host_side(c: &mut Criterion) {
    let mut g = c.benchmark_group("host_side");
    let ssd = Ssd::new();
    let pages = ssd.host_alloc_pages(16);
    g.bench_function("prp_build_16", |bch| bch.iter(|| ssd.prp_build(black_box(&pages), 0, 16 * PAGE_SIZE)));
    let b = ssd.host_prp_buf(16 * PAGE_SIZE, 0);
    let data = vec![0xA5u8; 16 * PAGE_SIZE];
    g.throughput(Throughput::Bytes(data.len() as u64));
    g.bench_function("prp_write_data_64k", |bch| bch.iter(|| ssd.prp_write_data(black_box(&b), &data)));
    g.bench_function("prp_read_data_64k", |bch| bch.iter(|| black_box(ssd.prp_read_data(&b))));
    g.finish();
}

criterion_group!(benches, resolve, page_list, host_side);
criterion_main!(benches);
