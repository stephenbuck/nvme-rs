//! Criterion benchmark template for `admin.rs`.
//!
//! Setup is the same as for `prp_bench.rs` (see its header): add `criterion` as a dev-dependency, declare
//!
//! ```toml
//! [[bench]]
//! name = "admin_bench"
//! harness = false
//! required-features = ["sim"]
//! ```
//!
//! copy this file to `benches/admin_bench.rs` and compare a change with a saved baseline:
//!
//! ```text
//! cargo bench --features sim --bench admin_bench -- --save-baseline before
//! # ... apply the change ...
//! cargo bench --features sim --bench admin_bench -- --baseline before
//! ```
//!
//! The firmware's own delays are virtual time in the simulator, so what is measured is CPU work: command decode, the page writers, the completion
//! path.  Each sample runs its loop inside one `drive` and only the loop is timed (`iter_custom`).  For allocation counts rather than time, run the
//! heap surveys (`tests/alloc_survey_tests.rs`, `tests/identify_heap_tests.rs`, `tests/logpages_tests.rs`), which count allocations in these paths.

use criterion::{black_box, criterion_group, criterion_main, Criterion};
use ssd_dma_fw_embassy::config::PAGE_SIZE;
use ssd_dma_fw_embassy::nvme::FID_IRQ_COALESCING;
use ssd_dma_fw_embassy::{sim, Ssd, Status};
use std::time::{Duration, Instant};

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

/// Admin commands end to end: submit, dispatch, build the page, complete.
fn admin_commands(c: &mut Criterion) {
    let mut g = c.benchmark_group("admin_commands");
    let ssd = Ssd::new();
    g.bench_function("identify_controller", |b| b.iter_custom(|n| timed(&ssd, n, || ssd.identify_controller())));
    g.bench_function("identify_namespace", |b| b.iter_custom(|n| timed(&ssd, n, || ssd.identify_namespace(1))));
    g.bench_function("identify_ns_list", |b| b.iter_custom(|n| timed(&ssd, n, || ssd.identify_ns_list(0))));
    g.bench_function("smart_log", |b| b.iter_custom(|n| timed(&ssd, n, || ssd.smart_log(true))));
    g.bench_function("error_log", |b| b.iter_custom(|n| timed(&ssd, n, || ssd.error_log(true))));
    g.bench_function("supported_log_pages", |b| b.iter_custom(|n| timed(&ssd, n, || ssd.supported_log_pages())));
    g.bench_function("set_feature_temp_threshold", |b| b.iter_custom(|n| timed(&ssd, n, || ssd.set_feature(0x04, 330))));
    g.bench_function("create_delete_queue_pair", |b| {
        b.iter_custom(|n| {
            timed(&ssd, n, || async {
                ssd.create_io_queue_pair(2, 16).await.ok();
                ssd.delete_io_queue_pair(2).await.ok();
            })
        });
    });
    g.finish();
}

/// The I/O completion path with interrupt coalescing on (`flush_irq`): bursts of small writes, 4 completions per interrupt.
fn coalesced_completions(c: &mut Criterion) {
    let mut g = c.benchmark_group("irq_coalescing");
    for (name, value) in [("off", 0u32), ("thr4_time1", 3 | (1 << 8)), ("thr16_time2", 15 | (2 << 8))] {
        let ssd = Ssd::new();
        let hb = ssd.host_alloc(PAGE_SIZE);
        sim::run(ssd.drive(async {
            ssd.set_feature(FID_IRQ_COALESCING, value).await;
        }));
        g.bench_function(name, |b| {
            b.iter_custom(|n| {
                let mut lba = 0u64;
                timed(&ssd, n, || {
                    lba = (lba + 1) % 64;
                    let l = lba;
                    let ssd = &ssd;
                    async move { assert_eq!(ssd.write(l, 1, hb).await, Status::Success) }
                })
            });
        });
    }
    g.finish();
}

criterion_group!(benches, admin_commands, coalesced_completions);
criterion_main!(benches);
