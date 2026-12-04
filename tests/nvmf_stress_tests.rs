//! A short fio-like stress run over NVMe/TCP loopback with data verification (src/bin/common/stress.rs; the long one is
//! `just stress`).  Several queues with commands in flight, writes past the in-capsule limit (R2T, H2CData as large as MAXH2CDATA),
//! Write Zeroes, Trim and Flush; every block read is checked against what was last written.
//!
//! Run:  cargo test --release --features sim,tcp --test nvmf_stress_tests
#![cfg(all(feature = "sim", feature = "tcp"))]

#[path = "../src/bin/common/stress.rs"]
mod stress;

use std::time::Duration;

use nvme_rs::Ssd;
use stress::StressCfg;

fn short(seed: u64) -> StressCfg {
    StressCfg { queues: 4, qd: 16, ops: 1500, duration: Duration::from_secs(30), seed, ..Default::default() }
}

#[test]
fn ram_disk_survives_a_verified_mixed_load() {
    let rep = stress::in_process(Ssd::new_ram(), &short(11)).unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(rep.total_ops(), 4 * 1500);
    assert!(rep.verified_blocks > 1000, "the reads checked data: {}", rep.verified_blocks);
    assert!(rep.ops[1].count > 0 && rep.ops[0].count > 0);
}

#[test]
fn nand_model_survives_a_write_heavy_verified_load() {
    let cfg = StressCfg { write_pct: 70, read_pct: 20, zeroes_pct: 5, trim_pct: 5, queues: 8, qd: 31, ..short(5) };
    let rep = stress::in_process(Ssd::new(), &cfg).unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(rep.total_ops(), 8 * 1500);
    assert!(rep.verified_blocks > 0);
}
