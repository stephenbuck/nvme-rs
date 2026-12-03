//! Closed-loop I/O generator: `qd` concurrent loops, each keeping one command
//! in flight (the async equivalent of a fixed queue depth).

use alloc::vec::Vec;
use core::cell::Cell;

use embassy_futures::join::join_array;

use crate::config::*;
use crate::system::Ssd;
use crate::time::now_ns;
use crate::types::Op;

/// Maximum supported queue depth.
pub const MAX_QD: usize = QUEUE_DEPTH - 1;

#[derive(Clone, Copy, Debug)]
pub struct WlCfg {
    /// `Op::Read` or `Op::Write`.
    pub op: Op,
    /// Random (aligned to `nblocks`) vs sequential.
    pub random: bool,
    /// LBAs per command.
    pub nblocks: u32,
    /// Commands kept in flight (`<= MAX_QD`).
    pub qd: u32,
    /// Commands to run.
    pub total: u64,
    /// LBA range `[0, span)`.
    pub span: u64,
    pub seed: u64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct WlResult {
    pub cmds: u64,
    /// Commands that did not complete successfully.
    pub errors: u64,
    pub bytes: u64,
    pub elapsed_ns: u64,
    /// MB/s (1 MB = 1e6 bytes).
    pub mbps: f64,
    pub iops: f64,
    /// Real (wall-clock) time the run took on the host: what the emulator itself costs (0 without `std`).
    pub wall_ns: u64,
    /// Commands per real second (0 without `std`).
    pub wall_iops: f64,
}

fn rnd64(s: &Cell<u64>) -> u64 {
    let mut x = s.get();
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    s.set(x);
    x.wrapping_mul(2685821657736338717)
}

struct Shared {
    rng: Cell<u64>,
    next_seq: Cell<u64>,
    issued: Cell<u64>,
    completed: Cell<u64>,
    errors: Cell<u64>,
}

async fn slot_loop(ssd: &Ssd, cfg: &WlCfg, bufs: &[u64], sh: &Shared, slot: usize) {
    if slot >= cfg.qd as usize {
        return; // unused slot
    }
    let nb = u64::from(cfg.nblocks);
    while sh.issued.get() < cfg.total {
        sh.issued.set(sh.issued.get() + 1);
        let lba = if cfg.random {
            (rnd64(&sh.rng) % (cfg.span / nb)) * nb
        } else {
            let l = sh.next_seq.get();
            let mut n = l + nb;
            if n + nb > cfg.span {
                n = 0;
            }
            sh.next_seq.set(n);
            l
        };
        if ssd.execute(cfg.op, lba, cfg.nblocks, bufs[slot]).await.status != crate::types::Status::Success {
            sh.errors.set(sh.errors.get() + 1);
        }
        sh.completed.set(sh.completed.get() + 1);
    }
}

/// Run the workload to completion (call inside `Ssd::drive`).
pub async fn run(ssd: &Ssd, cfg: &WlCfg) -> WlResult {
    assert!(cfg.qd as usize <= MAX_QD);
    let bufs: Vec<u64> =
        (0..cfg.qd).map(|_| ssd.host_alloc(cfg.nblocks as usize * PAGE_SIZE)).collect();
    let sh = Shared {
        rng: Cell::new(if cfg.seed != 0 { cfg.seed } else { 88172645463325252 }),
        next_seq: Cell::new(0),
        issued: Cell::new(0),
        completed: Cell::new(0),
        errors: Cell::new(0),
    };
    let t0 = now_ns();
    #[cfg(feature = "std")]
    let w0 = std::time::Instant::now();

    let loops: [_; MAX_QD] =
        core::array::from_fn(|slot| slot_loop(ssd, cfg, &bufs, &sh, slot));
    join_array(loops).await;

    let completed = sh.completed.get();
    let mut r = WlResult {
        cmds: completed,
        errors: sh.errors.get(),
        bytes: completed * u64::from(cfg.nblocks) * PAGE_SIZE as u64,
        elapsed_ns: now_ns() - t0,
        mbps: 0.0,
        iops: 0.0,
        wall_ns: 0,
        wall_iops: 0.0,
    };
    #[cfg(feature = "std")]
    {
        r.wall_ns = w0.elapsed().as_nanos() as u64;
        if r.wall_ns > 0 {
            r.wall_iops = r.cmds as f64 * 1e9 / r.wall_ns as f64;
        }
    }
    if r.elapsed_ns > 0 {
        r.mbps = r.bytes as f64 * 1000.0 / r.elapsed_ns as f64;
        r.iops = r.cmds as f64 * 1e9 / r.elapsed_ns as f64;
    }
    r
}
