//! A fio-like stress run over NVMe/TCP, with data verification (src/bin/common/stress.rs; `just stress`).
//!
//! Run:  cargo run --release --features sim,tcp --bin nvmf-stress -- [options]
//!
//! Without `--addr` it starts the target in this process (the RAM disk `nvmf-server` serves, or `--nand` for the NAND model with
//! its FTL and garbage collection) on loopback; with `--addr HOST:PORT` it drives a target that is already running.
//!
//! Options (defaults in brackets):
//!   --queues N [4]  --qd N [16]  --max-blocks N [16]  --seconds S [10]  --ops N (per queue) [no limit]  --seed N [1]
//!   --mix R,W,Z,T   percentages of reads, writes, Write Zeroes and Trims; the rest are Flushes [45,40,5,8]
//!   --nand          the in-process target on the NAND model instead of the RAM disk
//!   --addr A        an external target
//!
//! Prints a Markdown table; exits 1 on the first failure (data mismatch, error status, protocol error, timeout).

#[path = "common/stress.rs"]
mod stress;

use std::net::SocketAddr;
use std::time::Duration;

use nvme_rs::Ssd;
use stress::StressCfg;

fn usage(msg: &str) -> ! {
    eprintln!("nvmf-stress: {msg}\nsee the comment at the top of src/bin/nvmf_stress.rs for the options");
    std::process::exit(2);
}

fn main() {
    let mut cfg = StressCfg::default();
    let (mut addr, mut nand) = (None::<SocketAddr>, false);
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || args.next().unwrap_or_else(|| usage(&format!("{a} needs a value")));
        let num = |v: String| v.parse::<u64>().unwrap_or_else(|_| usage(&format!("{a}: not a number: {v}")));
        match a.as_str() {
            "--queues" => cfg.queues = num(val()) as usize,
            "--qd" => cfg.qd = num(val()) as usize,
            "--max-blocks" => cfg.max_blocks = num(val()) as u32,
            "--seconds" => cfg.duration = Duration::from_secs(num(val())),
            "--ops" => cfg.ops = num(val()),
            "--seed" => cfg.seed = num(val()),
            "--mix" => {
                let v: Vec<u32> = val().split(',').map(|x| x.trim().parse().unwrap_or_else(|_| usage("--mix: R,W,Z,T"))).collect();
                let [r, w, z, t] = v[..] else { usage("--mix: four percentages R,W,Z,T") };
                if r + w + z + t > 100 {
                    usage("--mix adds up to more than 100");
                }
                (cfg.read_pct, cfg.write_pct, cfg.zeroes_pct, cfg.trim_pct) = (r, w, z, t);
            }
            "--nand" => nand = true,
            "--addr" => addr = Some(val().parse().unwrap_or_else(|_| usage("--addr: HOST:PORT"))),
            "-h" | "--help" => usage("options"),
            _ => usage(&format!("unknown option {a}")),
        }
    }
    if !(1..=31).contains(&cfg.qd) || !(1..=16).contains(&cfg.queues) || !(1..=16).contains(&cfg.max_blocks) {
        usage("--qd is 1..=31 (queue size 32), --queues 1..=16, --max-blocks 1..=16 (MDTS)");
    }
    println!("## nvmf-stress: {} queues x QD {}, 1..={} blocks, mix R/W/Z/T {}/{}/{}/{}, seed {}\n", cfg.queues, cfg.qd, cfg.max_blocks, cfg.read_pct, cfg.write_pct, cfg.zeroes_pct, cfg.trim_pct, cfg.seed);
    let result = match addr {
        Some(a) => stress::run(a, &cfg),
        None => stress::in_process(if nand { Ssd::new() } else { Ssd::new_ram() }, &cfg),
    };
    match result {
        Ok(mut rep) => print!("{}", rep.table()),
        Err(e) => {
            eprintln!("FAILED: {e}");
            std::process::exit(1);
        }
    }
}
