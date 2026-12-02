//! What the emulator costs, for measuring the timing model (docs/TIMING_REMOVAL.md).
//!
//! Run:  cargo run --release --features sim,tcp --bin timing-bench            (or `just bench-timing`)
//!
//! 1. Simulated workloads on the virtual clock: the speed the model reports (virtual IOPS), what the run really took (wall IOPS),
//!    and the simulator's work per command (timer registrations, clock jumps, root polls; `sim::stats()`).
//! 2. NVMe/TCP over loopback at queue depth 1: a blocking socket client against the target on `sim::run_realtime` (as
//!    `nvmf-server` runs it), on the RAM disk `nvmf-server` uses and on the NAND model.  Real latency p50 / p99 and IOPS.
//!
//! Prints a Markdown table per part.

use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Instant;

use embassy_futures::select::select;
use embassy_time::Timer;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::fabrics::*;
use ssd_dma_fw_embassy::net::TcpBridge;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::nvmetcp::*;
use ssd_dma_fw_embassy::workload::{self, WlCfg};
use ssd_dma_fw_embassy::{sim, Op, Ssd};

fn simulated() {
    println!("## Simulated workloads (virtual clock)\n");
    println!("| workload | cmds | virtual IOPS | wall ms | wall IOPS | alarms/cmd | jumps/cmd | polls/cmd |");
    println!("|---|---:|---:|---:|---:|---:|---:|---:|");
    let span = (LOGICAL_BLOCKS as u64 / 2).max(1024);
    let cases: [(&str, Op, bool, u32, u32, u64); 6] = [
        ("4K random write QD1", Op::Write, true, 1, 1, 20_000),
        ("4K random write QD8", Op::Write, true, 1, 8, 20_000),
        ("4K random read QD1", Op::Read, true, 1, 1, 20_000),
        ("4K random read QD8", Op::Read, true, 1, 8, 20_000),
        ("64K sequential write QD4", Op::Write, false, MAX_XFER_BLOCKS as u32, 4, 4_000),
        ("64K sequential read QD4", Op::Read, false, MAX_XFER_BLOCKS as u32, 4, 4_000),
    ];
    for (name, op, random, nblocks, qd, total) in cases {
        let ssd = Ssd::new();
        let cfg = WlCfg { op, random, nblocks, qd, total, span, seed: 7 };
        let (r, st) = sim::run(ssd.drive(async {
            if op == Op::Read {
                // something to read: fill the span once
                let nb = MAX_XFER_BLOCKS as u64;
                let fill = WlCfg { op: Op::Write, random: false, nblocks: nb as u32, qd: 4, total: span / nb, span, seed: 1 };
                assert_eq!(workload::run(&ssd, &fill).await.errors, 0, "fill");
            }
            sim::reset_stats();
            let r = workload::run(&ssd, &cfg).await;
            assert_eq!(r.errors, 0, "{name}: failed commands");
            (r, sim::stats())
        }));
        let per = |v: u64| v as f64 / r.cmds.max(1) as f64;
        println!(
            "| {name} | {} | {:.0} | {:.1} | {:.0} | {:.2} | {:.2} | {:.2} |",
            r.cmds,
            r.iops,
            r.wall_ns as f64 / 1e6,
            r.wall_iops,
            per(st.alarms),
            per(st.jumps),
            per(st.polls)
        );
    }
    println!();
}

const HOST: &str = "nqn.2024-01.org.example:timing-bench";

fn read_pdu(s: &mut TcpStream) -> Vec<u8> {
    let mut h = [0u8; 8];
    s.read_exact(&mut h).unwrap();
    let plen = u32::from_le_bytes([h[4], h[5], h[6], h[7]]) as usize;
    let mut v = h.to_vec();
    v.resize(plen, 0);
    s.read_exact(&mut v[8..]).unwrap();
    v
}

fn exec(s: &mut TcpStream, sqe: &[u8; 64], data: &[u8]) -> u16 {
    s.write_all(&capsule(sqe, data, false, false)).unwrap();
    loop {
        for p in parse_pdus(&read_pdu(s), false, false).unwrap() {
            if let Pdu::Resp { status, .. } = p {
                return status;
            }
        }
    }
}

fn connect_queue(addr: std::net::SocketAddr, qid: u16) -> TcpStream {
    let mut s = TcpStream::connect(addr).unwrap();
    s.set_nodelay(true).unwrap();
    s.set_read_timeout(Some(std::time::Duration::from_secs(10))).unwrap();
    s.write_all(&ic_req(false, false, 3)).unwrap();
    let _ = read_pdu(&mut s);
    let d = connect_data([9; 16], if qid == 0 { 0xFFFF } else { 0 }, SUBNQN, HOST);
    assert_eq!(exec(&mut s, &sqe_connect(0, qid, if qid == 0 { 7 } else { 15 }, 0), &d), 0, "connect qid {qid}");
    s
}

/// QD1 4 KiB writes then reads over loopback; (write p50, p99, IOPS), (read p50, p99, IOPS) in microseconds / per second.
fn tcp_qd1(ssd: Ssd, n: usize) -> [(f64, f64, f64); 2] {
    let bridge = TcpBridge::bind(&ssd, "127.0.0.1:0").unwrap();
    let addr = bridge.local_addr().unwrap();
    let done = Arc::new(AtomicBool::new(false));
    let d2 = done.clone();
    let client = std::thread::spawn(move || {
        let _adm = connect_queue(addr, 0);
        let mut io = connect_queue(addr, 1);
        let data = vec![0x5Au8; PAGE_SIZE];
        let mut out = [(0.0, 0.0, 0.0); 2];
        for (k, write) in [true, false].into_iter().enumerate() {
            let mut lat = Vec::with_capacity(n);
            let t0 = Instant::now();
            for i in 0..n {
                let t = Instant::now();
                let lba = (i % 4096) as u64;
                let st = if write {
                    exec(&mut io, &sqe_nvm(0x01, 2, NSID, lba, 0, PAGE_SIZE as u32, true), &data)
                } else {
                    exec(&mut io, &sqe_nvm(0x02, 3, NSID, lba, 0, PAGE_SIZE as u32, false), &[])
                };
                assert_eq!(st, 0);
                lat.push(t.elapsed().as_nanos() as f64 / 1000.0);
            }
            let secs = t0.elapsed().as_secs_f64();
            lat.sort_by(|a, b| a.partial_cmp(b).unwrap());
            out[k] = (lat[n / 2], lat[n * 99 / 100], n as f64 / secs);
        }
        d2.store(true, Ordering::SeqCst);
        out
    });
    sim::run_realtime(ssd.drive(async {
        let wait = async {
            while !done.load(Ordering::SeqCst) {
                Timer::after_micros(500).await;
            }
        };
        select(bridge.run(), wait).await;
    }));
    client.join().unwrap()
}

fn network() {
    println!("## NVMe/TCP over loopback, QD1 4 KiB, real time\n");
    println!("| media | op | p50 us | p99 us | IOPS |");
    println!("|---|---|---:|---:|---:|");
    for (name, ssd) in [("RAM disk (nvmf-server)", Ssd::new_ram()), ("NAND model", Ssd::new())] {
        let r = tcp_qd1(ssd, 2_000);
        for (op, (p50, p99, iops)) in ["write", "read"].iter().zip(r) {
            println!("| {name} | {op} | {p50:.0} | {p99:.0} | {iops:.0} |");
        }
    }
    println!();
}

fn main() {
    let only = std::env::args().nth(1);
    if only.as_deref() != Some("net") {
        simulated();
    }
    if only.as_deref() != Some("sim") {
        network();
    }
}
