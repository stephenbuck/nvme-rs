//! A fio-like NVMe/TCP stress client: several I/O queues, each with up to `qd` commands in flight, a random mix of reads, writes
//! (1 ..= `max_blocks` blocks, through R2T past the in-capsule limit), Write Zeroes, Trim (Dataset Management, deallocate) and
//! Flush, with every block it reads checked against what was last written there.
//!
//! **Verification.**  Each queue owns a disjoint slice of namespace 1 and never has two commands on the same block at once, so what a
//! block should hold is known: a pattern made from its LBA and a generation number (the first 16 bytes carry both, so a misdirected or
//! stale write shows which block or write it came from), zeros after Write Zeroes, or anything after a Trim and before the first write
//! (a deallocated block reads as zeros or as its old data).  Any mismatch, error status, unexpected PDU or timeout ends the run.
//!
//! Used by `nvmf-stress` (src/bin/nvmf_stress.rs) and `tests/nvmf_stress_tests.rs`.

#![allow(dead_code)] // each user takes part of it

use std::collections::VecDeque;
use std::io::Write;
use std::net::{SocketAddr, TcpStream};
use std::time::{Duration, Instant};

use embassy_futures::select::select;
use embassy_time::Timer;
use nvme_rs::crypto::rng::SimRng;
use nvme_rs::fabrics::*;
use nvme_rs::net::TcpBridge;
use nvme_rs::nvmetcp::*;
use nvme_rs::util::bytes::{get_u64, put_u32, put_u64};
use nvme_rs::{sim, Ssd};

/// Block size (the drive's LBA size).
pub const BLOCK: usize = 4096;
const HOST: &str = "nqn.2024-01.org.example:nvmf-stress";
/// Opcodes.
const OP_FLUSH: u8 = 0x00;
const OP_WRITE: u8 = 0x01;
const OP_READ: u8 = 0x02;
const OP_WRITE_ZEROES: u8 = 0x08;
const OP_DSM: u8 = 0x09;

/// What to run.
#[derive(Clone, Debug)]
pub struct StressCfg {
    /// I/O queues (one connection and one thread each).
    pub queues: usize,
    /// Commands in flight per queue (at most the queue size less one).
    pub qd: usize,
    /// Largest read / write in blocks (the drive's MDTS is 16).
    pub max_blocks: u32,
    /// Percentages of reads, writes, Write Zeroes and Trims; the rest are Flushes.
    pub read_pct: u32,
    pub write_pct: u32,
    pub zeroes_pct: u32,
    pub trim_pct: u32,
    /// Stop after this long, or after `ops` commands per queue, whichever comes first.
    pub duration: Duration,
    pub ops: u64,
    /// Random seed (each queue derives its own).
    pub seed: u64,
}

impl Default for StressCfg {
    fn default() -> Self {
        StressCfg { queues: 4, qd: 16, max_blocks: 16, read_pct: 45, write_pct: 40, zeroes_pct: 5, trim_pct: 8, duration: Duration::from_secs(10), ops: u64::MAX, seed: 1 }
    }
}

/// Per operation: count and latencies (microseconds).
#[derive(Clone, Debug, Default)]
pub struct OpStats {
    pub count: u64,
    pub blocks: u64,
    pub lat_us: Vec<f64>,
}

/// What a run did.
#[derive(Clone, Debug, Default)]
pub struct StressReport {
    /// read, write, write zeroes, trim, flush.
    pub ops: [OpStats; 5],
    /// Blocks whose contents were checked on a read.
    pub verified_blocks: u64,
    pub secs: f64,
    /// Namespace size in blocks, as Identify Namespace reported it.
    pub nsze: u64,
}

pub const OP_NAMES: [&str; 5] = ["read", "write", "write zeroes", "trim", "flush"];

impl StressReport {
    fn merge(&mut self, o: StressReport) {
        for (a, b) in self.ops.iter_mut().zip(o.ops) {
            a.count += b.count;
            a.blocks += b.blocks;
            a.lat_us.extend(b.lat_us);
        }
        self.verified_blocks += o.verified_blocks;
    }

    pub fn total_ops(&self) -> u64 {
        self.ops.iter().map(|o| o.count).sum()
    }

    /// A Markdown table: per operation count, MiB, p50 / p99 / max latency.
    pub fn table(&mut self) -> String {
        let mut s = String::from("| op | count | MiB | p50 us | p99 us | max us |\n|---|---:|---:|---:|---:|---:|\n");
        for (name, o) in OP_NAMES.iter().zip(self.ops.iter_mut()) {
            if o.count == 0 {
                continue;
            }
            o.lat_us.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let p = |q: usize| o.lat_us[(o.lat_us.len() - 1) * q / 100];
            let mib = (o.blocks as f64) * BLOCK as f64 / (1 << 20) as f64;
            s += &format!("| {name} | {} | {mib:.1} | {:.0} | {:.0} | {:.0} |\n", o.count, p(50), p(99), p(100));
        }
        s += &format!("\n{} commands in {:.1} s ({:.0} IOPS), {} blocks verified, namespace {} blocks\n", self.total_ops(), self.secs, self.total_ops() as f64 / self.secs, self.verified_blocks, self.nsze);
        s
    }
}

/// The expected contents of one block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Expect {
    /// Never written, or trimmed since: any contents.
    Any,
    Zeroes,
    /// The pattern of write generation `gen`.
    Gen(u64),
}

/// Block `lba` as written by write generation `gen`: LBA and generation first, then a random stream keyed by both.
pub fn pattern(lba: u64, gen: u64, out: &mut [u8]) {
    put_u64(out, 0, lba);
    put_u64(out, 8, gen);
    SimRng::keyed(gen, lba).fill(&mut out[16..]);
}

/// Check one block read at `lba`; `Err` describes the first difference.
fn check(lba: u64, want: Expect, got: &[u8]) -> Result<(), String> {
    let mut buf = [0u8; BLOCK];
    let exp: &[u8] = match want {
        Expect::Any => return Ok(()),
        Expect::Zeroes => &buf,
        Expect::Gen(g) => {
            pattern(lba, g, &mut buf);
            &buf
        }
    };
    if got == exp {
        return Ok(());
    }
    let at = got.iter().zip(exp).position(|(a, b)| a != b).unwrap_or(0);
    let tag = |b: &[u8]| (get_u64(b, 0), get_u64(b, 8));
    Err(format!("LBA {lba}: expected {want:?}, first difference at byte {at}; the block holds (lba, gen) = {:?}", tag(got)))
}

fn one_pdu(s: &mut TcpStream) -> Result<Pdu, String> {
    let b = read_pdu(s).map_err(|e| format!("reading a PDU: {e}"))?;
    let mut v = parse_pdus(&b, Digests::NONE).ok_or("a malformed PDU")?;
    if v.len() != 1 {
        return Err(format!("{} PDUs in one", v.len()));
    }
    Ok(v.remove(0))
}

/// Run one command to completion (no other command in flight on `s`): (status, dw0, data read).
fn exec1(s: &mut TcpStream, sqe: &[u8; 64], data: &[u8]) -> Result<(u16, u32, Vec<u8>), String> {
    s.write_all(&capsule(sqe, data, Digests::NONE)).map_err(|e| e.to_string())?;
    let mut got = Vec::new();
    loop {
        match one_pdu(s)? {
            Pdu::Resp { status, dw0, .. } => return Ok((status, dw0, got)),
            Pdu::C2hData { datao, data, .. } => {
                let end = datao as usize + data.len();
                got.resize(got.len().max(end), 0);
                got[datao as usize..end].copy_from_slice(&data);
            }
            p => return Err(format!("unexpected {p:?}")),
        }
    }
}

/// A connection with ICReq / ICResp done and the queue connected: (socket, MAXH2CDATA).
fn connect(addr: SocketAddr, qid: u16, qsize: u16) -> Result<(TcpStream, usize), String> {
    let mut s = TcpStream::connect(addr).map_err(|e| format!("connect {addr}: {e}"))?;
    s.set_nodelay(true).map_err(|e| e.to_string())?;
    s.set_read_timeout(Some(Duration::from_secs(10))).map_err(|e| e.to_string())?;
    s.write_all(&ic_req(Digests::NONE, 0)).map_err(|e| e.to_string())?;
    let maxh2c = match one_pdu(&mut s)? {
        Pdu::IcResp { maxh2cdata, .. } => maxh2cdata as usize,
        p => return Err(format!("expected ICResp, got {p:?}")),
    };
    let d = connect_data([7; 16], if qid == 0 { 0xFFFF } else { 0 }, SUBNQN, HOST);
    let (st, _, _) = exec1(&mut s, &sqe_connect(0, qid, qsize - 1, 0), &d)?;
    if st != 0 {
        return Err(format!("Connect of queue {qid}: status {st:#x}"));
    }
    Ok((s, maxh2c.max(BLOCK)))
}

/// One command in flight.
struct Inflight {
    kind: usize,
    slba: u64,
    nlb: u32,
    /// Write data (for R2T) or the bytes read so far.
    data: Vec<u8>,
    /// Write generation, for the expected contents after the write.
    gen: u64,
    start: Instant,
}

/// One queue's run over blocks `lo .. hi`.
fn run_queue(addr: SocketAddr, qid: u16, lo: u64, hi: u64, cfg: &StressCfg, deadline: Instant) -> Result<StressReport, String> {
    let qd = cfg.qd.max(1);
    let (mut s, maxh2c) = connect(addr, qid, (qd + 1) as u16)?;
    let mut rng = SimRng::keyed(cfg.seed, u64::from(qid));
    let span = hi - lo;
    let mut expect = vec![Expect::Any; span as usize];
    let mut busy = vec![false; span as usize];
    let mut slots: Vec<Option<Inflight>> = (0..qd).map(|_| None).collect();
    let mut free: VecDeque<u16> = (0..qd as u16).collect();
    let mut rep = StressReport::default();
    let mut gen = u64::from(qid) << 40;
    let mut issued = 0u64;
    let mut inflight = 0usize;
    loop {
        // fill the queue
        while issued < cfg.ops && Instant::now() < deadline {
            let Some(&cid) = free.front() else { break };
            let pick = rng.below(100) as u32;
            let kind = if pick < cfg.read_pct {
                0
            } else if pick < cfg.read_pct + cfg.write_pct {
                1
            } else if pick < cfg.read_pct + cfg.write_pct + cfg.zeroes_pct {
                2
            } else if pick < cfg.read_pct + cfg.write_pct + cfg.zeroes_pct + cfg.trim_pct {
                3
            } else {
                4
            };
            let (mut slba, mut nlb) = (0u64, 0u32);
            if kind != 4 {
                nlb = 1 + rng.below(u64::from(cfg.max_blocks.min(span as u32).max(1))) as u32;
                slba = lo + rng.below(span - u64::from(nlb) + 1);
                let r = (slba - lo) as usize..(slba - lo) as usize + nlb as usize;
                if busy[r.clone()].iter().any(|&b| b) {
                    break; // overlaps a command in flight: wait for a completion first
                }
                busy[r].iter_mut().for_each(|b| *b = true);
            }
            free.pop_front();
            let len = nlb as usize * BLOCK;
            let nlb0 = nlb.saturating_sub(1) as u16;
            let mut data = Vec::new();
            let (sqe, capsule_data): ([u8; 64], Vec<u8>) = match kind {
                0 => (sqe_nvm(OP_READ, cid, 1, slba, nlb0, len as u32, false), Vec::new()),
                1 => {
                    gen += 1;
                    data.resize(len, 0);
                    for (i, b) in data.chunks_mut(BLOCK).enumerate() {
                        pattern(slba + i as u64, gen, b);
                    }
                    let in_cap = len <= MAX_INCAPSULE;
                    (sqe_nvm(OP_WRITE, cid, 1, slba, nlb0, len as u32, in_cap), if in_cap { data.clone() } else { Vec::new() })
                }
                2 => (sqe_nvm(OP_WRITE_ZEROES, cid, 1, slba, nlb0, 0, false), Vec::new()),
                3 => {
                    // one range: context attributes 0, NLB, SLBA; CDW10 NR = 0, CDW11 AD (deallocate)
                    let mut r = vec![0u8; 16];
                    put_u32(&mut r, 4, nlb);
                    put_u64(&mut r, 8, slba);
                    let mut q = sqe_nvm(OP_DSM, cid, 1, 0, 0, 16, true);
                    put_u32(&mut q, 40, 0); // CDW10: NR = 0 (one range)
                    put_u32(&mut q, 44, 4); // CDW11: AD
                    (q, r)
                }
                _ => (sqe_nvm(OP_FLUSH, cid, 1, 0, 0, 0, false), Vec::new()),
            };
            s.write_all(&capsule(&sqe, &capsule_data, Digests::NONE)).map_err(|e| format!("queue {qid}: sending: {e}"))?;
            slots[cid as usize] = Some(Inflight { kind, slba, nlb, data, gen, start: Instant::now() });
            issued += 1;
            inflight += 1;
        }
        if inflight == 0 {
            break;
        }
        // one PDU from the controller
        match one_pdu(&mut s).map_err(|e| format!("queue {qid}: {e} ({inflight} in flight)"))? {
            Pdu::R2t { cccid, ttag, r2to, r2tl } => {
                let c = slots.get(cccid as usize).and_then(Option::as_ref).filter(|c| c.kind == 1).ok_or(format!("queue {qid}: R2T for cid {cccid}, not a write in flight"))?;
                let (o, l) = (r2to as usize, r2tl as usize);
                if o + l > c.data.len() {
                    return Err(format!("queue {qid}: R2T {o}+{l} past the {} bytes of cid {cccid}", c.data.len()));
                }
                let mut off = 0;
                while off < l {
                    let n = (l - off).min(maxh2c);
                    let pdu = h2c_data(cccid, ttag, (o + off) as u32, &c.data[o + off..o + off + n], off + n == l, Digests::NONE);
                    s.write_all(&pdu).map_err(|e| format!("queue {qid}: sending H2CData: {e}"))?;
                    off += n;
                }
            }
            Pdu::C2hData { cccid, datao, data, .. } => {
                let c = slots.get_mut(cccid as usize).and_then(Option::as_mut).filter(|c| c.kind == 0).ok_or(format!("queue {qid}: C2HData for cid {cccid}, not a read in flight"))?;
                let end = datao as usize + data.len();
                if end > c.nlb as usize * BLOCK {
                    return Err(format!("queue {qid}: C2HData {datao}+{} past the read of cid {cccid}", data.len()));
                }
                c.data.resize(c.data.len().max(end), 0);
                c.data[datao as usize..end].copy_from_slice(&data);
            }
            Pdu::Resp { cid, status, .. } => {
                let c = slots.get_mut(cid as usize).and_then(Option::take).ok_or(format!("queue {qid}: a response for cid {cid}, which is not in flight"))?;
                let what = OP_NAMES[c.kind];
                if status != 0 {
                    return Err(format!("queue {qid}: {what} of {} blocks at LBA {}: status {status:#06x}", c.nlb, c.slba));
                }
                let r = (c.slba - lo) as usize..(c.slba - lo) as usize + c.nlb as usize;
                match c.kind {
                    0 => {
                        if c.data.len() != c.nlb as usize * BLOCK {
                            return Err(format!("queue {qid}: read of {} blocks at LBA {} returned {} bytes", c.nlb, c.slba, c.data.len()));
                        }
                        for (i, b) in c.data.chunks(BLOCK).enumerate() {
                            let want = expect[r.start + i];
                            check(c.slba + i as u64, want, b).map_err(|e| format!("queue {qid}: {e}"))?;
                            rep.verified_blocks += u64::from(want != Expect::Any);
                        }
                    }
                    1 => expect[r.clone()].iter_mut().for_each(|e| *e = Expect::Gen(c.gen)),
                    2 => expect[r.clone()].iter_mut().for_each(|e| *e = Expect::Zeroes),
                    3 => expect[r.clone()].iter_mut().for_each(|e| *e = Expect::Any),
                    _ => {}
                }
                if c.kind != 4 {
                    busy[r].iter_mut().for_each(|b| *b = false);
                }
                let o = &mut rep.ops[c.kind];
                o.count += 1;
                o.blocks += u64::from(c.nlb) * u64::from(c.kind <= 1);
                o.lat_us.push(c.start.elapsed().as_nanos() as f64 / 1000.0);
                free.push_back(cid);
                inflight -= 1;
            }
            Pdu::Term { fes, fei } => return Err(format!("queue {qid}: the controller terminated the connection (FES {fes:#x}, FEI {fei:#x})")),
            Pdu::IcResp { .. } => return Err(format!("queue {qid}: an ICResp mid-stream")),
        }
    }
    Ok(rep)
}

/// Namespace 1's size in blocks (Identify Namespace NSZE), over an admin connection kept open for the run.
fn admin(addr: SocketAddr) -> Result<(TcpStream, u64), String> {
    let (mut s, _) = connect(addr, 0, 8)?;
    let (st, _, d) = exec1(&mut s, &sqe_admin(0x06, 1, 1, 0, 0, 4096, false), &[])?;
    if st != 0 || d.len() < 8 {
        return Err(format!("Identify Namespace: status {st:#x}, {} bytes", d.len()));
    }
    Ok((s, get_u64(&d, 0)))
}

/// Run `cfg` against the NVMe/TCP target at `addr`.  `Err` = the first failure (data mismatch, error status, protocol, timeout).
pub fn run(addr: SocketAddr, cfg: &StressCfg) -> Result<StressReport, String> {
    let (_admin, nsze) = admin(addr)?;
    let q = cfg.queues.max(1) as u64;
    if nsze < q * u64::from(cfg.max_blocks) {
        return Err(format!("namespace of {nsze} blocks is too small for {q} queues of {}-block commands", cfg.max_blocks));
    }
    let per = nsze / q;
    let t0 = Instant::now();
    let deadline = t0 + cfg.duration;
    let threads: Vec<_> = (0..q)
        .map(|i| {
            let cfg = cfg.clone();
            std::thread::spawn(move || run_queue(addr, i as u16 + 1, i * per, (i + 1) * per, &cfg, deadline))
        })
        .collect();
    let mut rep = StressReport { nsze, ..Default::default() };
    let mut first_err = None;
    for t in threads {
        match t.join().map_err(|_| "a queue thread panicked".to_string()).and_then(|r| r) {
            Ok(r) => rep.merge(r),
            Err(e) => {
                first_err.get_or_insert(e);
            }
        }
    }
    rep.secs = t0.elapsed().as_secs_f64();
    match first_err {
        Some(e) => Err(e),
        None => Ok(rep),
    }
}

/// Run `cfg` against `ssd` served on loopback from this thread (the paced clock, as `nvmf-server` runs it); the client runs on others.
pub fn in_process(ssd: Ssd, cfg: &StressCfg) -> Result<StressReport, String> {
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;
    let bridge = TcpBridge::bind(&ssd, "127.0.0.1:0").map_err(|e| e.to_string())?;
    let addr = bridge.local_addr().map_err(|e| e.to_string())?;
    let done = Arc::new(AtomicBool::new(false));
    let (d2, cfg) = (done.clone(), cfg.clone());
    let client = std::thread::spawn(move || {
        let r = run(addr, &cfg);
        d2.store(true, Ordering::SeqCst);
        r
    });
    sim::run_realtime(ssd.drive(async {
        let wait = async {
            while !done.load(Ordering::SeqCst) {
                Timer::after_millis(1).await;
            }
        };
        select(bridge.run(), wait).await;
    }));
    client.join().map_err(|_| "the client panicked".to_string())?
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_check_catches_a_flipped_byte_a_stale_write_and_a_misdirected_one() {
        let mut b = [0u8; BLOCK];
        pattern(7, 3, &mut b);
        assert!(check(7, Expect::Gen(3), &b).is_ok());
        assert!(check(7, Expect::Any, &[1u8; BLOCK]).is_ok());
        assert!(check(7, Expect::Gen(4), &b).is_err(), "an older generation");
        assert!(check(8, Expect::Gen(3), &b).is_err(), "another block's data");
        assert!(check(7, Expect::Zeroes, &b).is_err());
        b[4000] ^= 1;
        assert!(check(7, Expect::Gen(3), &b).is_err(), "one flipped bit");
    }
}
