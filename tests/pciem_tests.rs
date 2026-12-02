//! PCIem transport bridge, against the in-process `SimPciem` (a test plays the host's NVMe driver).
//!
//! Run:  cargo test --release --features sim,pciem --test pciem_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::pciem::*;
use ssd_dma_fw_embassy::fabrics::SUBNQN;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::time::sleep_ns;
use ssd_dma_fw_embassy::Ssd;

const HBASE: u64 = 0x1_0000_0000;
const ASQ: u64 = HBASE + 0x1000;
const ACQ: u64 = HBASE + 0x2000;
const IOSQ: u64 = HBASE + 0x3000;
const IOCQ: u64 = HBASE + 0x4000;
const BUF: u64 = HBASE + 0x10000;
const LIST: u64 = HBASE + 0x8000;

mod common;
use common::run;

fn pat(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)).collect()
}

/// A tiny host-side NVMe driver on top of SimPciem.
struct Host<'a, 'b> {
    dev: SimPciem,
    b_ssd: &'a Ssd,
    b: &'b PciemBridge<'a, SimPciem>,
    tail: [u16; 2],
    cq_head: [u16; 2],
    cq_phase: [bool; 2],
    qsz: [u16; 2],
    cid: u16,
}

struct Cqe {
    #[allow(dead_code)] // decoded for completeness; no test checks it
    dw0: u32,
    cid: u16,
    status: u16,
}

impl<'a, 'b> Host<'a, 'b> {
    fn new(dev: SimPciem, b: &'b PciemBridge<'a, SimPciem>, asz: u16) -> Self {
        Host { dev, b_ssd: b.ssd(), b, tail: [0; 2], cq_head: [0; 2], cq_phase: [true; 2], qsz: [asz, 16], cid: 1 }
    }

    async fn settle(&self) {
        for _ in 0..40 {
            self.b.step();
            sleep_ns(20_000).await;
        }
    }

    async fn enable(&self) {
        self.b.attach().await;
        self.dev.mmio_write(REG_AQA as u64, 4, ((self.qsz[0] as u64 - 1) << 16) | (self.qsz[0] as u64 - 1));
        self.dev.mmio_write(REG_ASQ as u64, 8, ASQ);
        self.dev.mmio_write(REG_ACQ as u64, 8, ACQ);
        self.dev.mmio_write(REG_CC as u64, 4, 1 | (6 << 16) | (4 << 20));
        // like a driver: poll CSTS.RDY
        for _ in 0..500 {
            self.settle().await;
            if self.b_ssd.reg_read32(REG_CSTS) & CSTS_RDY != 0 {
                break;
            }
        }
    }

    async fn csts(&self) -> u64 {
        let s = self.dev.mmio_read(REG_CSTS as u64, 4);
        self.settle().await;
        self.dev.take_response(s).unwrap()
    }

    /// Submit on queue `q` (0 admin, 1 I/O); returns the cid.
    fn submit(&mut self, q: usize, mut sqe: [u8; 64]) -> u16 {
        let cid = self.cid;
        self.cid += 1;
        sqe[2..4].copy_from_slice(&cid.to_le_bytes());
        let base = if q == 0 { ASQ } else { IOSQ };
        self.dev.mem_write(base + self.tail[q] as u64 * 64, &sqe);
        self.tail[q] = (self.tail[q] + 1) % self.qsz[q];
        self.dev.mmio_write(REG_DOORBELL as u64 + 8 * q as u64, 4, self.tail[q] as u64);
        cid
    }

    fn reap(&mut self, q: usize) -> Option<Cqe> {
        let base = if q == 0 { ACQ } else { IOCQ };
        let e = self.dev.mem_read(base + self.cq_head[q] as u64 * 16, 16);
        let st = u16::from_le_bytes([e[14], e[15]]);
        if (st & 1 != 0) != self.cq_phase[q] {
            return None;
        }
        self.cq_head[q] += 1;
        if self.cq_head[q] == self.qsz[q] {
            self.cq_head[q] = 0;
            self.cq_phase[q] = !self.cq_phase[q];
        }
        self.dev.mmio_write(REG_DOORBELL as u64 + 8 * q as u64 + 4, 4, self.cq_head[q] as u64);
        Some(Cqe { dw0: u32::from_le_bytes(e[0..4].try_into().unwrap()), cid: u16::from_le_bytes([e[12], e[13]]), status: st >> 1 })
    }

    async fn cmd(&mut self, q: usize, sqe: [u8; 64]) -> Cqe {
        let cid = self.submit(q, sqe);
        for _ in 0..50 {
            self.settle().await;
            if let Some(c) = self.reap(q) {
                assert_eq!(c.cid, cid);
                return c;
            }
        }
        panic!("command {cid} on queue {q} never completed: {:?}", self.b.stats());
    }

    async fn queues(&mut self) {
        let c = self.cmd(0, sqe(0x05, 0, [0, 0], [IOCQ, 0], [1 | (15 << 16), 0x3 | (1 << 16), 0, 0, 0, 0])).await;
        assert_eq!(c.status, 0);
        let c = self.cmd(0, sqe(0x01, 0, [0, 0], [IOSQ, 0], [1 | (15 << 16), 0x1 | (1 << 16), 0, 0, 0, 0])).await;
        assert_eq!(c.status, 0);
    }
}

/// Build an SQE: opcode, nsid, (unused), (prp1, prp2), cdw10..15.
fn sqe(op: u8, nsid: u32, _x: [u64; 2], prp: [u64; 2], cdw: [u32; 6]) -> [u8; 64] {
    let mut s = [0u8; 64];
    s[0] = op;
    s[4..8].copy_from_slice(&nsid.to_le_bytes());
    s[24..32].copy_from_slice(&prp[0].to_le_bytes());
    s[32..40].copy_from_slice(&prp[1].to_le_bytes());
    for (i, c) in cdw.iter().enumerate() {
        s[40 + i * 4..44 + i * 4].copy_from_slice(&c.to_le_bytes());
    }
    s
}

fn rw(op: u8, slba: u64, nlb: u32, prp: [u64; 2]) -> [u8; 64] {
    sqe(op, 1, [0, 0], prp, [slba as u32, (slba >> 32) as u32, nlb - 1, 0, 0, 0])
}

fn setup() -> (Ssd, SimPciem) {
    (Ssd::new(), SimPciem::new(HBASE, 4 << 20))
}

#[test]
fn config_and_registers_are_visible() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let h = Host::new(dev.clone(), &b, 8);
        b.attach().await;
        let s = dev.cfg_read(0, 4);
        let c = dev.mmio_read(REG_CAP as u64, 8);
        let v = dev.mmio_read(REG_VS as u64, 4);
        h.settle().await;
        let id = dev.take_response(s).unwrap();
        assert_eq!(id as u32, ssd.pcie_cfg_read(0));
        assert_eq!(dev.take_response(c).unwrap(), ssd.reg_read64(REG_CAP));
        assert_eq!(dev.take_response(v).unwrap() as u32, ssd.reg_read32(REG_VS));
        // sub-dword config read
        let s = dev.cfg_read(2, 2);
        h.settle().await;
        assert_eq!(dev.take_response(s).unwrap(), (ssd.pcie_cfg_read(0) >> 16) as u64);
    });
    let st = b.stats();
    assert!(st.cfg_accesses >= 2 && st.mmio_reads >= 2);
}

#[test]
fn enable_and_identify() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        assert_eq!(h.csts().await & 1, 1, "ready");
        let c = h.cmd(0, sqe(0x06, 0, [0, 0], [BUF, 0], [1, 0, 0, 0, 0, 0])).await;
        assert_eq!(c.status, 0);
        let id = dev.mem_read(BUF, 4096);
        assert_eq!(&id[768..768 + SUBNQN.len()], SUBNQN.as_bytes());
        assert_eq!(dev.take_irqs(), vec![0]);
    });
    assert_eq!(b.stats().completions, 1);
}

#[test]
fn io_queues_read_write_prp1_prp2_and_list() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        h.queues().await;
        dev.take_irqs();
        for (nlb, seed) in [(1usize, 1u8), (2, 2), (5, 3), (MAX_XFER_BLOCKS, 4)] {
            let data = pat(nlb * PAGE_SIZE, seed);
            dev.mem_write(BUF, &data);
            let prp = match nlb {
                1 => [BUF, 0],
                2 => [BUF, BUF + 4096],
                _ => {
                    let l: Vec<u8> = (1..nlb as u64).flat_map(|i| (BUF + i * 4096).to_le_bytes()).collect();
                    dev.mem_write(LIST, &l);
                    [BUF, LIST]
                }
            };
            let slba = 10 * nlb as u64;
            let c = h.cmd(1, rw(0x01, slba, nlb as u32, prp)).await;
            assert_eq!(c.status, 0, "write {nlb}");
            dev.mem_write(BUF, &vec![0u8; nlb * PAGE_SIZE]);
            let c = h.cmd(1, rw(0x02, slba, nlb as u32, prp)).await;
            assert_eq!(c.status, 0, "read {nlb}");
            assert_eq!(dev.mem_read(BUF, nlb * PAGE_SIZE), data, "data {nlb}");
        }
        assert!(dev.take_irqs().iter().all(|&v| v == 1));
    });
}

#[test]
fn sgl_data_block_and_segment() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        h.queues().await;
        let data = pat(3 * PAGE_SIZE, 9);
        // three scattered pages
        let pages = [BUF, BUF + 0x5000, BUF + 0x2000];
        for (i, p) in pages.iter().enumerate() {
            dev.mem_write(*p, &data[i * 4096..(i + 1) * 4096]);
        }
        // segment of three data blocks
        let mut seg = Vec::new();
        for p in pages {
            seg.extend_from_slice(&p.to_le_bytes());
            seg.extend_from_slice(&4096u32.to_le_bytes());
            seg.extend_from_slice(&[0, 0, 0, 0x00]);
        }
        dev.mem_write(LIST, &seg);
        let mut w = rw(0x01, 100, 3, [0, 0]);
        w[1] = 0x40; // PSDT = SGL
        w[24..32].copy_from_slice(&LIST.to_le_bytes());
        w[32..36].copy_from_slice(&48u32.to_le_bytes());
        w[39] = 0x20; // last segment
        assert_eq!(h.cmd(1, w).await.status, 0);
        // read back as one data block
        let rd = HBASE + 0x20000;
        let mut r = rw(0x02, 100, 3, [0, 0]);
        r[1] = 0x40;
        r[24..32].copy_from_slice(&rd.to_le_bytes());
        r[32..36].copy_from_slice(&(3u32 * 4096).to_le_bytes());
        r[39] = 0x00;
        assert_eq!(h.cmd(1, r).await.status, 0);
        assert_eq!(dev.mem_read(rd, 3 * 4096), data);
    });
}

#[test]
fn completion_queue_wraps_and_phase_flips() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 4);
        h.enable().await;
        for i in 0..11 {
            let c = h.cmd(0, sqe(0x0A, 0, [0, 0], [0, 0], [4, 0, 0, 0, 0, 0])).await; // Get Features, temperature threshold
            assert_eq!(c.status, 0, "cmd {i}");
        }
    });
    assert_eq!(b.stats().completions, 11);
}

#[test]
fn doorbell_buffer_config_is_refused_and_bad_prp_is_reported() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        let c = h.cmd(0, sqe(0x7C, 0, [0, 0], [BUF, BUF + 4096], [0; 6])).await;
        assert_eq!(c.status & 0xFF, 1, "invalid opcode");
        h.queues().await;
        // misaligned PRP2 on a two-page read
        let c = h.cmd(1, rw(0x02, 0, 2, [BUF, BUF + 4096 + 8])).await;
        assert_ne!(c.status, 0);
        assert!(b.stats().bad_commands >= 2);
    });
}

#[test]
fn host_memory_failure_is_counted_and_command_fails() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        h.queues().await;
        dev.mem_write(BUF, &pat(4096, 1));
        assert_eq!(h.cmd(1, rw(0x01, 0, 1, [BUF, 0])).await.status, 0);
        // data pointer outside host memory
        let c = h.cmd(1, rw(0x02, 0, 1, [HBASE + (64 << 20), 0])).await;
        assert_ne!(c.status, 0);
        assert!(b.stats().dma_errors >= 1);
    });
}

#[test]
fn disable_and_reenable_resets_queues() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        h.queues().await;
        dev.mmio_write(REG_CC as u64, 4, 0);
        for _ in 0..500 {
            h.settle().await;
            if ssd.reg_read32(REG_CSTS) & CSTS_RDY == 0 {
                break;
            }
        }
        assert_eq!(h.csts().await & 1, 0);
        // fresh driver instance: queues start from zero again
        let mut h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        assert_eq!(h.csts().await & 1, 1);
        assert_eq!(h.cmd(0, sqe(0x06, 0, [0, 0], [BUF, 0], [1, 0, 0, 0, 0, 0])).await.status, 0);
        h.queues().await; // creating again must work: the old ones are gone
    });
}

#[test]
fn flr_event_resets_the_function() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        dev.reset_event();
        h.settle().await;
        assert_eq!(h.csts().await & 1, 0);
    });
    assert_eq!(b.stats().resets, 1);
}

#[test]
fn many_commands_in_flight_complete_once_each() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 16);
        h.enable().await;
        let mut cids = vec![];
        for _ in 0..12 {
            cids.push(h.submit(0, sqe(0x06, 0, [0, 0], [BUF, 0], [1, 0, 0, 0, 0, 0])));
        }
        let mut got = vec![];
        for _ in 0..100 {
            h.settle().await;
            while let Some(c) = h.reap(0) {
                assert_eq!(c.status, 0);
                got.push(c.cid);
            }
            if got.len() == 12 {
                break;
            }
        }
        got.sort();
        assert_eq!(got, cids);
    });
}

#[test]
fn prp_list_chained_across_pages() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        h.queues().await;
        let nlb = 8usize;
        let data = pat(nlb * PAGE_SIZE, 5);
        let pages: Vec<u64> = (0..nlb as u64).map(|i| BUF + (i * 3 % 8) * 0x1000 + (i / 8) * 0x40000).collect();
        for (i, p) in pages.iter().enumerate() {
            dev.mem_write(*p, &data[i * 4096..(i + 1) * 4096]);
        }
        // list starts 6 entries before the end of its page: 5 data entries, then a pointer to the next list page
        let l1 = LIST + 0x1000 - 6 * 8;
        let l2 = LIST + 0x3000;
        let mut first = Vec::new();
        for p in &pages[1..6] {
            first.extend_from_slice(&p.to_le_bytes());
        }
        first.extend_from_slice(&l2.to_le_bytes());
        dev.mem_write(l1, &first);
        let mut second = Vec::new();
        for p in &pages[6..] {
            second.extend_from_slice(&p.to_le_bytes());
        }
        dev.mem_write(l2, &second);
        assert_eq!(h.cmd(1, rw(0x01, 7, nlb as u32, [pages[0], l1])).await.status, 0);
        for p in &pages {
            dev.mem_write(*p, &[0u8; 4096]);
        }
        assert_eq!(h.cmd(1, rw(0x02, 7, nlb as u32, [pages[0], l1])).await.status, 0);
        let got: Vec<u8> = pages.iter().flat_map(|p| dev.mem_read(*p, 4096)).collect();
        assert_eq!(got, data);
    });
}

#[test]
fn discontiguous_queues_are_refused() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let mut h = Host::new(dev.clone(), &b, 8);
        h.enable().await;
        // PC = 0 (bit 0 clear): the queue memory would be a PRP list
        let c = h.cmd(0, sqe(0x05, 0, [0, 0], [IOCQ, 0], [1 | (15 << 16), 0x2 | (1 << 16), 0, 0, 0, 0])).await;
        assert_ne!(c.status, 0);
        // SQ before its CQ exists
        let c = h.cmd(0, sqe(0x01, 0, [0, 0], [IOSQ, 0], [1 | (15 << 16), 0x1 | (1 << 16), 0, 0, 0, 0])).await;
        assert_ne!(c.status, 0);
    });
}

/// Every BAR the model decodes is created by PCIem and its accesses reach the model: BAR0 always, BAR2 with the CMB, BAR4 with the PMR.
#[test]
fn bars_match_the_model() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    let bars = bars();
    assert_eq!(bars[0].index, 0);
    assert_eq!(bars.len(), 1 + cfg!(feature = "cmb") as usize + cfg!(feature = "pmr") as usize);
    for w in bars.windows(2) {
        assert!(w[0].index < w[1].index && w[1].index >= w[0].index + 2, "64-bit BARs take two slots");
    }
    run(&ssd, async {
        let h = Host::new(dev.clone(), &b, 8);
        b.attach().await;
        for bar in &bars {
            // the model's config space has the BAR at the address the bridge programmed, as 64-bit memory, prefetchable as listed
            let off = 0x10 + 4 * bar.index as u64;
            let lo = ssd.pcie_cfg_read(off as u16);
            let hi = ssd.pcie_cfg_read(off as u16 + 4);
            assert_eq!((hi as u64) << 32 | (lo & !0xF) as u64, bar.default_addr, "BAR{}", bar.index);
            assert_eq!(lo & 0xF, 0x4 | if bar.prefetchable { 8 } else { 0 }, "BAR{} type bits", bar.index);
        }
        h.settle().await;
    });
}

#[cfg(feature = "cmb")]
#[test]
fn bar2_accesses_reach_the_controller_memory_buffer() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let h = Host::new(dev.clone(), &b, 8);
        b.attach().await;
        dev.mmio_write_bar(2, 0x40, 8, 0x1122_3344_5566_7788);
        let r = dev.mmio_read_bar(2, 0x40, 8);
        h.settle().await;
        assert_eq!(dev.take_response(r).unwrap(), 0x1122_3344_5566_7788);
        // the same bytes through the model's own access at the BAR2 address
        assert_eq!(ssd.pcie_mem_read(ssd.pcie_bar2() + 0x40, 8), Some(0x1122_3344_5566_7788));
    });
}

#[cfg(feature = "pmr")]
#[test]
fn bar4_accesses_reach_the_persistent_memory_region() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let h = Host::new(dev.clone(), &b, 8);
        b.attach().await;
        // enable the region the way a driver does: PMRCTL.EN, then wait for it to be ready
        dev.mmio_write(0xE04, 4, 1);
        h.settle().await;
        sleep_ns(2_000_000).await;
        dev.mmio_write_bar(4, 0x100, 8, 0xAABB_CCDD_0102_0304);
        let r = dev.mmio_read_bar(4, 0x100, 8);
        h.settle().await;
        assert_eq!(dev.take_response(r).unwrap(), 0xAABB_CCDD_0102_0304);
        assert_eq!(ssd.pmr_read(0x100, 8).unwrap(), 0xAABB_CCDD_0102_0304u64.to_le_bytes().to_vec());
    });
}

/// A BAR the model does not have reads all ones and a write to it is dropped.
#[test]
fn an_unknown_bar_reads_all_ones() {
    let (ssd, dev) = setup();
    let b = PciemBridge::new(&ssd, dev.clone());
    run(&ssd, async {
        let h = Host::new(dev.clone(), &b, 8);
        b.attach().await;
        dev.mmio_write_bar(5, 0, 4, 0x1234);
        let r = dev.mmio_read_bar(5, 0, 4);
        h.settle().await;
        assert_eq!(dev.take_response(r).unwrap(), 0xFFFF_FFFF);
    });
}
