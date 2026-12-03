//! The vfio-user transport end to end, in one process: the firmware and the bridge on the main thread (paced to wall time), and a
//! thread playing QEMU's vfio-user client with the rust-vmm crate's `Client`: guest memory in a memfd mapped with DMA_MAP, MSI-X
//! eventfds, config space, then a minimal NVMe driver (enable, Identify, an I/O queue pair, write and read back, reset).
//!
//! Run:  cargo test --release --features sim,vfio-user --test vfio_user_tests

use std::os::fd::RawFd;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use nvme_rs::config::PAGE_SIZE;
use nvme_rs::pciem::PciemBridge;
use nvme_rs::regs::*;
use nvme_rs::time::sleep_ns;
use nvme_rs::vfio_user::{VfioUserServer, VfioUserStats};
use nvme_rs::{sim, Ssd};
use vfio_bindings::bindings::vfio::{VFIO_IRQ_SET_ACTION_TRIGGER, VFIO_IRQ_SET_DATA_EVENTFD, VFIO_PCI_CONFIG_REGION_INDEX, VFIO_PCI_MSIX_IRQ_INDEX};
use vfio_user::Client;

const GBASE: u64 = 0x4000_0000; // where the guest memory is on the "bus"
const GSIZE: usize = 1 << 20;
const ASQ: u64 = 0x1000;
const ACQ: u64 = 0x2000;
const IOSQ: u64 = 0x3000;
const IOCQ: u64 = 0x4000;
const IDBUF: u64 = 0x10000;
const WBUF: u64 = 0x20000;
const RBUF: u64 = 0x30000;
const QSZ: u32 = 16;

/// Guest memory: a memfd, mapped here too.
struct Guest {
    fd: RawFd,
    p: *mut u8,
}

impl Guest {
    fn new() -> Self {
        // SAFETY: plain libc calls on a new anonymous file
        unsafe {
            let fd = libc::memfd_create(c"guest".as_ptr(), 0);
            assert!(fd >= 0);
            assert_eq!(libc::ftruncate(fd, GSIZE as libc::off_t), 0);
            let p = libc::mmap(core::ptr::null_mut(), GSIZE, libc::PROT_READ | libc::PROT_WRITE, libc::MAP_SHARED, fd, 0);
            assert_ne!(p, libc::MAP_FAILED);
            Guest { fd, p: p as *mut u8 }
        }
    }
    fn write(&self, off: u64, b: &[u8]) {
        assert!(off as usize + b.len() <= GSIZE);
        // SAFETY: inside the mapping
        unsafe { core::ptr::copy_nonoverlapping(b.as_ptr(), self.p.add(off as usize), b.len()) }
    }
    fn read(&self, off: u64, n: usize) -> Vec<u8> {
        let mut v = vec![0u8; n];
        // SAFETY: inside the mapping; the device writes it from another thread, volatile word reads below are what polls it
        unsafe { core::ptr::copy_nonoverlapping(self.p.add(off as usize), v.as_mut_ptr(), n) }
        v
    }
    fn u32_at(&self, off: u64) -> u32 {
        // SAFETY: aligned, inside the mapping
        unsafe { core::ptr::read_volatile(self.p.add(off as usize) as *const u32) }
    }
}

/// The client side: a tiny NVMe driver over vfio-user.
struct Drv {
    c: Client,
    g: Guest,
    irq: [RawFd; 2],
    sq_tail: [u32; 2],
    cq_head: [u32; 2],
    cid: u16,
}

fn eventfd() -> RawFd {
    // SAFETY: plain libc call
    let fd = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK) };
    assert!(fd >= 0);
    fd
}

impl Drv {
    fn r32(&mut self, off: u32) -> u32 {
        let mut b = [0u8; 4];
        self.c.region_read(0, off as u64, &mut b).unwrap();
        u32::from_le_bytes(b)
    }
    fn w32(&mut self, off: u32, v: u32) {
        self.c.region_write(0, off as u64, &v.to_le_bytes()).unwrap();
    }
    fn cfg(&mut self, off: u64, n: usize) -> Vec<u8> {
        let mut b = vec![0u8; n];
        self.c.region_read(VFIO_PCI_CONFIG_REGION_INDEX, off, &mut b).unwrap();
        b
    }
    fn wait_csts(&mut self, rdy: bool) {
        let t = Instant::now();
        while (self.r32(REG_CSTS) & CSTS_RDY != 0) != rdy {
            assert!(t.elapsed() < Duration::from_secs(10), "CSTS.RDY never became {rdy}");
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    /// Count the interrupts of vector `v` so far (reads and clears the eventfd).
    fn irqs(&self, v: usize) -> u64 {
        let mut n = [0u8; 8];
        // SAFETY: reading 8 bytes from our own eventfd
        let r = unsafe { libc::read(self.irq[v], n.as_mut_ptr() as *mut libc::c_void, 8) };
        if r == 8 { u64::from_ne_bytes(n) } else { 0 }
    }
    /// Submit to queue `q` (0 admin, 1 I/O) and wait for its completion: (status without phase, interrupts seen meanwhile).
    fn cmd(&mut self, q: usize, opc: u8, nsid: u32, prp1: u64, cdw: [u32; 6]) -> (u16, u64) {
        self.cid += 1;
        let (sq, cq) = if q == 0 { (ASQ, ACQ) } else { (IOSQ, IOCQ) };
        let mut e = [0u8; 64];
        e[0..4].copy_from_slice(&(opc as u32 | (self.cid as u32) << 16).to_le_bytes());
        e[4..8].copy_from_slice(&nsid.to_le_bytes());
        e[24..32].copy_from_slice(&(GBASE + prp1).to_le_bytes());
        for (i, d) in cdw.iter().enumerate() {
            e[40 + 4 * i..44 + 4 * i].copy_from_slice(&d.to_le_bytes());
        }
        self.g.write(sq + 64 * self.sq_tail[q] as u64, &e);
        self.sq_tail[q] = (self.sq_tail[q] + 1) % QSZ;
        let tail = self.sq_tail[q];
        self.w32(REG_DOORBELL + 8 * q as u32, tail);
        // the completion: its phase bit flips to 1 on the first pass
        let at = cq + 16 * self.cq_head[q] as u64;
        let t = Instant::now();
        let mut irqs = 0;
        loop {
            irqs += self.irqs(q);
            let dw3 = self.g.u32_at(at + 12);
            if dw3 >> 16 & 1 == 1 {
                assert_eq!(dw3 as u16, self.cid, "completion of the command just sent");
                self.cq_head[q] = (self.cq_head[q] + 1) % QSZ;
                let head = self.cq_head[q];
                self.w32(REG_DOORBELL + 8 * q as u32 + 4, head);
                std::thread::sleep(Duration::from_millis(5));
                irqs += self.irqs(q);
                return ((dw3 >> 17) as u16, irqs);
            }
            assert!(t.elapsed() < Duration::from_secs(10), "no completion for opcode {opc:#x}");
            std::thread::sleep(Duration::from_micros(200));
        }
    }
}

/// Sets the flag when dropped, so the firmware side stops even if the client thread panics.
struct Done(Arc<AtomicBool>);
impl Drop for Done {
    fn drop(&mut self) {
        self.0.store(true, Ordering::SeqCst);
    }
}

fn socket() -> PathBuf {
    std::env::temp_dir().join(format!("nvme-rs-vfio-user-{}.sock", std::process::id()))
}

#[test]
fn a_vfio_user_client_drives_the_controller() {
    let path = socket();
    let (server, dev) = VfioUserServer::start(&path).unwrap();
    let stats = dev.stats_handle();
    let done = Arc::new(AtomicBool::new(false));

    let d2 = done.clone();
    let p2 = path.clone();
    let client = std::thread::spawn(move || -> VfioUserStats {
        let _done = Done(d2);
        let g = Guest::new();
        let mut c = Client::new(&p2).expect("connect");
        c.dma_map(0, GBASE, GSIZE as u64, g.fd).unwrap();
        // a mapping that runs past the end of the guest file is refused (touching it would raise SIGBUS in the server)
        assert!(c.dma_map(0, GBASE + 0x1000_0000, 2 * GSIZE as u64, g.fd).is_err(), "a mapping past the end of the file is refused");
        let irq = [eventfd(), eventfd()];
        c.set_irqs(VFIO_PCI_MSIX_IRQ_INDEX, VFIO_IRQ_SET_DATA_EVENTFD | VFIO_IRQ_SET_ACTION_TRIGGER, 0, 2, &irq).unwrap();
        let mut d = Drv { c, g, irq, sq_tail: [0; 2], cq_head: [0; 2], cid: 0 };

        // config space: an NVMe function (class 010802h), read in one go (split into dwords by the server)
        let h = d.cfg(0, 64);
        let vid = u16::from_le_bytes([h[0], h[1]]);
        assert_eq!(&h[9..12], &[0x02, 0x08, 0x01], "class code");
        assert_eq!(h[0x34], 0x40, "capability list");
        let msix = d.cfg(0x50, 4);
        assert_eq!(msix[0], 0x11, "MSI-X capability where QEMU will look for it");
        d.c.region_write(VFIO_PCI_CONFIG_REGION_INDEX, 4, &6u16.to_le_bytes()).unwrap(); // memory space + bus master

        // enable: the bridge presents the controller disabled
        d.wait_csts(false);
        d.w32(REG_AQA, (QSZ - 1) << 16 | (QSZ - 1));
        for (r, a) in [(REG_ASQ, ASQ), (REG_ACQ, ACQ)] {
            d.w32(r, (GBASE + a) as u32);
            d.w32(r + 4, ((GBASE + a) >> 32) as u32);
        }
        d.w32(REG_CC, 1 | 6 << 16 | 4 << 20);
        d.wait_csts(true);

        // Identify Controller lands in guest memory, with an interrupt on vector 0
        let (st, irqs) = d.cmd(0, 0x06, 0, IDBUF, [1, 0, 0, 0, 0, 0]);
        assert_eq!(st, 0, "Identify status");
        assert!(irqs >= 1, "the admin completion raised vector 0");
        let id = d.g.read(IDBUF, 4096);
        assert_eq!(u16::from_le_bytes([id[0], id[1]]), vid, "VID in Identify = VID in config space");
        assert!(id[24..64].iter().any(|&b| b != b' ' && b != 0), "a model number");

        // an I/O queue pair on vector 1, then a write and a read back
        assert_eq!(d.cmd(0, 0x05, 0, IOCQ, [1 | (QSZ - 1) << 16, 1 | 2 | 1 << 16, 0, 0, 0, 0]).0, 0, "Create I/O CQ");
        assert_eq!(d.cmd(0, 0x01, 0, IOSQ, [1 | (QSZ - 1) << 16, 1 | 1 << 16, 0, 0, 0, 0]).0, 0, "Create I/O SQ");
        let pat: Vec<u8> = (0..PAGE_SIZE).map(|i| (i * 7 + 3) as u8).collect();
        d.g.write(WBUF, &pat);
        let (st, irqs) = d.cmd(1, 0x01, 1, WBUF, [7, 0, 0, 0, 0, 0]);
        assert_eq!(st, 0, "Write status");
        assert!(irqs >= 1, "the I/O completion raised vector 1");
        assert_eq!(d.cmd(1, 0x02, 1, RBUF, [7, 0, 0, 0, 0, 0]).0, 0, "Read status");
        assert_eq!(d.g.read(RBUF, PAGE_SIZE), pat, "read back what was written");

        // a device reset (function level): the controller is disabled again
        d.c.reset().unwrap();
        d.wait_csts(false);
        let s = stats.get();
        drop(d);
        s
    });

    let ssd = Ssd::new();
    let bridge = PciemBridge::new(&ssd, dev);
    sim::run_realtime(ssd.drive(async {
        let stop = async {
            while !done.load(Ordering::SeqCst) {
                sleep_ns(1_000_000).await;
            }
        };
        embassy_futures::select::select(bridge.run(), stop).await;
    }));
    let s = client.join().expect("the client side failed");
    assert_eq!(s.dma_maps, 1);
    assert_eq!(s.unmapped, 0);
    assert!(s.irqs_raised >= 4, "{s:?}");
    assert_eq!(s.read_timeouts, 0, "{s:?}");
    assert!(bridge.stats().commands >= 5, "{:?}", bridge.stats());
    drop(server);
    let _ = std::fs::remove_file(path);
}
