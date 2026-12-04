//! PCIem host transport (feature `pciem`, needs `std`): the controller appears to a real host as a PCIe NVMe function.
//!
//! [PCIem](https://github.com/cakehonolulu/pciem) is a Linux kernel framework that exposes a userspace program as a PCIe
//! function; the host's stock `nvme` driver binds to it.  This module is the glue (see `docs/PCIEM.md`):
//!
//! * [`PciemDevice`]: what the glue needs from PCIem (events, MMIO / config answers, interrupts, DMA to host memory).
//!   Implementations: [`LinuxPciem`] (the `/dev/pciem` backend, **unverified**) and [`SimPciem`] (in-process, for tests).
//! * [`PciemBridge`]: answers config and BAR accesses (BAR0, BAR2 with the CMB, BAR4 with the PMR: [`bars`]) with `Ssd::pcie_cfg_*` / `pcie_mem_*`, and runs the **NVMe queue
//!   engine** the firmware model does not have by itself (the model takes commands as Rust values): on a doorbell it fetches
//!   64-byte SQEs from host memory, decodes PRP / SGL data pointers, moves the data through a *bounce buffer* in the model's
//!   own host memory (as the TCP transport does), runs the command with `Ssd::admin` / `fabric_io`, copies the data back,
//!   writes the 16-byte CQE (phase bit, SQ head) to the host's completion queue and raises the interrupt.
//!
//! **What the engine does**: admin queue from `AQA` / `ASQ` / `ACQ`, I/O queues from Create I/O SQ / CQ (host queue memory,
//! size and interrupt vector kept here; the model gets a queue pair of `min(size, QUEUE_DEPTH)` entries), PRP lists and SGL
//! (data block, segment, last segment), up to `PCIEM_MAX_INFLIGHT` commands at a time, Async Event Request parked until an
//! event, controller disable / re-enable, FLR.
//!
//! **What it does not do** (see `docs/PCIEM.md`): Doorbell Buffer Config (answered Invalid Opcode: the driver carries on),
//! keyed SGLs, data above 4 KiB on admin commands or above `BOUNCE_SIZE` on I/O commands, queues whose CQ id differs from the SQ id,
//! physically discontiguous queues (PC = 0), the model's MSI-X masking (interrupts are injected directly by vector), per-command
//! timing against wall clock.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::rc::Rc;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::convert::Infallible;
use core::future::Future;
use core::pin::Pin;

use crate::config::*;
use crate::fabrics::BOUNCE_SIZE;
use crate::nvme::*;
use crate::pcie::BAR0_DEFAULT;
use crate::regs::*;
use crate::system::Ssd;
use crate::time::sleep_ns;

/// Commands in flight at once (one bounce buffer each).
pub const PCIEM_MAX_INFLIGHT: usize = 8;
/// Idle polling period of the bridge (the event ring has no wake-up path into the executor here), and the busy one.
pub const PCIEM_IDLE_POLL_NS: u64 = 200_000;
pub const PCIEM_BUSY_POLL_NS: u64 = 10_000;

// ---- the PCIem side ------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventKind {
    MmioRead,
    MmioWrite,
    CfgRead,
    CfgWrite,
    MsiAck,
    Reset,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PciemEvent {
    pub seq: u64,
    pub kind: EventKind,
    pub bar: u32,
    pub offset: u64,
    pub size: u32,
    pub data: u64,
}

/// What the bridge needs from PCIem.  All calls are non-blocking from the executor's point of view.
pub trait PciemDevice {
    /// Next pending event, if any.
    fn poll_event(&mut self) -> Option<PciemEvent>;
    /// Answer a read event.
    fn respond(&mut self, seq: u64, data: u64, status: i32);
    /// Raise MSI / MSI-X vector `vector`.
    fn inject_irq(&mut self, vector: u32);
    /// Read host memory at bus address `iova` into `buf` / write `data` there.  `false` = the access failed.
    fn dma_read(&mut self, iova: u64, buf: &mut [u8]) -> bool;
    fn dma_write(&mut self, iova: u64, data: &[u8]) -> bool;
    /// A file descriptor that is readable while events are pending, for a bridge on the simulator's paced clock to wait on instead
    /// of polling (vfio-user: an eventfd).  `None`: the bridge polls.
    fn ready_fd(&self) -> Option<i32> {
        None
    }
}

// ---- the bridge ------------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Default)]
struct HostSq {
    base: u64,
    size: u16,
    head: u16,
    tail: u16,
    cqid: u16,
}

#[derive(Clone, Copy, Default)]
struct HostCq {
    base: u64,
    size: u16,
    tail: u16,
    phase: bool,
    iv: u16,
    ien: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PciemStats {
    pub mmio_reads: u64,
    pub mmio_writes: u64,
    pub cfg_accesses: u64,
    pub doorbells: u64,
    pub commands: u64,
    pub completions: u64,
    pub interrupts: u64,
    pub dma_errors: u64,
    pub bad_commands: u64,
    pub resets: u64,
}

struct Inner<'a, D: PciemDevice> {
    ssd: &'a Ssd,
    dev: RefCell<D>,
    sq: RefCell<[Option<HostSq>; MAX_IO_QUEUES + 1]>,
    cq: RefCell<[Option<HostCq>; MAX_IO_QUEUES + 1]>,
    bounce: RefCell<Vec<u64>>,
    all_bounce: Vec<u64>,
    inflight: Cell<usize>,
    /// Model-side placeholder memory of the queues the model itself believes it has.
    model_q: RefCell<[u64; MAX_IO_QUEUES + 1]>,
    enabled: Cell<bool>,
    stats: Cell<PciemStats>,
}

impl<D: PciemDevice> Inner<'_, D> {
    fn bump(&self, f: impl FnOnce(&mut PciemStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }

    fn host_read(&self, addr: u64, buf: &mut [u8]) -> bool {
        let ok = self.dev.borrow_mut().dma_read(addr, buf);
        if !ok {
            self.bump(|s| s.dma_errors += 1);
        }
        ok
    }

    fn host_write(&self, addr: u64, data: &[u8]) -> bool {
        let ok = self.dev.borrow_mut().dma_write(addr, data);
        if !ok {
            self.bump(|s| s.dma_errors += 1);
        }
        ok
    }

    fn rd64(&self, addr: u64) -> Option<u64> {
        let mut b = [0u8; 8];
        self.host_read(addr, &mut b).then(|| u64::from_le_bytes(b))
    }
}

type Task<'a> = Pin<Box<dyn Future<Output = ()> + 'a>>;

/// The glue.  Create with [`PciemBridge::new`], then run [`PciemBridge::run`] next to the firmware tasks on the same executor.
pub struct PciemBridge<'a, D: PciemDevice> {
    inner: Rc<Inner<'a, D>>,
    tasks: RefCell<Vec<Task<'a>>>,
}

impl<'a, D: PciemDevice> core::fmt::Debug for PciemBridge<'a, D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PciemBridge").finish_non_exhaustive()
    }
}

/// One BAR the model decodes (a 64-bit memory BAR, so it takes two config dwords).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BarInfo {
    /// BAR number as the host sees it (0, 2, 4: each 64-bit BAR uses the next one as its upper half).
    pub index: u32,
    pub size: u64,
    pub prefetchable: bool,
    /// Where the model puts it before the host assigns it (config space offset `0x10 + 4 * index`).
    pub default_addr: u64,
}

/// Every BAR the code uses, for the features that are built: BAR0 (registers, doorbells, MSI-X table and PBA), BAR2 (the Controller Memory Buffer, feature
/// `cmb`) and BAR4 (the Persistent Memory Region, feature `pmr`).  A new BAR in `src/hw` must be added here (the `bars_match_the_model` test compares this
/// list with the model's own config space), so that PCIem creates it and the bridge routes its accesses.
pub fn bars() -> Vec<BarInfo> {
    #[cfg_attr(not(any(feature = "cmb", feature = "pmr")), allow(unused_mut))]
    let mut v = vec![BarInfo { index: 0, size: crate::pcie::BAR0_SIZE, prefetchable: false, default_addr: BAR0_DEFAULT }];
    #[cfg(feature = "cmb")]
    v.push(BarInfo { index: 2, size: crate::config::CMB_SIZE as u64, prefetchable: true, default_addr: crate::cmb::BAR2_DEFAULT });
    #[cfg(feature = "pmr")]
    v.push(BarInfo { index: 4, size: crate::pmr::PMR_SIZE as u64, prefetchable: true, default_addr: crate::pmr::BAR4_DEFAULT });
    v
}

/// Assign every BAR its default address and turn memory space and bus mastering on.
fn program_bars(ssd: &Ssd) {
    for b in bars() {
        let off = 0x10 + 4 * b.index as u16;
        ssd.pcie_cfg_write(off, b.default_addr as u32);
        ssd.pcie_cfg_write(off + 4, (b.default_addr >> 32) as u32);
    }
    ssd.pcie_cfg_write(0x04, 0x6);
}

/// The address the model has the BAR at, or `None` for a BAR the model does not have.
fn bar_base(ssd: &Ssd, bar: u32) -> Option<u64> {
    match bar {
        0 => Some(ssd.pcie_bar0()),
        #[cfg(feature = "cmb")]
        2 => Some(ssd.pcie_bar2()),
        #[cfg(feature = "pmr")]
        4 => Some(ssd.pcie_bar4()),
        _ => None,
    }
}

use crate::util::bytes::{get_u16 as le16, get_u32 as le32, get_u64 as le64};

impl<'a, D: PciemDevice + 'a> PciemBridge<'a, D> {
    /// Prepare the model for an external host: BAR0 decoded at its default address, memory space and bus mastering on,
    /// queue addresses accepted whatever they are, bounce buffers allocated.
    pub fn new(ssd: &'a Ssd, dev: D) -> Self {
        ssd.mem.borrow_mut().ext_host = true;
        program_bars(ssd); // PCIem decodes the BARs itself; MMIO events carry offsets
        let bounce: Vec<u64> = (0..PCIEM_MAX_INFLIGHT).map(|_| ssd.host_alloc(BOUNCE_SIZE)).collect();
        PciemBridge {
            inner: Rc::new(Inner {
                ssd,
                dev: RefCell::new(dev),
                sq: RefCell::new([None; MAX_IO_QUEUES + 1]),
                cq: RefCell::new([None; MAX_IO_QUEUES + 1]),
                all_bounce: bounce.clone(),
                bounce: RefCell::new(bounce),
                inflight: Cell::new(0),
                model_q: RefCell::new([0; MAX_IO_QUEUES + 1]),
                enabled: Cell::new(false),
                stats: Cell::new(PciemStats::default()),
            }),
            tasks: RefCell::new(Vec::new()),
        }
    }

    pub fn stats(&self) -> PciemStats {
        self.inner.stats.get()
    }

    /// Run `f` on the device (for the owner of the bridge: setup, test inspection).
    pub fn with_device<R>(&self, f: impl FnOnce(&mut D) -> R) -> R {
        f(&mut self.inner.dev.borrow_mut())
    }

    /// Serve the host forever.  Poll period adapts: short while there is work, long when idle.
    pub async fn run(&self) -> Infallible {
        self.attach().await;
        let mut idle = 0u32;
        loop {
            let did = self.step();
            idle = if did { 0 } else { (idle + 1).min(1000) };
            // timer-driven: wake-ups of in-flight commands arrive through the poll below at the next period
            let _ = self.ssd().msix_take_messages(); // interrupts are injected directly: keep the model's log from growing
            let period = if idle < 50 { PCIEM_BUSY_POLL_NS } else { PCIEM_IDLE_POLL_NS };
            // on the simulator's paced clock a device with a ready fd ends the wait the moment the host rings (`sim::fd_ready`)
            #[cfg(all(feature = "sim", target_os = "linux"))]
            {
                let fd = self.inner.dev.borrow().ready_fd();
                if let Some(fd) = fd {
                    embassy_futures::select::select(sleep_ns(period), crate::sim::fd_ready(&[(fd, libc::POLLIN)])).await;
                    continue;
                }
            }
            sleep_ns(period).await;
        }
    }

    /// Present the controller to the host as freshly powered: the model starts enabled (it has a default queue pair for
    /// its own host API), but a real driver expects CC.EN = 0 and programs the admin queue itself.  Call once before the
    /// host can touch the BAR ([`run`](Self::run) does).
    pub async fn attach(&self) {
        if self.ssd().reg_read32(REG_CC) & CC_EN != 0 {
            let _ = self.ssd().ctrl_disable().await;
        }
        self.queues_reset();
    }

    /// The model this bridge serves.
    pub fn ssd(&self) -> &'a Ssd {
        self.inner.ssd
    }

    /// One pass: events, SQE fetch, progress of the commands in flight.  Returns whether anything happened.
    pub fn step(&self) -> bool {
        let mut did = false;
        loop {
            let ev = self.inner.dev.borrow_mut().poll_event();
            match ev {
                Some(e) => {
                    self.event(e);
                    did = true;
                }
                None => break,
            }
        }
        did |= self.fetch();
        // poll the commands in flight once (they register the wake-ups of the model themselves)
        let mut ts = core::mem::take(&mut *self.tasks.borrow_mut());
        let before = ts.len();
        let waker = noop_waker();
        let mut cx = core::task::Context::from_waker(&waker);
        ts.retain_mut(|t| t.as_mut().poll(&mut cx).is_pending());
        did |= ts.len() != before;
        let mut cur = self.tasks.borrow_mut();
        ts.append(&mut cur);
        *cur = ts;
        did
    }

    // ---- config and BAR accesses ----

    fn event(&self, e: PciemEvent) {
        let (ssd, inner) = (self.ssd(), &self.inner);
        match e.kind {
            EventKind::CfgRead => {
                inner.bump(|s| s.cfg_accesses += 1);
                let v = ssd.pcie_cfg_read((e.offset & !3) as u16) >> (8 * (e.offset & 3));
                inner.dev.borrow_mut().respond(e.seq, v as u64 & mask(e.size), 0);
            }
            EventKind::CfgWrite => {
                inner.bump(|s| s.cfg_accesses += 1);
                let off = (e.offset & !3) as u16;
                if e.size >= 4 {
                    ssd.pcie_cfg_write(off, e.data as u32);
                } else {
                    let sh = 8 * (e.offset & 3);
                    let m = (mask(e.size) as u32) << sh;
                    let old = ssd.pcie_cfg_read(off);
                    ssd.pcie_cfg_write(off, old & !m | ((e.data as u32) << sh) & m);
                }
            }
            EventKind::MmioRead => {
                inner.bump(|s| s.mmio_reads += 1);
                // an access to a BAR the model does not have reads all ones, like an unsupported request
                let v = bar_base(ssd, e.bar).and_then(|b| ssd.pcie_mem_read(b + e.offset, e.size as usize)).unwrap_or(mask(e.size));
                inner.dev.borrow_mut().respond(e.seq, v, 0);
            }
            EventKind::MmioWrite => {
                if let Some(b) = bar_base(ssd, e.bar) {
                    inner.bump(|s| s.mmio_writes += 1);
                    ssd.pcie_mem_write(b + e.offset, e.size as usize, e.data);
                    if e.bar == 0 {
                        self.after_write(e.offset, e.size, e.data); // doorbells and the like are BAR0 only
                    }
                }
            }
            EventKind::MsiAck => {}
            EventKind::Reset => {
                inner.bump(|s| s.resets += 1);
                ssd.pcie_flr();
                program_bars(ssd);
                self.queues_reset();
            }
        }
    }

    fn after_write(&self, off: u64, size: u32, val: u64) {
        let (ssd, inner) = (self.ssd(), &self.inner);
        if off == REG_CC as u64 && size >= 4 {
            let en = ssd.reg_read32(REG_CC) & CC_EN != 0;
            if en && !inner.enabled.get() {
                self.queues_enable();
            } else if !en && inner.enabled.get() {
                self.queues_reset();
            }
        } else if off >= REG_DOORBELL as u64 && off < REG_DOORBELL as u64 + 8 * (MAX_IO_QUEUES as u64 + 1) {
            inner.bump(|s| s.doorbells += 1);
            let i = ((off - REG_DOORBELL as u64) / 4) as usize;
            let (qid, is_cq) = (i / 2, i % 2 == 1);
            if !is_cq {
                if let Some(q) = inner.sq.borrow_mut()[qid].as_mut() {
                    q.tail = (val as u16) % q.size.max(1);
                }
            }
            // CQ head doorbells need no action: the host manages its own completion queue space
        }
    }

    fn queues_enable(&self) {
        let (ssd, inner) = (self.ssd(), &self.inner);
        let aqa = ssd.reg_read32(REG_AQA);
        let (asq, acq) = (ssd.reg_read64(REG_ASQ), ssd.reg_read64(REG_ACQ));
        inner.sq.borrow_mut()[0] = Some(HostSq { base: asq, size: (aqa & 0xFFF) as u16 + 1, head: 0, tail: 0, cqid: 0 });
        inner.cq.borrow_mut()[0] = Some(HostCq { base: acq, size: ((aqa >> 16) & 0xFFF) as u16 + 1, tail: 0, phase: true, iv: 0, ien: true });
        inner.enabled.set(true);
    }

    fn queues_reset(&self) {
        let inner = &self.inner;
        *inner.sq.borrow_mut() = [None; MAX_IO_QUEUES + 1];
        *inner.cq.borrow_mut() = [None; MAX_IO_QUEUES + 1];
        inner.enabled.set(false);
        // commands in flight belong to the old host state: drop them and give their bounce buffers back
        let n = self.tasks.borrow().len();
        self.tasks.borrow_mut().clear();
        let _ = n;
        let mut b = inner.bounce.borrow_mut();
        b.clear();
        // all buffers are free again (the in-flight ones were returned by dropping their owners)
        drop(b);
        self.refill_bounce();
        inner.inflight.set(0);
    }

    fn refill_bounce(&self) {
        *self.inner.bounce.borrow_mut() = self.inner.all_bounce.clone();
    }

    // ---- SQE fetch ----

    fn fetch(&self) -> bool {
        let inner = &self.inner;
        let mut did = false;
        'outer: loop {
            if inner.inflight.get() >= PCIEM_MAX_INFLIGHT || inner.bounce.borrow().is_empty() {
                break;
            }
            // lowest queue id first: admin before I/O
            let mut pick = None;
            for qid in 0..=MAX_IO_QUEUES {
                if let Some(q) = inner.sq.borrow()[qid] {
                    if q.head != q.tail {
                        pick = Some((qid, q));
                        break;
                    }
                }
            }
            let Some((qid, q)) = pick else { break 'outer };
            let mut sqe = [0u8; 64];
            if !inner.host_read(q.base + q.head as u64 * 64, &mut sqe) {
                // the host's memory is unreachable: leave the entry, try again next pass
                break;
            }
            let head = (q.head + 1) % q.size;
            if let Some(s) = inner.sq.borrow_mut()[qid].as_mut() {
                s.head = head;
            }
            let bounce = inner.bounce.borrow_mut().pop().unwrap();
            inner.inflight.set(inner.inflight.get() + 1);
            inner.bump(|s| s.commands += 1);
            let t: Task<'a> = Box::pin(exec(inner.clone(), qid as u16, sqe, bounce));
            self.tasks.borrow_mut().push(t);
            did = true;
        }
        did
    }
}

fn mask(size: u32) -> u64 {
    if size >= 8 {
        u64::MAX
    } else {
        (1u64 << (8 * size)) - 1
    }
}

fn noop_waker() -> core::task::Waker {
    use core::task::{RawWaker, RawWakerVTable, Waker};
    fn clone(_: *const ()) -> RawWaker {
        RawWaker::new(core::ptr::null(), &VT)
    }
    fn nop(_: *const ()) {}
    static VT: RawWakerVTable = RawWakerVTable::new(clone, nop, nop, nop);
    // SAFETY: the vtable functions ignore the (null) data pointer.
    unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VT)) }
}

// ---- command execution -------------------------------------------------------------------------------------------

/// Direction and length of the data of a command: `(len, host_to_dev, dev_to_host)`; `Err` = refuse.
fn data_len(qid: u16, sqe: &[u8; 64]) -> Result<(usize, bool, bool), NvmeStatus> {
    let op = sqe[0];
    let (cdw10, cdw11, cdw12) = (le32(sqe, 40), le32(sqe, 44), le32(sqe, 48));
    let prp1 = le64(sqe, 24);
    let page_left = 4096 - (prp1 & 4095) as usize;
    if qid != 0 {
        let nlb = (cdw12 & 0xFFFF) as usize + 1;
        return Ok(match op {
            0x01 | 0x05 => (nlb * PAGE_SIZE, true, false),
            0x02 => (nlb * PAGE_SIZE, false, true),
            0x09 => (((cdw10 & 0xFF) as usize + 1) * 16, true, false),
            _ => (0, false, false),
        });
    }
    let dir = (op & 3 != 0, op & 1 != 0, op & 2 != 0);
    if !dir.0 || prp1 == 0 {
        return Ok((0, false, false));
    }
    let len = match op {
        OP_IDENTIFY => 4096,
        OP_GET_LOG_PAGE => ((((cdw11 & 0xFFFF) as usize) << 16 | (cdw10 >> 16) as usize) + 1) * 4,
        OP_FW_DOWNLOAD => (cdw10 as usize + 1) * 4,
        OP_SECURITY_SEND | OP_SECURITY_RECEIVE => cdw11 as usize,
        // Set / Get Features, NS management and attachment, directives, ...: one page at most
        _ => page_left.min(4096),
    };
    if len > ADMIN_BUF_SIZE {
        return Err(NvmeStatus::INVALID_FIELD);
    }
    Ok((len, dir.1, dir.2))
}

/// Page-aligned memory segments of a PRP data pointer.
fn prp_segments<D: PciemDevice>(i: &Inner<'_, D>, prp1: u64, prp2: u64, len: usize) -> Result<Vec<(u64, usize)>, NvmeStatus> {
    let mut segs: Vec<(u64, usize)> = Vec::new();
    let mut push = |a: u64, n: usize| match segs.last_mut() {
        Some(l) if l.0 + l.1 as u64 == a => l.1 += n,
        _ => segs.push((a, n)),
    };
    let first = len.min(4096 - (prp1 & 4095) as usize);
    push(prp1, first);
    let mut left = len - first;
    if left == 0 {
        return Ok(segs);
    }
    if left <= 4096 {
        if prp2 & 4095 != 0 {
            return Err(NvmeStatus::PRP_OFFSET_INVALID);
        }
        push(prp2, left);
        return Ok(segs);
    }
    let mut lp = prp2;
    while left > 0 {
        if lp & 7 != 0 {
            return Err(NvmeStatus::PRP_OFFSET_INVALID);
        }
        let entries = (4096 - (lp & 4095) as usize) / 8;
        let mut k = 0;
        while k < entries && left > 0 {
            let e = i.rd64(lp + k as u64 * 8).ok_or(NvmeStatus::DATA_TRANSFER_ERROR)?;
            if k == entries - 1 && left > 4096 {
                lp = e; // chain to the next list page
                k = usize::MAX;
                break;
            }
            if e & 4095 != 0 {
                return Err(NvmeStatus::PRP_OFFSET_INVALID);
            }
            let n = left.min(4096);
            push(e, n);
            left -= n;
            k += 1;
        }
        if k != usize::MAX {
            break; // list ended with data satisfied
        }
    }
    if left > 0 {
        return Err(NvmeStatus::INVALID_FIELD);
    }
    Ok(segs)
}

/// Memory segments of an SGL (data block, segment, last segment descriptors).
fn sgl_segments<D: PciemDevice>(i: &Inner<'_, D>, sgl1: &[u8], len: usize) -> Result<Vec<(u64, usize)>, NvmeStatus> {
    let mut segs: Vec<(u64, usize)> = Vec::new();
    let mut total = 0usize;
    let mut cur: [u8; 16] = crate::util::bytes::get_array(sgl1, 0);
    for _hop in 0..64 {
        match cur[15] >> 4 {
            0 => {
                let n = le32(&cur, 8) as usize;
                segs.push((le64(&cur, 0), n));
                total += n;
                break;
            }
            2 | 3 => {
                let n = (le32(&cur, 8) as usize).min(4096);
                if n == 0 || !n.is_multiple_of(16) {
                    return Err(NvmeStatus::INVALID_FIELD);
                }
                let mut buf = vec![0u8; n];
                if !i.host_read(le64(&cur, 0), &mut buf) {
                    return Err(NvmeStatus::DATA_TRANSFER_ERROR);
                }
                let mut next = None;
                for (k, d) in buf.as_chunks::<16>().0.iter().enumerate() {
                    match d[15] >> 4 {
                        0 => {
                            let n = le32(d, 8) as usize;
                            segs.push((le64(d, 0), n));
                            total += n;
                        }
                        2 | 3 if k == buf.len() / 16 - 1 => next = Some(crate::util::bytes::get_array(d, 0)),
                        _ => return Err(NvmeStatus::INVALID_FIELD),
                    }
                }
                match next {
                    Some(d) => cur = d,
                    None => break,
                }
            }
            _ => return Err(NvmeStatus::INVALID_FIELD),
        }
    }
    if total < len {
        return Err(NvmeStatus::INVALID_FIELD);
    }
    // clip to the transfer length
    let mut out = Vec::new();
    let mut left = len;
    for (a, n) in segs {
        if left == 0 {
            break;
        }
        let t = n.min(left);
        out.push((a, t));
        left -= t;
    }
    Ok(out)
}

fn data_segments<D: PciemDevice>(i: &Inner<'_, D>, sqe: &[u8; 64], len: usize) -> Result<Vec<(u64, usize)>, NvmeStatus> {
    match (sqe[1] >> 6) & 3 {
        0 => prp_segments(i, le64(sqe, 24), le64(sqe, 32), len),
        1 | 2 => sgl_segments(i, &sqe[24..40], len),
        _ => Err(NvmeStatus::INVALID_FIELD),
    }
}

async fn exec<D: PciemDevice>(i: Rc<Inner<'_, D>>, qid: u16, sqe: [u8; 64], bounce: u64) {
    let cid = le16(&sqe, 2);
    let (st, dw0, dw1) = run(&i, qid, &sqe, bounce).await;
    i.bounce.borrow_mut().push(bounce);
    i.inflight.set(i.inflight.get() - 1);
    if st != NvmeStatus::SUCCESS {
        i.bump(|s| s.bad_commands += 1);
    }
    post(&i, qid, cid, st, dw0, dw1);
}

async fn run<D: PciemDevice>(i: &Inner<'_, D>, qid: u16, sqe: &[u8; 64], bounce: u64) -> (NvmeStatus, u32, u32) {
    let ssd = i.ssd;
    let op = sqe[0];
    let nsid = le32(sqe, 4);
    let cdw = |n: usize| le32(sqe, n * 4);
    // Admin commands that manage queues, or that cannot be bounced
    if qid == 0 {
        match op {
            OP_CREATE_IOCQ | OP_CREATE_IOSQ | OP_DELETE_IOSQ | OP_DELETE_IOCQ => return queue_cmd(i, op, sqe).await,
            0x7C => return (NvmeStatus::INVALID_OPCODE, 0, 0), // Doorbell Buffer Config: shadow doorbells are not used here
            _ => {}
        }
    }
    if sqe[1] & 3 != 0 {
        return (NvmeStatus::INVALID_FIELD, 0, 0); // fused commands are not carried over this transport
    }
    let (len, h2d, d2h) = match data_len(qid, sqe) {
        Ok(x) => x,
        Err(s) => return (s, 0, 0),
    };
    if len > BOUNCE_SIZE || (qid == 0 && len > ADMIN_BUF_SIZE) {
        return (NvmeStatus::INVALID_FIELD, 0, 0);
    }
    let segs = if len > 0 {
        match data_segments(i, sqe, len) {
            Ok(s) => s,
            Err(e) => return (e, 0, 0),
        }
    } else {
        Vec::new()
    };
    if h2d {
        let mut data = vec![0u8; len];
        let mut off = 0;
        for &(a, n) in &segs {
            if !i.host_read(a, &mut data[off..off + n]) {
                return (NvmeStatus::DATA_TRANSFER_ERROR, 0, 0);
            }
            off += n;
        }
        ssd.host_copy_in(bounce, &data);
    }
    let (st, result, _out) = if qid == 0 {
        if op == OP_ASYNC_EVENT_REQUEST {
            match ssd.admin_submit(AdminCmd { opcode: op, ..Default::default() }) {
                Ok(t) => {
                    let c = ssd.admin_wait(t).await;
                    (c.status, c.dw0 as u64, 0)
                }
                Err(_) => (NvmeStatus::INTERNAL_ERROR, 0, 0),
            }
        } else {
            let cmd = AdminCmd {
                opcode: op,
                nsid,
                prp1: if len > 0 { bounce } else { 0 },
                prp2: 0,
                cdw10: cdw(10),
                cdw11: cdw(11),
                cdw12: cdw(12),
                cdw13: cdw(13),
                cdw14: cdw(14),
                cdw15: cdw(15),
                ..Default::default()
            };
            let r = ssd.admin(cmd).await;
            (r.status, r.dw0 as u64, len)
        }
    } else {
        ssd.fabric_io(qid, sqe, bounce, len).await
    };
    if st == NvmeStatus::SUCCESS && d2h && len > 0 {
        let data = ssd.host_copy_out(bounce, len);
        let mut off = 0;
        for &(a, n) in &segs {
            if !i.host_write(a, &data[off..off + n]) {
                return (NvmeStatus::DATA_TRANSFER_ERROR, 0, 0);
            }
            off += n;
        }
    }
    (st, result as u32, (result >> 32) as u32)
}

/// Create / delete I/O queues: the host's queue memory is kept here, the model gets a queue pair for accounting.
async fn queue_cmd<D: PciemDevice>(i: &Inner<'_, D>, op: u8, sqe: &[u8; 64]) -> (NvmeStatus, u32, u32) {
    let ssd = i.ssd;
    let (cdw10, cdw11, prp1) = (le32(sqe, 40), le32(sqe, 44), le64(sqe, 24));
    let qid = (cdw10 & 0xFFFF) as u16;
    let size = (cdw10 >> 16) as u16 + 1;
    let q = qid as usize;
    if q == 0 || q > MAX_IO_QUEUES {
        return (NvmeStatus::INVALID_FIELD, 0, 0); // invalid queue identifier
    }
    let model_entries = size.min(QUEUE_DEPTH as u16).max(2);
    let model_mem = {
        let mut m = i.model_q.borrow_mut();
        if m[q] == 0 {
            m[q] = ssd.host_alloc(QUEUE_DEPTH * 64);
        }
        m[q]
    };
    match op {
        OP_CREATE_IOCQ => {
            if i.cq.borrow()[q].is_some() {
                return (NvmeStatus::INVALID_FIELD, 0, 0);
            }
            if cdw11 & 1 == 0 || prp1 & 4095 != 0 {
                return (NvmeStatus::INVALID_FIELD, 0, 0); // physically discontiguous queues are not supported
            }
            let (ien, iv) = (cdw11 & 2 != 0, (cdw11 >> 16) as u16);
            let r = ssd.admin(AdminCmd::create_io_cq(qid, model_entries, model_mem, ien, iv)).await;
            if r.status == NvmeStatus::SUCCESS {
                i.cq.borrow_mut()[q] = Some(HostCq { base: prp1, size, tail: 0, phase: true, iv, ien });
            }
            (r.status, 0, 0)
        }
        OP_CREATE_IOSQ => {
            let (cqid, prio) = ((cdw11 >> 16) as u16, ((cdw11 >> 1) & 3) as u8);
            if i.sq.borrow()[q].is_some() || cdw11 & 1 == 0 || prp1 & 4095 != 0 || cqid != qid || i.cq.borrow()[q].is_none() {
                return (NvmeStatus::INVALID_FIELD, 0, 0); // the model pairs SQ n with CQ n
            }
            let r = ssd.admin(AdminCmd::create_io_sq(qid, model_entries, model_mem, cqid, prio)).await;
            if r.status == NvmeStatus::SUCCESS {
                i.sq.borrow_mut()[q] = Some(HostSq { base: prp1, size, head: 0, tail: 0, cqid });
            }
            (r.status, 0, 0)
        }
        OP_DELETE_IOSQ => {
            let r = ssd.admin(AdminCmd::delete_io_sq(qid)).await;
            if r.status == NvmeStatus::SUCCESS {
                i.sq.borrow_mut()[q] = None;
            }
            (r.status, 0, 0)
        }
        _ => {
            let r = ssd.admin(AdminCmd::delete_io_cq(qid)).await;
            if r.status == NvmeStatus::SUCCESS {
                i.cq.borrow_mut()[q] = None;
            }
            (r.status, 0, 0)
        }
    }
}

/// Write the CQE of a finished command into the host's completion queue and interrupt.
fn post<D: PciemDevice>(i: &Inner<'_, D>, sqid: u16, cid: u16, st: NvmeStatus, dw0: u32, dw1: u32) {
    let cqid = i.sq.borrow()[sqid as usize].map(|s| s.cqid).unwrap_or(sqid);
    let sq_head = i.sq.borrow()[sqid as usize].map(|s| s.head).unwrap_or(0);
    let mut cqs = i.cq.borrow_mut();
    let Some(cq) = cqs[cqid as usize].as_mut() else { return };
    let mut e = [0u8; 16];
    e[0..4].copy_from_slice(&dw0.to_le_bytes());
    e[4..8].copy_from_slice(&dw1.to_le_bytes());
    e[8..10].copy_from_slice(&sq_head.to_le_bytes());
    e[10..12].copy_from_slice(&sqid.to_le_bytes());
    e[12..14].copy_from_slice(&cid.to_le_bytes());
    let status = st.field() | cq.phase as u16; // field() already sits at bits 15:1
    e[14..16].copy_from_slice(&status.to_le_bytes());
    let at = cq.base + cq.tail as u64 * 16;
    cq.tail += 1;
    if cq.tail == cq.size {
        cq.tail = 0;
        cq.phase = !cq.phase;
    }
    let (ien, iv) = (cq.ien, cq.iv);
    drop(cqs);
    if i.host_write(at, &e) {
        i.bump(|s| s.completions += 1);
        if ien {
            i.bump(|s| s.interrupts += 1);
            i.dev.borrow_mut().inject_irq(iv as u32);
        }
    }
}

// ---- simulated PCIem device -------------------------------------------------------------------------------------

struct SimState {
    mem: Vec<u8>,
    base: u64,
    events: VecDeque<PciemEvent>,
    responses: Vec<(u64, u64, i32)>,
    irqs: Vec<u32>,
    seq: u64,
    fail_dma: bool,
}

impl core::fmt::Debug for SimState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SimState").finish_non_exhaustive()
    }
}

/// An in-process stand-in for PCIem: events are queued by a test acting as the host, DMA works on a byte vector.
/// Clones share state.
#[derive(Clone, Debug)]
pub struct SimPciem(Rc<RefCell<SimState>>);

impl SimPciem {
    /// Host memory of `size` bytes at bus address `base`.
    pub fn new(base: u64, size: usize) -> Self {
        SimPciem(Rc::new(RefCell::new(SimState { mem: vec![0; size], base, events: VecDeque::new(), responses: Vec::new(), irqs: Vec::new(), seq: 0, fail_dma: false })))
    }

    pub fn mmio_write(&self, off: u64, size: u32, data: u64) {
        self.push(EventKind::MmioWrite, 0, off, size, data);
    }

    /// Queue an MMIO read; fetch the answer with [`take_response`](Self::take_response).
    pub fn mmio_read(&self, off: u64, size: u32) -> u64 {
        self.push(EventKind::MmioRead, 0, off, size, 0)
    }

    /// MMIO write to BAR `bar` (0, 2 or 4) at offset `off`.
    pub fn mmio_write_bar(&self, bar: u32, off: u64, size: u32, data: u64) {
        self.push(EventKind::MmioWrite, bar, off, size, data);
    }

    /// MMIO read of BAR `bar` (0, 2 or 4) at offset `off`.
    pub fn mmio_read_bar(&self, bar: u32, off: u64, size: u32) -> u64 {
        self.push(EventKind::MmioRead, bar, off, size, 0)
    }

    pub fn cfg_read(&self, off: u64, size: u32) -> u64 {
        self.push(EventKind::CfgRead, 0, off, size, 0)
    }

    pub fn cfg_write(&self, off: u64, size: u32, data: u64) {
        self.push(EventKind::CfgWrite, 0, off, size, data);
    }

    pub fn reset_event(&self) {
        self.push(EventKind::Reset, 0, 0, 0, 0);
    }

    fn push(&self, kind: EventKind, bar: u32, offset: u64, size: u32, data: u64) -> u64 {
        let mut s = self.0.borrow_mut();
        s.seq += 1;
        let seq = s.seq;
        s.events.push_back(PciemEvent { seq, kind, bar, offset, size, data });
        seq
    }

    pub fn take_response(&self, seq: u64) -> Option<u64> {
        let mut s = self.0.borrow_mut();
        let p = s.responses.iter().position(|r| r.0 == seq)?;
        Some(s.responses.remove(p).1)
    }

    pub fn take_irqs(&self) -> Vec<u32> {
        core::mem::take(&mut self.0.borrow_mut().irqs)
    }

    /// Host memory accessors (the test acting as the CPU).
    pub fn mem_write(&self, addr: u64, data: &[u8]) {
        let mut s = self.0.borrow_mut();
        let o = (addr - s.base) as usize;
        s.mem[o..o + data.len()].copy_from_slice(data);
    }

    pub fn mem_read(&self, addr: u64, len: usize) -> Vec<u8> {
        let s = self.0.borrow();
        let o = (addr - s.base) as usize;
        s.mem[o..o + len].to_vec()
    }

    /// Make every DMA fail (an unreachable host).
    pub fn set_dma_failing(&self, on: bool) {
        self.0.borrow_mut().fail_dma = on;
    }
}

impl PciemDevice for SimPciem {
    fn poll_event(&mut self) -> Option<PciemEvent> {
        self.0.borrow_mut().events.pop_front()
    }

    fn respond(&mut self, seq: u64, data: u64, status: i32) {
        self.0.borrow_mut().responses.push((seq, data, status));
    }

    fn inject_irq(&mut self, vector: u32) {
        self.0.borrow_mut().irqs.push(vector);
    }

    fn dma_read(&mut self, iova: u64, buf: &mut [u8]) -> bool {
        let s = self.0.borrow();
        if s.fail_dma || iova < s.base || (iova - s.base) as usize + buf.len() > s.mem.len() {
            return false;
        }
        let o = (iova - s.base) as usize;
        buf.copy_from_slice(&s.mem[o..o + buf.len()]);
        true
    }

    fn dma_write(&mut self, iova: u64, data: &[u8]) -> bool {
        let mut s = self.0.borrow_mut();
        if s.fail_dma || iova < s.base || (iova - s.base) as usize + data.len() > s.mem.len() {
            return false;
        }
        let o = (iova - s.base) as usize;
        s.mem[o..o + data.len()].copy_from_slice(data);
        true
    }
}

// ---- the Linux backend ---------------------------------------------------------------------------------------------

#[cfg(all(target_os = "linux", feature = "std"))]
pub use linux::LinuxPciem;

/// `/dev/pciem` backend.  **Not verified against the real module**: structure layouts were copied from PCIem's API reference
/// page, but the ioctl magic number, the way responses are submitted, the BAR flag values and the exact meaning of the DMA
/// flags were not documented there.  They are isolated in the constants below; see `docs/PCIEM.md`.
#[cfg(all(target_os = "linux", feature = "std"))]
mod linux {
    use super::*;
    use std::fs::OpenOptions;
    use std::os::fd::AsRawFd;

    /// GUESS: the ioctl type character.  Override with the environment variable `PCIEM_IOCTL_MAGIC` (one character).
    pub const DEFAULT_MAGIC: u8 = b'P';
    /// GUESS: ioctl number of "submit response" (number 20 is not in the documented list).  Override: `PCIEM_RESPONSE_NR`.
    pub const DEFAULT_RESPONSE_NR: u8 = 20;
    /// GUESS: PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64.
    pub const BAR_FLAGS_MEM64: u32 = 0x4;
    /// GUESS: the same with PCI_BASE_ADDRESS_MEM_PREFETCH (0x8), for the CMB (BAR2) and the PMR (BAR4).
    pub const BAR_FLAGS_MEM64_PREFETCH: u32 = 0xC;
    const DMA_FLAG_READ: u32 = 0x1; // GUESS: READ = read guest memory into the user buffer
    const DMA_FLAG_WRITE: u32 = 0x2;

    const NR_CREATE: u8 = 10;
    const NR_ADD_BAR: u8 = 11;
    const NR_ADD_CAP: u8 = 12;
    const NR_SET_CONFIG: u8 = 13;
    const NR_REGISTER: u8 = 14;
    const NR_INJECT_IRQ: u8 = 15;
    const NR_DMA: u8 = 16;
    const NR_START: u8 = 26;
    const RING_SIZE: usize = 256;
    const EVENT_SIZE: usize = 48;
    const RING_BYTES: usize = 128 + RING_SIZE * EVENT_SIZE;

    #[repr(C)]
    struct CreateDevice {
        flags: u32,
        func: u8,
        reserved: [u8; 3],
    }
    #[repr(C)]
    struct BarConfig {
        bar_index: u32,
        flags: u32,
        size: u64,
        func: u8,
        reserved: [u8; 3],
    }
    #[repr(C)]
    struct CapMsix {
        bar_index: u8,
        reserved: [u8; 3],
        table_offset: u32,
        pba_offset: u32,
        table_size: u16,
        reserved2: u16,
    }
    #[repr(C)]
    struct CapMsi {
        a: u8,
        b: u8,
        c: u8,
        d: u8,
    }
    #[repr(C)]
    struct CapPasid {
        a: u8,
        b: u8,
        c: u8,
        d: u8,
    }
    #[repr(C)]
    struct CapConfig {
        cap_type: u32,
        func: u8,
        reserved: [u8; 3],
        msi: CapMsi,
        msix: CapMsix,
        pasid: CapPasid,
    }
    #[repr(C)]
    struct ConfigSpace {
        func: u8,
        reserved_func: [u8; 3],
        vendor_id: u16,
        device_id: u16,
        subsys_vendor_id: u16,
        subsys_device_id: u16,
        revision: u8,
        class_code: [u8; 3],
        header_type: u8,
        reserved: [u8; 7],
    }
    #[repr(C)]
    struct IrqInject {
        vector: u32,
        func: u8,
        reserved: [u8; 3],
    }
    #[repr(C)]
    struct DmaOp {
        guest_iova: u64,
        user_addr: u64,
        length: u32,
        pasid: u32,
        flags: u32,
        func: u8,
        reserved: [u8; 3],
    }
    #[repr(C)]
    struct Response {
        seq: u64,
        data: u64,
        status: i32,
        reserved: u32,
    }

    const fn ioc(dir: u32, magic: u8, nr: u8, size: usize) -> u64 {
        ((dir as u64) << 30) | ((size as u64) << 16) | ((magic as u64) << 8) | nr as u64
    }
    const IOC_NONE: u32 = 0;
    const IOC_WRITE: u32 = 1;
    const IOC_READ_WRITE: u32 = 3;

    pub struct LinuxPciem {
        fd: std::fs::File,
        magic: u8,
        resp_nr: u8,
        ring: *mut u8,
        func: u8,
    }

    impl LinuxPciem {
        /// Open `/dev/pciem` (or `path`), create function 0 as an NVMe controller, add every BAR of [`bars`] (BAR0, and BAR2 / BAR4 when the CMB / PMR are built) and the MSI-X capability,
        /// register and start it, and map the event ring.  `vendor` / `device` / `subsys` come from the model's config space.
        pub fn open(path: &str, vendor: u16, device: u16, subsys: (u16, u16), msix_vectors: u16) -> std::io::Result<Self> {
            let fd = OpenOptions::new().read(true).write(true).open(path)?;
            let magic = std::env::var("PCIEM_IOCTL_MAGIC").ok().and_then(|s| s.bytes().next()).unwrap_or(DEFAULT_MAGIC);
            let resp_nr = std::env::var("PCIEM_RESPONSE_NR").ok().and_then(|s| s.parse().ok()).unwrap_or(DEFAULT_RESPONSE_NR);
            let mut d = LinuxPciem { fd, magic, resp_nr, ring: core::ptr::null_mut(), func: 0 };
            let mut c = CreateDevice { flags: 0, func: 0, reserved: [0; 3] };
            d.ioc(IOC_READ_WRITE, NR_CREATE, &mut c)?;
            let mut cfg = ConfigSpace {
                func: 0,
                reserved_func: [0; 3],
                vendor_id: vendor,
                device_id: device,
                subsys_vendor_id: subsys.0,
                subsys_device_id: subsys.1,
                revision: 1,
                class_code: [0x02, 0x08, 0x01], // 01h mass storage, 08h non-volatile, 02h NVM Express (stored low byte first)
                header_type: 0,
                reserved: [0; 7],
            };
            d.ioc(IOC_WRITE, NR_SET_CONFIG, &mut cfg)?;
            for b in super::bars() {
                let flags = if b.prefetchable { BAR_FLAGS_MEM64_PREFETCH } else { BAR_FLAGS_MEM64 };
                let mut bar = BarConfig { bar_index: b.index, flags, size: b.size, func: 0, reserved: [0; 3] };
                d.ioc(IOC_WRITE, NR_ADD_BAR, &mut bar)?;
            }
            let mut cap = CapConfig {
                cap_type: 1, // PCIEM_CAP_MSIX
                func: 0,
                reserved: [0; 3],
                msi: CapMsi { a: 0, b: 0, c: 0, d: 0 },
                msix: CapMsix { bar_index: 0, reserved: [0; 3], table_offset: crate::pcie::MSIX_TABLE_OFFSET as u32, pba_offset: crate::pcie::MSIX_PBA_OFFSET as u32, table_size: msix_vectors, reserved2: 0 },
                pasid: CapPasid { a: 0, b: 0, c: 0, d: 0 },
            };
            d.ioc(IOC_WRITE, NR_ADD_CAP, &mut cap)?;
            d.ioc_none(NR_REGISTER)?;
            d.ioc_none(NR_START)?;
            // SAFETY: mapping the fd's ring (offset 0) as the API reference describes; checked for MAP_FAILED below.
            let p = unsafe { libc::mmap(core::ptr::null_mut(), RING_BYTES, libc::PROT_READ | libc::PROT_WRITE, libc::MAP_SHARED, d.fd.as_raw_fd(), 0) };
            if p == libc::MAP_FAILED {
                return Err(std::io::Error::last_os_error());
            }
            d.ring = p.cast::<u8>();
            Ok(d)
        }

        fn ioc<T>(&self, dir: u32, nr: u8, arg: &mut T) -> std::io::Result<()> {
            let req = ioc(dir, self.magic, nr, core::mem::size_of::<T>());
            // SAFETY: `arg` is a live repr(C) struct whose size is encoded in the request.
            let r = unsafe { libc::ioctl(self.fd.as_raw_fd(), req as _, arg as *mut T) }; // `as _`: the request is c_ulong on glibc, c_int on musl
            if r < 0 {
                Err(std::io::Error::last_os_error())
            } else {
                Ok(())
            }
        }

        fn ioc_none(&self, nr: u8) -> std::io::Result<()> {
            // SAFETY: no argument.
            let r = unsafe { libc::ioctl(self.fd.as_raw_fd(), ioc(IOC_NONE, self.magic, nr, 0) as _) };
            if r < 0 {
                Err(std::io::Error::last_os_error())
            } else {
                Ok(())
            }
        }

        fn ring_u32(&self, off: usize) -> *mut u32 {
            debug_assert!(off.is_multiple_of(4) && off + 4 <= RING_BYTES, "ring word {off} outside the ring");
            // SAFETY: inside the mapped ring (head at 0, tail at 64: the only offsets passed).
            unsafe { self.ring.add(off) as *mut u32 }
        }
    }

    impl core::fmt::Debug for LinuxPciem {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            f.debug_struct("LinuxPciem").field("magic", &self.magic).field("func", &self.func).finish_non_exhaustive()
        }
    }

    impl Drop for LinuxPciem {
        fn drop(&mut self) {
            if !self.ring.is_null() {
                // SAFETY: `ring` is the RING_BYTES mapping `open` made, and nothing refers into it once the device is dropped.
                unsafe { libc::munmap(self.ring.cast(), RING_BYTES) };
            }
        }
    }

    impl PciemDevice for LinuxPciem {
        fn poll_event(&mut self) -> Option<PciemEvent> {
            // SAFETY: the ring is mapped for RING_BYTES; the kernel advances `tail`, we advance `head` (single consumer).
            unsafe {
                let head = core::ptr::read_volatile(self.ring_u32(0));
                let tail = core::ptr::read_volatile(self.ring_u32(64));
                if head == tail {
                    return None;
                }
                // the event body is read only after the tail that published it (volatile orders only against other volatile accesses)
                core::sync::atomic::fence(core::sync::atomic::Ordering::Acquire);
                let slot = (head as usize) % RING_SIZE;
                let p = self.ring.add(128 + slot * EVENT_SIZE);
                let seq = core::ptr::read_unaligned(p as *const u64);
                let ty = core::ptr::read_unaligned(p.add(8) as *const u32);
                let bar = core::ptr::read_unaligned(p.add(12) as *const u32);
                let offset = core::ptr::read_unaligned(p.add(16) as *const u64);
                let size = core::ptr::read_unaligned(p.add(24) as *const u32);
                let data = core::ptr::read_unaligned(p.add(32) as *const u64);
                // the body is read before the slot goes back to the kernel
                core::sync::atomic::fence(core::sync::atomic::Ordering::Release);
                core::ptr::write_volatile(self.ring_u32(0), head.wrapping_add(1));
                let kind = match ty {
                    1 => EventKind::MmioRead,
                    2 => EventKind::MmioWrite,
                    3 => EventKind::CfgRead,
                    4 => EventKind::CfgWrite,
                    5 => EventKind::MsiAck,
                    _ => EventKind::Reset,
                };
                Some(PciemEvent { seq, kind, bar, offset, size, data })
            }
        }

        fn respond(&mut self, seq: u64, data: u64, status: i32) {
            let mut r = Response { seq, data, status, reserved: 0 };
            let _ = self.ioc(1, self.resp_nr, &mut r); // GUESS: see DEFAULT_RESPONSE_NR
        }

        fn inject_irq(&mut self, vector: u32) {
            let mut i = IrqInject { vector, func: self.func, reserved: [0; 3] };
            let _ = self.ioc(IOC_WRITE, NR_INJECT_IRQ, &mut i);
        }

        fn dma_read(&mut self, iova: u64, buf: &mut [u8]) -> bool {
            let mut op = DmaOp { guest_iova: iova, user_addr: buf.as_mut_ptr() as u64, length: buf.len() as u32, pasid: 0, flags: DMA_FLAG_READ, func: self.func, reserved: [0; 3] };
            self.ioc(IOC_READ_WRITE, NR_DMA, &mut op).is_ok()
        }

        fn dma_write(&mut self, iova: u64, data: &[u8]) -> bool {
            let mut op = DmaOp { guest_iova: iova, user_addr: data.as_ptr() as u64, length: data.len() as u32, pasid: 0, flags: DMA_FLAG_WRITE, func: self.func, reserved: [0; 3] };
            self.ioc(IOC_READ_WRITE, NR_DMA, &mut op).is_ok()
        }
    }
}
