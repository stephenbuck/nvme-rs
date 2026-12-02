//! SSD controller firmware tasks: command dispatch, per-command workers,
//! write-back cache model, background GC / wear leveling, statistics.
//!
//! ## Task graph
//!  * `dispatcher`  one task: SQ -> a free worker (limits concurrency to `SSD_NUM_CTX`)
//!  * `worker(i)`   `SSD_NUM_CTX` tasks: run one command at a time
//!  * `bg_task`     garbage collection / wear leveling / refresh
//!  * DMA engine tasks (see [`crate::dma_drv`])
//!
//! ## Command life cycles
//! **WRITE** doorbell -> dispatch -> DMA H2D (host -> staging buffer) -> for
//! each page take a write-cache slot and program via the FTL -> complete as
//! soon as the data is *buffered*; the slot stays busy until the NAND program
//! finishes (back-pressure when the host outruns the NAND).
//!
//! **READ** doorbell -> dispatch -> per page: write-cache hit or NAND read
//! (+ECC/retry) -> when ready, DMA D2H (pages stream out concurrently) ->
//! complete when all pages are delivered.
//!
//! **FLUSH** waits for earlier writes' programs.  **TRIM** unmaps LBAs.
//!
//! One firmware "core": command dispatch is serialised (`FW_FETCH_NS` each)
//! via the `busy_until` timeline; data phases overlap.
//!
//! No `RefCell` borrow is ever held across an `.await`.

use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::convert::Infallible;
#[cfg(feature = "host")]
use core::future::Future;

use embassy_futures::join::{join, join5, join_array};
#[cfg(feature = "host")]
use embassy_futures::select::{select, Either};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

use crate::config::*;
use crate::dma_drv::*;
use crate::prp::PageList;
use crate::nvme::{NvmeStatus, NvmeVersion, NSID_ALL, NSID_ZNS};
use crate::dma_hw::{DescChain, DMA_NUM_CHANNELS};
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns, sleep_until_ns};
use crate::types::*;

/// Raw mutex used by every Embassy primitive here.  `NoopRawMutex` is correct
/// as long as all tasks run on one executor (no interrupt handler touches them).
pub type Rm = NoopRawMutex;

// ---------------------------------------------------------------------------
// Statistics
// ---------------------------------------------------------------------------

pub const LAT_BUCKETS: usize = 320;
/// CDW12 bit 30: Force Unit Access.
pub const CDW12_FUA: u32 = 1 << 30;

/// Log-linear latency histogram index: 8 sub-buckets per power of two.
fn hist_idx(v: u64) -> usize {
    if v < 8 {
        return v as usize;
    }
    let msb = 63 - v.leading_zeros() as usize;
    let sub = ((v >> (msb - 3)) & 7) as usize;
    (((msb - 2) << 3) | sub).min(LAT_BUCKETS - 1)
}

fn hist_lower(i: usize) -> u64 {
    if i < 8 {
        return i as u64;
    }
    let msb = (i >> 3) + 2;
    let sub = (i & 7) as u64;
    (8 | sub) << (msb - 3)
}

#[derive(Clone, Debug)]
pub struct FwStats {
    pub reads: u64,
    pub writes: u64,
    pub flushes: u64,
    pub trims: u64,
    pub bytes_read: u64,
    pub bytes_written: u64,
    pub errors: u64,
    /// `[0]` = reads, `[1]` = writes; log-linear buckets of ns.
    pub lat_hist: [Vec<u64>; 2],
    pub lat_sum: [u64; 2],
    pub lat_cnt: [u64; 2],
    pub lat_max: [u64; 2],
}

impl FwStats {
    pub fn new() -> Self {
        FwStats {
            reads: 0,
            writes: 0,
            flushes: 0,
            trims: 0,
            bytes_read: 0,
            bytes_written: 0,
            errors: 0,
            lat_hist: [alloc::vec![0; LAT_BUCKETS], alloc::vec![0; LAT_BUCKETS]],
            lat_sum: [0; 2],
            lat_cnt: [0; 2],
            lat_max: [0; 2],
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Forget the latency samples only (the shell's `lat reset`).
    pub fn reset_latency(&mut self) {
        for w in 0..2 {
            self.lat_hist[w].iter_mut().for_each(|c| *c = 0);
        }
        self.lat_sum = [0; 2];
        self.lat_cnt = [0; 2];
        self.lat_max = [0; 2];
    }

    /// Latency percentile (e.g. 50, 99) in ns for reads or writes.
    pub fn latency_pct_ns(&self, write: bool, pct: u64) -> u64 {
        self.latency_permille_ns(write, pct * 10)
    }

    /// Latency at `permille` / 1000 (999 = 99.9th percentile) in ns.
    pub fn latency_permille_ns(&self, write: bool, permille: u64) -> u64 {
        let w = write as usize;
        let n = self.lat_cnt[w];
        if n == 0 {
            return 0;
        }
        let target = (n * permille).div_ceil(1000);
        let mut acc = 0u64;
        for (i, &c) in self.lat_hist[w].iter().enumerate() {
            acc += c;
            if acc >= target {
                return hist_lower(i);
            }
        }
        self.lat_max[w]
    }
}

impl Default for FwStats {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------
// Firmware state
// ---------------------------------------------------------------------------

/// Write-cache slot: a timing token modelling controller write-cache capacity.
#[derive(Clone, Copy)]
pub(crate) struct WbufSlot {
    pub free_at: u64,
    pub lba: Option<u32>,
}

/// Slot that frees up earliest (first one on ties).
pub(crate) fn wbuf_pick(slots: &[WbufSlot]) -> usize {
    slots
        .iter()
        .enumerate()
        .min_by_key(|(_, s)| s.free_at)
        .map(|(i, _)| i)
        .unwrap_or(0)
}

pub struct FwState {
    /// Submission queue (host -> dispatcher).
    /// Ids of idle workers.
    pub(crate) free_ctx: Channel<Rm, usize, SSD_NUM_CTX>,
    /// Command hand-off to each worker.
    pub(crate) ctx_cmd: [Signal<Rm, Sqe>; SSD_NUM_CTX],
    pub(crate) wbuf: RefCell<Vec<WbufSlot>>,
    /// Free bounce pages for media operations: a page being read from / programmed to the media is not borrowed from controller DRAM while the operation waits.
    pub(crate) pages: RefCell<Vec<Vec<u8>>>,
    /// The Simple Copy staging area is shared by all workers: one copy at a time.
    pub(crate) copy_gate: crate::media::Gate,
    pub(crate) busy_until: Cell<u64>, // single firmware core timeline
    pub(crate) inflight: Cell<usize>,
    /// The subsystem's view (`subsystem.rs`): commands in flight everywhere, the write cache epoch, the last program end.
    pub(crate) sub_inflight: Rc<Cell<usize>>,
    pub(crate) wbuf_epoch: Rc<Cell<u32>>,
    wbuf_seen: Cell<u32>,
    pub(crate) sub_prog: Rc<Cell<u64>>,
    pub(crate) writes_in_flight: Cell<usize>,
    /// Writes that had to wait for the journal because of FUA.
    pub(crate) fua_waits: Cell<u64>,
    /// Kick for the background task.
    pub(crate) bg: Signal<Rm, ()>,
    pub(crate) bg_busy: Cell<bool>,
    /// LBAs written with Write Uncorrectable: reads fail until they are written or deallocated.
    pub(crate) poison: Rc<RefCell<crate::util::bits::BitSet>>,
    /// LBA Status Information generation counter: changes whenever the set of uncorrectable LBAs does (log page 0Eh).
    pub(crate) lba_status_gen: Rc<Cell<u32>>,
    /// Second half of a fused pair handed to each worker along with its first.
    pub(crate) fused_second: [Cell<Option<Sqe>>; SSD_NUM_CTX],
    /// NVM staging pool (at the start of controller DRAM) and the offset of the run each worker's command holds.
    pub(crate) stage: crate::pagepool::PagePool<NVM_STAGE_POOL_PAGES>,
    pub(crate) stage_off: [Cell<usize>; SSD_NUM_CTX],
    /// A fused pair is executing: other writes wait.
    pub(crate) fused_hold: Cell<bool>,
    /// Write-type commands past the lock check (a fused pair waits for them to finish).
    pub(crate) wr_active: Cell<u32>,
    /// Status the last first-of-pair completed with.
    pub(crate) fused_first: Cell<Option<Status>>,
    /// Metadata and per-namespace LBA format (see `pi.rs`).
    pub(crate) mdst: Rc<crate::pi::MdState>,
    /// Power-fail protection (`plp.rs`).
    pub(crate) plp: crate::plp::PlpState,
    pub stats: RefCell<FwStats>,
}

impl FwState {
    pub fn new(sub: &crate::subsystem::Subsystem) -> Self {
        let fw = FwState {
            free_ctx: Channel::new(),
            ctx_cmd: core::array::from_fn(|_| Signal::new()),
            wbuf: RefCell::new(alloc::vec![WbufSlot { free_at: 0, lba: None }; WRITE_BUF_SLOTS]),
            // one bounce page per worker up front, room to hold more: the data path takes and gives them back without allocating
            pages: RefCell::new({
                let mut v = Vec::with_capacity(4 * SSD_NUM_CTX);
                v.extend((0..SSD_NUM_CTX).map(|_| alloc::vec![0u8; PAGE_SIZE]));
                v
            }),
            copy_gate: crate::media::Gate::new(),
            busy_until: Cell::new(0),
            inflight: Cell::new(0),
            sub_inflight: sub.io_inflight.clone(),
            wbuf_epoch: sub.wbuf_epoch.clone(),
            wbuf_seen: Cell::new(sub.wbuf_epoch.get()),
            sub_prog: sub.prog_done.clone(),
            writes_in_flight: Cell::new(0),
            fua_waits: Cell::new(0),
            bg: Signal::new(),
            bg_busy: Cell::new(false),
            poison: sub.poison.clone(),
            lba_status_gen: sub.lba_status_gen.clone(),
            fused_second: core::array::from_fn(|_| Cell::new(None)),
            stage: crate::pagepool::PagePool::new(0),
            stage_off: core::array::from_fn(|_| Cell::new(0)),
            fused_hold: Cell::new(false),
            wr_active: Cell::new(0),
            fused_first: Cell::new(None),
            mdst: sub.mdst.clone(),
            plp: crate::plp::PlpState::new(),
            stats: RefCell::new(FwStats::new()),
        };
        for i in 0..SSD_NUM_CTX {
            let _ = fw.free_ctx.try_send(i); // all workers start idle
        }
        fw
    }

    /// Is `lba` still in the write cache (its slot is busy at `now`)?
    pub(crate) fn wbuf_hit(&self, lba: u32, now: u64) -> bool {
        if self.wbuf_seen.get() != self.wbuf_epoch.get() {
            // another controller formatted the media: what this cache held is gone
            self.wbuf_seen.set(self.wbuf_epoch.get());
            for s in self.wbuf.borrow_mut().iter_mut() {
                s.lba = None;
            }
        }
        self.wbuf.borrow().iter().any(|s| s.lba == Some(lba) && s.free_at > now)
    }

    /// A program of this controller (or any other) ends at `t`.
    pub(crate) fn note_prog(&self, t: u64) {
        if t > self.sub_prog.get() {
            self.sub_prog.set(t);
        }
    }

    /// When every program of the whole subsystem that was issued so far has ended (Flush covers all controllers' writes).
    pub(crate) fn subsystem_drain_time(&self) -> u64 {
        self.wbuf_drain_time().max(self.sub_prog.get())
    }

    pub(crate) fn wbuf_drain_time(&self) -> u64 {
        self.wbuf.borrow().iter().map(|s| s.free_at).max().unwrap_or(0)
    }
}

impl FwState {
    /// A bounce page (taken from the pool allocated at start; a new one only if every page is out).
    pub(crate) fn page_take(&self) -> Vec<u8> {
        self.pages.borrow_mut().pop().unwrap_or_else(|| alloc::vec![0u8; PAGE_SIZE])
    }

    pub(crate) fn page_give(&self, p: Vec<u8>) {
        self.pages.borrow_mut().push(p);
    }

    /// `n` blocks from `base` are written, deallocated or formatted: they are no longer uncorrectable.
    pub(crate) fn unpoison(&self, base: u64, n: u64) {
        self.md_drop(base, n); // whatever drops the "uncorrectable" mark also drops the metadata (a write stores its own afterwards)
        let mut p = self.poison.borrow_mut();
        if p.is_empty() {
            return;
        }
        if p.clear_range(base as u32, (base + n) as u32) {
            self.lba_status_gen.set(self.lba_status_gen.get().wrapping_add(1));
        }
    }

    /// Forget every uncorrectable mark (Format, Sanitize).
    pub(crate) fn poison_clear(&self) {
        let mut p = self.poison.borrow_mut();
        if !p.is_empty() {
            p.clear();
            self.lba_status_gen.set(self.lba_status_gen.get().wrapping_add(1));
        }
    }
}

/// Result of one I/O command: (status, completion time, CQE result).
pub(crate) type IoRes = (Status, u64, u64);
/// Failed I/O result with no time or CQE payload.
pub(crate) fn fail(s: NvmeStatus) -> IoRes {
    (Status::Other(s), 0, 0)
}

/// Scratch page of worker `id` (see `SCRATCH_OFF`).
pub(crate) fn scratch_off(id: usize) -> usize {
    SCRATCH_OFF + id * PAGE_SIZE
}

impl Ssd {
    /// Staging buffer of the command worker `id` runs, inside controller DRAM: byte offset of its run of the staging pool ...
    pub(crate) fn buf_off(&self, id: usize) -> usize {
        self.fw.stage_off[id].get()
    }
    /// ... and its bus address.
    pub(crate) fn buf_dev(&self, id: usize) -> u64 {
        DEV_DRAM_BASE + self.buf_off(id) as u64
    }

    /// Staging pages `sqe` needs: one per block for the commands whose data is their blocks, one for those without data, the
    /// maximum for the rest (their buffers are not sized by `nblocks`).
    fn stage_pages(sqe: &Sqe) -> usize {
        match sqe.op {
            Op::Read | Op::Write | Op::Compare | Op::ZoneAppend => (sqe.nblocks as usize).clamp(1, NVM_STAGE_MAX_PAGES),
            Op::Flush | Op::Trim | Op::WriteZeroes | Op::WriteUncorrectable => 1,
            _ => NVM_STAGE_MAX_PAGES,
        }
    }

    /// Staging pool pages not on loan.
    pub fn stage_pool_free(&self) -> usize {
        self.fw.stage.free_pages()
    }
    /// Staging pool counters: (acquires that waited, most pages in use at once).
    pub fn stage_pool_stats(&self) -> (u64, usize) {
        (self.fw.stage.waits(), self.fw.stage.max_in_use())
    }
}

// ---------------------------------------------------------------------------
// Tasks
// ---------------------------------------------------------------------------

impl Ssd {
    /// Run all firmware tasks concurrently.  Never completes; dropping the
    /// future is a power loss (in-flight commands vanish, NAND persists).
    pub async fn firmware(&self) -> Infallible {
        let workers = join_array::<_, SSD_NUM_CTX>(core::array::from_fn(|i| self.worker(i)));
        let engines = join_array::<_, DMA_NUM_CHANNELS>(core::array::from_fn(|ch| {
            self.dma.engine(&self.mem, ch)
        }));
        let ((never, _, _, _, _), _) = join(
            join5(self.dispatcher(), workers, engines, self.bg_task(), self.admin_task()),
            join(self.irq_coalescer(), join(self.regs_task(), join(self.selftest_task(), join(self.sub_task(), join(self.vf_task(), join(self.kv_mount_task(), join(self.zns_mount_task(), self.cs_task_or_idle()))))))),
        )
        .await;
        match never {}
    }

    #[cfg(feature = "host")]
    /// Run `body` (host-side code) while the firmware tasks run alongside.
    pub async fn drive<F: Future>(&self, body: F) -> F::Output {
        match select(self.firmware(), body).await {
            Either::First(never) => match never {},
            Either::Second(v) => v,
        }
    }

    /// Events other controllers of the subsystem cause here: a namespace attribute changed elsewhere.
    /// `cs_task` with the feature, a task that never wakes without it.
    async fn cs_task_or_idle(&self) -> Infallible {
        #[cfg(feature = "cs")]
        {
            self.cs_task().await
        }
        #[cfg(not(feature = "cs"))]
        core::future::pending().await
    }

    pub async fn sub_task(&self) -> Infallible {
        loop {
            self.sub.kick[self.cix].wait().await;
            if self.sub.ana.due[self.cix].replace(false) {
                self.ana_raise();
            }
            if self.sub.changed(self.cix) != 0 && self.nvme.features.borrow().async_event_config & crate::nvme::AEC_NS_ATTR_NOTICE != 0 {
                self.raise_event(crate::nvme::AET_NOTICE, crate::nvme::AEI_NOTICE_NS_CHANGED, crate::nvme::LID_CHANGED_NS);
            }
            if self.nvme.zns.zcl_any(self.cix) && self.nvme.features.borrow().async_event_config & crate::nvme::AEC_ZONE_NOTICE != 0 {
                self.raise_event(crate::nvme::AET_NOTICE, crate::nvme::AEI_NOTICE_ZONE_CHANGED, crate::nvme::LID_CHANGED_ZONE_LIST);
            }
        }
    }

    /// Hand each submitted command to an idle worker.
    pub async fn dispatcher(&self) -> Infallible {
        loop {
            let id = self.fw.free_ctx.receive().await; // wait for a free worker first,
            let sqe = self.arb_next().await; // so the SQ fills up when all are busy
            self.dbbuf_sq_fetch(sqe.qid);
            if sqe.fuse == 1 {
                // the second half is the entry right behind the first; the pair goes to one worker
                let second = self.arb_pop_fused_second(sqe.qid);
                self.fw.fused_second[id].set(second);
            }
            self.fw.ctx_cmd[id].signal(sqe);
        }
    }

    pub async fn worker(&self, id: usize) -> Infallible {
        loop {
            let sqe = self.fw.ctx_cmd[id].wait().await;
            {
                // the command's staging run (a fused pair shares one: the Write moves what the Compare did)
                let run = self.fw.stage.acquire(Self::stage_pages(&sqe)).await;
                self.fw.stage_off[id].set(run.dev_off());
                let _wd = self.watchdog_busy(id);
                match sqe.fuse {
                    1 | 2 if !cfg!(all(feature = "fused", feature = "compare")) => self.abort_cmd(&sqe, NvmeStatus::INVALID_FIELD).await,
                    1 => match self.fw.fused_second[id].take() {
                        Some(second) => self.process_fused(id, sqe, second).await,
                        None => self.abort_cmd(&sqe, NvmeStatus::MISSING_FUSED).await,
                    },
                    2 => self.abort_cmd(&sqe, NvmeStatus::MISSING_FUSED).await, // no first half in front of it
                    _ => self.process(id, sqe).await,
                }
            }
            let _ = self.fw.free_ctx.try_send(id);
        }
    }

    /// Complete a command without running it (it counts as in flight until `complete` takes it off).
    async fn abort_cmd(&self, sqe: &Sqe, st: NvmeStatus) {
        self.fw.inflight.set(self.fw.inflight.get() + 1);
        self.fw.sub_inflight.set(self.fw.sub_inflight.get() + 1);
        self.ext_cmd_start(sqe);
        self.complete(sqe, Status::Other(st), now_ns()).await;
    }

    /// A fused Compare and Write: the Compare runs, and only if it succeeds the Write does, with no other write to the
    /// media in between (other writes wait while the pair holds the lock; writes already running finish first).  A failed
    /// Compare completes with its own status and the Write with Failed Fused Command; a pair that is not a Compare followed by
    /// a Write of the same range in one namespace is Invalid Field (first) / Failed Fused Command (second).
    async fn process_fused(&self, id: usize, first: Sqe, second: Sqe) {
        let same = first.nsid == second.nsid && first.lba == second.lba && first.nblocks == second.nblocks;
        if first.op != Op::Compare || second.op != Op::Write || !same {
            self.abort_cmd(&first, NvmeStatus::INVALID_FIELD).await;
            self.abort_cmd(&second, NvmeStatus::FAILED_FUSED).await;
            return;
        }
        // take the lock (no await between the check and the set), then let running writes drain
        while self.fw.fused_hold.get() {
            sleep_ns(1000).await;
        }
        self.fw.fused_hold.set(true);
        struct Hold<'a>(&'a Cell<bool>);
        impl Drop for Hold<'_> {
            fn drop(&mut self) {
                self.0.set(false); // also on a power loss that drops the future
            }
        }
        let _hold = Hold(&self.fw.fused_hold);
        while self.fw.wr_active.get() > 0 {
            sleep_ns(1000).await;
        }
        self.fw.fused_first.set(None);
        self.process(id, first).await;
        if self.fw.fused_first.take() == Some(Status::Success) {
            self.process(id, second).await;
        } else {
            self.abort_cmd(&second, NvmeStatus::FAILED_FUSED).await;
        }
    }

    /// Execute one command from doorbell to completion.
    async fn process(&self, id: usize, mut sqe: Sqe) {
        // Doorbell: the firmware notices the new SQ entry.
        sleep_until_ns(sqe.submit_ns + DOORBELL_NS).await;
        if self.fw.plp.failed() {
            self.abort_cmd(&sqe, NvmeStatus::INTERNAL_ERROR).await; // the power-fail signal was handled: no more I/O
            return;
        }
        self.led.kick();
        // Single core: dispatch is serialised.
        self.ps_wait_awake().await;
        self.rate_admit(&sqe).await;
        let start = now_ns().max(self.fw.busy_until.get()) + FW_FETCH_NS + self.thermal_penalty_ns();
        self.fw.busy_until.set(start);
        sleep_until_ns(start).await;
        // A Format NVM in progress holds off new I/O (checked and counted with no
        // await in between, so Format sees either "not started" or "in flight").
        while self.nvme.format_busy() || self.nvme.fwu.activating() {
            sleep_ns(1000).await;
        }
        self.fw.inflight.set(self.fw.inflight.get() + 1);
        self.fw.sub_inflight.set(self.fw.sub_inflight.get() + 1);
        self.ext_cmd_start(&sqe);

        if !crate::optional::io_opcode_enabled(sqe.op) {
            self.complete(&sqe, Status::Other(NvmeStatus::INVALID_OPCODE), now_ns()).await;
            return;
        }

        // While a Sanitize runs every command that touches media is rejected
        // (NVMe: Sanitize In Progress); nothing is read, written or cached.
        // (From 2.0 a Flush is allowed through when there is no volatile write cache.)
        if self.nvme.sanitize_blocks(sqe.op) {
            self.complete(&sqe, Status::SanitizeInProgress, now_ns()).await;
            return;
        }

        #[cfg(feature = "fdp")]
        if Ssd::is_io_mgmt_op(sqe.op) {
            let (s, t) = self.do_io_mgmt(id, &sqe).await;
            self.complete_r(&sqe, s, t, 0).await;
            return;
        }

        #[cfg(feature = "rsv")]
        let rsv_mark = self.rsv_mark();
        #[cfg(feature = "rsv")]
        {
            if Ssd::is_rsv_op(sqe.op) {
                let (s, t) = self.do_rsv(id, &sqe).await;
                self.complete_r(&sqe, s, t, 0).await;
                return;
            }
            if self.rsv_denies(&sqe) {
                self.complete(&sqe, Status::Other(NvmeStatus::RESERVATION_CONFLICT), now_ns()).await;
                return;
            }
        }
        if let Some(st) = self.ana_denies(&sqe) {
            self.complete(&sqe, Status::Other(st), now_ns()).await;
            return;
        }
        #[cfg(feature = "nswp")]
        if self.nswp_denies(&sqe) {
            self.complete(&sqe, Status::Other(NvmeStatus::NAMESPACE_WRITE_PROTECTED), now_ns()).await;
            return;
        }
        // a namespace of a command set that is not enabled (CC.CSS, FID 19h) is not there
        if self.nvme.version >= NvmeVersion::V2_0 && (2..=5).contains(&sqe.nsid) && crate::nvme::ns_csi(self.nvme.version, sqe.nsid).is_some() && self.ns_active_csi(sqe.nsid).is_none() {
            self.complete(&sqe, Status::Other(NvmeStatus::INVALID_NAMESPACE), now_ns()).await;
            return;
        }

        // the locks of the compute, SLM, KV and zoned namespaces cover their commands before anything is dispatched
        if (2..=5).contains(&sqe.nsid) && self.opal_io_denied(&sqe) {
            self.complete_r(&sqe, Status::Other(NvmeStatus::ACCESS_DENIED), now_ns(), 0).await;
            return;
        }

        #[cfg(feature = "cs")]
        if sqe.op == Op::Execute && sqe.nsid == crate::nvme::NSID_COMPUTE && self.nvme.version >= NvmeVersion::V2_0 {
            let (s, t, r) = self.do_execute(id, &sqe).await;
            if t != crate::compute::PARKED {
                self.complete_r(&sqe, s, t, r).await;
            } // else: the program ran; cs_task posts the completion when the engine is done
            return;
        }
        if sqe.op == Op::VendorIo {
            let (s, t, r) = self.do_vendor_io(id, &sqe).await;
            self.complete_r(&sqe, s, t, r).await;
            return;
        }

        // Computational Programs / Subsystem Local Memory commands.
        let zoned_io = cfg!(feature = "zns")
            && self.nvme.version >= NvmeVersion::V2_0
            && sqe.nsid == NSID_ZNS
            && matches!(sqe.op, Op::Read | Op::Write | Op::Flush | Op::Trim);
        if zoned_io || matches!(sqe.op, Op::Execute | Op::MemRead | Op::MemWrite | Op::MemFill | Op::MemCopy | Op::KvStore | Op::KvRetrieve | Op::KvDelete | Op::KvExist | Op::KvList | Op::ZoneAppend | Op::ZoneSend | Op::ZoneRecv) {
            let (s, t, r) = self.do_ext(id, &sqe).await;
            self.complete_r(&sqe, s, t, r).await;
            return;
        }

        if sqe.op == Op::Copy && self.nvme.version < NvmeVersion::V2_0 {
            self.complete(&sqe, Status::Other(NvmeStatus::INVALID_OPCODE), now_ns()).await; // Simple Copy is 2.0+
            return;
        }

        if self.stream_check(&sqe).is_err() {
            self.complete(&sqe, Status::InvalidField, now_ns()).await;
            return;
        }

        // NVM commands address the NVM namespace (Flush also accepts FFFFFFFFh).
        // The namespace must exist and be attached; its LBAs are offsets into the FTL's LBA space.
        let ns = match sqe.op {
            Op::Read | Op::Write | Op::Trim | Op::Dsm | Op::Flush | Op::WriteUncorrectable | Op::Compare | Op::WriteZeroes | Op::Verify | Op::Copy => self.ns_io(sqe.nsid),
            _ => None,
        };
        let bad_ns = match sqe.op {
            Op::Read | Op::Write | Op::Trim | Op::Dsm | Op::WriteUncorrectable | Op::Compare | Op::WriteZeroes | Op::Verify | Op::Copy => ns.is_none(),
            Op::Flush => ns.is_none() && sqe.nsid != NSID_ALL,
            _ => false,
        };
        let (ns_base, ns_size) = ns.map_or((0, LOGICAL_BLOCKS as u64), |e| (e.base, e.nsze));
        if bad_ns {
            self.complete_r(&sqe, Status::Other(NvmeStatus::INVALID_NAMESPACE), now_ns(), 0).await;
            return;
        }

        if self.opal_io_denied(&sqe) {
            self.complete_r(&sqe, Status::Other(NvmeStatus::ACCESS_DENIED), now_ns(), 0).await;
            return;
        }

        // Writes wait while a fused pair runs; the second half of the pair is the one that holds it
        struct WrActive<'a>(&'a Cell<u32>);
        impl Drop for WrActive<'_> {
            fn drop(&mut self) {
                self.0.set(self.0.get() - 1);
            }
        }
        let _wr = if sqe.fuse != 2 && matches!(sqe.op, Op::Write | Op::WriteZeroes | Op::WriteUncorrectable | Op::Trim | Op::Dsm | Op::Copy) {
            while self.fw.fused_hold.get() {
                sleep_ns(1000).await;
            }
            self.fw.wr_active.set(self.fw.wr_active.get() + 1);
            Some(WrActive(&self.fw.wr_active))
        } else {
            None
        };
        // Preempt and Abort: this host lost its registration while the command waited
        #[cfg(feature = "rsv")]
        if self.rsv_aborted(&sqe, rsv_mark) {
            self.complete(&sqe, Status::Other(NvmeStatus::ABORTED_PREEMPT), now_ns()).await;
            return;
        }
        let nb = sqe.nblocks as u64;
        let (status, t_complete) = match sqe.op {
            Op::Read | Op::Write => {
                if sqe.nblocks == 0
                    || sqe.nblocks as usize > MAX_XFER_BLOCKS
                    || sqe.lba + nb > ns_size
                {
                    (Status::InvalidField, 0)
                } else {
                    sqe.lba += ns_base;
                    let r = if sqe.op == Op::Read { self.do_read(id, &sqe).await } else { self.do_write(id, &sqe).await };
                    #[cfg(feature = "hmb")]
                    if matches!(r.0, Status::Success) {
                        self.hmb_io(sqe.op == Op::Write, sqe.lba, nb);
                    }
                    r
                }
            }
            Op::Compare if sqe.nblocks == 0 || sqe.nblocks as usize > MAX_XFER_BLOCKS || sqe.lba + nb > ns_size => (Status::InvalidField, 0),
            Op::WriteUncorrectable | Op::WriteZeroes | Op::Verify if sqe.nblocks == 0 || sqe.lba + nb > ns_size => (Status::InvalidField, 0),
            Op::Compare => {
                sqe.lba += ns_base;
                self.do_compare(id, &sqe).await
            }
            Op::Verify => {
                sqe.lba += ns_base;
                self.do_verify(id, &sqe).await
            }
            Op::WriteZeroes => {
                sqe.lba += ns_base;
                self.do_write_zeroes(&sqe).await
            }
            Op::WriteUncorrectable => {
                sqe.lba += ns_base;
                self.do_write_unc(&sqe).await
            }
            Op::Copy => {
                let mut s = sqe;
                let mut r = self.do_copy(id, &mut s, ns_base, ns_size).await;
                if Self::fua(&sqe) && matches!(r.0, Status::Success) {
                    r.1 = r.1.max(self.fua_durable(self.fw.wbuf_drain_time()).await); // the copy's own programs end by the time the buffer drains
                }
                sqe = s;
                r
            }
            Op::Trim => {
                if sqe.nblocks == 0 || sqe.lba + nb > ns_size {
                    (Status::InvalidField, 0)
                } else {
                    sqe.lba += ns_base;
                    self.fw.unpoison(sqe.lba, nb);
                    let mut ftl = self.ftl.lock().await;
                    for i in 0..nb {
                        ftl.trim((sqe.lba + i) as u32);
                    }
                    (Status::Success, now_ns() + nb * TRIM_PER_LBA_NS)
                }
            }
            Op::Dsm => {
                let mut s = sqe;
                let r = self.do_dsm(id, &mut s, ns_base, ns_size).await;
                sqe = s;
                r
            }
            Op::Flush => {
                // Barrier: wait for earlier writes' DMA (poll every 1 us) ...
                while self.fw.writes_in_flight.get() > 0 {
                    sleep_ns(1000).await;
                }
                // ... and for their NAND programs and the journal; with power-fail protection the cache is safe once the data is in it
                if self.fw.plp.enabled() {
                    (Status::Success, now_ns())
                } else {
                    let d = self.fw.subsystem_drain_time().max(now_ns()); // every controller's earlier writes, not only this one's
                    (Status::Success, self.ftl.lock().await.flush_meta(d).await.unwrap_or(d))
                }
            }
            // with feature `rsv` these were handled above
            Op::RsvRegister | Op::RsvReport | Op::RsvAcquire | Op::RsvRelease | Op::IoMgmtRecv | Op::IoMgmtSend => (Status::Other(NvmeStatus::INVALID_OPCODE), now_ns()),
            Op::Execute | Op::MemRead | Op::MemWrite | Op::MemFill | Op::MemCopy | Op::KvStore | Op::KvRetrieve | Op::KvDelete | Op::KvExist | Op::KvList | Op::ZoneAppend | Op::ZoneSend | Op::ZoneRecv | Op::VendorIo => unreachable!("handled above"),
        };
        if self.nvme.mig.tracking() && matches!(status, Status::Success) {
            match sqe.op {
                Op::Write | Op::WriteZeroes | Op::WriteUncorrectable | Op::Trim => self.nvme.mig.log(sqe.nsid, sqe.lba - ns_base, nb),
                Op::Copy => self.nvme.mig.log(sqe.nsid, sqe.lba, sqe.nblocks as u64),
                // Dataset Management logs each deallocated range itself (`do_dsm`)
                _ => {}
            }
        }
        // ... or while it ran: the host sees it aborted (media effects of a write that was already running are not undone)
        #[cfg(feature = "rsv")]
        let status = if matches!(status, Status::Success) && self.rsv_aborted(&sqe, rsv_mark) { Status::Other(NvmeStatus::ABORTED_PREEMPT) } else { status };
        self.complete(&sqe, status, t_complete).await;
    }

    // ---- READ ----------------------------------------------------------------

    async fn do_read(&self, id: usize, sqe: &Sqe) -> (Status, u64) {
        let n = sqe.nblocks as usize;
        let pages = match self.sqe_pages(sqe, n * PAGE_SIZE).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        let now = now_ns();
        let mut status = Status::Success;
        let mut ready: [Option<u64>; MAX_XFER_BLOCKS] = [None; MAX_XFER_BLOCKS];
        let dulbe = self.nvme.err.dulbe(sqe.nsid);
        let mut t_err = 0;
        {
            // each page goes through a bounce page: neither the media nor the controller DRAM is borrowed while the other works
            let mut page = self.fw.page_take();
            #[allow(clippy::needless_range_loop)] // `i` also gives the LBA and the buffer offset
            for i in 0..n {
                let lba = sqe.lba as u32 + i as u32;
                let off = self.buf_off(id) + i * PAGE_SIZE;
                if self.fw.poison.borrow().contains(lba) {
                    status = Status::MediaError; // Write Uncorrectable: nothing to send
                } else if dulbe && !self.ftl.lock().await.is_mapped(lba) {
                    // Error Recovery DULBE: deallocated or never written blocks are an error, not zeros
                    if status == Status::Success {
                        status = Status::Other(NvmeStatus::DEALLOCATED_OR_UNWRITTEN);
                    }
                } else if !Self::fua(sqe) && self.fw.wbuf_hit(lba, now) {
                    // Still in the write cache: DRAM hit.
                    self.ftl.lock().await.peek(lba, &mut page).await;
                    self.mem.borrow_mut().dev[off..off + PAGE_SIZE].copy_from_slice(&page);
                    ready[i] = Some(now + BUF_HIT_NS);
                } else {
                    let (r, res) = self.ftl.lock().await.read(lba, &mut page, now).await;
                    self.mem.borrow_mut().dev[off..off + PAGE_SIZE].copy_from_slice(&page);
                    if res.is_err() {
                        status = Status::MediaError; // uncorrectable: nothing to send
                        t_err = now + self.nvme.err.recovery_ns(sqe.nsid); // the controller tried to recover it first (RRL, TLER)
                    } else {
                        ready[i] = Some(r);
                    }
                }
            }
            self.fw.page_give(page);
        }
        let fmt = self.ns_fmt(sqe.nsid);
        if fmt.ms() > 0 && status == Status::Success {
            status = self.pi_read_finish(id, sqe, fmt); // PI checks, metadata to MPTR
        }
        // All pages proceed concurrently; each waits for its NAND data, then
        // queues on the D2H channel.
        let pages: [_; MAX_XFER_BLOCKS] =
            core::array::from_fn(|i| self.read_page(id, &pages, i, ready[i]));
        for ok in join_array(pages).await {
            if !ok {
                status = Status::DmaError;
            }
        }
        (status, t_err)
    }

    /// Deliver page `i` once it is ready.  `None` = nothing to do.
    async fn read_page(&self, id: usize, pages: &PageList, i: usize, ready: Option<u64>) -> bool {
        let t = match ready {
            Some(t) => t,
            None => return true,
        };
        sleep_until_ns(t).await;
        let d = pages.descs_out(i * PAGE_SIZE, PAGE_SIZE, self.buf_dev(id) + (i * PAGE_SIZE) as u64);
        self.dma.transfer(DMA_CH_D2H, &d).await.is_ok()
    }

    // ---- FUA -----------------------------------------------------------------

    /// Force Unit Access (CDW12 bit 30 of Read, Write, Write Zeroes and Copy).  A write with FUA completes only when its data is on the media and the
    /// mapping that finds it again is durable (the journal is flushed), as a Flush right behind it would; with power-fail protection the cache is
    /// already safe and nothing is waited for.  A read with FUA does not take the data from the write cache.
    /// Commands that waited for durability because of FUA (none with power-fail protection).
    pub fn fua_waits(&self) -> u64 {
        self.fw.fua_waits.get()
    }

    pub(crate) fn fua(sqe: &Sqe) -> bool {
        sqe.cdw[12] & CDW12_FUA != 0
    }

    /// The time a write whose NAND programs end at `programs_done` is durable.
    pub(crate) async fn fua_durable(&self, programs_done: u64) -> u64 {
        let now = now_ns();
        if self.fw.plp.enabled() {
            return now;
        }
        let d = programs_done.max(now);
        let t = self.ftl.lock().await.flush_meta(d).await.unwrap_or(d);
        self.fw.fua_waits.set(self.fw.fua_waits.get() + 1);
        t.max(d)
    }

    // ---- WRITE ---------------------------------------------------------------

    async fn do_write(&self, id: usize, sqe: &Sqe) -> (Status, u64) {
        let n = sqe.nblocks as usize;
        let pages = match self.sqe_pages(sqe, n * PAGE_SIZE).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        self.fw.writes_in_flight.set(self.fw.writes_in_flight.get() + 1);

        // Scatter-gather chain, host -> staging buffer: one descriptor per LBA
        // (more if a block straddles two non-adjacent host pages).
        let descs: DescChain = (0..n)
            .flat_map(|i| pages.descs_in(i * PAGE_SIZE, PAGE_SIZE, self.buf_dev(id) + (i * PAGE_SIZE) as u64))
            .collect();
        let r = self.dma.transfer(DMA_CH_H2D, &descs).await;

        // DMA complete: the data is in controller DRAM.  Buffer it and program.
        let now = now_ns();
        let mut t_ok = now;
        let mut status = Status::Success;
        let mut md_out = false;
        if r.is_err() {
            status = Status::DmaError;
        } else {
            // Volatile Write Cache feature: with the cache disabled the command
            // completes only after the NAND program finishes (write-through).
            // Write Atomicity Normal: with DN set the blocks are stored one at a time with a gap in between,
            // so other commands (and a power loss) can see part of the write.  Otherwise the whole command is
            // stored in one step without yielding: atomic for every other command and for power loss.
            let fua = Self::fua(sqe);
            let mut prog_done = 0u64; // when the last of this command's programs ends
            let (write_cache, tearing) = {
                let f = self.nvme.features.borrow();
                (f.vwc, f.write_atomicity_dn && n > 1)
            };
            let fmt = self.ns_fmt(sqe.nsid);
            if fmt.ms() > 0 {
                match self.pi_write_prepare(id, sqe, fmt) {
                    Ok(()) => md_out = true,
                    Err(s) => status = s, // PI check failed or no metadata: nothing is stored
                }
            }
            #[cfg(feature = "fdp")]
            let place = self.fdp_place(sqe);
            // An atomic multi-block write keeps the media for its whole run and tags its pages as one group, so that a power loss
            // leaves all of it or none of it (mount drops a group with a page missing).
            let mut held = if !tearing && n > 1 && status == Status::Success {
                let mut g = self.ftl.lock().await;
                g.begin_group(n);
                Some(g)
            } else {
                None
            };
            for i in 0..if status == Status::Success { n } else { 0 } {
                if tearing && i > 0 {
                    sleep_ns(NONATOMIC_GAP_NS).await;
                }
                let now = now_ns();
                let (s, issue) = {
                    let wbuf = self.fw.wbuf.borrow();
                    let s = wbuf_pick(&wbuf);
                    (s, now.max(wbuf[s].free_at)) // back-pressure
                };
                let lba = sqe.lba as u32 + i as u32;
                let off = self.buf_off(id) + i * PAGE_SIZE;
                let mut page = self.fw.page_take();
                page.copy_from_slice(&self.mem.borrow().dev[off..off + PAGE_SIZE]);
                let w = {
                    let mut owned;
                    let ftl = match held.as_mut() {
                        Some(g) => g,
                        None => {
                            owned = self.ftl.lock().await;
                            &mut owned
                        }
                    };
                    #[cfg(feature = "fdp")]
                    let w = match &place {
                        Some(p) => ftl.write_ruh(lba, &page, issue, p.ruh, p.first_die, p.ndies).await,
                        None => ftl.write(lba, &page, issue).await,
                    };
                    #[cfg(not(feature = "fdp"))]
                    let w = ftl.write(lba, &page, issue).await;
                    w
                };
                self.fw.page_give(page);
                match w {
                    Ok(done) => {
                        let mut wbuf = self.fw.wbuf.borrow_mut();
                        wbuf[s].free_at = done; // slot busy until NAND program ends
                        self.fw.note_prog(done);
                        wbuf[s].lba = Some(lba);
                        t_ok = t_ok.max(issue); // host sees completion once buffered
                        prog_done = prog_done.max(done);
                        if !write_cache {
                            t_ok = t_ok.max(done); // write-through
                        }
                    }
                    Err(_) => status = Status::NoSpace,
                }
            }
            if let Some(mut g) = held.take() {
                g.end_group();
            }
            if fua && status == Status::Success {
                t_ok = t_ok.max(self.fua_durable(prog_done).await);
            }
        }
        if status == Status::Success {
            self.fw.unpoison(sqe.lba, n as u64);
            if md_out {
                self.md_commit(id, sqe.lba, n, self.ns_fmt(sqe.nsid));
            }
        }
        self.fw.writes_in_flight.set(self.fw.writes_in_flight.get() - 1);
        (status, t_ok)
    }

    // ---- completion ------------------------------------------------------------

    /// Post the completion (the "interrupt"), update stats, kick background work.
    async fn complete(&self, sqe: &Sqe, status: Status, t_complete: u64) {
        self.complete_r(sqe, status, t_complete, 0).await
    }

    /// `complete` with a command specific result (CQE DW0-1).
    pub(crate) async fn complete_r(&self, sqe: &Sqe, status: Status, t_complete: u64, result: u64) {
        if sqe.fuse == 1 {
            self.fw.fused_first.set(Some(status)); // the second half of the pair depends on it
        }
        sleep_until_ns(now_ns().max(t_complete) + FW_COMPLETE_NS + self.ext_delay_ns()).await;
        let now = now_ns();
        let lat = now - sqe.submit_ns;
        self.ext_cmd_done(sqe, status, now);

        {
            let mut st = self.fw.stats.borrow_mut();
            let bytes = sqe.nblocks as u64 * PAGE_SIZE as u64;
            let kind = match sqe.op {
                Op::Read => {
                    st.reads += 1;
                    st.bytes_read += bytes;
                    Some(0)
                }
                Op::Write => {
                    st.writes += 1;
                    st.bytes_written += bytes;
                    Some(1)
                }
                Op::Flush => {
                    st.flushes += 1;
                    None
                }
                Op::Trim | Op::Dsm => {
                    st.trims += 1;
                    None
                }
                Op::Execute | Op::MemRead | Op::MemWrite | Op::MemFill | Op::MemCopy | Op::KvStore | Op::KvRetrieve | Op::KvDelete | Op::KvExist | Op::KvList | Op::ZoneAppend | Op::ZoneSend | Op::ZoneRecv | Op::VendorIo | Op::WriteUncorrectable | Op::Compare | Op::WriteZeroes | Op::Verify | Op::Copy | Op::RsvRegister | Op::RsvReport | Op::RsvAcquire | Op::RsvRelease | Op::IoMgmtRecv | Op::IoMgmtSend => None,
            };
            if status != Status::Success {
                st.errors += 1;
            }
            if let Some(w) = kind {
                st.lat_hist[w][hist_idx(lat)] += 1;
                st.lat_sum[w] += lat;
                st.lat_cnt[w] += 1;
                st.lat_max[w] = st.lat_max[w].max(lat);
            }
        }

        self.fw.inflight.set(self.fw.inflight.get() - 1);
        self.fw.sub_inflight.set(self.fw.sub_inflight.get() - 1);
        self.nvme_account_io(sqe, status); // SMART counters, error log, health / async events
        self.deliver_completion(Cqe { cid: sqe.cid, status, latency_ns: lat, result }, sqe.submit_ns, sqe.qid);
        self.fw.bg.signal(()); // GC / WL / refresh if needed
    }

    // ---- background: GC, wear leveling, refresh --------------------------------

    pub async fn bg_task(&self) -> Infallible {
        loop {
            self.fw.bg.wait().await;
            self.fw.bg_busy.set(true);
            loop {
                let (needed, urgent) = {
                    let f = self.ftl.lock().await;
                    (f.bg_needed(), f.free_blocks() < GC_FREE_HIGH)
                };
                if !needed {
                    break;
                }
                // Non-urgent work (wear leveling, refresh) yields to host I/O.
                // GC is urgent once the pool drops below GC_FREE_HIGH: it then
                // runs concurrently with host traffic so blocking foreground
                // GC stays rare.
                if self.fw.inflight.get() > 0 && !urgent {
                    sleep_ns(BG_POLL_NS).await;
                    continue;
                }
                // A deterministic window or a no-operations power state holds the non-urgent work off (`quiesce` is not
                // blocked while it waits).
                if !urgent && self.bg_deferred() {
                    self.fw.bg_busy.set(false);
                    sleep_ns(Self::bg_hold_poll_ns()).await;
                    self.fw.bg_busy.set(true);
                    continue;
                }
                let now = now_ns();
                let res = self.ftl.lock().await.background(now).await;
                match res {
                    Some(done) => {
                        // Pacing: while the pool is low issue the next job right
                        // away (per-die NAND queues give the back-pressure);
                        // otherwise wait for this job to finish.
                        let low = self.ftl.lock().await.free_blocks() < GC_FREE_HIGH;
                        let next = if low { now + 1000 } else { done };
                        sleep_until_ns(next.max(now + 1)).await;
                    }
                    None => break,
                }
            }
            self.fw.bg_busy.set(false);
        }
    }

    /// Wait until the drive is idle: no command in flight, background work
    /// finished (the equivalent of draining the event queue in the std port).
    pub async fn quiesce(&self) {
        loop {
            let idle = self.fw.inflight.get() == 0
                && self.host.outstanding() == 0
                && !self.fw.bg_busy.get()
                && !self.fw.bg.signaled();
            if idle {
                return;
            }
            sleep_ns(10_000).await;
        }
    }
}

// Shell command log and the `inject delay` fault (see the extended commands in `console/shell.rs`): inert without `shell`.
#[cfg(not(feature = "shell"))]
impl Ssd {
    #[inline(always)]
    pub(crate) fn ext_cmd_start(&self, _sqe: &Sqe) {}
    #[inline(always)]
    pub(crate) fn ext_cmd_done(&self, _sqe: &Sqe, _status: Status, _now: u64) {}
    #[inline(always)]
    pub(crate) fn ext_admin_done(&self, _cmd: &crate::nvme::AdminCmd, _status: NvmeStatus) {}
    #[inline(always)]
    pub(crate) fn ext_delay_ns(&self) -> u64 {
        0
    }
}
