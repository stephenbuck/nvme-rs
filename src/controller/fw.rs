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
//! Commands run concurrently on the worker tasks; the executor orders their steps.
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
use crate::nvme::{NvmeStatus, NvmeVersion, NSID_ALL};
use crate::ns::NsKind;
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

/// Log-linear latency histogram index: 8 sub-buckets per power of two (so a bucket's bounds are within 12.5% of each other).
pub(crate) fn hist_idx(v: u64) -> usize {
    if v < 8 {
        return v as usize;
    }
    let msb = 63 - v.leading_zeros() as usize;
    let sub = ((v >> (msb - 3)) & 7) as usize;
    (((msb - 2) << 3) | sub).min(LAT_BUCKETS - 1)
}

/// The lowest value of bucket `i` of [`hist_idx`].
pub(crate) fn hist_lower(i: usize) -> u64 {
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
    #[must_use]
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
    #[must_use]
    pub fn latency_pct_ns(&self, write: bool, pct: u64) -> u64 {
        self.latency_permille_ns(write, pct * 10)
    }

    /// Latency at `permille` / 1000 (999 = 99.9th percentile) in ns.
    #[must_use]
    pub fn latency_permille_ns(&self, write: bool, permille: u64) -> u64 {
        let w = usize::from(write);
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

pub struct FwState {
    /// Submission queue (host -> dispatcher).
    /// Ids of idle workers.
    pub(crate) free_ctx: Channel<Rm, usize, SSD_NUM_CTX>,
    /// Command hand-off to each worker.
    pub(crate) ctx_cmd: [Signal<Rm, Sqe>; SSD_NUM_CTX],
    /// Free bounce pages for media operations: a page being read from / programmed to the media is not borrowed from controller DRAM while the operation waits.
    pub(crate) pages: RefCell<Vec<Vec<u8>>>,
    /// The Simple Copy staging area is shared by all workers: one copy at a time.
    pub(crate) copy_gate: crate::media::Gate,
    pub(crate) inflight: Cell<usize>,
    /// The subsystem's view (`subsystem.rs`): commands in flight everywhere.
    pub(crate) sub_inflight: Rc<Cell<usize>>,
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

impl core::fmt::Debug for FwState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("FwState").finish_non_exhaustive()
    }
}

impl FwState {
    pub fn new(sub: &crate::subsystem::Subsystem) -> Self {
        let fw = FwState {
            free_ctx: Channel::new(),
            ctx_cmd: core::array::from_fn(|_| Signal::new()),
            // one bounce page per worker up front, room to hold more: the data path takes and gives them back without allocating
            pages: RefCell::new({
                let mut v = Vec::with_capacity(4 * SSD_NUM_CTX);
                v.extend((0..SSD_NUM_CTX).map(|_| alloc::vec![0u8; PAGE_SIZE]));
                v
            }),
            copy_gate: crate::media::Gate::new(),
            inflight: Cell::new(0),
            sub_inflight: sub.io_inflight.clone(),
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

/// The status of a failed media access: a block whose key is locked (feature `encryption`) is Access Denied, on a read as on a write;
/// anything else is `otherwise`.
fn ftl_status(e: crate::ftl::FtlError, otherwise: Status) -> Status {
    if e == crate::ftl::FtlError::Locked { Status::Other(NvmeStatus::ACCESS_DENIED) } else { otherwise }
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
        if self.fw.plp.failed() {
            self.abort_cmd(&sqe, NvmeStatus::INTERNAL_ERROR).await; // the power-fail signal was handled: no more I/O
            return;
        }
        self.led.kick();
        self.ps_wait_awake().await;
        #[cfg(feature = "ratelimit")]
        self.rate_admit(&sqe).await;
        self.thermal_note_command();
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

        {
            let (n, c, clean) = self.nvme.san_ns.get();
            if clean && n == sqe.nsid && sqe.op.writes_user_data() {
                self.nvme.san_ns.set((n, c, false)); // Namespace Data Erased no longer holds
                self.nvme.san_ns_gen.set(self.nvme.san_ns_gen.get().wrapping_add(1)); // and it leaves the completed list (7Fh)
            }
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
        // what the NSID holds: the namespaces of the other command sets take their own paths
        // (looked up once here and handed down)
        let kind = self.ns_kind(sqe.nsid);
        let other = kind.is_some_and(|k| !k.has_lbas());
        // a namespace of a command set that is not enabled (CC.CSS, FID 19h) is not there
        if self.nvme.version >= NvmeVersion::V2_0 && other && self.ns_active_csi_of(sqe.nsid, kind).is_none() {
            self.complete(&sqe, Status::Other(NvmeStatus::INVALID_NAMESPACE), now_ns()).await;
            return;
        }

        // the locks of the compute, SLM, KV and zoned namespaces cover their commands before anything is dispatched
        if other && self.opal_io_denied(&sqe, kind) {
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
            && kind == Some(NsKind::Zoned)
            && matches!(sqe.op, Op::Read | Op::Write | Op::Flush | Op::Trim);
        // Flush is one of the key-value namespace's commands too (KV 1.3 Figure 5)
        // and of the memory namespace, where it has no effect (SLM 1.2 section 2.1.3)
        let kv_flush = sqe.op == Op::Flush
            && matches!(kind, Some(NsKind::Kv | NsKind::Memory | NsKind::Compute));
        if zoned_io || kv_flush || matches!(sqe.op, Op::Execute | Op::MemRead | Op::MemWrite | Op::MemFill | Op::MemCopy | Op::KvStore | Op::KvRetrieve | Op::KvDelete | Op::KvExist | Op::KvList | Op::ZoneAppend | Op::ZoneSend | Op::ZoneRecv) {
            let (s, t, r) = self.do_ext(id, &sqe, kind).await;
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

        if self.opal_io_denied(&sqe, kind) {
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
        let nb = u64::from(sqe.nblocks);
        let (status, t_complete) = match sqe.op {
            Op::Read | Op::Write => {
                if sqe.nblocks == 0
                    || sqe.nblocks as usize > MAX_XFER_BLOCKS
                    || sqe.lba + nb > ns_size
                    || !self.xfer_fits(&sqe)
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
            Op::Compare if sqe.nblocks == 0 || sqe.nblocks as usize > MAX_XFER_BLOCKS || sqe.lba + nb > ns_size || !self.xfer_fits(&sqe) => (Status::InvalidField, 0),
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
                    r.1 = r.1.max(self.fua_durable().await); // the copy's own programs are done: make the mapping durable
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
                    (Status::Success, now_ns())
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
                // ... the programs are done when a write completes; what is left is the journal (nothing with power-fail protection)
                if !self.fw.plp.enabled() {
                    let _ = self.ftl.lock().await.flush_meta().await;
                }
                (Status::Success, now_ns())
            }
            // with feature `rsv` these were handled above
            Op::RsvRegister | Op::RsvReport | Op::RsvAcquire | Op::RsvRelease | Op::IoMgmtRecv | Op::IoMgmtSend => (Status::Other(NvmeStatus::INVALID_OPCODE), now_ns()),
            Op::Execute | Op::MemRead | Op::MemWrite | Op::MemFill | Op::MemCopy | Op::KvStore | Op::KvRetrieve | Op::KvDelete | Op::KvExist | Op::KvList | Op::ZoneAppend | Op::ZoneSend | Op::ZoneRecv | Op::VendorIo => unreachable!("handled above"),
        };
        if self.nvme.mig.tracking() && matches!(status, Status::Success) {
            match sqe.op {
                Op::Write | Op::WriteZeroes | Op::WriteUncorrectable | Op::Trim => self.nvme.mig.log(sqe.nsid, sqe.lba - ns_base, nb),
                Op::Copy => self.nvme.mig.log(sqe.nsid, sqe.lba, u64::from(sqe.nblocks)),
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

    /// Whether the data buffer of a Read, Write or Compare stays within MDTS (with extended LBAs it holds the metadata too).
    pub(crate) fn xfer_fits(&self, sqe: &Sqe) -> bool {
        sqe.nblocks as usize * self.ns_fmt(sqe.nsid).stride(sqe.cdw[12]) <= MAX_XFER_BLOCKS * PAGE_SIZE
    }

    /// Bus address of the scratch page of worker `id` (where a command's metadata is gathered).
    pub(crate) fn scratch_dev(id: usize) -> u64 {
        DEV_DRAM_BASE + scratch_off(id) as u64
    }

    async fn do_read(&self, id: usize, sqe: &Sqe) -> (Status, u64) {
        let n = sqe.nblocks as usize;
        let fmt = self.ns_fmt(sqe.nsid);
        // extended LBAs: each block's metadata follows its data in the host buffer
        let (stride, xms) = (fmt.stride(sqe.cdw[12]), fmt.xfer_ms(sqe.cdw[12]));
        let pages = match self.sqe_pages(sqe, n * stride).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        let now = now_ns();
        let mut status = Status::Success;
        let mut ready: [Option<u64>; MAX_XFER_BLOCKS] = [None; MAX_XFER_BLOCKS];
        let dulbe = self.nvme.err.dulbe(sqe.nsid);
        let mut t_err = 0;
        let ms = fmt.ms();
        // each block's metadata into the scratch page at `i * ms`: what the media stored with it, or blank
        let put_md = |i: usize, got: &[u8], k: usize| {
            if ms > 0 {
                let o = scratch_off(id) + i * ms;
                crate::pi::md_from_media(fmt, got, k, &mut self.mem.borrow_mut().dev[o..o + ms]);
            }
        };
        {
            // each page goes through a bounce page: neither the media nor the controller DRAM is borrowed while the other works
            let mut page = self.fw.page_take();
            #[allow(clippy::needless_range_loop)] // `i` also gives the LBA and the buffer offset
            for i in 0..n {
                let lba = sqe.lba as u32 + i as u32;
                let off = self.buf_off(id) + i * PAGE_SIZE;
                #[cfg(feature = "opal-mbr")]
                if self.opal_mbr_fill(sqe.nsid, u64::from(lba) - self.ns_io(sqe.nsid).map_or(0, |e| e.base), &mut page) {
                    // TCG Opal MBR shadow: the pre-boot image instead of the media
                    self.mem.borrow_mut().dev[off..off + PAGE_SIZE].copy_from_slice(&page);
                    put_md(i, &[], 0);
                    ready[i] = Some(now);
                    continue;
                }
                if self.fw.poison.borrow().contains(lba) {
                    status = Status::MediaError; // Write Uncorrectable: nothing to send
                } else if dulbe && !self.ftl.lock().await.is_mapped(lba) {
                    // Error Recovery DULBE: deallocated or never written blocks are an error, not zeros
                    if status == Status::Success {
                        status = Status::Other(NvmeStatus::DEALLOCATED_OR_UNWRITTEN);
                    }
                } else {
                    let mut md = [0u8; crate::pi::MD_MAX];
                    let (res, k) = {
                        let mut m = self.ftl.lock().await;
                        let res = m.read(lba, &mut page).await;
                        let k = if ms > 0 && res.is_ok() { m.read_md(lba, &mut md) } else { 0 }; // under the same lock: the page has not moved
                        (res, k)
                    };
                    self.mem.borrow_mut().dev[off..off + PAGE_SIZE].copy_from_slice(&page);
                    put_md(i, &md, k);
                    if let Err(e) = res {
                        // nothing to send: uncorrectable, or (encryption) a sealed range whose key no password has opened
                        status = ftl_status(e, Status::MediaError);
                        t_err = now;
                    } else {
                        ready[i] = Some(now);
                    }
                }
            }
            self.fw.page_give(page);
        }
        if fmt.ms() > 0 && status == Status::Success {
            status = self.pi_read_finish(id, sqe, fmt); // PI checks, metadata to MPTR (or the scratch page)
        }
        self.ext_phase(sqe, CmdPhase::Media);
        // All pages proceed concurrently; each waits for its NAND data, then
        // queues on the D2H channel.
        let pages: [_; MAX_XFER_BLOCKS] =
            core::array::from_fn(|i| self.read_page(id, &pages, i, ready[i], stride, xms));
        for ok in join_array(pages).await {
            if !ok {
                status = Status::DmaError;
            }
        }
        self.ext_phase(sqe, CmdPhase::DataOut);
        (status, t_err)
    }

    /// Deliver page `i` once it is ready.  `None` = nothing to do.
    /// The block's data goes to `i * stride` of the host buffer; with extended LBAs (`xms` > 0) its metadata, from the scratch page,
    /// right after it.
    async fn read_page(&self, id: usize, pages: &PageList, i: usize, ready: Option<u64>, stride: usize, xms: usize) -> bool {
        let Some(t) = ready else {
            return true;
        };
        sleep_until_ns(t).await;
        let d = pages.descs_out(i * stride, PAGE_SIZE, self.buf_dev(id) + (i * PAGE_SIZE) as u64);
        if self.dma.transfer(DMA_CH_D2H, &d).await.is_err() {
            return false;
        }
        xms == 0 || self.dma.transfer(DMA_CH_D2H, &pages.descs_out(i * stride + PAGE_SIZE, xms, Self::scratch_dev(id) + (i * xms) as u64)).await.is_ok()
    }

    // ---- FUA -----------------------------------------------------------------

    /// Force Unit Access (CDW12 bit 30 of Read, Write, Write Zeroes and Copy).  A write with FUA completes only when its data is on the media and the
    /// mapping that finds it again is durable (the journal is flushed), as a Flush right behind it would; with power-fail protection the cache is
    /// already safe and nothing is waited for.
    /// Commands that waited for durability because of FUA (none with power-fail protection).
    pub fn fua_waits(&self) -> u64 {
        self.fw.fua_waits.get()
    }

    pub(crate) fn fua(sqe: &Sqe) -> bool {
        sqe.cdw[12] & CDW12_FUA != 0
    }

    /// Make a write whose programs are done durable (flush the journal); the time it is.
    pub(crate) async fn fua_durable(&self) -> u64 {
        if !self.fw.plp.enabled() {
            let _ = self.ftl.lock().await.flush_meta().await;
            self.fw.fua_waits.set(self.fw.fua_waits.get() + 1);
        }
        now_ns()
    }

    // ---- WRITE ---------------------------------------------------------------

    async fn do_write(&self, id: usize, sqe: &Sqe) -> (Status, u64) {
        let n = sqe.nblocks as usize;
        let fmt = self.ns_fmt(sqe.nsid);
        let (stride, xms) = (fmt.stride(sqe.cdw[12]), fmt.xfer_ms(sqe.cdw[12]));
        let pages = match self.sqe_pages(sqe, n * stride).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        self.fw.writes_in_flight.set(self.fw.writes_in_flight.get() + 1);

        // Scatter-gather chain, host -> staging buffer: one descriptor per LBA
        // (more if a block straddles two non-adjacent host pages).
        let descs: DescChain = (0..n)
            .flat_map(|i| pages.descs_in(i * stride, PAGE_SIZE, self.buf_dev(id) + (i * PAGE_SIZE) as u64))
            .collect();
        let mut r = self.dma.transfer(DMA_CH_H2D, &descs).await;
        if r.is_ok() && xms > 0 {
            // extended LBAs: the metadata after each block's data, gathered into the scratch page (a chain of its own)
            let md: DescChain = (0..n).flat_map(|i| pages.descs_in(i * stride + PAGE_SIZE, xms, Self::scratch_dev(id) + (i * xms) as u64)).collect();
            r = self.dma.transfer(DMA_CH_H2D, &md).await;
        }
        self.ext_phase(sqe, CmdPhase::DataIn);

        // DMA complete: the data is in controller DRAM.  Buffer it and program.
        let now = now_ns();
        let mut t_ok = now;
        let mut status = Status::Success;
        let mut md_out = false;
        if r.is_err() {
            status = Status::DmaError;
        } else {
            // The data is programmed before the command completes, with or without the Volatile Write Cache feature.
            // Write Atomicity Normal: with DN set the blocks are stored one at a time with a gap in between,
            // so other commands (and a power loss) can see part of the write.  Otherwise the whole command is
            // stored in one step without yielding: atomic for every other command and for power loss.
            let fua = Self::fua(sqe);
            let tearing = self.nvme.features.borrow().write_atomicity_dn && n > 1;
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
                    self.let_others_in().await; // block by block: other commands (and a power loss) come in between
                }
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
                    if md_out {
                        // the block's metadata (left in the scratch page by `pi_write_prepare`) goes into the same program
                        let ms = fmt.ms();
                        let o = scratch_off(id) + i * ms;
                        ftl.md_next_write(&self.mem.borrow().dev[o..o + ms]);
                    }
                    #[cfg(feature = "fdp")]
                    let w = match &place {
                        Some(p) => ftl.write_ruh(lba, &page, p.ruh, p.first_die, p.ndies).await,
                        None => ftl.write(lba, &page).await,
                    };
                    #[cfg(not(feature = "fdp"))]
                    let w = ftl.write(lba, &page).await;
                    w
                };
                self.fw.page_give(page);
                if let Err(e) = w {
                    status = ftl_status(e, Status::NoSpace);
                }
            }
            if let Some(mut g) = held.take() {
                g.end_group();
            }
            self.ext_phase(sqe, CmdPhase::Media);
            if fua && status == Status::Success {
                t_ok = t_ok.max(self.fua_durable().await);
            }
        }
        if status == Status::Success {
            self.fw.unpoison(sqe.lba, n as u64);
        }
        self.fw.writes_in_flight.set(self.fw.writes_in_flight.get() - 1);
        (status, t_ok)
    }

    /// Between two blocks of a non-atomic write (Write Atomicity Normal DN = 1): wait until another command has used the media, or no other
    /// command is in flight, so what runs concurrently does see the write half stored.  Bounded, for a command that never reaches the media.
    async fn let_others_in(&self) {
        let g0 = self.ftl.grants();
        for _ in 0..1024 {
            embassy_futures::yield_now().await;
            if self.ftl.grants() != g0 || self.fw.sub_inflight.get() <= 1 {
                return;
            }
        }
    }

    // ---- completion ------------------------------------------------------------

    /// Post the completion (the "interrupt"), update stats, kick background work.
    async fn complete(&self, sqe: &Sqe, status: Status, t_complete: u64) {
        self.complete_r(sqe, status, t_complete, 0).await;
    }

    /// `complete` with a command specific result (CQE DW0-1).
    pub(crate) async fn complete_r(&self, sqe: &Sqe, status: Status, t_complete: u64, result: u64) {
        if sqe.fuse == 1 {
            self.fw.fused_first.set(Some(status)); // the second half of the pair depends on it
        }
        sleep_until_ns(now_ns().max(t_complete) + self.ext_delay_ns()).await; // the shell's `delay` holds completions back
        let now = now_ns();
        let lat = now - sqe.submit_ns;
        self.ext_cmd_done(sqe, status, now);

        {
            let mut st = self.fw.stats.borrow_mut();
            let bytes = u64::from(sqe.nblocks) * PAGE_SIZE as u64;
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
                    (f.bg_needed(), f.free_blocks() < f.gc_info().1)
                };
                if !needed {
                    break;
                }
                // Non-urgent work (wear leveling, refresh) yields to host I/O.
                // GC is urgent once the pool drops below the policy's background threshold: it then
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
                if !self.ftl.lock().await.background().await {
                    break;
                }
                embassy_futures::yield_now().await; // host commands get the media between jobs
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

/// Phases of an I/O command that the command trace times (feature `cmdtrace`), after its submission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CmdPhase {
    /// A worker took it (after arbitration, and any wait for a Format or a firmware activation).
    Start = 0,
    /// Its data is in controller memory (Write, Compare).
    DataIn = 1,
    /// The media work is done (programs issued; blocks read or checked).
    Media = 2,
    /// Its data is in host memory (Read).
    DataOut = 3,
}

// Command trace (`console/shell.rs`): the hooks compile to nothing without `cmdtrace` (they take no clock reading, so a call costs nothing).
#[cfg(not(feature = "cmdtrace"))]
impl Ssd {
    #[inline(always)]
    pub(crate) fn ext_cmd_start(&self, _sqe: &Sqe) {}
    #[inline(always)]
    pub(crate) fn ext_phase(&self, _sqe: &Sqe, _p: CmdPhase) {}
    #[inline(always)]
    pub(crate) fn ext_cmd_done(&self, _sqe: &Sqe, _status: Status, _now: u64) {}
    #[inline(always)]
    pub(crate) fn ext_admin_done(&self, _cmd: &crate::nvme::AdminCmd, _status: NvmeStatus) {}
}

// The `inject delay` fault of the shell: inert without `shell`.
#[cfg(not(feature = "shell"))]
impl Ssd {
    #[inline(always)]
    pub(crate) fn ext_delay_ns(&self) -> u64 {
        0
    }
}
