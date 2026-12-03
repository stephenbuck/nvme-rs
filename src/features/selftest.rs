//! Device Self-test (admin opcode 14h) and the Device Self-test log page (LID 06h).
//!
//! * `STC` (CDW10 3:0): 1 = short, 2 = extended, Fh = abort the running test. NSID = FFFFFFFFh tests the whole controller,
//!   a valid attached NSID only that namespace.  One test at a time (DSTO = 1); a second Start returns *Device Self-test in
//!   Progress*, a Start during a Sanitize *Sanitize in Progress*.  Stopping a test that is not running is a no-op.
//! * **Short test**: three segments: (1) the temperature sensor reads below the critical temperature, (2) NOR
//!   persistence works (a flush) when NOR is attached, (3) a read-verify of `SELFTEST_SAMPLE` evenly spread blocks of each namespace.
//! * **Extended test**: segments 1 and 2, then a read-verify of **every mapped block** of each namespace, in batches of 16 that
//!   each take the media once (host commands get it between batches).  EDSTT in Identify reports 1 minute.
//! * A block counts as bad when a read cannot return it: Write Uncorrectable marked it, or the ECC gave up.  The test then
//!   ends with status 7 (*completed, segment failed*), the segment number and the failing NSID / LBA / SCT / SC.
//! * The test is **aborted** (and recorded) by: the Abort STC (status 1), a controller reset (2), deleting the namespace
//!   under test (3), Format NVM (4), and by starting a Sanitize (1).  A power cycle loses it silently.
//! * The log (564 bytes): byte 0 current operation (0 none, 1 short, 2 extended), byte 1 percent complete (6:0), then up to 20
//!   result entries of 28 bytes from byte 4, newest first.  The results are kept in RAM: **a power cycle clears them**.
//!
//! Host API: [`Ssd::self_test_start`], [`Ssd::self_test_abort`], [`Ssd::self_test_log`]; tests can park the runner between steps with
//! [`Ssd::self_test_hold`].

use crate::types::SmallVec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::convert::Infallible;

use embassy_sync::signal::Signal;

use crate::config::*;
use crate::fw::Rm;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;

pub const STC_SHORT: u8 = 1;
pub const STC_EXTENDED: u8 = 2;
pub const STC_ABORT: u8 = 0xF;

/// Device Self-test Status (result byte 0, bits 7:4).
pub const DST_OK: u8 = 0;
pub const DST_ABORT_CMD: u8 = 1;
pub const DST_ABORT_RESET: u8 = 2;
pub const DST_ABORT_NS_REMOVED: u8 = 3;
pub const DST_ABORT_FORMAT: u8 = 4;
pub const DST_FATAL: u8 = 5;
pub const DST_FAILED_UNKNOWN_SEGMENT: u8 = 6;
pub const DST_FAILED_SEGMENT: u8 = 7;
pub const DST_UNUSED: u8 = 0xF;

const RESULTS: usize = 20;

#[derive(Clone, Copy)]
struct Run {
    id: u32,
    code: u8,
    nsid: u32,
}

/// One entry of the Device Self-test log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SelfTestResult {
    /// Device Self-test Status (`DST_*`).
    pub status: u8,
    /// 1 short, 2 extended.
    pub code: u8,
    /// Segment that failed (status 7).
    pub segment: u8,
    pub nsid: Option<u32>,
    pub flba: Option<u64>,
    pub sct: Option<u8>,
    pub sc: Option<u8>,
    pub power_on_hours: u64,
}

/// The Device Self-test log page.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SelfTestLog {
    /// 0 none, 1 short, 2 extended.
    pub current: u8,
    pub percent: u8,
    pub results: Vec<SelfTestResult>,
}

pub struct StState {
    run: Cell<Option<Run>>,
    next_id: Cell<u32>,
    pct: Cell<u8>,
    results: RefCell<Vec<SelfTestResult>>,
    kick: Signal<Rm, ()>,
    /// Test hook ([`Ssd::self_test_hold`]): steps the runner may still take (`None`: no limit).
    hold: Cell<Option<u32>>,
    release: Signal<Rm, ()>,
}

impl core::fmt::Debug for StState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("StState").finish_non_exhaustive()
    }
}

impl StState {
    #[must_use]
    pub fn new() -> Self {
        StState { run: Cell::new(None), next_id: Cell::new(1), pct: Cell::new(0), results: RefCell::new(Vec::with_capacity(RESULTS)), kick: Signal::new(), hold: Cell::new(None), release: Signal::new() }
    }
}

impl Default for StState {
    fn default() -> Self {
        Self::new()
    }
}

/// Identify EDSTT, in minutes: 1, the least a drive may report (the scan takes far less).
#[must_use]
pub fn extended_test_minutes() -> u16 {
    1
}

/// Parse the Device Self-test log page.
#[must_use]
pub fn parse_self_test_log(b: &[u8]) -> SelfTestLog {
    let mut results = Vec::new();
    for i in 0..RESULTS {
        let e = &b[4 + 28 * i..4 + 28 * (i + 1)];
        if e[0] >> 4 == DST_UNUSED {
            continue;
        }
        let valid = e[2];
        results.push(SelfTestResult {
            status: e[0] >> 4,
            code: e[0] & 0xF,
            segment: e[1],
            nsid: (valid & 1 != 0).then(|| get_u32(e, 12)),
            flba: (valid & 2 != 0).then(|| get_u64(e, 16)),
            sct: (valid & 4 != 0).then(|| e[24]),
            sc: (valid & 8 != 0).then(|| e[25]),
            power_on_hours: get_u64(e, 4),
        });
    }
    SelfTestLog { current: b[0] & 0xF, percent: b[1] & 0x7F, results }
}

impl Ssd {
    /// Self-test log page contents.
    pub(crate) fn self_test_into(&self, out: &mut [u8]) -> usize {
        let b = &mut out[..564];
        if let Some(r) = self.st.run.get() {
            b[0] = r.code;
            b[1] = self.st.pct.get().min(100);
        }
        for i in 0..RESULTS {
            b[4 + 28 * i] = DST_UNUSED << 4;
        }
        for (i, r) in self.st.results.borrow().iter().enumerate().take(RESULTS) {
            let e = 4 + 28 * i;
            b[e] = (r.status << 4) | (r.code & 0xF);
            b[e + 1] = r.segment;
            b[e + 2] = u8::from(r.nsid.is_some()) | u8::from(r.flba.is_some()) << 1 | u8::from(r.sct.is_some()) << 2 | u8::from(r.sc.is_some()) << 3;
            put_u64(b, e + 4, r.power_on_hours);
            put_u32(b, e + 12, r.nsid.unwrap_or(0));
            put_u64(b, e + 16, r.flba.unwrap_or(0));
            b[e + 24] = r.sct.unwrap_or(0);
            b[e + 25] = r.sc.unwrap_or(0);
        }
        564
    }

    fn st_record(&self, status: u8, code: u8, segment: u8, nsid: Option<u32>, flba: Option<u64>, st: Option<NvmeStatus>) {
        let r = SelfTestResult {
            status,
            code,
            segment,
            nsid,
            flba,
            sct: st.map(|s| s.sct),
            sc: st.map(|s| s.sc),
            power_on_hours: now_ns() / 3_600_000_000_000,
        };
        self.trace_fmt(format_args!("self-test code {code} ended with status {status} segment {segment}"));
        let mut l = self.st.results.borrow_mut();
        if l.len() == RESULTS {
            l.pop(); // the oldest result makes room (the Vec is reserved for exactly RESULTS entries)
        }
        l.insert(0, r);
    }

    /// Abort the running test (if any) and record why.
    pub(crate) fn selftest_abort(&self, status: u8) {
        if let Some(r) = self.st.run.take() {
            self.st_record(status, r.code, 0, None, None, None);
            self.st.pct.set(0);
        }
    }

    /// Format NVM aborts a running test.
    pub(crate) fn selftest_abort_format(&self) {
        self.selftest_abort(DST_ABORT_FORMAT);
    }

    /// The namespace under test is going away.
    pub(crate) fn selftest_ns_removed(&self, nsid: u32) {
        if let Some(r) = self.st.run.get() {
            if r.nsid == NSID_ALL || r.nsid == nsid {
                self.selftest_abort(DST_ABORT_NS_REMOVED);
            }
        }
    }

    pub(crate) fn admin_selftest(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let stc = (cmd.cdw10 & 0xF) as u8;
        match stc {
            STC_ABORT => {
                self.selftest_abort(DST_ABORT_CMD);
                (NvmeStatus::SUCCESS, 0)
            }
            STC_SHORT | STC_EXTENDED => {
                if self.nvme.sanitize_active() {
                    return (NvmeStatus::SANITIZE_IN_PROGRESS, 0);
                }
                if self.st.run.get().is_some() {
                    return (NvmeStatus::SELF_TEST_IN_PROGRESS, 0);
                }
                if cmd.nsid != NSID_ALL && self.ns_io(cmd.nsid).is_none() {
                    return (NvmeStatus::INVALID_NAMESPACE, 0);
                }
                let id = self.st.next_id.get();
                self.st.next_id.set(id + 1);
                self.st.pct.set(0);
                self.st.run.set(Some(Run { id, code: stc, nsid: cmd.nsid }));
                self.st.kick.signal(());
                (NvmeStatus::SUCCESS, 0)
            }
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    /// Firmware task: runs the tests.
    pub async fn selftest_task(&self) -> Infallible {
        loop {
            self.st.kick.wait().await;
            if let Some(r) = self.st.run.get() {
                self.run_selftest(r).await;
            }
        }
    }

    fn st_alive(&self, r: Run) -> bool {
        self.st.run.get().is_some_and(|c| c.id == r.id)
    }

    /// Finish the test `r` (unless something aborted it meanwhile).
    fn st_finish(&self, r: Run, status: u8, segment: u8, nsid: Option<u32>, flba: Option<u64>, st: Option<NvmeStatus>) {
        if self.st_alive(r) {
            self.st.run.set(None);
            self.st.pct.set(0);
            self.st_record(status, r.code, segment, nsid, flba, st);
        }
    }

    /// A step of the runner: the start of a segment or of a batch of blocks.  Waits while [`Ssd::self_test_hold`] holds it.
    async fn st_step(&self) {
        loop {
            match self.st.hold.get() {
                None => return,
                Some(0) => self.st.release.wait().await,
                Some(n) => {
                    self.st.hold.set(Some(n - 1));
                    return;
                }
            }
        }
    }

    /// Test hook: let the running self-test take `steps` more steps (a segment, or a batch of up to 16 blocks of the media segment), then
    /// park it until the next call; `None` lets it run freely (the default).  A test can so be caught in progress, aborted, or stepped.
    pub fn self_test_hold(&self, steps: Option<u32>) {
        self.st.hold.set(steps);
        self.st.release.signal(());
    }

    async fn run_selftest(&self, r: Run) {
        // segment 1: temperature sensor
        self.st_step().await;
        if !self.st_alive(r) {
            return;
        }
        if self.temperature_k() >= TEMP_CRIT_K {
            return self.st_finish(r, DST_FAILED_SEGMENT, 1, None, None, Some(NvmeStatus::INTERNAL_ERROR));
        }
        self.st.pct.set(5);
        // segment 2: NOR persistence
        if self.nor.attached() && self.nor_sync().await.is_err() {
            return self.st_finish(r, DST_FAILED_SEGMENT, 2, None, None, Some(NvmeStatus::INTERNAL_ERROR));
        }
        self.st_step().await;
        if !self.st_alive(r) {
            return;
        }
        self.st.pct.set(10);
        // segment 3: media
        let spaces: SmallVec<(u32, u64, u64), 4> = [NSID, NS_DYN_FIRST, NS_DYN_FIRST + 1, NS_DYN_FIRST + 2]
            .into_iter()
            .filter(|&n| r.nsid == NSID_ALL || r.nsid == n)
            .filter_map(|n| self.ns_io(n).map(|e| (n, e.base, e.nsze)))
            .fold(SmallVec::new(), |mut v, x| {
                v.push(x);
                v
            });
        let extended = r.code == STC_EXTENDED;
        let total: u64 = spaces.iter().map(|s| if extended { s.2 } else { (SELFTEST_SAMPLE as u64).min(s.2) }).sum::<u64>().max(1);
        let mut done = 0u64;
        for &(nsid, base, nsze) in &spaces {
            let mut rel = 0u64;
            let count = if extended { nsze } else { (SELFTEST_SAMPLE as u64).min(nsze) };
            let stride = if extended { 1 } else { (nsze / count.max(1)).max(1) };
            while rel / stride < count && rel < nsze {
                // each batch reads its blocks into a PRP pool page (held only while reading, not while waiting)
                let page = self.prp.acquire().await;
                let po = page.dev_off();
                let now = now_ns();
                let mut n = 0u64;
                while n < 16 && rel < nsze && rel / stride < count {
                    let lba = (base + rel) as u32;
                    let stored = self.fw.poison.borrow().contains(lba) || self.ftl.lock().await.is_mapped(lba);
                    if stored && self.media_block_dev(lba, now, po).await.is_err() {
                        return self.st_finish(r, DST_FAILED_SEGMENT, 3, Some(nsid), Some(rel), Some(NvmeStatus::UNRECOVERED_READ));
                    }
                    rel += stride;
                    n += 1;
                }
                done += n;
                drop(page);
                self.st_step().await;
                if !self.st_alive(r) {
                    return;
                }
                self.st.pct.set((10 + done * 89 / total).min(99) as u8);
            }
        }
        self.st_finish(r, DST_OK, 0, None, None, None);
    }

    // ---- host API ------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    /// Start a short or extended self-test of the whole controller (`nsid = None`) or one namespace.
    pub async fn self_test_start(&self, extended: bool, nsid: Option<u32>) -> NvmeStatus {
        let cmd = AdminCmd::device_self_test(nsid.unwrap_or(NSID_ALL), if extended { STC_EXTENDED } else { STC_SHORT });
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    pub async fn self_test_abort(&self) -> NvmeStatus {
        self.admin(AdminCmd::device_self_test(NSID_ALL, STC_ABORT)).await.status
    }

    pub async fn self_test_log(&self) -> Result<SelfTestLog, NvmeStatus> {
        Ok(parse_self_test_log(&self.get_log_page(LID_SELF_TEST, 564, true).await?))
    }
}
