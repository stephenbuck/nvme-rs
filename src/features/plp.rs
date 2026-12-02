//! Power-fail protection (PLP): what the controller does when the board signals that power is about to go.
//!
//! A drive with **hold-up** hardware (capacitors) gets a power-fail signal some time before its rails collapse.  [`Ssd::power_fail`] is
//! the firmware's reaction to that signal, and the shell command `powerfail` raises it:
//!
//! 1. new I/O commands are refused from now on (admin commands still run);
//! 2. writes whose data transfer was under way are given the chance to reach the write buffer;
//! 3. the programs in the write buffer are allowed to finish: the hold-up energy pays for them;
//! 4. the TRIM journal is written (`Media::flush_meta`), so deallocations survive;
//! 5. if all that fit into the hold-up **budget** the shutdown counts as clean (no unsafe-shutdown increment at the next power-up),
//!    otherwise the power is gone at the end of the budget and whatever was still being programmed is torn (the flash model does that to
//!    the programs in flight when the drive is power-cycled).
//!
//! **Cache policy.**  With PLP the volatile write cache is protected, so a **Flush** command only waits for the data to be in the cache and
//! returns at once; without PLP it waits for the programs to finish *and* writes the journal.  PLP is **off by default**: the drive then
//! behaves as before (a cached write acknowledged to the host can be lost by a power cut until a Flush or the shutdown notification has
//! completed, which the specification allows for a volatile write cache).  The Volatile Write Cache feature (06h) still applies: with the
//! cache disabled every write completes only after its program has finished.
//!
//! Limits: the hold-up budget is a time, not an energy model (no power draw per operation, no capacitor droop); the controller does not
//! shed load (it keeps all dies running); there is no signal from real hardware here, only [`Ssd::power_fail`] (a board crate calls it
//! from the power-fail interrupt's task).

use core::cell::Cell;

use crate::config::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns, sleep_until_ns};

/// Default hold-up time: 20 ms (a few capacitors on a client drive; enterprise drives have more).
pub const DEFAULT_BUDGET_NS: u64 = 20_000_000;

/// What the last power-fail signal did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlpReport {
    /// The drive has hold-up hardware (otherwise nothing could be done).
    pub plp: bool,
    /// When the signal arrived.
    pub at_ns: u64,
    pub budget_ns: u64,
    /// Time the write buffer needed to empty (programs still running at the signal).
    pub drain_ns: u64,
    /// Time the journal write took after that.
    pub meta_ns: u64,
    /// TRIM records the journal page carried.
    pub journal_records: u32,
    /// Everything fit into the budget: the shutdown is clean.
    pub in_budget: bool,
}

pub struct PlpState {
    enabled: Cell<bool>,
    budget_ns: Cell<u64>,
    failed: Cell<bool>,
    clean: Cell<bool>,
    last: Cell<Option<PlpReport>>,
    signals: Cell<u32>,
}

impl PlpState {
    pub fn new() -> Self {
        PlpState { enabled: Cell::new(false), budget_ns: Cell::new(DEFAULT_BUDGET_NS), failed: Cell::new(false), clean: Cell::new(false), last: Cell::new(None), signals: Cell::new(0) }
    }
    /// New I/O is refused (a power-fail signal was handled).
    pub(crate) fn failed(&self) -> bool {
        self.failed.get()
    }
    pub(crate) fn enabled(&self) -> bool {
        self.enabled.get()
    }
    /// The last power-fail handling stayed within the budget: no unsafe shutdown at the next power-up.
    pub(crate) fn clean(&self) -> bool {
        self.clean.get()
    }
}

impl Default for PlpState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// Declare that the drive has hold-up hardware (`true`) or not.
    pub fn set_plp(&self, on: bool) {
        self.fw.plp.enabled.set(on);
    }

    pub fn plp_enabled(&self) -> bool {
        self.fw.plp.enabled.get()
    }

    /// The hold-up time the capacitors give after the signal.
    pub fn set_plp_budget_ns(&self, ns: u64) {
        self.fw.plp.budget_ns.set(ns);
    }

    pub fn plp_budget_ns(&self) -> u64 {
        self.fw.plp.budget_ns.get()
    }

    /// A power-fail signal was handled: the controller refuses I/O until power is cycled.
    pub fn plp_failed(&self) -> bool {
        self.fw.plp.failed.get()
    }

    /// What the last signal did, and how many arrived.
    pub fn plp_report(&self) -> (Option<PlpReport>, u32) {
        (self.fw.plp.last.get(), self.fw.plp.signals.get())
    }

    /// The power-fail signal (module comment).  Returns when the hold-up sequence is over; the caller (a board's power-fail task, the shell,
    /// a test) then lets the power go, which in the simulator is dropping the firmware future and `Ssd::power_cycle`.  A second signal
    /// returns the first one's report.
    pub async fn power_fail(&self) -> PlpReport {
        let st = &self.fw.plp;
        if st.failed.get() {
            return st.last.get().expect("failed implies a report");
        }
        st.failed.set(true); // from this instant new I/O commands are refused
        st.signals.set(st.signals.get() + 1);
        let t0 = now_ns();
        let budget = st.budget_ns.get();
        if !st.enabled.get() {
            // no hold-up hardware: the power goes with the signal
            let r = PlpReport { plp: false, at_ns: t0, budget_ns: 0, drain_ns: 0, meta_ns: 0, journal_records: 0, in_budget: false };
            st.last.set(Some(r));
            return r;
        }
        let deadline = t0 + budget;
        // 2. writes whose data is still on its way to the buffer
        while self.fw.writes_in_flight.get() > 0 && now_ns() < deadline {
            sleep_ns(1000).await;
        }
        let dma_done = self.fw.writes_in_flight.get() == 0;
        // 3. the buffered programs finish
        let drained = self.fw.wbuf_drain_time().max(now_ns());
        // 4. the journal, after the data it describes
        let (end, records) = {
            let mut f = self.ftl.lock().await;
            let records = f.meta_stats().journal_pending;
            let end = f.flush_meta(drained).await.unwrap_or(drained);
            (end, records)
        };
        let in_budget = dma_done && end <= deadline;
        // the energy lasts until the work is done or the budget ends, whichever comes first
        sleep_until_ns(end.min(deadline)).await;
        let r = PlpReport { plp: true, at_ns: t0, budget_ns: budget, drain_ns: drained.saturating_sub(t0), meta_ns: end.saturating_sub(drained), journal_records: records, in_budget };
        st.clean.set(in_budget);
        st.last.set(Some(r));
        r
    }
}

const _: () = assert!(DEFAULT_BUDGET_NS > T_PROG_NS);
