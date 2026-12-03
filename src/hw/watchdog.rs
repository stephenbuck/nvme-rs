//! Hardware watchdog supervision.
//!
//! [`Watchdog`] is the one-method trait a board implements for its watchdog peripheral (see the adapters in
//! `docs/WATCHDOG.md`: `embassy_stm32::wdg::IndependentWatchdog::pet`, `embassy_rp::watchdog::Watchdog::feed`).  The
//! peripheral is started by the board with its own timeout (typically 1-8 s); this module decides **when it may be fed**.
//!
//! **What is monitored.**  The firmware marks a command as being worked on while a worker (one per context) or the admin
//! task executes it (`Ssd::wd_busy`, a guard that clears itself on drop, also on cancellation).  A command that has been
//! in progress longer than `WD_CMD_LIMIT_NS` (default 10 s, `Ssd::watchdog_set_limit`) is *stuck*: a lost completion, a
//! deadlock or a wait that never ends.  Idle tasks are never counted: waiting for work is not a fault.  The feeder task
//! ([`Ssd::watchdog_task`]) wakes every `WD_PERIOD_NS` (100 ms) and feeds only if nothing is stuck; as soon as something is,
//! feeding stops and the hardware resets the chip when its timeout runs out (the stuck state is logged at `error`).
//! Because the feeder is an ordinary task, a scheduler that no longer runs tasks, or an executor that is wedged, stops the
//! feeding too.
//!
//! **Not covered.**  Services that are not commands (NOR flush, shell, ADC, LED) and a controller that is disabled (CC.EN = 0:
//! nothing is in progress, so the watchdog is fed).  Whether the hardware watchdog survives sleep or debug halt is a board
//! setting.  The reset reason is the board's to read (`Ssd::note_watchdog_reset` records it for `watchdog_stats`).
//!
//! [`SimWatchdog`] is a model for tests: a deadline that moves forward on every feed.

#[cfg(feature = "host")]
use alloc::rc::Rc;
use core::cell::Cell;
use core::convert::Infallible;

use crate::config::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns};

/// The watchdog peripheral, already started by the board.
pub trait Watchdog {
    /// Restart the countdown.
    fn feed(&mut self);
}

impl<T: Watchdog + ?Sized> Watchdog for &mut T {
    fn feed(&mut self) {
        (**self).feed();
    }
}

/// Slots: one per worker context, then the admin task.
pub const WD_SLOTS: usize = SSD_NUM_CTX + 1;
/// Slot of the admin task.
pub const WD_ADMIN: usize = SSD_NUM_CTX;

#[derive(Debug)]
pub struct WatchdogState {
    /// Start time of the command in progress in each slot (0 = idle; time 0 is shifted to 1).
    since: [Cell<u64>; WD_SLOTS],
    limit_ns: Cell<u64>,
    feeds: Cell<u32>,
    withheld: Cell<u32>,
    resets: Cell<u32>,
    /// The slot that was found stuck at the last check.
    stuck: Cell<Option<usize>>,
}

impl Default for WatchdogState {
    fn default() -> Self {
        Self::new()
    }
}

impl WatchdogState {
    #[must_use]
    pub fn new() -> Self {
        WatchdogState {
            since: [const { Cell::new(0) }; WD_SLOTS],
            limit_ns: Cell::new(WD_CMD_LIMIT_NS),
            feeds: Cell::new(0),
            withheld: Cell::new(0),
            resets: Cell::new(0),
            stuck: Cell::new(None),
        }
    }
}

/// Marks a command in progress until dropped.
#[derive(Debug)]
pub struct WdGuard<'a> {
    cell: &'a Cell<u64>,
}

impl Drop for WdGuard<'_> {
    fn drop(&mut self) {
        self.cell.set(0);
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WatchdogStats {
    /// Times the watchdog was fed / times a feed was withheld because something was stuck.
    pub feeds: u32,
    pub withheld: u32,
    /// Resets caused by the watchdog, as reported by the board at boot.
    pub resets: u32,
    /// Commands in progress right now.
    pub busy: u32,
    /// The slot that was stuck at the last check (a worker context, or `WD_ADMIN`).
    pub stuck: Option<usize>,
}

impl Ssd {
    /// Mark slot `slot` (a worker context `0..SSD_NUM_CTX`, or `WD_ADMIN`) busy until the guard is dropped; a board task that
    /// wants to be covered by the stuck-command check can use a slot of its own beyond `WD_SLOTS` only by extending the table.
    pub fn watchdog_busy(&self, slot: usize) -> WdGuard<'_> {
        let cell = &self.wd.since[slot];
        cell.set(now_ns().max(1));
        WdGuard { cell }
    }

    /// Change how long a command may be in progress before the watchdog stops being fed.
    pub fn watchdog_set_limit(&self, ns: u64) {
        self.wd.limit_ns.set(ns);
    }

    /// The first slot whose command has been in progress longer than the limit.
    pub fn watchdog_stuck(&self) -> Option<usize> {
        let (now, limit) = (now_ns(), self.wd.limit_ns.get());
        self.wd.since.iter().position(|c| c.get() != 0 && now.saturating_sub(c.get()) > limit)
    }

    /// One feeder decision: feed unless something is stuck.  Returns whether it fed.
    pub fn watchdog_check<W: Watchdog>(&self, wd: &mut W) -> bool {
        self.watchdog_check_gated(wd, true)
    }

    /// [`watchdog_check`](Self::watchdog_check) with an extra condition (`gate_ok`, e.g. every supervised service beating).
    pub fn watchdog_check_gated<W: Watchdog>(&self, wd: &mut W, gate_ok: bool) -> bool {
        let stuck = self.watchdog_stuck();
        if stuck != self.wd.stuck.get() {
            if let Some(s) = stuck {
                error!("watchdog: command stuck in slot {} (limit {} ms), feeding stops", s, self.wd.limit_ns.get() / 1_000_000);
            } else {
                info!("watchdog: nothing stuck any more, feeding again");
            }
        }
        self.wd.stuck.set(stuck);
        if stuck.is_some() || !gate_ok {
            self.wd.withheld.set(self.wd.withheld.get() + 1);
            false
        } else {
            wd.feed();
            self.wd.feeds.set(self.wd.feeds.get() + 1);
            true
        }
    }

    /// Feed `wd` every `WD_PERIOD_NS` while the firmware is making progress (see the module docs).  Feeds once at start.
    pub async fn watchdog_task<W: Watchdog>(&self, mut wd: W) -> Infallible {
        wd.feed();
        loop {
            sleep_ns(WD_PERIOD_NS).await;
            self.watchdog_check(&mut wd);
        }
    }

    /// [`watchdog_task`](Self::watchdog_task) that also needs `gate()` to hold at every check, e.g.
    /// `|| supervisor.all_fresh()` so that a supervised service that stopped beating also stops the feeding.
    pub async fn watchdog_task_gated<W: Watchdog>(&self, mut wd: W, mut gate: impl FnMut() -> bool) -> Infallible {
        wd.feed();
        loop {
            sleep_ns(WD_PERIOD_NS).await;
            let ok = gate();
            self.watchdog_check_gated(&mut wd, ok);
        }
    }

    /// The board found that the last reset was caused by the watchdog (e.g. from the reset-reason register).
    pub fn note_watchdog_reset(&self) {
        self.wd.resets.set(self.wd.resets.get() + 1);
        warn!("previous reset was caused by the watchdog");
    }

    pub fn watchdog_stats(&self) -> WatchdogStats {
        WatchdogStats {
            feeds: self.wd.feeds.get(),
            withheld: self.wd.withheld.get(),
            resets: self.wd.resets.get(),
            busy: self.wd.since.iter().filter(|c| c.get() != 0).count() as u32,
            stuck: self.wd.stuck.get(),
        }
    }
}

// ---- simulated watchdog -------------------------------------------------------------------------------------

#[cfg(feature = "host")]
struct SimInner {
    timeout_ns: u64,
    last: Cell<u64>,
    feeds: Cell<u32>,
    expired_at: Cell<Option<u64>>,
}

#[cfg(feature = "host")]
/// A watchdog for tests and simulation.  Clones share state; one is given to the feeder, another kept to look at.
#[derive(Clone)]
pub struct SimWatchdog(Rc<SimInner>);

#[cfg(feature = "host")]
impl core::fmt::Debug for SimWatchdog {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SimWatchdog").finish_non_exhaustive()
    }
}

#[cfg(feature = "host")]
impl SimWatchdog {
    /// Started now: it expires `timeout_ns` after the last feed.
    #[must_use]
    pub fn new(timeout_ns: u64) -> Self {
        SimWatchdog(Rc::new(SimInner { timeout_ns, last: Cell::new(now_ns()), feeds: Cell::new(0), expired_at: Cell::new(None) }))
    }

    fn update(&self) {
        let i = &self.0;
        if i.expired_at.get().is_none() && now_ns() > i.last.get() + i.timeout_ns {
            i.expired_at.set(Some(i.last.get() + i.timeout_ns));
        }
    }

    #[must_use]
    pub fn feeds(&self) -> u32 {
        self.0.feeds.get()
    }

    /// Time at which it ran out (the chip would have reset then), if it has.  Sticky.
    #[must_use]
    pub fn expired_at(&self) -> Option<u64> {
        self.update();
        self.0.expired_at.get()
    }
}

#[cfg(feature = "host")]
impl Watchdog for SimWatchdog {
    fn feed(&mut self) {
        self.update(); // a late feed does not undo an expiry
        self.0.last.set(now_ns());
        self.0.feeds.set(self.0.feeds.get() + 1);
    }
}
