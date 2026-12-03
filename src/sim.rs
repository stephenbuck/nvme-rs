//! Deterministic virtual-time driver for `embassy-time`, plus a tiny runner.
//!
//! Instead of real hardware timers, "now" is a counter that only moves when
//! every task is blocked: [`run`] polls the top-level future, and when it
//! cannot make progress it jumps the clock to the earliest pending timer.
//! That makes the emulation exactly repeatable and lets a 10-second workload
//! finish in milliseconds -- the same behaviour as the discrete-event queue of
//! the std port, but exercising the real async firmware.
//!
//! The clock is **thread-local**, so `cargo test`'s parallel threads each get
//! an independent simulation.  Requires feature `sim` (and `std`).
//!
//! [`run`] polls ONE root future (the firmware's core tasks live in it, via
//! `Ssd::drive`) and, next to it, a raw `embassy-executor` for tasks spawned
//! through [`spawner`] (supervised services, `#[embassy_executor::task]`
//! functions).  Both run on the same virtual clock: the clock moves only when
//! neither has work.

use std::boxed::Box;
use std::cell::RefCell;
use std::future::Future;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};
use std::vec::Vec;

use embassy_executor::raw;
use embassy_executor::Spawner;
use embassy_time_driver::Driver;

struct Alarm {
    at: u64,
    waker: Waker,
}

#[derive(Default)]
struct State {
    now: u64,
    alarms: Vec<Alarm>,
}

/// What the simulator did on this thread since the last [`reset_stats`]: a measure of what timers cost (`sim::stats()`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SimStats {
    /// Timer registrations in the future (`schedule_wake` calls that did not fire at once).
    pub alarms: u64,
    /// Clock jumps to the next alarm.
    pub jumps: u64,
    /// Polls of the root future.
    pub polls: u64,
}

std::thread_local! {
    static STATE: RefCell<State> = RefCell::new(State::default());
    static STATS: std::cell::Cell<SimStats> = const { std::cell::Cell::new(SimStats { alarms: 0, jumps: 0, polls: 0 }) };
    /// `run_realtime`: sleep for the virtual time a jump skips, so the clock follows the wall clock.
    static PACED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

// ---- file descriptors on the paced clock ------------------------------------------------------------------------------------

/// What [`fd_ready`] futures wait for: their file descriptors, polled by the paced clock in place of its sleep.
#[cfg(target_os = "linux")]
struct FdWait {
    id: u64,
    fds: Vec<libc::pollfd>,
    waker: Waker,
    fired: bool,
}

#[cfg(target_os = "linux")]
std::thread_local! {
    static FD_WAITS: RefCell<(u64, Vec<FdWait>)> = const { RefCell::new((0, Vec::new())) };
}

/// A future that is ready when one of `fds` is ready for its events (`libc::POLLIN`, `POLLOUT`), on [`run_realtime`]'s clock: while
/// every task waits, the clock waits in one `ppoll` over all such futures' descriptors instead of sleeping, so input is seen when it
/// arrives (the TCP bridge's sockets, vfio-user's doorbell eventfd).  The clock then moves on by the real time waited.  On the
/// virtual clock ([`run`]) the descriptors are never polled: select it against a timer.
#[cfg(target_os = "linux")]
pub fn fd_ready(fds: &[(std::os::fd::RawFd, i16)]) -> FdReady {
    FdReady { fds: fds.iter().map(|&(fd, events)| libc::pollfd { fd, events, revents: 0 }).collect(), id: None }
}

/// See [`fd_ready`].
#[cfg(target_os = "linux")]
#[derive(Debug)]
pub struct FdReady {
    fds: Vec<libc::pollfd>,
    id: Option<u64>,
}

#[cfg(target_os = "linux")]
impl Future for FdReady {
    type Output = ();
    fn poll(mut self: core::pin::Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        FD_WAITS.with(|w| {
            let (next, waits) = &mut *w.borrow_mut();
            if let Some(id) = self.id {
                if let Some(i) = waits.iter().position(|x| x.id == id) {
                    if waits[i].fired {
                        waits.swap_remove(i);
                        self.id = None;
                        return Poll::Ready(());
                    }
                    waits[i].waker.clone_from(cx.waker());
                    return Poll::Pending;
                }
            }
            *next += 1;
            let fds = core::mem::take(&mut self.fds);
            waits.push(FdWait { id: *next, fds, waker: cx.waker().clone(), fired: false });
            self.id = Some(*next);
            Poll::Pending
        })
    }
}

#[cfg(target_os = "linux")]
impl Drop for FdReady {
    fn drop(&mut self) {
        if let Some(id) = self.id {
            let _ = FD_WAITS.try_with(|w| w.borrow_mut().1.retain(|x| x.id != id));
        }
    }
}

/// Wait up to `us` microseconds of real time: in `ppoll` over the [`fd_ready`] descriptors, or a sleep.  `true` when a descriptor was
/// ready (its future is woken) before the time was up.
fn paced_wait(us: u64) -> bool {
    #[cfg(target_os = "linux")]
    {
        let mut all: Vec<libc::pollfd> = FD_WAITS.with(|w| w.borrow().1.iter().filter(|x| !x.fired).flat_map(|x| x.fds.iter().copied()).collect());
        if !all.is_empty() {
            // `us` is at most the 2 ms cap of `advance_to_next`
            let ts = libc::timespec { tv_sec: 0, tv_nsec: (us * 1000) as libc::c_long };
            // SAFETY: `all` is a live array of `all.len()` pollfds; the timeout is a valid timespec; no signal mask.
            let n = unsafe { libc::ppoll(all.as_mut_ptr(), all.len() as libc::nfds_t, &ts, core::ptr::null()) };
            if n <= 0 {
                return false;
            }
            let ready: Vec<_> = all.iter().filter(|p| p.revents != 0).map(|p| p.fd).collect();
            let woken: Vec<Waker> = FD_WAITS.with(|w| {
                let mut w = w.borrow_mut();
                w.1.iter_mut()
                    .filter(|x| !x.fired && x.fds.iter().any(|p| ready.contains(&p.fd)))
                    .map(|x| {
                        x.fired = true;
                        x.waker.clone()
                    })
                    .collect()
            });
            for wk in woken {
                wk.wake();
            }
            return true;
        }
    }
    std::thread::sleep(std::time::Duration::from_micros(us));
    false
}

struct SimDriver;

impl Driver for SimDriver {
    fn now(&self) -> u64 {
        STATE.with(|s| s.borrow().now)
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        let wake_now = STATE.with(|s| {
            let mut s = s.borrow_mut();
            if at <= s.now {
                return true;
            }
            STATS.with(|t| t.set(SimStats { alarms: t.get().alarms + 1, ..t.get() }));
            // Many timers share the top-level waker: one alarm per (time, waker).
            if !s.alarms.iter().any(|a| a.at == at && a.waker.will_wake(waker)) {
                s.alarms.push(Alarm { at, waker: waker.clone() });
            }
            false
        });
        if wake_now {
            waker.wake_by_ref();
        }
    }
}

embassy_time_driver::time_driver_impl!(static DRIVER: SimDriver = SimDriver);

/// Jump the clock to the earliest pending alarm and wake it.
/// Returns `false` if there are no alarms.
pub fn advance_to_next() -> bool {
    let Some((next, now)) = STATE.with(|s| {
        let s = s.borrow();
        s.alarms.iter().map(|a| a.at).min().map(|n| (n, s.now))
    }) else {
        return false;
    };
    STATS.with(|t| t.set(SimStats { jumps: t.get().jumps + 1, ..t.get() }));
    if PACED.with(core::cell::Cell::get) && next > now {
        // ticks are microseconds (embassy-time `tick-hz-1_000_000`); cap one wait so a far alarm cannot stall a socket.  The wait runs
        // outside the state's borrow: an idle wait wakes a task.
        let us = (next - now).min(2_000);
        let t0 = std::time::Instant::now();
        if paced_wait(us) {
            // input arrived: its waiter is woken, and the clock moves on by the time that really passed, not to the alarm
            let waited = u64::try_from(t0.elapsed().as_micros()).unwrap_or(u64::MAX).min(us);
            STATE.with(|s| s.borrow_mut().now += waited);
            return true;
        }
        if now + us < next {
            // woke early to look at the sockets: the alarm stays pending, wake whoever is polling
            let first = STATE.with(|s| {
                let mut s = s.borrow_mut();
                s.now += us;
                s.alarms.first().map(|a| a.waker.clone())
            });
            if let Some(w) = first {
                w.wake();
            }
            return true;
        }
    }
    let woken: Option<Vec<Waker>> = STATE.with(|s| {
        let mut s = s.borrow_mut();
        s.now = next;
        let mut ready = Vec::new();
        let mut i = 0;
        while i < s.alarms.len() {
            if s.alarms[i].at <= next {
                ready.push(s.alarms.remove(i).waker);
            } else {
                i += 1;
            }
        }
        Some(ready)
    });
    match woken {
        None => false,
        Some(ws) => {
            for w in ws {
                w.wake();
            }
            true
        }
    }
}

/// This thread's counters since the last [`reset_stats`].
pub fn stats() -> SimStats {
    STATS.with(core::cell::Cell::get)
}

/// Zero this thread's counters.
pub fn reset_stats() {
    STATS.with(|t| t.set(SimStats::default()));
}

/// Reset this thread's simulated clock to 0 and drop pending alarms.
pub fn reset() {
    STATE.with(|s| *s.borrow_mut() = State::default());
}

struct Flag(AtomicBool);

impl Wake for Flag {
    fn wake(self: Arc<Self>) {
        self.0.store(true, Ordering::SeqCst);
    }
    fn wake_by_ref(self: &Arc<Self>) {
        self.0.store(true, Ordering::SeqCst);
    }
}

/// The executor's pender: the executor has tasks to poll.  `context` is the run's `AtomicBool` (see [`run`]); the run loop polls
/// the executor when it is set.  Never polls from here (the executor forbids re-entrant polls).
#[export_name = "__pender"] // not `#[unsafe(..)]`: that form needs Rust 1.82, past the MSRV
fn sim_pender(context: *mut ()) {
    // SAFETY: `run` passes a pointer to a leaked `AtomicBool`, valid for the rest of the program.
    unsafe { &*(context as *const AtomicBool) }.store(true, Ordering::SeqCst);
}

std::thread_local! {
    /// The executor of the [`run`] in progress on this thread.
    static EXECUTOR: core::cell::Cell<Option<&'static raw::Executor>> = const { core::cell::Cell::new(None) };
}

/// A spawner for the executor of the [`run`] in progress on this thread: tasks spawned through it run on the virtual clock next to
/// the root future.  Panics outside [`run`].
pub fn spawner() -> Spawner {
    EXECUTOR.with(core::cell::Cell::get).expect("sim::spawner() called outside sim::run").spawner()
}

/// Drive `fut` to completion on virtual time.
///
/// Loop: poll the root future and the executor's queued tasks; if anything was woken meanwhile, poll again; otherwise every task
/// is blocked on a timer, so advance the clock to the next alarm.  Panics on deadlock (blocked with no timer pending).  Executor
/// tasks still running when `fut` completes are not polled again (stop them first, e.g. a supervisor's `teardown`).
pub fn run<F: Future>(fut: F) -> F::Output {
    let mut fut = core::pin::pin!(fut);
    let flag = Arc::new(Flag(AtomicBool::new(false)));
    let waker = Waker::from(flag.clone());
    let mut cx = Context::from_waker(&waker);
    // One executor per run, leaked: `raw::Executor::poll` needs `&'static self` (a few hundred bytes per run).
    let pend: &'static AtomicBool = Box::leak(Box::new(AtomicBool::new(false)));
    let exec: &'static raw::Executor = Box::leak(Box::new(raw::Executor::new(pend as *const AtomicBool as *mut ())));
    let outer = EXECUTOR.with(|e| e.replace(Some(exec)));
    let out = loop {
        flag.0.store(false, Ordering::SeqCst);
        STATS.with(|t| t.set(SimStats { polls: t.get().polls + 1, ..t.get() }));
        if let Poll::Ready(v) = fut.as_mut().poll(&mut cx) {
            break v;
        }
        if pend.swap(false, Ordering::SeqCst) {
            // SAFETY: only this loop polls `exec`, never re-entrantly (the pender only sets `pend`).
            unsafe { exec.poll() };
        }
        if flag.0.load(Ordering::SeqCst) || pend.load(Ordering::SeqCst) {
            continue; // progress was made (a wake happened): poll again
        }
        assert!(advance_to_next(), "simulation deadlock: all tasks blocked and no timers pending");
    };
    EXECUTOR.with(|e| e.set(outer));
    // Futures are dropped when this function returns; forget their alarms.
    STATE.with(|s| s.borrow_mut().alarms.clear());
    out
}

/// Like [`run`], but the virtual clock follows the wall clock: when every task waits on a timer the thread sleeps for the time the
/// jump skips (at most 2 ms at once, then the tasks are polled again so they can look at sockets).  For a standalone server that
/// real hosts connect to; tests keep using [`run`].
pub fn run_realtime<F: Future>(fut: F) -> F::Output {
    PACED.with(|p| p.set(true));
    let out = run(fut);
    PACED.with(|p| p.set(false));
    out
}
