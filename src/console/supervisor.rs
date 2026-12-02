//! Service supervision: start the optional firmware services (NOR persistence, ADC sensing, LEDs, watchdog; the shell registers itself as a service from `shell.rs`) in
//! dependency order, stop them in reverse order with an acknowledgement and a timeout, and report their
//! state (`tasks` in the shell).
//!
//! **Relation to `embassy-supervisor`.**  That crate (0.15 when this was last updated; the first version here followed 0.4) provides a compile-time task graph
//! (`supervisor_graph!`), `Supervisor::run(spawner)` over `embassy-executor` tasks, `Terminate` / `Pause` /
//! `OnDemand` modes, `run_cancellable_acked`, readiness and elastic pools.  It cannot be used from this crate
//! as built here: there is no network (nothing could be compiled against it), it needs `embassy-executor` and
//! statics, and this crate's tests run on a single-future virtual-time runner.  This module therefore
//! re-implements the *lifecycle model* with the same vocabulary:
//!
//! | here | `embassy-supervisor` |
//! |---|---|
//! | [`Service`], [`Supervisor::new`] (validated at runtime) | `supervisor_graph!` (validated at compile time) |
//! | [`Mode::Terminate` / `Pause` / `OnDemand`] | same |
//! | [`NodeCtl::run_cancellable`] | `TaskNode::run_cancellable` |
//! | [`NodeCtl::ack_paused`], [`NodeCtl::wait_resume`] | `ack_dropped` / `wait_resume` |
//! | [`NodeCtl::mark_ready`], `Service::wait_ready` | `readiness` feature |
//! | [`NodeCtl::clear_ready`] | `clear_ready` |
//! | [`NodeCtl::beat`] / `ticks_since_beat` / `is_stale`, [`Service::beat_timeout`], [`Supervisor::stale_nodes`] / `all_fresh` | `liveness`, `liveness-monitor` (`beat_timeout:`, `GRAPH.stale_nodes()` / `all_fresh()`) |
//! | stop timeout → node dropped, [`NodeState::TimedOut`] | `ShutdownTimeout` |
//!
//! Not provided: elastic pools, other-executor spawning, control mailbox, task priorities (0.15), `run_with` run policies,
//! restart storms, breadcrumbs, `HealthEvent` streams (staleness is polled), panic handling (as in the
//! real crate, a panicking service is not restarted).  Services here are futures polled by one pump on the
//! caller's task, not separate executor tasks.  To run the same services under the real crate, write each
//! as a `task:` node whose body calls the same `Ssd` methods (`nor_boot` + `nor_service`, `adc_loop`,
//! `led_loop`, `shell_run`); that glue is not included because it could not be compiled here.
//!
//! The core firmware tasks (dispatcher, workers, DMA, admin, GC) are not nodes: they run inside
//! [`Ssd::drive`] and are the base everything else depends on.

use alloc::boxed::Box;
use alloc::rc::Rc;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::convert::Infallible;
use core::future::{poll_fn, Future};
use core::pin::Pin;
use core::task::{Poll, Waker};

use embassy_futures::select::{select, Either};
use embassy_sync::signal::Signal;

use crate::adc::{AdcChannel, AdcConfig};
use crate::config::*;
use crate::fw::Rm;
use crate::led::LedPin;
use crate::nor::{NorFlash, NorStore};
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Stopped by returning; started again from scratch.
    Terminate,
    /// On stop the service acknowledges and parks; resumed in place with its state.
    Pause,
    /// Not started at bring-up; started and stopped explicitly.
    OnDemand,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeState {
    Stopped,
    /// Started, waiting to call `mark_ready`.
    Starting,
    Running,
    Paused,
    /// Returned on its own.
    Exited,
    /// Did not acknowledge a stop in time and was dropped.
    TimedOut,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NodeStatus {
    pub name: &'static str,
    pub state: NodeState,
    pub mode: Mode,
    pub starts: u32,
    pub deps: Vec<&'static str>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GraphError {
    Duplicate(&'static str),
    UnknownDep { node: &'static str, dep: &'static str },
    Cycle,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControlError {
    UnknownNode,
    /// A dependency is not running.
    DependencyDown(&'static str),
    AlreadyRunning,
    NotRunning,
}

/// The service was asked to stop while it was waiting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Aborted;

/// Status published for `tasks` and [`Ssd::supervisor_status`].
pub struct SupState {
    nodes: RefCell<Vec<NodeStatus>>,
}

impl Default for SupState {
    fn default() -> Self {
        Self::new()
    }
}

impl SupState {
    pub fn new() -> Self {
        SupState { nodes: RefCell::new(Vec::new()) }
    }

    /// Visit every node without copying the list.
    pub fn for_each(&self, mut f: impl FnMut(&NodeStatus)) {
        for n in self.nodes.borrow().iter() {
            f(n);
        }
    }

    pub fn snapshot(&self) -> Vec<NodeStatus> {
        self.nodes.borrow().clone()
    }
}

/// What a service uses to cooperate with its supervisor.
pub struct NodeCtl {
    shutdown: Signal<Rm, ()>,
    acked: Signal<Rm, ()>,
    resume: Signal<Rm, ()>,
    ready: Signal<Rm, ()>,
    /// Time of the last heartbeat (set when the node is created, i.e. started).
    beat_ns: Cell<u64>,
}

impl NodeCtl {
    fn new() -> Self {
        NodeCtl { shutdown: Signal::new(), acked: Signal::new(), resume: Signal::new(), ready: Signal::new(), beat_ns: Cell::new(now_ns()) }
    }

    /// Completes when the supervisor asks this service to stop.
    pub async fn wait_shutdown(&self) {
        self.shutdown.wait().await
    }

    /// Run `f` until it finishes or a stop is requested.
    pub async fn run_cancellable<F: Future>(&self, f: F) -> Result<F::Output, Aborted> {
        match select(f, self.shutdown.wait()).await {
            Either::First(v) => Ok(v),
            Either::Second(()) => Err(Aborted),
        }
    }

    /// A `Pause` service tells the supervisor it has stopped working and is parking.
    pub fn ack_paused(&self) {
        self.acked.signal(());
    }

    /// Park until the supervisor resumes this service.
    pub async fn wait_resume(&self) {
        self.resume.wait().await
    }

    /// Dependents wait for this (for services declared with `wait_ready`).
    pub fn mark_ready(&self) {
        self.ready.signal(());
    }

    /// Withdraw readiness (`clear_ready` of the real crate's `readiness` feature); the next `mark_ready` sets it again.
    pub fn clear_ready(&self) {
        self.ready.reset();
    }

    /// Liveness heartbeat: call regularly from the service's loop (`beat` of the real crate's `liveness` feature).
    pub fn beat(&self) {
        self.beat_ns.set(now_ns());
    }

    /// Nanoseconds since the last [`beat`](Self::beat) (since the start, if there was none).
    pub fn ticks_since_beat(&self) -> u64 {
        now_ns().saturating_sub(self.beat_ns.get())
    }

    /// No heartbeat within `max_age_ns`.
    pub fn is_stale(&self, max_age_ns: u64) -> bool {
        self.ticks_since_beat() > max_age_ns
    }
}

type Fut<'a> = Pin<Box<dyn Future<Output = ()> + 'a>>;

/// One supervised service.
pub struct Service<'a> {
    name: &'static str,
    deps: Vec<&'static str>,
    mode: Mode,
    wait_ready: bool,
    /// Heartbeat deadline (`beat_timeout:` of the real crate); `None`: the node is not monitored.
    beat_timeout_ns: Option<u64>,
    make: Box<dyn Fn(Rc<NodeCtl>) -> Fut<'a> + 'a>,
}

impl<'a> Service<'a> {
    pub fn new(name: &'static str, mode: Mode, deps: &[&'static str], make: impl Fn(Rc<NodeCtl>) -> Fut<'a> + 'a) -> Self {
        Service { name, deps: deps.to_vec(), mode, wait_ready: false, beat_timeout_ns: None, make: Box::new(make) }
    }

    /// The service must call [`NodeCtl::beat`] at least every `ns` nanoseconds while it is up; otherwise it is *stale*
    /// ([`Supervisor::stale_nodes`]).  Report only: nothing is stopped or restarted.
    pub fn beat_timeout(mut self, ns: u64) -> Self {
        self.beat_timeout_ns = Some(ns);
        self
    }

    /// Dependents are started only after this service has called `mark_ready`.
    pub fn wait_ready(mut self) -> Self {
        self.wait_ready = true;
        self
    }
}

struct Slot<'a> {
    ctl: Rc<NodeCtl>,
    fut: Option<Fut<'a>>,
    state: NodeState,
    starts: u32,
    stopping: bool,
}

pub struct Supervisor<'a> {
    ssd: &'a Ssd,
    svc: Vec<Service<'a>>,
    order: Vec<usize>,
    slots: RefCell<Vec<Slot<'a>>>,
    waker: RefCell<Option<Waker>>,
    busy: Cell<bool>,
}

impl<'a> Supervisor<'a> {
    /// Validate the graph (duplicate names, unknown dependencies, cycles) and compute the start order.
    /// Independent services keep their declaration order.
    pub fn new(ssd: &'a Ssd, svc: Vec<Service<'a>>) -> Result<Self, GraphError> {
        for (i, s) in svc.iter().enumerate() {
            if svc[..i].iter().any(|o| o.name == s.name) {
                return Err(GraphError::Duplicate(s.name));
            }
        }
        let idx = |n: &str| svc.iter().position(|s| s.name == n);
        for s in &svc {
            for d in &s.deps {
                if idx(d).is_none() {
                    return Err(GraphError::UnknownDep { node: s.name, dep: d });
                }
            }
        }
        let mut order = Vec::new();
        let mut done = vec![false; svc.len()];
        while order.len() < svc.len() {
            let next = (0..svc.len()).find(|&i| !done[i] && svc[i].deps.iter().all(|d| done[idx(d).unwrap()]));
            match next {
                Some(i) => {
                    done[i] = true;
                    order.push(i);
                }
                None => return Err(GraphError::Cycle),
            }
        }
        let slots = svc.iter().map(|_| Slot { ctl: Rc::new(NodeCtl::new()), fut: None, state: NodeState::Stopped, starts: 0, stopping: false }).collect();
        let s = Supervisor { ssd, svc, order, slots: RefCell::new(slots), waker: RefCell::new(None), busy: Cell::new(false) };
        s.publish();
        Ok(s)
    }

    /// Start order (service names).
    pub fn order(&self) -> Vec<&'static str> {
        self.order.iter().map(|&i| self.svc[i].name).collect()
    }

    /// Monitored services (see [`Service::beat_timeout`]) that are up and have missed their heartbeat deadline.
    pub fn stale_nodes(&self) -> Vec<&'static str> {
        let sl = self.slots.borrow();
        self.order
            .iter()
            .filter(|&&i| matches!(sl[i].state, NodeState::Running | NodeState::Starting))
            .filter(|&&i| self.svc[i].beat_timeout_ns.is_some_and(|t| sl[i].ctl.is_stale(t)))
            .map(|&i| self.svc[i].name)
            .collect()
    }

    /// Every monitored service is beating: a feed gate for the hardware watchdog,
    /// `ssd.watchdog_task_gated(wd, || sup.all_fresh())`.
    pub fn all_fresh(&self) -> bool {
        self.stale_nodes().is_empty()
    }

    pub fn status(&self) -> Vec<NodeStatus> {
        self.ssd.sup.snapshot()
    }

    fn publish(&self) {
        let sl = self.slots.borrow();
        let v = self
            .order
            .iter()
            .map(|&i| NodeStatus { name: self.svc[i].name, state: sl[i].state, mode: self.svc[i].mode, starts: sl[i].starts, deps: self.svc[i].deps.clone() })
            .collect();
        *self.ssd.sup.nodes.borrow_mut() = v;
    }

    fn find(&self, name: &str) -> Result<usize, ControlError> {
        self.svc.iter().position(|s| s.name == name).ok_or(ControlError::UnknownNode)
    }

    fn state(&self, i: usize) -> NodeState {
        self.slots.borrow()[i].state
    }

    fn up(&self, i: usize) -> bool {
        matches!(self.state(i), NodeState::Running | NodeState::Starting)
    }

    /// Poll every live service future once per wake-up.  Never completes.
    async fn pump(&self) -> Infallible {
        poll_fn(|cx| {
            *self.waker.borrow_mut() = Some(cx.waker().clone());
            let mut i = 0;
            while i < self.slots.borrow().len() {
                let f = self.slots.borrow_mut()[i].fut.take();
                if let Some(mut f) = f {
                    match f.as_mut().poll(cx) {
                        Poll::Pending => {
                            let mut sl = self.slots.borrow_mut();
                            if sl[i].fut.is_none() {
                                sl[i].fut = Some(f);
                            }
                        }
                        Poll::Ready(()) => {
                            {
                                let mut sl = self.slots.borrow_mut();
                                let s = &mut sl[i];
                                s.state = if s.stopping { NodeState::Stopped } else { NodeState::Exited };
                                s.ctl.acked.signal(());
                            }
                            self.publish();
                        }
                    }
                }
                i += 1;
            }
            Poll::<Infallible>::Pending
        })
        .await
    }

    fn wake(&self) {
        if let Some(w) = self.waker.borrow().as_ref() {
            w.wake_by_ref();
        }
    }

    async fn start_idx(&self, i: usize) -> Result<(), ControlError> {
        match self.state(i) {
            NodeState::Running | NodeState::Starting => return Err(ControlError::AlreadyRunning),
            NodeState::Paused => {
                let ctl = self.slots.borrow()[i].ctl.clone();
                ctl.resume.signal(());
                self.slots.borrow_mut()[i].state = NodeState::Running;
                self.slots.borrow_mut()[i].stopping = false;
                self.publish();
                self.wake();
                return Ok(());
            }
            _ => {}
        }
        for d in &self.svc[i].deps {
            let di = self.find(d)?;
            if !self.up(di) {
                return Err(ControlError::DependencyDown(self.svc[di].name));
            }
        }
        let ctl = Rc::new(NodeCtl::new());
        let fut = (self.svc[i].make)(ctl.clone());
        {
            let mut sl = self.slots.borrow_mut();
            sl[i] = Slot { ctl: ctl.clone(), fut: Some(fut), state: if self.svc[i].wait_ready { NodeState::Starting } else { NodeState::Running }, starts: sl[i].starts + 1, stopping: false };
        }
        self.publish();
        self.wake();
        if self.svc[i].wait_ready {
            let r = select(ctl.ready.wait(), select(ctl.acked.wait(), sleep_ns(SUP_STOP_TIMEOUT_NS * 10))).await;
            let mut sl = self.slots.borrow_mut();
            if sl[i].state == NodeState::Starting {
                sl[i].state = if matches!(r, Either::First(())) { NodeState::Running } else { sl[i].state };
            }
            drop(sl);
            self.publish();
        }
        Ok(())
    }

    async fn stop_idx(&self, i: usize) {
        if !matches!(self.state(i), NodeState::Running | NodeState::Starting) {
            return;
        }
        let ctl = {
            let mut sl = self.slots.borrow_mut();
            sl[i].stopping = true;
            sl[i].ctl.clone()
        };
        ctl.shutdown.signal(());
        self.wake();
        let r = select(ctl.acked.wait(), sleep_ns(SUP_STOP_TIMEOUT_NS)).await;
        {
            let mut sl = self.slots.borrow_mut();
            let s = &mut sl[i];
            match r {
                Either::First(()) => {
                    if s.fut.is_some() && self.svc[i].mode == Mode::Pause {
                        s.state = NodeState::Paused; // acknowledged and parked
                    } else if s.fut.is_some() {
                        // acknowledged but still returning: give it its turn below
                    }
                }
                Either::Second(()) => {
                    s.fut = None; // dropped without an acknowledgement
                    s.state = NodeState::TimedOut;
                }
            }
        }
        self.publish();
    }

    /// Start service `name` (an `OnDemand` one, or one that was stopped).
    pub async fn start_node(&self, name: &str) -> Result<(), ControlError> {
        let i = self.find(name)?;
        self.start_idx(i).await
    }

    /// Stop `name` and, first, everything that depends on it (reverse dependency order).
    pub async fn stop_node(&self, name: &str) -> Result<(), ControlError> {
        let i = self.find(name)?;
        if !self.up(i) {
            return Err(ControlError::NotRunning);
        }
        // dependents: later in start order and depending (transitively) on i
        let mut stop = vec![i];
        for &j in &self.order {
            if j != i && self.svc[j].deps.iter().any(|d| stop.iter().any(|&s| self.svc[s].name == *d)) && !stop.contains(&j) {
                stop.push(j);
            }
        }
        let pos = |x: usize| self.order.iter().position(|&o| o == x).unwrap();
        stop.sort_by_key(|&x| core::cmp::Reverse(pos(x)));
        for j in stop {
            self.stop_idx(j).await;
        }
        Ok(())
    }

    /// Stop everything, reverse start order.
    pub async fn stop_all(&self) {
        for k in (0..self.order.len()).rev() {
            self.stop_idx(self.order[k]).await;
        }
    }

    /// Bring everything except `OnDemand` services up, run `body`, tear everything down.
    pub async fn run<B: Future>(&self, body: B) -> B::Output {
        assert!(!self.busy.replace(true), "supervisor already running");
        let out = match select(
            self.pump(),
            async {
                for k in 0..self.order.len() {
                    let i = self.order[k];
                    if self.svc[i].mode != Mode::OnDemand {
                        let _ = self.start_idx(i).await;
                    }
                }
                let out = body.await;
                self.stop_all().await;
                // let services that acknowledged finish returning
                sleep_ns(1).await;
                out
            },
        )
        .await
        {
            Either::First(never) => match never {},
            Either::Second(v) => v,
        };
        self.busy.set(false);
        out
    }
}

// ---- services for the optional firmware tasks ---------------------------------------------------------------

type Slot1<R> = Rc<RefCell<Option<R>>>;

impl Ssd {
    /// Status of the services of the running supervisor.
    pub fn supervisor_status(&self) -> Vec<NodeStatus> {
        self.sup.snapshot()
    }

    /// NOR persistence as a service: mounts and restores (then reports ready), flushes on demand, and on stop
    /// does a final flush with the clean-shutdown marker.  Give it the flash by value; it is handed back to
    /// the slot when the service stops, so it can be started again.
    pub fn service_nor<'a, F: NorFlash + 'a>(&'a self, flash: F) -> Service<'a> {
        let slot: Slot1<F> = Rc::new(RefCell::new(Some(flash)));
        Service::new("nor", Mode::Terminate, &[], move |ctl| {
            let slot = slot.clone();
            Box::pin(async move {
                let Some(f) = slot.borrow_mut().take() else { return };
                let mut st: NorStore<F> = match self.nor_boot(f).await {
                    Ok(s) => s,
                    Err(_) => return,
                };
                ctl.mark_ready();
                let _ = ctl.run_cancellable(self.nor_service(&mut st)).await;
                // orderly shutdown: everything that changed, then the clean marker
                self.nor.set_clean(true);
                let _ = self.nor_flush_pass(&mut st).await;
                self.nor.detach();
                *slot.borrow_mut() = Some(st.into_flash());
            })
        })
        .wait_ready()
    }

    /// ADC temperature sensing as a service (needs `nor` so that its time counters are saved on stop).
    pub fn service_adc<'a, A: AdcChannel + 'a>(&'a self, adc: A, cfg: AdcConfig, deps: &[&'static str]) -> Service<'a> {
        let slot: Slot1<A> = Rc::new(RefCell::new(Some(adc)));
        Service::new("adc", Mode::Terminate, deps, move |ctl| {
            let slot = slot.clone();
            Box::pin(async move {
                let Some(mut a) = slot.borrow_mut().take() else { return };
                let _ = ctl.run_cancellable(self.adc_loop(&mut a, cfg)).await;
                *slot.borrow_mut() = Some(a);
            })
        })
    }

    /// Hardware watchdog feeder as a service.  If it is stopped the watchdog is no longer fed and the chip resets
    /// when the hardware timeout runs out: use it only where that is wanted.
    pub fn service_watchdog<'a, W: crate::watchdog::Watchdog + 'a>(&'a self, wd: W, deps: &[&'static str]) -> Service<'a> {
        let slot: Slot1<W> = Rc::new(RefCell::new(Some(wd)));
        Service::new("watchdog", Mode::Terminate, deps, move |ctl| {
            let slot = slot.clone();
            Box::pin(async move {
                let Some(mut w) = slot.borrow_mut().take() else { return };
                let _ = ctl.run_cancellable(self.watchdog_task(&mut w)).await;
                *slot.borrow_mut() = Some(w);
            })
        })
    }

    /// Status LED as a service; the LED is switched off when it stops.
    pub fn service_status_led<'a, P: LedPin + 'a>(&'a self, pin: P, active_low: bool) -> Service<'a> {
        let slot: Slot1<P> = Rc::new(RefCell::new(Some(pin)));
        Service::new("status-led", Mode::Terminate, &[], move |ctl| {
            let slot = slot.clone();
            Box::pin(async move {
                let Some(mut p) = slot.borrow_mut().take() else { return };
                let _ = ctl.run_cancellable(self.status_led_loop(&mut p, active_low)).await;
                if active_low {
                    p.set_high()
                } else {
                    p.set_low()
                }
                *slot.borrow_mut() = Some(p);
            })
        })
    }

    /// Activity LED as a service; the LED is switched off when it stops.
    pub fn service_led<'a, P: LedPin + 'a>(&'a self, pin: P, active_low: bool) -> Service<'a> {
        let slot: Slot1<P> = Rc::new(RefCell::new(Some(pin)));
        Service::new("led", Mode::Terminate, &[], move |ctl| {
            let slot = slot.clone();
            Box::pin(async move {
                let Some(mut p) = slot.borrow_mut().take() else { return };
                let _ = ctl.run_cancellable(self.led_loop(&mut p, active_low)).await;
                if active_low {
                    p.set_high()
                } else {
                    p.set_low()
                }
                *slot.borrow_mut() = Some(p);
            })
        })
    }

    #[cfg(feature = "host")]
    /// [`drive`](Ssd::drive) with `services` supervised around `body`.
    pub async fn drive_supervised<'a, B: Future>(&'a self, services: Vec<Service<'a>>, body: B) -> Result<B::Output, GraphError> {
        let sup = Supervisor::new(self, services)?;
        Ok(self.drive(sup.run(body)).await)
    }
}
