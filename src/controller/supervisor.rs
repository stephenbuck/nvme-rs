//! Firmware services under [`embassy-supervisor`](https://docs.rs/embassy-supervisor): the NOR persistence,
//! ADC sensing, LEDs, hardware watchdog feeding and the shell as supervised task workers, and the node status `tasks` shows.
//!
//! The graph is declared by the binary that knows the hardware types (a board, the shell binary, a test): `supervisor_graph!` needs
//! concrete types, and the services here are generic over them.  Each worker's first argument is its node; then come its
//! `resources:` in declared order (a `shared` one by value, the others as `&mut`), then any partial-call extras.  The services'
//! hardware fakes and the `&'static Ssd` are not `Send`, so their slots are `local` (feature `local-resources` of the crate):
//! everything runs on ONE executor, as `tasks.rs` already requires, and the slots are filled from that executor's thread.
//!
//! ```ignore
//! use nvme_rs::supervisor::*;
//!
//! supervisor_graph! {
//!     node NOR = Terminate, task: nor_worker, ack_timeout: 5000,
//!         resources: [SSD: local shared &'static Ssd, NOR_FLASH: local Option<MyFlash>];
//!     node LED = Terminate, task: led_worker(false), resources: [SSD: local shared &'static Ssd, LED_PIN: local MyPin];
//!     node SHELL = Terminate, deps: [NOR ready], task: shell_worker, slot_timeout: 5000,
//!         resources: [SSD: local shared &'static Ssd, TERM: local MyUart];
//! }
//! static NODES: [&TaskNode; 3] = [&NOR, &LED, &SHELL];
//!
//! // on the executor's thread, before `start`:
//! unsafe { SSD.provide(ssd); NOR_FLASH.provide(Some(flash)); LED_PIN.provide(pin); TERM.provide(uart) };
//! ssd.attach_supervisor(&NODES);
//! Supervisor::new(&GRAPH).start(&spawner).await?;
//! ```
//!
//! The core firmware tasks (dispatcher, workers, DMA, admin, GC) are not nodes: they run inside [`Ssd::drive`] (or the `tasks.rs`
//! wrappers) and are the base everything else depends on.  See docs/SUPERVISOR.md.

use core::cell::Cell;

pub use embassy_supervisor::{supervisor_graph, Aborted, Mode, NodeFault, Supervisor, TaskNode};

use crate::adc::{AdcChannel, AdcConfig};
#[cfg(feature = "led")]
use crate::led::{set_lit, OutputPin};
use crate::nor::NorFlash;
use crate::system::Ssd;

/// The nodes `tasks` lists; empty until [`Ssd::attach_supervisor`].
#[derive(Debug)]
pub struct SupState {
    nodes: Cell<&'static [&'static TaskNode]>,
}

impl SupState {
    #[must_use]
    pub const fn new() -> Self {
        SupState { nodes: Cell::new(&[]) }
    }
}

impl Default for SupState {
    fn default() -> Self {
        Self::new()
    }
}

/// One line of `tasks`: what a node is doing now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeState {
    /// Never started, stopped, or disabled.
    Stopped,
    /// Running, and (for a node that reports readiness) not ready yet.
    Starting,
    Running,
    /// A `Pause` node parked by a stop.
    Paused,
    /// Its worker returned on its own.
    Exited,
}

/// The state of `node` as `tasks` shows it.
#[must_use]
pub fn node_state(node: &TaskNode) -> NodeState {
    if node.is_running() {
        if node.is_ready() || node.has_exited() { NodeState::Running } else { NodeState::Starting }
    } else if node.has_exited() && !node.shutdown_requested() {
        NodeState::Exited
    } else if node.mode() == Mode::Pause && node.shutdown_requested() {
        NodeState::Paused
    } else {
        NodeState::Stopped
    }
}

impl Ssd {
    /// Make `nodes` the services `tasks` lists (call before or after `Supervisor::start`).
    pub fn attach_supervisor(&self, nodes: &'static [&'static TaskNode]) {
        self.sup.nodes.set(nodes);
    }

    /// The attached nodes (empty without [`attach_supervisor`](Self::attach_supervisor)).
    pub fn supervisor_nodes(&self) -> &'static [&'static TaskNode] {
        self.sup.nodes.get()
    }

    /// `(name, state)` of every attached node.
    pub fn supervisor_status(&self) -> impl Iterator<Item = (&'static str, NodeState)> {
        self.sup.nodes.get().iter().map(|n| (n.name(), node_state(n)))
    }
}

// ---- workers --------------------------------------------------------------------------------------------------------------------

/// NOR persistence: mounts and restores, then reports ready (`deps: [NOR ready]` waits for that), serves flushes, and on stop
/// writes everything that changed plus the clean-shutdown marker, detaches and puts the flash back into the slot, so a restart
/// mounts it again.  Give it `ack_timeout` for the final flush (a few seconds).  `None` in the slot: nothing to mount, the
/// worker returns at once.
pub async fn nor_worker<F: NorFlash>(node: &'static TaskNode, ssd: &'static Ssd, flash: &mut Option<F>) {
    let Some(f) = flash.take() else { return };
    let Ok(mut st) = ssd.nor_boot(f).await else {
        return;
    };
    node.set_ready();
    let _ = node.run_cancellable(ssd.nor_service(&mut st)).await;
    // orderly shutdown: everything that changed, then the clean marker (the shell acks when this returns); after a power loss
    // (`Ssd::nor_power_lost`) nothing more reaches the flash
    if !ssd.nor.power_lost() {
        ssd.nor.set_clean(true);
        let _ = ssd.nor_flush_pass(&mut st).await;
    }
    ssd.nor.detach();
    *flash = Some(st.into_flash());
}

/// ADC temperature sensing (put it after NOR so its time counters are saved when it stops).
pub async fn adc_worker<A: AdcChannel>(node: &'static TaskNode, ssd: &'static Ssd, adc: &mut A, cfg: AdcConfig) {
    node.set_ready();
    let _ = node.run_cancellable_acked(ssd.adc_loop(adc, cfg)).await;
}

#[cfg(feature = "led")]
/// Activity LED; switched off when it stops.
pub async fn led_worker<P: OutputPin>(node: &'static TaskNode, ssd: &'static Ssd, pin: &mut P, active_low: bool) {
    node.set_ready();
    let _ = node.run_cancellable(ssd.led_loop(pin, active_low)).await;
    led_off(pin, active_low);
}

#[cfg(feature = "led")]
/// Status LED; switched off when it stops.
pub async fn status_led_worker<P: OutputPin>(node: &'static TaskNode, ssd: &'static Ssd, pin: &mut P, active_low: bool) {
    node.set_ready();
    let _ = node.run_cancellable(ssd.status_led_loop(pin, active_low)).await;
    led_off(pin, active_low);
}

#[cfg(feature = "led")]
fn led_off<P: OutputPin>(pin: &mut P, active_low: bool) {
    set_lit(pin, false, active_low);
}

/// Hardware watchdog feeding, withheld while `gate` says no: pass a function returning `GRAPH.all_fresh()` to stop feeding when a
/// node with a `beat_timeout` stops beating (the chip then resets).  Stopping this service stops the feeding too: use it only where
/// that is wanted.
pub async fn watchdog_worker<W: crate::watchdog::Watchdog>(node: &'static TaskNode, ssd: &'static Ssd, wd: &mut W, gate: fn() -> bool) {
    node.set_ready();
    let _ = node.run_cancellable_acked(ssd.watchdog_task_gated(&mut *wd, gate)).await;
}

/// The shell on `io` until the session ends (Ctrl-D, EOF): the worker then returns and the node reads as exited.
#[cfg(feature = "shell")]
pub async fn shell_worker<IO: crate::shell::ShellIo>(node: &'static TaskNode, ssd: &'static Ssd, io: &mut IO) {
    node.set_ready();
    let _ = node.run_cancellable_acked(ssd.shell_run(io)).await;
}

/// The shell on a USB serial port (CDC-ACM), one session per host connection, until the node is stopped.  Full-speed packets (64 bytes),
/// the only speed the RP2350 has.
#[cfg(feature = "usb")]
pub async fn usb_console_worker<T: crate::usb::UsbSerial>(node: &'static TaskNode, ssd: &'static Ssd, dev: &mut T) {
    node.set_ready();
    let _ = node.run_cancellable_acked(ssd.usb_shell_task::<T, 64>(dev)).await;
}
