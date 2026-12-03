# Service supervision

`src/controller/supervisor.rs`, always built. The optional firmware services run as nodes of the
[`embassy-supervisor`](https://docs.rs/embassy-supervisor) crate (0.15, features `readiness`, `liveness`,
`liveness-monitor`, `control`, `local-resources`). The crate brings them up in dependency order, waits on readiness, stops
them in reverse order with a shutdown acknowledgement, and polices heartbeats. The shell's `tasks` lists them.

## What the library provides

The graph needs concrete hardware types, so the library doesn't declare it. Each program that knows its hardware declares
its own graph: a board, the shell binary, a test. The library provides the **workers**, which are generic over the
hardware. Each takes its node, then its `resources:` in the order declared (a `shared` resource by value, the others as
`&mut`), then any extras:

| Worker | Resources, extras | Behaviour |
|---|---|---|
| `nor_worker` | `&'static Ssd`, `Option<F: NorFlash>` | Mounts and restores, `set_ready`, serves flushes. On stop: final flush with the clean marker, detach, and the flash goes back into its slot so the node can start again. Give it a few seconds of `ack_timeout`. |
| `adc_worker(cfg)` | `&'static Ssd`, `A: AdcChannel` | Temperature sensing. Depend on `NOR ready` so its time counters are saved. |
| `led_worker(active_low)` | `&'static Ssd`, `P: OutputPin` | Activity LED; off on stop. |
| `status_led_worker(active_low)` | `&'static Ssd`, `P: OutputPin` | Status LED; off on stop. |
| `watchdog_worker(gate)` | `&'static Ssd`, `W: Watchdog` | Feeds the hardware watchdog while `gate()` holds (pass `|| GRAPH.all_fresh()`). Stopping it stops the feeding. |
| `shell_worker` | `&'static Ssd`, `IO: ShellIo` | The shell until the session ends (Ctrl-D, EOF). Then it returns and the node reads as exited. |
| `usb_console_worker` | `&'static Ssd`, `T: UsbSerial` | The shell on a USB serial port (feature `usb`), one session per host connection, full-speed packets, until the node is stopped. |

`Ssd::attach_supervisor(&NODES)` gives `tasks` the list of nodes to show. `node_state(node)` reduces a node to
`Stopped` / `Starting` / `Running` / `Paused` / `Exited`.

The core firmware tasks (dispatcher, workers, DMA, admin, GC) are not nodes. They run in `Ssd::drive` (or the `tasks.rs`
wrappers), and everything else depends on them.

## Declaring a graph

```rust
use nvme_rs::supervisor::*;

supervisor_graph! {
    node NOR = Terminate, task: nor_worker, ack_timeout: 10000,
        resources: [SSD: local shared &'static Ssd, NOR_FLASH: local Option<MyFlash>];
    node LED = Terminate, task: led_worker(false),
        resources: [SSD: local shared &'static Ssd, LED_PIN: local MyPin];
    node SHELL = Terminate, deps: [NOR ready], task: shell_worker, slot_timeout: 10000,
        resources: [SSD: local shared &'static Ssd, TERM: local MyUart];
}
static NODES: [&TaskNode; 3] = [&NOR, &LED, &SHELL];

// on the executor's thread, before `start`:
unsafe { SSD.provide(ssd); NOR_FLASH.provide(Some(flash)); LED_PIN.provide(pin); TERM.provide(uart) };
ssd.attach_supervisor(&NODES);
let sup = Supervisor::new(&GRAPH);
sup.start(&spawner).await?;
// ...
sup.teardown().await?;
```

- **Why the slots are `local`:** the hardware fakes and `&Ssd` are not `Send` (`Ssd` uses `RefCell`/`Cell`). So the slots
  use the crate's `local-resources` feature, and filling them is `unsafe`. The rule is the one `tasks.rs` already sets:
  every node runs on the one executor whose thread fills the slots.
- **NOR and ready dependents:** NOR calls `set_ready` only once it has mounted. A dependent with `deps: [NOR ready]` waits
  for that, within its own `slot_timeout` (100 ms by default; the mount takes longer on a fresh flash).
- **Stopping and starting a subtree:** `Supervisor::deactivate(&NOR)` stops NOR and its dependents, dependents first.
  `activate(&NOR, &spawner)` starts it again. `stop_node` stops a single node.
- **The watchdog gate:** give the nodes that must stay alive a `beat_timeout: <ms>`. Their workers call `node.beat()`, and
  `GRAPH.all_fresh()` / `GRAPH.stale_nodes()` serve as the feed gate.
- **Missed acknowledgement:** a node that doesn't acknowledge its shutdown within `ack_timeout` (2 s by default) is
  dropped, and its `&mut` resource is lost with it. A NOR node that times out leaves the flash unmounted until reboot.

## In the simulator and tests

`sim::run` drives a raw `embassy-executor` next to the root future on the virtual clock (`docs/SIMULATION.md`), and
`sim::spawner()` hands its spawner to `Supervisor::start`.

- **One graph per binary:** the graph's state is static, so a test binary declares one graph and runs one scenario.
  `tests/supervisor_tests.rs` runs NOR, ADC, LED and shell. `tests/watchdog_tests.rs` gates a `watchdog_worker` on
  `all_fresh()`.
- **Workers run as their own tasks:** they get their first poll only after `start` returns. Wait once
  (`Timer::after_millis(1)`) before you check their readiness.

## The shell binary

The host shell (`--bin shell`, `just sim`) always runs its services under a supervisor graph, as a board does:

- **NOR** (`nor_worker`) is always attached: the drive directory's `nor.bin` with `--dir`, otherwise a simulated NOR in RAM
  that lives as long as the process.
- **The shell** (`shell_worker`, on stdin / stdout) depends on `NOR ready`.

`tasks` lists both.  Ctrl-D ends the shell worker, and the supervisor tears the services down in reverse order (NOR writes its
clean-shutdown marker).  `cut` is a power loss: `Ssd::nor_power_lost` makes the NOR worker's stop write nothing more, the drive is
power-cycled, and a new session starts the services again on the same NOR, which then counts an unsafe shutdown.  Time stays
virtual (`sim::run`).  Boards run graphs too: the Pico 2 board (`boards/pico2`) runs the activity LED (`led_worker`) and the USB console
(`usb_console_worker`) as nodes. They have no NOR node, because their flash is all media and the NOR record log is not wired yet.
`boards/template/src/main.rs` sketches a larger graph with NOR, the status LED and the watchdog, and the tests above run graphs too.
