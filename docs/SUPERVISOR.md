# Service supervision

`src/console/supervisor.rs`. Starts the optional firmware services in dependency order, stops them in reverse order with an
acknowledgement and a timeout, and publishes their state (`tasks` in the shell).

**This is not the `embassy-supervisor` crate.** That crate (docs.rs showed 0.15.0 when this was last updated; the first version of this module followed 0.4: compile-time `supervisor_graph!`, `Supervisor::run(spawner)`
over `embassy-executor` tasks, modes `Terminate` / `Pause` / `OnDemand`, elastic pools, control mailbox, readiness,
liveness) was found on docs.rs, but it needs `embassy-executor` and statics, and nothing could be compiled against it
without network access. This module reimplements the lifecycle model with the same vocabulary so that it runs (and is
tested) on the single-future virtual-time runner used by every test here. Running the same services under the real
crate means writing `task:` nodes whose bodies call the same `Ssd` methods (`nor_boot` + `nor_service`, `adc_loop`,
`led_loop`, `status_led_loop` (`service_status_led` wraps it), `shell_run`); that glue is not included.

| This module | `embassy-supervisor` |
|---|---|
| `Service::new(name, mode, deps, make)`, `Supervisor::new` (validated at run time: duplicate, unknown dependency, cycle) | `supervisor_graph!` (compile time) |
| `Mode::{Terminate, Pause, OnDemand}` | same |
| `NodeCtl::run_cancellable`, `wait_shutdown` | `run_cancellable[_acked]` |
| `ack_paused`, `wait_resume` | `ack_dropped`, `wait_resume` |
| `mark_ready`, `Service::wait_ready()` | `readiness` feature |
| no ack within `SUP_STOP_TIMEOUT_NS` (500 ms) -> dropped, `NodeState::TimedOut` | `ShutdownTimeout` |
| `NodeCtl::clear_ready` | `clear_ready` |
| `NodeCtl::{beat, ticks_since_beat, is_stale}`, `Service::beat_timeout(ns)`, `Supervisor::{stale_nodes, all_fresh}` | `liveness`, `liveness-monitor` (`beat_timeout:`, `GRAPH.stale_nodes()` / `all_fresh()` as a watchdog feed gate) |
| not provided | elastic pools, other-executor spawning, control mailbox, task priorities (0.15), `run_with` / `RunPolicy`, restart storms, breadcrumbs, `HealthEvent` stream (staleness is polled), `teardown_continue` as a separate call (`stop_all` always sweeps every node), tracing |

Behaviour (all tested): dependencies start first and independent services keep declaration order; `stop_node` stops
dependents first; teardown is reverse start order; a service that never acknowledges is dropped and no longer polled;
`Pause` services keep their state across stop / resume; `OnDemand` services start only on request; a service that
returns shows as `Exited`. A panicking service is not restarted (as in the real crate).

## Firmware services

`service_nor(flash)` (mounts and restores, reports ready; on stop: final flush with the clean marker, then detaches and
hands the flash back so the service can start again), `service_adc(adc, cfg, deps)`, `service_led(pin, active_low)`
(LED off on stop), `service_status_led`, `service_shell(io, deps)`, `service_watchdog(wd, deps)` (feeder; stopping it stops the feeding). `ssd.drive_supervised(services, body)` runs them around `body`.
The core tasks (dispatcher, workers, DMA, admin, GC) are not nodes: they live in `drive`.

## Gaps

- Services are futures polled by one pump on the caller's task: a service that blocks the thread blocks them all.
- Services that own a non-clonable resource get it back only when they stop cleanly (a timed-out service loses it).
- No restart policy; escalate `TimedOut` and stale nodes yourself. Liveness is report-only: `all_fresh()` can gate the hardware
  watchdog (`Ssd::watchdog_task_gated`, `docs/WATCHDOG.md`).
- The 0.15 API surface above was read from the docs.rs front page only; names and semantics were not checked against the source
  and nothing was compiled against the real crate.

## Running it from the shell binary

Nothing starts the supervisor by itself; a board port calls `Ssd::drive_supervised(services, body)`.  For the emulator, `shell --supervised`
(RAM drive only, not with `--dir`) runs the shell as a service next to the status LED (a recording pin) and, with `nor-media`, the NOR service on a
simulated flash.  `tasks` then lists them with state, mode, restarts and dependencies; without the flag it says "no supervisor running".  The session
ends when the shell service returns (Ctrl-D); the supervisor then stops the others in reverse order (the NOR service writes its clean-shutdown marker).
`cut` (power cut) is not available in this mode.
