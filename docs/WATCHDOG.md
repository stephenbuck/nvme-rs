# Hardware watchdog

Source: `src/hw/watchdog.rs`. Test: `tests/watchdog_tests.rs` (simulated watchdog only).

The board starts its watchdog peripheral with its own timeout (1-8 s is typical) and hands it to the firmware as a
`Watchdog` (`fn feed(&mut self)`). The firmware decides **when feeding is allowed**:

- Worker contexts and the admin task mark a command *in progress* (`Ssd::watchdog_busy(slot)`, a guard released on drop, also when the
  future is cancelled). A command in progress for more than `WD_CMD_LIMIT_NS` (10 s, `watchdog_set_limit`) is **stuck**.
- `Ssd::watchdog_task(wd)` feeds once at start and then every `WD_PERIOD_NS` (100 ms) unless something is stuck. It stops feeding
  at the first stuck command and logs it (`error`); the chip resets when the hardware timeout runs out. Idle is not a fault.
- Because the feeder is an ordinary task, a wedged executor or scheduler stops the feeding as well.
- `watchdog_task_gated(wd, gate)` additionally needs `gate()` to hold, e.g. `|| supervisor.all_fresh()`: services declared with
  `Service::beat_timeout(ns)` must call `ctl.beat()` regularly, otherwise they are stale and feeding stops
  (`docs/SUPERVISOR.md`).
- After a reset, the board reads the reset-reason register and calls `note_watchdog_reset()`; `watchdog_stats()` and the shell
  command `watchdog` show feeds, withheld feeds, commands in progress, the stuck slot and the reset count.
- `SimWatchdog` models the peripheral for tests: a deadline that moves on every feed; expiry is sticky.

`tasks::watchdog_task` and `supervisor::watchdog_worker` run the feeder as an Embassy task / supervised node; the worker feeds only while
its gate (`|| GRAPH.all_fresh()`) holds.  Stopping the node stops the feeding: use it only where the reset is wanted.

## Board adapters (not compiled here)
```rust
// embassy-stm32
struct Iwdg(embassy_stm32::wdg::IndependentWatchdog<'static, embassy_stm32::peripherals::IWDG1>);
impl ssd_dma_fw_embassy::watchdog::Watchdog for Iwdg { fn feed(&mut self) { self.0.pet(); } }
// embassy-rp
struct Wdt(embassy_rp::watchdog::Watchdog);
impl ssd_dma_fw_embassy::watchdog::Watchdog for Wdt { fn feed(&mut self) { self.0.feed(); } }
```
Start the peripheral (`IndependentWatchdog::new(p.IWDG1, 2_000_000)` / `Watchdog::start(Duration)`) before spawning the feeder and
choose a timeout well above `WD_PERIOD_NS` and the longest legitimate pause of the executor. Whether the watchdog keeps running in
debug halt or sleep is a chip setting (probe-rs sessions: see `docs/PROBE_RS.md`). The adapter method names are from memory.

## Gaps
- Only commands are monitored. NOR flush, ADC, LEDs, the shell and the DMA engines are not; a stuck NOR flush is caught only if the
  supervisor's heartbeat gate is used with `beat_timeout` on that service and the service beats.
- A disabled controller (CC.EN = 0) has nothing in progress, so a hang there is not detected.
- The 10 s limit must exceed the longest real command (Format NVM, large copy under rate limiting); tune it.
