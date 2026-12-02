# Status LED (GPIO)

Source: `src/hw/statusled.rs`, tests `tests/statusled_tests.rs`, task wrapper `tasks::status_led_task` (feature `executor`), `Supervisor`-style service `service_status_led`.
Companion to the activity LED (`docs/LED.md`): that one follows commands, this one shows controller **state**.

| State (highest priority first) | Pattern |
|---|---|
| Fault: CSTS.CFS, secure boot failed, or any critical warning (temperature, spare, reliability, read-only, backup) | 5 Hz blink |
| Shutdown (CSTS.SHST != 0) | off |
| Updating: firmware activation in progress | two 100 ms flashes, 700 ms pause |
| Disabled (CC.EN = 0) | heartbeat: 100 ms flash every 2 s |
| Starting (CC.EN = 1, not ready) | 1 Hz |
| Throttled (thermal throttle level > 0) | on 900 ms / off 100 ms |
| Ready | solid on |

State is sampled every 10 ms (`STATUS_LED_POLL_NS`); a change restarts the pattern, so a fault shows within one poll.
`Ssd::status_kind()` returns the state, `status_led_task(pin, active_low)` / `status_led_loop` drive a pin, `drive_with_status_led` runs firmware + LED + host code.

## GPIO / Embassy
The pin is the same `led::LedPin { set_high, set_low }` trait as the activity LED; its names match `embassy_{rp,stm32,nrf}::gpio::Output`.
No HAL crate is a dependency (no network here), so wrap your pin:
```rust
struct Pin(embassy_rp::gpio::Output<'static>);
impl LedPin for Pin { fn set_high(&mut self) { self.0.set_high() } fn set_low(&mut self) { self.0.set_low() } }
// spawner.spawn(tasks::status_led_task(ssd, STATUS.init(Pin(Output::new(p.PIN_16, Level::Low))), false)).unwrap();
```
**Unverified on hardware**: neither a real HAL nor the `executor` feature was compiled here; tests use `RecordingPin` with virtual time.

Both LEDs can run together (`activity_led_task` + `status_led_task`). Not implemented: RGB / PWM, sanitize indication, a pattern for self-test.
