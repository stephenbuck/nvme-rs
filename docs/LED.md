# Activity LED (GPIO)

Source: `src/hw/led.rs`, test `tests/led_tests.rs`, task wrapper `tasks::activity_led_task` (feature `executor`).

## Behaviour
Every command, I/O or admin, kicks the LED when firmware starts it and again when it completes.
`Ssd::led_task(pin, active_low)` turns kicks into blinks:
- idle: off;
- one command: exactly one blink (`LED_ON_NS` = 30 ms on);
- sustained traffic: blink every `LED_ON_NS + LED_OFF_NS` = 60 ms (~16 Hz); it stops within one period of the last command;
- a pulse is never shortened, and activity during the on phase is absorbed into that blink.
`active_low = true` inverts the pin for LEDs wired to light when the pin is low.

## Pin abstraction
The task drives any `embedded_hal::digital::OutputPin` (`led::OutputPin` re-exports it), so an Embassy HAL's
`gpio::Output` is passed as it is.  Pin errors are ignored (Embassy's are `Infallible`).  `RecordingPin` is the
`OutputPin` for tests and the simulator: it records edges with virtual timestamps (clones share the record);
`Ssd::drive_with_led(pin, active_low, body)` runs firmware + LED + your host code.

## On a board
Spawn `activity_led_task(ssd, pin: &'static mut dyn OutputPin<Error = Infallible>, active_low)` yourself after
`spawn_all`; it is not in `spawn_all` because the pin is board specific.  The RP2040 and RP2350 boards do, with
`embassy_rp::gpio::Output` on GPIO 25 (they build; not run on a board).

## Not implemented
Fault / critical-warning patterns are the separate status LED (`docs/STATUSLED.md`). Not implemented here: sanitize indication, PWM brightness, blinking for background GC or wear leveling
(host-visible commands only).
