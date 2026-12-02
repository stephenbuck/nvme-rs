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
The task drives any `LedPin { set_high, set_low }`; those names match `embassy_{rp,stm32,nrf}::gpio::Output` and
`embedded_hal::digital::OutputPin`. I did not depend on `embedded-hal` / a HAL crate because the sandbox has no network,
so wrap your HAL pin in a four-line impl (example in the `led.rs` header). `RecordingPin` records edges with virtual
timestamps for tests; `Ssd::drive_with_led(pin, active_low, body)` runs firmware + LED + your host code.

## On a board (unverified)
Spawn `activity_led_task(ssd, pin: &'static mut dyn LedPin, active_low)` yourself after `spawn_all`; it is not in
`spawn_all` because the pin is board specific. Neither the `executor` feature nor any real HAL has been compiled here.

## Not implemented
Fault / critical-warning patterns are the separate status LED (`docs/STATUSLED.md`). Not implemented here: sanitize indication, PWM brightness, blinking for background GC or wear leveling
(host-visible commands only).
