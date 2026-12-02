//! Activity LED on a GPIO pin.
//!
//! Every command (I/O or admin) kicks the LED when the firmware starts it and
//! again when it completes.  [`Ssd::led_task`] turns kicks into blinks:
//!
//! * idle: LED off;
//! * activity: LED on for [`LED_ON_NS`], off for [`LED_OFF_NS`] — a steady
//!   ~16 Hz blink for as long as commands keep arriving, and exactly one blink
//!   for a lone command (kicks that arrive while the LED is on are absorbed,
//!   kicks during the off phase queue one more blink);
//! * the blink always finishes: a pulse is never cut short.
//!
//! The task is pin-agnostic: it drives anything implementing [`LedPin`], whose
//! method names match `embassy_rp/stm32/nrf::gpio::Output` and
//! `embedded_hal::digital::OutputPin`.  With a real Embassy HAL (untested here;
//! the sandbox has no network and no board):
//!
//! ```ignore
//! struct Led(embassy_rp::gpio::Output<'static>);
//! impl LedPin for Led {
//!     fn set_high(&mut self) { self.0.set_high() }
//!     fn set_low(&mut self) { self.0.set_low() }
//! }
//! // feature `executor`: spawn tasks::activity_led_task(ssd, LED.init(Led(Output::new(p.PIN_25, Level::Low))), false)
//! ```

use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::convert::Infallible;
#[cfg(feature = "host")]
use core::future::Future;

#[cfg(feature = "host")]
use embassy_futures::select::{select, Either};
use embassy_sync::signal::Signal;

use crate::config::*;
use crate::fw::Rm;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns};

/// An output pin driving the LED.
pub trait LedPin {
    fn set_high(&mut self);
    fn set_low(&mut self);
}

/// An `embedded_hal::digital::OutputPin` (any HAL's GPIO output) as a [`LedPin`] (feature `embedded-hal`).  Pin errors are ignored.
#[cfg(feature = "embedded-hal")]
pub struct HalPin<T>(pub T);

#[cfg(feature = "embedded-hal")]
impl<T: embedded_hal::digital::OutputPin> LedPin for HalPin<T> {
    fn set_high(&mut self) {
        let _ = self.0.set_high();
    }
    fn set_low(&mut self) {
        let _ = self.0.set_low();
    }
}

impl<T: LedPin + ?Sized> LedPin for &mut T {
    fn set_high(&mut self) {
        (**self).set_high()
    }
    fn set_low(&mut self) {
        (**self).set_low()
    }
}

/// Firmware side: the activity "wire" between the command paths and the LED task.
pub struct LedState {
    kick: Signal<Rm, ()>,
    pulses: Cell<u64>,
}

impl Default for LedState {
    fn default() -> Self {
        Self::new()
    }
}

impl LedState {
    pub fn new() -> Self {
        Self { kick: Signal::new(), pulses: Cell::new(0) }
    }

    /// Note activity (cheap; called on every command start and completion).
    pub(crate) fn kick(&self) {
        self.kick.signal(());
    }

    /// Blinks emitted so far.
    pub fn pulses(&self) -> u64 {
        self.pulses.get()
    }
}

impl Ssd {
    /// Blink `pin` on activity forever.  `active_low`: the LED is wired to light when the pin is low.
    pub async fn led_task<P: LedPin>(&self, mut pin: P, active_low: bool) -> Infallible {
        self.led_loop(&mut pin, active_low).await
    }

    /// [`led_task`](Self::led_task) on a borrowed pin.
    pub async fn led_loop<P: LedPin>(&self, pin: &mut P, active_low: bool) -> Infallible {
        let set = |pin: &mut P, on: bool| {
            if on != active_low {
                pin.set_high()
            } else {
                pin.set_low()
            }
        };
        set(pin, false);
        loop {
            self.led.kick.wait().await;
            set(pin, true);
            self.led.pulses.set(self.led.pulses.get() + 1);
            sleep_ns(LED_ON_NS).await;
            self.led.kick.reset(); // activity during the on phase belongs to this blink
            set(pin, false);
            sleep_ns(LED_OFF_NS).await;
        }
    }

    #[cfg(feature = "host")]
    /// [`drive`](Ssd::drive) with the activity LED on `pin` running alongside.
    pub async fn drive_with_led<P: LedPin, F: Future>(&self, pin: P, active_low: bool, body: F) -> F::Output {
        self.drive(async {
            match select(self.led_task(pin, active_low), body).await {
                Either::First(never) => match never {},
                Either::Second(v) => v,
            }
        })
        .await
    }
}

/// A pin that records its edges, for tests and simulation: `(time ns, level high)`.
#[derive(Clone, Default)]
pub struct RecordingPin {
    log: Rc<RefCell<Vec<(u64, bool)>>>,
}

impl RecordingPin {
    pub fn new() -> Self {
        Self::default()
    }

    /// Every level change so far, oldest first (a `set` to the current level is not an edge).
    pub fn edges(&self) -> Vec<(u64, bool)> {
        self.log.borrow().clone()
    }

    /// Current level (low before the first `set`).
    pub fn level(&self) -> bool {
        self.log.borrow().last().map(|e| e.1).unwrap_or(false)
    }

    fn put(&mut self, high: bool) {
        let mut l = self.log.borrow_mut();
        let cur = l.last().map(|e| e.1).unwrap_or(false);
        if cur != high || l.is_empty() {
            l.push((now_ns(), high));
        }
    }
}

impl LedPin for RecordingPin {
    fn set_high(&mut self) {
        self.put(true)
    }
    fn set_low(&mut self) {
        self.put(false)
    }
}
