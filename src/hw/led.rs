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
//! The task drives any `embedded_hal::digital::OutputPin`: an Embassy HAL's `gpio::Output` as it is (the RP2350 board
//! blink GPIO 25), [`RecordingPin`] in tests and the simulator.  Pin errors are ignored (Embassy's are `Infallible`).
//!
//! ```ignore
//! static LED: StaticCell<Output<'static>> = StaticCell::new();
//! // feature `executor`:
//! spawner.spawn(tasks::activity_led_task(ssd, LED.init(Output::new(p.PIN_25, Level::Low)), false).unwrap());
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

pub use embedded_hal::digital::OutputPin;

/// Drive `pin` to `high` (errors ignored).
pub(crate) fn set_level<P: OutputPin + ?Sized>(pin: &mut P, high: bool) {
    let _ = if high { pin.set_high() } else { pin.set_low() };
}

/// Switch an LED on or off, `active_low`: lit when the pin is low.
pub(crate) fn set_lit<P: OutputPin + ?Sized>(pin: &mut P, on: bool, active_low: bool) {
    set_level(pin, on != active_low);
}

/// Firmware side: the activity "wire" between the command paths and the LED task.
pub struct LedState {
    kick: Signal<Rm, ()>,
    pulses: Cell<u64>,
}

impl core::fmt::Debug for LedState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("LedState").finish_non_exhaustive()
    }
}

impl Default for LedState {
    fn default() -> Self {
        Self::new()
    }
}

impl LedState {
    #[must_use]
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
    pub async fn led_task<P: OutputPin>(&self, mut pin: P, active_low: bool) -> Infallible {
        self.led_loop(&mut pin, active_low).await
    }

    /// [`led_task`](Self::led_task) on a borrowed pin.
    pub async fn led_loop<P: OutputPin>(&self, pin: &mut P, active_low: bool) -> Infallible {
        let set = |pin: &mut P, on: bool| set_lit(pin, on, active_low);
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
    pub async fn drive_with_led<P: OutputPin, F: Future>(&self, pin: P, active_low: bool, body: F) -> F::Output {
        self.drive(async {
            match select(self.led_task(pin, active_low), body).await {
                Either::First(never) => match never {},
                Either::Second(v) => v,
            }
        })
        .await
    }
}

/// An `OutputPin` that records its edges, for tests and simulation: `(time ns, level high)`.  Clones share the record.
#[derive(Clone, Default, Debug)]
pub struct RecordingPin {
    log: Rc<RefCell<Vec<(u64, bool)>>>,
}

impl RecordingPin {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Every level change so far, oldest first (a `set` to the current level is not an edge).
    #[must_use]
    pub fn edges(&self) -> Vec<(u64, bool)> {
        self.log.borrow().clone()
    }

    /// Current level (low before the first `set`).
    #[must_use]
    pub fn level(&self) -> bool {
        self.log.borrow().last().is_some_and(|e| e.1)
    }

    fn put(&mut self, high: bool) {
        let mut l = self.log.borrow_mut();
        let cur = l.last().is_some_and(|e| e.1);
        if cur != high || l.is_empty() {
            l.push((now_ns(), high));
        }
    }
}

impl embedded_hal::digital::ErrorType for RecordingPin {
    type Error = Infallible;
}

impl OutputPin for RecordingPin {
    fn set_high(&mut self) -> Result<(), Infallible> {
        self.put(true);
        Ok(())
    }
    fn set_low(&mut self) -> Result<(), Infallible> {
        self.put(false);
        Ok(())
    }
}

impl embedded_hal::digital::StatefulOutputPin for RecordingPin {
    fn is_set_high(&mut self) -> Result<bool, Infallible> {
        Ok(self.level())
    }
    fn is_set_low(&mut self) -> Result<bool, Infallible> {
        Ok(!self.level())
    }
}
