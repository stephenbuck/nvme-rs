//! Where the power-fail signal comes from: the pluggable source behind [`Ssd::power_fail_task`].
//!
//! [`Ssd::power_fail`](crate::system::Ssd::power_fail) (`features/plp.rs`) is the firmware's reaction to "power is about to go": refuse
//! new I/O, drain the write buffer, write the TRIM journal, within the hold-up budget.  This module is what raises it.  A board gives
//! [`Ssd::power_fail_task`] a [`PowerFailSignal`]; the task waits on it, runs the hold-up sequence, hands the report back to the source
//! ([`PowerFailSignal::held_up`]) and then does nothing more.  The drive refuses I/O from then on, until the next power-up.
//!
//! Sources:
//!
//! * [`PinPowerFail`] (feature `embedded-hal-async`): a power-fail output of a supervisor chip or a comparator on a GPIO (typically an
//!   active-low `PFAIL#`), with a debounce: a pulse shorter than the debounce is a glitch, not a failure.
//! * [`RailMonitor`]: the supply rail through a resistor divider on an [`AdcChannel`], sampled every `period_ns`; the rail is failing
//!   after `samples` readings in a row below the threshold.  A conversion that fails is not a failure of the rail (it is counted).
//! * [`SimPowerFail`] (host builds): a handle tests and the simulator trigger; clones share it, and it keeps the reports it was given.
//!
//! What happens when power comes back without the chip being reset (a brownout that recovered) is the board's choice, in `held_up`: a
//! board that can lose its supply only completely does nothing; one whose rail can recover should reset the chip there (on the RP2350
//! `cortex_m::peripheral::SCB::sys_reset()`), since the drive stays failed until it is powered up again.
//!
//! ```ignore
//! // a board: PFAIL# of the hold-up controller on GPIO 22, 200 us debounce
//! #[embassy_executor::task]
//! async fn power_fail(ssd: &'static Ssd, pin: embassy_rp::gpio::Input<'static>) {
//!     ssd.power_fail_task(PinPowerFail::active_low(pin, 200_000)).await;
//! }
//! ```

#[cfg(feature = "host")]
use alloc::rc::Rc;
#[cfg(feature = "host")]
use alloc::vec::Vec;
use core::cell::Cell;
#[cfg(feature = "host")]
use core::cell::RefCell;
use core::convert::Infallible;

use crate::adc::AdcChannel;
use crate::plp::PlpReport;
use crate::system::Ssd;
use crate::time::sleep_ns;

/// A source of the power-fail signal.
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait PowerFailSignal {
    /// Return when power is failing (at once if it already is).
    async fn wait_fail(&mut self);
    /// The hold-up sequence is over: `r` says what it did.  A board may shed load or reset the chip here (module docs).  Default: nothing.
    fn held_up(&mut self, _r: &PlpReport) {}
}

impl<T: PowerFailSignal + ?Sized> PowerFailSignal for &mut T {
    async fn wait_fail(&mut self) {
        (**self).wait_fail().await;
    }
    fn held_up(&mut self, r: &PlpReport) {
        (**self).held_up(r);
    }
}

/// What the power-fail task has seen.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PowerFailStats {
    /// The task is waiting on a source.
    pub armed: bool,
    /// The source signalled (at most once per power-up: the task stops after it).
    pub signalled: bool,
}

#[derive(Debug, Default)]
pub struct PowerFailState {
    armed: Cell<bool>,
    signalled: Cell<bool>,
}

impl Ssd {
    /// Wait for `src` to signal, run the hold-up sequence ([`Ssd::power_fail`]) and give its report to `src`; then nothing more happens
    /// until power is gone.  Run it as a task of its own, next to the firmware.
    pub async fn power_fail_task<S: PowerFailSignal>(&self, mut src: S) -> Infallible {
        self.pf.armed.set(true);
        src.wait_fail().await;
        self.pf.signalled.set(true);
        warn!("power fail signalled: hold-up sequence");
        let r = self.power_fail().await;
        info!("hold-up sequence over: in budget {}", r.in_budget);
        src.held_up(&r);
        core::future::pending().await
    }

    pub fn power_fail_stats(&self) -> PowerFailStats {
        PowerFailStats { armed: self.pf.armed.get(), signalled: self.pf.signalled.get() }
    }
}

// ---- a GPIO ------------------------------------------------------------------------------------------------------------------------------

#[cfg(feature = "embedded-hal-async")]
pub use pin::{PinPowerFail, PinStats};

#[cfg(feature = "embedded-hal-async")]
mod pin {
    use embassy_futures::select::{select, Either};
    use embedded_hal_async::digital::Wait;

    use super::*;

    /// What a [`PinPowerFail`] has seen besides the failure.
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub struct PinStats {
        /// Active pulses shorter than the debounce.
        pub glitches: u32,
        /// Pin errors (the wait was retried).
        pub errors: u32,
    }

    /// A power-fail line on a GPIO.
    #[derive(Debug)]
    pub struct PinPowerFail<P: Wait> {
        pin: P,
        /// The level that means "failing".
        active_high: bool,
        debounce_ns: u64,
        stats: PinStats,
    }

    impl<P: Wait> PinPowerFail<P> {
        /// Failing while the line is low (the usual open-drain `PFAIL#`), for at least `debounce_ns`.
        pub fn active_low(pin: P, debounce_ns: u64) -> Self {
            Self::new(pin, false, debounce_ns)
        }
        /// Failing while the line is high, for at least `debounce_ns`.
        pub fn active_high(pin: P, debounce_ns: u64) -> Self {
            Self::new(pin, true, debounce_ns)
        }
        fn new(pin: P, active_high: bool, debounce_ns: u64) -> Self {
            PinPowerFail { pin, active_high, debounce_ns, stats: PinStats::default() }
        }
        /// Pulses shorter than the debounce, and pin errors, so far.
        pub fn stats(&self) -> PinStats {
            self.stats
        }
        pub fn into_pin(self) -> P {
            self.pin
        }
    }

    async fn wait_level<P: Wait>(pin: &mut P, high: bool) -> Result<(), P::Error> {
        if high {
            pin.wait_for_high().await
        } else {
            pin.wait_for_low().await
        }
    }

    impl<P: Wait> PowerFailSignal for PinPowerFail<P> {
        async fn wait_fail(&mut self) {
            loop {
                let active = self.active_high;
                if wait_level(&mut self.pin, active).await.is_err() {
                    // a pin that cannot be read is not a power failure; try again a little later
                    self.stats.errors = self.stats.errors.saturating_add(1);
                    sleep_ns(1_000_000).await;
                    continue;
                }
                if self.debounce_ns == 0 {
                    return;
                }
                match select(wait_level(&mut self.pin, !active), sleep_ns(self.debounce_ns)).await {
                    Either::First(Ok(())) => self.stats.glitches = self.stats.glitches.saturating_add(1),
                    Either::First(Err(_)) => self.stats.errors = self.stats.errors.saturating_add(1),
                    Either::Second(()) => return, // still active after the debounce
                }
            }
        }
    }
}

// ---- the supply rail on an ADC ---------------------------------------------------------------------------------------------------------

/// How the rail is wired to the ADC and when it counts as failing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RailConfig {
    /// ADC codes (4096 for 12 bits) and the reference, in mV.
    pub codes: u32,
    pub vref_mv: u32,
    /// The divider: rail -- `r_top` -- ADC pin -- `r_bottom` -- ground.
    pub r_top_ohm: u32,
    pub r_bottom_ohm: u32,
    /// Failing below this rail voltage ...
    pub threshold_mv: u32,
    /// ... for this many samples in a row (at least 1) ...
    pub samples: u32,
    /// ... taken this often.
    pub period_ns: u64,
}

impl RailConfig {
    /// A 5 V rail through 30 k / 10 k on a 12-bit, 3.3 V ADC, failing below 4.5 V for 3 samples 50 us apart.
    #[must_use]
    pub fn usb_5v() -> Self {
        RailConfig { codes: 4096, vref_mv: 3300, r_top_ohm: 30_000, r_bottom_ohm: 10_000, threshold_mv: 4500, samples: 3, period_ns: 50_000 }
    }

    /// The rail voltage a code stands for, in mV.
    #[must_use]
    pub fn code_to_mv(&self, code: u16) -> u32 {
        let pin = u64::from(code) * u64::from(self.vref_mv) / u64::from(self.codes.max(1));
        (pin * (u64::from(self.r_top_ohm) + u64::from(self.r_bottom_ohm)) / u64::from(self.r_bottom_ohm.max(1))) as u32
    }
}

/// What a [`RailMonitor`] has read.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RailReadings {
    /// The last rail voltage and the lowest so far, in mV (`None` before the first good conversion).
    pub last_mv: Option<u32>,
    pub min_mv: Option<u32>,
    /// Conversions that failed.
    pub errors: u32,
}

/// The supply rail watched through an ADC.
#[derive(Debug)]
pub struct RailMonitor<C: AdcChannel> {
    ch: C,
    cfg: RailConfig,
    readings: RailReadings,
}

impl<C: AdcChannel> RailMonitor<C> {
    pub fn new(ch: C, cfg: RailConfig) -> Self {
        RailMonitor { ch, cfg, readings: RailReadings::default() }
    }
    pub fn readings(&self) -> RailReadings {
        self.readings
    }
    pub fn into_channel(self) -> C {
        self.ch
    }
}

impl<C: AdcChannel> PowerFailSignal for RailMonitor<C> {
    async fn wait_fail(&mut self) {
        let mut below = 0;
        loop {
            match self.ch.read().await {
                Ok(code) => {
                    let mv = self.cfg.code_to_mv(code);
                    let r = &mut self.readings;
                    r.last_mv = Some(mv);
                    r.min_mv = Some(r.min_mv.map_or(mv, |m| m.min(mv)));
                    if mv < self.cfg.threshold_mv {
                        below += 1;
                        if below >= self.cfg.samples.max(1) {
                            return;
                        }
                    } else {
                        below = 0;
                    }
                }
                Err(_) => self.readings.errors = self.readings.errors.saturating_add(1), // not a reading: the count of low ones is kept
            }
            sleep_ns(self.cfg.period_ns).await;
        }
    }
}

// ---- simulated ---------------------------------------------------------------------------------------------------------------------------

#[cfg(feature = "host")]
#[derive(Debug, Default)]
struct SimInner {
    failed: Cell<bool>,
    reports: RefCell<Vec<PlpReport>>,
}

#[cfg(feature = "host")]
/// A power-fail line for tests and simulation.  Clones share it: one goes to the task, another is kept to [`trigger`](Self::trigger).
#[derive(Clone, Debug, Default)]
pub struct SimPowerFail(Rc<SimInner>);

#[cfg(feature = "host")]
impl SimPowerFail {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    /// Power is failing (it stays failing).
    pub fn trigger(&self) {
        self.0.failed.set(true);
    }
    #[must_use]
    pub fn is_failing(&self) -> bool {
        self.0.failed.get()
    }
    /// The reports the task handed back (one per signal).
    #[must_use]
    pub fn reports(&self) -> Vec<PlpReport> {
        self.0.reports.borrow().clone()
    }
}

#[cfg(feature = "host")]
impl PowerFailSignal for SimPowerFail {
    async fn wait_fail(&mut self) {
        // polled: the simulator's clock jumps over the waits, and a line is what a board polls too
        while !self.0.failed.get() {
            sleep_ns(10_000).await;
        }
    }
    fn held_up(&mut self, r: &PlpReport) {
        self.0.reports.borrow_mut().push(*r);
    }
}
