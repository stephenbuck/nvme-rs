//! Status LED on a GPIO pin: the controller's state as a blink pattern (the activity LED, see `led.rs`, is the
//! separate one that follows commands).
//!
//! | state (highest priority first)                                   | pattern                          |
//! |------------------------------------------------------------------|----------------------------------|
//! | [`Fault`](StatusKind::Fault): CSTS.CFS, boot ROM found no image, any critical warning | fast blink, 5 Hz  |
//! | [`Updating`](StatusKind::Updating): firmware image being activated | two short flashes, pause        |
//! | [`Throttled`](StatusKind::Throttled): thermal throttle level > 0  | mostly on, short dropout        |
//! | [`Ready`](StatusKind::Ready): enabled, CSTS.RDY                   | solid on                         |
//! | [`Starting`](StatusKind::Starting): CC.EN set, not ready yet      | 1 Hz blink                       |
//! | [`Shutdown`](StatusKind::Shutdown): shutdown notification seen    | off                              |
//! | [`Disabled`](StatusKind::Disabled): powered, CC.EN clear          | heartbeat: short flash every 2 s |
//!
//! The state is sampled every [`STATUS_LED_POLL_NS`]; a change restarts the pattern from its first step, so a fault
//! shows within one poll period.  [`LedPin`] has the method names of `embassy_rp/stm32/nrf::gpio::Output`, so the
//! board glue is a four line wrapper (see `led.rs`); nothing here was run against a real HAL.

use core::convert::Infallible;
#[cfg(feature = "host")]
use core::future::Future;

#[cfg(feature = "host")]
use embassy_futures::select::{select, Either};

use crate::led::LedPin;
use crate::system::Ssd;
use crate::time::sleep_ns;

/// How often the state is re-evaluated.
pub const STATUS_LED_POLL_NS: u64 = 10_000_000;

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StatusKind {
    Disabled,
    Starting,
    Ready,
    Throttled,
    Updating,
    Fault,
    Shutdown,
}

const MS: u64 = 1_000_000;

/// The pattern of a state: `(lit, duration ns)` steps, repeated.
pub fn pattern(k: StatusKind) -> &'static [(bool, u64)] {
    match k {
        StatusKind::Fault => &[(true, 100 * MS), (false, 100 * MS)],
        StatusKind::Updating => &[(true, 100 * MS), (false, 100 * MS), (true, 100 * MS), (false, 700 * MS)],
        StatusKind::Throttled => &[(true, 900 * MS), (false, 100 * MS)],
        StatusKind::Ready => &[(true, 100 * MS)],
        StatusKind::Starting => &[(true, 500 * MS), (false, 500 * MS)],
        StatusKind::Shutdown => &[(false, 100 * MS)],
        StatusKind::Disabled => &[(true, 100 * MS), (false, 1900 * MS)],
    }
}

impl Ssd {
    /// The state the status LED shows now.
    pub fn status_kind(&self) -> StatusKind {
        let (en, rdy, cfs, shst) = self.regs_status();
        #[cfg(feature = "rot")]
        let boot_failed = self.rot_boot_failed();
        #[cfg(not(feature = "rot"))]
        let boot_failed = false;
        if cfs || boot_failed || self.critical_warning() != 0 {
            StatusKind::Fault
        } else if shst != 0 {
            StatusKind::Shutdown
        } else if self.nvme.fwu.activating() {
            StatusKind::Updating
        } else if !en {
            StatusKind::Disabled
        } else if !rdy {
            StatusKind::Starting
        } else if self.thermal_stats().throttle_level > 0 {
            StatusKind::Throttled
        } else {
            StatusKind::Ready
        }
    }

    /// Show the controller state on `pin` forever.  `active_low`: the LED lights when the pin is low.
    pub async fn status_led_task<P: LedPin>(&self, mut pin: P, active_low: bool) -> Infallible {
        self.status_led_loop(&mut pin, active_low).await
    }

    /// [`status_led_task`](Self::status_led_task) on a borrowed pin.
    pub async fn status_led_loop<P: LedPin>(&self, pin: &mut P, active_low: bool) -> Infallible {
        let set = |pin: &mut P, on: bool| {
            if on != active_low {
                pin.set_high()
            } else {
                pin.set_low()
            }
        };
        loop {
            let kind = self.status_kind();
            'pat: loop {
                for &(on, dur) in pattern(kind) {
                    set(pin, on);
                    let mut left = dur;
                    while left > 0 {
                        let s = left.min(STATUS_LED_POLL_NS);
                        sleep_ns(s).await;
                        left -= s;
                        if self.status_kind() != kind {
                            break 'pat;
                        }
                    }
                }
            }
        }
    }

    #[cfg(feature = "host")]
    /// [`drive`](Ssd::drive) with the status LED on `pin` running alongside.
    pub async fn drive_with_status_led<P: LedPin, F: Future>(&self, pin: P, active_low: bool, body: F) -> F::Output {
        self.drive(async {
            match select(self.status_led_task(pin, active_low), body).await {
                Either::First(never) => match never {},
                Either::Second(v) => v,
            }
        })
        .await
    }
}
