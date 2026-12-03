//! Bridge between the model's nanosecond timelines and `embassy-time`.
//!
//! The NAND/DMA/FTL models compute *completion instants* analytically in
//! nanoseconds (die busy-until, bus busy-until, ...).  Tasks turn those into
//! real waits with [`sleep_until_ns`].  `embassy-time` ticks at 1 MHz here
//! (`tick-hz-1_000_000`, also the RP2350 timer rate), so waits are rounded
//! **up** to the next microsecond: sub-microsecond components (DMA descriptor
//! fetch 80 ns, firmware completion 0.8 us, ...) are quantised to 1 us.

use embassy_time::{Instant, Timer};

/// Current time in nanoseconds (always a multiple of 1000).
#[must_use]
pub fn now_ns() -> u64 {
    Instant::now().as_micros() * 1000
}

/// Sleep until absolute time `t_ns` (rounded up to a whole microsecond).
/// Returns after one scheduler yield even if `t_ns` is already in the past.
pub async fn sleep_until_ns(t_ns: u64) {
    Timer::at(Instant::from_micros(t_ns.div_ceil(1000))).await;
}

/// Sleep for `d_ns` nanoseconds from now.
pub async fn sleep_ns(d_ns: u64) {
    sleep_until_ns(now_ns() + d_ns).await;
}
