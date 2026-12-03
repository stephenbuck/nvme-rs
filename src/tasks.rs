//! `#[embassy_executor::task]` wrappers for running the firmware on a real
//! Embassy executor (feature `executor`).
//!
//! The firmware's tasks borrow one shared [`Ssd`]; place it in a `StaticCell`
//! and spawn everything:
//!
//! ```ignore
//! static SSD: StaticCell<Ssd> = StaticCell::new();
//!
//! #[embassy_executor::main]
//! async fn main(spawner: Spawner) {
//!     let p = embassy_rp::init(Default::default());
//!     let ssd: &'static Ssd = SSD.init(Ssd::new());
//!     nvme_rs::tasks::spawn_all(spawner, ssd);
//!     // host-side code, e.g. a USB/UART front end, calls ssd.submit()/wait()
//! }
//! ```
//! Enable the executor's platform feature (e.g. `platform-cortex-m`,
//! `executor-thread`) in *your* binary crate.  `NoopRawMutex` is used
//! throughout, so keep every task on ONE executor and do not touch the
//! `Ssd` from interrupt handlers.

use core::convert::Infallible;

use embassy_executor::Spawner;

use crate::config::SSD_NUM_CTX;
use crate::dma_hw::DMA_NUM_CHANNELS;
use crate::system::Ssd;

// The pools are sized from the config (embassy-executor 0.8 takes a const expression): each slot is a whole task future in static RAM, so a
// slot no worker uses is RAM lost (on the RP2350 build, six unused worker slots were 42 KB).

#[embassy_executor::task]
pub async fn dispatcher_task(ssd: &'static Ssd) {
    match ssd.dispatcher().await {}
}

#[embassy_executor::task(pool_size = SSD_NUM_CTX)]
pub async fn worker_task(ssd: &'static Ssd, id: usize) {
    match ssd.worker(id).await {}
}

#[embassy_executor::task(pool_size = DMA_NUM_CHANNELS)]
pub async fn dma_engine_task(ssd: &'static Ssd, ch: usize) {
    match ssd.dma.engine(&ssd.mem, ch).await {}
}

#[embassy_executor::task]
pub async fn bg_task(ssd: &'static Ssd) {
    match ssd.bg_task().await {}
}

/// NVMe admin queue.
#[embassy_executor::task]
pub async fn admin_task(ssd: &'static Ssd) {
    match ssd.admin_task().await {}
}

/// I/O completion interrupt coalescing timer.
#[cfg(feature = "coalescing")]
#[embassy_executor::task]
pub async fn irq_coalescer_task(ssd: &'static Ssd) {
    match ssd.irq_coalescer().await {}
}

/// Activity LED: blink `pin` on command activity (`active_low`: lit when the pin is low).
/// Not part of [`spawn_all`] because the pin is board specific; spawn it yourself with the HAL's `gpio::Output` (its error type is
/// `Infallible`, as every Embassy HAL's is).
#[cfg(feature = "led")]
#[embassy_executor::task]
pub async fn activity_led_task(ssd: &'static Ssd, pin: &'static mut dyn crate::led::OutputPin<Error = Infallible>, active_low: bool) {
    match ssd.led_task(pin, active_low).await {}
}

/// Status LED: show the controller state on `pin` (see `statusled.rs`).  Board specific like the activity LED.
#[cfg(feature = "led")]
#[embassy_executor::task]
pub async fn status_led_task(ssd: &'static Ssd, pin: &'static mut dyn crate::led::OutputPin<Error = Infallible>, active_low: bool) {
    match ssd.status_led_task(pin, active_low).await {}
}

/// Feed the hardware watchdog while the firmware makes progress (see `watchdog.rs`).  Board specific: wrap the HAL
/// watchdog in a [`crate::watchdog::Watchdog`] and spawn this yourself.
#[embassy_executor::task]
pub async fn watchdog_task(ssd: &'static Ssd, wd: &'static mut dyn crate::watchdog::Watchdog) {
    match ssd.watchdog_task(wd).await {}
}

/// Spawn every firmware task.
pub fn spawn_all(spawner: Spawner, ssd: &'static Ssd) {
    spawner.spawn(dispatcher_task(ssd).unwrap());
    for id in 0..SSD_NUM_CTX {
        spawner.spawn(worker_task(ssd, id).unwrap());
    }
    for ch in 0..DMA_NUM_CHANNELS {
        spawner.spawn(dma_engine_task(ssd, ch).unwrap());
    }
    spawner.spawn(bg_task(ssd).unwrap());
    spawner.spawn(admin_task(ssd).unwrap());
    #[cfg(feature = "coalescing")]
    spawner.spawn(irq_coalescer_task(ssd).unwrap());
}
