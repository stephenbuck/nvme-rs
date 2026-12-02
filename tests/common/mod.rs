//! Helpers shared by the integration tests (`mod common;` at the top of a test file).
#![allow(dead_code)]

use core::future::Future;
use ssd_dma_fw_embassy::{sim, Ssd};

/// Run `body` against `ssd` on the simulated clock.
pub fn run<R>(ssd: &Ssd, body: impl Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

/// Drive a future that never really suspends (the model media, an immediately ready driver) to completion.
pub fn bo<F: Future>(f: F) -> F::Output {
    embassy_futures::block_on(f)
}
