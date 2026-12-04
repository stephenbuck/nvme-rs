//! Helpers shared by the integration tests (`mod common;` at the top of a test file).
#![allow(dead_code)]

use core::future::Future;
use nvme_rs::{sim, Ssd};

/// Run `body` against `ssd` on the simulated clock.
pub fn run<R>(ssd: &Ssd, body: impl Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

/// Drive a future that never really suspends (the model media, an immediately ready driver) to completion.
pub fn bo<F: Future>(f: F) -> F::Output {
    embassy_futures::block_on(f)
}

/// A new drive for the whole test: leaked, so a body run on it (and a later boot from the same NOR) can borrow it as `'static`.
pub fn leaked() -> &'static Ssd {
    Box::leak(Box::new(Ssd::new()))
}

/// Run `body` on `ssd` with the NOR flash `f` mounted (its records restored first, as at a board's boot).
#[cfg(feature = "host")]
pub fn boot_on<R>(ssd: &'static Ssd, f: &nvme_rs::nor::SimNor, body: impl Future<Output = R>) -> R {
    sim::run(ssd.drive_with_nor(f.clone(), body)).expect("mount")
}

/// A new drive booted from the NOR flash `f`, running `body`.
#[cfg(feature = "host")]
pub fn boot_with<R, B: Future<Output = R>>(f: &nvme_rs::nor::SimNor, body: impl FnOnce(&'static Ssd) -> B) -> R {
    let ssd = leaked();
    boot_on(ssd, f, body(ssd))
}

// ---- Opal ---------------------------------------------------------------------------------------------------------------

/// The SID password the Opal tests take ownership with.
#[cfg(feature = "tcg")]
pub const SID: &[u8] = b"sid-secret";

/// Take ownership (SID = [`SID`]) and activate the Locking SP (Admin1's password is then [`SID`] too).
#[cfg(all(feature = "tcg", feature = "host"))]
pub async fn activate(ssd: &Ssd) {
    ssd.opal_take_ownership(SID).await.unwrap();
    ssd.opal_activate(SID).await.unwrap();
}

/// A write session of the Locking SP as Admin1.
#[cfg(all(feature = "tcg", feature = "host"))]
pub async fn admin1(ssd: &Ssd) -> nvme_rs::opal::TcgSession {
    ssd.opal_start_session(nvme_rs::opal::UID_LOCKING_SP, true, Some((nvme_rs::opal::UID_AUTH_ADMIN1, SID))).await.unwrap()
}
