//! NVMe Key Value command set (one key-value namespace at a pool NSID, FID 20h).
//!
//! `real.rs` is the implementation (Cargo feature `kv`); `stub.rs` stands in for it when the feature is off, with the same names doing nothing,
//! so the controller code that calls into this set needs no `cfg` at its call sites.

#[cfg(feature = "kv")]
mod real;
#[cfg(feature = "kv")]
pub use real::*;
#[cfg(not(feature = "kv"))]
mod stub;
#[cfg(not(feature = "kv"))]
pub use stub::*;
