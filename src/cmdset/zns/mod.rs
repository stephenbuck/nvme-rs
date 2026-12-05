//! NVMe Zoned Namespace command set (one zoned namespace, at a pool NSID).
//!
//! `real.rs` is the implementation (Cargo feature `zns`); `stub.rs` stands in for it when the feature is off, with the same names doing nothing,
//! so the controller code that calls into this set needs no `cfg` at its call sites.

#[cfg(feature = "zns")]
mod real;
#[cfg(feature = "zns")]
pub use real::*;
#[cfg(not(feature = "zns"))]
mod stub;
#[cfg(not(feature = "zns"))]
pub use stub::*;
