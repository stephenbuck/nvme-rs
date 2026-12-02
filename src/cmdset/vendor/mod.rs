//! Vendor specific admin / I/O opcodes, log pages and features.
//!
//! `real.rs` is the implementation (Cargo feature `vendor`); `stub.rs` stands in for it when the feature is off, with the same names doing nothing,
//! so the controller code that calls into this set needs no `cfg` at its call sites.

#[cfg(feature = "vendor")]
mod real;
#[cfg(feature = "vendor")]
pub use real::*;
#[cfg(not(feature = "vendor"))]
mod stub;
#[cfg(not(feature = "vendor"))]
pub use stub::*;
