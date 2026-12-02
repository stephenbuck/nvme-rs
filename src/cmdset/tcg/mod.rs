//! TCG Storage: the Opal SSC (Security Send / Receive, range locking), feature `tcg`.

#[cfg(feature = "tcg")]
pub mod opal;
#[cfg(not(feature = "tcg"))]
#[path = "opal_stub.rs"]
pub mod opal;
