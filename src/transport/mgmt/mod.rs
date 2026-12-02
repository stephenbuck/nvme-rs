//! Out-of-band management transports: MCTP / NVMe-MI (feature `mctp`; `mctp_stub.rs` stands in when it is off) and the SMBus binding (`smbus`, needs `mctp`).

#[cfg(feature = "mctp")]
pub mod mctp;
#[cfg(not(feature = "mctp"))]
#[path = "mctp_stub.rs"]
pub mod mctp;
#[cfg(feature = "smbus")]
pub mod smbus;
