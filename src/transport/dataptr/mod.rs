//! Data pointers: PRP lists (always) and SGLs (feature `sgl`).

pub mod pagepool;
pub mod prp;
#[cfg(feature = "sgl")]
pub mod sgl;
