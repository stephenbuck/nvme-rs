//! Firmware image management and boot.

pub mod fwupdate;
pub mod boot;
#[cfg(feature = "bootpart")]
pub mod bootpart;
