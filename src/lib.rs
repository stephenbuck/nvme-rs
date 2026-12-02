//! # SSD-emulating DMA controller firmware on Embassy
//!
//! The firmware is a set of cooperating `async` tasks:
//!
//! ```text
//!  host ──submit──► SQ channel ─► dispatcher ─► worker 0..N ──► FTL ─► NAND model
//!   ▲                                              │  ▲
//!   └──── per-command completion Signal ◄──────────┘  └─ DMA driver ─► DMA engine task (per channel)
//!                                  background GC / wear-leveling task
//!  host ──admin_submit──► admin SQ channel ─► admin task  (Identify, logs, features, queues, AER, format)
//! ```
//!
//! * `no_std` + `alloc`: runs under any Embassy executor.  Time comes from
//!   `embassy-time`; on hardware that is the chip's time driver, in tests it is
//!   the deterministic virtual-time driver in [`sim`] (feature `sim`).
//! * No global state: everything is owned by one [`Ssd`] value and shared by
//!   `&Ssd` between tasks (interior mutability via `RefCell`/`Cell`, never held
//!   across an `.await`).
//!
//! ```ignore
//! // host-side simulation (feature "sim")
//! let ssd = Ssd::new();
//! ssd_dma_fw_embassy::sim::run(ssd.drive(async {
//!     let buf = ssd.host_alloc(4096);
//!     ssd.host_fill(buf, 4096, 0xAB);
//!     assert_eq!(ssd.write(100, 1, buf).await, Status::Success);
//!     assert_eq!(ssd.read(100, 1, buf).await, Status::Success);
//! }));
//! ```
#![no_std]

extern crate alloc;

#[macro_use]
mod log;
#[cfg(feature = "log-text")]
pub mod logring;
pub mod platform;
#[cfg(feature = "std")]
extern crate std;

pub mod hw;
pub mod transport;
pub mod cmdset;
pub mod features;
pub mod firmware;
pub mod virtualization;
pub mod controller;
pub mod console;
pub mod crypto;
pub mod util;
pub mod wire;
pub mod heapstat;

// Every module is also available at the crate root (`ssd_dma_fw_embassy::ftl`, `crate::ftl`), whatever directory it lives in.
pub use hw::*;
pub use transport::*;
pub use cmdset::*;
pub use features::*;
pub use firmware::*;
pub use virtualization::*;
pub use controller::*;
pub use crypto::*;
#[allow(unused_imports)] // nothing in console is exported without the `shell` feature
pub use console::*;

pub mod config;
pub mod sync;
pub mod time;
pub mod types;
#[cfg(feature = "host")]
pub mod workload;

#[cfg(feature = "sim")]
pub mod sim;
#[cfg(feature = "executor")]
pub mod tasks;

pub use system::Ssd;
pub use nvme::{AdminCmd, AdminCqe, AdminTicket, NvmeStatus, NvmeVersion, StatusSet, StatusText};
pub use types::{Cqe, HostError, Op, Sqe, Status, Ticket};
