//! Data pointers and wire transports, one directory per family:
//!
//! | directory | contents | Cargo feature |
//! |---|---|---|
//! | `dataptr/` | PRP, SGL | always, `sgl` |
//! | `nvmf/` | Fabrics commands, port, NVMe/TCP, NVMe/RDMA | `tcp`, `rdma` |
//! | `mgmt/` | MCTP / NVMe-MI, SMBus | `mctp`, `smbus` |
//! | `pciem.rs` | PCIem host transport | `pciem` |
//!
//! Every module keeps its old path (`crate::prp`, `crate::nvmetcp`, `crate::mctp`, ...) through the re-exports below.

pub mod dataptr;
pub mod nvmf;
pub mod mgmt;
#[cfg(feature = "pciem")]
pub mod pciem;
#[cfg(feature = "vfio-user")]
pub mod vfio_user;

pub use dataptr::*;
#[allow(unused_imports)] // empty without `tcp` and `rdma`
pub use nvmf::*;
#[allow(unused_imports)] // empty in builds without the management transports
pub use mgmt::*;
