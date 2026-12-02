//! NVMe over Fabrics: the shared Fabrics commands and connection port (`tcp` or `rdma`), NVMe/TCP (`tcp`), NVMe/RDMA (`rdma`).

#[cfg(any(feature = "tcp", feature = "rdma"))]
pub mod fabrics;
#[cfg(any(feature = "tcp", feature = "rdma"))]
pub mod port;
#[cfg(feature = "tcp")]
pub mod nvmetcp;
#[cfg(feature = "tcp")]
pub mod discovery;
#[cfg(feature = "tcp")]
pub mod auth;
#[cfg(all(feature = "tcp", feature = "std"))]
pub mod net;
#[cfg(feature = "rdma")]
pub mod nvmerdma;
