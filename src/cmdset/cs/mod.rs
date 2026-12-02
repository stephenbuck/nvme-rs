//! NVMe Computational Storage: Compute (NSID 2) and Subsystem Local Memory (NSID 3) namespaces, programs, memory range sets.
//!
//! * `compute.rs` (feature `cs`): the command sets and the controller state; `compute_stub.rs` stands in when it is off.
//! * `csvm.rs` (feature `cs-csvm`): the CSVM bytecode program type.
//! * `ebpf.rs` (feature `cs-ebpf`): the eBPF program type.

#[cfg(feature = "cs")]
pub mod compute;
#[cfg(not(feature = "cs"))]
#[path = "compute_stub.rs"]
pub mod compute;
#[cfg(feature = "cs-csvm")]
pub mod csvm;
#[cfg(feature = "cs-ebpf")]
pub mod ebpf;
