//! NVMe Computational Storage: Compute (NSID 2) and Subsystem Local Memory (NSID 3) namespaces, programs, memory range sets.
//!
//! * `compute.rs` (feature `cs`): the command sets and the controller state; `compute_stub.rs` stands in when it is off.
//! * `runtime.rs` (feature `cs`): the [`runtime::ProgramRuntime`] trait, what runs a downloadable Program Type, and the dispatch
//!   over the compiled-in runtimes.
//! * `ebpf.rs` (feature `cs-ebpf`): the eBPF program type.

#[cfg(feature = "cs")]
pub mod compute;
#[cfg(not(feature = "cs"))]
#[path = "compute_stub.rs"]
pub mod compute;
#[cfg(feature = "cs")]
pub mod runtime;
#[cfg(feature = "cs-ebpf")]
pub mod ebpf;
