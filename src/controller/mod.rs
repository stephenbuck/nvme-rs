//! Controller core: registers, admin and I/O command paths, namespaces, the `Ssd` type, the service supervisor.

pub mod subsystem;
pub mod system;
pub mod regs;
pub mod fw;
pub mod host;
pub mod nvme;
pub mod admin;
pub mod ns;
pub mod optional;
pub mod supervisor;
