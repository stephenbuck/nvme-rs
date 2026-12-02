//! Command sets and command execution, one directory per set:
//!
//! | directory | contents | Cargo feature |
//! |---|---|---|
//! | `nvm/` | NVM command set, shared DMA helpers | always |
//! | `pi/` | protection information | `pi` (run time) |
//! | `kv/` | Key Value | `kv` |
//! | `zns/` | Zoned Namespace | `zns` |
//! | `cs/` | Computational Storage: `compute`, `csvm`, `ebpf` | `cs`, `cs-csvm`, `cs-ebpf` |
//! | `tcg/` | TCG Opal | `tcg` |
//! | `vendor/` | vendor commands | `vendor` |
//!
//! Every module keeps its old path (`crate::opal`, `crate::compute`, ...) through the re-exports below.

pub mod nvm;
pub mod pi;
pub mod kv;
pub mod zns;
pub mod cs;
pub mod tcg;
pub mod vendor;

pub use cs::*;
pub use nvm::*;
pub use tcg::*;
