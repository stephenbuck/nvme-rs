# Flashing, debugging and logging with probe-rs and defmt

**Status: configuration files only.**  Nothing here was run: no ARM target, probe, board or network was available.  The
library itself is tested on the host against simulated hardware.

## Pieces
| File | What it does |
|---|---|
| `src/log.rs`, feature `defmt` | log macros that expand to `defmt::{trace,debug,info,warn,error}!` with the feature, to nothing without it |
| `.cargo/config.toml` | `runner = "probe-rs run --chip ..."` for bare-metal ARM targets only, and `DEFMT_LOG=info`; host builds ignore it |
| `Embed.toml` | `cargo embed` settings: flash, reset, RTT up channel 0 decoded as defmt |
| `board-template/` | stand-alone skeleton binary: `memory.x`, `build.rs` (defmt linker script), `defmt-rtt`, `panic-probe`, `embassy-executor` + `tasks::spawn_all` |

## Use
1. `rustup target add thumbv7em-none-eabihf` (match your core) and `cargo install probe-rs-tools`.
2. Edit the chip name in `.cargo/config.toml` and `Embed.toml` (`probe-rs chip list`), the memory map in `board-template/memory.x`,
   and add your HAL to `board-template/Cargo.toml`.
3. From `board-template/`: `cargo run --release --target thumbv7em-none-eabihf` flashes, resets and prints the defmt log;
   or `cargo embed --release --target thumbv7em-none-eabihf`.  Debug with `probe-rs gdb` / the VS Code probe-rs extension.
4. `DEFMT_LOG=debug cargo run ...` also logs every admin command.

## What is logged
`error`: failed NOR flush, boot fallback to another image.  `warn`: failed admin command (opcode, status), temperature
warning, trial image reverted.  `info`: controller reset, power cycle, sanitize start, firmware activation, shell session,
temperature back in range.  `debug`: each successful admin command.  `NvmeStatus`, `Status`, `Op`, `HostError`, `NvmeVersion`,
`BootState` and `StatusKind` derive `defmt::Format` under the feature.

## Limits
- The log macros accept `{}` placeholders and primitive / `&str` arguments only (valid for both defmt and `core::fmt`).
- `defmt` is compiled against a hand-written stand-in here (macros that type-check their arguments, a derive that emits an
  empty impl), **not the real crate**: format-string and `Format` bound errors the real macros would catch can slip through.
- The model's device DRAM, FTL tables and NAND bookkeeping need RAM: check the linked size against your part.  The library's
  host-side models (`SimTerminal`, host builders) are meant for `sim` builds, not for the board.
- `board-template` has never been built; HAL initialisation, time driver, LED, NOR, UART are TODOs.
