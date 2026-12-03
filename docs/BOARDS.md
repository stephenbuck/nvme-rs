# Boards: one core, several targets

**Status.** The library builds and its tests pass for the simulator (`target-sim` / the default test features).  `target-pciem-linux`, `target-rp2040` and `target-rp2350`
select feature sets that were **checked to compile as a library on the host only** (the RP sets without `executor` / `embedded-storage`, whose crates were unavailable offline): no ARM toolchain, board, PCIem kernel module or network (so no embassy-rp) was available, so
`boards/rp2040/`, `boards/pico2/` and `pciem-host/` were never built.

## The seam

The firmware core (`Ssd`, the FTL, the command sets) never names a chip.  A board supplies:

| what | trait / type | simulator | PCIem (Linux) | RP2040 / RP2350 |
|---|---|---|---|---|
| media | `Media`, `NandDriver`, `BlockingNor` | RAM NAND model | RAM NAND model | `NorNand` over the on-chip QSPI flash |
| host link | `PciemDevice` / in-process host API | in-process | `LinuxPciem` on `/dev/pciem` | none (no PCIe): the shell |
| console | `ShellIo`, `UsbSerial`, `TelnetStream` | in-process terminal | stdin / stdout | USB CDC-ACM |
| clock | `embassy-time` driver | virtual (`sim`) | wall clock (`embassy-time` `std`) | 1 MHz hardware timer |
| status LED | `embedded_hal::digital::OutputPin` | none | none | GPIO 25 |

`src/platform.rs` holds the list of targets, rejects more than one, and exposes `platform::TARGET` and `platform::PLATFORM` (name, a one-line description, media kind, host link, virtual time) as constants; the shell's `board` prints them with the backends the board wired in.

## Selecting a target

| target | feature | crate | build |
|---|---|---|---|
| simulator | `target-sim` | this crate | `cargo run --release --features sim --bin shell`, `cargo test --release` |
| PCIem on Linux | `target-pciem-linux` | `pciem-host/` | `scripts/pciem_build.sh`, then `sudo pciem-host/target/release/pciem-host` |
| Raspberry Pi Pico (RP2040) | `target-rp2040` | `boards/rp2040/` | `cd boards/rp2040 && cargo run --release` |
| Raspberry Pi Pico 2 (RP2350) | `target-rp2350` | `boards/pico2/` | `cd boards/pico2 && cargo run --release` |

A `justfile` at the repository root has one recipe per row (`just sim`, `just test`, `just pciem`, `just rp2040`, `just rp2350`, `just check-all`).

`std` is only needed by the simulator and by `LinuxPciem`.  The PCIem queue engine (`pciem`) is `no_std`; the Linux backend is the separate `pciem-linux` feature.

## Testing the hardware path without hardware

* Keep the register-level code behind the trait; run the same test suite against the simulated implementation, and against a fake that implements the real trait over a RAM register file (the NOR fake in the test suite is an example).
* The simulator is more forgiving than silicon (instant erase, no bit errors, ordered DMA).  Use the fault-injection commands (`inject`, the bad-block table) to exercise failure paths before the board does, and `nand` to see the flash counters.
* Only a few tests need the board (a real erase / program cycle, USB enumeration); mark them and run them there.

## Adding a board

1. Add `target-<name>` to `Cargo.toml` (the features the board needs) and to the exclusion list in `src/platform.rs`.
2. Add a `Target` variant and a `PLATFORM` row (with the description `board` shows).
3. Create `board-<name>/` with `Cargo.toml` (depending on this crate with only that feature), `memory.x`, `.cargo/config.toml` (target and runner), and `src/main.rs` that builds the media driver and console and calls `tasks::spawn_all`.
4. Document the chip's limits (RAM, flash map, atomics) in `docs/<NAME>.md`.
