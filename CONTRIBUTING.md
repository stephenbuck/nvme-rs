# Contributing

Thanks for looking at this project.  It is an SSD-emulating NVMe controller firmware on Embassy (`no_std + alloc`), tested on the host against a simulated NAND
array, a virtual clock and stand-ins for the hardware.  Before sending a change, please read the **status** section: a lot of it is unverified on real hardware.

## What is and is not verified

* Verified: the library's behaviour on the host (`cargo test`), including the simulated drive, the FTL, the shell, the NOR persistence and the new flash-media driver
  (with a RAM fake that enforces NOR rules and cuts power at many points).
* **Not** verified: anything that needs a target or a device: the board crates (`boards/template/`, `boards/pico2/`), the Embassy HAL / USB / network adapters, real flash, a real
  NVMe host.  Spec details (register layouts, field positions, log pages, command opcodes) are written from memory of the NVM Express specifications and have not been
  checked against them.  If you have the specification, corrections are very welcome and are the most valuable kind of contribution.
* Say in your pull request what you tested and how.  "Compiled only" and "tested against the simulator" are both fine; claiming more than that is not.

## Setting up

```sh
cargo test --release --features sim                                   # the default drive
cargo test --release --features sim,pciem,defmt,usb,telnet            # more of the optional parts
cargo test --release --features sim,pciem,defmt,usb,telnet,nor-media,nand-async,bootpart
cargo clippy --release --all-targets -- -D warnings
```

* Each test builds its own drive (tens of MiB), so `-- --test-threads=4` helps on a small machine.
* Cargo features are additive and gate optional parts of the firmware.  Most test files have `required-features` in `Cargo.toml`: if a test is "missing", enable its feature.
  `docs/FEATURES.md` lists every feature and what changes when it is off.
* Size sets (`size-tiny`, `size-psram`) change `config.rs` constants; the test suite assumes the default size, apart from the flash-media tests.
* The minimum supported Rust version is 1.75 (`rust-version` in `Cargo.toml`); CI checks it.

## Making a change

1. Open an issue first for anything larger than a fix, especially a new feature: the crate is already wide, and every optional part has to be gated, documented and tested.
2. A new optional part: a Cargo feature (additive, off by default unless it belongs in a profile), a stand-in (or a `cfg` arm) so the firmware compiles with it off, tests
   (`required-features` in `Cargo.toml`), and a row in `docs/FEATURES.md`.  Look at `bootpart` or `nor-media` for the shape.
3. Keep the code `no_std + alloc`: no `std` in the library outside the `std` / `sim` / `host` features, and prefer not to allocate on the data path.
4. Write tests that fail without your change.  Tests that touch the simulated drive use `tests/common` (`run`, `bo`).
5. Documentation lives in `docs/`.  Describe behaviour and limits honestly, including what is not done.
6. `cargo clippy --release --all-targets -- -D warnings` must be clean in the configurations CI uses (`.github/workflows/ci.yml`).

## Commit and pull request style

* One logical change per pull request; a short imperative subject line; the body says why.
* If your change touches register layouts, log pages, command fields or other spec details, cite the specification section you took them from.
* By contributing you agree that your work is released under the project's MIT license (`LICENSE`).

## Reporting problems

Open an issue with the feature set you built with, the command you ran, and the output.  For anything with security implications (the Opal / TCG, root-of-trust, firmware
update and secure-boot code), please do not open a public issue until there has been a chance to fix it; there is no dedicated security contact yet, so say so in a minimal issue
and ask for one.
