# Investigation: removing the simulation code

Status: **investigated, then partly implemented** (see "Implemented: the `host` feature" at the end).  Line counts are `wc -l` over `src/`; the classification is my reading of the code.

## What "simulation" is here

The crate is the firmware of an *SSD emulator*, so two different things are called simulation:

1. **The emulated drive** (NAND array in RAM, its timing, the ECC / bad-block model, controller DRAM, the DMA engine's bus
   windows).  On a real board this is the *product*: the MCU pretends to be an SSD.  It stays.
2. **Test-bench scaffolding**: the virtual-time driver, the in-process "host", host-side helper APIs, the PCIem bridge, the demo and workload
   generators.  This is what can be removed from a firmware image.

## Inventory (what exists today)

| Part | Lines | Gate today | On a board |
|---|---|---|---|
| `sim.rs` virtual-time `embassy-time` driver and runner | 137 | `sim` | replaced by the chip's time driver (already so) |
| `transport/pciem.rs` + `pciem-host/` host bridge | 1149 | `pciem` | not needed |
| `workload.rs`, `bin/demo.rs` | 227 | none / bin | not needed |
| `controller/host/` in-process host: submit / wait / host memory allocation | 408 | **none** | not needed, but `Ssd` internals are shaped by it (host window in `BusMemory`, tickets) |
| Host-side helper methods written next to each feature (`ns_create`, `fdp_set`, `rsv_*`, `zns_*`, `kv_*`, Opal client, PRP / SGL builders, TCP / RDMA client halves, `SimTerminal`, MCTP host) | ~ 1000 `pub fn` in `src/` in all, of which several hundred are host helpers | **none** | not needed |
| `hw/nand.rs` NAND model, `hw/dma_hw.rs` bus memory + DMA engine model | 328 + 420 | none | the emulated drive: keep; the DMA engine model is where a real DMA IP block would go |
| `hw/pcie.rs`, `cmb.rs`, `hmb.rs`, `otp.rs`, `adc.rs` | 593 + 333 + 346 + 370 + 416 | feature per module | register models: firmware logic over a model; real hardware replaces the model, not the logic |
| Hardware drivers behind traits (`NorFlash`, `Watchdog`, `AdcChannel`, `ShellIo`; LEDs take an embedded-hal `OutputPin`, `RecordingPin` in tests; DMA data moves through `DmaCopy`) | n/a | traits | already a HAL boundary |

## How entangled it is

* **Time.**  124 `sleep_ns` / `sleep_until_ns` calls: firmware computes analytic completion instants (die busy-until, bus busy-until)
  and sleeps to them.  That is the emulation's latency model, not a hardware wait; it is kept on a board (that is what makes it look like an SSD).
* **NAND.**  `Ftl` owns a concrete `Nand` and calls it synchronously (`program` returns a completion instant).  Only 23 call sites outside `nand.rs`,
  so a `NandHw` trait would be cheap, but nothing needs it unless the NAND leaves RAM.
* **Memory.**  59 `self.mem.borrow()` sites treat controller DRAM as a byte array; host memory is reached by bus address through `BusMemory::locate`.
  With a real host over PCIe the host window is hardware (`ext_host` already exists for PCIem).  The host-window `Vec` (4 MiB) is what the board would not have.
* **Host API.**  The in-process host API lives in `impl Ssd` blocks next to the firmware, uses private state, and is used by **every test**
  (70 test files).  It is not behind a feature, so a board image carries it (dead code is dropped by the linker only if nothing public references
  it; `pub` items in a library stay when the board links the lib and uses `tasks::spawn_all`, so most is removed, but this is not measured here).

## Options

1. **Feature `host-api` (cheapest).**  `#[cfg(feature = "host-api")]` on `controller/host/`, the host halves of each module, `workload`, `SimTerminal`; `sim` implies it.
   The firmware builds without the in-process host.  Work: ~150-200 mechanical gates and splitting impl blocks that mix firmware and host helpers; risk: moderate, tests keep working with `sim`.
   Result: smaller source in a board build; whether the binary shrinks must be measured with the real target.
2. **Move test scaffolding to a second crate (`ssd-sim`).**  Host helpers become extension traits implemented there; `Ssd` internals they use become `pub` with a `#[doc(hidden)]` accessor module.
   Cleaner, but changes ~1000 signatures' visibility and every test's imports.  Large.
3. **Replace the models with HAL traits** (`NandHw`, `BusHw`/DMA, `HostMemory`) and keep emulation as one implementation.  Only worthwhile if
   the NAND or DMA becomes real hardware; the DMA-hardware model (`DmaHw` registers) is the intended seam.  Large, and it needs a target to test against.
4. **Do nothing** and rely on the linker: measure first.  Build `boards/template` for an ARM target with and without the unused host API (needs the
   target and packages: not available in this chat).

## Recommendation

Do option 1 in two steps: gate `workload.rs`, `bin/demo.rs` and `SimTerminal` first (self-contained, ~700 lines), then `controller/host/` and the per-module host halves;
measure the board image before going further.  Keep the NAND / DMA / time models: they are the emulation.

## Not done / unknowns

No gating was tried, so entanglement beyond the grep counts above is unmeasured (impl blocks that mix host and firmware code will need splitting; `Ssd::drive`,
`host_alloc` and `BusMemory` initialisation are used by boot paths too).  No binary-size or RAM measurement: there is no ARM target here.

## Implemented: the `host` feature

`host` (implied by `sim` and `pciem`) removes the **host driver library** from a firmware build; `sim` additionally brings the virtual-time driver, the
terminal and the demo.  Build the firmware alone with `cargo fw-check` (or `cargo build --lib`); the simulator and tests with `--features sim` (`cargo sim-test`).

**Always compiled (the seam)** - things the controller itself uses, so a board needs them or an equivalent:

| Item | Why it stays |
|---|---|
| `HostState` (completion signals, outstanding count), `complete` | the controller's completion path |
| `submit_raw`, `submit_sqe`, `submit_sqe_x`, `submit`, `submit_on`, `submit_cmd`, `submit_fused_half`, `is_complete`, `wait`, `execute_*` | the I/O entry used by the TCP / RDMA / PCIem transports (capsule -> SQE) |
| `admin_submit`, `admin_submit_inner`, `admin_wait`, `admin`, `create_io_queue_pair*`, `delete_io_queue_pair`, `tcg_exchange`, `fw_commit` | the admin entry used by the same transports and by the shell |
| `host_alloc`, `host_with`, `host_fill`, `host_copy_in`, `host_copy_out` | bus-memory access (HMB lists, PRP / SGL walks): the simulated "host RAM" view of the DMA model |

**Behind `host`** - ~110 typed client helpers that only build commands for the seam and parse the replies: `identify_*`, `get_log_page*`, `get_feature` /
`set_feature`, `ns_create` / `ns_attach` / ..., `kv_*`, `zns_*`, `opal_*`, `cp_*` / `slm_*`, `rsv_*`, `hmb_*`, `fw_download*`, `virt_*`, `migration_*`, `fdp_*`,
`hbs_*`, `pel_*`, `telemetry_*`, `self_test_*`, `lockdown`, ... , plus `workload`.  Selection rule: a public `impl Ssd` method whose body calls the seam
(`self.admin(`, `self.execute*(`, `self.submit*(`, `self.wait(`), then everything that only exists to serve those (found by compiling and gating each failing
function until clean, public functions only; private failures were reviewed by hand).

**Checked** (stand-in crates): the library builds with default features, with `--no-default-features`, with `+host`, and with `+sim,pciem`; the whole test
suite (all `required-features = ["sim"]`) runs with the helpers behind the feature.

**Not done - what a real board still has to provide**: a replacement for the in-process seam.  The seam above is still the controller's *only* front end
(commands arrive through `submit_sqe` / `admin_submit_inner`, and leave through `HostState::complete`); `HostState` and the `host_*` memory helpers
remain even with `host` off.  A hardware front end (SQ memory in the host, doorbell interrupts, PCIe DMA) would sit behind a `FrontEnd` trait
(`fetch_sqe`, `post_cqe`, `host_read`, `host_write`) that this crate does not define yet.  Also still compiled with `host` off: the simulated host memory
in `BusMemory` and the PCIe model.


## Implemented: the rest of the simulator scaffolding behind `host`

With `host` off (firmware build) these are no longer compiled:

* **Initiator halves of the transports**: TCP `Pdu`, `parse_pdus`, `ic_req`, `capsule`, `h2c_data`, `TcpReply`, `tcp_init` / `tcp_exec` / `tcp_connect`;
  RDMA `rdma_exec`, `rdma_open`, `rdma_cm_request`, `rdma_capsule`, `sqe_*_keyed`; Fabrics `sqe_*` and `connect_data`; MCTP `mctp_request`,
  `mctp_control_request`, `mi_*`; the `FabricsPort` initiator helpers (`tcp_init`, `tcp_connect`, `rdma_open`).
* **Simulated hardware** that implements the HAL traits: `SimAdc`, `SimNor`, `SimWatchdog`, `SimTerminal`.
* **Test harness runners**: `Ssd::drive`, `drive_with_adc` / `_led` / `_nor` / `_status_led`; `sim::spawner()` for executor tasks and `embassy-supervisor` graphs.

Still compiled with `host` off, deliberately: the target side of every transport, `FabricsPort` routing, the emulated drive (NAND, DMA model, PCIe
model), fault injection (`nand.inject_*`, `zns_inject_*`, `pcie_inject`; the `inject` shell command uses them), and the seam listed above.
The simulated host RAM in `BusMemory` is also still there: removing it needs the `FrontEnd` trait that this crate does not define.
Checked: default, `+host`, `+sim,pciem,defmt,tcg`, `--no-default-features`, `+tcp`, `+rdma,mctp,smbus,shell` all build; the full suite passes (882 tests).
