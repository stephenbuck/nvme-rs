# SSD-emulating DMA controller firmware on Embassy

The SSD firmware from `../ssd-dma-fw` (C) and `../ssd-dma-fw-rs` (std Rust),
converted to **Embassy**: the firmware is a set of `async` tasks coordinated
with `embassy-sync` channels/signals and timed with `embassy-time`. It is
`no_std + alloc`, so the same code runs under any Embassy executor, or on a PC
under a deterministic virtual-time driver for tests and benchmarks.

> **Verification status — please read.**
> The crate builds and its whole test suite passes against the **real** crates from
> crates.io: `embassy-sync` 0.8, `embassy-executor` 0.10, `embassy-time` 0.5,
> `embassy-futures` 0.1, `embassy-time-driver` 0.2 and `defmt` 1.  (The first versions
> were written offline against hand-written stand-ins; those are gone.)  The
> `boards/pico2` firmware crate (RP2350) builds for its target
> (`thumbv8m.main-none-eabihf`), but **nothing has run on a
> board yet**: timing, stack use and the HAL glue are unverified on hardware.
> `boards/template` compiles but needs a HAL (time driver, flash, pins) to link.

```
cargo test --release --features sim          # 708 tests in 53 files (default features), virtual time
cargo run  --release --features sim --bin demo   # benchmark
```
Rust 1.75+. Dependencies: `embassy-time 0.5`, `embassy-sync 0.8`,
`embassy-futures 0.1` (+ optional `embassy-time-driver 0.2`
for `sim`, `embassy-executor 0.10` for `executor`, `defmt 1` for `defmt`).  The
boards use `embassy-rp 0.9`.

## NVMe admin command set (spec 1.4 to 2.4)

The controller can present itself as any NVMe Base Specification revision from
**1.4 to 2.4** (`Ssd::with_version(NvmeVersion::V2_1)`; `Ssd::new()` is 2.4) and
has an admin queue next to the I/O queues: Identify, Get Log Page (supported
pages, error, SMART/health, firmware slot, commands & effects, sanitize status),
Set/Get Features (including a working volatile-write-cache switch and interrupt
coalescing), Create/Delete I/O queues, Abort, Async Event Requests, Format NVM
and Block Erase Sanitize. What differs between revisions, which newer-spec
additions are implemented and which are not (and why), and the deliberate
simplifications are in **`docs/NVME.md`**.

## Computational command sets (NVMe 2.0+)

Computational Programs (CSI 04h) and Subsystem Local Memory (CSI 03h), 1.3
revisions: NSID 2 / 3, Load Program, Program Activation Management, Memory Range
Set Management, Execute Program, SLM Read/Write/Fill/Copy, the Program List /
Downloadable Program Types / Memory Range Set List logs, per-command-set Identify
and effects logs.  Four built-in programs (CRC-32, count byte, fill, sum) plus
downloadable eBPF programs (verifier and interpreter, `ebpf.rs`), run by one arbitrated
compute engine.  Design, my assumptions and what is not implemented:
**`docs/COMPUTE.md`**.

## Key Value command set (NVMe 2.0+)

CSI 01h per the KV Command Set 1.0e: Store, Retrieve, List, Delete, Exist, Identify, Key Value
Configuration feature.  A new drive has no key-value namespace: Namespace Management creates them (one or more) with a capacity, at the
lowest free pool NSID (4..=16), and deletes it.  The store is a compile-time backend: redb in a host
file (`kv-redb-file`, the `sim` default), a record log on the drive's own flash
(`kv-nand`: survives power cuts, compacted as it fills), or a stub (`kv-stub`); its limits on key and
value length and key count are the backend's.  Erased by Format / Sanitize. See **`docs/KV.md`**.

## Zoned Namespace command set (NVMe 2.0+)

CSI 02h per the ZNS Command Set 1.2, zoned namespaces that Namespace Management creates (none on a new drive), each a run of whole zones of the 16 zones of 64 blocks (capacity 56), max 6 active / 4 open per namespace,
Zone Management Send / Receive, Zone Append, full zone state machine with implicit close, Read Only / Offline
zones, persistence across power cycles, Format / Sanitize. See **`docs/ZNS.md`** (incl. what is not implemented).

## PRP page pool and page list

Commands can carry PRP1 / PRP2 (incl. chained PRP lists) instead of a contiguous buffer. Firmware resolves them into a
`PageList` through a pool of controller-DRAM list pages and builds its DMA chains from that. See **`docs/PRP.md`**.

## Activity LED

`Ssd::led_task(pin, active_low)` blinks a GPIO on command activity (one blink per lone command, ~16 Hz under load).
Drives any embedded-hal `OutputPin`, so an Embassy HAL `gpio::Output` as it is (the Pico boards blink GPIO 25). See **`docs/LED.md`**.

## Status LED

`Ssd::status_led_task(pin, active_low)` shows the controller *state* on a GPIO (any embedded-hal `OutputPin`, like the activity LED, so an
`embassy_*::gpio::Output` drives it): fast blink on fault / critical warning, two flashes while firmware activates,
heartbeat when disabled, 1 Hz while starting, short dropout when thermally throttled, solid when ready, off after shutdown.
Tested with a recording pin; not run on a board. See **`docs/STATUSLED.md`**.

## Persistent features

Set Features with the Save bit now works without NOR flash: saved values are what a feature has after every controller reset and
power cycle; Get Features SEL 2 (saved) and SEL 3 (capabilities) are answered. Structured features plus replayed Set Features
for Keep Alive, HCTM, interrupt vector configuration, write atomicity and vendor features. See **`docs/PERSIST.md`**.

## Firmware update

Firmware Image Download / Commit admin commands, 3 firmware slots, replace / activate-at-reset / live activation with
a Firmware Activation Starting notice, Firmware Slot Information log, persistence across power cycles. See
**`docs/FWUPDATE.md`** (status codes there are from memory and need checking against the spec).

## Vendor specific commands

Registerable vendor admin / NVM I/O commands, log pages and features with all four data directions, PRP support,
simulated handler time, Commands Supported and Effects and AVSCC/NVSCC discovery, plus built-ins. See
**`docs/VENDOR.md`** (the NDT and AVSCC/NVSCC conventions are from memory and need checking against the spec).

## ADC temperature sensing

Embassy-style `AdcChannel` trait, RP2350 die diode and NTC conversions, oversampling with spike rejection, fault
detection, over / under temperature thresholds per sensor, events without I/O, and SMART temperature time
counters. See **`docs/ADC.md`** (SMART offsets and Get Features layout from memory; the HAL glue is untested).

## NOR flash persistence, boot, shell, supervisor

- **NOR flash** (`docs/NOR.md`): power-fail-safe record log plus image slots for SMART, error log, saved features and
  firmware images up to 1 MiB; async `NorFlash` trait shaped like `embedded-storage-async`, simulated chip with
  power-cut injection. The Embassy HAL adapter is untested.
- **Media trait** (`docs/MEDIA.md`): the controller reaches flash only through `trait Media` (`Ssd::with_media`).
- **Multi-core** (`docs/MULTICORE.md`): investigation only; recommended seam is a `Media` trait in front of the FTL.
- **embassy-embedded-hal** (`docs/EMBASSY_HAL.md`): board-level wiring of `BlockingAsync` to the NOR trait; never compiled.
- **Trial boot / revert** (`docs/BOOT.md`): `embassy-boot`-style state machine on NOR slots. Not the real crate.
- **Shell** (`docs/SHELL.md`): `status`, `smart`, `temp`, `fw`, `nor`, ... over any byte stream. Not the real `embassy-shell`.
- **Supervisor** (`docs/SUPERVISOR.md`, always built): NOR, ADC, LED, status LED, watchdog and shell services as workers for the `embassy-supervisor` crate (0.15): dependency-ordered start with readiness, reverse-order teardown, liveness heartbeats as a watchdog feed gate.
- **PCIem transport** (`docs/PCIEM.md`, `pciem-host/`, `scripts/pciem_*.sh`): lets a Linux host's `nvme` driver use the model through the PCIem kernel module; tested only against an in-process stand-in (`SimPciem`).
- **Watchdog** (`docs/WATCHDOG.md`): hardware watchdog feeder that stops feeding on a stuck command or a stale supervised service; `SimWatchdog` for tests.
- **Logging and probe-rs** (`docs/PROBE_RS.md`): optional `defmt` feature, runner / Embed configuration and a board template, none of it run on hardware.
- **Source layout**: `src/{controller,transport,cmdset,features,hw,firmware,virtualization,console,crypto}/` (see below); every module is also re-exported at the crate root.

## Namespace management

- **Namespace Management / Attachment** (`docs/NAMESPACES.md`): create and delete NVM namespaces (extents of the LBA space),
  attach / detach, Identify CNS 10h-13h, Changed Namespace List log and event, persisted in NOR. Compute, SLM, KV and ZNS
  namespaces stay fixed. NVMe 2.0+ only.

## More NVM I/O commands

- **Controller registers** (`docs/REGISTERS.md`): CAP / VS / CC / CSTS / AQA / ASQ / ACQ / INTMS / NSSR with enable, reset and shutdown state machines; control plane only, no MMIO.
- **Device Self-test** (`docs/SELFTEST.md`) and **Telemetry** logs 07h / 08h (`docs/TELEMETRY.md`).
- **SMBus / I²C binding** (`docs/SMBUS.md`): MCTP over SMBus with PEC, the NVMe-MI basic management read, target / controller traits for an Embassy HAL.
- **MCTP / NVMe-MI** (`docs/MCTP.md`): packets, control commands, MI commands, admin passthrough that works with the controller disabled.
- **Keep Alive** (`docs/KEEPALIVE.md`): command 18h and the KATO feature, with a fatal status on a missed keep alive.
- **File-backed media** (`docs/FILEMEDIA.md`, feature `file-media`): `FileNand`, the drive's flash in a host file, under the FTL via `Cached`; survives restarts. `ssd-dump` prints the flash, NOR, OTP and PMR files as JSON (and extracts firmware images from the NOR file); `ssd-sign` makes and checks signed firmware images (`docs/OTP_ROT.md`).
- **NAND controller** (`docs/NANDCTL.md`): command-level channel driver over a simulated ONFI die, BCH ECC (LDPC with `ecc-ldpc`), read retry, erase suspend, multi-plane and cache operations, vendor profiles.  Simulator only; no LDPC.
- **Bad blocks** (`docs/BBT.md`): `BbtNand` wrapper with a bad-block table on flash (factory marker scan, grown-bad records, erase refusal).  Simulator only; not wired into `Ssd` by default.
- **Power safety** (`docs/POWER_SAFETY.md`): torn program / erase model, checkpointed L2P with TRIM journal, bounded mount, atomic write groups, power-fail protection (`powerfail` shell command).  Simulator only.
- **APST** (`docs/POWER.md`): four power states, Autonomous Power State Transition, wake-up latency, residency.
- **eBPF** (`docs/EBPF.md`): second Computational Programs type, with verifier, interpreter and helpers.
- **UART** (`docs/UART.md`): 16550 model with FIFOs, baud timing and the shell on it.
- **TCG Opal** (`docs/OPAL.md`): Security Send/Receive, Level 0 Discovery, sessions, ownership, locking ranges, users, lock enforcement on I/O.
- **Metadata and protection information** (`docs/PI.md`): LBA formats with 0/8/64 byte metadata, PI types 1-3, PRACT, guard/app/ref checks.
- **Timestamp** (`docs/TIMESTAMP.md`) and **write atomicity** (`docs/ATOMICITY.md`, FID 0Ah, AWUN / AWUPF).
- **Feature Identifiers Supported and Effects log** (LID 12h, 2.0+).
- **Cargo features** (`docs/FEATURES.md`): `kv`, `cs`, `zns`, `tcg`, `mctp`, `shell`, `sgl`, `tcp`, `pcie`, `hmb`, `cmb`, `rdma`, `rsv`, `otp`, `rot`, `nswp`, `hbs`, `pel`, all on by default; `defmt`, `pciem`, `sim`, `std`, `executor` are opt-in.
- **PCIe function** (`docs/PCIE.md`, feature `pcie`): config space, BAR0 MMIO, link bandwidth, bus mastering, AER, FLR.
- **Host Memory Buffer** (`docs/HMB.md`, feature `hmb`) and **Controller Memory Buffer** (`docs/CMB.md`, feature `cmb`).
- **NVMe over RDMA** (`docs/RDMA.md`, feature `rdma`): queue pairs, CM private data, keyed SGLs with RDMA READ / WRITE, credits.
- **Reservations** (`docs/RSV.md`, feature `rsv`).
- **OTP fuses and root of trust** (`docs/OTP_ROT.md`, features `otp`, `rot`): lifecycle, signed firmware (LMS), secure boot, anti-rollback, attestation.
- Log pages and Identify data are built in PRP pool pages, not heap `Vec`s.
- **NVMe/TCP** (`docs/NVMETCP.md`): PDU framing, digests, Fabrics Connect / Property Get / Set / Disconnect, capsules, R2T, C2HData.
- **SGL** (`docs/SGL.md`): Data Block, Segment and Last Segment descriptors for I/O commands.
- **Lockdown (24h) and Cross-Controller Reset (38h)** (`docs/LOCKDOWN.md`, `docs/VIRT.md`).
- **Virtualization, SR-IOV, MSI-X, live migration** (`docs/VIRT.md`, `docs/SRIOV.md`, `docs/MSIX.md`, `docs/MIGRATE.md`).
- **Arbitration (RR / WRR), interrupt vector config, rate limiting, thermal management** (`docs/ARBITRATION.md`, `docs/RATELIMIT.md`, `docs/THERMAL.md`).
- **Doorbell Buffer Config, Get LBA Status, Directives** (`docs/DBBUF.md`, `docs/LBASTATUS.md`, `docs/DIRECTIVES.md`).
- **Log pages 09h-19h** (endurance group, predictable latency, ANA, media units, capacity configs, MI commands, lockdown, boot partition, rotational media, management addresses, power measurement): `docs/LOGPAGES.md`.
- docs/MEMORY.md: memory footprint measurement and ranked reduction options.
- **Identify lists 16h-1Ch** (granularity, UUID, domain, endurance group, per command set allocated lists and structures, command set data structure): `docs/IDLISTS.md`.
- **Compare, Write Uncorrectable, Write Zeroes, Verify, Simple Copy** (`docs/NVMCMD.md`).

## Wire formats (zerocopy)
Fixed-layout structures of the specifications are `#[repr(C)]` structs in `src/wire.rs`, built from bytes and the little-endian
integers of the [zerocopy](https://crates.io/crates/zerocopy) crate (alignment 1, so no padding and the spec's offsets on every
target).  Its derives prove each layout at compile time and the sizes and key offsets are asserted against the spec; buffers are
read with `ref_from_bytes` / `read_from_prefix` and written with `as_bytes`, with no `unsafe`.  In use: the SMART / Health and
Error Information log pages, the Fabrics command builders, and the NVMe/TCP common header, command capsule SQE and response CQE.
zerocopy is `no_std` (derive feature only).  The rest of the code still reads fields with `util::bytes` offset helpers and moves
over as it is touched.

## What changed vs. the std-Rust port

| std port | Embassy version |
|---|---|
| `EventQueue` + `Ssd::step()` | tasks + `embassy-time` timers; time jumps handled by the time driver |
| `enum Event` dispatch | `async fn` control flow (`.await` where an event was scheduled) |
| SQ ring + doorbell | `Channel<Sqe>` into a `dispatcher` task |
| CQ ring + phase bit + IRQ callback | one `Signal<Cqe>` per command id |
| 8 command contexts | 8 `worker` tasks fed by the dispatcher |
| DMA driver queues + ISR | `DmaSystem::transfer()` (FIFO lock, awaits IRQ `Signal`) + engine task per channel; the bytes move through a `DmaCopy` backend (memcpy in the simulator, `embassy_rp::dma::copy` on the Pico boards) |
| `run_until_idle()` | `Ssd::quiesce().await` |
| power cycle (`power_cycle(&mut)`) | drop the firmware future, `Ssd::power_cycle(self) -> Ssd` |
| callbacks / `Completion{user}` | concurrent `execute()` futures; `workload` uses one loop per queue slot |

The NAND/FTL/config models are unchanged: they still compute completion
*instants* analytically; tasks `sleep_until_ns` those instants.

## Usage (host simulation)

The in-process host API below (typed helpers, `host_last_latency_ns`, workload) needs the `host` feature, which `sim` and `pciem` imply; a firmware build leaves it off (`docs/SIMULATION.md`).

```rust
use nvme_rs::{sim, Ssd, Status};

let ssd = Ssd::new();
sim::run(ssd.drive(async {                    // firmware tasks run alongside this body
    let buf = ssd.host_alloc(4096);
    ssd.host_fill(buf, 4096, 0xAB);
    assert_eq!(ssd.write(100, 1, buf).await, Status::Success);
    assert_eq!(ssd.read(100, 1, buf).await, Status::Success);
    println!("{} ns", ssd.host_last_latency_ns());
}));
```
Several in-flight commands: call `ssd.submit(..)` (non-blocking, returns a
`Ticket`) several times and `ssd.wait(ticket).await` each, or run several
`ssd.execute(..)` futures concurrently (`embassy_futures::join`).

## On hardware (e.g. RP2350 / Pico 2)

Enable feature `executor`, put the `Ssd` in a `StaticCell`, call
`tasks::spawn_all(spawner, ssd)`, and drive the host API from your own task
(USB/UART front end). `boards/pico2` does all of this (`target-rp2350`, docs/PICO2.md).
See `src/tasks.rs` and `docs/EMBASSY.md` §5 for the memory budget (the default
32 MiB NAND model does **not** fit in 520 KiB of RAM: use `size-tiny` or shrink
the geometry in `config.rs`) and for swapping the simulated DMA engine for the
real DMA peripheral.

## Layout

```
src/config.rs  nand.rs  ftl.rs     models and policy (unchanged from std port)
src/time.rs        ns timelines <-> embassy-time (1 MHz ticks)
src/sync.rs        FIFO ticket lock for DMA channels
src/types.rs       Op, Status, Sqe, Cqe, Ticket
src/wire.rs        #[repr(C)] wire formats over zerocopy: SQE / CQE / SGL, SMART and error log, NVMe/TCP header
src/hw/dma_hw.rs      DMA registers + bus memory
src/hw/dma_drv.rs     async DMA driver + engine task
src/controller/fw.rs          dispatcher, workers, write cache, background GC, stats
src/controller/host/          host API: mod.rs (HostState), memory.rs, submit.rs (submit / wait), io.rs (read / write / flush / trim, fused)
src/controller/system.rs      Ssd (owns everything), power_cycle
src/controller/nvme.rs        NvmeVersion (1.4..2.4), opcodes, status codes, Identify / log page layouts (pure data)
src/cmdset/cs/compute.rs     Computational Programs + SLM command sets (state, commands, logs, host API)
src/cmdset/kv/real.rs          Key Value command set
src/cmdset/zns/real.rs         Zoned Namespace command set
src/firmware/fwupdate.rs    firmware download / commit, slots, activation
src/hw/led.rs         activity LED task and GPIO pin trait
src/hw/statusled.rs   status LED (controller state patterns)
src/features/savefeat.rs    persistent features (Save bit, SEL 2 / 3, replay)
src/hw/{pcie,hmb,cmb,otp,rot}.rs  src/features/rsv.rs  src/transport/nvmf/{fabrics,nvmerdma}.rs   feature modules (see FEATURES.md)
src/hw/watchdog.rs    hardware watchdog feeder, stuck-command detection, SimWatchdog
src/log.rs            log macros (defmt with feature `defmt`, otherwise nothing)

Directories: `controller/` (Ssd, registers, admin and I/O paths, namespaces, service supervisor), `transport/` (`dataptr/` PRP and SGL, `nvmf/` fabrics, TCP and RDMA, `mgmt/` MCTP and SMBus, `pciem`), `cmdset/` (one directory per set: `nvm/`, `pi/`, `kv/`, `zns/`, `cs/` compute + eBPF, `tcg/` Opal, `vendor/`),
`features/` (feature / log-page modules), `hw/` (media, DMA, sensors, LEDs, PCIe, fuses, watchdog), `firmware/` (image update, boot), `virtualization/`, `console/` (shell, UART, USB, telnet), `crypto/` (SHA-256, HMAC, PBKDF2 over RustCrypto);
`config`, `types`, `sync`, `time`, `workload`, `sim`, `tasks` stay at the root. Every module is re-exported at the crate root, so `nvme_rs::ftl` and `crate::ftl` work.
src/hw/adc.rs         ADC temperature sensing
src/hw/nor.rs         NOR flash record log, image slots, persistence
src/controller/ns.rs          namespace management and attachment
src/cmdset/nvm/nvmcmd.rs      Compare, Write Uncorrectable / Zeroes, Verify, Copy
src/firmware/boot.rs        trial boot / revert state machine
src/console/shell.rs       command shell
src/controller/supervisor.rs  service supervision (embassy-supervisor workers)
src/crypto/sha256.rs       SHA-256, HMAC-SHA-256, PBKDF2 (sha2 / hmac / pbkdf2 crates)
src/cmdset/vendor/real.rs      vendor specific commands, log pages, features
src/transport/dataptr/prp.rs         PRP walker, list page pool, PageList, host PRP builders
src/controller/admin.rs       admin task, controller state, async events, sanitize, host admin API
src/workload.rs    closed-loop generator (concurrent loops)
src/sim.rs         [feature sim] virtual-time driver + runner
src/tasks.rs       [feature executor] #[embassy_executor::task] wrappers
src/bin/demo.rs    tests/ssd_tests.rs  tests/admin_tests.rs  tests/compute_tests.rs  tests/kv_tests.rs  tests/zns_tests.rs  tests/prp_tests.rs  tests/fw_tests.rs  tests/vendor_tests.rs  tests/adc_tests.rs  tests/nor_tests.rs  tests/boot_tests.rs  tests/shell_tests.rs  tests/supervisor_tests.rs  tests/ns_tests.rs  tests/nvmcmd_tests.rs  tests/pi_tests.rs  tests/opal_tests.rs  tests/mctp_tests.rs  tests/uart_tests.rs  tests/ebpf_tests.rs  tests/keepalive_tests.rs  tests/apst_tests.rs  tests/migrate_tests.rs  tests/virt_tests.rs  tests/msix_tests.rs  tests/ratelimit_tests.rs  tests/arb_tests.rs  tests/lbastatus_dbbuf_tests.rs  tests/directive_tests.rs  tests/thermal_tests.rs  tests/sriov_tests.rs  tests/lockdown_tests.rs  tests/sgl_tests.rs  tests/nvmetcp_tests.rs  tests/pcie_tests.rs  tests/hmb_tests.rs  tests/cmb_tests.rs  tests/rsv_tests.rs  tests/nvmerdma_tests.rs  tests/otp_tests.rs  tests/rot_tests.rs  tests/persist_tests.rs  tests/statusled_tests.rs  tests/nswp_tests.rs  tests/hbs_tests.rs  tests/pel_tests.rs  tests/watchdog_tests.rs  tests/pmr_tests.rs  tests/shell_more_tests.rs  tests/alloc_survey_tests.rs  tests/drop_cleanup_tests.rs
docs/EMBASSY.md    design notes     docs/NVME.md   admin command set, spec 1.4-2.4
docs/COMPUTE.md    computational command sets (CSI 03h / 04h)
docs/KV.md         key value command set (CSI 01h)
docs/ZNS.md        zoned namespace command set (CSI 02h)
docs/PRP.md        PRP page pool and page list
docs/LED.md        activity LED
docs/STATUSLED.md  status LED
docs/PERSIST.md    persistent features
docs/PCIE.md HMB.md CMB.md RSV.md RDMA.md OTP_ROT.md NSWP.md HBS.md PEL.md WATCHDOG.md PROBE_RS.md PCIEM.md STATE_MACHINES.md ACTORS.md HEAP.md
docs/FWUPDATE.md   firmware update commands
docs/VENDOR.md     vendor specific commands
docs/ADC.md        ADC temperature sensing
docs/NOR.md        NOR flash persistence
docs/BOOT.md       trial boot / revert
docs/SHELL.md      shell
docs/SUPERVISOR.md service supervision
docs/NAMESPACES.md namespace management
docs/NVMCMD.md     more NVM I/O commands
docs/REGISTERS.md  controller registers
docs/TIMESTAMP.md  timestamp feature
docs/SELFTEST.md   device self-test
docs/TELEMETRY.md  telemetry logs
docs/FEATURES.md   cargo features
docs/NVMETCP.md SGL.md LOCKDOWN.md VIRT.md SRIOV.md MSIX.md MIGRATE.md RATELIMIT.md ARBITRATION.md THERMAL.md DBBUF.md LBASTATUS.md DIRECTIVES.md
docs/PI.md         metadata and end-to-end protection
docs/OPAL.md       TCG Opal
docs/MCTP.md       MCTP and NVMe-MI
docs/SMBUS.md      SMBus / I2C binding
docs/UART.md       UART
docs/EBPF.md       eBPF program type
docs/KEEPALIVE.md  Keep Alive
docs/POWER.md      power states and APST
docs/PANIC.md      panic record saved in NOR flash and shown at the next boot
docs/FILEMEDIA.md     file-backed media: the flash in a host file
docs/NANDCTL.md       NAND controller layer: channel driver, BCH, read retry, suspend, multi-plane, cache
docs/PERFORMANCE.md   where the NAND time goes: channel schedule, measurements, open items
docs/PLANES.md        planes per die (features planes-2, planes-4): independent planes, lane write points
docs/BBT.md           bad-block table: factory and grown bad blocks
docs/POWER_SAFETY.md  power-loss safety: torn writes, FTL checkpoint and journal, bounded mount, power-fail protection
docs/PRODUCTION.md  what a production controller would still need
docs/ATOMICITY.md  write atomicity
docs/DESIGN.md     full firmware design (shared)
```
