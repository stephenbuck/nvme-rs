# Multi-core support: investigation (nothing in the crate changed)

Status: **investigation only.**  No multi-core hardware, no target toolchain and no real Embassy crates were available (package installs are off), so every statement about Embassy / HAL multi-core APIs
below is from memory and unchecked, and nothing was compiled or run on a second core.  The measurements are on x86-64 against my own Embassy stand-ins.

## 1. What the crate assumes today

* **One executor, one core.**  `src/tasks.rs` says so: `NoopRawMutex` throughout, "keep every task on ONE executor and do not touch the `Ssd` from interrupt handlers".  `Rm = NoopRawMutex` (`controller/fw.rs:52`) is the mutex type of every
  `Signal` / `Channel` in the firmware.
* **The state is single-threaded by type.**  `Rc` 54 sites, `RefCell` 305, `Cell` 382, no atomics in the firmware, no `unsafe impl Send/Sync`.  So `&'static Ssd` is `!Send` and `!Sync`: it cannot be handed to a second core's
  executor, and the compiler would refuse.  That is a safety net worth keeping while this is explored.
* **Eight command workers, one dispatcher, two DMA engine tasks, bg, admin, IRQ coalescer** share one `Ssd`.  They interleave at `.await` points only.
* **The media is synchronous.**  `ftl.read(lba, buf, now) -> (ready_time, result)` and `ftl.write(..)` run to completion on the CPU and return the virtual time at which the NAND would be done; the worker then sleeps until
  then.  There is no media request / completion message today, and `Ftl` is `Rc<RefCell<Ftl>>` borrowed across about 25 call sites (fw.rs 6, nvmcmd.rs 7, admin.rs 5, fdp.rs 5, ns.rs 3, shell 7, others 1 each).
* **The timing model has one firmware "core"**: command fetch is serialised through `fw.busy_until` at `FW_FETCH_NS` = 1.5 us (+ 0.8 us to complete).  It models no CPU cost beyond that and no second core.
* **Multiple controllers already exist** (docs/MULTICTRL.md, SR-IOV): several `Ssd`s over one `Rc<Subsystem>`.  They share state through `Rc`, so they are also single-core today.

## 2. Is the CPU the bottleneck?  A rough measurement

callgrind on the host build (`--features sim`, release), 4 KiB reads of mapped blocks at queue depth 1; the setup cost was subtracted by running 300 and 3000 reads:

| | per 4 KiB read |
|---|---|
| total instructions | about 86,000 |
| of which `memcpy` | about 56,000 (data copies of the simulated DMA / NAND / write cache: **do not exist on hardware**, where DMA does them) |
| of which firmware logic and async machinery | **about 31,000** |

Inside the 31,000: the `join` of the firmware tasks and the signal waits are about 18 % of all instructions of the 3000-read run (polling every task on each wake: an artifact of running all tasks in one joined future in the simulator; a real Embassy executor polls only woken tasks),
`process` about 3 %, the FTL and NAND model about 2 %.  The mapped-read path is not dominated by any one function.

Extrapolation (a guess, not a measurement): 31,000 instructions at about 1 to 1.5 cycles per instruction is 31,000 to 47,000 cycles, which on a 480 MHz Cortex-M7 is **65 to 100 us per command, or roughly 10 to 15 K IOPS for one core**, before the
real NAND driver, ECC, PCIe / transport handling and interrupts are added (none of which exist here).  The model's constants (`T_READ_NS` 50 us, 4 dies: ceiling about 80 K IOPS; firmware 2.3 us per command) therefore make the **NAND the bottleneck in the
simulation and the CPU the bottleneck on a Cortex-M-class part**, by a factor that is plausibly 30 or more on the firmware term.  If that holds, a second core is worth considering; the simulator's numbers cannot show it today.
The first deliverable of any multi-core work should be a Cortex-M cycle measurement (DWT cycle counter) of the same path.

## 3. Natural partitions

| Plane | Contents | State it touches | Fit for another core |
|---|---|---|---|
| Front end | registers, SQ fetch / arbitration, PRP / SGL parsing, CQ post, interrupts, admin queue | `regs`, `nvme`, `host`, `prp`, `mem` | core 0 |
| Command workers | `process`: validation, PI / CRC, write cache hit / miss, DMA descriptor setup | `fw`, `mem`, `mdst`, `ns`, `poison` | core 0 (latency sensitive) |
| Media | `Ftl`, `Nand`: L2P lookup, allocation, GC, wear leveling, refresh, ECC, NAND channel scheduling | `ftl` only (plus `mem` page buffers by offset) | **best candidate for core 1** |
| Management | shell / UART, MCTP / SMBus, telemetry, SMART, NOR persistence, LED, watchdog, Opal / TCG, compute programs | most of `Ssd` | cold; low value to move |

The media plane is the only one with a narrow, data-only interface: about 25 public `Ftl` methods, of which the hot ones are `read`, `write` / `write_ruh`, `trim`, `background`, `free_blocks`, `is_mapped`.
Page data already moves by offset into controller DRAM (`buf_off`, `scratch_off`, the write-cache slots), not by reference, which is what a message-passing design needs.

## 4. Options

| | Idea | Needs | Gain | Risk / cost |
|---|---|---|---|---|
| **A** | Stay single core; spend the effort on CPU cost (hardware CRC / DMA / ECC offload, the 16-page read fan-out, fewer polls) | nothing structural | unknown until measured on target | lowest |
| **B** | **Media plane on core 1** (shared-nothing, asymmetric): workers send `MediaReq{Read, Write, Trim, ...}` through a channel, the media core owns `Ftl` + `Nand` + GC / WL and answers with a per-worker completion signal (the same shape as the host `cpl` signals) | a `Media` trait with today's direct `Rc<RefCell<Ftl>>` as one implementation and a channel client as the other; multi-core-safe `Channel` / `Signal` (section 5); data-cache and memory placement for the shared page buffers | GC, WL, L2P and NAND scheduling off the front-end core; GC no longer steals command latency | medium: about 25 call sites change; `ftl.read` returning a completion time becomes a completion event |
| **C** | Management plane on core 1 (shell, MCTP, SMBus, telemetry, NOR) | message API in front of `Ssd` state those tasks read and write | small: these tasks are mostly idle | medium; touches many modules for little CPU |
| **D** | Symmetric: workers 0..3 on core 0, 4..7 on core 1, one shared `Ssd` | `Ssd: Sync`: 387 `Cell` / `RefCell` sites become atomics or locks, `Rc` to `Arc`, `NoopRawMutex` to a multi-core mutex; lock design for `ftl`, `mem`, DMA lock, write cache | up to 2x on the worker path if the locks do not serialise it (the FTL `RefCell` and the DMA FIFO lock are single points) | **high**: the whole crate, and the compiler stops protecting you |
| **E** | One controller per core (existing multi-controller design) | `Rc<Subsystem>` to shared / locked state; each core runs its own front end | scales queue-bound hosts; does not speed one controller | medium; shared FTL still needs B's seam |

**Recommendation: A first (measure), then B as the only multi-core design that keeps the shared-nothing, `!Sync` discipline.**  D is not recommended.  C is not worth it on CPU grounds.

## 5. What B (or anything cross-core) needs, whatever the part

1. **Cross-core primitives.**  `NoopRawMutex` is unsound across cores.  Channels and signals between cores need a `RawMutex` that is multi-core safe (a `critical-section` implementation backed by a hardware spinlock / semaphore:
   the RP2040 / RP2350 SIO spinlocks, the STM32H7 dual-core HSEM; names from memory), and a way to wake the other core's executor (inter-core interrupt or SEV / WFE).  Message types must be `Send` plain data.
2. **One executor per core**, each with its own `Spawner`; tasks of the media plane borrow only the media plane's state.  A cross-executor spawn needs `Send` futures, which `&Ssd` is not: keep it that way, give the media core its own `'static` state.
3. **Memory.**  The page buffers (controller DRAM, `mem.dev`) become memory both cores touch: they must sit in a region both can reach, and with a data cache (Cortex-M7) either non-cacheable (MPU) or cleaned / invalidated at each hand-over.  Neither is modelled in the simulator.
4. **A seam first.**  A `Media` trait (`read`, `write`, `trim`, `background`, `stats`, ...) with the current in-process implementation is a behaviour-neutral refactor that the existing 893 tests check.  It is also what makes the second implementation testable.
5. **Determinism in tests.**  `sim::run` is one thread with a virtual clock.  The second core should be modelled as a second executor polled in the same loop with a modelled hand-over latency, not as an OS thread, or the suite stops being reproducible.
6. **Supervision and failure.**  The watchdog (`watchdog_busy` per worker), the supervisor, panic handling and `defmt` logging assume one core; a hung media core must be detected, and power-fail flush ordering (NOR, write cache) must be agreed across cores.
7. **Boot.**  Core 1 start-up, shared-memory initialisation order, and what a controller reset does to the media core.

## 6. Not done and not known

* No Cortex-M measurement; the 65 to 100 us figure is an extrapolation from x86 instruction counts and may be off by 2x either way.
* The Embassy / HAL cross-core facilities named above are from memory.  Which part (RP2350, STM32H745 / H747, i.MX RT1170, ...) is the target decides most of section 5 and was not asked.
* No prototype of the `Media` trait; the call-site count (about 25) comes from grep, not from a design pass.
* Nothing here changes `docs/CODE_SIZE.md` / `SPLIT_PROCESS.md`: a second core does not shrink the `do_read` future (23 KB per worker), which is a RAM limit on whichever core runs the workers.

## 7. Decisions needed

1. Which part is the target (core count, cache, inter-core hardware)?  Without it only the portable seam (4) can be started.
2. Is a Cortex-M cycle measurement available (probe, DWT)?  Without it option A versus B cannot be settled.
3. Go ahead with the `Media` trait refactor on its own (useful even single-core: it also isolates the NAND driver that replaces the model)?
