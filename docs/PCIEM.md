# PCIem as a host transport: investigation

**Status: implemented against a stand-in only (see "Implementation" at the end). The investigation notes below were written first; nothing was built against the real PCIem and no kernel module was ever loaded.** Everything about
PCIem below was read from its README and API reference pages (cakehonolulu/pciem: [README](https://raw.githubusercontent.com/cakehonolulu/pciem/main/README.md),
[API reference](https://cakehonolulu.github.io/docs/pciem/user/api.html), [DeepWiki overview](https://deepwiki.com/cakehonolulu/pciem)); the API page
did not say how several ioctls are used, and the NVMe example in its repository was not read.

## What PCIem is
A Linux kernel framework (GPLv2; kernel 6.6+, gcc 12+; amd64/i386, aarch64, riscv) that makes a *userspace* program appear to the host as a real PCIe
function on the host's own bus (unlike libvfio-user, which needs QEMU/KVM as the client). The stock host driver (here: `nvme`) binds to it.
Userspace talks to `/dev/pciem`:

| Need | PCIem interface |
|---|---|
| Create function, IDs, class code | `PCIEM_IOCTL_CREATE_DEVICE`, `SET_CONFIG` |
| BARs | `ADD_BAR`, `GET_BAR_INFO` |
| Capabilities | `ADD_CAPABILITY` (MSI, MSI-X, PASID have parameter structs; PM / PCIe / VSEC only as constants) |
| Config and BAR accesses | events `CONFIG_READ/WRITE`, `MMIO_READ/WRITE` (bar, offset, size, data) in a lock-free 256-entry SPSC ring mapped from the fd, plus an eventfd; answers as `pciem_response {seq, data, status}`; `TRACE_BAR` to watch ranges |
| Interrupts | `INJECT_IRQ` (MSI / MSI-X), `SET_IRQFD` (up to 32 vectors), `MSI_ACK` event |
| DMA to host memory | `DMA` (guest IOVA <-> user buffer, optional PASID), `DMA_ATOMIC`, `DMA_INDIRECT` (takes `prp1` / `prp2` / `page_size`: apparently PRP-aware), `P2P` (preliminary) |

The PCIem repository ships userspace examples including an NVMe controller with 1 GB of storage (language and design not read).

## How it maps onto this crate
This crate already separates the pieces PCIem would drive, but only against a simulated host:

| PCIem event / call | This crate today | What is missing |
|---|---|---|
| `CONFIG_READ/WRITE` | `Ssd::pcie_cfg_read/write` (`src/hw/pcie.rs`) | glue only |
| `MMIO_READ/WRITE` on BAR0 | `Ssd::pcie_mem_read/write(addr, len)` (registers, doorbells, DBBUF, CMB window) | glue only; BAR base from `GET_BAR_INFO` |
| `INJECT_IRQ` | MSI-X / INTx state in `src/features/msix.rs` (which vectors fire) | a hook that calls the ioctl when a vector fires |
| `DMA` / `DMA_INDIRECT` | `BusMemory` in `src/hw/dma_hw.rs` owns a `Vec<u8>` as "host memory" (`HOST_MEM_BASE` window); the DMA engine copies against it | **a `HostBus` abstraction**: DMA descriptors with host addresses must go to `PCIEM_IOCTL_DMA` (real IOVAs) instead of indexing a vector. PRP / SGL walks (`src/transport/dataptr/prp.rs`, `sgl.rs`) DMA list pages the same way, so they would work unchanged on top of it |
| host-side API (`submit`, `admin`, `host_alloc`) | the simulated host driver inside `Ssd` | not used: the Linux `nvme` driver is the host |
| virtual time | `embassy_time` driver in `src/sim.rs` | a real-time driver (wall clock) for the userspace process |

## What a transport would look like (sketch, not implemented)
A `std`-only binary (`src/bin/pciem_nvme.rs`, feature `pciem`): open `/dev/pciem`, create function 0 with the NVMe class code (010802h), ADD_BAR 0
(+ MSI-X capability), then a thread blocks on the eventfd, drains the ring, calls `pcie_cfg_*` / `pcie_mem_*` and posts responses; a second path
runs the firmware tasks (`dispatcher`, `workers`, `admin_task`, DMA engines, `bg_task`) on a real-time executor. Doorbell writes are plain
`pcie_mem_write` calls, so the existing doorbell and shadow-doorbell logic applies.

## Why it is interesting here
1. **It would check the layouts that are "from memory".** Identify, log pages, feature layouts and status codes in this crate are unverified;
   `nvme-cli` and the Linux driver on a PCIem device exercise them against independent implementations.
2. It tests register behaviour (CC / CSTS handshake, queue creation, MSI-X) against a real driver rather than the in-crate host model.

## Open questions and risks
- **Latency / blocking reads.** An MMIO read stalls the host CPU until userspace answers; the model's firmware timing (`DOORBELL_NS`, `FW_FETCH_NS`) is
  virtual, so a real-time run needs these decoupled from wall clock.
- **Ring capacity (256 events)** and a single response path: a burst of doorbell writes while the process is busy could back-pressure the host.
- **DMA granularity.** `DMA` copies one IOVA range per ioctl; the DMA engine's descriptor chains (up to 48) would become one ioctl each, plus PRP list reads.
  `DMA_INDIRECT` might replace PRP walking in the kernel, which would bypass this crate's PRP model: unclear and not documented.
- **Which BAR layout PCIem expects** for MSI-X tables / PBA (in a BAR, as for real NVMe) and whether `ADD_CAPABILITY` accepts the table offset: not documented on the
  pages read. PM and PCIe capabilities are constants only, so `src/hw/pcie.rs`'s PCIe capability / AER model would have to be exposed another way.
- **Not a firmware transport.** PCIem needs Linux userspace and a kernel module: it replaces the *host* side for development and test; the MCU build
  (`no_std`, PCIe controller hardware) is unaffected.
- Sizes and ioctl numbers above come from one documentation page and may not match the code.

## Suggested first steps
1. Read the repository's NVMe example for how it structures BAR0 / doorbells / queues / MSI-X; it may be the quickest reference for the glue.
2. Introduce `HostBus` (read / write host memory by address) behind `BusMemory`, keep the vector implementation for `sim`.
3. Write the `std` glue binary behind a `pciem` feature and try `nvme list` / `nvme id-ctrl` / `nvme smart-log` against it.


## Implementation (feature `pciem`)

Files: `src/transport/pciem.rs`, `tests/pciem_tests.rs` (16 tests), `pciem-host/` (binary crate, **never built**), `scripts/pciem_{build,launch,smoke,stop}.sh` (`bash -n` checked only).

* `PciemDevice` trait = what the bridge needs from PCIem (event poll, respond, inject IRQ, DMA read/write). `SimPciem` implements it in-process (tests play the host driver); `LinuxPciem` implements it over `/dev/pciem`.
* **BARs.**  `bars()` lists every BAR the model decodes, for the features that are built: BAR0 (registers, doorbells, MSI-X table and PBA; 64-bit non-prefetchable), BAR2 (the Controller Memory Buffer, feature `cmb`; 64-bit prefetchable, `CMB_SIZE`) and BAR4 (the Persistent Memory Region, feature `pmr`; 64-bit prefetchable, `PMR_SIZE`).  `LinuxPciem::open` calls `ADD_BAR` for each (BAR numbers 0, 2, 4: each 64-bit BAR uses the next slot), and the bridge gives each its default address in config space (`program_bars`, at attach and after an FLR) and routes MMIO events of that BAR number to `Ssd::pcie_mem_*` at the model's current BAR address; an access to any other BAR reads all ones and a write is dropped.  A new BAR in `src/hw` has to be added to `bars()` (`bars_match_the_model` checks the model's config space against the list).  The prefetchable flag value (`0xC`) is a guess like the other BAR flags.
* `PciemBridge` answers config and BAR events through `Ssd::pcie_cfg_*` / `pcie_mem_*` and runs a queue engine: doorbell -> fetch 64-byte SQE -> PRP/SGL walk -> bounce buffer in model memory -> `Ssd::admin` / `fabric_io` -> data back to the host -> 16-byte CQE with phase bit -> interrupt. Up to 8 commands in flight. `attach()` first puts the model in the disabled state a real driver expects (the model powers up enabled).
* Exercised by tests: register and config reads, enable/RDY, Identify, I/O queue creation, read/write with PRP1, PRP1+2, one list page and a **chained** list, SGL data block and segment, CQ wrap and phase flip, Doorbell Buffer Config refusal, bad PRP, host-memory failure, disable/re-enable, FLR, 12 commands in flight. Mutation checks (phase flip, list chaining, discontiguous-queue refusal, DBBUF refusal) were killed by these tests.

### Guesses and gaps (the real backend depends on these)
1. **ioctl magic and numbers.** Struct layouts were copied from PCIem's API page; the ioctl type character (`'P'`), the numbers 10..16 and 26, and the "submit response" ioctl (number 20) are **guesses**. Overrides: `PCIEM_IOCTL_MAGIC`, `PCIEM_RESPONSE_NR`.
2. **Event ring layout** (head at 0, tail at 64, 48-byte events from offset 128, event type numbering 1..5) is a guess; the struct field order of the event is a guess.
3. **BAR flags** (`0x4` = 64-bit memory, `0xC` with prefetch) and **DMA flag direction** (`1` = read host memory) are guesses.
4. **MSI-X**: interrupts are injected by vector straight from the bridge; the model's MSI-X table, masking and PBA are bypassed for this transport. Whether the kernel handles the MSI-X table itself was not established.
5. **Not supported:** Doorbell Buffer Config (answered Invalid Opcode; the Linux driver then carries on), keyed SGLs, discontiguous queues (PC=0), an I/O SQ paired with a CQ of a different id, data above `BOUNCE_SIZE` (16 pages) on I/O commands or 4096 bytes on admin commands, shadow doorbells, per-command wall-clock timing, `DMA_INDIRECT`.
6. **Queue sizes:** the model keeps queue pairs of `min(size, QUEUE_DEPTH)`; CAP.MQES is the model's. The host driver must be limited with `modprobe nvme io_queue_depth=32` (set by none of the scripts).
7. **Polling:** the bridge polls the event ring (10-200 us); `pciem-host` uses `block_on`, which spins a core. The eventfd is not used.
8. **Time:** `pciem-host` asks for `embassy-time` with the `std` driver; the crate's `sim` feature (needed for `Ssd::new`/`firmware` in this build) uses its own virtual clock, so a real-time run is untested and may need a time-source change.
9. Scripts load a kernel module and create an NVMe device on the machine they run on: use a VM.
