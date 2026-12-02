# Memory usage investigation

Measured with `tests/memory_probe.rs` (`cargo test --release --features sim --test memory_probe -- --nocapture`): a counting global allocator that records every allocation of 4 KiB or more made by `Ssd::new()` together with the crate frames that asked for it.  Numbers are for the default config (`config.rs`) on the simulator host; the probe's own backtrace capture adds tens of MiB of live heap, so the "live" line (72 MiB) overstates; use the ranked list.

## What `Ssd::new()` allocates (>= 4 KiB)

| Size | Owner | Real board? |
|---|---|---|
| 32 MiB | `Nand::data` (`TOTAL_PAGES * PAGE_SIZE`, filled with 0xFF) | model of the NAND chips, not controller RAM |
| 4 MiB | `BusMemory::host` (`HOST_MEM_SIZE`) | model of the host |
| 4 MiB | `ZnsState::data` (the ZNS namespace's data, `NSZE_BLOCKS * PAGE_SIZE`) | model of the flash behind the zoned namespace |
| 816 KiB | `BusMemory::dev` (controller DRAM: write cache 512 KiB, scratch 32 KiB, copy area, PRP pool) | real controller DRAM |
| 256 KiB | `BusMemory::cmb` (controller memory buffer, `cmb` feature) | real (optional) |
| 256 KiB | `CsState` (computational storage SLM) | real SRAM / DRAM (`cs` feature) |
| 128 KiB + 16 KiB | `Nand` OOB and per-page injection tables | model |
| 96 KiB | `MsixState` | real |
| 64 KiB | `NvmeCtl` | real |
| 48 KiB + 8 KiB | `Ftl` (L2P `Vec<Option<u32>>`, valid bitmap, block table) | real |
| 16 KiB, 9 KiB | `Arb`, `RsvState` | real |

`size_of::<Ssd>()` is 46,992 bytes (it sits in a static or box, not on a task stack).  Firmware-owned RAM is therefore about 1.7 MiB (DRAM 816 KiB, CMB, SLM, tables); the other ~40 MiB models hardware that is not RAM on a board.  On the run-time side the largest later allocations are the 1 MiB firmware download image (grown on demand) and the NOR slot RAM copies (`docs/NOR.md`).

## Where it can shrink (ranked by payoff)

1. **Simulator RSS: store NAND inverted.**  `vec![0xFF; N]` forces the kernel to commit all 32 MiB; storing the complement makes erased pages zero, so `vec![0; N]` becomes a lazily committed `calloc` and untouched pages cost nothing.  Same for `Nand::oob`.  Touches `nand.rs` read / program / erase only.
2. **FTL L2P: `Option<u32>` (8 bytes) -> `u32` with a sentinel** halves the table (64 KiB -> 32 KiB at this size; at a real drive's size it is the dominant cost: 4 bytes per 4 KiB is 0.1 % of capacity, 8 bytes is 0.2 %).  `page_valid` is already a bit-sized structure.
3. **Make optional RAM follow its Cargo feature.**  `CsState` (256 KiB), the CMB (already gated), `ZnsState` (4 MiB), KV state and the MSI-X table are built even when the feature is only off "at run time".  Allocating them lazily (first use) or gating on `cfg!(feature)` removes them from a minimal build.
4. **ZNS data**: back it by the same NAND model (or by zone-granular lazily allocated chunks) instead of a flat 4 MiB buffer.
5. **Controller DRAM layout**: the write cache is 128 slots x 4 KiB (512 KiB) sized for `SSD_NUM_CTX * MAX_XFER_BLOCKS`; lowering `MAX_XFER_BLOCKS` or the context count shrinks it linearly.  The Copy area and PRP pool are small.
6. **Per-command heap**: already removed on the paths listed in `HEAP.md` / `NOR.md` / `LOGPAGES.md`; the remaining per-command allocations are the vendor handlers, MI receive and the host-side helpers.

## Not done / caveats

* Nothing was changed in the firmware for this report (the only code added is the probe and its Cargo entry).
* The probe sees allocations on the calling thread only and only >= 4 KiB for the ranked list; it does not measure peak under load (a write workload, a firmware commit, GC) or stack use of the async futures.
* No measurement on a real target; the real-board column is an assessment from the code.

## Linker script (`boards/template/memory.x`)

`boards/template/memory.x` is the linker memory map for cortex-m-rt, written for the STM32H743ZI (the part named in `.cargo/config.toml` and `Embed.toml`): flash 2 MiB at 0x0800_0000; AXI SRAM 512 KiB (`RAM`, .data / .bss / heap); D2 SRAM1-3 288 KiB and D3 SRAM4 64 KiB (extra regions for DMA-reachable buffers, with a commented `SECTIONS` template); DTCM 128 KiB for the stack (`_stack_start`); `__heap_end` for the allocator, which `boards/template/src/main.rs` now initialises from `__sheap .. __heap_end` with `embedded-alloc` before `Ssd::new()`.

**It cannot link the default configuration.**  The default config needs about 816 KiB of controller DRAM alone (write cache 512 KiB, scratch 32 KiB, copy area 256 KiB, PRP pool 16 KiB), plus 256 KiB CMB, 256 KiB SLM, 384 KiB PI metadata, about 1.1 MiB of KV store and 4 MiB of ZNS data: far more than this part's 1 MiB.  Either shrink `config.rs` and turn features off (every feature has a Cargo switch; `pi`, `cmb`, `cs`, `kv`, `zns` are the big ones), or fit external SDRAM and map the controller DRAM and KV arena there (commented `SDRAM` region).  `size` of the linked image against `RAM` is the check.

What is **not** done or verified: nothing here was linked (no ARM target, no probe, no network for `embedded-alloc`); the `embedded-alloc` version and `init` signature are from memory; the DTCM stack size is a placement, not a measurement (the test thread overflowed 2 MiB marginally in one two-controller migration test, see `PAGE_BUFFERS.md`; the firmware's own stack use on a target is unmeasured); addresses and bank sizes are from memory of RM0433.
