> **Note.** Written for the C implementation; the architecture and algorithms are unchanged in the Embassy version. See `EMBASSY.md` for what differs (task graph, primitives, time).

# Firmware Design: DMA-controller-based SSD Emulator

## 1. Purpose and scope

The firmware emulates the *controller* of an NVMe-like SSD. A host submits
commands; the firmware moves data with a DMA engine, runs a flash translation
layer (FTL) over a simulated NAND array, and returns completions with
realistic latencies.

| Layer | Real hardware equivalent | Here |
|---|---|---|
| `host_if` | NVMe driver in host OS | test bench |
| `ssd_fw`  | controller firmware (ARM cores) | **real firmware logic** |
| `ftl`     | firmware FTL | **real firmware logic** |
| `dma_drv` | firmware DMA driver | **real firmware logic** |
| `dma_hw`  | DMA IP block (registers + engine) | simulated |
| `nand`    | NAND dies + channels + ECC engine | simulated |
| `sim_time`| hardware timers, interrupt controller | simulated |

Everything marked *real* only touches the lower layers through the interfaces in
`dma_hw.h`, `nand.h` and `sim_time.h`, which is the porting boundary (section 11).

## 2. Hardware specification and interfaces

### 2.1 Default drive (all values in `include/ssd_config.h`)

| Item | Value | Item | Value |
|---|---|---|---|
| Channels x dies | 2 x 2 = 4 dies | Page / LBA size | 4 KiB |
| Blocks per die / pages per block | 32 / 64 | Raw capacity | 32 MiB (8192 pages) |
| Over-provisioning | 25 % | User capacity | 24 MiB (6144 LBAs) |
| Factory bad blocks | 2 | tR / tPROG / tBERS | 50 us / 400 us / 3 ms |
| NAND bus | 400 MB/s per channel | Host link | 3500 MB/s (~PCIe 3.0 x4) |
| ECC | 8 bit/page, 3 read-retries | Endurance | 3000 P/E cycles |
| Queue depth | 32 (31 usable) | Concurrent commands | 8 |
| Max transfer | 16 LBAs (64 KiB) | Write cache | 128 pages (512 KiB) |

### 2.2 Bus address map seen by the DMA engine

| Window | Base | Size | Contents |
|---|---|---|---|
| 0 | `0x1_0000_0000` | 4 MiB | host system memory (data buffers) |
| 1 | `0x0_8000_0000` | 512 KiB | controller DRAM: per-command staging buffers |

A descriptor whose source or destination range is not inside a window causes a
**bus error** (section 6.3).  Once both ranges resolve, the bytes are moved by the
`dma_hw::DmaCopy` backend: a memcpy (`CpuCopy`) in the simulator, a DMA channel on a
board (`embassy_rp::dma::copy` on the Pico boards), installed with `DmaSystem::set_copier`.
An overlapping move within one window is a CPU memmove.

### 2.3 DMA controller register map (`dma_regs_t`)

Two independent channels (full duplex): **CH0 host->device** (write data),
**CH1 device->host** (read data).

| Register | Bits | Meaning |
|---|---|---|
| `GLOBAL_CTRL` | 0 | master enable |
| `GLOBAL_STATUS` | 0 READY | set after reset |
| `CHn.CTRL` | 0 ENABLE, 1 START (self-clearing), 31 RESET | |
| `CHn.STATUS` | 0 BUSY, 1 DONE, 2 ERR | |
| `CHn.IRQ_ENABLE` / `IRQ_STATUS` | 0 DONE, 1 ERR | `IRQ_STATUS` is write-1-to-clear |
| `CHn.DESC_HEAD` | pointer | first descriptor of the chain |
| `CHn.BYTES_MOVED` | 64 bit | statistics counter |

Descriptor (`dma_desc_t`): `src`, `dst` (bus addresses), `len`, `status`
(written back: PENDING / DONE / ERROR), `next` (NULL ends the chain).

### 2.4 Host interface (NVMe-style queue pair)

* **SQ entry** (`ssd_sqe_t`): `op` (READ/WRITE/FLUSH/TRIM), `cid`, `lba`,
  `nblocks`, `host_addr` (contiguous host buffer), `submit_ns` (emulator extension).
* **CQ entry** (`ssd_cqe_t`): `cid`, `status`, `phase`, `latency_ns` (extension).
* Rings are free-running counters used modulo `QUEUE_DEPTH`. The host writes
  entries and rings the SQ doorbell (`ssd_fw_ring_sq_doorbell`); firmware posts
  CQ entries with the current **phase bit** (flips on each wrap, so the host
  needs no tail register) and raises the completion interrupt callback.
* Status codes: `SUCCESS`, `INVALID_FIELD` (bad range/length), `MEDIA_ERROR`
  (uncorrectable ECC), `DMA_ERROR` (bus error), `NO_SPACE` (flash exhausted).
* Ordering: concurrent commands may complete out of order. `FLUSH` is a
  barrier: it waits for earlier writes' DMA and NAND programs to finish.

## 3. Architecture

```
 Host (host_if)            Controller firmware                         "Hardware" (simulated)
 ───────────────  SQ/CQ   ┌──────────────────────────────────┐
  host_submit()  ───────► │ ssd_fw: fetch -> cmd_begin       │
  completion IRQ ◄─────── │  READ / WRITE / FLUSH / TRIM     │
                          │  write cache (128 slots)         │
                          │  background GC/WL scheduler      │
                          └───────┬──────────────┬───────────┘
                                  │              │
                         dma_drv  │              │ ftl (L2P, GC, WL, BBM, refresh)
                  (queues, ISR)   │              │          │
                                  ▼              ▼          ▼
                         ┌─────────────┐   ┌────────────────────────────┐
                         │ dma_hw      │   │ nand: 2 ch x 2 dies,       │
                         │ CH0 H2D     │   │ tR/tPROG/tBERS, bus, ECC,  │
                         │ CH1 D2H     │   │ wear-dependent bit errors  │
                         └─────────────┘   └────────────────────────────┘
                                   all time = sim_time event queue (virtual ns)
```

### 3.1 Execution model

Single "firmware core", run-to-completion event handlers; no preemption, so no
locks. Handlers are the DMA ISR, the fetch event, `cmd_begin`, `post_cqe`
and the background tick. Anything that takes time is an event scheduled in the
future. Command *dispatch* is serialised (1.5 us each, modelling one CPU
core); the *data phases* overlap because DMA channels and NAND dies are
independent resources with their own busy-until timelines.

### 3.2 Memory footprint (default geometry)

| Structure | Size |
|---|---|
| L2P table (6144 x 4 B) | 24 KiB |
| Page-valid map | 8 KiB |
| Block table | ~1 KiB |
| Device DRAM staging buffers (8 ctx x 64 KiB) | 512 KiB |
| Command contexts incl. DMA chains | ~100 KiB |
| NAND model storage (emulator only) | 32 MiB + OOB |

## 4. Initialization

### 4.1 DMA controller (`dma_drv_init`)
1. `dma_hw_reset()`; poll `GLOBAL_STATUS.READY` (bounded spin, fail -> boot error).
2. For each channel: write `CTRL.RESET`, set `IRQ_ENABLE = DONE|ERR`.
3. Set `GLOBAL_CTRL.enable`.
4. Clear the software per-channel transfer queues and statistics.
5. (Caller) wire `dma_drv_isr` to the controller's interrupt.

### 4.2 Emulated SSD (`ssd_fw_init(preserve_nand)`)
1. Reset time base/event queue.
2. NAND: first boot -> `nand_init` (erase all, build factory bad-block table);
   power cycle -> keep media, reset bus timing only.
3. Map the device-DRAM window, install the DMA ISR, run DMA init (4.1).
4. FTL: first boot -> `ftl_format` (all good blocks free, empty L2P);
   power cycle -> `ftl_rebuild` (section 7.8).
5. Zero the queue pair (CQ phase = 1), command contexts, write cache, stats.
6. Host side: `host_if_init()` (once) maps host RAM; `host_if_attach()` resets
   driver state and registers the completion interrupt.

## 5. Command processing

### 5.1 Fetch and dispatch
Doorbell -> `fw_fetch` event (+1 us). While the SQ is non-empty and a command
context is free (max 8): copy the entry, mark the context busy, schedule
`cmd_begin` at `max(now, fw_busy_until) + 1.5 us`. When a command completes and
frees a context, fetching resumes.

### 5.2 WRITE
```
cmd_begin ─► build H2D descriptor chain (1 desc / LBA, host -> staging buffer)
          ─► submit to CH0 ─► [DMA ISR] write_dma_done
               for each LBA: pick the write-cache slot that frees earliest
                             issue = max(now, slot.free_at)      <- back-pressure
                             ftl_write(lba, data, issue) -> NAND program time
                             slot.free_at = program completion
               CQE posted at max(issue) + 0.8 us    (data is *buffered*, not yet on NAND)
```
Write-back caching gives ~5 us write latency while the cache has room. When
writes outpace NAND, slots stay busy and later commands wait for the slot
(measured: 5 us -> 385 us after 128 buffered pages in the test).

### 5.3 READ
```
cmd_begin ─► per LBA: if in write cache (slot busy)  -> DRAM hit, ready = now + 0.5 us
                      else ftl_read -> nand_read (+ECC/retry) -> ready = completion time
          ─► at `ready`: D2H descriptor to CH1 (staged per page, so first pages stream
             out while later pages are still being sensed) ─► [DMA ISR]
          ─► when all pages delivered: CQE
```
Unmapped LBAs return zeros immediately (deallocated-block semantics).
Uncorrectable pages complete the command with `MEDIA_ERROR` and a zeroed
buffer (no garbage ever reaches the host).

### 5.4 FLUSH / TRIM
* FLUSH waits (1 us polling) until no write DMA is in flight, then completes
  when the latest write-cache slot has been programmed.
* TRIM unmaps LBAs (invalidating pages so GC reclaims them sooner), 100 ns/LBA.
  TRIM is persistent once a flush, shutdown or the power-fail sequence has written the journal page (`docs/POWER_SAFETY.md`); on the `size-tiny` geometry it is not.

### 5.5 Completion
`post_cqe` writes the entry (phase last), advances the tail, updates counters
and the log-linear latency histogram (8 sub-buckets per power of two, so
percentiles are accurate to ~12 %), invokes the host interrupt callback,
releases the context, restarts fetching and kicks the background scheduler.

## 6. DMA subsystem

### 6.1 Transfer model
A *transfer* (`dma_xfer_t`) is a descriptor chain + completion callback. The
driver keeps one FIFO per channel; `dma_xfer_submit` starts it immediately if
the channel is idle. Time on the engine:

```
T = DMA_SETUP (400 ns) + Σ over descriptors ( 80 ns + len / 3500 MB/s )   ->  4 KiB page ≈ 1.65 us
```
Data is copied when the chain starts; the **interrupt fires at T**, and firmware
only consumes data from the ISR onwards, as on real hardware.

### 6.2 ISR flow (`dma_drv_isr`)
read `IRQ_STATUS` -> write-1-to-clear -> pop current transfer -> update stats ->
call its callback (which may submit more work) -> start the next queued transfer.

### 6.3 Error handling
Unmapped address -> engine aborts the chain, descriptor status = ERROR, channel
raises `IRQ.ERR`. The driver reports `status = -1` to the callback; firmware
completes the command with `DMA_ERROR`; a failed write is **not** mapped in the
FTL. The controller keeps serving other commands (tested).

## 7. Flash translation layer

### 7.1 Mapping and write path
Page-level L2P (4 KiB granularity), out-of-place updates: a write programs a
new page, then invalidates the old one. Every page's OOB stores
`{lba, sequence number}`. Host writes use **one open block per die**, chosen
round-robin, so consecutive pages land on different dies and program in parallel.

### 7.2 Block states
`FREE -> OPEN -> FULL -> (GC) -> FREE`, or `-> BAD`. Per block: valid-page count,
`reloc` (ECC-triggered refresh) and `retire` (program failed) flags.

### 7.3 Garbage collection
* **Victim**: blocks flagged for refresh/retire first, otherwise the GC policy's
  choice (`src/hw/ftl/gc.rs`, [GC.md](GC.md)): *greedy* (fewest valid pages) by
  default, *cost-benefit* with feature `gc-cost-benefit`. A block with no invalid
  pages is never chosen.
* **Relocation**: read each valid page (with ECC), program it via the GC stream,
  update L2P, erase the victim. Reads are issued back-to-back and each program
  starts when its read completes; die/bus timelines produce the overlap.
* **GC stream** is separate from the host stream (cold data is segregated from
  hot data) and **striped across all dies** so relocation programs run in parallel.
* **Triggers** (the policy's thresholds; these are the defaults)
  * Background: free blocks `< GC_FREE_HIGH` (= 2·dies+4 = 12). Runs concurrently with host
    I/O; when the pool is low the next job is issued immediately and per-die NAND
    queues provide the back-pressure.
  * Foreground (safety net): free blocks `<= GC_FREE_MIN` (= dies+2 = 6): the
    write waits for GC to finish. The reserve must cover one fresh block per GC
    stream; a smaller value caused relocation to abort and writes to fail
    (found and fixed during testing).

### 7.4 Wear leveling
* **Dynamic**: every new write/GC block is the *least-worn* free block.
* **Static**: cold data would otherwise pin young blocks forever. When
  `max erase count - min erase count (of blocks holding data) >= WL_DELTA` and at
  least `WL_ERASE_INTERVAL` erases have happened since the last move, the
  coldest FULL block is relocated onto the *most-worn* free block (dedicated WL
  stream), returning the young block to the pool. Idle-time only.
* Measured (150k writes, 5 % hot set): spread 78 without WL vs 7 with WL.

### 7.4.1 Bad-block management
| Event | Response |
|---|---|
| Factory bad blocks | marked at init, never allocated |
| Program failure | page consumed, write retried in another block, failing block closed and flagged `retire`; GC later relocates its valid pages and retires it (no erase) |
| Erase failure / P/E > endurance | block marked bad, removed from the pool |
| Pool exhausted | `NO_SPACE` returned to the host; acknowledged data stays readable (tested to end-of-life) |

### 7.5 ECC, read retry, refresh
Raw bit errors per page ≈ `(0.2 + 0.002·P/E) + injected`. ECC corrects up to 8 bits
(+2 us decode). Beyond that the controller re-senses with shifted read
voltage (modelled as halving the error count) up to 3 times; each attempt
costs a full tR + bus + decode. If still uncorrectable: `MEDIA_ERROR`, zeroed
data. When a *corrected* read had `>= 6` bit errors the block is flagged and
relocated in the background (read-disturb / retention refresh).

### 7.6 Error-handling matrix
| Error | Detected by | Result |
|---|---|---|
| ≤ 8 raw bit errors | ECC | transparent; counters updated |
| 9–32 raw bit errors | read retry | success, higher latency (~190 us vs 67 us) |
| > ~32 raw bit errors | retry exhausted | `MEDIA_ERROR`, zeroed buffer |
| DMA bus error | DMA status | `DMA_ERROR`; write not mapped |
| NAND program fail | status | retry + retire block |
| Out of flash | allocator | `NO_SPACE` |
| Bad LBA range / length | validation | `INVALID_FIELD` |

### 7.7 Background scheduler
`bg_tick` is armed after every completion if `ftl_bg_needed()`
(GC pool low, flagged block, or WL candidate). WL and refresh yield to host I/O;
GC does not when the pool is below `GC_FREE_HIGH`.

### 7.8 Power-loss recovery
`ftl_rebuild` scans every page's OOB, keeps for each LBA the copy with the
highest sequence number, recomputes valid counts and block states. Partially
filled blocks are closed (GC reclaims them). Not persisted in this model: TRIM,
refresh/retire flags.

## 8. Performance model

All operations return completion times from per-resource busy-until timelines
(one per die, one per channel bus, one per DMA channel, one for the CPU).

```
NAND read    : start = max(t, die_free)      sense tR ─► bus ─► ECC decode (repeat on retry)
NAND program : bus in (needs die + bus free) ─► tPROG
NAND erase   : die busy tBERS
Idle 4K read : 1.0 doorbell + 1.5 fetch + 50 tR + 10.2 bus + 2.0 ECC + 1.65 DMA + 0.8 cqe = 67.2 us
Idle 4K write: 1.0 + 1.5 + 1.65 DMA + 0.8 = 5.0 us (cached)
```

Measured results (`make demo`, defaults) and why:

| Workload | Result | Explanation |
|---|---|---|
| seq write 512 KiB (fits cache) | 3146 MB/s | DRAM absorbs it; limited by host link |
| seq write sustained | 40.8 MB/s | 4 dies x 4 KiB / 410 us ≈ 40 MB/s program-bound |
| seq read 64K QD8 | 272 MB/s | 4 dies x 4 KiB / (tR+bus ≈ 60 us) |
| rand read 4K QD1 | 14.9 k IOPS, 67 us | latency-bound |
| rand read 4K QD8 | 43.9 k IOPS | die parallelism, 2.9x QD1 |
| rand write, drive full | 6.4 MB/s, WAF 3.4 | GC copies ~2.4 extra pages per host page, plus 3 ms erases |
| steady-state write latency | p50 0.8 ms, p99 ≈ 125 ms | 128-page cache drains at ~1.5 k IOPS -> ~80 ms queueing |
| reads while GC runs | p99 ≈ 0.4 ms, rare multi-ms outliers | reads queue behind programs/erases on the same die |

These are small-drive numbers (4 dies, single-plane, 4 KiB pages). Scale with
`NUM_CHANNELS`, `DIES_PER_CHANNEL`, timings and `WRITE_BUF_SLOTS`. To calibrate to a
specific product, set tR/tPROG/tBERS/bus speed from the NAND datasheet and the
link rate from the PCIe generation/lanes.

## 9. Test plan (`make test`, all pass, ~390 k assertions, clean under ASan/UBSan)

| Test | Requirement exercised |
|---|---|
| init_and_geometry | DMA + SSD initialization, capacity, bad-block table |
| write_read_integrity | 1..16-LBA commands, scatter-gather DMA, data correctness |
| unmapped_reads_zero, trim | mapping semantics |
| invalid_commands | validation / error status |
| dma_bus_error | DMA error path, write not mapped, controller recovers |
| queue_full_and_completion_notification | SQ full, one notification per command, ring wrap + phase bit |
| idle_latencies | 67 us read / 5 us write against the formulas |
| write_buffer_hit_and_backpressure | cache hit latency, back-pressure growth |
| flush_waits_for_nand | flush barrier semantics |
| gc_integrity_under_overwrites | fill 100 %, 30 k random overwrites, GC active, all data verified, WAF bounds |
| wear_leveling | hot/cold workload, spread with vs without WL |
| ecc_error_handling | correctable, read-retry, uncorrectable, refresh relocation |
| program_failure_and_bad_block_retirement | injected program fail, retry, retirement, data intact |
| endurance_exhaustion | blocks wear out, graceful `NO_SPACE`, acknowledged data survives |
| power_cycle_recovery | mapping rebuild from OOB, drive usable afterwards |
| parallelism_and_throughput | IOPS scaling with QD, upper bound, percentile sanity |

## 10. Limitations

* Data is copied to NAND storage when the program is *issued*; the write-cache
  slot is a timing token, so a power cut *inside* the cache window is not
  modelled as data loss.
* Single-plane NAND by default (features `planes-2` / `planes-4` add independent planes, `docs/PLANES.md`), SLC-style timing (no TLC page types, no lock-step multi-plane/cache
  commands, no suspend/resume of erase), one LBA size.
* One queue pair, no priorities, no interrupt coalescing, contiguous host
  buffers (no PRP/SGL lists).
* The L2P map is checkpointed to flash with a TRIM journal and a bounded mount (`docs/POWER_SAFETY.md`); the `size-tiny` geometry still scans every page and does not persist TRIM.
* Foreground GC blocks only the write that triggers it; it is a safety net.

Natural extensions: multi-queue arbitration, PRP/SGL, TLC/QLC timings,
checkpointing, die-level GC scheduling, thermal throttling.

## 11. Porting to real hardware

1. Replace `sim_time` with a hardware timer and interrupt dispatcher
   (`sim_schedule` -> timer one-shot; handlers stay as they are).
2. Replace `dma_hw.c` with the SoC's register definitions; `dma_drv.c` already
   programs descriptors/registers and runs from the ISR. Use `volatile` MMIO
   accessors in place of the struct and `dma_hw_write_ctrl`.
3. Replace `nand.c` with the flash-controller driver. The contract is: issue
   operations, receive completion + status; ECC/retry moves into the ECC engine.
4. Keep `ftl.c`, `ssd_fw.c` unchanged except: replace "return completion time"
   logic with completion callbacks from the flash controller.
5. Size buffers and `SSD_NUM_CTX` for the target SRAM/DRAM.
