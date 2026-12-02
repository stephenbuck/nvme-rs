# Page-sized heap buffers (`vec![0u8; 4096]` and friends): investigation (nothing implemented)

Investigation only.  Counts are from `grep` and a small script over `src/` (not `tests/`, not `src/bin/`), after the vendor / nvme / kv / zns work of this
session; "gated" means the function carries `#[cfg(feature = "host")]` (initiator / test side, absent from firmware builds).  Allocation counts at run
time come from the existing counting allocator test (`tests/identify_heap_tests.rs`, see `HEAP.md`); I did not add measurements for this note.

## 1. Census of zeroed buffers (81 `vec![x; n]` sites in `src/`)

### A. Wrappers that only exist to return an owned page: 21 sites, all page sized

`build_X(..) -> Vec<u8>` that do `let mut v = vec![0u8; 4096]; write_X(.., &mut v); v` around a `write_X(.., &mut [u8])` that the firmware already uses.

| File | Sites | State |
|---|---|---|
| `controller/nvme.rs` | 13 (identify controller / ns list / io ns list / cmd effects / feature effects / ns descriptors / 3 identify stubs / smart / error / supported-log / sanitize) | **gated** this session |
| `cmdset/kv.rs`, `cmdset/zns.rs` | 3 | gated |
| `cmdset/compute.rs` | `build_cp_identify_namespace`, `build_slm_identify_namespace`, `build_cs_identify_controller` (3 x 4096), `build_program_list` | **still ungated**: used only by hosts / tests; same treatment |
| `controller/ns.rs` | `build_ctrl_list`, `build_ns_create_data` (2 x 4096) | **ungated**; host API (`ns_create`, `ns_attach`) and `fdp.rs` use them; gate or add `_into` |
| `features/power.rs` | descriptors (32 x PS_COUNT), APST (APST_BYTES) | wrappers around the "no heap" `_into` forms: gate |
| `firmware/fwupdate.rs` | `build_fw_slot_log_for` (512), `build_fw_image` | slot log has an `_into`; image builder is a test / host helper |

Nothing here needs a pool page: the firmware never calls the wrappers.  The cost of finishing the job is a `#[cfg]` line per function and
a check that no firmware code calls them (the compiler finds out in the default build).  Estimated: under an hour.

### B. Firmware (non-gated) paths that allocate a page or a page-derived buffer per command or per event

| Site | When it runs | Size | Can a PRP pool page be used? |
|---|---|---|---|
| `hw/ftl.rs:391` `relocate_block` | every garbage-collected / wear-levelled / refreshed block | 4096 B (`vec![0u8; PAGE_SIZE]` once per block, then reused for the block's pages) | **No**: `hw/ftl.rs` is the hardware layer: it has no `Ssd`, no pool and no `await`.  Use a **preallocated field** (`Ftl::bounce: [u8; PAGE_SIZE]` boxed once at construction) or a stack array in the (synchronous) function |
| `hw/ftl.rs:196` `rebuild` | power-loss recovery, once per boot after an unclean shutdown | `vec![0u64; LOGICAL_BLOCKS]` = 64 KiB | no: too big for a page; a `Box<[u64]>` field built at construction or reuse of the L2P table's own storage; rare path, acceptable |
| `hw/dma_hw.rs:246` | the DMA model's region-to-region copy when source and destination overlap: `to_vec()` | `len` (up to a transfer) | no: hardware model; `copy_within` when same region, a chunked copy through a small stack array otherwise |
| `cmdset/pi.rs:313-316` `pi_zero_md` (Write Zeroes on a namespace with metadata) | each such command | one page of zeros plus **one `Vec` of metadata per block** | partly: the zero page is only needed for the guard CRC of zero data: compute the CRC of 4096 zero bytes once (a constant or `crc16_update` over a stack zero chunk); the per-block metadata is the next row |
| `cmdset/pi.rs:165, 233-238, 276` and the metadata store `BTreeMap<u32, Vec<u8>>` | every Read / Write / Verify on a namespace with metadata | 8 or 64 B per block, one allocation per block, plus a `Vec<Vec<u8>>` per command | no: not page-sized, but it is the **largest remaining per-block allocator**.  A fixed table `[u8; ms]` per block (state, `LOGICAL_BLOCKS x 64` = 512 KiB) or metadata in the NAND OOB (see `E2E_PROTECTION.md` option B) removes it |
| `transport/prp.rs:469, 484, 532`; `transport/sgl.rs:235, 247` | PRP / SGL list handling: `PageList` copies (`pages.to_vec()`), list bytes `Vec::with_capacity` | up to a page per list | **yes**: the list is already fetched into a pool page; decoding in place avoids the copy (the PRP / SGL work already moved most of this; these are leftovers on the `host` / error paths: check) |
| `controller/admin.rs:703` `admin_data_in` | only for the compatibility API (removed from vendor this session) | `len` | now has no firmware caller except compute (`compute.rs:597, 753`): make those use `admin_data_in_with` (pool page) and delete it |
| `controller/host/memory.rs` (`host_copy_out`) | `host_with(.., s.to_vec())`: host-memory helper | any | host side |
| `controller/supervisor.rs`, `features/lbastatus.rs`, `features/selftest.rs`, `features/pel.rs`, `features/rsv.rs` | reports and logs built in `Vec`s | mostly small | each already holds a pool page (`prp.acquire()` appears at lbastatus.rs:183, pel.rs:387, selftest.rs:288): finish moving their outputs there |

### C. State allocated once at construction (not temporaries): leave alone

`hw/nand.rs:113-116` (32 MiB model), `hw/dma_hw.rs:190-192` (host RAM model 4 MiB, device DRAM, CMB), `hw/ftl.rs:128-129, 749` (page-valid, block table, L2P),
`cmdset/zns.rs:127` (4 MiB zone data, boxed), `cmdset/kv.rs` (index + 1 MiB arena, boxed), `cmdset/compute.rs:142-149` (programs, SLM), `hw/nor.rs:1137`,
`transport/mctp.rs:147, 158`.  These are allocated **once**; the heap does not grow or fragment after the subsystem is built.  Removing them from the heap
means replacing them with static memory (a linker section / `static mut` / `StaticCell`), a board-level decision, not a refactor.

## 2. What the PRP pool really offers (and what it does not)

Facts from the code (`transport/prp.rs`, `config.rs`):

* **8 pages** of controller DRAM (`PRP_POOL_PAGES`), taken one at a time (`prp.acquire().await`) or as a run of adjacent pages (`prp.acquire_bytes(len)`, up to
  `ADMIN_XFER_MAX` = 8 KiB for admin data built or parsed in place), first fit, waiting when no run is free, returned on drop (`transport/dataptr/pagepool.rs`).  Used today by
  Identify, Get Log Page, vendor admin commands, Security Send / Receive (up to 8 KiB), MI, PEL, LBA status, self-test, PRP list fetches and SGL.
* **NVM staging pool** (`NVM_STAGE_POOL_PAGES`, at the start of controller DRAM): before a command runs, its worker takes a run of adjacent pages sized to the command's data
  (one page per block for Read / Write / Compare / Zone Append, one for commands without data, `NVM_STAGE_MAX_PAGES` = MDTS for the rest), and `buf_off(id)` points into it.
  The default pool lets every worker hold a full run at once; a smaller one makes large commands wait for each other.
* There are other fixed pages too: **one scratch page per worker** (`SCRATCH_OFF`, used by Compare / Verify),
  the **copy area** (`COPY_OFF`, `COPY_MAX_BLOCKS` pages, only valid inside one synchronous step) and the admin buffer.  Most of what the census calls "a page for this command" can
  use one of those without any waiting at all.

Fit rules:

| Needs | Use |
|---|---|
| a page that is DMAed to / from the host in an admin command | **pool page** (already the pattern: `admin_identify`) |
| a page used only inside a synchronous step on the I/O path | the **worker's scratch page** or the **copy area** (no await, no contention) |
| a page inside `hw/` (FTL, NAND, DMA model) | a **preallocated field** or a **stack array**: the pool is not reachable |
| a page that must live across commands | **state**: a boxed buffer at construction |
| more than a page | a staging buffer, or chunk it |

### Risks of leaning harder on the pool (to check before moving more code there)

1. **Hold-and-wait.**  `prp.rs` documents "a worker holds at most one pool page at a time, so the pool cannot deadlock", but `admin_identify` acquires a page for the structure
   and then calls `prp_resolve`, which acquires a second page for a PRP list (the code even comments on it), and the vendor admin handler now holds one for its whole `busy_ns`.
   With 4 pages that is safe only as long as at most one admin command is in flight and I/O workers release their list page without waiting for anything else.  Admin commands
   do appear to run one at a time, but the doc comment is now wrong, and nothing in the code enforces it.  A test with a slow vendor handler plus PRP-list I/O would settle it.
2. **Starvation.**  A held page for `busy_ns` (vendor commands) leaves 3 pages to the I/O workers' PRP list fetches (`SSD_NUM_CTX` workers).  Counted in `PrpStats::pool_waits`: measure first.
3. **Synchronous code cannot wait.**  A `try_acquire` variant would have to fail some command; the scratch / copy areas are safer there.
4. **Stack, not heap, is the other option and it has its own cost.**  `HEAP.md` already notes that stack use grew (per-worker futures carry stack arrays).  A `[u8; 4096]` local in a sync
   function is fine; in an `async fn` it is part of the future if held across an `await`, which multiplies by the worker count.

## 3. Proposed order if you want it built

1. **Finish the gating of wrappers (A)**: compute, ns, power, fwupdate: mechanical, compiler-checked.  Removes the last page-sized `vec!` from non-host code in `cmdset/` and `controller/`.
2. **`relocate_block` bounce buffer**: a boxed page in `Ftl` (or a stack array): one-line change, removes a page allocation per GC'd block, the most frequent remaining firmware allocation.
3. **`pi_zero_md` and the per-block metadata allocations**: constant CRC of the zero page and per-block fixed storage; this is the one change that touches design (metadata store), and ties to `E2E_PROTECTION.md`.
4. **PRP / SGL / compute leftovers** (B, last rows): decode in the pool page, drop `admin_data_in`.
5. **Add measurement**: extend the counting-allocator test to GC / wear levelling / Write Zeroes with metadata so each of the above has a before / after number.  Without it the claim "no allocation" stays unverified for these paths (`HEAP.md` lists them as "not measured").
6. **Document the pool invariant** (risk 1) and add the deadlock test.

## 4. Decisions needed

1. Is the target "no `vec!` in firmware builds (host-gated wrappers allowed)" or "no heap after construction in firmware, measured by the counting allocator"?  The second needs step 5 and covers more than page buffers.
2. For the FTL: preallocated boxed bounce page (adds 4 KiB of state) or a stack array (adds 4 KiB of stack in the GC path)?
3. Metadata store: keep `BTreeMap<u32, Vec<u8>>` (simple, allocates per block) or fixed per-block storage (512 KiB at 64 B metadata) or in-NAND OOB (see E2E note)?
4. Are the pool-page hold-and-wait cases (risk 1) worth a test and a reserved page for admin before more code moves onto the pool?

---

# Implemented (the "no heap after construction" pass)

Goal as given: **no heap allocation after construction in firmware, optimized for embedded use** (small fixed RAM, features that are off cost nothing).  What was done, what was measured, and what is **not** done.

## Done

| Item | Change | RAM effect |
|---|---|---|
| FTL `relocate_block` | one `bounce` page owned by `Ftl` (allocated in `Ftl::new`); the page is `take`n for the duration of a relocation (the FTL is synchronous and `program_lba` never starts another relocation, so no nesting) | 4 KiB static, was 4 KiB per GC'd block |
| FTL `rebuild` | no `best[]` table: the winner for an LBA is decided by comparing the sequence number in the OOB of the page the L2P already points to | **-48 KiB** transient at boot |
| FTL `page_valid` | `Vec<bool>` -> bit set (`util::bits::BitSet`) | 8 KiB -> 1 KiB |
| Uncorrectable marks (`poison`) | `BTreeSet<u32>` (one node allocation per Write Uncorrectable) -> `BitSet` over `LOGICAL_BLOCKS` | 768 B fixed, no allocation per command |
| PI metadata (`pi.rs`) | `BTreeMap<u32, Vec<u8>>` (one allocation per block) -> one boxed array `MD_BLOCKS x 64 B` plus a presence bit per LBA; per-namespace formats `BTreeMap` -> `[NsFmt; NS_SLOTS]`; write path validates into the worker's **scratch page** (`MAX_XFER_BLOCKS x 64 B` fits, asserted at compile time) and commits after the data is written; read path copies metadata block by block to host memory; Write Zeroes computes the guard of a zero page with a 256 B stack block | 384 KiB when the new `pi` feature is on (64 B x 6144 LBAs), **0 when it is off** (`MD_BLOCKS = 0`, only LBA format 0, Identify reports NLBAF 0) |
| Feature `pi` (new, default on) | gates the metadata store and the extra LBA formats | embedded builds drop 384 KiB by turning it off |
| Compute: Load Program and Memory Range Set Management | data is parsed / copied **in the PRP pool page** (`admin_data_in_with`), `admin_data_in` (the `Vec` copy) has no firmware caller left; `RangeSet` uses inline `SmallVec` (`CP_MAX_RANGES` entries), the set table is a `SmallVec` of `CP_MAX_RANGE_SETS` | ~2 KiB state, no allocation per set |
| DMA model CMB copy | `to_vec()` -> `copy_within` (same region) or a 256 B stack chunk loop | none |
| Host-only wrappers | gated with `host`: `build_cp_identify_namespace`, `build_slm_identify_namespace`, `build_cs_identify_controller`, `build_program_list`, `build_program_types`, `build_mrs_list`, `build_ctrl_list`, `build_ns_create_data_shared`, `host_pi`, `build_fw_slot_log_for`, `build_fw_image`, power-state and APST builders / parser, `build_ns_create_data_fdp`, and the PRP host builders (`prp_build*`, `host_prp_buf`, `prp_write_data`, `prp_read_data`) | removes code from firmware images |

`src/util.rs` (see `UTIL.md`) gained `bits::BitSet`; all of the above builds in the default, `--no-default-features`, `--features host`, `--features sim,pciem,defmt,tcg` and `--no-default-features --features pcie,virt,tcp,rdma` configurations.

## Measured (counting allocator, `tests/identify_heap_tests.rs`, zero allocations asserted)

* the I/O workloads and NVM commands that were already covered, KV / ZNS / SLM / SGL (unchanged: 0);
* **new**: `garbage_collection_stays_off_the_heap` (fills the logical space, then 12 000 random overwrites with the counter on; the test fails unless more than 50 GC runs happened in the window) = **0 allocations**;
* **new**: `protection_information_stays_off_the_heap` (Format NVM with PI, write with PRACT, read with metadata, Verify, write with host metadata, Write Zeroes, Write Uncorrectable, Trim, a warm-up pass first) = **0 allocations**.

## Not done: where heap use remains (grep estimate, crude; construction-time state and host-gated code excluded as well as I could)

By number of candidate sites: **Opal / TCG** (`opal.rs`, ~47), **MCTP / NVMe-MI** (`mctp.rs`, ~34), **NVMe/TCP** (`nvmetcp.rs`, ~14) and the other fabrics / port code (`nvmerdma.rs`, `port.rs`), **Execute Program** and the program images (`compute.rs` ~15: `ProgramSlot.image`, `filled`, decoded `code` / `bpf` `Vec`s, the trace, `staging().to_vec()`), the **UART / supervisor** console, **NOR** (`nor.rs`), **RoT** (`rot.rs`), **migration dirty log** (`BTreeMap`), reservations (`rsv.rs`), `arb.rs`, and small items in `selftest`, `nswp`, `ratelimit`, `pel`, `lockdown`.  I have **not** measured any of these paths: the counting-allocator rows above are the only evidence for "0".  The claim "no heap after construction" is therefore **true for the measured paths only**, not for the firmware as a whole.

Each remaining group needs a design decision (fixed arrays with a configured maximum, an arena, or a pool page) and a measurement row; the biggest by RAM are the Execute Program image storage (4 downloadable x 16 KiB) and the Opal tables.

## Risks

* The metadata commit reads the scratch page after the write loop; the scratch page of a worker is only used by that worker's own commands, which are serial, but a future command that uses the scratch page **between** prepare and commit (an await in the write path with another use) would corrupt the metadata.  Today nothing does; a debug assertion would pin it.
* `pi` off changes behaviour (Format NVM with LBA format 1 or 2 is rejected, Identify shows one format): the default stays on.
* The FTL `bounce` take/replace pattern leaves an empty `Box<[u8]>` during relocation: a nested call would panic on the empty slice (none exists).
* Everything was run against the Embassy stand-ins and the simulated NAND, host and PCIe; spec details are from memory and libnvme.
