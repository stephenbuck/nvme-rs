# Static allocation of the FTL: investigation (nothing implemented)

Scope: `src/hw/ftl.rs` (the mapping / GC / wear-leveling tables) and, because the FTL owns it, `src/hw/nand.rs` (the media model).  Sizes are for the default geometry in `config.rs`
(2 channels x 2 dies x 32 blocks x 64 pages x 4 KiB = 128 blocks, 8192 pages, 6144 logical blocks at 25 % over-provisioning).

## 1. What allocates today

| Item | Where | Type | Bytes (default config) | When |
|---|---|---|---|---|
| L2P table | `Ftl.l2p` | `Vec<u32>`, `LOGICAL_BLOCKS` | 24 KiB | construction |
| Page valid map | `Ftl.page_valid` | `Vec<bool>`, `TOTAL_PAGES` | 8 KiB (1 KiB as a bitmap) | construction |
| Block table | `Ftl.blk` | `Vec<Blk>`, `TOTAL_BLOCKS` | ~1 KiB | construction |
| Write points, RUH state, counters | `Ftl` fields | fixed arrays already | < 1 KiB | inline |
| `rebuild()` scratch `best` | `ftl.rs:196` | `vec![0u64; LOGICAL_BLOCKS]` | **48 KiB, per call** | power-loss recovery only |
| `relocate_block()` page buffer | `ftl.rs:391` | `vec![0u8; PAGE_SIZE]` | **4 KiB, per call** | every GC / WL / refresh of a block |
| NAND data | `Nand.data` | `Vec<u8>` | 32 MiB (lazily committed zero pages) | construction |
| NAND OOB / injected / block meta | `Nand` | 3 `Vec`s | 128 KiB + 16 KiB + ~1 KiB | construction |

So the FTL's steady-state tables are three `Vec`s totalling about 33 KiB, allocated once; **the only per-operation allocation is the 4 KiB buffer in `relocate_block`** (plus the 48 KiB scratch
in `rebuild`, which runs once per boot).  Read, write, trim and FDP paths do not allocate (verified by grep: no other `Vec`, `vec!`, `Box`, map or `VecDeque` in `ftl.rs`).

## 2. What "static" can mean here (three levels)

| Level | Meaning | Change | Value |
|---|---|---|---|
| A. No per-operation allocation | tables stay `Vec`/`Box`, but `relocate_block` and `rebuild` stop allocating | small | removes the only runtime allocator use on the FTL path |
| B. Inline arrays | `[u32; LOGICAL_BLOCKS]`, `[bool; TOTAL_PAGES]` (or a bitmap), `[Blk; TOTAL_BLOCKS]` as `Ftl` fields; `Ftl` itself placed in a `StaticCell` | medium | no allocator needed for FTL state; size visible in the linker map |
| C. Whole model static, no allocator | additionally `Nand` metadata as arrays, `Nand.data` as a fixed array or an external flash driver | large | `#![no_std]` without `alloc` for the FTL |

### Level A (recommended first, about 20 lines)

* `relocate_block`: the 4 KiB buffer is a **per-worker scratch page** in controller DRAM: `SCRATCH_OFF` already exists for exactly this (see `PAGE_BUFFERS.md`), but the FTL sits below the
  controller (`Rc<RefCell<Ftl>>` in `Subsystem`) and does not know a worker id.  Two options: (1) give `Ftl` one owned `page_buf: [u8; PAGE_SIZE]` field (4 KiB of static RAM, safe because the FTL
  is behind a `RefCell` borrow, so one relocation runs at a time: **verify** that no `.await` happens while the borrow is held, otherwise the single buffer would be shared across suspension
  points); (2) pass the caller's buffer in (`gc_one(t, buf)`, `wl_one`, `background`, `foreground_gc`), which threads a parameter through four call chains.  Option 1 is simpler.
* `rebuild`: the `best` array is only needed to pick the highest sequence number per LBA.  It can be avoided without any array by reading the sequence from the OOB of the page the L2P currently
  points to (`self.nand.oob(cur).seq`): one extra OOB read per page, no 48 KiB.  Behaviour identical (same winner); cost: a few extra memory reads during a once-per-boot scan.

### Level B (what "static allocation" most likely means)

```rust
pub struct Ftl {
    pub nand: Nand,
    l2p: [u32; LOGICAL_BLOCKS],        // 24 KiB
    page_valid: [u64; TOTAL_PAGES / 64], // bitmap, 1 KiB (was 8 KiB as Vec<bool>)
    blk: [Blk; TOTAL_BLOCKS],           // ~1 KiB
    ...
}
```

Issues to decide:

1. **Stack construction.**  `Ftl::new` returning a 26 KiB-plus struct by value puts that on the stack twice (build, move) on a small MCU.  Use `StaticCell::init_with(|| Ftl::new(..))`
   (embassy-style, constructs in place) or `MaybeUninit` plus field-wise init.  The existing `format()` already fills the tables, so initial values can simply be zeros / `UNMAPPED` written by `format()`
   after the struct is placed.
2. **Multiple instances.**  Tests build many `Ftl`s per process (a power-cycle test builds two: `into_nand` then `Ftl::new` again, `system.rs:196`), so tables cannot be `static mut` globals without
   breaking tests.  Inline arrays inside the struct work for both: firmware puts the struct in a `StaticCell`, tests put it in an `Rc` as today.  Only `Rc<RefCell<Ftl>>` would need to become
   `&'static RefCell<Ftl>` on target, a type-alias or a lifetime parameter on `Subsystem`.  (`Rc` and `StaticCell` already coexist in `tasks.rs` for `Ssd`.)
3. **Geometry is fixed at compile time** (already true: `config.rs` constants), so arrays are the right shape; making geometry runtime-configurable is incompatible with this and nothing in the crate does so.
4. **Debug / test builds on the host**: a 24 KiB array inside a struct that is `Rc::new`'d is built on the test thread's stack first (2 MiB default, fine here; `Nand` is separate).  Keep `Box::new` for host builds if a larger geometry is ever configured.
5. **Wear counters, bad-block table across power cycles**: still model-only (the FTL tables are rebuilt from OOB).  Static allocation does not change persistence.

### Level C (the NAND model)

`Nand` is the simulator's flash chip: 32 MiB of data does not belong in MCU RAM.  On target the NAND is an external device behind a driver (`NorFlash`-style trait for NAND does not exist in the crate yet), so
the right split is: FTL tables static (level B); `Nand` becomes a trait (`read_page`, `program_page`, `erase_block`, `oob`) with the in-RAM model as the simulation implementation and a driver on
hardware.  That is an interface change touching `ftl.rs` (about 40 `self.nand.` call sites), `system.rs`, and every test that pokes `ftl.nand` for fault injection (inject bit errors, bad blocks).  The
metadata that the model keeps (OOB 128 KiB, injected-error counts 16 KiB, per-block meta) is simulator state that does not exist on hardware (real OOB is in the flash page itself).

## 3. Size and RAM budget (default config)

| Item | Heap today | Static B | Notes |
|---|---|---|---|
| L2P | 24 KiB | 24 KiB | one `u32` per 4 KiB of host space: 4 bytes per 4 KiB = 0.1 % of capacity (the usual 1:1000 rule) |
| page_valid | 8 KiB | 1 KiB (bitmap) | `bool` per page is the biggest waste; bitmap needs `get/set` helpers, ~30 call sites in `ftl.rs` (`page_valid[` count to confirm) |
| blk | ~1 KiB | ~1 KiB | `Blk` is 6 bytes of fields padded; `#[repr(C)]` + reorder to 6 / 8 bytes |
| transient | 4 KiB per GC + 48 KiB at boot | 4 KiB static + 0 | after level A |
| **FTL total** | **~33 KiB + transients** | **~30 KiB, no allocator** | |

L2P scales linearly with capacity: a 1 TiB model would need 1 GiB of L2P, so any real-size drive (or a larger test geometry) needs a **cached / paged L2P** (the HMB feature in `hmb.rs` is the natural backing store).  A fixed
array is correct for the emulator's small geometry; the design note should say so.

## 4. Risks

* GC allocation failure is today a `NoSpace` result for flash, not for RAM; with static arrays there is no new failure mode, which is the point.
* Moving `page_valid` to a bitmap changes `Vec<bool>` semantics at one spot per caller: write helpers `pv_get/pv_set` and run the existing FTL tests (GC, WL, rebuild, FDP: `ftl_tests`, `fdp_tests`, `nand_tests`,
  `power_loss` tests).
* The single shared relocation buffer must not be held across an `.await`.  `Ftl` methods are synchronous (`fn relocate_block(&mut self, ...)`, no `async`), so a `RefCell` borrow around them cannot interleave with another task: this holds today and a unit test can pin it.
* Testing so far in the project is against simulated NAND with stand-in Embassy crates; none of this has run on a flash chip, and timing/stack effects on target are unmeasured.

## 5. Proposed steps (if wanted)

1. Level A: `page_buf` field in `Ftl` for `relocate_block`; OOB-based `rebuild` without `best`; add the FTL to `identify_heap_tests`-style allocation counting (GC and rebuild paths measured at 0).
2. `page_valid` as a bitmap with `pv_get/pv_set/pv_clear_all` (saves 7 KiB).
3. Level B: inline arrays; `Ftl::new` fills in place via `format()`; `StaticCell` placement note in `tasks.rs` docs; keep tests on `Rc`.
4. Level C (separate project): a `NandDevice` trait; the model becomes one implementation.

## 6. Decisions needed

1. Stop at level A, or go on to level B (arrays inside `Ftl`)?
2. Bitmap for `page_valid` (smaller, needs helpers) or keep `[bool; N]` (simple)?
3. For `relocate_block`: one buffer owned by `Ftl` (simplest) or the caller's per-worker scratch page passed down?
4. Is a `NandDevice` trait (level C) in scope, or is the NAND model a simulator-only object?
5. Should L2P paging through HMB be investigated next, for geometries beyond a few hundred MiB?

---

# Implemented (level A and part of B)

Done in the page-buffer pass (`PAGE_BUFFERS.md`): `relocate_block` uses a preallocated `bounce` page; `rebuild` has no scratch table; `page_valid` is a bit set (1 KiB).  The L2P and block tables are still `Vec` / boxed slices **allocated once in `Ftl::new`**, not inline arrays: level B (arrays inside `Ftl`, placed in a `StaticCell`) and level C (a NAND device trait) are not done.  Measured: 12 000 random overwrites after a full fill (more than 50 GC runs) allocate nothing.
