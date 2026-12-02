# Planes (multi-plane NAND)

Features `planes-2` and `planes-4` (off by default: one plane per die, the original model).  Code: `PLANES`, `NUM_LANES` in `config.rs`; `gb_to_plane`
and the per-plane timing in `hw/nand.rs`; lane write points in `hw/ftl.rs`.  Tests: `tests/planes_tests.rs` (they hold for 1, 2 and 4 planes).
**Not measured against a real part; the model is a simplification (below).**

## Model

* **Plane of a block:** `(block number within the die) % PLANES`.  Neighbouring blocks are on different planes.
* **NAND timing:** every plane of a die has its own busy time (`plane_free[die][plane]`: its page register and array).  A read, program or erase waits
  only for its own plane, so up to `PLANES` operations on one die overlap.  The channel bus is still shared: the data transfers of the planes of a die
  (and of the other dies on the channel) take turns on it.  With one plane this is the previous per-die timing, bit for bit.
* **Lanes:** a lane is a (die, plane) pair.  The FTL's host and GC write points are per lane (`wp_host`, `wp_gc`: `NUM_LANES` of each).  Consecutive
  writes go round the lanes with the **die first**: die 0, die 1, ... then the next plane, so neighbouring pages use different dies (and channels) and only
  then the second plane of a die.  A lane opens its blocks on its own plane (least-worn free block of that plane); when that plane has none free it takes any
  plane of the die, then any die.
* **GC and wear levelling:** relocation writes are striped over the lanes the same way.  Erases of blocks on different planes of one die overlap.
  Victim selection is unchanged (it looks at valid pages, not planes), so the valid-page count decides, not the plane.
* **Not plane-aware:** FDP write points (per die; their blocks may be on any plane), the static wear-levelling stream, and the checkpoint / journal blocks.

## What this models, and what it does not

It models **independent plane operation**: the planes of a die work at the same time on unrelated pages.  That gives the throughput gain of planes
(programs, reads and erases overlap, up to `PLANES` times per die) without a multi-plane command API.  Real parts differ:

* **Lock-step multi-plane commands** (one tPROG for several planes, which needs the same page offset on every plane, and one command sequence) are not
  modelled; neither is the restriction that many parts do not allow a read on one plane while another plane programs.  The model is therefore
  optimistic for mixed workloads and about right for sequential writes.
* Plane-pairing rules (same page offset, blocks of matching address bits), cache programs and one-shot TLC programs are not modelled.
* A failed program on one plane is handled as before: its block is retired, the lane opens another block on the same plane.
* The ONFI layer (`nandctl.rs`, `onfi.rs`) has its own two-plane die and **does** model lock-step multi-plane commands (`program_multi`, `erase_multi`, `read_multi`: two planes, one array time, `docs/NANDCTL.md`), but the FTL does not use them: it runs on the behavioural `Nand`, one page at a time.  Using NandCtl's commands would mean pairing pages of two planes (same page offset) and issuing runs, i.e. a batched `NandDriver` API; that is the lock-step path and is not done.  The `PLANES` constant and the ONFI die's two planes are separate settings.

## Use

`cargo test --features sim,planes-2`.  The shell shows it: `config` prints the plane count and lanes, `lba` shows the plane of a page, `gcstat` the lane
count.  Expect higher sequential write bandwidth (up to `PLANES` times, until the channel bus or the host link limits it) and shorter GC and format times.
The default timing figures (`T_PROG_NS` and the profiles) are per page and are not changed by the plane count.
