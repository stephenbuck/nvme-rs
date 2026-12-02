# A shared `util` module for duplicated helpers: investigation (nothing implemented)

Investigation only.  "Console" in the request is read as "consolidate".  Method: a script that lists every free function of at most 12 lines in `src/` and `tests/`, groups
them by normalised body (name ignored), plus `grep` counts of call sites.  Numbers below are from that run.

## 1. What is duplicated

### Byte-order accessors: three naming families, five copies of the same bodies

| Family | Where | Functions | Call sites |
|---|---|---|---|
| `get_u16/32/64`, `put_u16/32/64`, `put_str`, `get_str` | `controller/nvme.rs:616-645` (`pub(crate)`) | 8 | **put 218, get 142, put_str 10** in 12 files |
| `le16/32/64` | `transport/fabrics.rs:36-46` (`pub(crate)`), `transport/pciem.rs:170-178`, `hw/nor.rs:215-220` (le16, le32), `features/rsv.rs:248` (le64) | 9 (bodies identical in two spellings: `from_le_bytes([b[o], b[o+1]])` and `b[o..o+2].try_into().unwrap()`) | 95 in 5 files |
| `get16/32`, `put16/32` | `virtualization/virt.rs:175-186` | 4 | 38, one file |
| local closures `u32_at`, `u64_at` | `controller/ns.rs:323-324`, `features/lbastatus.rs:140` | 3 | local |
| the same in **tests** (`le16`, `le_u16`, `u16_at`, `u64_at`, `get16`, ...) | `admin_tests.rs`, `idlists_tests.rs`, ... | ~6 | |

Beyond named helpers: **91 inline `from_le_bytes` lines (31 files), 232 `to_le_bytes` lines (36 files), 58 `...[a..b].try_into().unwrap()` lines** in `src/`.  Every one of the 58
carries its own `unwrap` panic site.

Note that `nvme.rs` is the wrong home for the byte helpers: the Identify / log builders there are the biggest users, but `nor.rs`, `fabrics.rs`, `pciem.rs`, `virt.rs` could not use
them without importing the NVMe module, which is probably why four other files grew their own.

### CRC-32: four bitwise implementations of two polynomials

| Function | File | Polynomial |
|---|---|---|
| `crc32` | `firmware/fwupdate.rs:52` | IEEE `EDB88320` |
| `crc32_parts` | `hw/nor.rs:223` | IEEE (the same loop over a list of slices) |
| `crc32c` | `transport/mctp.rs:109` | Castagnoli `82F63B78` |
| `crc32c(seed, data)` | `cmdset/ebpf.rs:296` | Castagnoli (same loop, explicit seed) |
| `crc32` | `tests/compute_tests.rs:23` | IEEE (a deliberate reference copy: keep, it is the oracle) |
| `crc16_update` + table | `cmdset/pi.rs:95-120` | T10-DIF `8BB7` (table driven; unique) |

Each loop is the same shape: init, per byte xor, 8 shifts, final complement.  One generic `crc32_update(state, data, poly)` plus two thin wrappers would cover all four.  (They are bitwise, so
slow but tiny: the right trade for firmware without a table in flash; a table variant could sit behind a feature if throughput ever matters, see NOR / MCTP paths.)

### Small shared logic

| Item | Copies |
|---|---|
| `buf_off(id)`, `buf_dev(id)` (per-worker staging buffer offsets) | `controller/fw.rs:256, 264` and `cmdset/compute.rs:280, 283` (identical) |
| `fail(s) -> IoRes` (`(Status::Other(s), 0, 0)`) | `cmdset/compute.rs:862`, `kv.rs:339`, `zns.rs:501` |
| `put_str` / `get_str` fixed width ASCII fields | one copy, in `nvme.rs` |

### Tests: the biggest duplication by volume (does not touch firmware)

| Helper | Copies |
|---|---|
| `run(ssd, body)` = `sim::run(ssd.drive(body))` (and `run_ssd`) | **55** test files |
| `pat` / `pattern` / `payload` (deterministic test bytes, four formulas) | 13 |
| `le*` accessors | ~6 |
| `event_dw0`, `fresh`, `fill`, `image` / `img`, `us` | 2 each |

## 2. Proposal

### `src/util.rs` (public, `pub mod util;`, always compiled: no feature, no allocation)

```text
util::bytes   le16 le32 le64  /  put_le16 put_le32 put_le64  /  put_ascii (space padded) / (host) get_ascii
              be32 ... only where used (the 13 / 54 from/to_be_bytes lines are MCTP / SGL / NVMe-oF: audit before adding)
util::crc     crc32 (IEEE), crc32c, Crc32 state for incremental / multi-slice use, crc16_t10dif (moved from pi.rs)
util::mem     buf_off, buf_dev   (maybe: they depend on config only)
```

Rules for the design:

* **One spelling**: the `get_u*` / `put_u*` names are the most used (360 call sites); keep those, add the rest as thin re-exports during migration (`pub(crate) use crate::util::bytes::*;` in `nvme.rs`) so a first step changes no call site.  The `le*` family (95 sites in 5 files) and `get16/put16` (38 in one) are then renamed by a script.
* **One bounds check, one panic site**: `fn le32(b: &[u8], o: usize) -> u32 { let a: [u8; 4] = b[o..o + 4].try_into().unwrap(); ... }` panics with its own location once per call in debug and once per function when `#[inline(never)]`; with `#[inline]` the optimiser folds it into one comparison.  A version using `b.get(o..o + 4)` plus `[0; 4]` on failure would remove panics but changes behaviour on short buffers: **do not do that silently** (several callers rely on the panic in tests).
* **Visible to tests**: `pub mod util` lets the test files drop their own `le*` copies (`idlists_tests`, `admin_tests`, ...) and import `ssd_dma_fw_embassy::util`.

### `tests/common/mod.rs` (separate, test-only)

For `run`, `pat`, `fresh`, `fill`, `us`: Cargo's convention is a `tests/common/mod.rs` with `mod common;` at the top of each test file (does not compile as its own test).  Moves ~55 x 3 lines and 13 x 3 lines;
each test file gets one line.  The `pat` family has four different formulas (`*7`, `*13`, xorshift, ...): the test data would change if unified, so keep two named variants (`pat7`, `pat13`, `xorshift`) and
rename call sites rather than "merging" them.

## 3. Effect on firmware size (honest estimate, not measured here)

* Source: roughly **40 definitions fewer** (the 16 byte accessors / closures, 4 CRC loops, `buf_*`, `fail`) and one place to fix a bug in.
* Binary: small.  `#[inline]` accessors become the same machine code wherever they were already inlined; the four CRC loops are about 40 bytes each, so merging saves on the order of 100-150 bytes of code.  The
  58 `try_into().unwrap()` sites each have a panic location string and a call to `core::result::unwrap_failed`; routing them through two or three helpers **may** save a few hundred bytes to a kilobyte on
  Thumb: unmeasured; the size probe described in `CODE_SIZE.md` (when written) can check it by building before and after.
* The larger size costs are elsewhere (two huge async state machines, see the code size investigation), so this is mostly a maintenance change, not a size change.

## 4. Order of work if built

1. Create `util::{bytes, crc}`, move the `nvme.rs` helpers, add `pub(crate) use` shims: no call site changes, tests pass unchanged.
2. Replace the four CRC loops and the five `le*` copies (the compiler finds any missed import), delete the originals.
3. Rename `get16/put16` in `virt.rs`, the local closures in `ns.rs` / `lbastatus.rs`; optionally sweep the 58 inline `try_into().unwrap()` lines with a script.
4. `tests/common/mod.rs` and a script that replaces the per-file `run` / `pat` definitions; run the full suite after each step.
5. Known-answer tests for the CRCs already exist (`mctp_tests::crc32c_known_answer`, `pi_tests::crc16_t10dif_known_answer`, `compute_tests` has the IEEE reference); add the missing IEEE known answer (`"123456789" -> CBF43926`) for `util::crc`.

## 5. Decisions needed

1. Public (`pub mod util`, usable by tests and board code) or `pub(crate)` (tests keep their private copies)?  Public adds API surface that must stay stable.
2. Keep `get_u32` / `put_u32` as the canonical names (fewest edits) or switch to the shorter `le32` / `put_le32`?
3. Move `crc16_t10dif` out of `pi.rs` or leave it with the PI code (it is PI specific)?
4. Do the `tests/common` consolidation as part of this, or separately (it touches 55 files but not firmware)?

---

# Implemented

* `src/util.rs`: `pub mod util` with `bytes` (`get_u16/32/64`, `put_u16/32/64`, `put_str`, `get_str`), `crc` (`crc32`, `crc32_parts`, `crc32c`, `crc32c_update`) and `bits` (`BitSet`, added for the page-buffer work).  Known-answer tests for CRC-32 and CRC-32C (`123456789`), byte accessors and the bit set are in the module.
* The decisions I took (change them if you disagree): **public** module; canonical names `get_u32` / `put_u32` (the `le16/32/64` and `get16/put16` spellings remain as `use ... as` aliases in `fabrics.rs`, `pciem.rs`, `nor.rs`, `rsv.rs`, `virt.rs`); `crc16_t10dif` **stays in `pi.rs`** (PI specific); `tests/common/mod.rs` consolidation done for `run` (52 test files).  The four `pat` / `pattern` / `payload` variants use different formulas, so they were **not** merged.
* The four CRC loops are gone (`fwupdate.rs`, `nor.rs`, `mctp.rs`, `ebpf.rs` now use `util::crc`); `buf_off` / `buf_dev` (`compute.rs`) and `IoRes` / `fail` (`compute.rs`, `kv.rs`, `zns.rs`) live once in `controller/fw.rs`.
* Not done: the 58 inline `try_into().unwrap()` sites and the ~91 inline `from_le_bytes` lines were left; `tests/` still has its own `le*` accessors and `pat` helpers.  Full suite after this step: 886 passed, 0 failed (before the page-buffer work).
