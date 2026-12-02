# Clippy: investigation and fixes

Run: `cargo clippy --offline` (clippy 0.1.97, default lint set, library target only, **not** `--all-targets`, so `tests/` and `src/bin/` are not linted) for four configurations:
default, `--no-default-features`, `--features host`, `--features sim,pciem,defmt,tcg`.  Against my stand-in Embassy crates; lints that depend on the real crates' signatures are not covered.
Counts are lines of output; the same finding often appears in several configurations: **204 distinct warnings or errors** in total, 186 / 148 / 192 / 195 per configuration.

## 1. `cargo clippy` fails today: 2 deny-by-default lints (reported as errors, 7 lines over the configurations)

| Where | Lint | What it really is |
|---|---|---|
| `hw/dma_drv.rs:85` `DmaSystem::init` | `while_immutable_condition` | Spins on `hw.global_status & GST_READY` while holding `RefMut` and never touching the register.  In the model the register is set by `reset()`, so the loop either exits at once or fails after 1000 passes without waiting.  **On hardware this must be a volatile register read and the loop does need to wait**; today it is a latent bug that the model hides.  Fix: read through the register accessor each pass (and a timeout in time, not iterations). |
| `transport/sgl.rs:135` `sgl_walk` | `never_loop` | The outer `loop` always returns or falls into the inner `loop`; it never repeats.  Dead structure, behaviour correct as tested (SGL tests pass); remove the outer loop and the `cur` / `hops` bookkeeping, keep the inner segment walk. |

## 2. Findings that point at real behaviour, not style (worth fixing first)

| Where | Lint | Note |
|---|---|---|
| `transport/nvmetcp.rs:445` | `await_holding_refcell_ref` (and 2 more of the same lint in other configs) | `c.pending.borrow_mut()` (`pend`) is dropped before the `.await` on every path I read, so this looks like a **false positive** (clippy does not follow `drop` in the `let-else` branch), but a `RefCell` held across an await panics at run time if another task borrows it: restructure into a block that ends before the await so the lint stays on for real cases. |
| `transport/pciem.rs:286, 289` | `identity_op` | `u64::MAX & mask(e.size)` is just `mask(e.size)`: harmless, simplify. |
| `transport/smbus.rs:222` | `absurd_extreme_comparisons`-style (`min(255)` of a `u8`) | `sm.percentage_used` is already a `u8`; the clamp is dead.  Check that the field is not meant to exceed 100 (NVMe allows up to 255). |
| `features/rsv.rs:580` | `if_same_then_else` | Two branches push `NOTE_RES_PREEMPTED` for different conditions: merge, **or** one of them is meant to push a different note (check against the reservation notification table in `RSV.md`). |
| `transport/pciem.rs:762` | `let_underscore_future` | `let _ = poll_fn(..)` only to keep imports used (an `_unused` function): delete it and the imports. |
| the miscellaneous feature modules (`features/plm.rs`, ...), `controller/admin.rs` | `dead_code` | `eg_event_pending`, `clear_eg_event`, `ndas`, `lsi_interval_ns`, `lsi_alert_due`, `eg_critical_warning`, `sanitize_no_dealloc`, `wipe_page`, `nvme_err_export` are never used: features half wired (endurance-group events, LSI alerts, no-deallocate sanitize).  Either wire them up or delete them: the call is for the owner of those features.  (Pre-existing; listed in earlier notes.) |
| `lib.rs:57` | `unused_imports` | `pub use console::*` unused in `no-default-features`. |

## 3. Style lints, by count (distinct lines over the four configurations)

| Count | Lint (in clippy terms) | Machine fixable (`cargo clippy --fix`) |
|---|---|---|
| 112 | `needless_borrow`: "reference immediately dereferenced" (mostly `&mut *x`, `&mem.dev[..]` patterns) | **yes** |
| 27 | `precedence`: shifts / `|` / `*` without parentheses (`1 << 2 | 1 << 3`, `(x as u8) * 0x80 | ..`) | yes (adds parentheses; check the bit-flag expressions in `mctp.rs`, `pi.rs` read the same) |
| 26 | `manual_*` (manual range contains, manual div_ceil, manual clamp, ...) | mostly yes |
| 24 | `manual_memcpy` / `manual_slice_fill` / "manually reimplementing" | mostly yes |
| 18 | `unnecessary_cast` (`usize -> usize`, `u32 -> u32`) | yes |
| 15 | `needless_range_loop` ("loop variable used to index") | no (judgement per loop) |
| 14 | `type_complexity` | no (type aliases) |
| 13 | simplifiable expressions (`collapsible_if`, `collapsible_else_if`) | yes |
| 11 | `manual_checked_ops` / "manual checked division" (new lint, e.g. `ftl.rs:737`) | partly |
| 10 | `wrong_self_convention` ("methods called `to_*`/`into_*` usually take `self` by value") | no: renames of public API |
| 8 | `field_reassign_with_default` | yes |
| 26 | `too_many_arguments` (20 lines at 8/7 and 6 at 10/7; counts are lines over four configurations, so fewer distinct functions) | no: parameter structs (`nvmerdma`, `host/`, `rsv.rs`, `virt.rs`, `port.rs`, `mctp.rs`, `nvme.rs`, `pi.rs`, `opal.rs`) |
| 7 + 7 + 4 + 4 | `new_without_default`, `derivable_impls`, `len_without_is_empty`, `should_implement_trait` | yes for the first two; the rest add small trait impls / methods |
| rest | `redundant_closure`, `match_like_matches_macro`, `explicit_auto_deref`, `println_with_newline`, `identical blocks`, `extra_unused_lifetimes`, ... | mostly yes |

So an **estimate** of about 170 of the 204 are mechanical (from the lint names; not yet tried) (`cargo clippy --fix --allow-dirty` rewrites them, tests then show nothing changed); about **30 need a decision** (argument structs, type aliases, renames, index loops), and the **9 dead-code and 2 error items** are in section 1 and 2.

## 4. Proposed order

1. Fix the 2 errors (`sgl_walk` loop, `DmaSystem::init` wait), and the section 2 items; run the suite.  (SGL has tests; the DMA init has none that exercise the "never ready" path: add one with a model that raises `GST_READY` late.)
2. `cargo clippy --fix --allow-dirty` per configuration (**the fix must be run with each feature set**, since cfg-gated code is only visible in its own build), review the diff by file, run the full suite.
3. `type_complexity`: ~14 type aliases (mostly `(Status, u64, u64)`, `Rc<RefCell<Vec<..>>>`, handler tables).  `IoRes` is already one from the util work.
4. `too_many_arguments`: group into parameter structs where it reads better (`NvmeRdma` verb arguments, `Host::submit_*` variants, `write_rec`-style helpers); an `#[allow(clippy::too_many_arguments)]` on the wire-format constructors is the honest alternative.
5. `needless_range_loop` and `wrong_self_convention`: case by case; the second is public API (`to_*` returning by reference), so renames break tests and the `host` API.
6. Add `#![deny(clippy::all)]`-style gating in CI only after the above (or `cargo clippy -- -D warnings` for the library with `--all-targets` as a second step: **tests are not linted yet; expect another batch**).
7. Check the dead-code items with the feature owners before deleting.

## 5. Decisions needed

1. OK to run `cargo clippy --fix` over the tree (about 170 mechanical edits, touching an unknown number of files, I have not run it), or do you want it file by file?
2. Which lints should stay allowed on purpose (`too_many_arguments`, `type_complexity`, `needless_range_loop` in the register-model code, which indexes several parallel arrays)?
3. Include `tests/` and `src/bin/` in the lint run (`--all-targets`)?
4. Dead code: delete the half-wired endurance-group / LSI / sanitize helpers, or wire them to their features?

---

# Fixed

`cargo clippy --all-targets` (library, tests and binaries) now reports **0 warnings and 0 errors** in five configurations: default, `--no-default-features`, `--features host`, `--features sim,pciem,defmt,tcg`, and `--no-default-features --features pcie,virt,tcp,rdma`.  (Run on my stand-in Embassy crates with clippy 1.97's default lints; a newer clippy may add findings.)

## Errors and behaviour findings
* `DmaSystem::init`: the spin loop was dead (the register could not change inside it); replaced by one check after reset, with a comment that hardware needs a timed poll of the status register.  The latent hardware bug remains to be handled when the real driver exists.
* `sgl_walk`: the outer `loop` removed; the segment walk is unchanged.
* `nvmetcp` H2C data: the pending-table `RefCell` borrow now ends in a block before the `await`.
* `rsv.rs`: the two identical branches merged into one condition (behaviour unchanged).  Whether one of them should push a different notification is still a question for the reservation owner.
* `pciem.rs`: the `_unused` function that kept imports alive deleted; `smbus.rs`: the dead `min(255)` on a `u8` removed.

## Mechanical (`cargo clippy --fix` per configuration, checked by building all five configurations and running the suite)
Needless borrows, casts to the same type, precedence parentheses, manual range / clamp / memcpy / fill, collapsible `if`, `field_reassign_with_default`: about 30 library files and 59 test files (the unused test imports left by the `tests/common` consolidation among them).  **Caution**: `--fix` must not be run in `--no-default-features` alone: it removed `pub use console::*` there, which the other configurations need (restored; now `#[allow(unused_imports)]` with a reason).

## By hand
* type aliases for the complex types (`FreshLocking`, `CmdEffectList`, `MiLast`, `VfTask`, and three in `identify_heap_tests`);
* `checked_div` / `checked_rem` in the eBPF interpreter, the shell latency average and the FTL erase spread (same results);
* `is_empty` added to `compute::Mem` and `NsTable`;
* `into_persist(&self)` renamed `persist` for Opal, NSWP and PEL (they borrow; the by-value ones keep `into_persist`);
* `#[allow(clippy::too_many_arguments)]` with the reason "the arguments are the fields of the wire format / command" on ten host and wire-format functions (a parameter struct would only move the list);
* dead code: `wipe_page` and `nvme_err_export` deleted (no caller in any configuration); the rest carry `#[allow(dead_code)]` with a reason: used only in some feature sets (shell, `pcie`, `fdp`, `cmb`), or **hooks that nothing calls yet** in the miscellaneous feature modules (`eg_event_pending`, `clear_eg_event`, `ndas`, `lsi_interval_ns`, `lsi_alert_due`, `eg_critical_warning`, `sanitize_no_dealloc`): the endurance-group event, LSI alert and no-deallocate sanitize features are still half wired, which is a feature decision, not a lint;
* `needless_range_loop`: rewritten with iterators in `fdp.rs`, `pel.rs`, `nor.rs`, `rot.rs` and two tests; one loop in `fw.rs` keeps an `allow` (the index also gives the LBA and the buffer offset);
* tests: constant assertions go through `black_box`; in the heap-survey macro the warm-up line (`let _ = $e;`, a future created and dropped, so it **never ran**) was deleted rather than "fixed", because really running it would turn the "inserting" KV row into an overwrite;
* `match_like_matches_macro` allowed in `optional.rs` (with a feature off, `cfg!` is the literal `false`).

## Not covered
Clippy's default lints only (no `pedantic` / `nursery`); no `cargo fmt`.
