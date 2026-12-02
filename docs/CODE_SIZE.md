# Firmware code size: investigation (nothing changed in the crate for this)

Request: minimize firmware code size, including "move test-only functions (e.g. `build_cp_identify_namespace`) into the test modules".

## 1. Method and its limits (read first)

* A probe binary (`src/bin/fwsize.rs` in the scratchpad copy, not shipped) links the firmware entry points; built for **x86-64**, `opt-level = "z"`, LTO, `panic = "abort"`, `strip` off for the symbol listing.
* **The numbers are for a hosted x86-64 binary against my hand-written Embassy stand-ins.**  The absolute size (about 629 KB with no features) is mostly `std` and the allocator and says nothing about a Cortex-M image.  Thumb-2 code is
  typically 30-40 % denser than x86-64, and `no_std` drops std.  Only **differences between builds** are meaningful, and even those are approximate (inlining decisions shift between builds: several features show a small negative saving).
* The real Embassy crates, `defmt` and a real HAL were not available (package installs are off), so executor and logging overhead is not in these numbers.

## 2. Where the bytes are

`all features` (the default set): 731,415 B.  `none`: 628,799 B.  So the whole feature set costs **102,616 B (about 100 KB) on x86-64**.  Per-feature cost, measured by removing one feature from the default set:

| Feature removed | Bytes saved |
|---|---|
| rsv | +14,808 |
| virt | +12,752 |
| fdp | +12,704 |
| kv | +11,992 |
| rot | +9,976 |
| nswp | +8,192 |
| lockdown | +7,696 |
| pel | +7,352 |
| cs | +4,608 |
| hmb | +3,664 |
| sgl | +2,832 |
| hbs | +2,504 |
| lbastatus | +1,560 |
| tcg | +1,512 |
| cmb | +1,512 |
| selftest | +1,072 |
| idlists | +1,072 |
| pcie | +840 |
| fused | +696 |
| rdma | +624 |
| shell | +576 |
| tcp | +536 |
| dbbuf | +368 |
| zns | +256 |
| sanitize | +161 |
| logpages | +160 |
| mctp | +128 |
| errrec | +56 |
| smbus | +16 |
| nsmgmt | +16 |
| otp | +0 |
| copy | +0 |
| compare | +0 |
| format | -16 |
| write-zeroes | -40 |
| write-uncorrectable | -40 |
| dsm | -40 |
| verify | -56 |
| telemetry | -96 |
| firmware | -128 |
| ratelimit | -192 |
| keepalive | -256 |
| apst | -256 |
| timestamp | -264 |
| hctm | -264 |
| migration | -336 |
| directives | -352 |
| featmisc | -456 |
(Sorted by saving.  Features under about +300 B are lost in noise; negatives are inlining side effects, not real growth.)

Symbol view (largest items, `nm --size-sort`): two **async state machines dominate**, `admin_process` (~104 KB) and `process` (the I/O command path, ~50 KB).  They are huge because every admin or I/O opcode's
handler is inlined into one `match` inside one `async fn`, and each `.await` adds a state to the generated future (also a RAM cost: the future's size is the sum of live locals across suspension points).
Together they are more than the whole sum of per-feature deltas, which says the base dispatch, not the optional features, is where the size lives.

## 3. Levers, ranked by expected payoff

| Lever | Effect | Risk / cost |
|---|---|---|
| Feature gating of the top rows (rsv, virt, fdp, kv, rot, nswp, lockdown, pel) | up to ~80 KB x86 (about 50 KB Thumb) for a build that omits them | already feature-gated; the work is deciding the product profile (default set) |
| `#[inline(never)]` and splitting the two giant `match`es: move cold opcodes (Sanitize, Firmware, Namespace Management, Format, Directive, ...) into separate `async fn`s boxed behind a `dyn`-free enum dispatch | shrinks the hot future (RAM) more than code; may cost a few hundred bytes of glue | needs measurement; each split is a behaviour-neutral refactor with the existing 880+ tests as the net |
| `opt-level = "s"` vs `"z"` | measured nothing yet (probe uses `z`); `s` is usually 3-8 % larger and faster | one profile line |
| Panic sites: `unwrap`/index/`expect` carry location strings; `panic = "abort"` plus `-Zlocation-detail=none` (nightly) removes them | typically 3-8 % of text | nightly flag; test builds unaffected |
| Fewer `try_into().unwrap()` byte-accessor sites (done in `src/util.rs`, see UTIL.md) | tens to hundreds of bytes | none |
| `defmt` strings are in a separate section, not flash text: ignore | n/a | n/a |
| `Vec`/`BTreeMap` generic instantiations | several KB each if both are used for several element types | the heap-removal work (vendor, kv, zns, nvme) already cut some; `HEAP.md` has the remaining list |
| LTO is already on; `codegen-units = 1` | 1-3 % | slower builds |

## 4. Answering the specific question: moving test-only functions into test modules

* The host-only builders and parsers (`build_*`, `parse_*`, `*_cmd` returning `Vec`) were **already put behind `#[cfg(feature = "host")]`** in the heap-removal work, so a firmware build (no `host`) does not contain them.  Moving them
  into `#[cfg(test)]` modules would **not shrink the firmware further**, and would **break** the integration tests in `tests/`, which are separate crates linked against the library and cannot see `#[cfg(test)]` items.
* What remains **ungated** and test-only, so it still lands in firmware builds, are a few wrappers that need to be put under the `host` gate (not moved):
  `compute.rs` (`build_cp_identify_namespace`, `build_slm_identify_namespace`, `build_cs_identify_controller`, `build_program_list`, `build_program_types`, `build_mrs_list`), `ns.rs` (`build_ctrl_list`, `build_ns_create_data`),
  `pi.rs` (`host_pi`), `power.rs`, `fwupdate.rs` (`build_fw_slot_log_for`).  Each is a small function, so expect hundreds of bytes in total.  The linker already drops unreferenced functions with LTO, so the saving may be **zero** for those never called from firmware.
  To verify: `nm` the firmware probe for their names (the symbol dump `syms.txt` is the reference).
* So the answer: gate those remaining wrappers with `host` (cheap, safe); do not move anything into `#[cfg(test)]`.

## 5. Decisions needed

1. What is the product profile, i.e. which features are on in a shipping build?  The 100 KB (x86) feature set is large because everything is on by default.
2. Is a Cortex-M measurement possible (target toolchain and real Embassy crates), so that these deltas can be turned into real numbers?
3. Splitting `admin_process` and `process`: investigated, see `SPLIT_PROCESS.md` (no payoff found; the RAM item is `do_read`, 23 KB per worker).
4. Accept nightly-only flags for panic-location stripping?
