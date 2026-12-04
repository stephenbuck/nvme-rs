# NAND controller layer

`src/hw/nandctl.rs` (`NandCtl<C: NandChip>`) sits between the FTL (`NandDriver`) and NAND chips driven at command level.  `src/hw/onfi.rs` holds the chip interface (`NandChip`), the vendor characterisation (`Profile`) and a simulated die (`SimChip`).  The ECC is a pluggable backend (`src/hw/ecc.rs`): `src/hw/bch.rs` by default, `src/hw/ldpc.rs` with the feature `ecc-ldpc`.

**Tested only against the simulated die.**  The die is the author's model: ONFI command codes and the parameter-page layout are written from memory of the specification and not checked against it; the two vendors ("SimFlash-A", "SimFlash-B") and everything vendor-specific (read-retry feature address and tables, suspend / resume codes, timings, error model) are **invented**.  No real flash, no real controller silicon, no datasheet.  A real part needs its own profile, from its datasheet and often the vendor's NDA documents.

## What is there

| Piece | State |
|---|---|
| Channel driver | Real command sequences (read `00h`-`30h`, program `80h`-`10h`, erase `60h`-`D0h`, status `70h`, read ID `90h`, parameter page `ECh`, set features `EFh`), with cycle and data-transfer times booked on a per-channel bus schedule shared by the dies of the channel.  `Profile::toggle` changes the cycle time only: in this model Toggle and ONFI use the same command set. |
| ECC | A backend of `ecc.rs` (trait `PageEcc`, enum `EccBackend`; the build picks it, see below).  **BCH** (default): binary BCH over GF(2^13), `t` = 8 (from the parameter page, at most 9), eight 512-byte codewords per page; the 32-byte out-of-band record is part of the first codeword.  Real encode and decode (Berlekamp-Massey, Chien search), tested with injected errors (`bch_tests`).  **LDPC** (`ecc-ldpc`): the `labrador-ldpc` crate's CCSDS TM5120 code per 512 bytes and a shortened TM1280 word for the record, hard-decision min-sum (`ldpc_tests`). |
| Read retry | The die returns raw bits with errors that grow with wear and with the distance between the read level in use and the block's best level.  When a page does not decode, the controller steps through the vendor's table (set through the vendor's feature address) and remembers the level that worked per block until the block is erased. |
| Program / erase suspend | A read that arrives while an erase is running (at least `suspend_min_ns` left) suspends it, reads and resumes.  Programs are not suspended (the completion time already returned for a program would be wrong). |
| Multi-plane | `program_multi`, `erase_multi`, `read_multi`: two planes, one array time. |
| Cache operations | `program_stream` (cache program, `15h`) and `read_stream` (cache read, `31h`/`3Fh`): the next page's transfer overlaps the array time of the previous one. |
| Characterisation | The profile is found by the read ID bytes; the parameter page is read, its CRC and the geometry of `config.rs` are checked, and the chip's required ECC strength must not exceed the engine's. |
| Bad blocks | Factory markers are read at attach (a timed read per block).  Blocks that go bad later are marked in RAM only; put `BbtNand` (`bbt.rs`) over the controller to persist them. |
| Power cuts | The die tears a program in progress, tears an erase in progress (the block is garbage until erased) and reverts a cache-program page that had not started.  The controller rebuilds its map of spare records from the die's stored pages, so `oob()` reports torn pages. |

The FTL runs on it (`Ftl::new(ctl)`, or `Ssd::with_media(AnyMedia::other(Ftl::new(ctl)), ...)`): `tests/nandctl_tests.rs` writes, garbage collects, reads with injected bit errors, cuts power, remounts, and runs the whole firmware on it.

## ECC backends

| | BCH (default) | LDPC (`ecc-ldpc`) |
|---|---|---|
| Code | BCH over GF(2^13), `t` from the parameter page (8) | CCSDS AR4JA, rate 4/5: TM5120 per 512 bytes, TM1280 shortened for the record (`labrador-ldpc` 1.2) |
| Parity per page | 8 x 13 = 104 bytes | 8 x 128 + 32 = 1056 bytes |
| Spare area of the die (`onfi::SPARE_SIZE`) | 160 bytes | 1152 bytes |
| Random bit errors corrected per 512 bytes | 8 (`t`) | every word up to 64, 199 of 200 at 80, none at 96 or more (measured: `cargo test --release --features sim,ecc-ldpc --test ldpc_tests -- --ignored measure`) |
| Record | inside codeword 0 | its own word: 24 errors in 32 bytes |
| Decoder | syndromes, Berlekamp-Massey, Chien search | re-encode check, then min-sum on hard bits (±1 LLRs, padding a certain zero), at most 50 iterations |
| Memory | tables of GF(2^13), about 32 KiB | work areas, about 54 KiB, allocated once at attach |

A clean codeword costs one re-encode in either backend.  `EccBackend::for_chip(t)` is the build's choice; LDPC accepts any profile (it corrects far more than `t` = 8), BCH refuses a chip that wants more than `t` = 9.  Adding a backend (a hardware engine, a soft-decision decoder): implement `PageEcc`, add a variant to `EccBackend` behind its feature.

**The LDPC is hard-decision only.**  Its real gain on flash comes from soft information (sensing a page at several levels and telling the decoder which bits are weak); the simulated die flips bits at random on every sense, so a second sense says nothing about the first, and the controller has no soft reads.  The rate is also lower than a flash LDPC's (4/5 against about 0.9; the crate has only the CCSDS codes), hence the large spare area.  The controller's tests run with both backends; under LDPC they inject twenty times the raw errors (`ERR` in `tests/nandctl_tests.rs`) so that the same reads need a retry or fail.

## Not done

* **Soft-decision LDPC** (soft reads at several levels, a die model whose cells keep their weakness between senses) and a hardware engine's speed.
* **The FTL does not use multi-plane or cache operations** (it gets plane parallelism another way: independent planes in the behavioural model, `docs/PLANES.md`): `NandDriver` is one page at a time, so the throughput gain exists only when calling `NandCtl`'s methods directly.  Using them means the FTL has to pair pages of two planes (and issue runs of pages), which changes its allocation.
* **No real hardware driver.**  `NandChip` is the seam: a driver over a controller peripheral or GPIO (cycle-level) implements it.  Nothing in this repository does.
* **The map of spare areas is rebuilt from the die's stored bits for free** (the simulator exposes them).  A real mount reads them, which costs time; that time is not charged here, and a chip that cannot show its pages (`NandChip::peek` returns false) is refused at attach.
* Erase counts are the die's (a simulator hook); real flash does not report them, so the FTL's own checkpoint is the record.
* Read-disturb, retention, program disturb, paired-page effects, die-level suspend rules (reading the block that is being erased), `READ STATUS ENHANCED`, per-plane fail bits (a multi-plane failure is reported for the pair), ONFI timing modes and NV-DDR training, on-die ECC, scrambling / randomisation, copyback, reset in the middle of an operation beyond what the die model does, 16-bit buses and multi-LUN dies.
* Suspend of a program or an erase changes when the operation really ends after its completion time was returned to the FTL; the controller keeps the true times for its own scheduling, the FTL's view is slightly optimistic for erases.

## Tests

`tests/ecc_tests.rs` (3, 5 with `ecc-ldpc`): a page image round-trips through each backend with errors corrected and over-limit pages refused, and the build's backend fits the spare area.  `tests/ldpc_tests.rs` (4 and a measurement, `ecc-ldpc`): clean words, 64 errors per sector, 24 in the record, far too many refused.  `tests/bch_tests.rs` (4): clean words, `t` errors anywhere in data or parity corrected for t = 1, 4, 8, 9, over-limit patterns detected.  `tests/nandctl_tests.rs` (21): attach and ID, unknown part refused, parameter page, round trips with records over every die, erased pages, ECC correction and failure, read retry and its memory, a worn block, a table the chip does not know, program and erase failures, multi-plane program / erase / read, cache program and read, suspend on and off, power cuts in a program and in an erase, the Toggle vendor, an FTL with errors and a power cut, the firmware on top.
