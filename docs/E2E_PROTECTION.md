# End-to-end data protection: investigation (nothing implemented)

Investigation only: no code changed, nothing compiled.  Spec details (field positions, Copy PRINFO layout, 64-bit guard polynomial, Identify
fields) are **from memory** of the NVM Command Set and Base specifications and are unverified; `docs/PI.md` already carries the same warning.

"End to end" has three legs, and this crate covers one of them.  The sections follow the legs:

1. **Host to controller** (T10 DIF / DIX style Protection Information on the command interface): *implemented, with gaps*.
2. **Inside the controller** (DMA, DRAM / SRAM buffers, firmware copies, mapping tables): *only the first check exists*.
3. **Controller to media and back** (ECC, page metadata, GC / refresh copies, misdirected reads): *the PI does not travel with the data*, so this leg is not protected.

## 1. What exists (verified by reading `cmdset/pi.rs`, `controller/fw.rs`, `docs/PI.md`)

* LBA formats 0 / 1 / 2 (4096 + 0 / 8 / 64), types 1-3, PIL first or last, separate metadata buffer (MPTR), PRACT / PRCHK / initial reference tag / application tag + mask, CRC-16 T10-DIF.
* Errors 82h / 83h / 84h; app tag FFFFh (Type 3: with ref FFFFFFFFh) disables checks; unwritten blocks read back all-ones metadata.
* Write: the data is DMAed into controller DRAM first, **then** `pi_write_prepare` checks it there and nothing is stored on failure, so a corruption between host and DRAM would be caught; nothing is stored.
* Read: stored PI checked per PRCHK; Verify checks stored data; Write Zeroes generates PI.
* 39 tests in `tests/pi_tests.rs`.

## 2. What is missing, grouped by leg

### Leg 1: the command interface

| Gap | Notes | Size |
|---|---|---|
| **Copy with PI** | today Invalid Field on a namespace with metadata.  The Copy command has separate read and write PRINFO (PRINFOR / PRINFOW, in CDW12; positions from memory), per-range initial reference tag, and the controller checks the *source* PI and generates / checks the *destination* PI (the reference tag changes because the LBA changes: the source tag must be re-stamped) | medium; the biggest functional gap |
| **Compare with metadata** | Compare ignores metadata today.  With PRCHK it should check the stored PI; the metadata comparison itself is host-specified | small |
| **Zone Append with PI** | the reference tag of an appended block depends on where it lands, so PI cannot be fully host-generated; the spec's rules (ILBRT relative to ZSLBA, from memory) need a decision | small once decided |
| **Extended LBAs** (MSET = 1) | metadata interleaved with data in one buffer: PRP / SGL walkers would have to handle (4096 + ms) strided blocks; PRP / `host_pi` helpers too | medium |
| **SGL metadata pointer** (MPTR as SGL, `PSDT` bit patterns) | the separate-buffer path uses a flat MPTR | medium |
| **64-bit guard / "extended PI" formats and storage tag** | 16-byte PI with CRC-64 (NVMe CRC-64, polynomial from memory `AD93D23594C93659`, reflected, init / xor all-ones), 48-bit reference tag, storage tag; Identify-NVM-specific fields (ELBAF, PIC, STS) and `DPC` bits, Format PIF field | medium; CRC-64 table plus new tuple layouts |
| **Namespace Management create with a format** | creates always start at format 0 (`PI.md`); the create data has FLBAS / DPS | small |
| **Identify details**: `PIC`, `ELBAF`, `PIFA`, `DPC` per-format; `ILBRT` / `LBSTM` | partly from newer specs; needs the libnvme dump to pin down | small |
| **PRCHK + PRACT corner cases**: PRACT with ms > 8 on Read (data returned, metadata stripped?), PRACT on Verify / Compare, PRACT combined with a metadata-less write on a PI namespace, the exact mapping of CDW15 mask / tag when PRCHK app = 0 | table-driven tests against the spec text | small, but depends on reading the spec |
| **Reporting**: PI failures should produce an error log entry (status, LBA, namespace), bump the error counters, and, for read-side failures from stored data, Media and Data Integrity Errors in SMART | grep found no E2E-specific logging in `pi.rs` / `fw.rs`; the generic error log path may already handle any failing status, to confirm | small |

### Leg 2: inside the controller

The model has a DMA engine and a controller-DRAM buffer area (`mem.dev`), and the write check happens on the DRAM copy, which is what a real controller does.  Missing:

* **No data-path corruption faults.**  `inject` can break NAND pages (`read-error`, `program-fail`) and ZNS zones, but nothing can flip a bit *in the DRAM buffer*, in a *DMA transfer*, or in the *write buffer* (`wbuf`) between the PI check and the program.  Without those, no test can show that the protection catches an internal fault.  Proposed: `inject dma-corrupt <n>` (next n transfers get one bit flipped), `inject buf-corrupt <slot>`.
* **No re-check before program.**  Drives that claim end-to-end protection re-verify the guard when the data leaves the buffer for the NAND (so DRAM faults between check and program are caught).  Here the data is checked once, at DMA completion.  Add: when PI is on, verify the guard of the buffered block again immediately before `ftl.write`.  A mismatch is an internal error (Data Transfer Error or Internal Error), not an E2E status.
* **Read-side**: after NAND read and ECC, the page goes DRAM → host over DMA; guard verification between ECC output and DMA catches a failure inside the controller.  Same pattern: verify before the host DMA when PI is on, regardless of PRCHK (PRCHK only governs whether the *host asked for the check to be reported*; an internal check failing must never return silently bad data).
* **Mapping integrity**: L2P entries have no checksum.  With HMB, part of the L2P lives in host memory (`features/hmb.rs`) and a corrupt entry there returns *another LBA's page*.  A real drive protects entries with CRC or stores the LBA in the page metadata and checks it on read.  See Leg 3 (the OOB `lba` field already exists).
* **Counters**: per-stage internal error counters (buffer, DMA, map) in a vendor log page and `stats` / `dma` shell lines.

### Leg 3: media: the largest conceptual gap

* **PI does not live with the data.**  Metadata is kept in `mdst.md`, a `BTreeMap<global LBA, bytes>`: *by LBA, in RAM, in the subsystem*, not in NAND, not in the page OOB, not in NOR (`PI.md` gap list).  Consequences:
  * GC, wear levelling and refresh move data without touching PI, so they cannot check or break it; real drives verify (or at least carry) the guard on every internal copy and can find silent corruption during GC.
  * A **misdirected read** (L2P points at the wrong page) is not detectable: the PI is looked up by the *requested* LBA, so it always matches what the host wrote, whatever the media returned.  This is exactly the failure the reference tag exists to catch, and the model cannot exhibit it.
  * Power loss: data in the volatile write cache can be lost while metadata, stored immediately at buffering time, survives (and the reverse); the two never disagree in a way that tests could observe.
  * Metadata survives `power_cycle` only because the model carries the map across; it does not go through NOR and the NOR journal does not contain it.
* **Media errors are counts, not corruption.**  The NAND model (`hw/nand.rs`) decides correctable or not from a bit-error *count*; an uncorrectable read returns a zeroed buffer and `NandStatus::Uncorrectable`.  Data in a correctable read is always the original.  There is therefore **no silent data corruption** (ECC miscorrection, a stuck or flipped bit above the ECC's detection power, a torn program) and no path where the guard tag is what stops it.  A zeroed buffer on an uncorrectable read also hides the failure from the guard check; the right path is "uncorrectable → error status, no data" (it is, but only for non-PI users to see through the status).

### Design options for Leg 3 (the core decision)

| Option | What changes | Pros | Cons |
|---|---|---|---|
| **A. Leave PI by LBA** (today) | nothing | no risk | misdirected read, GC verification and torn-write consistency cannot be exhibited |
| **B. PI in the page OOB** | extend `Oob` (`lba`, `seq`, `programmed`) with the 8-byte PI (and optionally the full metadata) or an index into a metadata array parallel to NAND pages; `ftl.write` takes the PI with the page; GC / WL / refresh copy it with the page; the read returns it with the data and the controller checks `lba` (from OOB) against the requested LBA *before* the guard | misdirected reads detectable (OOB LBA mismatch, and reference tag), GC can verify, power loss ties data and PI together (they are programmed in one operation), metadata flows through the NAND timing model | the FTL / NAND API changes (`write(lba, data, issue)` → also PI); PPN-indexed storage of up to 64 B / page doubles or more the per-page OOB footprint; `format_namespace` must clear it; the metadata of Dataset Management / Write Uncorrectable marks needs a home |
| **C. B plus a separate metadata area** (non-PI metadata up to 64 B) | metadata of any format stored with the page | complete | largest change; memory per page grows (`TOTAL_PAGES` x 64 B) |

Recommendation: **B for PI, keep non-PI metadata where it is** unless a test needs it, plus the data-path fault injections of Leg 2.  Then the scenarios that make this feature worth having become testable:

1. host guard error on write → nothing stored, E2E 82h (exists);
2. corrupt buffer between check and program → internal error, no bad data on media (needs the re-check);
3. **silent corruption on media** (`inject silent-corrupt <ppn>`: data changed, ECC "fine") → a PRCHK read returns 82h, SMART media error counted; a read without PRCHK is the case where the *controller's own* check should still fail;
4. **misdirected read** (`inject misdirect <lba> <ppn>`: L2P entry points elsewhere) → OOB LBA mismatch → error;
5. **GC over a silently corrupted page**: GC verifies, reports, and does not propagate the corruption (or propagates the error mark);
6. power loss between buffering and program: data and PI are both lost or both present.

## 3. Interactions

* **Encryption** (`docs/ENCRYPTION.md`): PI is computed over **plaintext at the host boundary**, kept in the clear (as that document recommends); the guard check therefore also detects a wrong-key decrypt, which makes "read after crypto erase returns garbage" produce E2E Guard errors with PRCHK: a good test of both features.
* **FDP / Streams / ZNS / KV**: all use the same page program path, so option B changes one function.  ZNS and KV are pinned to format 0 today; ZNS with PI (Zone Append + PI) is the one place with non-trivial semantics.
* **Multi-controller / SR-IOV**: `mdst` is already subsystem-wide (`subsystem.rs:50`), so all controllers see the same metadata, good.  With B it moves into the FTL, which is also shared.
* **HMB**: with B plus an OOB LBA check, a bad HMB L2P entry becomes detectable.
* **Computational storage (SLM / eBPF)**: programs read media directly through the FTL; the controller's own checks (Leg 2/3) should apply to those reads too; PRCHK is a host concept and does not apply.
* **Self-test / background scan**: a background media scan that reads pages and verifies PI / OOB LBA turns silent corruption into an error log entry and a `Media and Data Integrity` count before the host reads it; the self-test code could drive it.

## 4. Existing issues found while reading

* **Format NVM and Sanitize clear the metadata of every namespace**, not only the formatted one (`admin.rs`: `self.fw.mdst.md.borrow_mut().clear()` before the target namespaces are selected), and `ftl.format_namespace(...)` appears to operate on the whole FTL.  Formatting NSID 1 then erases the data and metadata of the other namespaces too.  Not confirmed by a test; if true it is wrong for a multi-namespace drive and independent of this investigation.  Worth a test first.
* `PI.md` and `pi.rs` say metadata is "not in NAND or NOR": correct, and it is the root of the Leg 3 gap.

## 5. Order of work if you want it built

1. **Fix / test the Format-clears-all question** (small).
2. **Reporting** (error log + SMART counters for PI failures) and the missing command coverage: **Copy with PI**, **Compare** (medium).
3. **Leg 2 fault injection and re-checks** (`inject dma-corrupt`, re-verify before program and before host DMA).
4. **Leg 3 option B**: PI in the OOB, GC copy / verify, OOB LBA check, `inject silent-corrupt` / `misdirect`, power-loss consistency tests.
5. Then formats: **64-bit guard / storage tag**, extended LBAs, SGL metadata.

Tests would stay "hand-written host model against hand-written firmware": the PI layout, CRC-16 / CRC-64 and reference-tag rules are from memory, so a second source (libnvme headers for constants; `crc` computed with an independent Python implementation for the CRC test vectors, e.g. `crcmod` if installed, otherwise a table-less bitwise reference) should check the CRC values at least.

## 6. Decisions needed

1. Leg 3: option A (leave) or **B (PI with the page)**?  B is where the real end-to-end value is and is the larger change.
2. Is Copy-with-PI the next functional priority, or the 64-bit guard / storage-tag formats?
3. Should the controller verify PI internally even when the host sets no PRCHK (my recommendation), and what status does an internal failure return?
4. Should the silent-corruption fault (data wrong, ECC says fine) be a normal `inject` command, i.e. is it acceptable that the emulator can now return wrong data deliberately?
5. Fix the Format scope issue first, or leave it?
