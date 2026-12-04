# More NVM command set I/O commands

`src/cmdset/nvm/nvmcmd.rs`. The NVM command set had Read, Write, Flush and Dataset Management (deallocate). This adds the other
optional commands that make sense for one controller. Tested against the simulated host only (`tests/nvmcmd_tests.rs`).
**Opcodes, bit positions and the Copy descriptor layout are from memory of the specification and were not checked
against it.**

| Opcode | Command | ONCS bit | Behaviour |
|---|---|---|---|
| 04h | Write Uncorrectable | 1 | The blocks are deallocated and marked: Read, Compare, Verify and Copy sources fail with Unrecovered Read Error (counted in SMART media errors). A Write, Write Zeroes, Dataset Management deallocate, Copy destination, Format NVM, Sanitize, or deleting the namespace clears the mark. The marks survive `power_cycle`; they are **not** stored in NOR. |
| 05h | Compare | 0 | The host data is transferred in (as for a Write, at most `MAX_XFER_BLOCKS`) and compared with what a Read returns: write cache, flash, or zeros for unmapped blocks. A difference is Compare Failure (SCT 2, SC 85h). An unreadable block is a media error, not a mismatch. |
| 08h | Write Zeroes | 3 | No data transfer, any length up to the namespace. CDW12 bit 25 (DEAC) set: deallocate (they read as zeros); clear: zero blocks are programmed through the write cache and stay allocated. |
| 0Ch | Verify | 7 | Reads the media (NAND time and error correction) without transferring anything; fails with Unrecovered Read Error. Any length. |
| 19h | Copy (Simple Copy) | 8 | NVMe 2.0+ only (Invalid Opcode before). CDW12 7:0 = ranges - 1, 11:8 = descriptor format: 0, or from 2.1 format 2 (**cross-namespace copy**). Descriptors (32 bytes) are fetched from the data pointer: SLBA at bytes 8-15, NLB (0-based) at 16-17; format 2 adds the source namespace (SNSID) at bytes 0-3 (offsets from memory, unverified; its Source Options and tags are ignored). A format 2 source must be an attached NVM namespace (else Invalid Namespace or Format) with the destination's LBA format (else Incompatible Namespace or Format, 1h/85h), its range must fit that namespace, be read-unlocked by Opal (else Access Denied) and readable by this host under the source's reservation (else Reservation Conflict); every range is checked before anything is read. Identify Controller OCFS (bytes 534-535) reports formats 0 and 2 (format 0 only on 2.0). The destination is the SLBA of the command. All sources are read first, so source and destination may overlap; if any source is unreadable nothing is written. Counted as a host write command. At most `COPY_MAX_RANGES` (128) ranges and `COPY_MAX_BLOCKS` (64) blocks. |

All of them address a namespace (default NSID 1, or any attached NVM namespace, see `docs/NAMESPACES.md`), are bounds checked
against it (Invalid Field, as Read / Write), fail on a detached namespace and on the fixed ones (Invalid Namespace or Format),
are refused while a sanitize is running, and are listed in the Commands Supported and Effects log (04h/08h/19h with
logical-block content change).

## Not implemented

- **Reservations** (Register 0Dh, Report 0Eh, Acquire 11h, Release 15h; ONCS bit 5): they arbitrate between hosts or controllers
  and this drive has one controller.
- The Copy limits in Identify Namespace (MSRC, MSSRL, MCL): the field offsets were not certain, so the limits above are
  enforced but not advertised. A real host would read them from Identify.
- End-to-end protection information (PRINFO, reference / application tags), Limited Retry and stream or
  access-frequency hints: accepted and ignored. Fused Compare and Write. Write Zeroes size limit (WZSL), Verify size limit.
- Zoned, KV, Compute and SLM namespaces do not take these commands (ZNS has its own Zone Append / Management).
- Dataset Management still only deallocates; the other attributes (Integral Read / Write, per-range context attributes) are ignored.
- Identify still reports DMRL / DMRSL / DMSL as 0 (no limit stated); the real limits are 256 ranges per command and 2^32 blocks per range.
- Copy destination errors do not report which range failed in DW0.

## Dataset Management (09h, Trim)

`Op::Dsm`, `do_dsm` in `src/cmdset/nvm/nvmcmd.rs`.  One command carries up to 256 ranges (CDW10 NR, 0's based) of 16 bytes each, laid out as
`DsmRange` (`#[repr(C)]`, size and offsets asserted at compile time).  The firmware DMAs the list into the worker's buffer page, **checks
every range first** and only then applies them, so a range that runs past the namespace fails the whole command with `InvalidField` and
nothing is deallocated.  CDW11 bit 2 (AD) selects deallocate; with AD clear the command is validated and does nothing.  A range of length 0 is skipped.
Deallocated blocks read as zeros (DLFEAT) and clear a Write Uncorrectable mark.  Migration tracking logs each range; the statistics count one trim command.

* In-process: `Ssd::dataset_mgmt(nsid, &[(slba, nlb)], deallocate, range_addr)`.  `Ssd::trim` / `trim_ns` (`Op::Trim`, one range) remain.
* Fabrics / PCIe-emulation path (`fabric_io`, opcode 09h): submitted as one `Op::Dsm`.  The zoned namespace still goes through one `Op::Trim` per range
  (the zoned command set handles it), so there a bad late range can leave earlier ranges applied.
* Same gating as before: feature `dsm`, ONCS bit 2, Opal range locks deny it, NSWP blocks it, rate limiting and reservations treat it as a write.

Tested (`tests/dsm_tests.rs`): several ranges in one command and the trim counter, an invalid range deallocating nothing, AD clear and zero-length
ranges, bad namespace / zero or 257 ranges / exactly 256.  **Not tested:** the fabrics and PCIe paths for opcode 09h (no test drives them), the
Opal / NSWP / rate-limit / reservation interplay for `Op::Dsm`, and a counting-allocator run of `dataset_mgmt` (the host helper allocates; the firmware side does not).

## `#[repr(C)]` on command and register structs

`Sqe`, `Cqe`, `AdminCmd`, `AdminCqe`, `NvmeStatus`, `RegState`, `IdCtrl`, `IdNs`, `LbafList`, `SmartInfo`, `ErrorLogEntry`, `SanitizeLog`,
`ZoneDesc` and `DsmRange` carry `#[repr(C)]` so the compiler cannot reorder their fields.  Only `DsmRange` is a byte-exact wire layout (with
compile-time size / offset asserts).  The others are decoded, host-side forms (Rust enums, `bool`, `Cell`, `Vec`); their wire bytes are still produced
and parsed field by field with explicit offsets, so `repr(C)` there fixes order but does **not** make them `transmute`-able to the NVMe formats.
No `#[repr(C, packed)]` is used: nothing is read through a pointer cast, and packed fields cannot be borrowed.

**Cost found on the way:** with `repr(C)` the declaration order is the layout, so `Sqe` and `Cqe` were first declared in wire-field order and picked up padding.  That alone made `migrate_tests::a_state_with_a_different_namespace_layout_does_not_fit`
overflow its 2 MiB test-thread stack (deterministically; fine again with an 8 MiB stack).  They are now declared largest field first (no padding, `Sqe` 112 bytes).  This test sits close to the stack limit for reasons never identified
(see `docs/HEAP.md` / the stack-footprint note), so any growth of `Sqe`, `Cqe` or `Ssd` can trip it again.


## Force Unit Access

CDW12 bit 30 (position from memory of the NVM command set) is honoured on **Write, Write Zeroes, Copy and Read** of the NVM namespace.  A write with FUA completes when its NAND programs have ended and the FTL journal is flushed (`flush_meta`), the time a Flush right behind it would take but only for this command's own programs (Copy waits for the write buffer to drain); with power-fail protection (`set_plp(true)`) the cache is already safe and FUA adds nothing.  A read with FUA does not take the data from the write cache: it reads the array (tR).  `Ssd::fua_waits()` counts the writes that waited.  Not done: FUA on Compare / Verify (no data is written), on the zoned, KV and SLM namespaces, and a disabled volatile write cache still completes after the program only, without the journal flush (write-through is not made FUA).  Tests: `tests/fua_tests.rs`.
