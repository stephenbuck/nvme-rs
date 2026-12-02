# Get LBA Status

Source: `src/features/lbastatus.rs`.  Tests: `tests/lbastatus_dbbuf_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

Get LBA Status (admin 86h).

* `NSID`: an attached NVM namespace (not FFFFFFFFh).
* `CDW10/11`: starting LBA (namespace relative).  `CDW12`: MNDW, the maximum number of dwords to return (0's based).
`CDW13`: RL in bits 15:0 (range length in LBAs, 0 = to the end of the namespace), ATYPE in bits 31:24.
* **ATYPE 10h** is the only action implemented: report the status of every LBA in the range as runs.  Anything else is
Invalid Field.
* **Data** (this crate's reading of the layout, from memory): a 16-byte header (`u32` NLSD = descriptors that follow,
`u8` RECS = 1 when more runs exist than fitted, 0 otherwise), then 16-byte descriptors: `u64` DSLBA (namespace
relative), `u32` NLB (blocks in the run, 1-based), `u8` reserved, `u8` status (0 = mapped, 1 = deallocated /
never written), 2 reserved.  Adjacent LBAs of the same status are one run.  The data is limited by MNDW and by the
admin buffer (4 KiB, so at most 255 runs per command); a run is not split to fit.

Poisoned (Write Uncorrectable) LBAs count as mapped.

## Log page 0Eh: LBA Status Information

`LID 0Eh` lists the LBA ranges with an unrecoverable status (Write Uncorrectable) so a host can find them without reading everything.
Layout (the crate's reading, from memory, unverified): a 16-byte header (`u32` LSIGC, the list-change generation counter; `u32` NEL,
number of elements), then per namespace an element header (16 bytes: NSID, number of ranges, ...) and 16-byte range descriptors
(`u64` starting LBA, `u32` count, status).  `lba_status_log_into` writes it in place.

* The generation counter (`lba_status_gen`) is bumped when an LBA becomes poisoned (Write Uncorrectable) and when a poison is
  cleared (`poison_clear` / `unpoison`, e.g. a write over it).
* **Asynchronous event**: AEC bit 13 (`AEC_LBA_STATUS_NOTICE`), event type Notice, info 5.  It is raised once, when the list changes,
  and re-armed when the log page is read.  The log page is listed in the supported log pages and the effects list.
* **Not implemented**: Set Features 15h (LBA Status Information Attributes), the controller-initiated scan, the host-managed
  "Get LBA Status" interplay with the log (Get LBA Status above is independent).

Tests: `tests/lbastatus_dbbuf_tests.rs`.
