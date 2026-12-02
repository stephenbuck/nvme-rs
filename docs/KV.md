# Key Value command set (CSI 01h)

Implemented from **NVM Express Key Value Command Set Specification 1.0e**
(<https://nvmexpress.org/wp-content/uploads/NVM-Express-Key-Value-Command-Set-Specification-1.0e-2024.07.01-Ratified.pdf>).
Code: `src/cmdset/kv/real.rs` (commands, index), `src/cmdset/kv/log.rs` (the log on flash); tests: `tests/kv_tests.rs` (15) and `tests/kv_persist_tests.rs` (6).  Present from NVMe 2.0 on;
with `NvmeVersion::V1_4` NSID 4 does not exist and KV opcodes are Invalid Opcode.

## What exists
NSID 4, CSI 01h; Identify Namespace (CNS 05h/CSI 01h) with one KV format
(max key 16 B, max value `KV_MAX_VALUE` = 64 KiB, max `KV_MAX_KEYS` = 1024 keys), NSZE = `KV_CAPACITY`
(1 MiB of keys + values), NUSE = bytes in use, NOVG = 4 KiB, NGUID `SSDEMU-NS4`.

| Command | Opcode | Behaviour |
|---|---|---|
| Store | 01h | VS = CDW10, SO = CDW11[15:8] (bit 8 only-if-exists -> 87h, bit 9 only-if-new -> 89h, bit 10 no-compress: accepted, nothing is compressed); atomic |
| Retrieve | 02h | HBS = CDW10; transfers min(HBS, size) from the start of the value; **DW0 = full value size**; missing key 87h |
| List | 06h | HBS = CDW10; CDW11 KL/key = start; returns NRK (u32) then (KL u16, key, pad to 4 B) per complete key that fits |
| Delete | 10h | atomic; missing key: success, or 87h when Key Value Configuration EDNEK = 1 |
| Exist | 14h | success / 87h, no data |

Key = CDW2 (bytes 0-3), CDW3 (4-7), CDW14 (8-11), CDW15 (12-15), little endian; KL = CDW11[7:0].
Keys of different length are different keys.  Feature **20h** (Key Value Configuration, NSID 4): bit 0 EDNEK,
persistent across power cycles.  Status codes (SCT 0): 81h Capacity Exceeded, 85h Invalid Value Size,
86h Invalid Key Size, 87h Key Does Not Exist, 89h Key Exists, 0Bh invalid namespace, 02h invalid field
(KL > 16, reserved bits).  Commands Supported and Effects for CSI 01h lists the five opcodes.

## Persistence
The store is **on the flash**, as a record log in hidden FTL pages (`FTL_LBAS = LOGICAL_BLOCKS + KV_LOG_PAGES`; the extra LBAs are
not reachable by any host command).  The index and values are also held in RAM (`KvStore`, allocated once) and answer Retrieve,
List and Exist without touching the flash; the RAM copy is rebuilt from the log at power-up (`kv_mount`, run by a firmware task
when the controller starts, and again, as a no-op, by any KV command).  Nothing is handed from one `Ssd` to the next any more.

* **Write-through.** Store, Delete and Set Features 20h append a record (`tag, klen, vlen, key, value`) and complete when the
  pages holding it are programmed.  The pages of one command are issued together (they land on different dies); a cut can
  leave a later page of a record without an earlier one, and the mount then stops at the gap: the command had not completed.
  There is no volatile KV cache, so there is nothing to flush on power loss.
* **Pages.** `KV_LOG_PAGES` ring slots, each `KV_LOG_HDR` (40) bytes of header (magic, CRC-32C, sequence, `start`, `snap_from`,
  used) and `KV_LOG_PAYLOAD` bytes of records, which may straddle pages.  The page being filled is rewritten in place (a new
  physical page in the FTL, atomically).
* **Compaction.** When the ring is nearly full the live store is written again as a snapshot starting on a fresh page `K`.
  Its pages carry `snap_from = K` and the old `start`; the page that completes it carries `start = K` and commits it with one
  page write.  A mount that finds the newest page marked `snap_from` ignores the unfinished snapshot.  The old pages are then
  trimmed.  The ring holds twice a full store plus the pages of one record, so a snapshot always fits next to the old log.
* **Mount.** Find the newest valid page, take `start` from it, replay `start..`, stop at the first page that is missing or out
  of sequence or the first incomplete or malformed record; appending resumes there, and valid pages beyond it are trimmed so a
  later mount cannot take them for newer ones.  `Ssd::kv_mount_stats()` reports what happened (and the shell's `kv` command).
* **Format NVM of NSID 4, FFFFFFFFh, and Sanitize** empty the store and write an empty snapshot (and for FFFFFFFFh and Sanitize
  that happens *before* the flash erase, which then removes the old pages).  Format of NSID 1, even with a secure-erase setting,
  leaves the keys and the blocks that hold their log alone (`Ftl::format_namespace` skips the hidden LBAs).  Format of NSID 4
  alone only trims the old pages: their contents stay in the blocks until garbage collection erases them.
* **Errors.** A program failure while appending marks the store failed: later writes get 88h Unrecovered Error until the next
  power cycle (or a Format, which writes a fresh log); reads keep working from RAM.  Out of flash while appending is 81h.

Format NVM of NSID 4 deletes all keys (NVM data untouched); FFFFFFFFh formats both.  Sanitize deletes all keys and is refused for
KV commands while running.  The feature setting (EDNEK) is a record of the log and survives power cycles.

## Timing
One KV engine timeline: each command costs `KV_SETUP_NS` (5 us).  Store and Delete complete when their record is on the flash
(`T_PROG_NS` plus the channel transfer, a little more for values over several pages); Retrieve pays `T_READ_NS` per wave plus
the transfer, and reads the value's log pages through the FTL (the index holds where each value is); List pays per key.  The log's pages go through the FTL, so KV traffic does
count towards garbage collection and wear.  `KV_CAPACITY`, `KV_MAX_KEYS` shrink for `size-psram` (256 KiB / 256 keys) and
`size-tiny` (16 KiB / 64 keys); the log takes 2 * (a full store) + a few pages of the flash, at most a quarter of it (compile-time check).

## Assumptions (spec silent or unclear)
1. List returns the keys **after** the given key (exclusive), ascending byte order; KL = 0 starts at the beginning.
2. KL = 0 is Invalid Key Size for Store / Retrieve, Invalid Field for Delete / Exist; KL > 16 is Invalid Field.
3. Both store-option bits 8 and 9 set is Invalid Field; reserved command bits set is Invalid Field.
4. The specification text does not give SCT for 85h-89h clearly; implemented as generic status (SCT 0).
5. Key bytes beyond KL are ignored.  Format 0 only; compression not supported.

## Not implemented
Reservation Conflict (83h), Namespace Not Ready (82h), Format In Progress as a visible status (Format holds
off I/O instead), Namespace Management for CSI 01h,
multiple KV formats, SGL/PRP lists, fused operations, ANA / endurance groups.

## Limits of the persistence
* Tested only on the NAND simulator (`Ftl` over `Nand`, torn programs at the cut), not on real flash.
* Only the index is in RAM (`KV_MAX_KEYS` slots: key, value length, position of the value in the log); the values are read from the log
  pages, so RAM use does not grow with `KV_CAPACITY`.  A Retrieve holds the KV lock while it reads, so it waits for a running Store or
  compaction (and they for it).
* Values and keys are not scrambled or encrypted on the flash; TCG Opal does not cover the KV namespace.
* The log's pages are ordinary FTL pages: a read error in the middle of the log truncates the replay there (reported in the mount stats), and the keys after it are lost.
* Compaction writes the whole store while holding the KV lock, so a Store that triggers it takes as long as the snapshot; the cost is
  one snapshot per ~half ring of writes.
