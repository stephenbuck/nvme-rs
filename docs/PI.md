# Metadata and end-to-end data protection (protection information)

Source: `src/cmdset/pi/mod.rs` (Copy and Compare: `src/cmdset/nvm/nvmcmd.rs`).  Tests: `tests/pi_tests.rs`.  The PI formats, their
command fields, the extended LBA formats and Copy's descriptors and PI rules were checked against the NVM Command Set Specification 1.1
(sections 3.3.2, 4.1.5.3, 5.3); the guards against its CRC test cases.  Still from memory: the status value of the storage tag error (88h,
a base specification code) and the CTRATT and OCFS positions in Identify Controller.

## What exists

* Six LBA formats per NVM namespace (Identify NLBAF = 5), all 4096 byte blocks:

  | format | metadata | PI format | PI tuple | guard | storage tag | reference tag |
  |---|---|---|---|---|---|---|
  | 0 | 0 | | | | | |
  | 1 | 8 | 16b guard | 8 B | CRC-16 T10-DIF | none | 32 bits |
  | 2 | 64 | 16b guard | 8 B | CRC-16 T10-DIF | none | 32 bits |
  | 3 | 16 | 64b guard | 16 B | CRC-64/NVME | none | 48 bits |
  | 4 | 16 | 32b guard | 16 B | CRC-32C | 16 bits | 64 bits |
  | 5 | 64 | 64b guard | 16 B | CRC-64/NVME | none | 48 bits |

  The 32b format needs a storage tag of 16 to 64 bits; this drive's is 16.  Identify reports MC = 3 (extended LBAs and a separate buffer),
  DPC = 0x1F (types 1-3, PI first or last), DPS and FLBAS for the current format.  The NVM command set Identify Namespace (CNS 05h)
  reports each format's PI format and storage tag size (ELBAF), LBSTM all ones and PIC = 05h (16b storage tag support, Copy STCR);
  Identify Controller sets CTRATT bit 15 (extended LBA formats) from NVMe 2.0.
* Format NVM selects the format (LBAF), PI type (PI, 0-3) and PI location (PIL).  Metadata size 8 or more is
  required for PI.  MSET chooses where the metadata travels (FLBAS bit 4 reports it).  Namespace Management Create takes the
  same choices from FLBAS (bit 4 = extended) and DPS.  Formatting erases the namespace and its metadata.
  KV and ZNS namespaces stay at format 0.
* MSET = 0: metadata travels in a separate host buffer (MPTR in CDW4/5) for Read and Write.
* MSET = 1, **extended LBAs**: each block's metadata follows its data in the data buffer (PRP or SGL), a stride of
  4096 + ms bytes; MPTR is ignored.  With PRACT and 8 byte metadata (only the PI) the controller makes or strips it and only
  data moves (stride 4096).  The metadata counts against MDTS: with 64 byte metadata at most 15 blocks per command, a
  larger transfer is Invalid Field.  Compare moves the strided buffer and compares the data.  In the controller the metadata
  is gathered in the worker's scratch page by its own DMA chain.
* PRINFO (CDW12 bits 29:26): PRACT, guard, application tag and reference tag checks; STC (bit 24) checks the storage tag.
  The storage and reference space of the command: CDW14 (bits 31:0), CDW3 (63:32; the 64b format uses its low 16 bits) and CDW2 15:0
  (79:64, the 32b format's storage tag); the reference tag is incremented per block in its width.  CDW15 = expected application tag and mask.
* PRACT on Write: the controller generates the guard, application tag, storage tag and reference tag.  PRACT on Read with metadata that
  is only the PI (8 or 16 bytes) strips it (no metadata is returned); with larger metadata it is returned as stored.
* Check failures: Guard 82h, Application Tag 83h, Reference Tag 84h, Storage Tag 88h (SCT 2).  A failed Write stores nothing.
* Application tag FFFFh (Type 3: and the reference tag all ones) disables checking of that block.  Type 3 does not check the
  reference tag.  Blocks never written read back with metadata all ones when PI is on (zeros otherwise).
* Verify runs the checks on stored data.  Write Zeroes generates PI for the zero data.
* **Compare** takes the host's metadata (MPTR, or after each block with extended LBAs) and compares it with the stored metadata as well as
  the data.  With PI it checks the host's blocks as a Write would and the stored ones as a Read would (PRCHK, STC; the command's tags);
  PRACT is Invalid Protection Information (81h).
* **Copy** carries the metadata.  Descriptor formats 0 and 2 (32 bytes) are for the 16b guard formats and namespaces without PI, 1 and 3
  (40 bytes, 2.1 for 3) for the 32b and 64b ones; the wrong size for the destination is Invalid Namespace or Format.  Each range's source
  blocks are checked with PRINFOR (CDW12 15:12) and STCR (bit 25) against the range's ELBT, ELBAT and ELBATM.  The write side uses PRINFOW
  (29:26), STCW (24) and the command's tags (LBTL in CDW14, LBTU in CDW2 and CDW3 15:0), CDW15:

  | source | destination | PRACT read / write | result |
  |---|---|---|---|
  | PI | PI, matching format | 0 / 0 | pass-through: the metadata is copied and its PI checked against the write side's tags |
  | PI | PI, matching format | 1 / 1 | replace: the PI is made again with the write side's tags |
  | PI | PI | different | Invalid Field |
  | no metadata | only PI | - / 1 | insert: the PI is made |
  | only PI | no metadata | 1 / - | strip: checked, then dropped |
  | no PI | no PI | - | the metadata (the same size) is copied |
  | anything else | | | Incompatible Namespace or Format |

  Every check of every range, read and write side, runs before anything is written.
* **Reporting**: a failed check counts in SMART Media and Data Integrity Errors.  Its Error Information log entry has the LBA of the block
  that failed, not the command's first, and its namespace (a Copy source's own).
* Trim, Write Uncorrectable, Format and Sanitize drop the stored metadata.
* Metadata and format state are kept across `power_cycle`.

## Host API

`format_nvm_pi(nsid, lbaf, pit, pil_last, ses)`, `format_nvm_ext` (the same with MSET = 1), `write_md`, `read_md`, `verify_md`
`compare_md` (with `PiParams`; with extended LBAs pass 0 as the metadata pointer; `PiParams::reftag64` and `storage_tag` for the wide
formats), `copy_pi(nsid, dest, ranges: &[CopyRange], desfmt, read, write, desc)`, `ns_format`, `ns_extended`, `ns_pif`,
`host_pi(data, app, ref)` and `host_pi_fmt(lbaf, data, app, storage tag, ref)` to build PI like host software; `guard_over(pif, parts)`.

## Where the metadata lives

Each block's metadata is stored **with its NAND page**, programmed in the same operation as the data (`Media::md_next_write`, read back with
`Media::read_md` under the same media lock as the data):

* **Garbage collection, wear leveling and refresh** copy it with the page (`Ftl::relocate_with`).  Deallocation, Write Uncorrectable,
  Format and Sanitize drop it with the page; a block with none stored reads as blank metadata (all ones with PI on, so its checks are off).
* **Power loss** keeps both or neither: a torn or undone program has no metadata, like no data.
* **Memory follows the LBA format.**  The media keeps as many bytes per page as the largest metadata size of the formats in use (0, 8, 16
  or 64), set at format, namespace create and boot (`Media::set_md_size`).  A drive with no metadata format keeps none.
* **The media decides which formats exist.**  `Media::md_capacity` is the most bytes it can store per page; Identify lists only the formats
  that fit, and selecting another is Invalid Format.  They are offered in table order while they fit (a media that stores 8 to 63 bytes offers
  formats 0 and 1 only).  The RAM NAND model and the file image (`docs/FILEMEDIA.md`) store up to 64 B; a media
  without the methods (a wrapper, `NandCtl`, `NorNand`) stores none and offers only format 0.
* **The formats are in NOR** (`KEY_LBAF`, two bytes per namespace slot), written before the Format or create completes, restored at boot.
* Inspect: shell `lba <nsid> <lba>` prints the metadata and the PI (guard checked against the data); `ssd-dump flash` shows each page's
  metadata with both possible PI positions, as the 16b tuple and (16 bytes or more) the 32b and 64b ones, and the data's guard in each, `ssd-dump nor` decodes `lba_formats`.

## Gaps

* No SGL metadata pointers (MPTR is a flat address).  Extended LBAs over the fabrics transports are not tested.
* Copy: a failed command does not report the lowest failed range in completion dword 0; Host Behavior Support does not gate formats 2
  and 3.
* The storage tag mask is all ones (no masking levels, no QPIF); storage tags exist only in format 4.  Error log entries of errors other
  than PI checks still carry the command's LBA as the controller holds it (in the drive's LBA space, which differs from the namespace's on
  namespaces after the first).
* A plain `write` with no metadata pointer to a PI namespace fails (no PRACT means the host must supply the PI).
* No DMA or NAND time for metadata.
* The metadata is not encrypted by the inline cipher (feature `encryption`): only the data is.
* `NandCtl` (the ONFI flash controller) and `NorNand` store no metadata: their spare areas have no room laid out for it, so on them only
  format 0 is offered.
* The controller does not use the stored PI itself: no check on GC copies, no reference-tag check against misdirected reads (the stored
  PI now makes both possible; `E2E_PROTECTION.md` Leg 3).
