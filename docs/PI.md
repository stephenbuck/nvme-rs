# Metadata and end-to-end data protection (protection information)

Source: `src/cmdset/pi/mod.rs`.  Tests: `tests/pi_tests.rs`.  Layouts, status codes and the CRC are written from memory of the
NVM Command Set specification and have not been checked against a copy of it.

## What exists

* Three LBA formats per NVM namespace (Identify NLBAF = 2): 0 = 4096 + 0, 1 = 4096 + 8, 2 = 4096 + 64.
  Identify reports MC = 3 (extended LBAs and a separate buffer), DPC = 0x1F (types 1-3, PI first or last),
  DPS and FLBAS for the current format.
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
* PRINFO (CDW12 bits 29:26): PRACT, guard, application tag and reference tag checks.
  CDW14 = initial reference tag (incremented per block), CDW15 = expected application tag and mask.
* PRACT on Write: the controller generates guard (CRC-16 T10-DIF, poly 0x8BB7), application tag and reference tag.
  PRACT on Read with 8 byte metadata strips the PI (no metadata is returned); with larger metadata it is returned as stored.
* Check failures: Guard 82h, Application Tag 83h, Reference Tag 84h (SCT 2).  A failed Write stores nothing.
* Application tag FFFFh (Type 3: and reference tag FFFFFFFFh) disables checking of that block.  Type 3 does not check the
  reference tag.  Blocks never written read back with metadata all ones when PI is on (zeros otherwise).
* Verify runs the checks on stored data.  Write Zeroes generates PI for the zero data.
* Trim, Write Uncorrectable, Format and Sanitize drop the stored metadata.
* Metadata and format state are kept across `power_cycle`.

## Host API

`format_nvm_pi(nsid, lbaf, pit, pil_last, ses)`, `format_nvm_ext` (the same with MSET = 1), `write_md`, `read_md`, `verify_md`
(with `PiParams`; with extended LBAs pass 0 as the metadata pointer), `ns_format`, `ns_extended`,
`host_pi(data, app, ref)` to build PI like host software.

## Where the metadata lives

Each block's metadata is stored **with its NAND page**, programmed in the same operation as the data (`Media::md_next_write`, read back with
`Media::read_md` under the same media lock as the data):

* **Garbage collection, wear leveling and refresh** copy it with the page (`Ftl::relocate_with`).  Deallocation, Write Uncorrectable,
  Format and Sanitize drop it with the page; a block with none stored reads as blank metadata (all ones with PI on, so its checks are off).
* **Power loss** keeps both or neither: a torn or undone program has no metadata, like no data.
* **Memory follows the LBA format.**  The media keeps as many bytes per page as the largest metadata size of the formats in use (0, 8 or
  64), set at format, namespace create and boot (`Media::set_md_size`).  A drive with no metadata format keeps none.
* **The media decides which formats exist.**  `Media::md_capacity` is the most bytes it can store per page; Identify lists only the formats
  that fit, and selecting another is Invalid Format.  The RAM NAND model and the file image (`docs/FILEMEDIA.md`) store up to 64 B; a media
  without the methods (a wrapper, `NandCtl`, `NorNand`) stores none and offers only format 0.
* **The formats are in NOR** (`KEY_LBAF`, two bytes per namespace slot), written before the Format or create completes, restored at boot.
* Inspect: shell `lba <nsid> <lba>` prints the metadata and the PI (guard checked against the data); `ssd-dump flash` shows each page's
  metadata with both possible PI positions and the data's guard, `ssd-dump nor` decodes `lba_formats`.

## Gaps

* No SGL metadata pointers (MPTR is a flat address).  Extended LBAs over the fabrics transports are not tested.
* Copy fails with Invalid Field on a namespace with metadata.  Compare ignores metadata.
* A plain `write` with no metadata pointer to a PI namespace fails (no PRACT means the host must supply the PI).
* No DMA or NAND time for metadata.
* The metadata is not encrypted by the inline cipher (feature `encryption`): only the data is.
* `NandCtl` (the ONFI flash controller) and `NorNand` store no metadata: their spare areas have no room laid out for it, so on them only
  format 0 is offered.
* The controller does not use the stored PI itself: no check on GC copies, no reference-tag check against misdirected reads (the stored
  PI now makes both possible; `E2E_PROTECTION.md` Leg 3).
* No storage tag (Type 2 extended), no 64-bit guard / extended PI formats.
