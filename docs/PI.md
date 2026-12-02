# Metadata and end-to-end data protection (protection information)

Source: `src/cmdset/pi/mod.rs`.  Tests: `tests/pi_tests.rs`.  Layouts, status codes and the CRC are written from memory of the
NVM Command Set specification and have not been checked against a copy of it.

## What exists

* Three LBA formats per NVM namespace (Identify NLBAF = 2): 0 = 4096 + 0, 1 = 4096 + 8, 2 = 4096 + 64.
  Identify reports MC = 2 (metadata in a separate buffer), DPC = 0x1F (types 1-3, PI first or last),
  DPS and FLBAS for the current format.
* Format NVM selects the format (LBAF), PI type (PI, 0-3) and PI location (PIL).  Metadata size 8 or more is
  required for PI.  MSET = 1 (extended LBAs) is Invalid Field.  Formatting erases the namespace and its metadata.
  KV and ZNS namespaces stay at format 0.
* Metadata travels in a separate host buffer (MPTR in CDW4/5) for Read, Write, Verify and Write Zeroes.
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

`format_nvm_pi(nsid, lbaf, pit, pil_last, ses)`, `write_md`, `read_md`, `verify_md` (with `PiParams`), `ns_format`,
`host_pi(data, app, ref)` to build PI like host software.

## Gaps

* Separate buffer only: no extended LBAs, no SGL metadata pointers.
* Copy fails with Invalid Field on a namespace with metadata.  Compare ignores metadata.
* A plain `write` with no metadata pointer to a PI namespace fails (no PRACT means the host must supply the PI).
* No DMA or NAND time for metadata.
* Metadata and the format are held in RAM and survive `power_cycle` of this model, but are not written to NAND or NOR.
* Namespaces created through Namespace Management always start at format 0 and do not take a format from the create data.
* No storage tag (Type 2 extended), no 64-bit guard / extended PI formats.
