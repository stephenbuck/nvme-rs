# Namespace management and attachment

`src/controller/ns.rs`, NVMe 2.0 and later (not offered at 1.4: OACS bit 3 clear, opcodes 0Dh / 15h are Invalid Opcode, NN stays 1).
Tested only against the simulated host in `tests/ns_tests.rs`; no real NVMe host or `nvme-cli` was used. **Structure
layouts and status codes below are from memory of the base specification and were not checked against it.**

## What can be managed

**NVM command set namespaces**, whose blocks are extents of the one LBA space of the FTL, and the **fixed namespaces** of the
other command sets, which can be deleted and created again but not multiplied.

| NSID | Default | Managed |
|---|---|---|
| 1 | NVM, `LOGICAL_BLOCKS`, attached | yes: can be deleted and created again |
| 6 ..= 16 (`NS_DYN_FIRST`, `NS_DYN_COUNT` = 11) | not allocated | yes |
| 2 Compute, 3 SLM, 4 KV, 5 ZNS | present, always attached | Delete, and Create with their CSI; Attach / Detach return Invalid Field |

`NN` is 16 at 2.0+. The limit comes from the Changed Namespace List masks (32 bits: one per creatable NSID, then KV, compute,
SLM and zoned) and from the namespace table having to be one NOR record (`VAL_MAX`, 512 bytes).

The resources of the fixed namespaces (program slots, the memory, the KV store, the zones) are compiled in, so there is
at most one of each:
- **Delete** of NSID 2, 3, 4 or 5 empties it (compute: downloaded programs unloaded, every program inactive, range sets
  deleted; SLM: zeroed; KV: every key; zoned: every zone Empty) and makes it inactive: it leaves the active and allocated
  lists, its commands return Invalid Namespace, and it is reported in the Changed Namespace List. Deleting it again is
  Invalid Namespace.
- **Create** with CSI 04h (compute), 03h (SLM), 01h (KV) or 02h (zoned) brings it back, empty, with a new NGUID (its
  generation counter goes up). One of each: Create while it exists returns Namespace Identifier Unavailable. NSZE must be the
  whole zoned area (`zns::NSZE_BLOCKS`) or the whole memory (`Ssd::slm_size`), larger is Namespace Insufficient Capacity,
  smaller is Invalid Field; the compute namespace takes any NSZE but 0. FLBAS must be 0, DPS and NMIC 0.
- Which of them are deleted is part of the namespace table record (a record from an older build, without that part, has
  all of them).

Creating with a CSI whose command set is not compiled in, or not enabled (CC.CSS, FID 19h), returns Invalid I/O Command Set.

## Commands

**Namespace Management (0Dh)**, SEL in CDW10 bits 3:0.
- *Create* (SEL 0): NSID field must be 0; CSI in CDW11 31:24 must be 0. Data (4096 B): NSZE (bytes 0-7), NCAP (8-15),
  FLBAS (26: format 0, or with feature `pi` 1 or 2; bit 4, extended LBAs, is refused), DPS (29: protection type and
  location, checked as Format NVM checks them), NMIC (30, 0 or 1), ANAGRPID (92-95), NVMSETID (100-101) and ENDGID
  (102-103) must be 0. NSZE must equal NCAP (smaller NCAP returns Thin Provisioning Not Supported, 0 or NCAP > NSZE is Invalid
  Field). Allocates the lowest free NSID of {1, 6 ..= 16} (none: Namespace Identifier Unavailable) and the first
  contiguous hole that fits (none: Namespace Insufficient Capacity). The NSID is returned in CQE DW0. A new namespace is
  **detached**.
- *Delete* (SEL 1): a managed NSID, a fixed one (above), or FFFFFFFFh for every namespace, the fixed ones included. Holds host I/O off (as Format does), lets
  running commands finish, deallocates every block of the extent, then removes the namespace (implicitly detaching it).
  The next namespace that gets the extent reads zeros.

**Namespace Attachment (15h)**, SEL 0 attach, 1 detach; CDW10 31:4 reserved. Data: controller list (u16 count, then
ascending identifiers). The subsystem has one controller, identifier 0; anything else, an empty or unsorted list is
Controller List Invalid. Already attached / not attached are reported. Detach keeps the data.

**Identify**: CNS 00h of a detached or unallocated NSID in 1..NN is zero filled; 02h / 07h list attached NSIDs (and the
fixed ones); new CNS 10h (allocated NSID list), 11h (allocated namespace, zero filled if unallocated), 12h (controllers a
namespace is attached to) and 13h (controllers; start id in CDW10 31:16). Identify Controller reports TNVMCAP (280) and
UNVMCAP (296) in bytes (low 64 bits only). **Not implemented**: CNS 14h-1Fh (CSI-specific allocated lists, 1Ah / 1Bh), the
NVM set / endurance group lists, and Identify of a *specific* controller's list beyond controller 0.

**Log page 04h, Changed Namespace List**: NSIDs whose attachment changed (create is not a change of the attached set; delete
of an attached namespace, attach, detach are), ascending, FFFFFFFFh in the first entry when more than 1024 are pending (cannot
happen with 4 managed NSIDs). Read with RAE = 0 it clears the list and re-arms the event. With bit 8 of the Asynchronous Event
Configuration set a change raises *Namespace Attribute Changed* (type 2, info 0, log 04h). Commands that fail change nothing
and report nothing.

**Identity**: each Create bumps a generation counter kept per NSID; the NGUID in Identify and the descriptor list changes
with it, so a reused NSID is recognisably a different namespace. (NGUIDs are a stand-in text, not real EUI-64 / UUIDs.)

## I/O

NVM reads, writes, Dataset Management (deallocate) and Flush address a namespace by NSID: the namespace must be attached
(else Invalid Namespace or Format) and an access past its NSZE is Invalid Field (as before; not LBA Out of Range). Flush with
FFFFFFFFh flushes the controller. Format NVM on one namespace deallocates its extent; Secure Erase (SES != 0) of a namespace
that is only part of the media is refused (Invalid Field) because a sub-range cannot be physically erased; NSID FFFFFFFFh and
a namespace spanning all the media format as before.

## Persistence

With NOR attached the table (extents, attachment, generations) is key 0x30 of the NOR log, and **a management command
completes only when the table is durable**; a NOR failure returns Internal Error (the in-RAM table has already changed,
as for saved features). Without NOR it survives `Ssd::power_cycle` like the other media state. A stored table that is
malformed, overlaps or names a fixed NSID is ignored and the default is used. Tested with a power cut at every step of a
five-command sequence: each time the table after restart is one the sequence passes through.

## Gaps

- Contiguous extents only, no defragmentation: free space split by a deleted middle namespace cannot hold one larger namespace.
- No thin provisioning, NVM sets or endurance groups (other than the FDP group). Created namespaces can be shared (NMIC 1) and
  put in an ANA group; LBA formats and protection are chosen at Create or with Format NVM.
- Deleting a namespace holds host I/O off while its blocks are deallocated.
- No Namespace Management *Get* or Capabilities, no Format on creation (CDW10 field reserved bits are not rejected).
- No per-namespace wear or write-amplification accounting: the FTL is shared.
- One each of the KV, zoned, compute and memory namespaces: they can be deleted and created again, not duplicated or resized.
- Vendor commands and the SMART log are controller wide.
