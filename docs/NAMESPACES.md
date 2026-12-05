# Namespace management and attachment

`src/controller/ns.rs`, NVMe 2.0 and later (not offered at 1.4: OACS bit 3 clear, opcodes 0Dh / 15h are Invalid Opcode, NN stays 1).
Tested only against the simulated host in `tests/ns_tests.rs`; no real NVMe host or `nvme-cli` was used. **Structure
layouts and status codes below are from memory of the base specification and were not checked against it.**

## What can be managed

**NVM command set namespaces**, whose blocks are extents of the one LBA space of the FTL, and the **key-value and zoned
namespaces**, one of each at most, which take an NSID from the same pool.  The compute and memory namespaces (NSIDs 2 and 3) are fixed.

| NSID | Default | Managed |
|---|---|---|
| 1 | NVM, `LOGICAL_BLOCKS`, attached | yes: can be deleted and created again |
| 2 Compute, 3 SLM | present, always active | no: Delete and Create with their CSI return Invalid Field (SLM 1.2 4.1.8, CP 1.2 4.1.7) |
| 4 ..= 16 (`NS_DYN_FIRST`, `NS_DYN_COUNT` = 13) | not allocated | yes: NVM namespaces, the key-value namespace and the zoned namespace |

`NN` is 16 at 2.0+. The limit comes from the Changed Namespace List masks (32 bits: one per managed NSID, then compute and SLM)
and from the namespace table having to be one NOR record (`VAL_MAX`, 640 bytes).

The key-value and zoned namespaces take a pool NSID like an NVM namespace, but their resources (the KV store, the zones) are compiled
in; there may be several of each, as long as those resources hold them:
- **Create** with CSI 01h (KV) or 02h (zoned) takes the lowest free pool NSID (never NSID 1, which is only ever an NVM namespace), starts it empty with a new NGUID (its
  generation counter goes up) and makes it active at once: these namespaces are not attached (Attach / Detach return Invalid Field).
  KV: NSZE = the capacity in bytes of keys + values, up to `KV_CAPACITY_MAX`; on a backend whose store the namespaces share (the
  NAND log) all of them together at most its total, else Namespace Insufficient Capacity.  Zoned: NSZE = a whole number of zones
  (else Invalid Field), taken as one free contiguous run of zones (none that long, or more than the zoned area: Namespace
  Insufficient Capacity).  FLBAS must be 0, DPS and NMIC 0.
- **Delete** empties it (KV: its keys; zoned: its zones Empty), frees its NSID and reports it in the Changed Namespace List.  The
  others keep their keys and zones.
- The table record holds their NSIDs, the KV capacities and the zoned runs.  A record of an older format is not read: the drive starts from the
  factory table (NSID 1 only).  Host: `ns_create_kv`, `ns_create_zns`, `ns_create_zns_blocks`, `kv_nsid` / `zns_nsid` (the
  lowest-numbered), `kv_select` / `zns_select`, `ns_kind`; shell: `ns create <bytes> kv`, `ns create zns [blocks]`, `kv use <nsid>`.

Creating with a CSI whose command set is not compiled in, or not enabled (CC.CSS, FID 19h), returns Invalid I/O Command Set.

## Commands

**Namespace Management (0Dh)**, SEL in CDW10 bits 3:0.
- *Create* (SEL 0): NSID field must be 0; CSI in CDW11 31:24 must be 0. Data (4096 B): NSZE (bytes 0-7), NCAP (8-15),
  FLBAS (26: format 0, or with feature `pi` 1 or 2; bit 4 = extended LBAs), DPS (29: protection type and
  location, checked as Format NVM checks them), NMIC (30, 0 or 1), ANAGRPID (92-95), NVMSETID (100-101) and ENDGID
  (102-103) must be 0. NSZE must equal NCAP (smaller NCAP returns Thin Provisioning Not Supported, 0 or NCAP > NSZE is Invalid
  Field). Allocates the lowest free NSID of {1, 4 ..= 16} (none: Namespace Identifier Unavailable) and the first
  contiguous hole that fits (none: Namespace Insufficient Capacity). The NSID is returned in CQE DW0. A new namespace is
  **detached**.
- *Delete* (SEL 1): a managed NSID, or FFFFFFFFh for every namespace (not compute and SLM). Holds host I/O off (as Format does), lets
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
malformed, overlaps, names a fixed NSID or puts two namespaces on one NSID is ignored and the default is used. Tested with a power cut at every step of a
five-command sequence: each time the table after restart is one the sequence passes through.

## Gaps

- Contiguous extents only, no defragmentation: free space split by a deleted middle namespace cannot hold one larger namespace.
- No thin provisioning, NVM sets or endurance groups (other than the FDP group). Created namespaces can be shared (NMIC 1) and
  put in an ANA group; LBA formats and protection are chosen at Create or with Format NVM.
- Deleting a namespace holds host I/O off while its blocks are deallocated.
- No Namespace Management *Get* or Capabilities, no Format on creation (CDW10 field reserved bits are not rejected).
- No per-namespace wear or write-amplification accounting: the FTL is shared.
- One each of the KV and zoned namespaces (created and deleted, not duplicated or resized); compute and memory are fixed.
- Vendor commands and the SMART log are controller wide.
