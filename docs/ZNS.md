# Zoned Namespace Command Set (CSI 02h)

NVMe 2.0 and later only (in 1.4 there is no zoned namespace: zone opcodes → Invalid Opcode).
Reference: NVMe Zoned Namespace Command Set Specification 1.2
<https://nvmexpress.org/wp-content/uploads/NVM-Express-Zoned-Namespace-Command-Set-Specification-Revision-1.2-2024.08.05-Ratified.pdf>

**Verification caveat.** Everything here is tested only against the hand-written stand-in crates and the emulator itself.
My copy of the spec came through a partly garbled fetch, so the Report Zones header/descriptor layout and a few
offsets were cross-checked against my memory of the Linux kernel's layout rather than the PDF. Check
`build_zone_report` / `build_zns_identify_*` against the spec before relying on them.

## Namespace
Zoned namespaces, CSI 02h, as many as the zones hold.  A new drive has none: Namespace Management creates one (CSI 02h in CDW11, NSZE =
a whole number of zones, at most the whole zoned area `zns::NSZE_BLOCKS`, NCAP 0 or equal, FLBAS / DPS / NMIC 0) at the lowest free pool
NSID (4..=16), active at once, and deletes it.  It takes one contiguous run of the zones no other zoned namespace holds (NSZE not whole
zones: Invalid Field; no free run that long: Namespace Insufficient Capacity); host `ns_create_zns()` (every zone) /
`ns_create_zns_blocks(n)`, shell `ns create zns [blocks]`.

Each zoned namespace sees only its own zones, numbered from 0, with LBAs from 0 up to its NSZE: Read / Write / Zone Append, Report
Zones, Identify (NSZE, NCAP, NUSE) and the Changed Zone List (log BFh, read with the namespace's NSID; another NSID reads an empty
list) are relative to it.  The open, active and ZRWA limits count its own zones only, Select All acts on its own zones, Format NVM of
its NSID resets its own zones (Sanitize and Format of FFFFFFFFh: every zone), and deleting it empties its zones for the next
namespace that takes them.  The zone table on the flash is one for all of them.  Host helpers address the namespace `zns_select`
chose (default: the lowest-numbered); `zns_changed_zones` reads its Changed Zone List.

The zone area: 16 zones x 64 blocks, zone capacity 56 (so the capacity is smaller than the size), all zones
"sequential write required". Max active 6, max open 4 per namespace (reported 0's based in MAR / MOR). ZASL = 3 (Zone Append
at most 8 blocks); normal Write at most 16 blocks. Data is RAM-backed (4 MiB); no time is modelled.

| Command | Opcode | Notes |
|---|---|---|
| Zone Management Send | 79h | ZSA Close 01, Finish 02, Open 03, Reset 04, Offline 05; Select All (bit 8) |
| Zone Management Receive | 7Ah | Report Zones, ZRAS filters 0-7, Partial Report |
| Zone Append | 7Dh | ZSLBA must be a zone start; assigned LBA in CQE DW0-1 |
| Read / Write / Flush | 02h / 01h / 00h | Writes must be at the write pointer |

Identify: CNS 00h (NVM structure; NCAP = zones x capacity, NUSE = blocks written), 05h / 06h with CSI 2, 07h, 03h, and
a Commands Supported and Effects log for CSI 2.

## Zone model
States Empty, ImpOpen, ExpOpen, Closed, Full, Read Only, Offline. Full and Offline zones report WP = FFFF_FFFF_FFFF_FFFFh.
Opening an Empty zone is checked against the active limit first (BDh), then the open limit (BEh). When the open limit is
hit, an implicitly open zone is closed to make room; explicitly open zones are never closed implicitly. Write / Append
validate and commit after the DMA, so zone state decides ordering: two concurrent writes to the same write pointer
give one success and one BCh.

Status codes (SCT 1): B6 invalid zone op, B8 boundary, B9 full, BA read only, BB offline, BC invalid write, BD too many
active, BE too many open, BF invalid state transition (e.g. Open on a Full zone).

Power cycle: open zones come back Closed (Empty if the write pointer is at the start); Full / Read Only / Offline stay.
Format of the zoned NSID or FFFFFFFFh and Sanitize reset all zones to Empty (Offline stays on Format); Format NSID 1 leaves them
alone. During Sanitize zoned commands return Sanitize in Progress.

Emulator hooks: `zns_inject_read_only(zone)`, `zns_inject_offline(zone)`.

## Zone Random Write Area (ZRWA)
Zone Send Open with the ZRWA Allocate bit (CDW13 bit 9) opens a zone explicitly and gives it a RAM window of `ZNS_ZRWAS` (16) blocks, plus `ZNS_ZRWAFG` (4)
blocks of implicit-flush region; at most `ZNS_MAX_ZRWA` (2) zones at a time.  Writes may land anywhere from the write pointer to the end of the window and may
overwrite; unwritten blocks read as zeros.  A write past the window commits the oldest blocks to the flash in granules of `ZNS_ZRWAFG` (implicit flush);
Zone Send action 11h commits explicitly.  Close and Finish commit what was written (rounded up to the granule); Reset and Offline throw the window away;
Zone Append is refused (Invalid Field).  The window is volatile: a power cut keeps only committed blocks and the zone returns Closed.
**Assumed from memory, not checked against the specification:** OZCS bit 1 = ZRWASUP; NUMZRWA / ZRWAS / ZRWAFG at Identify bytes 28 / 32 / 36; Zone Attribute
bit 3 = ZRWAV; the flush target is SLBA = the new write pointer (an LBA, a multiple of the granule from the old one); "no ZRWA resources" returns Too Many Open
Zones; closing a zone whose window reaches the capacity ends Full, so the Close itself returns an invalid-transition status.  Host API: `zns_open_zrwa`,
`zns_flush_zrwa`.  Tests: `zrwa_*` in `tests/zns_tests.rs`.

## Not implemented / my assumptions
- Zone Descriptor Extensions (ZDES = 0): Set Zone Descriptor Extension and Extended Report → Invalid Field.
- Zone active excursions; Verify Zone Condition; RAZB = 0 (reads crossing zones → B8h).
- Write Zeroes, Copy, Verify, Compare and Dataset Management on the zoned namespace (Trim → Invalid Opcode).
- Offline Zone on an already Offline zone succeeds as a no-op. The Offline action on a zone that is not Read Only or Offline → BFh.
- Writes, Resets and zone-table updates complete when they are on the flash; nothing is timed.
- Zone Append counts as a write in SMART / host statistics.
- NVM Write Limited Retry and stream hints are accepted and ignored; FUA on the NVM namespace is honoured (`docs/NVMCMD.md`), and needs nothing on the zoned namespace, whose writes complete only when they are on the flash.
- Zone-to-die mapping: see below (feature `zns-die-map`); without it zone blocks are striped across dies by the page-mapped FTL.

## Zone Descriptor Changed notices and the Changed Zone List
Log page BFh (Changed Zone List) lists, per controller, the zones whose state changed without that controller's own command causing it: a zone the device makes Read Only or Offline (`zns_inject_read_only`, `zns_inject_offline`, the shell hooks) reaches every controller, and a zone changed by a command on one controller reaches the other controllers of the subsystem.  Layout: bytes 1:0 the number of zones (FFFFh when more than 511 changed, with no list), bytes 7:2 reserved, then the ZSLBAs, 8 bytes each, lowest zone first.  Reading with RAE clear empties the list and re-arms the event; with RAE set it does not.  The event is a Notice (type 2) with Async Event Information 0Bh, raised when Async Event Configuration bit 27 is set (Set Features FID 0Bh).  The list is kept whether or not the notice is enabled.  **From memory, unchecked:** the value 0Bh, bit 27, the log layout and the "changed by another controller" rule; changes by a write pointer moving alone, and active excursions (not implemented), are not listed.  Tests: `zone_descriptor_changed_notice_and_changed_zone_list`, `no_zone_notice_unless_enabled_and_the_log_is_listed` (`tests/zns_tests.rs`), `zone_changes_made_through_one_controller_are_noticed_by_the_other` (`tests/subsystem_tests.rs`).

## Zone-to-die mapping (feature `zns-die-map`, in `full` and `enterprise`)
Block `p` of zone `z` is programmed to die `z % NUM_DIES` (`zns_zone_die`), through a write point of its own per die in the FTL (`Ftl::write_die`).  Zones on different dies work in parallel, and one zone's multi-block writes queue on its die (a 12-block write takes about 12 programs, not 12 spread over the dies) — which is what the mapping is for: the zone's performance is that of one die, as in NVMeVirt-style zoned emulation.  Garbage collection of the FTL may later move surviving pages of a zone to other dies; a Reset trims the whole zone, so a zone that is reset and rewritten is on its die again.  The ZRWA commit path uses the same mapping.  Without the feature, writes stripe over the dies as before.  Tests: `zones_stay_on_their_die`, and `a_power_cut_during_a_write_*` switch their expectations on the feature.
