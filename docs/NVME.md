# NVMe admin command set (Base Specification 1.4 to 2.4)

The controller can present itself as **any revision from 1.4 to 2.4**
(`NvmeVersion::{V1_4, V2_0, V2_1, V2_2, V2_3, V2_4}`; default 2.4):

```rust
let ssd = Ssd::with_version(NvmeVersion::V1_4);   // VER = 0001_0400h
let ssd = Ssd::new();                              // 2.4, VER = 0002_0400h
```

It implements a deliberately small, self-consistent subset of the
specification: one I/O controller (`CNTRLTYPE = 1`), one namespace, the NVM
command set over PCIe-style queues.  The revision is fixed for the life of the
`Ssd` (it survives power cycles) and gates the behaviours in §1a.  Code:
`src/controller/nvme.rs` (opcodes, status, byte-exact data structures, no state) and
`src/controller/admin.rs` (the admin task, controller state, host-side API).  Tests:
`tests/admin_tests.rs`, including every-revision tests.

## 1a. What differs between revisions

Only differences I could source from the NVM Express revision-change lists
([2.0](https://nvmexpress.org/wp-content/uploads/NVM-Express-Revision-2.0-Changes.pdf),
[2.1](https://nvmexpress.org/wp-content/uploads/NVM-Express-Revision-2.1-Changes-09_05_24.pdf),
[2.4](https://nvmexpress.org/wp-content/uploads/NVM-Express-Revision-Changes-2026.07.30.pdf))
and that touch the implemented command set are gated.  Everything else is
identical in all revisions.

| Behaviour | 1.4 | 2.0 | 2.1 | 2.2 | 2.3 | 2.4 |
|---|---|---|---|---|---|---|
| `VER` / VS register | 0001_0400h | 0002_0000h | 0002_0100h | 0002_0200h | 0002_0300h | 0002_0400h |
| Get Log Page **00h Supported Log Pages** (new in 2.0) | Invalid Log Page | yes | yes | yes | yes | yes |
| Identify **CNS 05h / 06h / 08h** (NVM-specific NS / controller, I/O-command-set-independent NS; required from 2.0; all fields zero = no optional capability) | Invalid Field | yes | yes | yes | yes | yes |
| Identify CNS 05h/06h: **CSI validated** (CDW11 31:24 must be 0, NVM command set) | n/a | yes | yes | yes | yes | yes |
| Identify **CNS 03h** namespace descriptors | NGUID | NGUID + **CSI** (mandatory in 2.0) | same | same | same | same |
| Sanitize **Exit Failure Mode** with nothing running and nothing failed | Invalid Field (*) | success, no action (ECN003) | same | same | same | same |
| **Flush during Sanitize** | rejected (Sanitize In Progress) | allowed if the volatile write cache is disabled (ECN007) | same | same | same | same |

(*) The 1.4 text was not available to me; Invalid Field is my choice, not a
verified statement of 1.4 behaviour.

Revisions **2.2 and 2.3** behave like 2.1 here: I found no sourced base-spec
change to the implemented command set for them (I could not find a 2.2 change
list; 2.3 headlines are Rapid Path Failure Recovery, Power Limit Config,
Self-reported Drive Power, Sanitize Per Namespace and Configurable Device
Personality, none of which are implemented).  **2.4** is the same again plus
the items in §2.

**Known gaps in the 2.x personalities.**  2.0 made the *Feature Identifiers
Supported and Effects* log (and an NVMe-MI commands log) mandatory; they are
not implemented, so the 2.x personalities are not strictly conformant (LPA bit
5 is left clear).  Renamed in 2.1 but identical on the wire: SMART "Unsafe
Shutdowns" is "Unexpected Power Losses" (offset 144; the API keeps the old field
name `unsafe_shutdowns`).

## 1. What is implemented

| Area | Support |
|---|---|
| **Identify** | CNS 00h namespace, 01h controller, 02h active NSID list, 03h namespace descriptors, and (2.0+) 05h/06h/08h and 10h-13h (allocated list / namespace, controllers). Controller data: VID/SN/MN/FR, MDTS, VER 2.4, CNTRLTYPE, OACS (Format, firmware), ACL, AERL, LPA (Commands-Supported-and-Effects log, log page offset), ELPE, WCTEMP/CCTEMP, SQES/CQES, MAXCMD, NN, ONCS (Dataset Mgmt), VWC, **SANICAP (Block Erase)**. Namespace: NSZE/NCAP/NUSE (flash-resident pages), NSFEAT (thin), one LBA format (4 KiB), DLFEAT (deallocated reads zero). |
| **Firmware Image Download (11h) / Firmware Commit (10h)** | Slots, replace / activate at reset / live activation, Firmware Slot log (03h), Activation Starting notice. OACS bit 2, FRMW, MTFA, FWUG. See `docs/FWUPDATE.md`. |
| **Vendor specific commands** | Registerable admin (C0h+), NVM I/O (80h+), log pages (C0h+), features (C0h+); built-ins; AVSCC/NVSCC set. See `docs/VENDOR.md`. |
| **Get Log Page** | **00h Supported Log Pages (2.0+)**, 01h Error Information (16 entries, newest first), 02h SMART/Health, 03h Firmware Slot, **05h Commands Supported and Effects**, **81h Sanitize Status**. Byte offset (LPO) and length handled generically; RAE respected. |
| **Set/Get Features** | 01h Arbitration, 02h Power Management (four states, `docs/POWER.md`), 0Ch APST, 0Fh Keep Alive Timer (`docs/KEEPALIVE.md`), 04h Temperature Threshold (composite and sensor 1, over and under, ADC-measured when an ADC task runs: `docs/ADC.md`), 06h Volatile Write Cache (really switches the write path to write-through), 07h Number of Queues, 08h Interrupt Coalescing (really aggregates completions), 0Ah Write Atomicity Normal (`docs/ATOMICITY.md`), 0Bh Async Event Configuration, 0Eh Timestamp (`docs/TIMESTAMP.md`). Set supports the Save bit and Get supports SEL = current / default / saved / capabilities for the saveable features (`docs/PERSIST.md`). |
| **Queues** | Create/Delete I/O CQ and SQ with validation (QID range *and* the count granted by Set Features, queue size, memory, CQ-before-SQ, no CQ deletion with SQs attached). Deleting an SQ drains its commands. |
| **Abort / AER** | Async Event Request parking (limit AERL+1), events for spare / temperature / reliability warnings, masked per type until the log is read without RAE, Abort of a parked AER. |
| **Format NVM** | SES 0 (unmap) / 1 (user-data erase) / 2 (accepted, same as 1: there is no encryption). Drains I/O first. |
| **Sanitize (84h)** | **Block Erase only** (plus a no-op Exit Failure Mode from 2.0). Completes when started; the erase runs for its modelled duration (all blocks, 96 ms with the default geometry). During it media commands, Format and another Sanitize return *Sanitize In Progress* (SC 1Dh, retryable); queries still work. Progress/state/GDE/estimates in log 81h. State survives power cycles. |
| **Status codes** | Status field = DNR / SCT / SC. Mapping of internal errors: media error → 02h/81h, bus error → 04h, no space → 81h, sanitize → 1Dh. |
| **Namespace Management (0Dh) / Attachment (15h)**, log 04h (2.0+) | Create / delete NVM namespaces as extents of the LBA space, attach / detach, Changed Namespace List and event, TNVMCAP / UNVMCAP. See `docs/NAMESPACES.md`. |
| **Compare, Write Uncorrectable, Write Zeroes, Verify, Copy** (NVM I/O) | See `docs/NVMCMD.md`. ONCS bits 0-3, 7, 8. Reservations are a separate feature (`docs/RSV.md`). |
| **Feature Identifiers Supported and Effects log** (LID 12h, 2.0+) | One entry per supported FID (FSUPP; no capability / inventory effects), built from the implemented features plus registered vendor features. |
| **Controller registers** | CAP, VS, INTMS / INTMC, CC, CSTS, NSSR, AQA / ASQ / ACQ, doorbell checks; enable / reset / shutdown state machines. Control plane only, no MMIO. See `docs/REGISTERS.md`. |
| **Device Self-test (14h)**, log 06h | Short and extended tests, abort, result log. See `docs/SELFTEST.md`. |
| **Keep Alive / KATO** | Admin 18h and FID 0Fh. See `docs/KEEPALIVE.md`. |
| **APST, power states** | FID 0Ch, FID 02h with four states. See `docs/POWER.md`. |
| **eBPF program type** | Second downloadable type in the Computational Programs set. See `docs/EBPF.md`. |
| **MCTP / NVMe-MI** | Out-of-band management endpoint. See `docs/MCTP.md`. |
| **TCG Opal** (Security Send / Receive) | Level 0 Discovery, session layer, Admin SP / Locking SP, locking ranges with Access Denied on I/O. See `docs/OPAL.md`. |
| **Metadata / protection information** | Separate-buffer metadata, PI types 1-3, PRACT, E2E check errors. See `docs/PI.md`. |
| **Telemetry** (logs 07h / 08h) | Host- and controller-initiated snapshots in a text format. See `docs/TELEMETRY.md`. |
| **Write atomicity** | AWUN / AWUPF / NAWUN, FID 0Ah. See `docs/ATOMICITY.md`. |
| **Not implemented** | Overwrite and Crypto Erase sanitize (SANICAP says so), Exit Media Verification State and media verification (2.1; → Invalid Field), directives, Keep Alive, SGLs, fabrics. |

## 2. NVMe 2.4: what changed and what this firmware does about it

Source: the NVM Express *Base Specification 2.4 revision-changes list* and the
consortium's announcement (see the project reply for links).

| 2.4 change | Disposition |
|---|---|
| Version 2.4 | **Done**: `VER = 0002_0400h`. |
| CNTRLTYPE, Supported Log Pages (00h), Commands Supported & Effects (05h) | **Done** (introduced in the 2.x family; discovery logs a 2.4 host expects). |
| Sanitize / Sanitize Status log (base behaviour) | **Done** for Block Erase. |
| Sanitize **PREQ**, **SPRRS**, **PRGD** (TP4218) and **SANS** | **Not implemented.** The public change list names these but not their bit positions, and I did not guess. They are Purge-related options for sanitize variants this drive does not have. |
| **Rate Limiting** feature / log (FID 28h, LID 28h, TP4176, optional) | **Not implemented**: IDs are known, the data layouts are not in the change list. The controller reports FID/LID 28h as unsupported (Invalid Field / Invalid Log Page), which is legal because the feature is optional. |
| **Voltage Threshold** feature, **Voltage Measurement** log, SMART voltage warning (TP4210) | **Not implemented** (layouts and IDs not in the change list; optional). The emulator has no supply rails to measure. |
| Restore Manufacturing Default Settings, Lockdown, Configurable Device Personality (TP4195/4200/4222) | Not implemented (optional; no persistent configuration to restore). |
| Idle I/O exit latency limit (TP4204) | Not implemented (power states exist, see `docs/POWER.md`, but the limit is not). |
| Exported NVM Subsystem / PCIe live migration (TP4193), CXL (TP4184) | Not applicable to a single-function emulator. |
| Post-quantum authentication, KX-HMAC-CHAP (TP4201) | Not applicable (no in-band authentication / fabrics). |
| Identify CNS 1Bh with NSID FFFFFFFFh must abort (incompatible change) | Not applicable: CNS 1Bh is not implemented and answers Invalid Field. |
| Queue ID above the allocated I/O queue count (ECN133, a Connect-command change) | Not applicable (no fabrics). Create I/O CQ/SQ rejects QIDs above the count negotiated with Set Features (Number of Queues) at every revision. |
| Persistent Event log | Implemented in this crate's own layout (`docs/PEL.md`); unverified against the specification. |
| Telemetry, Power Measurement changes | Not applicable (logs not implemented). |

If you need one of the "not implemented" 2.4 items, the layouts must come from
the ratified specification text itself (nvmexpress.org); each is a small
addition: a constant in `nvme.rs`, a builder/parser pair, one match arm in
`admin.rs`, and a test.

## 3. Simplifications (deliberate)

* **Sanitize vs. in-flight I/O.** Commands that are already executing finish
  before the erase starts; commands still waiting for a worker when the
  sanitize begins are rejected with *Sanitize In Progress*. Real controllers
  are free to choose here; hosts must be prepared to retry (DNR = 0).
* **Sanitize during power loss** is not modelled: the media is erased up front
  and only the *timing* (progress, rejection window) is simulated, so a power
  cycle mid-sanitize reports "completed". NDAS and AUSE are accepted and ignored.
* **Error log** records every failed I/O and admin command (admin entries: SQ 0, the command's CID and NSID, LBA 0), except
  commands bounced with *Sanitize In Progress*. No parameter error location is filled in.
* **Temperature** is a model (idle + self-heating per command in flight) with
  an override hook, `nvme_set_temperature`.
* **Numbers**: Data Units are 512 B × 1000 rounded up per read; Percentage
  Used is average erase count / rated endurance; Available Spare is the share
  of reserve blocks still good.
* **Timing**: admin commands pay the same doorbell/fetch/complete firmware costs
  as I/O (≈ 6 µs for an Identify); Format NVM with erase takes the physical erase
  time (~7 ms for a lightly used drive).

## 4. Host API summary (`impl Ssd`)

```text
identify_controller / identify_namespace / identify_ns_list
get_log_page(_at) smart_log error_log supported_log_pages commands_effects sanitize_log
set_feature get_feature
create_io_queue_pair delete_io_queue_pair   (queue 1 exists at boot)
async_event_request (+ admin_wait) abort
format_nvm sanitize_block_erase
admin_submit / admin_wait / admin           (raw AdminCmd, e.g. unknown opcodes)
submit_on / execute_on                      (I/O on a chosen queue)
nvme_set_temperature aer_outstanding critical_warning   (test hooks)
```

## 5. Computational command sets (2.0+)

From revision 2.0 the controller also has NSID 2 (Computational Programs, CSI 04h) and NSID 3 (Subsystem Local Memory, CSI 03h), fixed,
and NN = 16: NSIDs 4..=16 are a pool that Namespace Management fills with NVM namespaces, the key-value namespace (CSI 01h, see
`docs/KV.md`) and the zoned namespace (CSI 02h, see `docs/ZNS.md`); a new drive has none of them, so CNS 02h lists 1 to 3.  New admin opcodes
85h / 88h / 89h, log pages 82h-84h, I/O commands per command set, CNS 07h, per-CSI Identify and
Commands Supported and Effects.  Full description, assumptions and gaps: **`docs/COMPUTE.md`**.
In 1.4 none of it exists (NN = 1).

## Later additions

| Item | Where |
|---|---|
| Lockdown 24h, Cross-Controller Reset 38h | `docs/LOCKDOWN.md`, `docs/VIRT.md` |
| Doorbell Buffer Config 7Ch, Get LBA Status 86h, Directive Send / Receive 19h / 1Ah, NVMe-MI Send / Receive 1Dh / 1Eh | `docs/DBBUF.md`, `docs/LBASTATUS.md`, `docs/DIRECTIVES.md`, `docs/MCTP.md` |
| FID 09h Interrupt Vector Config, FID 10h HCTM, FID 80h Software Progress Marker, FID CEh rate limit (vendor range) | `docs/MSIX.md`, `docs/THERMAL.md`, `docs/RATELIMIT.md` |
| OACS is 03FFh (2.0+) / 03F7h; `ADMIN_EFFECTS` has 31 entries; SGLS is 00040001h with feature `sgl` | `src/controller/nvme.rs` |
| Identify Controller SUBNQN (768) and fabrics fields IOCCSZ / IORCSZ / ICDOFF / MSDBD with feature `tcp` | `docs/NVMETCP.md` |
