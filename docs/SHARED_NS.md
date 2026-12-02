# Namespace sharing across multiple controllers: investigation and status

**Status.**  Done (section 3.2, findings 1-4): reservations per controller with real CNTLIDs, notifications routed to the affected controllers, fabrics host binding, Preempt and Abort (`docs/RSV.md`, `tests/rsv_multictrl_tests.rs`).
**Also done (subsystem gaps):** ANA with groups, per-controller states, log page 0Ch, I/O gating, the change event and Identify fields (`docs/ANA.md`); Flush covers every controller's earlier writes; Format NVM / Sanitize hold off I/O on every controller, wait for every controller's commands and drop every controller's write cache; Streams resources and FDP state belong to the subsystem; zone resources were already shared (tested); `Ssd::detach` removes a controller's registrations; `Ssd::power_cycle_with` power cycles a subsystem with several controllers. Tests: `tests/subsystem_tests.rs`.
**Still not done:** automatic ANA state changes, dispersed namespaces, persistence of ANA states, and everything is checked only against the simulator and from memory of the specification. The text below is the original investigation (written before the work).



The investigation was written before the work below was done.  Findings marked **(read)** come from reading the code; findings marked **(spec)** are from memory of the
NVMe Base specification and unverified, except where "libnvme" is named (constants from the compiled libnvme dump in `SPEC_CHECK.md`).

Context: `docs/MULTICTRL.md` describes what was built: a `Subsystem` (shared media, namespaces, reservations, Opal, KV, ZNS, poison marks, PI metadata) with up to 8
controller slots (primary, three dynamic fabrics controllers, four SR-IOV secondaries).  Sharing exists; this document asks how complete it is.

## 1. What works (read; covered by `tests/multictrl_tests.rs`, `port_tests.rs`, `sriov_real_tests.rs`, `virt_tests.rs`)

* NMIC bit 0 at create: **shared** namespaces may be attached to several controllers; a private one gets `NS_IS_PRIVATE` on a second attach.  Attachment is a bit per controller slot (`NsEntry.attached` + `extra`), persisted (34 bytes per entry).
* One namespace is one namespace: same extents, same NGUID (it is derived in the subsystem, so every controller returns the same Identify data), the same FTL, so controller B reads what controller A wrote.
* Namespace Attachment / Management work from any controller; Controller List and Namespace Controller List (CNS 12h / 13h) show the attached set; **Namespace Attribute Changed** events reach every controller the namespace is attached to (`changed` per slot, `kick` wakes each controller's `sub_task`).
* Opal, KV, ZNS zone state, poison (Write Uncorrectable) marks, PI metadata and reservations are subsystem-wide.
* A controller reset of one controller does not disturb the others; `CMIC` bit 1 (multi-controller) is reported.

## 2. Findings: things that look wrong today

These are the places where "one namespace, several controllers" breaks, found by reading.  Each needs a test to confirm.

1. **Reservation host identity is shared state, not per controller (read).**  `RsvState` is one `Rc` in the `Subsystem`, and it also holds `qhost` (queue id → host id), the Host Identifier feature value, the notification mask, the notification log and its counter.  Per-controller things are therefore shared:
   * `qhost[qid]` is indexed by *queue id only*: queue 1 of controller A and queue 1 of controller B are the same slot;
   * the Host Identifier feature (FID 81h) and the Reservation Notification Mask (FID 82h) set on one controller change what every other controller sees;
   * the Reservation Notification log (80h) is one list: reading it on controller B consumes entries meant for controller A, and the AEN "Reservation Log Page Available" goes to whoever asks first;
   * `controller_reset()` on any one controller clears `qhost`, the host id and the mask for all of them (`regs.rs:535`).
2. **No transport ever binds a host to a queue (read).**  `rsv_bind_queue` is defined and documented ("with `tcp`: the HOSTID of the Fabrics Connect that created the queue"), but nothing in `src/transport` calls it (`grep rsv src/transport` is empty).  Over fabrics every host is therefore host 0 unless the Host Identifier feature is set, so two initiators on two controllers look like one host and **reservations between them never conflict**.  `docs/RSV.md` / the module comment describe behaviour that is not wired.
3. **Registrant CNTLID is always 0 (read, `rsv.rs` header: "a registrant's CNTLID in reports is the controller's (0)").**  Reservation Report must say which controller each registrant registered through; now there are several.
4. **Per-controller attribution of reservation notifications (spec)**: registrations are tracked per (host, controller) in the spec's model, and notifications are sent to the *other registrants' controllers*.  The current model delivers them "to the one controller log".
5. **Directives state may be per controller while its subject is per namespace (read, to confirm).**  `DirState` (Streams) sits in controller state; Streams resources are allocated per namespace in the spec (spec), so a stream allocated through controller A should be usable through B, and its resources counted once.
6. **Write buffer slots are per controller, the FTL is shared (read).**  `wbuf` is in `FwState`, so back-pressure is per controller (probably what we want for timing: each controller has its own DRAM), but **Flush** on controller B waits only for B's own pending programs, not for A's.  The spec's Flush covers *previously completed writes to the namespace* regardless of controller (spec; to confirm for multi-controller subsystems).
7. **`power_cycle` panics while another controller shares the subsystem (read, `system.rs:228`)**; known and documented as a limit; for dynamic fabrics controllers the port must drop them first.
8. **Format NVM of one namespace wipes the whole FTL and every namespace's PI metadata (read, see `E2E_PROTECTION.md` section 4).**  With sharing, a Format issued through one controller destroys data another controller is serving.  Also: other controllers get no event for it (Format does not change attachment, so no changed-namespace notice; the spec has none for Format either (spec), but in-flight commands on other controllers during a Format are not drained: `format_busy` is per controller (read)).

## 3. Missing features that belong to sharing

### 3.1 Asymmetric Namespace Access (ANA): the main missing piece

Shared namespaces behind several controllers are what ANA exists for (multipath: which controller is the best path to the namespace).  Nothing is implemented: `ANAGRPID` is rejected in Namespace Management; `CMIC` bit 3 (ANA reporting), `ANACAP`, `ANAGRPMAX`, `NANAGRPID`, log page 0Ch and the ANA change event are absent.  **libnvme** confirms the names and values: log page `0Ch`, states optimized 1 / non-optimized 2 / inaccessible 3 / persistent loss 4 / change 0Fh, `ANACAP` bits 0..4 (optimized, non-optimized, inaccessible, persistent loss, change) and bit 6/7 (group id doesn't change, group id management), `CMIC` bit 3, `OAES` bit 11, AEN notice type 3 (ANA change), path-related status codes (Internal Path Error 0, ANA Persistent Loss 1, ANA Inaccessible 2; Transition = 3 from memory).

What it takes:

| Piece | Idea | Size |
|---|---|---|
| ANA groups | a group table in the subsystem (id, change count, namespaces); namespaces get a group at create (`ANAGRPID`, bytes 92..95 of the create data) or the default group | medium |
| Per-controller, per-group state | state `ANAstate[ctrl][group]`; set by a vendor admin command and by the shell (`ana <ctrl> <group> <state>`) | small |
| Log page 0Ch | header (change count, group descriptor count) + descriptors (group id, nsid count, change count, state, NSID list); RGO bit in LSP | medium |
| I/O gating | a command to a namespace in an inaccessible / persistent-loss / change state fails with the path status (SCT 3); in transition it fails with ANA Transition (or waits) | small, in the existing namespace-access check (`ns_io`) |
| Identify | CMIC, ANACAP, ANAGRPMAX, NANAGRPID in Identify Controller; ANAGRPID in Identify Namespace | small |
| Events | ANA Change AEN (type 3 notice) when a group's state or composition changes; Changed ANA log reading clears it | small, reuses the AEN path |
| Hosts | helper API (`ana_log()`), tests: state change → AEN → log → I/O status; failover: set A inaccessible, B optimized, the same namespace is served by B | tests ~10 |

This is also the clean way to build **multipath tests** that matter in practice.

### 3.2 Reservations across controllers (fixes for findings 1-4)

* make `qhost`, the Host Identifier feature, the notification mask and the notification log **per controller**; keep the reservation table subsystem-wide;
* keep a registrant as `(hostid, cntlid)` plus key (the registering controller; a second controller of the same host shares the registration in practice, since the same host identifier is used: spec detail to settle);
* bind the host from the transport: TCP / RDMA Connect carries HOSTID, the port passes it to `rsv_bind_queue` on the controller that owns the queue; a PCIe host gets the Host Identifier feature value;
* route notification entries to the **controllers of the affected registrants**, and the AEN to each of them;
* Reservation Report: real CNTLID per registrant, `holds` per controller;
* tests: two initiators on two controllers conflict on a Write Exclusive reservation; preempt from B removes A's registration and A gets a notification; Host Identifier set on A does not change B.

### 3.3 Other sharing semantics

| Topic | State | What to decide / do |
|---|---|---|
| **Flush** across controllers (finding 6) | per-controller only | flush the shared FTL write path, or track in-flight programs in the subsystem |
| **Per-controller vs per-namespace features** | most features are per controller (VWC, arbitration, timestamps, APST, ...) which is correct; namespace attributes that are per namespace across controllers: write protect (`nswp` is in `Subsystem`, good), Streams / FDP configuration, DULBE state, Format | audit with a list; at least test Streams / FDP across two controllers |
| **Namespace Management from a secondary / dynamic controller** | works (read; tests) | confirm the attach list semantic when a controller is offline (SR-IOV secondary offline: attachment kept, controller absent) |
| **Zoned namespaces** | zone state is shared (`ZnsState` in `Subsystem`) | open / active zone *resources* are per namespace in the spec (spec); check the counters are not per controller; Zone Descriptor Changed notice goes to every controller with the namespace attached |
| **Changed Namespace List**, **Namespace Attribute Changed** | done | add *capacity changed* (resize) if Namespace Management gains resize |
| **Fused commands across controllers** | not supported at all | unaffected |
| **Atomicity** (NAWUN / NAWUPF) across controllers | write atomicity gap (`ATOMICITY.md`) is per command, executed without yielding so atomic to all controllers on one thread | keep; state it in the doc |
| **Isolation controls**: *NVM sets / endurance groups* with shared namespaces, **namespace-to-controller QoS** | absent | out of scope here |
| **Dispersed namespaces** (CMIC bit 2, NVMe 2.0) | absent | rarely used; only with ANA |
| **Persistent state**: attach bits are persisted; reservations with PTPL persist; ANA state would be volatile unless persisted | decide for ANA | small |

## 4. Order of work if you want it built

1. **Reservations per controller and host binding (3.2)**: a bug fix; two-initiator tests; correct CNTLIDs.  Small to medium, and it makes sharing actually usable over fabrics.
2. **Flush semantics and the Format scope question** (findings 6, 8): small, need tests first.
3. **ANA (3.1)**: medium, the biggest feature, with a failover test.
4. Streams / FDP / zone-resource audit across controllers, and documentation updates (`NAMESPACES.md` still says "NMIC sharing (one controller)" at line 72, `RSV.md` and `NVMETCP.md` do not mention the binding).

## 5. Decisions needed

1. Start with the reservation fixes (recommended: they are bugs) and then ANA, or ANA first?
2. Are registrations per (host, controller) as in the spec, or per host across controllers as now?  (spec; I would follow the spec, and I cannot check it here)
3. ANA state: set by a vendor admin command and a shell command only, or also changed by events (controller offline → paths inaccessible automatically; SR-IOV secondary offline → persistent loss)?
4. Should a Format of one namespace through one controller be allowed to run while other controllers have I/O to other namespaces in flight (requires fixing the whole-FTL wipe first)?
5. Fix the documentation claims that are not true today (RSV transport binding) as part of step 1, or separately?
