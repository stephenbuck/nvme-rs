# Asymmetric Namespace Access (ANA), and other subsystem-wide behaviour

Code: `src/features/ana.rs`; tests: `tests/subsystem_tests.rs`.  **Everything here is from memory of the NVMe specification and unverified** except the log page id, the state values and CMIC bit 3 / OAES bit 11 (libnvme).  Tested only against the simulator.

## Model
* `ANA_GROUPS` = 4 groups (ids 1-4).  A namespace is in one group, given at creation (Namespace Management, ANAGRPID in bytes 95:92 of the create data; 0 = group 1; more than 4 → status 1/24h, value assumed).  It never changes.  The fixed namespaces (2 compute, 3 local memory, 4 key-value, 5 zoned) are in group 1.
* Each controller has a state per group: optimized 1, non-optimized 2, inaccessible 3, persistent loss 4, change 0Fh.  Start: optimized.  Set with `Ssd::ana_set_state(cntlid, group, state)` (from any controller handle) or the shell: `ana` shows, `ana <cntlid> <group> opt|nonopt|inacc|loss|change` sets.
* **I/O gating:** a command to a namespace whose group is inaccessible / persistent loss / change on that controller completes with a path status (SCT 3, codes 02h / 01h / 03h, DNR clear).  Admin commands are not gated.
* **Log page 0Ch**: header change count; per group with namespaces visible to the asking controller: id, namespace count, group change count, state, NSIDs (omitted with RGO, LSP bit 0 in CDW10 bit 8).  Host helper `ana_log(rgo, rae)`.
* **Event**: a state change, or a namespace joining / leaving a group, bumps the group's and the total change count and raises the ANA Change notice (type 2, info 3, log 0Ch) on the controller concerned (all controllers for a membership change) if Async Event Configuration bit 11 is set.  Reading the log without RAE re-arms it.
* **Identify**: CMIC bit 3, OAES bit 11, ANACAP (343), ANAGRPMAX (347:344), NANAGRPID (351:348); ANAGRPID in Identify Namespace (95:92).
* **Persistence**: the group of each namespace, every controller's state of every group and the change counts survive `power_cycle`, and with NOR attached a restart on the same flash (one record, key `0x0031`: format byte, 32 groups, 8 x 4 states, 4 group change counts, the total; a record of another length or format, or with a group or state out of range, is ignored and everything starts optimized).  It is flushed 100 ms after a state or membership change, with the namespace table, and at a clean shutdown; a state set through a controller that has no NOR waits for the NOR controller's next periodic flush.  A state set by hand therefore stays set across a power cycle.  Pending change events (`due`) are not saved.
* **Not modelled:** automatic state changes (a controller that goes away leaves the others' states alone), dispersed namespaces, group changes, Transition timing.

## Other subsystem-wide behaviour (this round)
* **Flush** waits for every controller's earlier writes (a subsystem-wide "last program ends" time), not only its own.
* **Format NVM / Sanitize** hold off new I/O on every controller, wait until no controller has a command in flight, and invalidate every controller's write cache.  If a controller's Format is abandoned midway (its future dropped) the gate stays closed until a power cycle.
* **Streams**: the stream resources of a namespace and the write counts are the subsystem's; "Streams enabled" is per controller; releasing happens when the last controller turns them off or is reset.  **FDP**: one configuration for the subsystem.  **Zones**: zone state and the open / active counts were already shared; tested.
* **`Ssd::detach(self)`** removes the controller: its reservation registrations go as if each host had unregistered (a held reservation is released, other registrants are notified).  Namespace attachment stays.  A controller that is merely dropped is cleaned up the same way: it owns a `Presence` guard whose `Drop` removes its registrations (`RsvState::controller_gone`) and its presence bit, so `detach` is `drop` under another name.  A power cycle disarms the guard (it removes the controller itself, and the slot is claimed again by its replacement).  The guard holds the subsystem weakly, so it does not keep the subsystem alive through a power cycle.  Tests: `tests/drop_cleanup_tests.rs`, `registrations_of_a_controller_dropped_without_detach_are_removed`.
* **`Ssd::power_cycle_with(self, others)`** power cycles a subsystem with several controllers: pass every other controller; all come back in their slots with the same CNTLIDs, SMART counters (+1 power cycle) and saved features.  Plain `power_cycle` still panics if others exist.
* Not changed: Zone Descriptor Changed notices now exist (`docs/ZNS.md`), per-controller write buffers (kept: each has its own DRAM).


## Reachability logs (2.1+)

Log pages **1Ah** (Reachability Group) and **1Bh** (Reachability Association) are built from the ANA state: a reachability group is an ANA group (same id, members and
change count), and the controller has one association (id 1) of all the groups it lists; its state byte is 1 while any group is optimized or non-optimized on the
controller, 2 when none is.  Host API: `reach_groups()`, `reach_assocs()`.  Layouts (header: change count at 7:0, number of descriptors at 9:8; descriptors from byte 16 with
a 32-byte header and the id list behind it) are from memory and unverified; the reachability events and fabric-defined reachability are not modelled.
