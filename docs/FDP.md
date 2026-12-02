# Flexible Data Placement (implemented)

Cargo feature `fdp` (compiled out without it: module, state, write routing and namespace-create parsing; the FTL write points stay but are idle).  Tests: `tests/fdp_tests.rs` (11).  Measured on the hot / cold test: garbage collection moved 2200 pages without placement and 0 with it (config 0 and config 1).

Flexible Data Placement (TP4146, NVMe 2.1): the host steers writes into **reclaim units** so data of similar lifetime shares
flash blocks and garbage collection has little to copy.

Layouts used here come from the Linux kernel FDP patch (`nvme.h`), libnvme and the SPDK header (config descriptor, RUH
status, statistics, events, FID / LID / opcode numbers, placement-handle list in Namespace Management Create at 392 / 512);
none is checked against the specification text.  Where those sources did not say, the choice is marked **(assumed)**.

**Model**
* One Endurance Group (id 1).  Two configurations (Get Log Page 20h): 0 = 2 reclaim groups (one per NAND channel), 4 reclaim
  unit handles, initially isolated; 1 = 1 reclaim group, 2 handles, persistently isolated.  RGIF 1 / 0.
* A **reclaim unit** is one block on each die of its reclaim group (nominal size = dies x pages-per-block x 4 KiB).  Each
  handle keeps one open block per die (`Ftl::wp_ruh`); a write with a placement identifier goes to its handle and reclaim group,
  round robin over the group's dies.  Garbage collection is *initially isolated* (survivors share the common GC stream) or
  *persistently isolated* (survivors stay in their handle's own stream).
* **Feature 1Dh** (FDP: FDPE bit 0, FDPCIDX bits 15:8, ENDGID bits 31:16) can change only while no namespace exists.
  **Feature 1Eh** (FDP Events: PHNDL CDW11 15:0, NOET 23:16, FDPEE CDW12 bit 0, event type list in the data buffer) selects the
  events a namespace's handle reports.  Events: host 00h RU not written to capacity, 01h RU time limit exceeded (never raised),
  02h controller reset modified RUH (never raised), 03h invalid placement identifier; controller 80h media reallocated
  (never raised), 81h implicitly modified RUH (raised when a reclaim unit fills and the handle moves on).
* Writes: CDW12 DTYPE (bits 23:20) = 2, placement identifier in CDW13 bits 31:16 = (RG << (16 - RGIF)) | placement handle.
  DTYPE 0 uses placement handle 0 and any group.  An invalid identifier is not an error: handle 0 is used and event 03h logged.
  With FDP enabled the Streams directive is off (DTYPE 1 is Invalid Field); with FDP off DTYPE 2 is Invalid Field.
* **Namespace Management Create** with FDP enabled: NPHNDLS (u16 at 392, 0 = all handles) and PHNDL[] (u16 at 512) list the
  handles (RUH ids) the namespace may use; placement handle *n* of the namespace is entry *n*.  ENDGID may be 0 or 1.
* **I/O Management Receive** (opcode 12h, MO 01h Reclaim Unit Handle Status): header 14 reserved bytes + NRUHSD u16, then
  32-byte descriptors {PID u16, RUHID u16, EARUTR u32, RUAMW u64, 16 reserved} per (placement handle, reclaim group); RUAMW =
  blocks left in the reclaim unit.  **I/O Management Send** (opcode 1Dh, MO 01h Reclaim Unit Handle Update): the data is a
  list of placement identifiers, count = MOS bits 31:16 plus 1 **(assumed)**; each named handle/group closes its open blocks.
* Logs (LSI = Endurance Group id, in CDW11 bits 31:16): 20h configurations, 21h reclaim unit handle usage, 22h statistics
  (HBMW, MBMW, MBE as 128-bit byte counts), 23h events (LSP bit 0: 1 = host events, 0 = controller events; 16 kept, oldest dropped).

**Not modelled**: reclaim unit time limits, namespace deallocation hints beyond Dataset Management, FDP in Copy, saved
(non-volatile) feature values (the enable and the configuration survive a controller reset but not a power cycle), per-handle
endurance, Async Event notices for FDP events, the 2.1 "namespace in several groups" forms.


## Sources and caveats

Layouts and numbers are from the Linux kernel FDP patch, libnvme man pages and the SPDK header (found on the web), not the specification: FID 1Dh / 1Eh, LIDs 20h-23h, opcode 12h, CTRATT bit 19, DTYPE 2, the config descriptor, RUH status, statistics and event layouts, and Namespace Management Create NPHNDLS / PHNDL at 392 / 512.  Assumed: FDPA bit positions, I/O Management Send opcode 1Dh and its count in MOS, the usage-attribute log fields, the event log header, Get Features 1Eh data format.  Not wired through the TCP / RDMA / PCIem command decoders (host API and the in-process queues only).  The FDP enable and configuration are not persistent across a power cycle.

The earlier investigation notes (mapping ideas, risks) are superseded by this file.
