# Computational command sets: Computational Programs (CSI 04h) and Subsystem Local Memory (CSI 03h)

Implemented from the **revision 1.3** specifications (ratified 2026-07-31):

* NVM Express Computational Programs Command Set Specification 1.2
  <https://nvmexpress.org/wp-content/uploads/NVM-Express-Computational-Programs-Command-Set-Specification-Revision-1.3-Ratified-2026.07.31.pdf>
* NVM Express Subsystem Local Memory Command Set Specification 1.2
  <https://nvmexpress.org/wp-content/uploads/NVM-Express-Subsystem-Local-Memory-Command-Set-Specification-Revision-1.3-Ratified-2026.07.31.pdf>

Both command sets exist only when the controller claims **NVMe 2.0 or later**
(command set identifiers and the I/O command set model arrive in 2.0).  With
`NvmeVersion::V1_4` none of this is visible: NN = 1, the new admin opcodes are
Invalid Opcode, the new log pages are Invalid Log Page.

Code: `src/cmdset/cs/compute.rs` (state, commands, wire formats, host API), `src/cmdset/cs/ebpf.rs`
(the eBPF verifier and interpreter, `docs/EBPF.md`), `tests/compute_tests.rs` (29 tests).

## 1. What the controller exposes

| NSID | CSI | What |
|---|---|---|
| 1 | 00h NVM | the SSD (unchanged) |
| 2 | 04h Computational Programs | the *compute namespace*: programs, activation, range sets, Execute Program |
| 3 | 03h Subsystem Local Memory | `SLM_SIZE` = 256 KiB of byte-addressable memory the programs work on |

Discovery: Identify CNS 02h (active NSIDs: 1, 2, 3), **CNS 07h** (active NSIDs of
one command set, CSI in CDW11), CNS 03h (NGUID `SSDEMU-NS<n>` + CSI descriptor),
**CNS 05h** per command set (CP: MAXACT, MAXMEMRS, MRSG, MAXMEMR, MAXPB, LPG; SLM:
NSZE, NF, NOWG, MCMCL, MCMSSRL, MCMSRC and LBA-format-like descriptor 0),
**CNS 06h** per command set (version descriptor 1.3.0).  Identify Namespace
(CNS 00h) is for the NVM namespace only; for NSID 2/3 it returns Invalid
Namespace or Format.  Commands Supported and Effects (LID 05h) is per command set
(CSI in CDW14 bits 31:24; unknown CSI -> Invalid Field).

## 2. Commands

| Command | Opcode | Notes |
|---|---|---|
| **Load Program** (admin) | 85h | PIND, PTYPE, PIT/PID, PSIZE, NUMB/LOFF pieces (granularity 4 B, `LPG`=2). SEL=1 unloads one program or (PIND FFFFh) all downloaded ones |
| **Program Activation Management** (admin) | 88h | SEL 0 deactivate / 1 activate; PIND FFFFh = all (deactivate only) |
| **Memory Range Set Management** (admin) | 89h | SEL 0 create (NUMR 1..128 descriptors in the data buffer; the new RSID is returned in DW0), SEL 1 delete (RSID or FFFFh) |
| **Execute Program** (I/O, NSID 2) | 01h | RSID, PIND, NUMR, DLEN, CPARAM1/2; data buffer = NUMR range descriptors + program data; 64-bit return value in CQE DW0-1 |
| **Memory Read / Write / Fill / Copy** (I/O, NSID 3) | 02h / 05h / 04h / 01h | SB, byte length; Fill clears to zero; Copy gathers up to 16 source ranges (descriptor format 4) to a destination |
| Log **Host Addressable Namespaces** | 85h | the namespaces the host addresses with memory commands (section 6, item 5b) |
| Log **Program List** | 82h | one 64-byte descriptor per program index (PEOCC, ACT, PIT, PID) |
| Log **Downloadable Program Types** | 83h | one type: 01h eBPF (`docs/EBPF.md`) |
| Log **Memory Range Set List** | 84h | set 0 always present; RIO (CDW10 bit 8) returns identifiers only |

Status codes are the command-set specific ones (SCT 1, 8Ah..9Bh and 83h/85h/87h/88h);
the full list with their uses is the `NvmeStatus` constants in `src/controller/nvme.rs`.
Errors are validated in the order: Sanitize in progress, namespace, indexes /
types, sizes, buffer, then state (in use, not activated, ...).

## 3. Programs

* Indexes `0..CP_MAX_PROGRAMS` (8).  **0..3 are device-defined**, always present
  (PEOCC = 2), initially inactive, and cannot be loaded over or unloaded:
  `0` CRC-32 (IEEE) of the mapped bytes, `1` count of bytes equal to CPARAM1,
  `2` fill the ranges with the byte CPARAM1 (returns the byte count), `3` sum of
  the little-endian dwords (64-bit accumulator).
* **The device-defined programs are a registry** (`src/cmdset/cs/device/`): one module per program, each exporting a `DeviceProgram`
  (`name`, `about`, `run(mem, args) -> Result<u64, SlmFault>`), listed in `device::REGISTRY`, whose order is the program index and whose
  length is `CP_DEVICE_PROGRAMS`.  To add a built-in function: write its module (it gets a `DeviceMem`, the Execute's ranges end to end:
  byte access through `Mem`, `for_each_piece`, `fill`; and `DeviceArgs`: CPARAM1, CPARAM2, the program data) and append it to the registry.
  The Program List, Execute, the shell (`compute`, a program named by its `name`) and the downloadable slots after them follow.  Append
  only: an index is what hosts call a program by (`DP_*` are checked against the registry at compile time).
* **4..7 are downloadable** (with the four built-ins above; the slots after the registry): type **01h = eBPF** (`docs/EBPF.md`, feature `cs-ebpf`) and type **F0h = WebAssembly** (vendor specific; `docs/WASM.md`, feature `cs-wasm`: wasmi, with a WASI subset).
  Images are verified when the last piece arrives (opcodes, registers, jump
  targets, helpers); a bad image is rejected with Invalid Program Data and the
  index is empty again.  On entry R1 points at the context: memory pointer and
  length, program-data pointer and length, CPARAM1, CPARAM2.
* At most `CP_MAX_ACTIVE` (4) programs are active (Max Programs Activated, 93h).
  A program that is active or running cannot be reloaded, unloaded or (while
  running) deactivated (Program In Use, 99h); a range set used by a running
  program cannot be deleted (95h).
* An Execute whose program faults (access outside the ranges or the program
  data, falling off the end) or exceeds `CP_MAX_STEPS` (2,000,000) completes with
  **Internal Error**; effects it already had on the memory remain.

## 4. The compute engine

A program runs when its Execute is dispatched: its effects are on the memory at
once, and the worker that took the command is free again.  Its completion joins
**one queue for the whole subsystem** (every controller shares it), in the order
the arbitration of the submission queues gives:
- urgent queues first;
- then weighted round robin over the high, medium and low classes;
- within a class, the queues take turns, one program each;
- a queue's own programs stay in order.

`cs_task` posts completions from the head.  Abort takes a queued Execute out and
completes it with Command Abort Requested at once.  Steps are counted (device-defined
programs count one step per dword plus 8); nothing takes modelled time.

`Ssd::cs_hold_engine(true)` holds the queue: Executes still run, but their completions wait.
`Ssd::cs_queue()` lists the queue in posting order, and the shell's `compute queue`
shows it.  Tests use the two to stack commands and check the arbitration.

## 5. Persistence

Programs, activation, range sets and SLM contents are volatile: a **power cycle
clears all of it** (`Ssd::power_cycle`).  A **Sanitize** deletes downloaded
programs and zeroes the SLM; range sets and device-defined programs (and their
activation) are unaffected.  Every computational command is refused with
Sanitize In Progress while a sanitize runs.

## 6. Assumptions I made (the specifications leave them open or I could not confirm them)

1. NSIDs 2 and 3 and their fixed roles (2.0+; NN = 16, NSIDs 4..=16 are the Namespace Management pool).  CP logs accept NSID 2
   or 0 / FFFFFFFFh and reject others.
2. The *number* of programs, limits, granularity and the four device-defined
   programs are this emulator's own choices (the specification only defines the
   mechanism).  CNS 05h MAXPB is in MiB, so the real 16 KiB program limit is
   reported as 1 MiB; the real limit is enforced by Program Too Big.
3. NUMD in the new log headers is the total dword count of the page.
4. "Program effects visible at dispatch, not at completion" (section 4).
5. Memory Copy supports descriptor formats 2h (logical blocks of an NVM namespace), 3h (the same with 40-byte descriptors, with `pi`; their PI fields are not used) and 4h (bytes of the memory), reported in the Identify Controller's CDFS (bytes 535:534).  A host enables each in Host Behavior Support CDFE (bytes 5:4) before use (`slm_enable_copy_formats()`); a format that is not enabled is Invalid Field.  Source checks per SLM 1.2: the memory itself as a 2h/3h source is Incompatible Namespace or Format; 0, FFFFFFFFh or an absent NSID is Invalid Field; a namespace of the other kind is Invalid Namespace or Format.  Every copy is inside the subsystem, so Fast Copy Only is always met.  Namespace Not Reachable (88h) never arises: the one reachability association holds every namespace.
5b. **Host Addressable Namespaces log (E5h, vendor specific)**: dword 0 = the page's dwords; from byte 32, one 32-byte entry per namespace the host reads and writes directly (here the SLM namespace): NSID (3:0), CSI (4), flags (5, bit 0 = Memory Read / Write / Fill / Copy accepted), size in bytes (15:8), copy formats supported (17:16).  **This log is not in Computational Programs 1.2**: it is this drive's own, so it sits in the vendor specific range; the layout is our own and is listed in Supported Log Pages and scoped to the compute namespace like 82h-84h.  Host API `cp_host_addressable()`.
6. Memory Fill writes zeros (CDW13 is reserved).  Read, Write and Fill longer than `SLM_MAX_XFER` fail with Command Size Limit Exceeded, as a Copy does.  Flush on NSID 3 succeeds and does nothing; reservations cover the memory commands (Memory Read reads, the others write); Format NVM takes format index 0 only and zeroes the memory; Namespace Management neither creates (CSI 03h) nor deletes the memory namespace (Invalid Field; "all" leaves it).  SLM Identify Controller reports SLM 1.2 (`SLM_SPEC_VERSION`), Computational Programs 1.2.
7. Loading a program piece with offset 0 restarts the download of that index.

## 7. Not implemented

Copy descriptor formats other than 4 (only the supported-formats field and the format check exist), program types other than 01h (eBPF, `docs/EBPF.md`),
Abort of an SLM command (they take microseconds: a 64 KiB transfer is about 10 us on the SLM timeline, so Abort answers "not aborted"),
earlier (pre-1.3) revisions of either specification.

## 7b. Asynchronous Execute, Abort, command set enabling and reachability

* **Asynchronous completion.**  An Execute no longer holds a worker while its program is "on the engine".  The program runs when the command is dispatched (its
  effects are on the memory then, as before), the command is *parked* with its completion time (`Parked` in `compute.rs`), and the worker is free for the next
  command.  `cs_task` posts the completions in the order the engine finishes them.  So `SSD_NUM_CTX` or more long programs no longer starve NVM I/O, and
  commands that wait for the single engine are all in flight at once.  The parked command still counts in the in-flight totals, so Sanitize, Format and
  reset wait for it.
* **Abort of Execute.**  Abort (admin 0Ch) of an Execute that has not completed (running on the engine or queued behind it) completes it at once with Command Abort
  Requested (SCT 0, SC 07h) and answers "aborted" (DW0 bit 0 = 0).  The program's effects on the memory **stay**: it ran when it was dispatched, and
  there is no undo (a program that faulted or hit the step limit leaves its effects the same way).  If it was the last program booked on the engine, the engine is
  given back (busy-until returns to when the aborted program would have started); otherwise the time stays booked.  A command that already completed, or does not
  exist, is "not aborted".  An Execute still in its data transfer (before it is parked) is not aborted.
* **I/O command set profile (FID 19h) and CNS 1Ch.**  CNS 1Ch lists the combinations, FID 19h chooses one by index (CDW11 bits 8:0; an index the build does not have is Invalid
  Field).  Combination 0 is every command set of the build (default); 1 is the same without the computational sets (when the build has them); the last is NVM
  alone.  The choice takes effect **at once** (a real controller applies it at the next enable; this is a deviation): command sets that are left out have no active
  namespaces, are missing from every active list, and I/O commands to their namespaces complete with Invalid Namespace or Format.  CC.CSS = 0 (NVM only) works the same way and
  both must allow a command set for it to be active.  A controller reset puts the profile back to 0.
* **Reachability logs 1Ah / 1Bh** (NVMe 2.1+, `docs/ANA.md`): reachability groups are the ANA groups, with one association that holds all the groups this controller
  can reach.  Wire layouts are from memory and unverified.

## 7a. Counters and the shell
`Ssd::cs_stats()` returns `CsStats`: Execute commands that ran a program and how many faulted, steps and compute-engine time, and the SLM reads / writes / fills / copies
and bytes moved (commands refused before they ran are not counted).  They are since power-on and are not cleared by Sanitize.  The shell command `compute` prints the program
table (kind, type, size, active / running), the range sets, and these counters.

Behaviour checked with NSIDs 2 and 3 (`tests/compute_tests.rs`): NVM, KV and zoned commands, Format NVM, Identify Namespace (CNS 00h) give Invalid Namespace or Format;
Namespace Attachment / Management refuse them (Invalid Field); failed commands are put in the error log like any other; a Sanitize that starts while a program runs completes
cleanly and leaves no use count behind.

## 8. Host API (`impl Ssd`)

```text
cp_load_program(pind, ptype, puid, &image)   cp_unload_program(pind|FFFF)
cp_activate(pind)  cp_deactivate(pind|FFFF)  cp_load_piece(raw piece)
cp_create_range_set(&[(sb,len)])  cp_create_range_set_raw(&[MemRange])  cp_delete_range_set(rsid|FFFF)
cp_execute(pind, RangeSel::{Set|Ranges|Descs}, program_data, cparam1, cparam2) -> Result<u64, NvmeStatus>
slm_write / slm_read / slm_fill / slm_fill_pattern / slm_copy / slm_copy_fmt   cs_stats()
cp_program_list / cp_program_types / cp_range_set_list(rio) / commands_effects_csi(csi)
cp_identify_namespace / slm_identify_namespace / cs_spec_version / identify_io_ns_list(csi, after) / identify_csi
Ssd::build_exec_buffer + execute_cmd(qid, Op::Execute, NSID_COMPUTE, exec_cdw(..), buf)   (concurrent use)
```
`cp_execute` and the `slm_*` helpers share one scratch buffer: one call at a time;
for concurrent commands build separate buffers and use `execute_cmd`.

## 7c. Several controllers, and arbitration of Execute across queues
* **One compute subsystem.**  Programs, range sets, activation, the SLM and the compute engine's timeline are in `Subsystem` (`cs`), so the compute and SLM namespaces are the same through every controller of the subsystem: a program loaded through one controller runs through another, and the SLM is one memory.  The engine is one: two controllers' Execute commands queue behind each other.  Each controller's `cs_task` posts the completions of its own commands (a `Parked` entry carries the controller it came through); Abort finds only the commands of the controller that receives it.  The convenience host buffer (`cp_execute` and the `slm_*` calls) is shared too: one call at a time, as before.
* **Arbitration.**  Programs still run (their effects reach the memory) at dispatch, in the order the queue arbiter (`docs/ARBITRATION.md`) took the commands, but the **times** on the engine are decided again whenever a program is added or aborted (`cs_reschedule`): the programs that have not started are put in the order of the submission-queue arbitration — urgent queues first; in weighted round robin `HPW+1 : MPW+1 : LPW+1` programs of the high, medium and low classes per round (weights taken from the controller the command came through, when it was dispatched); queues of one class take turns, one program each, going on after the queue that started last; a queue's own programs stay in order.  In round robin mode (CC.AMS = 0) every queue is one class.  So a queue with a long backlog no longer makes the others wait for all of it.  An aborted program that had not started gives its time to the ones behind it.  What is not modelled: the effects on the memory follow the dispatch order, not the order the engine runs them (so two programs from different queues that touch the same SLM bytes see each other in dispatch order, whatever the completion order); the arbitration burst is not applied to the engine; the weighted round robin state is not kept from one reschedule to the next (each starts with the high class); from memory, unchecked: the specification does not define arbitration of the compute engine at all, this is the crate's own reading.
* Tests: `execute_commands_of_different_queues_take_turns_on_the_engine`, `weighted_round_robin_puts_a_high_priority_queue_ahead_of_a_low_one_and_urgent_first`, `an_aborted_execute_that_has_not_started_gives_its_time_to_the_others`, `shared::the_compute_and_slm_namespaces_are_one_for_all_controllers` (`tests/compute_tests.rs`).

**Compute namespace (CP 1.2).**  Flush on NSID 2 succeeds and does nothing (section 2.2); reservations cover it, Execute Program counting
as a write (Figure 15); Namespace Management neither creates (CSI 04h) nor deletes it (section 4.1.7), and "delete all" leaves it;
Format NVM to it is Invalid Namespace or Format (section 4.1.2).  Sanitize Namespace of NSID 2 deletes the downloaded programs and
keeps range sets and the device programs' activation (section 5.1); of NSID 3 it zeroes the memory.
