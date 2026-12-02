# Controller registers

`src/controller/regs.rs`. The PCIe BAR0 register file of an NVMe controller: CAP, VS, INTMS / INTMC, CC, CSTS, NSSR, AQA / ASQ / ACQ
and the doorbells, with the state machines behind them (enable, reset, shutdown, subsystem reset).

**What this is and is not.** Everything else in the crate is driven through Rust calls (`admin`, `submit`, ...), not
through queue memory, and that does not change. The registers are the *control plane*: they gate those calls, and
they are accessed with `Ssd::reg_read32/64` and `reg_write32/64`. Nothing here is real MMIO, and the admin queue
memory named by ASQ / ACQ is validated but never read or written. The register layouts are written from memory of the
specification, not checked against it.

## Registers

| Offset | Register | Behaviour |
|---|---|---|
| 00h | CAP | MQES = `QUEUE_DEPTH - 1`, CQR = 1, TO = 1 (500 ms), DSTRD = 0, NSSRS = 1, CSS bit 37 (NVM) and, from 2.0, bit 43 (I/O command sets), MPSMIN = MPSMAX = 0 (4 KiB). CMBS (with `cmb`) and PMRS (with `pmr`) set; no boot partitions, CRMS. Read only. |
| 08h | VS | 1.4: `00010400h`, 2.0 ... 2.4: `00020000h` ... `00020400h` (same as Identify VER). |
| 0Ch / 10h | INTMS / INTMC | Mask set / clear for vectors 0-31. A masked vector **holds back I/O completions** of the queues that use it until it is cleared (or the controller is reset). Admin completions are never masked. |
| 14h | CC | EN, CSS (0 or 6; 6 only from 2.0), MPS (must be 0), AMS (must be 0), SHN, IOSQES (must be 6), IOCQES (must be 4). |
| 1Ch | CSTS | RDY, CFS, SHST (0 normal, 1 occurring, 2 complete), NSSRO (write 1 to clear). |
| 20h | NSSR | `4E564D45h` ("NVMe") = NVM Subsystem Reset. Other values do nothing. |
| 24h | AQA | Admin queue sizes (0's based). Writable only while CC.EN = 0. |
| 28h / 30h | ASQ / ACQ | Admin queue base addresses; same rule. |
| 1000h + | Doorbells (DSTRD = 0) | SQ y tail at 1000h + 8y, CQ y head at 1004h + 8y. Checked, nothing else (see below). |
| E00h - E18h | PMRCAP, PMRCTL, PMRSTS, PMREBS, PMRSWTP, PMRMSCL, PMRMSCU | the Persistent Memory Region (`docs/PMR.md`); 0 without the `pmr` feature |
| other | CMBLOC, BPINFO, ... | Read as 0, writes ignored. Unaligned reads give 0. |

## Bring-up, reset and shutdown

* **Enable** (EN 0 to 1). CC / AQA / ASQ / ACQ are validated: CSS must be 0 (or 6 from 2.0), MPS and AMS 0, each admin
  queue at least 2 entries, ASQ and ACQ non-zero, 4 KiB aligned and inside host memory. Anything else sets **CSTS.CFS**
  and the controller never becomes ready. Otherwise **RDY rises `CTRL_READY_NS` (20 ms) later**. Until then the host API
  refuses commands (`HostError::NotReady`; `Ssd::admin` returns an Internal Error completion without queueing).
* **Disable** (EN 1 to 0) is a **controller reset**. Commands already running finish, parked Asynchronous Event
  Requests are completed with *Command Abort Requested*, then I/O queues are deleted (the host must create them
  again), features return to their defaults (saved ones are applied again when NOR is attached), vendor features return to
  their defaults, queued and masked asynchronous events are dropped, INTMS clears, the Timestamp counter restarts from 0,
  and held completions are delivered. RDY falls after `CTRL_RESET_NS` (5 ms) and CFS clears. **Media, namespaces, SMART,
  logs and the write cache contents are kept.** A disable of a controller that never became ready (bad enable values) resets at
  once.
* **Shutdown** (CC.SHN = 1 normal, 2 abrupt). SHST = 1, running commands finish, the write cache drains to NAND, a clean
  shutdown mark is stored in NOR when attached, SHST = 2. Commands are refused afterwards. A **power cycle that follows a
  completed shutdown is not counted as an unsafe shutdown**; enabling the controller again clears that.
* **NVM Subsystem Reset** (write the magic to NSSR) is a controller reset that also clears CC and sets CSTS.NSSRO.
  There is only one controller in the subsystem, so nothing else is reset.
* **CSS = 0** (NVM command set only, 2.0+): the namespaces of the other command sets (Compute, Subsystem Local Memory, KV, ZNS)
  are not active (Identify refuses them and they leave the active list).
* **Queue entry sizes**. Create I/O CQ / SQ fail with Invalid Field unless CC.IOSQES = 6 and CC.IOCQES = 4.

## Doorbells

A write to a queue that does not exist, or a value at or beyond the queue size (admin queues: the AQA size), raises an
Error event (info 0 *Invalid Doorbell Register*, info 1 *Invalid Doorbell Write Value*, log page 01h) and counts in
`regs.bad_doorbells()`. A valid doorbell does nothing: commands are submitted through the Rust API, which is what rings
the (virtual) doorbell.

## Power-on state

`Ssd::new()` starts **already enabled and ready** (CC.EN = 1, CSS = 6 / 0, RDY = 1, queue pair 1 present) as if boot
firmware had brought the controller up, so the rest of the crate and its tests need no bring-up. `Ssd::hold_in_reset()`
gives the real power-on state: disabled, no queues, everything refused. Host helpers (async, polling CSTS every 1 ms with the
CAP.TO limit): `ctrl_enable(entries, asq, acq)`, `ctrl_disable()`, `ctrl_shutdown(normal)`, `ctrl_subsystem_reset()`;
errors `RegError::Fatal` (CFS) and `RegError::Timeout`.

## Gaps

* No MMIO or PCIe: no BAR, no MSI-X table, no INTx, no doorbell stride other than 4 bytes, no boot partitions,
  no CRTO, no CC.CRIME.
* Admin queue memory (ASQ / ACQ) is checked, not used. The submission queues and completion queues of the I/O
  queues are not modelled either (see `docs/NVME.md`).
* Firmware activation "at the next controller reset" is not hooked to a CC.EN reset (it is still applied by a power cycle).
* Held completions (INTMS) are delivered in submission order when released; real controllers coalesce interrupts, not completion
  queue entries, so on hardware the entries would be in the queue already and only the interrupt would wait.
* A reset does not abort commands: it waits for them (the real specification lets the controller abort).
* CAP.TO, the enable and reset times are modelled constants.

Tests: `tests/regs_tests.rs`.
