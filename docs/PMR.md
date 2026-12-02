# Persistent Memory Region (cargo feature `pmr`, in `full` and `enterprise`)

Source `src/hw/pmr.rs` (file backing `src/hw/file_pmr.rs`), tests `tests/pmr_tests.rs` (11) and one in `tests/file_drive_tests.rs`.  **Every register layout and bit position
below is from memory of the NVMe specification and is unverified.**  Written and run on a PC against the simulator only.

## Registers (BAR0, E00h..E18h, below the doorbells at 1000h)

| Register | Offset | Value / behaviour |
|---|---|---|
| CAP.PMRS | bit 56 | 1 |
| PMRCAP | E00h | RDS, WDS = 1; BIR = 4 (BAR4); PMRTU = 0 (500 ms); PMRWBM = 2 ([`PMRWBM_READ`]); PMRTO = 1; CMSS = 0. Read only |
| PMRCTL | E04h | EN (bit 0). 0 -> 1 makes the region ready `PMR_READY_NS` (1 ms of virtual time) later; 1 -> 0 makes it not ready at once |
| PMRSTS | E08h | ERR = 0, NRDY (bit 8: set while not enabled or not ready yet), HSTS = 0 (healthy), CBAI (bit 12). Read only |
| PMREBS | E0Ch | PMRSZU = 1 (KiB), RBB = 0, PMRWBZ = 0 (no elasticity buffer reported). Read only |
| PMRSWTP | E10h | PMRSWTU = 2 (MB/s), PMRSWTV = `PMR_MBPS` (2000). Read only |
| PMRMSCL / PMRMSCU | E14h / E18h | CMSE (bit 1), CBA: where the host mapped BAR4.  CMSE with an unusable CBA (zero, overlapping host memory or device DRAM) sets CBAI |

A controller reset clears PMRCTL, PMRMSC and PMRSTS (the host enables the region again) and **keeps the contents**.

## Host access

BAR4 (`pcie`): config space 20h / 24h, 64-bit prefetchable, `PMR_SIZE` = 128 KiB, default `BAR4_DEFAULT`, the usual all-ones sizing protocol.  Memory reads and
writes of 1, 2, 4 or 8 bytes through `pcie_mem_read` / `pcie_mem_write`; they need memory space enabled, PMRCTL.EN and the region ready, otherwise they are
Unsupported Requests.  CMSE does not gate them (as for the CMB).  `pmr_write` / `pmr_read` skip the PCIe checks.  `pmr_enable(cba)` writes PMRMSC and PMRCTL.

## What persistent means

* The contents survive a controller reset, an NVM subsystem reset, `Ssd::power_cycle` and (with a backing) the process.
* **Write barrier** (PMRWBM = 2): *a memory read of any PMR location* makes every earlier write persistent; `pmr_flush()` and the shell's `pmr flush` do the same.
* By default (`pmr_set_lossy(false)`) every write is durable at once, so a power cut loses nothing.
* With `pmr_set_lossy(true)` the region keeps an undo log of writes since the last barrier (`UNDO_MAX` = 256 entries of up to `UNDO_BYTES` = 64 old bytes each, in a ring allocated with the region: a lossy write allocates nothing; a longer `pmr_write` takes one entry per 64 bytes).  A **power loss** rolls them back, newest first:
  `Ssd::power_cycle`, and an abrupt NSSR (the shell's `pf`).  A controller reset alone does not.  When the log is full the oldest write becomes durable (as if
  an elasticity buffer had overflowed).  Turning the option off makes the pending writes durable.
* `pmr_stats()`: BAR reads and writes, barriers that made something durable, writes and bytes lost, backing errors.

## File backing

`PmrBacking` (`load`, `store(off, data)`).  `PmrFile` (`file_pmr.rs`, features `pmr` + `file-media`) keeps exactly `PMR_SIZE` bytes; an image of another size is refused.
It is loaded when attached and written through whenever bytes become durable, so with the lossy option the file holds the persistent bytes only.  `open_drive` attaches
`pmr.img` of a drive directory.  The backing follows the region through `power_cycle`.  A failed store is counted (`backing_errors`) and the bytes stay in memory.
`ssd-dump pmr FILE [--data]` reads it (size check, nonzero byte count, runs of nonzero bytes; `ssd-dump dir DIR` includes it, or `{"absent": true}` when there is no `pmr.img`).  The file holds only durable bytes, so writes of a lossy region that were not flushed are not in it.

## Not modelled

* PMR as a DMA target for command data: RDS / WDS are advertised, but a PRP or data pointer in the PMR is not in the controller's address map (the CMB has this; see `docs/CMB.md`).
* The elasticity buffer, PMRSTS.HSTS other than healthy and ERR other than 0, the other PMRWBM mechanisms, CMSS, timing of BAR accesses (PMRSWTP is only reported).
* A power loss in the middle of a *single* write: each write is all or nothing.
* A PMR for each controller of a multi-controller subsystem is separate per controller (it lives in the controller, not in the subsystem).

With the PCIem transport (`docs/PCIEM.md`) BAR4 is created and routed like BAR0 (`pciem::bars()`).
