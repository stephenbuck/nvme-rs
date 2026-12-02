# Boot Partitions (feature `bootpart`, off by default)

**Implemented, behind the Cargo feature `bootpart`** (`src/firmware/bootpart.rs`, tests `tests/bootpart_tests.rs`: 7 tests, host side only).  The module doc has the
register table and the behaviour.  Summary of the decisions taken for the open questions below: images in RAM (lost at power-off), opaque and not measured by the
root of trust, no write protection.  Not in the `full` / `enterprise` profiles because it changes CAP, the Firmware Commit rules and log page 15h; add it with
`--features bootpart`.  The read DMA is a synchronous copy into the model's host memory with a modelled completion time (BRS 1 then 2), so no DMA engine
runs with CC.EN = 0; a real PCIe board needs the copy to be a bus-master write (and the bus-master check).  Register layout, field positions and commit
actions 6 / 7 are from memory and unchecked.  The investigation notes follow (the "What this crate has today" list describes the build without the feature).

# Investigation notes

**Everything below about registers, bit positions and commands is from memory of the NVM Express Base Specification (Boot Partitions
section, 2.0 era) and has not been checked against it.**  No host driver (Linux `nvme` has no boot partition support; SPDK / UEFI firmware do) has been tried.

## What it is

Two small, read-only-to-the-host, firmware-managed partitions (BP0 / BP1) the host can read **before the controller is enabled and without any
queue**, to fetch a boot image (e.g. UEFI) from the drive.  There is no namespace, no LBA and no I/O command.  Access is through three registers
and a host buffer:

| Offset | Register | Fields (from memory) |
|---|---|---|
| CAP bit 45 | BPS | Boot Partition Support |
| 40h | BPINFO | BPSZ (partition size, 128 KiB units), BRS (read status: none / in progress / complete / error), ABPID (active partition), RWS? |
| 44h | BPRSEL | BPRSZ (read size, 4 KiB units), BPROF (offset, 4 KiB units), BPID (partition to read) |
| 48h | BPMBL | BMBBA (host buffer base address, 4 KiB aligned) |

Flow: host writes BPMBL, then BPRSEL (that write starts the read); the controller DMA-writes `BPRSZ * 4 KiB` bytes to the buffer, then sets BPINFO.BRS to
complete (or error).  The host polls BPINFO.  It works with CC.EN = 0, and the transfer is a controller-to-host DMA.  Host writing BPRSEL while a read
is running is ignored or an error (unclear).

Writing the partitions is by admin command (all gated by "Boot Partition" support), not by registers:

* **Firmware Image Download** (11h) with the image, then **Firmware Commit** (10h) with commit action 6 (*replace boot partition*, BPID in CDW10 bit 31) or
  7 (*mark active*).  The partition image is a separate image from the controller firmware.
* **Get Log Page 15h** (Boot Partition): header with LID, BPSZ, ABPID, then a 16 byte-ish "partition write status" and a hash of each partition.
* **Set Features** *Boot Partition Write Protection* (FID 21h in some revisions - the number is not something I am confident of): none / write-protect until reset / permanent.
* Identify Controller BPSZ? (unsure) and the *Boot Partition Write Protection* capabilities (RPMBS-style bits - unsure).

## What this crate has today

* `CAP.BPS` is 0.  `BPINFO` / `BPRSEL` / `BPMBL` read as 0 and writes are ignored (`regs.rs`, the `_ => 0` arm of `reg_read32`).
* Log 15h exists as a stub: it returns LID and zeros (`logpages.rs`, "No boot partition").
* Firmware Commit (`fwupdate.rs`) handles actions 0-3 (store, replace, activate) and has no action 6 / 7 and no BPID bit.
* Not to be confused with **`firmware/boot.rs`**: that is the *controller's own* secure boot (ROM, signed images, fallback slot).  It could be the natural home for
  the "image stored in NOR" part, but is a different thing.

## What it would take (estimate)

| Piece | Where | Size / notes |
|---|---|---|
| Cargo feature `bootpart`, CAP.BPS, Identify / optional.rs gating | `Cargo.toml`, `optional.rs`, `regs.rs` | small |
| Storage: two images of `BP_SIZE` (128 KiB per unit, say 1 unit) - in NOR if attached (`nor.rs`), otherwise RAM; survive controller reset, not power loss unless NOR | new `src/firmware/bootpart.rs` | ~150 lines |
| BPINFO / BPRSEL / BPMBL registers; the read DMA to host memory with CC.EN = 0 (needs the DMA engine usable without queues, bus mastering check, link-down error -> BRS = error) | `regs.rs`, `dma_*` | ~120 lines; the DMA path before enable is the new part |
| Firmware Commit actions 6 / 7 and BPID; Download into the partition buffer (size and offset checks, "Firmware Overlapping Range", bad image) | `fwupdate.rs` | ~100 lines |
| Log 15h with real contents, write-status and hashes; Set / Get Features for write protection | `logpages.rs`, `featmisc.rs` | ~80 lines |
| Effects log / Identify bits; reset behaviour (what a controller reset, NSSR and FLR do to a read in flight) | `nvme.rs` | small |
| Tests (read while disabled, partial reads / offsets, read error with bus master off, write then read-back, active switch, write protect) and docs | `tests/bootpart_tests.rs` | ~12 tests |

Total about 500-600 lines.  The risky parts are (a) the register and field layout, which I cannot verify here, and (b) running a DMA with CC.EN = 0 (today all
DMA is initiated from command processing).

## Open questions before building

1. Where should the images live: RAM only (fast, volatile) or NOR when attached (persistent, ties into `nor.rs` and the secure boot's slots)?
2. Is write protection (a newer, optional part) wanted, or only the read path?
3. Should the images be covered by the root of trust (signed, measured via `rot`), or stay opaque host data?
