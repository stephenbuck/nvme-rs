# Panic record

What the firmware leaves behind when it panics, and what the next boot does with it.  Code: `src/features/panicrec.rs`; tests: `tests/panic_tests.rs` (7 tests).

**Tested only against the simulated NOR chip** (`SimNor`, with power-cut injection).  Not tried in a real hard fault, stack overflow, interrupt context, or with a flash controller busy with another operation.

## Before this

Both board crates use `panic-probe` (`print-defmt`): the message goes over RTT to an attached probe and the core halts.  Without a probe, or after a watchdog reset, nothing is left.  The text log ring (`logring.rs`) is RAM only.

## The record

At most `PANIC_REC_MAX` (1024) bytes, little endian, padded to the flash write size: a 32 byte header (magic `PNC1`, total length, version, a reserved byte that must be 0, CRC-32 over everything after the CRC field, uptime in ms, source line, lengths of the three texts) followed by the source file (the end of a long path), the message (cut at 400 bytes on a character boundary) and, with `log-text`, the newest log ring lines that fit.  Built into a fixed buffer, no heap.  Any damaged byte makes `PanicRecord::parse` refuse the record (every single byte flip is tested).

## Where it is stored

The **last erase sector** of the NOR flash, used only when the flash is larger than the NOR record log and firmware slots need (`NorStore::layout_bytes`); otherwise there is no panic storage and `panic_save` is dropped.  This leaves the NOR layout and the existing tests unchanged.

## Writing it

* **From a panic handler**: `panicrec::persist(&mut flash, &rec)` with a blocking `PanicFlash` (three methods plus two constants: `capacity`, `read`, `erase`, `write`).  Erases the sector, writes the record.  `BlockOn` adapts an async `NorFlash` that completes without waiting on a timer or an interrupt.  `PanicRecord::from_info` builds a record from a `core::panic::PanicInfo` (the message is its `Display`, so it includes the location).
* **From the firmware** (a fatal error it detects itself): `Ssd::panic_save(rec)` queues the record for the NOR flush service, which erases the sector and writes it through the asynchronous path (`persist_async` does the same for tests).

A write or an erase cut short fails the CRC and reads as "no record"; the sweep test cuts the power after every number of flash operations of a replacement and always finds either no record or one complete record, never a mixture.

## At boot

`nor_boot` reads the sector.  A valid record: is kept in RAM (`Ssd::panic_last`, `panic_found_at_boot`), is written to the internal trace, goes to the persistent event log (`pel`, event type `ET_PANIC` = 0xC0, uptime and line), and triggers a controller-initiated telemetry snapshot (reason "firmware panic").  The boot counts as an unsafe shutdown by the existing clean-flag logic (a panic never sets it).  The record stays in flash until `Ssd::panic_clear` or a newer record.

## Shell

`panic` prints the record (location, uptime, message, last log lines); `panic clear` forgets it and queues the erase for the next NOR flush.

## Limits

* The blocking path was only exercised through the async simulated chip.  Whether a blocking erase (tens of ms on real NOR) is acceptable inside a panic, and whether the flash controller can be used while another operation (a NOR record flush) was interrupted halfway, depends on the board.
* A panic in the middle of a NOR record-log write can leave the log's own sector torn; the log's mount repair handles that (`docs/NOR.md`), the panic sector is separate.
* One record: a second panic before the first is read replaces it.  There is no history.
* The telemetry snapshot and event log entry are made at boot, not at the time of the panic.
* Backtraces and register dumps are not collected; no `defmt` decoding of the stored text (the message is plain text).
* The panic sector is not wear-levelled (one erase per panic).
