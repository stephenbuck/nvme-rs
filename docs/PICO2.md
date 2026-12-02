# Raspberry Pi Pico 2 (plain: RP2350A, 520 KiB SRAM, 4 MiB flash, no PSRAM)

**Status: nothing here was built for the target or run on a board.**  No ARM target, no network (so no embassy-rp, embassy-usb or embedded-alloc) and no
board were available.  What was tested: the library with `size-tiny` and the `NorNand` driver, on the host, against a RAM fake of a NOR flash.
Chip facts (memory map, flash size, USB speed, erase time) are from memory and from the vendor's public figures, not re-read from the datasheet.

## What you get

The drive's media is the board's own flash (`nor-media`, `src/hw/nor_nand.rs`), the console is the USB serial port (`usb`, `shell`).  The RP2350 has
no PCIe, so there is **no NVMe host interface**: the drive is exercised from the shell (`write`, `read`, `bench`, `selftest`, `wear`, `dumpstate`, `help`).

| set | `size-tiny` |
|---|---|
| geometry | 1 channel x 1 die x 16 blocks x 16 pages x 4 KiB = 1 MiB raw, 25 % over-provisioning, 0 factory bad blocks |
| contexts / transfer | 2 workers, 4 blocks (16 KiB) per command, queue depth 8, admin 4, 4 I/O queues |
| host memory model | 128 KiB (shell buffer 16 KiB) |
| flash used | `NOR_NAND_BYTES` = 16 blocks x 18 sectors x 4 KiB = 1,179,648 B, at flash offset 1 MiB |

`size-psram` (4 workers, 8-block transfers, 1 MiB host memory, 16 pages per block) is for a board with PSRAM; it is only compiled, not designed around a
real board.  The size sets change `config.rs` only (`MDTS` follows `MAX_XFER_BLOCKS`; it must be a power of two; `SSD_NUM_CTX` at most 8).  The test
suite assumes the default size.

## NorNand (the media driver)

One NAND page is one 4 KiB flash sector, written once after the block's erase.  Each block has OOB sectors of 256 B slots (one flash page each, never
reprogrammed): a header (magic, erase count), one record per page (lba, sequence, CRC; written *after* the data, so it commits the page) and a bad-block
marker.  Mount (`NorNand::open`) rebuilds the RAM cache from the OOB sectors, then `Ftl::rebuild()` rebuilds the map.  Power cuts:

* during a data write: no record, page counts as unprogrammed (the page after the last record is skipped when its data is not blank);
* during an erase: the OOB sectors are erased first, so a block either is intact or has no valid header and is erased again at mount (its erase count restarts at 0);
* the test `power_cut_at_every_kind_of_point` cuts at about 150 points of a write workload (GC included) and checks that every acknowledged write survives.  It found
  an erase-order bug in the first version (header erased last); that is fixed.

No ECC (NOR needs none).  No wear leveling beyond the FTL's.  Erase count is limited by `set_endurance` (default 100,000, the usual NOR rating).
Flash program / erase on the RP chips run from RAM with the other core held and interrupts off, so a block erase (18 sectors, tens of ms each, a
datasheet figure not checked) stalls the USB interrupt that long.

## Flash adapters

* `BlockingNor` is the driver's trait (`read` / `erase` / `write`, 256 B program page, 4 KiB sector).  `board-pico2/src/main.rs` wraps embassy-rp's blocking `Flash` in a newtype.
* `EmbeddedBlocking` (feature `embedded-storage`): any `embedded_storage_async::nor_flash::NorFlash`, run to completion with `embassy_futures::block_on`.  Fine for a flash whose
  async methods call the blocking ones; it holds the executor for the duration with an interrupt driven flash.  Written from memory; compiled only against a stand-in.

## The board crate

`board-pico2/` (Cargo.toml, memory.x, .cargo/config.toml, build.rs, src/main.rs): heap in the SRAM after `.bss`, mount-or-format, USB CDC-ACM console.
Unverified and likely to need edits: the embassy-rp feature names (`rp235xa`, `time-driver`, ...), `Flash::new_blocking`, `FLASH::steal`, embassy-usb 0.5 builder
signatures, the `memory.x` IMAGE_DEF sections (a wrong one gives a board that does not boot), `embedded-alloc` `init`.  Not done: LED, watchdog, temperature sensor (ADC channel 4),
the NOR record log (SMART, saved features) in a second flash region, a measured RAM / flash footprint.

## RP2040

See `docs/RP2040.md` and `board-rp2040/` (adapted from this board; never built).  The library needs no `portable-atomic`: it uses no atomic read-modify-write.
