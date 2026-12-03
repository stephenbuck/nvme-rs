# Raspberry Pi Pico 2 (plain: RP2350A, 520 KiB SRAM, 4 MiB flash, no PSRAM)

**Status: builds for the target (`cd boards/pico2 && cargo build --release`, thumbv8m.main-none-eabihf); not run on a board.**  What was tested: the library with `size-tiny` and the `NorNand` driver, on the host, against a RAM fake of a NOR flash.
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
Flash program / erase on the RP chips run from RAM with the other core held and interrupts off (embassy-rp 0.9: the whole range of one call under
one critical section).  `HalNor` therefore erases one 4 KiB sector per HAL call, so interrupts are off for one sector at a time (tens of ms), not
for a whole block.  The executor still does not run until the block's erase is done (the media driver is synchronous): see the watchdog below.

## Flash adapters

* `BlockingNor` is the driver's trait (`read` / `erase` / `write`, 256 B program page, 4 KiB sector).  `boards/pico2/src/main.rs` wraps embassy-rp's blocking `Flash` in a newtype.
* The media (`NorNand`) awaits its flash (`AsyncNor`; every `BlockingNor` is one).  `AsyncHalNor` (feature `embedded-storage`): any
  `embedded_storage_async::nor_flash::NorFlash`, awaited, one erase sector per HAL call, so the executor (the watchdog task among others) runs while the
  flash is busy; mount with `NorNand::open_async` / `format_async`.  `EmbeddedBlocking` runs the async trait to completion with `block_on`, for what has
  to be synchronous (`flash_part` partitions, the small NOR record stores).  Written from memory; compiled only against stand-ins.

## The board crate

`boards/pico2/` (Cargo.toml, memory.x, .cargo/config.toml, build.rs, src/main.rs): heap in the SRAM after `.bss`, mount-or-format, and the activity LED and USB CDC-ACM console as supervisor nodes (`tasks` lists them, docs/SUPERVISOR.md).
Unverified and likely to need edits: the embassy-rp feature names (`rp235xa`, `time-driver`, ...), `Flash::new_blocking`, `FLASH::steal`, embassy-usb 0.5 builder
signatures, the `memory.x` IMAGE_DEF sections (a wrong one gives a board that does not boot), `embedded-alloc` `init`.  Not done: the NOR record log (SMART, saved
features) in a second flash region, a measured RAM / flash footprint.

### Watchdog, power-fail pin, temperature sensor

The library decides; `main.rs` hands it the peripherals, each in an executor task of its own (the watchdog, ADC and GPIO calls were checked
against the embassy-rp 0.9 source; nothing has run on a board).

| | peripheral | library | behaviour |
|---|---|---|---|
| watchdog | RP2350 `WATCHDOG`, 8 s, paused under a debugger | `Ssd::watchdog_task` | fed every 100 ms while no command has been in progress longer than 10 s (`WD_CMD_LIMIT_NS`); a watchdog reset is recorded at boot (`note_watchdog_reset`, `watchdog_stats`) |
| power fail | GPIO 22, input with pull-up, active low, 200 us debounce | `Ssd::power_fail_task` (`PinPowerFail`) | the hold-up sequence (`Ssd::power_fail`): refuse new I/O, drain the write buffer, write the TRIM journal; nothing on the pin: never fires |
| temperature | ADC input 4 (on-die sensor), 3.3 V reference | `Ssd::adc_temp_task` (`AdcConfig::rp2350_die(3300)`) | SMART composite temperature, thresholds and the temperature event; falls back to the load model if the sensor reads faulty |

**Why 8 s.**  The watchdog is started after mount or format (a format takes about a minute).  The feeder is an ordinary task, and a block erase
holds the executor: 18 sectors at about 45 ms each typically, 400 ms at the W25Q32's rated maximum (from memory, not re-read), so up to about 7.2 s.
8 s covers that; the RP2350 allows up to 0xFF_FFFF us (about 16.7 s; on the RP2040 half that).
