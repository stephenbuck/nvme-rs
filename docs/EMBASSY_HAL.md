# embassy-embedded-hal

**Status: wired into `boards/template/` only, never compiled.** Package installs were off, so the crate could not be fetched, its API could not be
checked, and `boards/template/` is not built here at all.  Everything below is written from memory of the crate (version numbers in
`boards/template/Cargo.toml` are guesses).  The library crate itself does **not** depend on it, and nothing in the library's tests touches it.

## Where it fits

The library stays generic over its own small traits so it builds and tests on a host:

| Library trait | Standard trait | Adapter in the library (feature) |
|---|---|---|
| `hw::nor::NorFlash` | `embedded_storage_async::nor_flash::NorFlash` | `nor::EmbeddedNor<T>` (`embedded-storage`) |
| `nor_nand::BlockingNor` | `embedded_storage::nor_flash::NorFlash` (blocking) | `nor_nand::HalNor<T>`, sizes raised to 256 B writes / 4 KiB erases (`embedded-storage`); `AsyncHalNor<T>` for the async trait (the media awaits it: `nor_nand::AsyncNor`); `EmbeddedBlocking<T>` where it has to be synchronous (partitions, record stores) |
| LED tasks | `embedded_hal::digital::OutputPin` | none needed: the LED tasks take an `OutputPin` (an Embassy `gpio::Output`) directly |
| `dma_hw::DmaCopy` | none (each HAL has its own DMA API) | the board implements it: the Pico boards run `embassy_rp::dma::copy` on `DMA_CH0` per descriptor |
| `smbus::SmbusController` | `embedded_hal_async::i2c::I2c` | `smbus::HalI2c<T>`: a NAK is `SmbusError::Nak`, anything else `Bus` (`embedded-hal-async`) |
| `shell::ShellIo` | `embedded_io_async::Read + Write` | `shell::EmbeddedIo<T>`, flushes after every write (`embedded-io`) |
| `usb::UsbSerial` | embassy-usb `CdcAcmClass` | implemented on the class itself (`embassy-usb`) |
| `smbus::SmbusTarget` | `embassy_rp::i2c_slave::I2cSlave` | board crate (no standard target-mode trait) |

The adapters are tested against fakes of the standard traits in `tests/embedded_adapters_tests.rs`; the RP2350 board uses
`HalNor`, the `CdcAcmClass` impl, an `embassy_rp::gpio::Output` activity LED and the DMA backend.

`embassy-embedded-hal` supplies the glue a board needs *before* those traits:

1. **`adapter::BlockingAsync`**: makes a blocking driver (the STM32 on-chip flash, `embassy_stm32::flash::Flash::new_blocking`) look async.
   `boards/template/src/main.rs` has `nor_from_blocking(flash) -> EmbeddedNor<BlockingAsync<F>>`, which is the whole chain
   blocking `NorFlash` -> `BlockingAsync` -> `EmbeddedNor` -> `NorStore` / `nor_boot` / `drive_with_nor`.
2. **`flash::partition::Partition`**: several users of one flash (NOR record log, firmware image slots, the bootloader's state) each get a
   bounds-checked window.  Wrap the flash in an `embassy_sync` Mutex, make one `Partition::new(&mutex, offset, size)` per user, and pass
   each to `EmbeddedNor`.  Offsets must be erase-block aligned (128 KiB sectors on the H743), which `NorLayout::new` already assumes.
3. **`shared_bus`**: for the SMBus controller/target, a shared I2C bus with per-device handles; would be wrapped in a small `SmbusController` impl.
   Not written.

## Not done

- No `Partition` carve-up in `main.rs`: needs the real flash type and the memory.x NVM region (`__nvm_start` / `__nvm_end`).
- No `shared_bus` / SMBus glue.
- The H743 erases 128 KiB sectors and programs 32-byte words; `NorLayout` has to be checked against the chip's real `ERASE_SIZE` / `WRITE_SIZE`
  (the library reads them from the trait, but the NOR layout defaults were chosen for the simulated chip).
- Executor/time-driver features of the HAL are untouched.
