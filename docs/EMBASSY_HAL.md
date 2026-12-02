# embassy-embedded-hal

**Status: wired into `board-template/` only, never compiled.** Package installs were off, so the crate could not be fetched, its API could not be
checked, and `board-template/` is not built here at all.  Everything below is written from memory of the crate (version numbers in
`board-template/Cargo.toml` are guesses).  The library crate itself does **not** depend on it, and nothing in the library's tests touches it.

## Where it fits

The library stays generic over its own small traits so it builds and tests on a host:

| Library trait | Shaped like | Adapter from a HAL |
|---|---|---|
| `hw::nor::NorFlash` | `embedded_storage_async::nor_flash::NorFlash` | `hw::nor::EmbeddedNor<T>` (feature `embedded-storage`), already in the library |
| `transport::smbus::SmbusController` | `embedded_hal_async::i2c::I2c::write` | few-line impl in the board crate |
| `transport::smbus::SmbusTarget` | `embassy_rp::i2c_slave::I2cSlave` | board crate |

`embassy-embedded-hal` supplies the glue a board needs *before* those traits:

1. **`adapter::BlockingAsync`**: makes a blocking driver (the STM32 on-chip flash, `embassy_stm32::flash::Flash::new_blocking`) look async.
   `board-template/src/main.rs` has `nor_from_blocking(flash) -> EmbeddedNor<BlockingAsync<F>>`, which is the whole chain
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
