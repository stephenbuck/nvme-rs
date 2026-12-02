//! Skeleton firmware for a real board, flashed and logged through probe-rs (RTT + defmt).
//! UNTESTED: written without a toolchain for the target.  Fill in the HAL specific parts marked TODO.
#![no_std]
#![no_main]

use defmt_rtt as _; // global logger: defmt over RTT, read by `probe-rs run` / `cargo embed`
use embassy_executor::Spawner;
use panic_probe as _; // panic -> defmt message -> breakpoint, so probe-rs prints the location
use ssd_dma_fw_embassy::{tasks, Ssd};
use embedded_alloc::LlffHeap as Heap;
use static_cell::StaticCell;
use embassy_embedded_hal::adapter::BlockingAsync;
use ssd_dma_fw_embassy::hw::nor::EmbeddedNor;

// The library allocates at construction (`Ssd::new()`, docs/HEAP.md): give it a heap from the linker script's `__sheap` .. `__heap_end`
// (memory.x).  UNVERIFIED: written against embedded-alloc 0.6 from memory; check the crate's `init` signature.
#[global_allocator]
static HEAP: Heap = Heap::empty();

extern "C" {
    static __sheap: u8;
    static __heap_end: u8;
}

/// Turns a HAL's blocking on-chip flash driver (anything implementing `embedded_storage::nor_flash::NorFlash`, e.g. an embassy-stm32
/// flash region) into the async NOR the persistence layer takes: `BlockingAsync` makes it `embedded_storage_async::NorFlash`,
/// `EmbeddedNor` makes that the library's own trait.  UNVERIFIED: written from memory of embassy-embedded-hal, not compiled.
/// To carve NOR and firmware slots out of one flash, wrap the flash in an `embassy_sync` Mutex and hand each user a
/// `embassy_embedded_hal::flash::partition::Partition` (docs/EMBASSY_HAL.md).
#[allow(dead_code)]
fn nor_from_blocking<F: embedded_storage::nor_flash::NorFlash>(flash: F) -> EmbeddedNor<BlockingAsync<F>> {
    EmbeddedNor(BlockingAsync::new(flash))
}

static SSD: StaticCell<Ssd> = StaticCell::new();

// A timestamp for log lines (microseconds since boot, from the embassy-time driver).
defmt::timestamp!("{=u64:us}", embassy_time::Instant::now().as_micros());

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // TODO: `let p = embassy_stm32::init(config);` and start the time driver (the HAL does it for most chips).
    // The heap first: everything below allocates.
    unsafe {
        let start = core::ptr::addr_of!(__sheap) as usize;
        let end = core::ptr::addr_of!(__heap_end) as usize;
        HEAP.init(start, end - start);
    }
    defmt::info!("ssd-dma-fw starting");
    let ssd: &'static Ssd = SSD.init(Ssd::new());
    tasks::spawn_all(spawner, ssd);
    // TODO: watchdog: start the HAL watchdog, wrap it in `ssd_dma_fw_embassy::watchdog::Watchdog` (docs/WATCHDOG.md) and spawn
    //       `tasks::watchdog_task` (or `ssd.watchdog_task_gated(wd, || supervisor.all_fresh())` under the supervisor).
    // TODO: activity / status LED: wrap a HAL output pin in `ssd_dma_fw_embassy::led::LedPin` and spawn
    //       `tasks::activity_led_task` / `tasks::status_led_task` (see docs/LED.md, docs/STATUSLED.md).
    // TODO: NOR flash persistence: `let nor = nor_from_blocking(<region of the HAL flash>);` then run the controller under
    //       `ssd.drive_with_nor(nor, body)` (docs/NOR.md, docs/EMBASSY_HAL.md).
    // TODO: UART shell (docs/UART.md), PCIe / host link front end.
}
