//! Skeleton firmware for a real board, flashed and logged through probe-rs (RTT + defmt).
//! UNTESTED: written without a toolchain for the target.  Fill in the HAL specific parts marked TODO.
#![no_std]
#![no_main]

use defmt_rtt as _; // global logger: defmt over RTT, read by `probe-rs run` / `cargo embed`
use embassy_executor::Spawner;
use panic_probe as _; // panic -> defmt message -> breakpoint, so probe-rs prints the location
use nvme_rs::{tasks, Ssd};
use embedded_alloc::LlffHeap as Heap;
use static_cell::StaticCell;
use embassy_embedded_hal::adapter::BlockingAsync;
use nvme_rs::hw::nor::EmbeddedNor;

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
    // SAFETY: runs once, before anything allocates; `__sheap..__heap_end` is the heap region of the linker script and nothing else
    // uses it.
    unsafe {
        let start = core::ptr::addr_of!(__sheap) as usize;
        let end = core::ptr::addr_of!(__heap_end) as usize;
        HEAP.init(start, end - start);
    }
    defmt::info!("ssd-dma-fw starting");
    let ssd: &'static Ssd = SSD.init(Ssd::new());
    tasks::spawn_all(spawner, ssd);
    // TODO: watchdog: start the HAL watchdog, wrap it in `nvme_rs::watchdog::Watchdog` (docs/WATCHDOG.md) and spawn
    //       `tasks::watchdog_task` (or `supervisor::watchdog_worker` gated on `GRAPH.all_fresh()`, below).
    // TODO: activity / status LED: pass the HAL's `gpio::Output` (an embedded-hal `OutputPin`) to
    //       `tasks::activity_led_task` / `tasks::status_led_task` (see docs/LED.md, docs/STATUSLED.md).
    // TODO: DMA: implement `nvme_rs::dma_hw::DmaCopy` on one of the HAL's DMA channels (memory to memory, run to completion)
    //       and `ssd.dma.set_copier(Box::new(..))` before `spawn_all`; see `RpDma` in boards/pico2/src/main.rs.
    // TODO: NOR flash persistence: `let nor = nor_from_blocking(<region of the HAL flash>);` then run the controller under
    //       `ssd.drive_with_nor(nor, body)` (docs/NOR.md, docs/EMBASSY_HAL.md).
    // TODO: UART shell (docs/UART.md), PCIe / host link front end.
    // TODO: or run NOR, the LEDs, the watchdog feeder and the shell as `embassy-supervisor` nodes (feature `supervisor`,
    //       docs/SUPERVISOR.md) instead of the separate tasks above.  At module level:
    //
    //   supervisor_graph! {
    //       node NOR = Terminate, task: nor_worker, ack_timeout: 10000,
    //           resources: [SSD_R: local shared &'static Ssd, NOR_FLASH: local Option<MyNor>];
    //       node STATUS_LED = Terminate, task: status_led_worker(false),
    //           resources: [SSD_R: local shared &'static Ssd, STATUS_PIN: local MyPin];
    //       node WATCHDOG = Terminate, task: watchdog_worker(all_fresh),
    //           resources: [SSD_R: local shared &'static Ssd, WD: local MyWatchdog];
    //   }
    //   static NODES: [&TaskNode; 3] = [&NOR, &STATUS_LED, &WATCHDOG];
    //   fn all_fresh() -> bool { GRAPH.all_fresh() }
    //
    // and here:
    //
    //   unsafe { SSD_R.provide(ssd); NOR_FLASH.provide(Some(nor)); STATUS_PIN.provide(pin); WD.provide(wd) };
    //   ssd.attach_supervisor(&NODES);
    //   Supervisor::new(&GRAPH).start(&spawner).await.unwrap();
}
