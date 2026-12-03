//! The drive on a Raspberry Pi Pico (RP2040, 264 KiB SRAM, 2 MiB QSPI flash, no PSRAM): the NAND model is replaced by the board's own QSPI flash (`NorNand`), the
//! console is the USB serial port (`usb`, `shell`: type `help`).  There is no NVMe host link on this chip (no PCIe); the drive is driven
//! from the shell (`write`, `read`, `bench`, `selftest`, `dumpstate`, ...).
//!
//! UNTESTED: derived from boards/pico2 (itself from memory of embassy-rp 0.9 / embassy-usb) without the crates, a toolchain or a board.  Everything marked UNVERIFIED
//! below is an API recalled from memory; expect to fix names.  See docs/RP2040.md.
#![no_std]
#![no_main]

extern crate alloc;

use alloc::boxed::Box;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_rp::bind_interrupts;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH0, FLASH, USB};
use embassy_rp::Peri;
use embassy_rp::usb::{Driver, InterruptHandler};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config};
use embedded_alloc::LlffHeap as Heap;
use panic_probe as _;
use static_cell::StaticCell;

use nvme_rs::ftl::Ftl;
use nvme_rs::nor_nand::{HalNor, NorNand, NOR_NAND_BYTES};
use nvme_rs::dma_hw::DmaCopy;
use nvme_rs::{tasks, NvmeVersion, Ssd};

#[global_allocator]
static HEAP: Heap = Heap::empty();

extern "C" {
    static __sheap: u8;
    static __heap_end: u8;
}

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => InterruptHandler<USB>;
});

const FLASH_SIZE: usize = 2 * 1024 * 1024; // the Pico's W25Q16JV
/// Where the drive's media starts in the flash (after 768 KiB of code and boot2); a multiple of the 4 KiB erase sector.
const MEDIA_OFFSET: u32 = 768 * 1024;
const _: () = assert!(MEDIA_OFFSET as usize + NOR_NAND_BYTES <= FLASH_SIZE);

defmt::timestamp!("{=u64:us}", embassy_time::Instant::now().as_micros());

// ---- the flash and the USB console -------------------------------------------------------------------------------------------------------
// The HAL's blocking flash is the media's `BlockingNor` through `nor_nand::HalNor` (256 B writes, 4 KiB erases), and embassy-usb's
// `CdcAcmClass` is the console's `UsbSerial` as it is (features `embedded-storage`, `embassy-usb`).  Erase and program run from RAM with the
// other core held and interrupts off (that is the HAL's doing): the USB interrupt is late by up to an erase (about 45 ms per 4 KiB sector,
// a block of this geometry is 18 sectors), which a CDC console tolerates.
type PicoFlash = HalNor<Flash<'static, FLASH, Blocking, FLASH_SIZE>>;
type Cdc = CdcAcmClass<'static, Driver<'static, USB>>;

// ---- the DMA copy backend -----------------------------------------------------------------------------------------------------------------
/// The DMA engine's data movement on a real DMA channel: each descriptor is one `embassy_rp::dma::copy`, run to completion (the bus memory
/// is borrowed for the copy, so it cannot be left running across an await; the CPU waits while the DMA moves the bytes).
struct RpDma(Peri<'static, DMA_CH0>);

impl DmaCopy for RpDma {
    fn copy(&mut self, src: &[u8], dst: &mut [u8]) {
        // SAFETY: both slices are in SRAM (the bus memory is on the heap), which the DMA reaches, and the transfer is complete when
        // `block_on` returns, before the borrows end.
        embassy_futures::block_on(unsafe { embassy_rp::dma::copy(self.0.reborrow(), src, dst) })
    }
    fn name(&self) -> &'static str {
        "rp2040 DMA channel 0"
    }
}

#[embassy_executor::task]
async fn usb_device_task(mut dev: embassy_usb::UsbDevice<'static, Driver<'static, USB>>) -> ! {
    dev.run().await
}

#[embassy_executor::task]
async fn console_task(ssd: &'static Ssd, mut cdc: Cdc) -> ! {
    match ssd.usb_shell_task::<_, 64>(&mut cdc).await {} // 64: full-speed max packet size
}

static SSD: StaticCell<Ssd> = StaticCell::new();
static CONFIG_DESC: StaticCell<[u8; 128]> = StaticCell::new();
static BOS_DESC: StaticCell<[u8; 16]> = StaticCell::new();
static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
static CDC_STATE: StaticCell<State> = StaticCell::new();
static LED: StaticCell<Output<'static>> = StaticCell::new();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    unsafe {
        let start = core::ptr::addr_of!(__sheap) as usize;
        let end = core::ptr::addr_of!(__heap_end) as usize;
        HEAP.init(start, end - start); // UNVERIFIED: embedded-alloc 0.6 `init(start, size)`
    }
    let p = embassy_rp::init(Default::default());
    defmt::info!("ssd-dma-fw on Pico (RP2040)");

    // ---- media: mount the drive that is in the flash, or make a new one -----------------------------------------------------------------
    let flash: PicoFlash = HalNor(Flash::new_blocking(p.FLASH));
    let ftl = match NorNand::open(flash, MEDIA_OFFSET) {
        Ok(drv) => {
            defmt::info!("mounted the media");
            let mut ftl = Ftl::new(drv);
            ftl.rebuild();
            ftl
        }
        Err(_) => {
            // `open` consumed the flash; take it again (the HAL's peripheral is a singleton: steal it, nothing else uses FLASH)
            defmt::info!("blank or unreadable: formatting the media (about a minute)");
            let flash: PicoFlash = HalNor(Flash::new_blocking(unsafe { FLASH::steal() }));
            Ftl::new(NorNand::format(flash, MEDIA_OFFSET).expect("format"))
        }
    };
    let ssd: &'static Ssd = SSD.init(Ssd::with_media(nvme_rs::media::AnyMedia::other(ftl), NvmeVersion::default()));
    ssd.dma.set_copier(Box::new(RpDma(p.DMA_CH0))); // before the engine tasks run
    tasks::spawn_all(spawner, ssd);
    // the activity LED (GPIO 25): embassy-rp's `Output` is an embedded-hal `OutputPin`, which the LED task drives as it is
    spawner.spawn(tasks::activity_led_task(ssd, LED.init(Output::new(p.PIN_25, Level::Low)), false).unwrap());

    // ---- USB CDC-ACM ----------------------------------------------------------------------------------------------------------------------
    let driver = Driver::new(p.USB, Irqs);
    let mut cfg = Config::new(0x2E8A, 0x000A); // Raspberry Pi vendor id; the product id is a placeholder: use your own
    cfg.manufacturer = Some("ssd-dma-fw");
    cfg.product = Some("Pico SSD console");
    cfg.max_power = 100;
    cfg.max_packet_size_0 = 64;
    let mut b = Builder::new(driver, cfg, CONFIG_DESC.init([0; 128]), BOS_DESC.init([0; 16]), &mut [], CONTROL_BUF.init([0; 64]));
    let cdc = CdcAcmClass::new(&mut b, CDC_STATE.init(State::new()), 64);
    spawner.spawn(usb_device_task(b.build()).unwrap());
    spawner.spawn(console_task(ssd, cdc).unwrap());
    // TODO: the watchdog; the on-chip temperature sensor
    //       and `drive_with_adc` (ADC channel 4); the NOR record log (SMART, saved features) in a second flash region through a `Partition`.
}
