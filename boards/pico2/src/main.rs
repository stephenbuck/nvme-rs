//! The drive on a plain Raspberry Pi Pico 2 (RP2350A, no PSRAM): the NAND model is replaced by the board's own QSPI flash (`NorNand`), the
//! console is the USB serial port (`usb`, `shell`: type `help`).  There is no NVMe host link on this chip (no PCIe); the drive is driven
//! from the shell (`write`, `read`, `bench`, `selftest`, `dumpstate`, ...).
//!
//! UNTESTED: written from memory of embassy-rp 0.9 / embassy-usb without the crates, a toolchain or a board.  Everything marked UNVERIFIED
//! below is an API recalled from memory; expect to fix names.  See docs/PICO2.md.
#![no_std]
#![no_main]

extern crate alloc;

use alloc::boxed::Box;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_rp::adc::{self, Adc, Channel};
use embassy_rp::bind_interrupts;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::gpio::{Input, Level, Output, Pull};
use embassy_rp::peripherals::{DMA_CH0, FLASH, USB};
use embassy_rp::Peri;
use embassy_rp::usb::{Driver, InterruptHandler};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config};
use embedded_alloc::LlffHeap as Heap;
use panic_probe as _;
use static_cell::StaticCell;

use nvme_rs::adc::{AdcChannel, AdcConfig, AdcError};
use nvme_rs::ftl::Ftl;
use nvme_rs::nor_nand::{HalNor, NorNand, NOR_NAND_BYTES};
use nvme_rs::dma_hw::DmaCopy;
use nvme_rs::power_fail::PinPowerFail;
use nvme_rs::supervisor::*;
use nvme_rs::{tasks, NvmeVersion, Ssd};

#[global_allocator]
static HEAP: Heap = Heap::empty();

extern "C" {
    static __sheap: u8;
    static __heap_end: u8;
}

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => InterruptHandler<USB>;
    ADC_IRQ_FIFO => adc::InterruptHandler;
});

const FLASH_SIZE: usize = 4 * 1024 * 1024; // the Pico 2's W25Q32
/// Where the drive's media starts in the flash (after 1 MiB of code); a multiple of the 4 KiB erase sector.
const MEDIA_OFFSET: u32 = 1024 * 1024;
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
        "rp2350 DMA channel 0"
    }
}

// ---- watchdog, power-fail pin, temperature sensor -----------------------------------------------------------------------------------------
// The library decides; the board supplies the peripherals (`Ssd::watchdog_task`, `Ssd::power_fail_task`, `Ssd::adc_temp_task`).  Executor
// tasks cannot be generic, so each is written here with its concrete type.

/// The hardware watchdog's timeout.  Flash erase and program are synchronous (`NorNand` on `HalNor`), so the executor, and with it the
/// feeder, does not run while a block is erased: 18 sectors, about 45 ms each typically, 400 ms at the flash's rated maximum (W25Q32,
/// a datasheet figure from memory), so up to about 7.2 s.  8 s covers that; the RP2350's limit is `0xFF_FFFF` us (about 16.7 s).
const WATCHDOG_TIMEOUT: embassy_time::Duration = embassy_time::Duration::from_secs(8);

/// embassy-rp's watchdog as the library's [`nvme_rs::watchdog::Watchdog`]: fed only while no command is stuck.
struct RpWatchdog(embassy_rp::watchdog::Watchdog);

impl nvme_rs::watchdog::Watchdog for RpWatchdog {
    fn feed(&mut self) {
        self.0.feed();
    }
}

#[embassy_executor::task]
async fn watchdog_task(ssd: &'static Ssd, wd: RpWatchdog) -> ! {
    match ssd.watchdog_task(wd).await {}
}

/// The power-fail input: GPIO 22, active low (an open-drain `PFAIL#` from a hold-up or supply supervisor), with the internal pull-up, so
/// a bare Pico 2 with nothing on the pin never signals.  Pulses shorter than 200 us are glitches.
const POWER_FAIL_DEBOUNCE_NS: u64 = 200_000;

#[embassy_executor::task]
async fn power_fail_task(ssd: &'static Ssd, pin: Input<'static>) -> ! {
    match ssd.power_fail_task(PinPowerFail::active_low(pin, POWER_FAIL_DEBOUNCE_NS)).await {}
}

/// The RP2350's on-die temperature sensor (ADC input 4) as the library's [`AdcChannel`].
struct DieTemp {
    adc: Adc<'static, adc::Async>,
    ch: Channel<'static>,
}

impl AdcChannel for DieTemp {
    async fn read(&mut self) -> Result<u16, AdcError> {
        self.adc.read(&mut self.ch).await.map_err(|_| AdcError)
    }
}

#[embassy_executor::task]
async fn temperature_task(ssd: &'static Ssd, die: DieTemp) -> ! {
    // the ADC reference is the 3.3 V rail on the Pico 2
    match ssd.adc_temp_task(die, AdcConfig::rp2350_die(3300)).await {}
}

#[embassy_executor::task]
async fn usb_device_task(mut dev: embassy_usb::UsbDevice<'static, Driver<'static, USB>>) -> ! {
    dev.run().await
}

// ---- the services, under the supervisor ----------------------------------------------------------------------------------------------------
// The activity LED and the USB console run as supervised nodes (`tasks` lists them, docs/SUPERVISOR.md); the core firmware tasks
// (`tasks::spawn_all`) and the USB device driver are the base they run on.  This board has no NOR record log yet (the flash is all
// media), so there is no NOR node: add one with `nor_worker` when a second flash region holds it.
supervisor_graph! {
    node LED = Terminate, task: led_worker(false),
        resources: [SSD_R: local shared &'static Ssd, LED_PIN: local Output<'static>];
    node CONSOLE = Terminate, task: usb_console_worker,
        resources: [SSD_R: local shared &'static Ssd, USB_SERIAL: local Cdc];
}
static NODES: [&TaskNode; 2] = [&LED, &CONSOLE];

static SSD: StaticCell<Ssd> = StaticCell::new();
static CONFIG_DESC: StaticCell<[u8; 128]> = StaticCell::new();
static BOS_DESC: StaticCell<[u8; 16]> = StaticCell::new();
static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
static CDC_STATE: StaticCell<State> = StaticCell::new();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // SAFETY: runs once, first thing in `main`, before anything allocates; `__sheap..__heap_end` is the region memory.x reserves for
    // the heap and nothing else uses it.
    unsafe {
        let start = core::ptr::addr_of!(__sheap) as usize;
        let end = core::ptr::addr_of!(__heap_end) as usize;
        HEAP.init(start, end - start); // UNVERIFIED: embedded-alloc 0.6 `init(start, size)`
    }
    let p = embassy_rp::init(Default::default());
    defmt::info!("ssd-dma-fw on Pico 2");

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
            // SAFETY: the only other owner of FLASH was the driver `open` consumed, and it was dropped with the error: there is exactly
            // one live handle to the peripheral after this.
            let flash: PicoFlash = HalNor(Flash::new_blocking(unsafe { FLASH::steal() }));
            Ftl::new(NorNand::format(flash, MEDIA_OFFSET).expect("format"))
        }
    };
    let ssd: &'static Ssd = SSD.init(Ssd::with_media(nvme_rs::media::AnyMedia::other(ftl), NvmeVersion::default()));
    ssd.dma.set_copier(Box::new(RpDma(p.DMA_CH0))); // before the engine tasks run
    tasks::spawn_all(spawner, ssd);

    // ---- watchdog (started after mount / format: a format takes about a minute), power-fail pin, temperature ----------------------------
    let mut wd = embassy_rp::watchdog::Watchdog::new(p.WATCHDOG);
    if wd.reset_reason() == Some(embassy_rp::watchdog::ResetReason::TimedOut) {
        ssd.note_watchdog_reset();
    }
    wd.pause_on_debug(true); // a debugger halt is not a hang
    wd.start(WATCHDOG_TIMEOUT);
    spawner.spawn(watchdog_task(ssd, RpWatchdog(wd)).unwrap());
    spawner.spawn(power_fail_task(ssd, Input::new(p.PIN_22, Pull::Up)).unwrap());
    let die = DieTemp { adc: Adc::new(p.ADC, Irqs, adc::Config::default()), ch: Channel::new_temp_sensor(p.ADC_TEMP_SENSOR) };
    spawner.spawn(temperature_task(ssd, die).unwrap());
    // the activity LED (GPIO 25): embassy-rp's `Output` is an embedded-hal `OutputPin`, which the LED node drives as it is
    let led = Output::new(p.PIN_25, Level::Low);

    // ---- USB CDC-ACM ----------------------------------------------------------------------------------------------------------------------
    let driver = Driver::new(p.USB, Irqs);
    let mut cfg = Config::new(0x2E8A, 0x000A); // Raspberry Pi vendor id; the product id is a placeholder: use your own
    cfg.manufacturer = Some("ssd-dma-fw");
    cfg.product = Some("Pico 2 SSD console");
    cfg.max_power = 100;
    cfg.max_packet_size_0 = 64;
    let mut b = Builder::new(driver, cfg, CONFIG_DESC.init([0; 128]), BOS_DESC.init([0; 16]), &mut [], CONTROL_BUF.init([0; 64]));
    let cdc = CdcAcmClass::new(&mut b, CDC_STATE.init(State::new()), 64);
    spawner.spawn(usb_device_task(b.build()).unwrap());

    // ---- the supervised services ----------------------------------------------------------------------------------------------------------
    // SAFETY: the slots are filled on this thread, which runs the one executor every node runs on.
    unsafe {
        SSD_R.provide(ssd);
        LED_PIN.provide(led);
        USB_SERIAL.provide(cdc);
    }
    ssd.attach_supervisor(&NODES);
    if let Err(f) = Supervisor::new(&GRAPH).start(&spawner).await {
        defmt::error!("supervisor: the services did not start: {}", defmt::Debug2Format(&f));
    }
    // TODO: the NOR record log (SMART, saved features) in a second flash region through a `Partition`.
}
