//! Device models: media, DMA engine, sensors, LEDs, PCIe, memory buffers, fuses.

pub mod adc;
#[cfg(feature = "led")]
pub mod led;
#[cfg(not(feature = "led"))]
pub mod led {
    //! Stand-in for the compiled-out `led` feature (src/hw/led.rs, statusled.rs): command activity goes nowhere.
    /// No activity LED: a kick does nothing.
    #[derive(Default, Debug)]
    pub struct LedState;
    impl LedState {
        #[must_use]
        pub fn new() -> Self {
            LedState
        }
        pub(crate) fn kick(&self) {}
        /// Blinks emitted so far: none.
        pub fn pulses(&self) -> u64 {
            0
        }
    }
}
#[cfg(feature = "led")]
pub mod statusled;
pub mod watchdog;
pub mod power_fail;
pub mod nand;
pub mod nand_driver;
pub mod bbt;
pub mod bch;
pub mod ecc;
#[cfg(feature = "ecc-ldpc")]
pub mod ldpc;
pub mod onfi;
pub mod nandctl;
pub mod ftl;
pub mod media;
pub mod ram_media;
pub mod nor;
#[cfg(feature = "nand-async")]
pub mod nand_async;
#[cfg(feature = "nor-media")]
pub mod nor_nand;
#[cfg(feature = "nor-media")]
pub mod flash_part;
#[cfg(all(feature = "nor-media", any(feature = "otp", feature = "pmr")))]
pub mod nor_backing;
#[cfg(feature = "file-media")]
pub mod file_nand;
#[cfg(all(feature = "file-media", feature = "otp"))]
pub mod file_otp;
#[cfg(feature = "file-media")]
pub mod file_drive;
#[cfg(all(feature = "file-media", feature = "nor-media"))]
pub mod file_nor;
pub mod dma_hw;
pub mod dma_drv;
#[cfg(feature = "pcie")]
pub mod pcie;
#[cfg(feature = "cmb")]
pub mod cmb;
#[cfg(feature = "pmr")]
pub mod pmr;
#[cfg(all(feature = "file-media", feature = "pmr"))]
pub mod file_pmr;
#[cfg(feature = "hmb")]
pub mod hmb;
#[cfg(feature = "otp")]
pub mod otp;
