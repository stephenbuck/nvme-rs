//! Adapters from the standard device traits to the firmware's: `smbus::HalI2c`
//! (embedded-hal-async `I2c`), `shell::EmbeddedIo` (embedded-io-async), `nor_nand::HalNor` (embedded-storage `NorFlash`; with `nor-media`).
//! embassy-usb's `CdcAcmClass` as `usb::UsbSerial` is only compiled here (it needs a USB driver).
//!
//! Run:  cargo test --release --features sim --test embedded_adapters_tests

use core::convert::Infallible;

use nvme_rs::shell::{EmbeddedIo, ShellIo};
use nvme_rs::smbus::{HalI2c, SmbusController, SmbusError};
use nvme_rs::{sim, Ssd};

// ---- embedded-hal-async I2c -------------------------------------------------------------------------------------------------------

#[derive(Debug)]
struct I2cErr(embedded_hal_async::i2c::ErrorKind);

impl embedded_hal_async::i2c::Error for I2cErr {
    fn kind(&self) -> embedded_hal_async::i2c::ErrorKind {
        self.0
    }
}

/// Acknowledges address 0x10 only; records what was written.
#[derive(Default)]
struct Bus {
    sent: Vec<(u8, Vec<u8>)>,
    broken: bool,
}

impl embedded_hal_async::i2c::ErrorType for Bus {
    type Error = I2cErr;
}

impl embedded_hal_async::i2c::I2c for Bus {
    async fn transaction(&mut self, address: u8, ops: &mut [embedded_hal_async::i2c::Operation<'_>]) -> Result<(), I2cErr> {
        use embedded_hal_async::i2c::{ErrorKind, NoAcknowledgeSource, Operation};
        if self.broken {
            return Err(I2cErr(ErrorKind::Bus));
        }
        if address != 0x10 {
            return Err(I2cErr(ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)));
        }
        for op in ops {
            if let Operation::Write(d) = op {
                self.sent.push((address, d.to_vec()));
            }
        }
        Ok(())
    }
}

#[test]
fn an_i2c_bus_is_the_smbus_controller() {
    let ssd = Ssd::new();
    let mut c = HalI2c(Bus::default());
    sim::run(ssd.drive(async {
        assert_eq!(c.write(0x10, &[1, 2, 3]).await, Ok(()));
        assert_eq!(c.write(0x11, &[4]).await, Err(SmbusError::Nak), "an unacknowledged address is a NAK");
        c.0.broken = true;
        assert_eq!(c.write(0x10, &[5]).await, Err(SmbusError::Bus), "any other failure is a bus error");
    }));
    assert_eq!(c.0.sent, vec![(0x10, vec![1, 2, 3])]);
}

// ---- embedded-io-async Read + Write -----------------------------------------------------------------------------------------------

/// Hands out `input` a few bytes at a time, then EOF; collects what is written and counts flushes.
struct Stream {
    input: Vec<u8>,
    output: Vec<u8>,
    flushes: u32,
}

impl embedded_io_async::ErrorType for Stream {
    type Error = Infallible;
}

impl embedded_io_async::Read for Stream {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Infallible> {
        let n = buf.len().min(self.input.len()).min(3);
        buf[..n].copy_from_slice(&self.input[..n]);
        self.input.drain(..n);
        Ok(n)
    }
}

impl embedded_io_async::Write for Stream {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Infallible> {
        let n = buf.len().min(5); // short writes: `write_all` must loop
        self.output.extend_from_slice(&buf[..n]);
        Ok(n)
    }
    async fn flush(&mut self) -> Result<(), Infallible> {
        self.flushes += 1;
        Ok(())
    }
}

#[test]
fn an_io_stream_runs_the_shell() {
    let ssd = Ssd::new();
    let mut io = EmbeddedIo(Stream { input: b"version\r".to_vec(), output: Vec::new(), flushes: 0 });
    sim::run(ssd.drive(async {
        let mut b = [0u8; 16];
        assert_eq!(ShellIo::read(&mut io, &mut b).await, Ok(3));
        assert_eq!(&b[..3], b"ver");
        io.0.input = b"version\r".to_vec(); // put it back for the shell
        ShellIo::write_all(&mut io, b"hello, world").await.unwrap();
        assert!(io.0.output.ends_with(b"hello, world"), "short writes are completed");
        ssd.shell_run(&mut io).await.unwrap(); // ends at EOF
    }));
    let out = String::from_utf8_lossy(&io.0.output);
    assert!(out.contains("firmware") || out.contains("0.2"), "the shell answered `version`:\n{out}");
    assert!(io.0.flushes >= 2, "every write is flushed");
}

// ---- embedded-storage NorFlash (`nor_nand` needs `nor-media`: `--features sim,nor-media`) ---------------------------------------

#[cfg(feature = "nor-media")]
mod hal_nor {
    use nvme_rs::nor_nand::{BlockingNor, HalNor};

    /// 64 KiB of NOR that accepts 1-byte writes (like embassy-rp's flash): erase sets 0xff, write ANDs.  It keeps the erase calls it got.
    struct Flash(Vec<u8>, Vec<(u32, u32)>);

    #[derive(Debug)]
    struct FlashErr;

    impl embedded_storage::nor_flash::NorFlashError for FlashErr {
        fn kind(&self) -> embedded_storage::nor_flash::NorFlashErrorKind {
            embedded_storage::nor_flash::NorFlashErrorKind::OutOfBounds
        }
    }

    impl embedded_storage::nor_flash::ErrorType for Flash {
        type Error = FlashErr;
    }

    impl embedded_storage::nor_flash::ReadNorFlash for Flash {
        const READ_SIZE: usize = 1;
        fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), FlashErr> {
            let o = offset as usize;
            bytes.copy_from_slice(self.0.get(o..o + bytes.len()).ok_or(FlashErr)?);
            Ok(())
        }
        fn capacity(&self) -> usize {
            self.0.len()
        }
    }

    impl embedded_storage::nor_flash::NorFlash for Flash {
        const WRITE_SIZE: usize = 1;
        const ERASE_SIZE: usize = 4096;
        fn erase(&mut self, from: u32, to: u32) -> Result<(), FlashErr> {
            self.1.push((from, to));
            self.0.get_mut(from as usize..to as usize).ok_or(FlashErr)?.fill(0xff);
            Ok(())
        }
        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), FlashErr> {
            let o = offset as usize;
            for (d, s) in self.0.get_mut(o..o + bytes.len()).ok_or(FlashErr)?.iter_mut().zip(bytes) {
                *d &= s;
            }
            Ok(())
        }
    }

    #[test]
    fn a_hal_flash_is_a_blocking_nor() {
        assert_eq!(<HalNor<Flash> as BlockingNor>::WRITE_SIZE, 256, "1-byte writes are raised to a program page");
        assert_eq!(<HalNor<Flash> as BlockingNor>::ERASE_SIZE, 4096);
        let mut f = HalNor(Flash(vec![0u8; 64 * 1024], Vec::new()));
        assert_eq!(f.capacity(), 64 * 1024);
        f.erase(4096, 8192).unwrap();
        f.write(4096, &[0x5a; 256]).unwrap();
        let mut b = [0u8; 257];
        f.read(4096, &mut b).unwrap();
        assert!(b[..256].iter().all(|&x| x == 0x5a));
        assert_eq!(b[256], 0xff, "erased, not written");
        assert!(f.read(64 * 1024 - 1, &mut b).is_err(), "a HAL error is a NorFail");
    }

    /// A range erase reaches the HAL one sector per call, in ascending order: a HAL that erases with interrupts off (embassy-rp) keeps
    /// them off for one sector at a time.  A failing sector stops the erase there.
    #[test]
    fn a_range_erase_is_one_hal_call_per_sector() {
        let mut f = HalNor(Flash(vec![0u8; 64 * 1024], Vec::new()));
        f.erase(8192, 8192 + 3 * 4096).unwrap();
        assert_eq!(f.0 .1, vec![(8192, 12288), (12288, 16384), (16384, 20480)]);
        assert!(f.0 .0[8192..20480].iter().all(|&x| x == 0xff) && f.0 .0[8191] == 0 && f.0 .0[20480] == 0);
        f.0 .1.clear();
        assert!(f.erase(56 * 1024, 72 * 1024).is_err(), "past the end");
        assert_eq!(f.0 .1.len(), 3, "the two sectors that exist, then the failing one; nothing after it");
    }

    /// The same flash behind the async HAL traits: every operation yields once before it runs, as a DMA or interrupt driven flash would.
    struct AsyncFlash(Flash);

    impl embedded_storage_async::nor_flash::ErrorType for AsyncFlash {
        type Error = FlashErr;
    }

    impl embedded_storage_async::nor_flash::ReadNorFlash for AsyncFlash {
        const READ_SIZE: usize = 1;
        async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), FlashErr> {
            embassy_futures::yield_now().await;
            embedded_storage::nor_flash::ReadNorFlash::read(&mut self.0, offset, bytes)
        }
        fn capacity(&self) -> usize {
            self.0 .0.len()
        }
    }

    impl embedded_storage_async::nor_flash::NorFlash for AsyncFlash {
        const WRITE_SIZE: usize = 1;
        const ERASE_SIZE: usize = 4096;
        async fn erase(&mut self, from: u32, to: u32) -> Result<(), FlashErr> {
            embassy_futures::yield_now().await;
            embedded_storage::nor_flash::NorFlash::erase(&mut self.0, from, to)
        }
        async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), FlashErr> {
            embassy_futures::yield_now().await;
            embedded_storage::nor_flash::NorFlash::write(&mut self.0, offset, bytes)
        }
    }

    /// The media over an async HAL flash awaits it: while the flash is busy another task runs (here, one that counts its turns), where
    /// `block_on` would have held up the executor for the whole format.  Erases still go one sector per HAL call, and the pages work.
    #[test]
    fn an_async_hal_flash_does_not_hold_up_the_executor() {
        use core::cell::Cell;
        use nvme_rs::nand_driver::NandDriver;
        use nvme_rs::nor_nand::{AsyncHalNor, AsyncNor, NorNand, NOR_NAND_BYTES};
        assert_eq!(<AsyncHalNor<AsyncFlash> as AsyncNor>::WRITE_SIZE, 256);
        let flash = AsyncHalNor(AsyncFlash(Flash(vec![0u8; NOR_NAND_BYTES], Vec::new())));
        let (done, turns) = (Cell::new(false), Cell::new(0u32));
        let (nand, ()) = embassy_futures::block_on(embassy_futures::join::join(
            async {
                let r = NorNand::format_async(flash, 0).await;
                done.set(true);
                r
            },
            async {
                while !done.get() {
                    turns.set(turns.get() + 1);
                    embassy_futures::yield_now().await;
                }
            },
        ));
        let mut nand = nand.expect("format");
        assert!(turns.get() > 100, "the other task ran while the flash was busy: {} turns", turns.get());
        let page = vec![0xA5u8; nvme_rs::config::PAGE_SIZE];
        let mut back = vec![0u8; nvme_rs::config::PAGE_SIZE];
        embassy_futures::block_on(async {
            assert_eq!(nand.program(0, &page, 7, 1).await, nvme_rs::nand::NandStatus::Ok);
            assert_eq!(nand.read(0, &mut back).await.status, nvme_rs::nand::NandStatus::Ok);
        });
        assert_eq!(back, page);
        let erases = &nand.into_flash().0 .0 .1;
        assert!(erases.iter().all(|&(a, b)| b - a == 4096), "one HAL call per sector");
    }
}

// ---- embassy-usb CdcAcmClass ------------------------------------------------------------------------------------------------------

#[allow(dead_code)]
fn cdc_acm_is_a_usb_serial<'d, D: embassy_usb::driver::Driver<'d>>(c: embassy_usb::class::cdc_acm::CdcAcmClass<'d, D>) -> impl nvme_rs::usb::UsbSerial + use<'d, D> {
    c
}
