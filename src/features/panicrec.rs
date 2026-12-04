//! Panic record: what the firmware leaves behind when it panics, found again at the next boot.
//!
//! A panic stops the executor, so nothing asynchronous can run.  The record is therefore built into a fixed buffer without the heap and written with
//! a **blocking** flash driver ([`PanicFlash`], three methods a board implements over its flash controller or ROM routines) into the **last erase
//! sector** of the NOR flash, which the NOR record log ([`crate::nor`]) never uses when the flash is larger than its layout (the sector is left alone
//! otherwise: there is then no panic storage).
//!
//! ```ignore
//! #[panic_handler]
//! fn panic(info: &core::panic::PanicInfo) -> ! {
//!     let rec = PanicRecord::from_info(info, uptime_ms());
//!     let _ = panicrec::persist(&mut MyBlockingFlash::steal(), &rec);   // erase the sector, write the record
//!     cortex_m::peripheral::SCB::sys_reset()
//! }
//! ```
//!
//! **Record** (little endian, at most [`PANIC_REC_MAX`] bytes, padded to the flash's write size): a 32 byte header (magic `PNC1`, length,
//! version, CRC-32 over everything after the CRC field, uptime in ms, source line, lengths of the three texts) followed by the source file, the
//! message and the tail of the text log ring (`log-text`).  A write cut short by the power or the reset fails the CRC and is ignored; an erase cut
//! short leaves a sector that is neither blank nor valid, which also reads as "no record".
//!
//! **At boot** ([`Ssd::nor_boot`]): a valid record is kept in RAM (`Ssd::panic_last`, shell command `panic`), the boot counts as an unsafe shutdown
//! (the NOR clean flag is not set after a panic anyway), an event goes to the internal trace and the persistent event log (`pel`), and a
//! controller-initiated telemetry snapshot is taken.  The record stays in flash until `panic clear` (shell) or `Ssd::panic_clear` and is replaced by
//! a newer one.
//!
//! **Without a panic handler**: [`Ssd::panic_save`] writes the same record through the asynchronous NOR path (fatal errors the firmware detects
//! itself, tests).
//!
//! Tested only on the simulated NOR chip with power-cut injection; a real Cortex-M hard fault, a stack overflow, a panic inside an interrupt or
//! while the flash controller is busy with another operation are not covered (`docs/PANIC.md`).

use alloc::vec::Vec;
use core::fmt::{self, Write};

use crate::nor::{NorFlash, NorStore};
use crate::system::Ssd;
use crate::util::bytes::{get_u16 as le16, get_u32 as le32};
use crate::util::crc::crc32_parts;

pub const PANIC_REC_MAX: usize = 1024;
const MAGIC: u32 = 0x3143_4E50; // "PNC1"
const VERSION: u8 = 1;
const HDR: usize = 32;
const FILE_MAX: usize = 80;
const MSG_MAX: usize = 400;
/// Persistent event log event type for a panic found at boot (vendor specific range).
pub const ET_PANIC: u8 = 0xC0;

/// A blocking flash for the panic handler: what `embedded_storage::nor_flash::NorFlash` is, with the sizes as constants.
pub trait PanicFlash {
    const WRITE_SIZE: usize = 4;
    const ERASE_SIZE: usize = 4096;
    fn capacity(&self) -> usize;
    #[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), ()>;
    #[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
    fn erase(&mut self, from: u32, to: u32) -> Result<(), ()>;
    #[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), ()>;
}

/// Adapter: a [`NorFlash`] whose futures complete without waiting on a timer or an interrupt (a polling driver) used as a [`PanicFlash`].  The simulated
/// chip waits on the simulated clock and cannot be used this way: tests use [`persist_async`] inside `sim::run`.
#[derive(Debug)]
pub struct BlockOn<F: NorFlash>(pub F);

impl<F: NorFlash> PanicFlash for BlockOn<F> {
    const WRITE_SIZE: usize = F::WRITE_SIZE;
    const ERASE_SIZE: usize = F::ERASE_SIZE;
    fn capacity(&self) -> usize {
        self.0.capacity()
    }
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), ()> {
        embassy_futures::block_on(self.0.read(offset, buf)).map_err(|_| ())
    }
    fn erase(&mut self, from: u32, to: u32) -> Result<(), ()> {
        embassy_futures::block_on(self.0.erase(from, to)).map_err(|_| ())
    }
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), ()> {
        embassy_futures::block_on(self.0.write(offset, data)).map_err(|_| ())
    }
}

/// Where the record lives: the last erase sector, if the flash is big enough to leave it to the panic record.
#[must_use]
pub fn region(capacity: usize, erase_size: usize, used_below: usize) -> Option<u32> {
    let off = capacity.checked_sub(erase_size)?;
    (off >= used_below && erase_size >= 64).then_some(off as u32)
}

/// A writer into a byte slice that cuts the text at its end (on a character boundary).
struct Cut<'a> {
    b: &'a mut [u8],
    n: usize,
}

impl Write for Cut<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let room = self.b.len() - self.n;
        let mut k = s.len().min(room);
        while k > 0 && !s.is_char_boundary(k) {
            k -= 1;
        }
        self.b[self.n..self.n + k].copy_from_slice(&s.as_bytes()[..k]);
        self.n += k;
        Ok(())
    }
}

#[derive(Clone, Debug)]
pub struct PanicRecord {
    buf: [u8; PANIC_REC_MAX],
    len: usize,
}

impl PanicRecord {
    /// Build a record: `file:line`, a message and (with `log-text`) the newest lines of the text log ring.  No allocation.
    #[must_use]
    pub fn build(uptime_ms: u64, file: &str, line: u32, msg: fmt::Arguments<'_>) -> Self {
        let mut r = PanicRecord { buf: [0; PANIC_REC_MAX], len: HDR };
        let mut at = HDR;
        let file_len = {
            let mut w = Cut { b: &mut r.buf[at..at + FILE_MAX], n: 0 };
            // keep the end of a long path: it names the file
            let skip = file.len().saturating_sub(FILE_MAX);
            let skip = (skip..=file.len()).find(|&k| file.is_char_boundary(k)).unwrap_or(file.len());
            let _ = w.write_str(&file[skip..]);
            w.n
        };
        at += file_len;
        let msg_len = {
            let mut w = Cut { b: &mut r.buf[at..at + MSG_MAX], n: 0 };
            let _ = w.write_fmt(msg);
            w.n
        };
        at += msg_len;
        // the newest lines of the text log ring that fit, oldest first
        #[cfg(feature = "log-text")]
        let log_len = {
            let room = PANIC_REC_MAX - at;
            let mut w = Cut { b: &mut r.buf[at..at + room], n: 0 };
            crate::logring::for_each_newest(8, |t_ns, level, text| {
                let _ = writeln!(w, "{:>9} {} {}", t_ns / 1_000_000, crate::logring::level_name(level), text);
            });
            w.n
        };
        #[cfg(not(feature = "log-text"))]
        let log_len = 0usize;
        at += log_len;
        r.len = at;
        r.buf[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        r.buf[4..6].copy_from_slice(&(at as u16).to_le_bytes());
        r.buf[6] = VERSION;
        r.buf[12..20].copy_from_slice(&uptime_ms.to_le_bytes());
        r.buf[20..24].copy_from_slice(&line.to_le_bytes());
        r.buf[24] = file_len as u8;
        r.buf[26..28].copy_from_slice(&(msg_len as u16).to_le_bytes());
        r.buf[28..30].copy_from_slice(&(log_len as u16).to_le_bytes());
        let crc = crc32_parts(&[&r.buf[12..at]]);
        r.buf[8..12].copy_from_slice(&crc.to_le_bytes());
        r
    }

    /// From a `PanicInfo` (the text is its `Display`: location and message).
    #[must_use]
    pub fn from_info(info: &core::panic::PanicInfo<'_>, uptime_ms: u64) -> Self {
        let (file, line) = info.location().map_or(("?", 0), |l| (l.file(), l.line()));
        Self::build(uptime_ms, file, line, format_args!("{info}"))
    }

    /// Read a record back; `None` for a blank sector, a torn write or anything that fails its CRC.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < HDR || le32(b, 0) != MAGIC || b[6] != VERSION || b[7] != 0 {
            return None;
        }
        let len = le16(b, 4) as usize;
        if !(HDR..=PANIC_REC_MAX).contains(&len) || len > b.len() {
            return None;
        }
        if crc32_parts(&[&b[12..len]]) != le32(b, 8) {
            return None;
        }
        let (f, m, l) = (b[24] as usize, le16(b, 26) as usize, le16(b, 28) as usize);
        if HDR + f + m + l != len {
            return None;
        }
        let mut r = PanicRecord { buf: [0; PANIC_REC_MAX], len };
        r.buf[..len].copy_from_slice(&b[..len]);
        Some(r)
    }

    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
    #[must_use]
    pub fn uptime_ms(&self) -> u64 {
        crate::util::bytes::get_u64(&self.buf, 12)
    }
    #[must_use]
    pub fn line(&self) -> u32 {
        le32(&self.buf, 20)
    }
    fn text(&self, from: usize, n: usize) -> &str {
        core::str::from_utf8(&self.buf[from..from + n]).unwrap_or("?")
    }
    #[must_use]
    pub fn file(&self) -> &str {
        self.text(HDR, self.buf[24] as usize)
    }
    #[must_use]
    pub fn message(&self) -> &str {
        self.text(HDR + self.buf[24] as usize, le16(&self.buf, 26) as usize)
    }
    /// The newest lines of the text log ring at the time of the panic (empty without `log-text`).
    #[must_use]
    pub fn log(&self) -> &str {
        let at = HDR + self.buf[24] as usize + le16(&self.buf, 26) as usize;
        self.text(at, le16(&self.buf, 28) as usize)
    }
}

impl fmt::Display for PanicRecord {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "panic at {}:{} (uptime {} ms)", self.file(), self.line(), self.uptime_ms())?;
        writeln!(f, "{}", self.message())?;
        if !self.log().is_empty() {
            writeln!(f, "-- last log lines --\n{}", self.log())?;
        }
        Ok(())
    }
}

/// Write `rec` into the panic sector with a blocking flash: erase, then write the padded record.  For the panic handler.
#[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
pub fn persist<F: PanicFlash>(flash: &mut F, rec: &PanicRecord) -> Result<(), ()> {
    let off = region(flash.capacity(), F::ERASE_SIZE, 0).ok_or(())?;
    let ws = F::WRITE_SIZE.max(1);
    let n = rec.len.div_ceil(ws) * ws;
    if n > PANIC_REC_MAX + 256 || n > F::ERASE_SIZE {
        return Err(());
    }
    let mut pad = [0xFFu8; PANIC_REC_MAX + 256];
    pad[..rec.len].copy_from_slice(rec.bytes());
    flash.erase(off, off + F::ERASE_SIZE as u32)?;
    flash.write(off, &pad[..n])
}

/// [`persist`] for an asynchronous flash (tests on the simulated chip; the firmware's own fatal-error path before the executor is gone).
#[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
pub async fn persist_async<F: NorFlash>(flash: &mut F, rec: &PanicRecord) -> Result<(), ()> {
    let off = region(flash.capacity(), F::ERASE_SIZE, 0).ok_or(())?;
    let ws = F::WRITE_SIZE.max(1);
    let n = rec.len.div_ceil(ws) * ws;
    if n > PANIC_REC_MAX + 256 || n > F::ERASE_SIZE {
        return Err(());
    }
    let mut pad = [0xFFu8; PANIC_REC_MAX + 256];
    pad[..rec.len].copy_from_slice(rec.bytes());
    flash.erase(off, off + F::ERASE_SIZE as u32).await.map_err(|_| ())?;
    flash.write(off, &pad[..n]).await.map_err(|_| ())
}

/// Read the record of a previous panic, if the sector holds a valid one.
pub fn load<F: PanicFlash>(flash: &mut F) -> Option<PanicRecord> {
    let off = region(flash.capacity(), F::ERASE_SIZE, 0)?;
    let mut b = [0u8; PANIC_REC_MAX];
    flash.read(off, &mut b).ok()?;
    PanicRecord::parse(&b)
}

/// What the firmware keeps about the panic record (in `NorState`).
#[derive(Default, Debug)]
pub struct PanicState {
    pub(crate) last: core::cell::RefCell<Option<PanicRecord>>,
    /// A record waiting to be written by the NOR flush service.
    pub(crate) save: core::cell::RefCell<Option<PanicRecord>>,
    /// The record in flash is to be erased by the flush service.
    pub(crate) clear: core::cell::Cell<bool>,
    pub(crate) found_at_boot: core::cell::Cell<u32>,
}

impl Ssd {
    /// The record of the last panic found in flash (at boot, or one saved since), if any.
    pub fn panic_last(&self) -> Option<PanicRecord> {
        self.nor.panic.last.borrow().clone()
    }

    /// How many panic records were found at boot (0 or 1; kept for the shell and tests).
    pub fn panic_found_at_boot(&self) -> u32 {
        self.nor.panic.found_at_boot.get()
    }

    /// Queue `rec` to be written to the panic sector by the NOR flush service (the asynchronous path; a real panic uses [`persist`]).
    pub fn panic_save(&self, rec: PanicRecord) {
        *self.nor.panic.last.borrow_mut() = Some(rec.clone());
        *self.nor.panic.save.borrow_mut() = Some(rec);
        self.nor_touch(0);
    }

    /// Forget the record and erase it from flash (done by the NOR flush service).
    pub fn panic_clear(&self) {
        *self.nor.panic.last.borrow_mut() = None;
        *self.nor.panic.save.borrow_mut() = None;
        self.nor.panic.clear.set(true);
        self.nor_touch(0);
    }

    /// At boot: look for a record, tell the trace, the persistent event log and telemetry.
    pub(crate) async fn panic_boot<F: NorFlash>(&self, st: &mut NorStore<F>) {
        let used = st.layout_bytes();
        let Some(off) = region(st.capacity(), F::ERASE_SIZE, used) else { return };
        let mut b = alloc::vec![0u8; PANIC_REC_MAX];
        if st.flash_mut().read(off, &mut b).await.is_err() {
            return;
        }
        let Some(rec) = PanicRecord::parse(&b) else { return };
        self.nor.panic.found_at_boot.set(1);
        self.trace_fmt(format_args!("panic record from the previous run: {}:{} at {} ms: {}", rec.file(), rec.line(), rec.uptime_ms(), rec.message()));
        #[cfg(feature = "pel")]
        {
            let mut d = [0u8; 16];
            d[0..8].copy_from_slice(&rec.uptime_ms().to_le_bytes());
            d[8..12].copy_from_slice(&rec.line().to_le_bytes());
            self.pel_event(ET_PANIC, &d);
        }
        self.telemetry_capture_ctrl("firmware panic");
        *self.nor.panic.last.borrow_mut() = Some(rec);
    }

    /// Part of the NOR flush pass: write a queued record, or erase the sector.
    pub(crate) async fn panic_flush<F: NorFlash>(&self, st: &mut NorStore<F>) -> bool {
        let used = st.layout_bytes();
        let Some(off) = region(st.capacity(), F::ERASE_SIZE, used) else {
            self.nor.panic.save.borrow_mut().take();
            self.nor.panic.clear.set(false);
            return true;
        };
        let rec = self.nor.panic.save.borrow_mut().take();
        let clear = self.nor.panic.clear.replace(false);
        if rec.is_none() && !clear {
            return true;
        }
        let es = F::ERASE_SIZE as u32;
        if st.flash_mut().erase(off, off + es).await.is_err() {
            return false;
        }
        if let Some(rec) = rec {
            let ws = F::WRITE_SIZE.max(1);
            let n = rec.len.div_ceil(ws) * ws;
            let mut pad = Vec::new();
            pad.resize(n, 0xFFu8);
            pad[..rec.len].copy_from_slice(rec.bytes());
            return st.flash_mut().write(off, &pad).await.is_ok();
        }
        true
    }
}
