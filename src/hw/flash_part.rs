//! One NOR flash shared by several users, each in a region of its own (feature `nor-media`).
//!
//! A small board has one flash chip.  [`SharedNor`] takes it and hands out [`NorPart`]s: non-overlapping, erase-sector aligned
//! regions that each look like a whole flash starting at offset 0.  A part is a [`BlockingNor`] (for the media, `NorNand`, and the
//! fuse and PMR backings, `OtpNor` / `PmrNor`) and a [`NorFlash`](crate::nor::NorFlash) (for the NOR record log, `nor_worker`).
//!
//! ```ignore
//! let flash = SharedNor::new(HalNor(Flash::new_blocking(p.FLASH)));
//! let media = flash.part(1 << 20, NOR_NAND_BYTES)?;          // NorNand::open(media, 0)
//! let log   = flash.part(..., 512 * 1024)?;                   // nor_worker's slot
//! let fuses = flash.part(..., OtpNor::<Part>::BYTES)?;        // ssd.otp_attach_backing(Box::new(OtpNor::new(fuses)))
//! ```
//!
//! The parts share the chip through an `Rc<RefCell<_>>`: every operation is blocking and borrows the chip only for its own length, so
//! the parts can be used from different tasks of the one executor.  A part used as `NorFlash` reports the chip's own program size
//! ([`BlockingNor::RAW_WRITE_SIZE`]), not the 256 B pages the media is written in, so the record log does not pad every record to a page.

use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::RefCell;

use crate::nor::{NorError, NorFlash};
use crate::nor_nand::{BlockingNor, NorFail};

/// Why a part could not be made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum PartError {
    /// The base or the length is not a multiple of the erase sector, or the length is 0.
    Unaligned,
    /// The region runs past the end of the chip.
    OutOfBounds,
    /// The region overlaps a part handed out before.
    Overlaps,
}

impl core::fmt::Display for PartError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            PartError::Unaligned => f.write_str("partition not aligned to the erase sector, or empty"),
            PartError::OutOfBounds => f.write_str("partition runs past the end of the flash"),
            PartError::Overlaps => f.write_str("partition overlaps one handed out before"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for PartError {}

/// The flash chip, shared.
#[derive(Debug)]
pub struct SharedNor<F> {
    f: Rc<RefCell<F>>,
    taken: RefCell<Vec<(u32, u32)>>,
}

impl<F: BlockingNor> SharedNor<F> {
    pub fn new(f: F) -> Self {
        SharedNor { f: Rc::new(RefCell::new(f)), taken: RefCell::new(Vec::new()) }
    }

    /// Bytes of the whole chip.
    pub fn capacity(&self) -> usize {
        self.f.borrow().capacity()
    }

    /// The region `[base, base + len)` as a flash of its own.
    pub fn part(&self, base: u32, len: usize) -> Result<NorPart<F>, PartError> {
        let es = F::ERASE_SIZE;
        if len == 0 || !(base as usize).is_multiple_of(es) || !len.is_multiple_of(es) {
            return Err(PartError::Unaligned);
        }
        let end = base as usize + len;
        if end > self.capacity() {
            return Err(PartError::OutOfBounds);
        }
        let end = end as u32;
        let mut t = self.taken.borrow_mut();
        if t.iter().any(|&(b, e)| base < e && b < end) {
            return Err(PartError::Overlaps);
        }
        t.push((base, end));
        Ok(NorPart { f: self.f.clone(), base, len: len as u32 })
    }

    /// The regions handed out, `(base, end)`, in the order they were.
    pub fn parts(&self) -> Vec<(u32, u32)> {
        self.taken.borrow().clone()
    }
}

/// A region of a [`SharedNor`]; offsets are from its start.
#[derive(Debug)]
pub struct NorPart<F> {
    f: Rc<RefCell<F>>,
    base: u32,
    len: u32,
}

impl<F> NorPart<F> {
    /// Where the region starts on the chip.
    #[must_use]
    pub fn base(&self) -> u32 {
        self.base
    }
    #[must_use]
    pub fn len(&self) -> usize {
        self.len as usize
    }
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    fn span(&self, off: u32, n: usize) -> Option<u32> {
        let end = u64::from(off).checked_add(n as u64)?;
        (end <= u64::from(self.len)).then_some(self.base + off)
    }
}

impl<F: BlockingNor> BlockingNor for NorPart<F> {
    const WRITE_SIZE: usize = F::WRITE_SIZE;
    const ERASE_SIZE: usize = F::ERASE_SIZE;
    const RAW_WRITE_SIZE: usize = F::RAW_WRITE_SIZE;
    fn capacity(&self) -> usize {
        self.len as usize
    }
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NorFail> {
        let at = self.span(offset, buf.len()).ok_or(NorFail)?;
        self.f.borrow_mut().read(at, buf)
    }
    fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail> {
        if from > to {
            return Err(NorFail);
        }
        let at = self.span(from, (to - from) as usize).ok_or(NorFail)?;
        self.f.borrow_mut().erase(at, at + (to - from))
    }
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail> {
        let at = self.span(offset, data.len()).ok_or(NorFail)?;
        self.f.borrow_mut().write(at, data)
    }
}

impl<F: BlockingNor> NorFlash for NorPart<F> {
    const WRITE_SIZE: usize = F::RAW_WRITE_SIZE;
    const ERASE_SIZE: usize = F::ERASE_SIZE;
    fn capacity(&self) -> usize {
        self.len as usize
    }
    fn name(&self) -> &'static str {
        "a region of the board's flash"
    }
    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), NorError> {
        let at = self.span(offset, bytes.len()).ok_or(NorError::OutOfBounds)?;
        self.f.borrow_mut().read(at, bytes).map_err(|_| NorError::Failed)
    }
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), NorError> {
        let es = F::ERASE_SIZE as u32;
        if !from.is_multiple_of(es) || !to.is_multiple_of(es) || from > to {
            return Err(NorError::Unaligned);
        }
        let at = self.span(from, (to - from) as usize).ok_or(NorError::OutOfBounds)?;
        self.f.borrow_mut().erase(at, at + (to - from)).map_err(|_| NorError::Failed)
    }
    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NorError> {
        let ws = F::RAW_WRITE_SIZE as u32;
        if !offset.is_multiple_of(ws) || !(bytes.len() as u32).is_multiple_of(ws) {
            return Err(NorError::Unaligned);
        }
        let at = self.span(offset, bytes.len()).ok_or(NorError::OutOfBounds)?;
        self.f.borrow_mut().write(at, bytes).map_err(|_| NorError::Failed)
    }
}
