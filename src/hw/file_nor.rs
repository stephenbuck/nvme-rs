//! The NOR flash in a file (feature `file-media`, needs `std`): [`FileNor`] is a [`NorFlash`](crate::nor::NorFlash) over an ordinary file, so what the
//! controller keeps in NOR (SMART counters, the error log, saved features, the firmware slot table and images; `docs/NOR.md`) survives between runs.
//!
//! ```ignore
//! ssd.drive_with_nor(FileNor::open_or_create("nor.img")?, async { ... }).await?;
//! ```
//!
//! The chip model is that of `SimNor` without the power-cut injection: 4096 byte erase sectors, 4 byte write granularity, programming can only turn ones into
//! zeros (a write is ANDed with what is there), erase sets a sector to ones, reads and erases and programs take virtual time.  An erased byte is `0xFF`; the file
//! stores the *complement* of the chip's bytes, so a sparse or newly created file reads as an erased chip and takes no disk until written.  Every program
//! and erase is followed by `sync_data`.  Written and run on a PC only.

use std::fs::{File, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::Path;

use alloc::format;
use alloc::vec;

use crate::config::*;
use crate::nor::{NorError, NorFlash};
use crate::time::sleep_ns;

const SECTOR: usize = 4096;

/// Size of the chip: the record log, three firmware image slots, and a little room (the layout `SimNor`'s tests use).
pub const FILE_NOR_SIZE: usize = NOR_LOG_SECTORS * SECTOR + 3 * FW_IMAGE_MAX + 8 * SECTOR;

pub struct FileNor {
    f: File,
    size: usize,
}

impl FileNor {
    /// Open an existing image (its size must be [`FILE_NOR_SIZE`]).
    pub fn open(path: impl AsRef<Path>) -> std::io::Result<Self> {
        let f = OpenOptions::new().read(true).write(true).open(path)?;
        Self::from_file(f)
    }

    /// `open`, or create an erased chip if the file is not there.
    pub fn open_or_create(path: impl AsRef<Path>) -> std::io::Result<Self> {
        let f = OpenOptions::new().read(true).write(true).create(true).truncate(false).open(path)?;
        if f.metadata()?.len() == 0 {
            f.set_len(FILE_NOR_SIZE as u64)?; // sparse zeros = erased
        }
        Self::from_file(f)
    }

    fn from_file(f: File) -> std::io::Result<Self> {
        let len = f.metadata()?.len() as usize;
        if len != FILE_NOR_SIZE {
            return Err(std::io::Error::new(std::io::ErrorKind::InvalidData, format!("NOR image is {len} bytes, expected {FILE_NOR_SIZE}")));
        }
        Ok(FileNor { f, size: len })
    }
}

impl NorFlash for FileNor {
    const WRITE_SIZE: usize = 4;
    const ERASE_SIZE: usize = SECTOR;
    fn name(&self) -> &'static str {
        "NOR image in a host file"
    }

    fn capacity(&self) -> usize {
        self.size
    }

    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), NorError> {
        let o = offset as usize;
        if o + bytes.len() > self.size {
            return Err(NorError::OutOfBounds);
        }
        self.f.seek(SeekFrom::Start(o as u64)).map_err(|_| NorError::Failed)?;
        self.f.read_exact(bytes).map_err(|_| NorError::Failed)?;
        for b in bytes.iter_mut() {
            *b = !*b;
        }
        Ok(())
    }

    async fn erase(&mut self, from: u32, to: u32) -> Result<(), NorError> {
        let (f, t) = (from as usize, to as usize);
        if f % SECTOR != 0 || t % SECTOR != 0 || f > t {
            return Err(NorError::Unaligned);
        }
        if t > self.size {
            return Err(NorError::OutOfBounds);
        }
        let zeros = vec![0u8; SECTOR];
        for sec in f / SECTOR..t / SECTOR {
            self.f.seek(SeekFrom::Start((sec * SECTOR) as u64)).map_err(|_| NorError::Failed)?;
            self.f.write_all(&zeros).map_err(|_| NorError::Failed)?;
        }
        self.f.sync_data().map_err(|_| NorError::Failed)?;
        sleep_ns((t - f) as u64 / SECTOR as u64 * NOR_ERASE_NS).await;
        Ok(())
    }

    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NorError> {
        let o = offset as usize;
        if o % Self::WRITE_SIZE != 0 || bytes.len() % Self::WRITE_SIZE != 0 {
            return Err(NorError::Unaligned);
        }
        if o + bytes.len() > self.size {
            return Err(NorError::OutOfBounds);
        }
        // stored = !chip; chip' = chip & new  =>  stored' = stored | !new
        let mut cur = vec![0u8; bytes.len()];
        self.f.seek(SeekFrom::Start(o as u64)).map_err(|_| NorError::Failed)?;
        self.f.read_exact(&mut cur).map_err(|_| NorError::Failed)?;
        for (c, &n) in cur.iter_mut().zip(bytes) {
            *c |= !n;
        }
        self.f.seek(SeekFrom::Start(o as u64)).map_err(|_| NorError::Failed)?;
        self.f.write_all(&cur).map_err(|_| NorError::Failed)?;
        self.f.sync_data().map_err(|_| NorError::Failed)?;
        sleep_ns(bytes.len() as u64 * NOR_PROG_BYTE_NS).await;
        Ok(())
    }
}
