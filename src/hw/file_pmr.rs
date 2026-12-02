//! The Persistent Memory Region kept in a file (`pmr.img`): exactly [`PMR_SIZE`] bytes, written through whenever bytes become durable.

use std::fs::OpenOptions;
use std::vec::Vec;
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

use crate::pmr::{PmrBacking, PMR_SIZE};

pub struct PmrFile {
    path: PathBuf,
}

impl PmrFile {
    pub fn new(path: impl AsRef<Path>) -> Self {
        PmrFile { path: path.as_ref().to_path_buf() }
    }
}

impl PmrBacking for PmrFile {
    fn load(&mut self) -> Result<Option<Vec<u8>>, ()> {
        let mut f = match OpenOptions::new().read(true).open(&self.path) {
            Ok(f) => f,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(_) => return Err(()),
        };
        let mut b = Vec::new();
        f.read_to_end(&mut b).map_err(|_| ())?;
        match b.len() {
            0 => Ok(None),
            PMR_SIZE => Ok(Some(b)),
            _ => Err(()), // not a PMR image of this size
        }
    }

    fn store(&mut self, off: usize, data: &[u8]) -> Result<(), ()> {
        let mut f = OpenOptions::new().write(true).create(true).truncate(false).open(&self.path).map_err(|_| ())?;
        f.set_len(PMR_SIZE as u64).map_err(|_| ())?;
        f.seek(SeekFrom::Start(off as u64)).map_err(|_| ())?;
        f.write_all(data).map_err(|_| ())
    }
}
