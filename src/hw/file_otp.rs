//! The fuse array in a file (features `otp` and `file-media`, needs `std`): [`OtpFile`] is an [`OtpBacking`](crate::otp::OtpBacking).
//!
//! ```ignore
//! ssd.otp_attach_backing(Box::new(OtpFile::new("otp.bin")))?;
//! ```
//!
//! The array is written through after every change (`File::sync_data`), so a blown fuse is in the file when the command that blew it completes.  Fuses
//! only go from 0 to 1, and the file enforces it: a store that would clear a bit that is blown in the file is refused (`BackingError::WouldClear`), so a
//! bug or a stale copy cannot un-blow the lifecycle, the keys or the locks.  A file that does not check out (size, magic, CRC) is `Corrupt`, never
//! mistaken for a blank chip: a damaged OTP file stops the drive from claiming a fresh lifecycle.
//!
//! Layout, little endian, 300 bytes: `"SSDOTP01"`, version u32, word count u32, 64 words, programs / bits blown / rejected (u64 each), CRC-32 of all that
//! comes before.  The UDS is in this file in the clear, as a fuse is in silicon: protect the file like the key it holds.  Written and run on a PC only.

use alloc::vec::Vec;
use std::fs::OpenOptions;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};

use crate::otp::{BackingError, OtpBacking, OtpStats, OTP_WORDS};
use crate::util::crc::crc32;

const MAGIC: &[u8; 8] = b"SSDOTP01";
const VERSION: u32 = 1;
const LEN: usize = 8 + 4 + 4 + 4 * OTP_WORDS + 24 + 4;

pub struct OtpFile {
    path: PathBuf,
}

impl OtpFile {
    pub fn new(path: impl AsRef<Path>) -> Self {
        OtpFile { path: path.as_ref().to_path_buf() }
    }

    fn read_file(&self) -> Result<Option<([u32; OTP_WORDS], OtpStats)>, BackingError> {
        let mut f = match OpenOptions::new().read(true).open(&self.path) {
            Ok(f) => f,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(_) => return Err(BackingError::Io),
        };
        let mut b = Vec::new();
        f.read_to_end(&mut b).map_err(|_| BackingError::Io)?;
        if b.is_empty() {
            return Ok(None); // created but never written
        }
        if b.len() != LEN || &b[0..8] != MAGIC {
            return Err(BackingError::Corrupt);
        }
        if crate::util::bytes::get_u32(&b, LEN - 4) != crc32(&b[..LEN - 4]) {
            return Err(BackingError::Corrupt);
        }
        if crate::util::bytes::get_u32(&b, 8) != VERSION || crate::util::bytes::get_u32(&b, 12) as usize != OTP_WORDS {
            return Err(BackingError::Corrupt);
        }
        let mut w = [0u32; OTP_WORDS];
        for (i, x) in w.iter_mut().enumerate() {
            *x = crate::util::bytes::get_u32(&b, 16 + 4 * i);
        }
        let o = 16 + 4 * OTP_WORDS;
        let g = |k: usize| crate::util::bytes::get_u64(&b, o + 8 * k);
        Ok(Some((w, OtpStats { programs: g(0), bits_blown: g(1), rejected: g(2) })))
    }
}

impl OtpBacking for OtpFile {
    fn load(&mut self) -> Result<Option<([u32; OTP_WORDS], OtpStats)>, BackingError> {
        self.read_file()
    }

    fn store(&mut self, w: &[u32; OTP_WORDS], stats: &OtpStats) -> Result<(), BackingError> {
        if let Some((old, _)) = self.read_file()? {
            if old.iter().zip(w).any(|(o, n)| o & !n != 0) {
                return Err(BackingError::WouldClear);
            }
        }
        let mut b = Vec::with_capacity(LEN);
        b.extend_from_slice(MAGIC);
        b.extend_from_slice(&VERSION.to_le_bytes());
        b.extend_from_slice(&(OTP_WORDS as u32).to_le_bytes());
        for x in w {
            b.extend_from_slice(&x.to_le_bytes());
        }
        for v in [stats.programs, stats.bits_blown, stats.rejected] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        let c = crc32(&b);
        b.extend_from_slice(&c.to_le_bytes());
        debug_assert_eq!(b.len(), LEN);
        let mut f = OpenOptions::new().write(true).create(true).truncate(false).open(&self.path).map_err(|_| BackingError::Io)?;
        f.write_all(&b).map_err(|_| BackingError::Io)?;
        f.sync_data().map_err(|_| BackingError::Io)?;
        Ok(())
    }
}
