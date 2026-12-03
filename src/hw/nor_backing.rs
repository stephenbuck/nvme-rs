//! The fuse array and the Persistent Memory Region in a region of a NOR flash (feature `nor-media`, with `otp` / `pmr`): the backings a
//! board uses where the host uses files (`file_otp.rs`, `file_pmr.rs`).  Give each a [`NorPart`](crate::flash_part::NorPart) of the
//! board's flash, or any [`BlockingNor`].
//!
//! Both rest on a [`Ring`]: two erase sectors of fixed-size records `magic | seq | payload | crc32`, appended in order; the newest record
//! that checks out wins.  When a sector is full the other one is erased and written next, so the newest record is never in a sector that is
//! being erased, and a record torn by a power cut fails its CRC and is ignored.
//!
//! * [`OtpNor`] (2 sectors): every record holds the whole fuse array and the counters.  A store that would clear a blown fuse is refused.
//! * [`PmrNor`] (`PMR_SIZE` + 3 sectors): the region's bytes in place, one spare sector and a ring of journal records.  A sector is changed
//!   by writing its new contents to the spare, appending a record (sector, CRC of the contents), then erasing and writing the sector
//!   itself.  At load, a sector whose CRC is not the newest record's is copied back from the spare, so a power cut at any point leaves
//!   either the old or the new contents of the sector being changed.  Each change costs two erases of 4 KiB.

use alloc::vec;
use alloc::vec::Vec;

use crate::nor_nand::BlockingNor;
use crate::util::crc::crc32;

const MAGIC: u32 = 0x5247_4E52; // "RNGR"

/// The flash failed a read, a program or an erase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FlashIoError;

impl core::fmt::Display for FlashIoError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("flash read, program or erase failed")
    }
}

impl core::error::Error for FlashIoError {}

/// Two sectors of records at `base` of a flash.
#[derive(Clone, Debug)]
pub struct Ring {
    base: u32,
    es: usize,
    /// Bytes per record (rounded up to the program size).
    slot: usize,
    payload: usize,
    /// Sequence number of the newest record (0: none).
    seq: u32,
    /// Where the next record goes: (sector 0 / 1, slot).
    next: (usize, usize),
}

impl Ring {
    pub fn new<F: BlockingNor>(base: u32, payload: usize) -> Self {
        let slot = (payload + 12).div_ceil(F::WRITE_SIZE) * F::WRITE_SIZE;
        assert!(slot <= F::ERASE_SIZE, "a record must fit an erase sector");
        Ring { base, es: F::ERASE_SIZE, slot, payload, seq: 0, next: (0, 0) }
    }

    /// Bytes the ring takes.
    pub const fn bytes(es: usize) -> usize {
        2 * es
    }

    fn per(&self) -> usize {
        self.es / self.slot
    }

    fn at(&self, s: usize, i: usize) -> u32 {
        self.base + (s * self.es + i * self.slot) as u32
    }

    /// Find the newest record; `Ok(None)` when there is none.  Sets where the next one goes.
    pub fn scan<F: BlockingNor>(&mut self, f: &mut F) -> Result<Option<Vec<u8>>, FlashIoError> {
        let mut b = vec![0u8; self.slot];
        let mut best: Option<(u32, usize, usize, Vec<u8>)> = None;
        for s in 0..2 {
            for i in 0..self.per() {
                f.read(self.at(s, i), &mut b).map_err(|_| FlashIoError)?;
                if let Some(seq) = self.check(&b) {
                    if best.as_ref().is_none_or(|x| seq > x.0) {
                        best = Some((seq, s, i, b[8..8 + self.payload].to_vec()));
                    }
                }
            }
        }
        match best {
            None => {
                self.seq = 0;
                self.next = (0, 0);
                Ok(None)
            }
            Some((seq, s, i, p)) => {
                self.seq = seq;
                self.next = (s, i + 1);
                Ok(Some(p))
            }
        }
    }

    fn check(&self, b: &[u8]) -> Option<u32> {
        let n = 8 + self.payload;
        let g = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        (g(0) == MAGIC && g(n) == crc32(&b[..n])).then(|| g(4))
    }

    /// Append a record.  The ring must have been scanned.
    pub fn append<F: BlockingNor>(&mut self, f: &mut F, payload: &[u8]) -> Result<(), FlashIoError> {
        debug_assert_eq!(payload.len(), self.payload);
        let mut b = vec![0xFFu8; self.slot];
        let n = 8 + self.payload;
        b[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        b[4..8].copy_from_slice(&(self.seq + 1).to_le_bytes());
        b[8..n].copy_from_slice(payload);
        let c = crc32(&b[..n]);
        b[n..n + 4].copy_from_slice(&c.to_le_bytes());
        let mut probe = vec![0u8; self.slot];
        loop {
            let (s, i) = self.next;
            if i >= self.per() || self.seq == 0 && s == 0 && i == 0 {
                // a fresh sector: the other one (or the first, for an empty ring) is erased first
                let t = if self.seq == 0 && i == 0 { 0 } else { 1 - s };
                let a = self.at(t, 0);
                f.erase(a, a + self.es as u32).map_err(|_| FlashIoError)?;
                self.next = (t, 0);
            } else {
                // a slot left half-written by a cut is not blank: skip it
                f.read(self.at(s, i), &mut probe).map_err(|_| FlashIoError)?;
                if probe.iter().all(|&x| x == 0xFF) {
                    break;
                }
                self.next = (s, i + 1);
                continue;
            }
            break;
        }
        let (s, i) = self.next;
        f.write(self.at(s, i), &b).map_err(|_| FlashIoError)?;
        self.seq += 1;
        self.next = (s, i + 1);
        Ok(())
    }
}

// ---- fuses ---------------------------------------------------------------------------------------------------------------------------

#[cfg(feature = "otp")]
pub use otp::OtpNor;

#[cfg(feature = "otp")]
mod otp {
    use super::*;
    use crate::otp::{BackingError, OtpBacking, OtpStats, OTP_WORDS};

    const PAYLOAD: usize = 4 * OTP_WORDS + 24;

    /// The fuse array in two sectors of a flash.
    #[derive(Debug)]
    pub struct OtpNor<F: BlockingNor> {
        f: F,
        ring: Ring,
        /// What the flash holds (after the first load or store).
        held: Option<[u32; OTP_WORDS]>,
        scanned: bool,
    }

    impl<F: BlockingNor> OtpNor<F> {
        /// Flash bytes it uses (from offset 0 of `f`).
        pub const BYTES: usize = Ring::bytes(F::ERASE_SIZE);

        pub fn new(f: F) -> Self {
            OtpNor { f, ring: Ring::new::<F>(0, PAYLOAD), held: None, scanned: false }
        }

        pub fn into_flash(self) -> F {
            self.f
        }

        fn read(&mut self) -> Result<Option<([u32; OTP_WORDS], OtpStats)>, BackingError> {
            let p = self.ring.scan(&mut self.f).map_err(|_| BackingError::Io)?;
            self.scanned = true;
            let Some(p) = p else {
                self.held = None;
                return Ok(None);
            };
            let mut w = [0u32; OTP_WORDS];
            for (i, x) in w.iter_mut().enumerate() {
                *x = crate::util::bytes::get_u32(&p, 4 * i);
            }
            let o = 4 * OTP_WORDS;
            let g = |k: usize| crate::util::bytes::get_u64(&p, o + 8 * k);
            self.held = Some(w);
            Ok(Some((w, OtpStats { programs: g(0), bits_blown: g(1), rejected: g(2) })))
        }
    }

    impl<F: BlockingNor> OtpBacking for OtpNor<F> {
        fn load(&mut self) -> Result<Option<([u32; OTP_WORDS], OtpStats)>, BackingError> {
            self.read()
        }

        fn store(&mut self, w: &[u32; OTP_WORDS], stats: &OtpStats) -> Result<(), BackingError> {
            if !self.scanned {
                self.read()?;
            }
            if let Some(old) = &self.held {
                if old.iter().zip(w).any(|(o, n)| o & !n != 0) {
                    return Err(BackingError::WouldClear);
                }
            }
            let mut p = Vec::with_capacity(PAYLOAD);
            for x in w {
                p.extend_from_slice(&x.to_le_bytes());
            }
            for v in [stats.programs, stats.bits_blown, stats.rejected] {
                p.extend_from_slice(&v.to_le_bytes());
            }
            self.ring.append(&mut self.f, &p).map_err(|_| BackingError::Io)?;
            self.held = Some(*w);
            Ok(())
        }
    }
}

// ---- persistent memory region ----------------------------------------------------------------------------------------------------------

#[cfg(feature = "pmr")]
pub use pmr::PmrNor;

#[cfg(feature = "pmr")]
mod pmr {
    use super::*;
    use crate::pmr::{PmrBacking, PMR_SIZE};

    /// The region's bytes in a flash: the journal ring, a spare sector, then `PMR_SIZE` bytes in place.
    #[derive(Debug)]
    pub struct PmrNor<F: BlockingNor> {
        f: F,
        ring: Ring,
        scanned: bool,
        sec: Vec<u8>,
    }

    impl<F: BlockingNor> PmrNor<F> {
        /// Flash bytes it uses (from offset 0 of `f`).
        pub const BYTES: usize = Ring::bytes(F::ERASE_SIZE) + F::ERASE_SIZE + PMR_SIZE;
        const SPARE: u32 = Ring::bytes(F::ERASE_SIZE) as u32;
        const DATA: u32 = Self::SPARE + F::ERASE_SIZE as u32;
        const _FIT: () = assert!(PMR_SIZE % F::ERASE_SIZE == 0, "the region is whole sectors");

        pub fn new(f: F) -> Self {
            let () = Self::_FIT;
            PmrNor { f, ring: Ring::new::<F>(0, 8), scanned: false, sec: vec![0; F::ERASE_SIZE] }
        }

        pub fn into_flash(self) -> F {
            self.f
        }

        fn sector(k: usize) -> u32 {
            Self::DATA + (k * F::ERASE_SIZE) as u32
        }

        fn rewrite(&mut self, at: u32) -> Result<(), ()> {
            let es = F::ERASE_SIZE as u32;
            self.f.erase(at, at + es).map_err(|_| ())?;
            self.f.write(at, &self.sec).map_err(|_| ())
        }

        /// Scan the journal and finish a sector change a power cut interrupted.  `false`: never written.
        fn recover(&mut self) -> Result<bool, ()> {
            let r = self.ring.scan(&mut self.f).map_err(|_| ())?;
            self.scanned = true;
            let Some(p) = r else { return Ok(false) };
            let k = crate::util::bytes::get_u32(&p, 0) as usize;
            let c = crate::util::bytes::get_u32(&p, 4);
            if k < PMR_SIZE / F::ERASE_SIZE {
                self.f.read(Self::sector(k), &mut self.sec).map_err(|_| ())?;
                if crc32(&self.sec) != c {
                    self.f.read(Self::SPARE, &mut self.sec).map_err(|_| ())?;
                    if crc32(&self.sec) == c {
                        self.rewrite(Self::sector(k))?;
                    }
                }
            }
            Ok(true)
        }
    }

    impl<F: BlockingNor> PmrBacking for PmrNor<F> {
        fn load(&mut self) -> Result<Option<Vec<u8>>, ()> {
            if !self.recover()? {
                return Ok(None);
            }
            let mut b = vec![0u8; PMR_SIZE];
            self.f.read(Self::DATA, &mut b).map_err(|_| ())?;
            Ok(Some(b))
        }

        fn store(&mut self, off: usize, data: &[u8]) -> Result<(), ()> {
            if off + data.len() > PMR_SIZE {
                return Err(());
            }
            if !self.scanned {
                self.recover()?;
            }
            let es = F::ERASE_SIZE;
            let mut k = off / es;
            while k * es < off + data.len() {
                let (s, e) = ((k * es).max(off), ((k + 1) * es).min(off + data.len()));
                self.f.read(Self::sector(k), &mut self.sec).map_err(|_| ())?;
                if self.sec[s - k * es..e - k * es] != data[s - off..e - off] {
                    self.sec[s - k * es..e - k * es].copy_from_slice(&data[s - off..e - off]);
                    self.rewrite(Self::SPARE)?;
                    let mut p = [0u8; 8];
                    p[0..4].copy_from_slice(&(k as u32).to_le_bytes());
                    p[4..8].copy_from_slice(&crc32(&self.sec).to_le_bytes());
                    self.ring.append(&mut self.f, &p).map_err(|_| ())?; // the PmrBacking trait reports failures as ()
                    self.rewrite(Self::sector(k))?;
                }
                k += 1;
            }
            Ok(())
        }
    }
}
