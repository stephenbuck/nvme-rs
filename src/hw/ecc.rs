//! The NAND controller's error-correcting code (`nandctl.rs`), as pluggable backends chosen at compile time.
//!
//! A backend protects a **page image**: `PAGE_SIZE` data bytes, the controller's [`RECORD`]-byte out-of-band record, then the backend's
//! parity ([`PageEcc::parity_len`] bytes), in that order; the image is what the controller programs into the page and spare area.
//!
//! | Backend | Codes | Parity per page | Corrects (random bit errors) |
//! |---|---|---|---|
//! | [`BchPage`] (always) | BCH over GF(2^13) (`bch.rs`), `t` from the chip's parameter page; the record rides in the first codeword | 13 bytes per `t`-8 codeword: 104 | `t` per 512 bytes (8) |
//! | [`LdpcPage`] (feature `ecc-ldpc`) | CCSDS LDPC TM5120 per 512 bytes, the record as a shortened TM1280 word (`ldpc.rs`) | 8 x 128 + 32: 1056 | about 64 per 512 bytes, hard decision |
//!
//! [`EccBackend`] is the enum of the backends this build has, and its `Default` is the build's choice: `Ldpc` with `ecc-ldpc`, else `Bch`.
//! The die's spare area (`onfi::SPARE_SIZE`) is sized for the build's choice.  To add a backend (a hardware engine, a soft-decision LDPC):
//! implement [`PageEcc`], add a variant behind its feature, and extend `each_ecc!`.

use crate::bch::Decoded;
use crate::config::PAGE_SIZE;

/// Bytes of the controller's out-of-band record in a page image.
pub const RECORD: usize = 32;
/// Data codewords per page, and data bytes in each.
const CW: usize = 8;
const CW_DATA: usize = PAGE_SIZE / CW;

/// An error-correcting code for a page image (see the module).
pub trait PageEcc {
    /// A short name for the shell and the logs.
    fn name(&self) -> &'static str;
    /// Spare bytes after the record that the parity takes.
    fn parity_len(&self) -> usize;
    /// Fill the parity of `img` (`PAGE_SIZE + RECORD + parity_len()` bytes) from its data and record.
    fn encode(&self, img: &mut [u8]);
    /// Correct `img` in place: (the worst codeword's corrected bits, the total), or `None` if a codeword does not decode.
    fn decode(&mut self, img: &mut [u8]) -> Option<(u32, u32)>;
}

// ---- BCH ----------------------------------------------------------------------------------------------------------------

/// BCH: eight codewords, the first one 544 message bytes (sector and record), the others 512; their parity follows the record.
#[derive(Debug)]
pub struct BchPage {
    bch: crate::bch::Bch,
    /// Parity bytes of one codeword.
    pb: usize,
}

impl BchPage {
    /// The engine for a chip that wants `t` bit errors corrected per 512 bytes; `None` for 0 or more than the engine can (`bch::MAX_T`).
    #[must_use]
    pub fn new(t: u8) -> Option<Self> {
        let t = usize::from(t);
        if t == 0 || t > crate::bch::MAX_T {
            return None;
        }
        let bch = crate::bch::Bch::new(t);
        let pb = bch.parity_bytes();
        Some(BchPage { bch, pb })
    }

    /// Codeword `k`'s message (the first one with the record) into `tmp`, and its length.
    fn message(img: &[u8], k: usize, tmp: &mut [u8; CW_DATA + RECORD]) -> usize {
        tmp[..CW_DATA].copy_from_slice(&img[k * CW_DATA..(k + 1) * CW_DATA]);
        if k == 0 {
            tmp[CW_DATA..].copy_from_slice(&img[PAGE_SIZE..PAGE_SIZE + RECORD]);
            CW_DATA + RECORD
        } else {
            CW_DATA
        }
    }
}

impl PageEcc for BchPage {
    fn name(&self) -> &'static str {
        "bch"
    }

    fn parity_len(&self) -> usize {
        CW * self.pb
    }

    fn encode(&self, img: &mut [u8]) {
        let mut tmp = [0u8; CW_DATA + RECORD];
        for k in 0..CW {
            let len = Self::message(img, k, &mut tmp);
            let po = PAGE_SIZE + RECORD + k * self.pb;
            self.bch.encode(&tmp[..len], &mut img[po..po + self.pb]);
        }
    }

    fn decode(&mut self, img: &mut [u8]) -> Option<(u32, u32)> {
        let (mut worst, mut total) = (0u32, 0u32);
        let mut tmp = [0u8; CW_DATA + RECORD];
        for k in 0..CW {
            let len = Self::message(img, k, &mut tmp);
            let po = PAGE_SIZE + RECORD + k * self.pb;
            let Decoded::Corrected(n) = self.bch.decode(&mut tmp[..len], &mut img[po..po + self.pb]) else { return None };
            img[k * CW_DATA..(k + 1) * CW_DATA].copy_from_slice(&tmp[..CW_DATA]);
            if k == 0 {
                img[PAGE_SIZE..PAGE_SIZE + RECORD].copy_from_slice(&tmp[CW_DATA..]);
            }
            worst = worst.max(n);
            total += n;
        }
        Some((worst, total))
    }
}

// ---- LDPC ---------------------------------------------------------------------------------------------------------------

/// LDPC: eight sector codewords, then the record as a shortened codeword of its own; their parity follows the record in that order.
#[cfg(feature = "ecc-ldpc")]
#[derive(Debug, Default)]
pub struct LdpcPage {
    ldpc: crate::ldpc::Ldpc,
}

/// LDPC parity bytes of one sector, and of the record.
#[cfg(feature = "ecc-ldpc")]
const LDPC_PB: usize = 128;
#[cfg(feature = "ecc-ldpc")]
const LDPC_REC_PB: usize = 32;

#[cfg(feature = "ecc-ldpc")]
impl LdpcPage {

    /// The engine (its decoder's work areas, about 54 KiB, are allocated here).
    #[must_use]
    pub fn new() -> Self {
        debug_assert_eq!(crate::ldpc::parity_bytes(CW_DATA), LDPC_PB);
        debug_assert_eq!(crate::ldpc::parity_bytes(RECORD), LDPC_REC_PB);
        LdpcPage { ldpc: crate::ldpc::Ldpc::new() }
    }
}

#[cfg(feature = "ecc-ldpc")]
impl PageEcc for LdpcPage {
    fn name(&self) -> &'static str {
        "ldpc"
    }

    fn parity_len(&self) -> usize {
        CW * LDPC_PB + LDPC_REC_PB
    }

    fn encode(&self, img: &mut [u8]) {
        let (head, par) = img.split_at_mut(PAGE_SIZE + RECORD);
        let (sectors, rec_par) = par.split_at_mut(CW * LDPC_PB);
        for (m, p) in head[..PAGE_SIZE].as_chunks::<CW_DATA>().0.iter().zip(sectors.as_chunks_mut::<LDPC_PB>().0) {
            self.ldpc.encode(m, p);
        }
        self.ldpc.encode(&head[PAGE_SIZE..], &mut rec_par[..LDPC_REC_PB]);
    }

    fn decode(&mut self, img: &mut [u8]) -> Option<(u32, u32)> {
        let (head, par) = img.split_at_mut(PAGE_SIZE + RECORD);
        let (data, rec) = head.split_at_mut(PAGE_SIZE);
        let (sectors, rec_par) = par.split_at_mut(CW * LDPC_PB);
        let words = data.as_chunks_mut::<CW_DATA>().0.iter_mut().map(|w| &mut w[..]).chain(core::iter::once(rec));
        let pars = sectors.as_chunks_mut::<LDPC_PB>().0.iter_mut().map(|p| &mut p[..]).chain(core::iter::once(&mut rec_par[..LDPC_REC_PB]));
        let (mut worst, mut total) = (0u32, 0u32);
        for (m, p) in words.zip(pars) {
            let Decoded::Corrected(n) = self.ldpc.decode(m, p) else { return None };
            worst = worst.max(n);
            total += n;
        }
        Some((worst, total))
    }
}

// ---- the build's backends -----------------------------------------------------------------------------------------------

/// The ECC backends this build has (see the module).
#[derive(Debug)]
#[non_exhaustive]
pub enum EccBackend {
    Bch(BchPage),
    #[cfg(feature = "ecc-ldpc")]
    Ldpc(LdpcPage),
}

macro_rules! each_ecc {
    ($s:expr, $e:ident => $x:expr) => {
        match $s {
            EccBackend::Bch($e) => $x,
            #[cfg(feature = "ecc-ldpc")]
            EccBackend::Ldpc($e) => $x,
        }
    };
}

impl EccBackend {
    /// The build's backend for a chip that wants `t` bit errors corrected per 512 bytes (its parameter page): LDPC with `ecc-ldpc` (it
    /// corrects far more than any profile asks), else BCH of strength `t`.  `None` if the backend cannot give the chip that much.
    #[must_use]
    pub fn for_chip(t: u8) -> Option<Self> {
        #[cfg(feature = "ecc-ldpc")]
        return (t != 0).then(|| EccBackend::Ldpc(LdpcPage::new()));
        #[cfg(not(feature = "ecc-ldpc"))]
        BchPage::new(t).map(EccBackend::Bch)
    }
}

impl PageEcc for EccBackend {
    fn name(&self) -> &'static str {
        each_ecc!(self, e => e.name())
    }
    fn parity_len(&self) -> usize {
        each_ecc!(self, e => e.parity_len())
    }
    fn encode(&self, img: &mut [u8]) {
        each_ecc!(self, e => e.encode(img));
    }
    fn decode(&mut self, img: &mut [u8]) -> Option<(u32, u32)> {
        each_ecc!(self, e => e.decode(img))
    }
}
