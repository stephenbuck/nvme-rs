//! An LDPC code for the NAND controller (feature `ecc-ldpc`): the CCSDS AR4JA codes of the `labrador-ldpc` crate, in place of BCH (`bch.rs`).
//!
//! Two codes, both rate 4/5 (the highest rate the crate has):
//!
//! * **TM5120** for a 512-byte sector: 4096 message bits, 1024 parity bits sent (128 bytes), 512 more punctured (never stored, recovered by
//!   the decoder).
//! * **TM1280** for anything up to 128 bytes, such as the controller's 32-byte out-of-band record: 1024 message bits, 256 parity bits (32 bytes).
//!   A shorter message is padded with zeros that are not stored (a *shortened* code); the decoder is told those bits are certainly zero.
//!
//! Bits are in stream order, the most significant bit of the first byte first, as in `bch.rs`.
//!
//! * **Encode** is the crate's systematic encoder: the message, then its parity.
//! * **Decode** first re-encodes the message and compares with the stored parity (no errors: done, the common case and cheap).  Otherwise it
//!   runs the crate's min-sum decoder on the hard bits (each read bit is a ±1 log-likelihood ratio, the padding of a shortened word a strong
//!   zero).  The word is uncorrectable if the decoder does not reach a codeword in [`MAX_ITERS`] iterations, or reaches one whose padding is
//!   not zero.
//!
//! **Hard-decision only.**  LDPC's real advantage on flash comes from soft information: reading a page at several levels and telling the
//! decoder which bits are weak.  The simulated die (`onfi::SimChip`) flips bits at random on every sense, so there is no weak-cell
//! information to read; the controller gives the decoder hard bits.  Even so, min-sum on hard bits corrects several times as many errors as
//! BCH with `t` = 8 (see `tests/ldpc_tests.rs`), at a price: 128 parity bytes per 512 data bytes against BCH's 13, so the die needs a larger
//! spare area (`onfi::SPARE_SIZE` with this feature).
//!
//! Memory: the decoder's work areas, about 54 KiB, are allocated once by [`Ldpc::new`]; encode and decode do not allocate.

use alloc::vec;
use alloc::vec::Vec;

use labrador_ldpc::LDPCCode;

pub use crate::bch::Decoded;

/// The code for a 512-byte sector.
const SECTOR: LDPCCode = LDPCCode::TM5120;
/// The code for a message of up to 128 bytes (shortened).
const SHORT: LDPCCode = LDPCCode::TM1280;

/// Longest message, bytes.
pub const MAX_MSG: usize = SECTOR.k() / 8;
/// Most parity bytes of a message.
const MAX_PARITY: usize = (SECTOR.n() - SECTOR.k()) / 8;
/// Decoder iterations before a word is given up.
pub const MAX_ITERS: usize = 50;
/// The log-likelihood ratio of a bit known to be zero (the padding of a shortened word); a read bit is ±1.
const KNOWN_ZERO: i8 = 64;

/// The code that carries a message of `len` bytes.
fn code_for(len: usize) -> LDPCCode {
    assert!(len <= MAX_MSG, "LDPC message of {len} bytes (at most {MAX_MSG})");
    if len <= SHORT.k() / 8 { SHORT } else { SECTOR }
}

/// Parity bytes of a message of `len` bytes (128 for a sector, 32 for up to 128 bytes).
///
/// # Panics
/// If `len` is over [`MAX_MSG`].
#[must_use]
pub fn parity_bytes(len: usize) -> usize {
    let c = code_for(len);
    (c.n() - c.k()) / 8
}

/// The decoder and its work areas.
pub struct Ldpc {
    /// The received word (message, padding, parity) as hard bits.
    input: Vec<u8>,
    llrs: Vec<i8>,
    work: Vec<i8>,
    work_u8: Vec<u8>,
    out: Vec<u8>,
}

impl core::fmt::Debug for Ldpc {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ldpc").field("sector", &"TM5120").field("short", &"TM1280").finish_non_exhaustive()
    }
}

impl Default for Ldpc {
    fn default() -> Self {
        Self::new()
    }
}

impl Ldpc {
    /// A decoder with work areas for the larger code.
    #[must_use]
    pub fn new() -> Self {
        Ldpc {
            input: vec![0; SECTOR.n() / 8],
            llrs: vec![0; SECTOR.n()],
            work: vec![0; SECTOR.decode_ms_working_len()],
            work_u8: vec![0; SECTOR.decode_ms_working_u8_len()],
            out: vec![0; SECTOR.output_len()],
        }
    }

    /// The parity of `msg` (at most [`MAX_MSG`] bytes) into `parity` ([`parity_bytes`]`(msg.len())` bytes).
    ///
    /// # Panics
    /// If `msg` is over [`MAX_MSG`] bytes or `parity` is not its parity length.
    pub fn encode(&self, msg: &[u8], parity: &mut [u8]) {
        let code = code_for(msg.len());
        let (k8, n8) = (code.k() / 8, code.n() / 8);
        assert_eq!(parity.len(), n8 - k8, "LDPC parity length");
        let mut m = [0u8; MAX_MSG];
        m[..msg.len()].copy_from_slice(msg);
        let mut cw = [0u32; SECTOR.n() / 32]; // the crate's fast encoder works on words
        let cw = code.copy_encode(&m[..k8], &mut cw[..code.n() / 32]);
        parity.copy_from_slice(&cw[k8..n8]);
    }

    /// Correct `msg` and its `parity` in place.
    ///
    /// # Panics
    /// If `msg` is over [`MAX_MSG`] bytes or `parity` is not its parity length.
    pub fn decode(&mut self, msg: &mut [u8], parity: &mut [u8]) -> Decoded {
        let code = code_for(msg.len());
        let (k8, n8) = (code.k() / 8, code.n() / 8);
        assert_eq!(parity.len(), n8 - k8, "LDPC parity length");
        let mut expect = [0u8; MAX_PARITY];
        self.encode(msg, &mut expect[..parity.len()]);
        if expect[..parity.len()] == *parity {
            return Decoded::Corrected(0);
        }
        let input = &mut self.input[..n8];
        input.fill(0);
        input[..msg.len()].copy_from_slice(msg);
        input[k8..].copy_from_slice(parity);
        let llrs = &mut self.llrs[..code.n()];
        code.hard_to_llrs(input, llrs);
        llrs[msg.len() * 8..code.k()].fill(KNOWN_ZERO);
        let out = &mut self.out[..code.output_len()];
        let (ok, _) = code.decode_ms(llrs, out, &mut self.work[..code.decode_ms_working_len()], &mut self.work_u8[..code.decode_ms_working_u8_len()], MAX_ITERS);
        if !ok || out[msg.len()..k8].iter().any(|&b| b != 0) {
            return Decoded::Uncorrectable;
        }
        let fixed = input.iter().zip(&out[..n8]).map(|(a, b)| (a ^ b).count_ones()).sum();
        msg.copy_from_slice(&out[..msg.len()]);
        parity.copy_from_slice(&out[k8..n8]);
        Decoded::Corrected(fixed)
    }
}
