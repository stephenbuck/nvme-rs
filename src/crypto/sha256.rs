//! SHA-256, HMAC-SHA-256 and PBKDF2-HMAC-SHA-256 (always built: secure boot, Opal password hashing, fabrics authentication).
//!
//! A thin layer over the RustCrypto crates (`sha2`, `hmac`, `pbkdf2`) that keeps the fixed-size `[u8; 32]` interface the firmware
//! uses.  Checked against the standard test vectors in `tests/sha256_tests.rs`.

use ::hmac::{Hmac, KeyInit, Mac};
use ::sha2::Digest;

/// Incremental SHA-256.
#[derive(Clone, Default)]
pub struct Sha256(::sha2::Sha256);

impl core::fmt::Debug for Sha256 {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Sha256").finish_non_exhaustive()
    }
}

impl Sha256 {
    #[must_use]
    pub fn new() -> Self {
        Sha256(::sha2::Sha256::new())
    }

    pub fn update(&mut self, d: &[u8]) {
        self.0.update(d);
    }

    #[must_use]
    pub fn finalize(self) -> [u8; 32] {
        self.0.finalize().into()
    }
}

#[must_use]
pub fn sha256(d: &[u8]) -> [u8; 32] {
    ::sha2::Sha256::digest(d).into()
}

#[must_use]
pub fn hmac_sha256(key: &[u8], msg: &[u8]) -> [u8; 32] {
    let mut m = <Hmac<::sha2::Sha256> as KeyInit>::new_from_slice(key).expect("HMAC takes a key of any length");
    m.update(msg);
    m.finalize().into_bytes().into()
}

/// PBKDF2-HMAC-SHA-256 with a 32-byte output (one block).  `iterations` 0 counts as 1.
#[must_use]
pub fn pbkdf2_sha256(password: &[u8], salt: &[u8], iterations: u32) -> [u8; 32] {
    let mut out = [0u8; 32];
    ::pbkdf2::pbkdf2_hmac::<::sha2::Sha256>(password, salt, iterations.max(1), &mut out);
    out
}
