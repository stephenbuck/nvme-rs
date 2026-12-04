//! Cryptographic primitives the firmware builds on (always built): SHA-256, HMAC-SHA-256 and PBKDF2, the random number
//! generators (`rng`), over the RustCrypto crates; and the subsystems made of them: the root of trust (`rot`) and fabrics
//! authentication (`auth`).

/// NVMe in-band authentication (DH-HMAC-CHAP) for the fabrics transports.
#[cfg(feature = "tcp")]
pub mod auth;
/// The inline media cipher: the pluggable engine trait and the software AES-256-XTS default.
#[cfg(feature = "encryption")]
pub mod engine;
/// Media keys: generation, wrapping, sealing under the Opal passwords.
#[cfg(feature = "encryption")]
pub mod keystore;
pub mod rng;
/// The self-encrypting drive: the key map, and keeping keys in step with namespaces and locking ranges.
#[cfg(feature = "encryption")]
pub mod sed;
/// Root of trust: secure boot (LMS signatures), anti-rollback, measured boot, attestation.
#[cfg(feature = "rot")]
pub mod rot;
pub mod sha256;

/// Compare two secrets (passwords, MACs) in constant time.  The lengths are not secret (fixed-size hashes, the PSID): unequal lengths
/// are unequal at once.
#[must_use]
pub fn ct_eq(a: &[u8], b: &[u8]) -> bool {
    use subtle::ConstantTimeEq;
    a.len() == b.len() && bool::from(a.ct_eq(b))
}
