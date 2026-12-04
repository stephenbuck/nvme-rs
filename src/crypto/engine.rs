//! The inline media cipher (feature `encryption`): the pluggable backend that encrypts every logical block on its way to the media and
//! decrypts it on its way back.
//!
//! The firmware talks to a [`CipherEngine`]: it loads a key into a numbered slot, then encrypts or decrypts one data unit (one logical
//! block) at a time with the unit's number as the tweak.  That is the shape of the inline AES engines of SSD controllers, which hold the
//! keys in slots and never give them back.
//!
//! Backends are chosen at compile time through the [`CipherBackend`] enum (static dispatch, no trait objects), as the media is through
//! `AnyMedia`; each backend is one variant behind its feature, and [`CipherBackend::default`] is the build's choice:
//!
//! | Variant | Feature | What it is |
//! |---|---|---|
//! | [`CipherBackend::Soft`] | `encryption` | AES-256-XTS (IEEE 1619) in software: the XTS mode here, batched so the cipher pipelines blocks, over RustCrypto's `aes` (AES-NI or ARMv8 AES where the CPU has them, constant-time bitsliced code elsewhere).  The default. |
//! | [`CipherBackend::Null`] | `cipher-null` | No cipher: data passes unchanged and the keys are only bookkept.  For benchmarks and raw-flash debugging; the drive then reports no media encryption.  The default when the feature is on. |
//!
//! A board with an AES engine adds a variant (and a feature) here.
//!
//! The tweak is the media LBA, not the physical page: garbage collection and wear levelling move ciphertext without the engine.

use alloc::boxed::Box;
use alloc::vec::Vec;

use aes::cipher::{Array, BlockCipherDecrypt, BlockCipherEncrypt, KeyInit};
use aes::{Aes256, Block};
use zeroize::{Zeroize, ZeroizeOnDrop};

/// Key slots an engine must offer: one per Opal locking row, one per namespace without Opal, and the drive's own.
pub const KEY_SLOTS: usize = 32;
/// An AES-256-XTS key: two AES-256 keys (data, tweak).
pub const XTS_KEY_LEN: usize = 64;

/// A media key as the engine receives it; wiped when dropped.
#[derive(Zeroize, ZeroizeOnDrop)]
pub struct XtsKey(pub [u8; XTS_KEY_LEN]);

impl core::fmt::Debug for XtsKey {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("XtsKey(..)")
    }
}

/// Why the engine refused a data unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CipherError {
    /// No key in that slot: the range is locked (its key is wrapped and nobody has unlocked it) or was never set up.
    NoKey,
    /// The data unit is not a whole number of cipher blocks, or the engine cannot take that size.
    BadLength,
    /// The engine failed (a hardware engine's error).
    Engine,
}

impl core::fmt::Display for CipherError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            CipherError::NoKey => "no key loaded in the slot",
            CipherError::BadLength => "data unit length not supported",
            CipherError::Engine => "cipher engine error",
        })
    }
}

#[cfg(feature = "std")]
impl std::error::Error for CipherError {}

/// The data units every backend takes: whole 16-byte AES blocks, at least one (XTS without ciphertext stealing).
fn check_len(len: usize) -> Result<(), CipherError> {
    if len < 16 || !len.is_multiple_of(16) { Err(CipherError::BadLength) } else { Ok(()) }
}

/// An inline media cipher.  Slots are `0 .. KEY_SLOTS`; a key stays in its slot until it is replaced or cleared, and cannot be read back.
pub trait CipherEngine {
    /// A short name for the shell and the logs ("soft-aes-xts", "rp2350-aes", ...).
    fn name(&self) -> &'static str;
    /// Put `key` into `slot`, replacing (and destroying) what was there.
    fn load_key(&mut self, slot: usize, key: &XtsKey);
    /// Destroy the key in `slot`.
    fn clear_key(&mut self, slot: usize);
    /// Whether `slot` holds a key.
    fn has_key(&self, slot: usize) -> bool;
    /// Encrypt one data unit in place; `tweak` is its media LBA.
    ///
    /// # Errors
    /// [`CipherError::NoKey`] if `slot` holds no key, [`CipherError::BadLength`] if the engine cannot take a unit of that size,
    /// [`CipherError::Engine`] if a hardware engine fails.  `data` is unchanged on error.
    fn encrypt(&mut self, slot: usize, tweak: u64, data: &mut [u8]) -> Result<(), CipherError>;
    /// Decrypt one data unit in place.
    ///
    /// # Errors
    /// As [`encrypt`](Self::encrypt).
    fn decrypt(&mut self, slot: usize, tweak: u64, data: &mut [u8]) -> Result<(), CipherError>;
    /// Destroy every key (a power loss, a Revert).
    fn clear_all(&mut self) {
        for s in 0..KEY_SLOTS {
            self.clear_key(s);
        }
    }
}

/// The cipher backends this build has (see the module documentation).
#[derive(Debug)]
pub enum CipherBackend {
    Soft(SoftXts),
    #[cfg(feature = "cipher-null")]
    Null(NullCipher),
}

impl Default for CipherBackend {
    /// The build's backend: `Null` with `cipher-null`, else `Soft`.
    fn default() -> Self {
        #[cfg(feature = "cipher-null")]
        return CipherBackend::Null(NullCipher::new());
        #[cfg(not(feature = "cipher-null"))]
        CipherBackend::Soft(SoftXts::new())
    }
}

macro_rules! each_cipher {
    ($s:expr, $e:ident => $x:expr) => {
        match $s {
            CipherBackend::Soft($e) => $x,
            #[cfg(feature = "cipher-null")]
            CipherBackend::Null($e) => $x,
        }
    };
}

impl CipherBackend {
    /// Does the backend really encrypt (what Level 0 Discovery's `MediaEncryption` bit reports)?
    #[must_use]
    pub fn encrypts(&self) -> bool {
        match self {
            CipherBackend::Soft(_) => true,
            #[cfg(feature = "cipher-null")]
            CipherBackend::Null(_) => false,
        }
    }
}

impl CipherEngine for CipherBackend {
    fn name(&self) -> &'static str {
        each_cipher!(self, e => e.name())
    }
    fn load_key(&mut self, slot: usize, key: &XtsKey) {
        each_cipher!(self, e => e.load_key(slot, key));
    }
    fn clear_key(&mut self, slot: usize) {
        each_cipher!(self, e => e.clear_key(slot));
    }
    fn has_key(&self, slot: usize) -> bool {
        each_cipher!(self, e => e.has_key(slot))
    }
    fn encrypt(&mut self, slot: usize, tweak: u64, data: &mut [u8]) -> Result<(), CipherError> {
        each_cipher!(self, e => e.encrypt(slot, tweak, data))
    }
    fn decrypt(&mut self, slot: usize, tweak: u64, data: &mut [u8]) -> Result<(), CipherError> {
        each_cipher!(self, e => e.decrypt(slot, tweak, data))
    }
}

/// No cipher (feature `cipher-null`): keys are tracked so that a locked range still refuses I/O, but data is stored as written.
#[cfg(feature = "cipher-null")]
#[derive(Debug)]
pub struct NullCipher {
    loaded: u32,
}

#[cfg(feature = "cipher-null")]
impl NullCipher {
    #[must_use]
    pub fn new() -> Self {
        NullCipher { loaded: 0 }
    }
    fn check(&self, slot: usize, len: usize) -> Result<(), CipherError> {
        check_len(len)?;
        if self.has_key(slot) { Ok(()) } else { Err(CipherError::NoKey) }
    }
}

#[cfg(feature = "cipher-null")]
impl Default for NullCipher {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(feature = "cipher-null")]
impl CipherEngine for NullCipher {
    fn name(&self) -> &'static str {
        "null (no encryption)"
    }
    fn load_key(&mut self, slot: usize, _key: &XtsKey) {
        self.loaded |= 1 << slot;
    }
    fn clear_key(&mut self, slot: usize) {
        self.loaded &= !(1 << slot);
    }
    fn has_key(&self, slot: usize) -> bool {
        slot < KEY_SLOTS && self.loaded >> slot & 1 != 0
    }
    fn encrypt(&mut self, slot: usize, _tweak: u64, data: &mut [u8]) -> Result<(), CipherError> {
        self.check(slot, data.len())
    }
    fn decrypt(&mut self, slot: usize, _tweak: u64, data: &mut [u8]) -> Result<(), CipherError> {
        self.check(slot, data.len())
    }
}

/// Counters every engine is wrapped with (see [`Counted`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CipherStats {
    pub encrypted: u64,
    pub decrypted: u64,
    pub key_loads: u64,
    pub key_clears: u64,
    /// Data units refused for want of a key.
    pub no_key: u64,
}

/// AES-256-XTS in software (`RustCrypto`).  The expanded key schedules are wiped when a slot is cleared or the engine is dropped.
pub struct SoftXts {
    slots: Vec<Option<Box<Xts>>>,
}

impl core::fmt::Debug for SoftXts {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SoftXts").field("loaded", &self.slots.iter().filter(|s| s.is_some()).count()).finish()
    }
}

/// AES-256-XTS (IEEE 1619) on whole 16-byte blocks: the data unit is a multiple of 16 bytes (`SoftXts::get` checks), so no ciphertext
/// stealing.  The blocks go to the cipher in batches ([`Xts::BATCH`]), which lets AES-NI and similar pipeline several blocks at once;
/// a block at a time (the `xts-mode` crate, used before) encrypted at 0.9 GB/s and decrypted at 0.56 GB/s, against 2.2 and 2.7 here (x86-64, AES-NI).
struct Xts {
    /// Key 1: the data.
    data: Aes256,
    /// Key 2: the tweak.
    tweak: Aes256,
}

#[derive(Clone, Copy)]
enum Dir {
    Encrypt,
    Decrypt,
}

impl Xts {
    /// Blocks per call into the cipher: enough for its widest parallel path, and a small array of tweaks on the stack.
    const BATCH: usize = 32;

    /// `data` (whole blocks) in place; `unit` is the data unit number (the media LBA), the tweak's input as a little-endian u128.
    fn run(&self, unit: u64, data: &mut [u8], dir: Dir) {
        let (blocks, rest) = Array::<u8, _>::slice_as_chunks_mut(data);
        debug_assert!(rest.is_empty(), "XTS on whole blocks only: {} bytes left over", rest.len());
        let mut t = Block::from(u128::from(unit).to_le_bytes());
        self.tweak.encrypt_block(&mut t);
        let mut t = u128::from_le_bytes(t.into());
        let mut ts = [0u128; Self::BATCH];
        let xor = |b: &mut Block, x: u128| *b = (u128::from_le_bytes((*b).into()) ^ x).to_le_bytes().into();
        for batch in blocks.chunks_mut(Self::BATCH) {
            for (b, s) in batch.iter_mut().zip(ts.iter_mut()) {
                *s = t;
                xor(b, t);
                t = (t << 1) ^ (0x87 * (t >> 127)); // times x in GF(2^128), little-endian (IEEE 1619)
            }
            match dir {
                Dir::Encrypt => self.data.encrypt_blocks(batch),
                Dir::Decrypt => self.data.decrypt_blocks(batch),
            }
            for (b, s) in batch.iter_mut().zip(ts.iter()) {
                xor(b, *s);
            }
        }
        ts.zeroize();
        t.zeroize();
    }
}

impl Default for SoftXts {
    fn default() -> Self {
        Self::new()
    }
}

impl SoftXts {
    #[must_use]
    pub fn new() -> Self {
        SoftXts { slots: (0..KEY_SLOTS).map(|_| None).collect() }
    }

    fn get(&self, slot: usize, len: usize) -> Result<&Xts, CipherError> {
        check_len(len)?;
        self.slots.get(slot).and_then(Option::as_deref).ok_or(CipherError::NoKey)
    }
}

impl CipherEngine for SoftXts {
    fn name(&self) -> &'static str {
        "soft-aes-256-xts"
    }

    fn load_key(&mut self, slot: usize, key: &XtsKey) {
        let Some(s) = self.slots.get_mut(slot) else { return };
        let (k1, k2) = key.0.split_at(32);
        // both halves are 32 bytes by construction (XTS_KEY_LEN = 64), so these cannot fail, and a rekey can never keep the old key
        let half = |k: &[u8]| Aes256::new(k.try_into().expect("an XTS key half is 32 bytes"));
        let x = Xts { data: half(k1), tweak: half(k2) };
        // the old schedule is dropped, and the aes crate wipes it; a slot that had one keeps its box, so a rekey does not allocate
        match s {
            Some(b) => **b = x,
            None => *s = Some(Box::new(x)),
        }
    }

    fn clear_key(&mut self, slot: usize) {
        if let Some(s) = self.slots.get_mut(slot) {
            *s = None;
        }
    }

    fn has_key(&self, slot: usize) -> bool {
        self.slots.get(slot).is_some_and(Option::is_some)
    }

    fn encrypt(&mut self, slot: usize, tweak: u64, data: &mut [u8]) -> Result<(), CipherError> {
        self.get(slot, data.len())?.run(tweak, data, Dir::Encrypt);
        Ok(())
    }

    fn decrypt(&mut self, slot: usize, tweak: u64, data: &mut [u8]) -> Result<(), CipherError> {
        self.get(slot, data.len())?.run(tweak, data, Dir::Decrypt);
        Ok(())
    }
}

/// An engine with counters around it: what the shell's `crypto` line and the tests read (e.g. that garbage collection never calls the engine).
pub struct Counted {
    pub(crate) engine: CipherBackend,
    pub(crate) stats: CipherStats,
}

impl core::fmt::Debug for Counted {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Counted").field("engine", &self.engine.name()).field("stats", &self.stats).finish()
    }
}

impl Counted {
    #[must_use]
    pub fn new(engine: CipherBackend) -> Self {
        Counted { engine, stats: CipherStats::default() }
    }

    pub fn load_key(&mut self, slot: usize, key: &XtsKey) {
        self.stats.key_loads += 1;
        self.engine.load_key(slot, key);
    }

    pub fn clear_key(&mut self, slot: usize) {
        if self.engine.has_key(slot) {
            self.stats.key_clears += 1;
        }
        self.engine.clear_key(slot);
    }

    /// [`CipherEngine::encrypt`], counted.
    ///
    /// # Errors
    /// As [`CipherEngine::encrypt`]; a missing key is also counted in [`CipherStats::no_key`].
    pub fn encrypt(&mut self, slot: usize, tweak: u64, data: &mut [u8]) -> Result<(), CipherError> {
        let r = self.engine.encrypt(slot, tweak, data);
        self.count(r, true)
    }

    /// [`CipherEngine::decrypt`], counted.
    ///
    /// # Errors
    /// As [`CipherEngine::decrypt`].
    pub fn decrypt(&mut self, slot: usize, tweak: u64, data: &mut [u8]) -> Result<(), CipherError> {
        let r = self.engine.decrypt(slot, tweak, data);
        self.count(r, false)
    }

    fn count(&mut self, r: Result<(), CipherError>, enc: bool) -> Result<(), CipherError> {
        match r {
            Ok(()) if enc => self.stats.encrypted += 1,
            Ok(()) => self.stats.decrypted += 1,
            Err(CipherError::NoKey) => self.stats.no_key += 1,
            Err(_) => {}
        }
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A vector from an independent implementation (Python `cryptography` 46, OpenSSL's XTS): key 00..3f, tweak = data unit 0x1234 (little
    /// endian), plaintext (7 i + 3) mod 256 for 64 bytes.
    #[test]
    fn soft_xts_matches_an_independent_implementation() {
        let mut e = SoftXts::new();
        let mut k = [0u8; 64];
        for (i, b) in k.iter_mut().enumerate() {
            *b = i as u8;
        }
        e.load_key(0, &XtsKey(k));
        let mut d: Vec<u8> = (0..64u32).map(|i| (i * 7 + 3) as u8).collect();
        e.encrypt(0, 0x1234, &mut d).unwrap();
        let hex: alloc::string::String = d.iter().map(|b| alloc::format!("{b:02x}")).collect();
        assert_eq!(hex, "bf8e7351bb2af33fbeefef98aba8b4f1ad309db47fb063df40cd6db1539cb4c7d855bdc47bee7b9508a4637e78952f478c125f7c2d1bfc75cca54532088cae39");
    }

    #[test]
    fn soft_xts_round_trips_and_depends_on_key_and_tweak() {
        let mut e = SoftXts::new();
        let mut d = [0u8; 4096];
        assert_eq!(e.encrypt(3, 0, &mut d), Err(CipherError::NoKey));
        e.load_key(3, &XtsKey([7; 64]));
        e.load_key(4, &XtsKey([8; 64]));
        let plain: Vec<u8> = (0..4096u32).map(|i| i as u8).collect();
        let (mut a, mut b, mut c) = (plain.clone(), plain.clone(), plain.clone());
        e.encrypt(3, 10, &mut a).unwrap();
        e.encrypt(3, 11, &mut b).unwrap();
        e.encrypt(4, 10, &mut c).unwrap();
        assert_ne!(a, plain);
        assert_ne!(a, b, "the tweak changes the ciphertext");
        assert_ne!(a, c, "the key changes the ciphertext");
        e.decrypt(3, 10, &mut a).unwrap();
        assert_eq!(a, plain);
        e.clear_key(3);
        assert!(!e.has_key(3));
        assert_eq!(e.decrypt(3, 11, &mut b), Err(CipherError::NoKey));
        assert_eq!(e.encrypt(4, 0, &mut [0u8; 15]), Err(CipherError::BadLength));
    }
}
