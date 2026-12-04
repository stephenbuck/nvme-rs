//! Random numbers, all from `RustCrypto`'s `ChaCha` generators (crate `chacha20`, feature `rng`).  Two kinds, kept apart:
//!
//! * [`SimRng`]: a reproducible stream from a 64-bit seed (`ChaCha8`).  The emulator's own randomness, which must repeat run to run so a
//!   failure can be replayed: NAND and ONFI error injection, ADC noise, workloads, the shell's `rand` pattern and benchmarks, the
//!   stress client.  Not secret.
//! * [`SecretRng`]: bytes an attacker must not predict, for protocols (the DH-HMAC-CHAP challenge of NVMe/TCP authentication).
//!   `ChaCha20` keyed from entropy: the operating system's on a `std` build, and on a board whatever [`SecretRng::seed`] is given
//!   (the Pico 2 passes the RP2350's TRNG through [`Ssd::seed_entropy`](crate::Ssd::seed_entropy)).  Until a board seeds it, it
//!   is keyed from the clock and mixes the clock in before every use: unique values, but guessable (see [`SecretRng::is_seeded`]).

use core::cell::{Cell, RefCell};

use chacha20::rand_core::{Rng, SeedableRng};
use chacha20::{ChaCha20Rng, ChaCha8Rng};

/// A reproducible random stream: the same seed gives the same numbers on every build and target.
pub struct SimRng(ChaCha8Rng);

impl core::fmt::Debug for SimRng {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("SimRng { .. }")
    }
}

impl SimRng {
    #[must_use]
    pub fn new(seed: u64) -> Self {
        SimRng(ChaCha8Rng::seed_from_u64(seed))
    }

    /// A stream for item `index` of a stream family `seed` (e.g. the contents of one block): random access, no state carried over.
    #[must_use]
    pub fn keyed(seed: u64, index: u64) -> Self {
        let mut k = [0u8; 32];
        k[..8].copy_from_slice(&seed.to_le_bytes());
        k[8..16].copy_from_slice(&index.to_le_bytes());
        SimRng(ChaCha8Rng::from_seed(k))
    }

    pub fn next_u32(&mut self) -> u32 {
        self.0.next_u32()
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0.next_u64()
    }

    /// Uniform in `0 .. n` (`n` > 0; the modulo bias of a 64-bit draw is negligible for the ranges used here).
    pub fn below(&mut self, n: u64) -> u64 {
        self.0.next_u64() % n.max(1)
    }

    pub fn fill(&mut self, out: &mut [u8]) {
        self.0.fill_bytes(out);
    }
}

/// Where a [`SecretRng`]'s key came from.  The backend is chosen at compile time: `Os` on a `std` build, `Clock` otherwise until a
/// board seeds it from its hardware generator, which makes it `Hardware`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Entropy {
    /// The operating system's generator (`getrandom`; feature `std`).
    Os,
    /// A hardware generator, through [`SecretRng::seed`] (the RP2350's TRNG on the Pico 2).
    Hardware,
    /// The clock only: unique, guessable.
    Clock,
}

impl Entropy {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Entropy::Os => "operating system (getrandom)",
            Entropy::Hardware => "hardware generator",
            Entropy::Clock => "clock only (not seeded)",
        }
    }
}

/// Unpredictable bytes for protocols; see the module documentation for where its entropy comes from.
pub struct SecretRng {
    rng: RefCell<ChaCha20Rng>,
    source: Cell<Entropy>,
}

impl core::fmt::Debug for SecretRng {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SecretRng").field("source", &self.source.get()).finish_non_exhaustive()
    }
}

impl Default for SecretRng {
    fn default() -> Self {
        Self::new()
    }
}

impl SecretRng {
    /// Keyed from the operating system's entropy on a `std` build; otherwise from the clock until [`seed`](Self::seed).
    #[must_use]
    pub fn new() -> Self {
        let mut key = zeroize::Zeroizing::new([0u8; 32]);
        #[cfg(feature = "std")]
        let seeded = getrandom::fill(&mut key[..]).is_ok();
        #[cfg(not(feature = "std"))]
        let seeded = false;
        if !seeded {
            *key = crate::crypto::sha256::sha256(&crate::time::now_ns().to_le_bytes());
        }
        SecretRng { rng: RefCell::new(ChaCha20Rng::from_seed(*key)), source: Cell::new(if seeded { Entropy::Os } else { Entropy::Clock }) }
    }

    /// Mix `entropy` in (a hardware RNG's output, 32 bytes or more): the generator is rekeyed with SHA-256 of its own next output and
    /// `entropy`, so what it had before still counts.  From then on it is [seeded](Self::is_seeded).
    pub fn seed(&self, entropy: &[u8]) {
        self.rekey(entropy);
        self.source.set(Entropy::Hardware);
    }

    /// Whether real entropy went in (the OS's, or [`seed`](Self::seed)); `false`: keyed from the clock, guessable.
    pub fn is_seeded(&self) -> bool {
        self.source.get() != Entropy::Clock
    }

    /// Where the key came from.
    pub fn source(&self) -> Entropy {
        self.source.get()
    }

    /// Fill `out` with random bytes.
    pub fn fill(&self, out: &mut [u8]) {
        if self.source.get() == Entropy::Clock {
            self.rekey(&crate::time::now_ns().to_le_bytes()); // at least never the same twice
        }
        self.rng.borrow_mut().fill_bytes(out);
    }

    fn rekey(&self, input: &[u8]) {
        let mut cur = zeroize::Zeroizing::new([0u8; 32]);
        self.rng.borrow_mut().fill_bytes(&mut cur[..]);
        let mut h = crate::crypto::sha256::Sha256::new();
        h.update(&cur[..]);
        h.update(input);
        let key = zeroize::Zeroizing::new(h.finalize());
        *self.rng.borrow_mut() = ChaCha20Rng::from_seed(*key);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sim_streams_repeat_and_differ_by_seed() {
        let (mut a, mut b, mut c) = (SimRng::new(7), SimRng::new(7), SimRng::new(8));
        let (x, y, z): (u64, u64, u64) = (a.next_u64(), b.next_u64(), c.next_u64());
        assert_eq!(x, y);
        assert_ne!(x, z);
        assert_eq!(SimRng::keyed(1, 2).next_u64(), SimRng::keyed(1, 2).next_u64());
        assert_ne!(SimRng::keyed(1, 2).next_u64(), SimRng::keyed(1, 3).next_u64());
        assert!((0..1000).all(|_| a.below(10) < 10));
    }

    #[test]
    fn secret_bytes_do_not_repeat_and_seeding_changes_the_stream() {
        let r = SecretRng::new();
        let (mut p, mut q) = ([0u8; 32], [0u8; 32]);
        r.fill(&mut p);
        r.fill(&mut q);
        assert_ne!(p, q);
        r.seed(&[0x55; 32]);
        assert!(r.is_seeded());
        let s = SecretRng::new();
        s.seed(&[0x55; 32]);
        let (mut a, mut b) = ([0u8; 32], [0u8; 32]);
        r.fill(&mut a);
        s.fill(&mut b);
        assert_ne!(a, b, "the earlier state still counts, so the same entropy does not give the same stream");
    }
}
