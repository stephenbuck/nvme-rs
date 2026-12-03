//! A binary BCH code over GF(2^13): the error-correcting code of the NAND controller (`nandctl.rs`).
//!
//! A codeword is `data_bits` message bits followed by `13 * t` parity bits (systematic), shortened from the full length 8191; it corrects up to `t`
//! bit errors (`t` is at most 9 here).  Bits are numbered in stream order, most significant bit of the first byte first.
//!
//! * **Encode** divides `m(x) * x^r` by the generator polynomial, the least common multiple of the minimal polynomials of `a^1 .. a^(2t)`
//!   (`a` is a root of `x^13 + x^4 + x^3 + x + 1`), with a bit-serial shift register.
//! * **Decode** first re-encodes the data and compares with the stored parity (no errors: done, the common case and cheap).  Otherwise it
//!   computes the syndromes, runs the Berlekamp-Massey algorithm for the error locator and a Chien search for its roots; the number of roots
//!   must equal the degree of the locator, or the word is reported uncorrectable.
//!
//! This is real BCH, checked against injected errors in `tests/nandctl_tests.rs`.  It is not LDPC (see `docs/NANDCTL.md`): a BCH code is hard-decision
//! and falls apart sooner than LDPC with soft information on modern, dense flash.  Speed here is that of portable Rust, not of a hardware engine; the time a
//! decode takes in the simulation is a configured number, not this code's run time.

use alloc::vec;
use alloc::vec::Vec;

const M: usize = 13;
const N: usize = (1 << M) - 1;
const POLY: u32 = 0x201B; // x^13 + x^4 + x^3 + x + 1
/// Most errors per codeword the register of `u128` allows (13 * 9 = 117 parity bits).
pub const MAX_T: usize = 9;

#[derive(Debug)]
pub struct Bch {
    t: usize,
    r: usize,
    exp: Vec<u16>,
    log: Vec<u16>,
    gen: u128, // generator polynomial without its x^r term
}

/// What a decode found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decoded {
    /// The word was fixed (or was clean): the number of bit errors corrected.
    Corrected(u32),
    /// More errors than the code can fix, or a pattern that is not a codeword of this code.
    Uncorrectable,
}

impl Bch {
    #[must_use]
    pub fn new(t: usize) -> Self {
        assert!((1..=MAX_T).contains(&t));
        let mut exp = vec![0u16; 2 * N + 2];
        let mut log = vec![0u16; N + 1];
        let mut x: u32 = 1;
        for (i, e) in exp.iter_mut().enumerate().take(N) {
            *e = x as u16;
            log[x as usize] = i as u16;
            x <<= 1;
            if x & (1 << M) != 0 {
                x ^= POLY;
            }
        }
        for i in N..2 * N + 2 {
            exp[i] = exp[i - N];
        }
        let mut b = Bch { t, r: M * t, exp, log, gen: 0 };
        // generator: product of the distinct minimal polynomials of a^1, a^3, ..., a^(2t-1)
        let mut g: Vec<u16> = vec![1];
        let mut seen = vec![false; N];
        let mut i = 1;
        while i < 2 * t {
            if !seen[i] {
                let mut coset = Vec::new();
                let mut j = i;
                loop {
                    seen[j] = true;
                    coset.push(j);
                    j = (j * 2) % N;
                    if j == i {
                        break;
                    }
                }
                // minimal polynomial: product of (x + a^j) over the coset
                let mut mp: Vec<u16> = vec![1];
                for &j in &coset {
                    let root = b.exp[j];
                    let mut next = vec![0u16; mp.len() + 1];
                    for (k, &c) in mp.iter().enumerate() {
                        next[k + 1] ^= c; // x * c
                        next[k] ^= b.mul(c, root); // root * c
                    }
                    mp = next;
                }
                debug_assert!(mp.iter().all(|&c| c <= 1));
                // g = g * mp
                let mut prod = vec![0u16; g.len() + mp.len() - 1];
                for (a, &ga) in g.iter().enumerate() {
                    if ga == 0 {
                        continue;
                    }
                    for (c, &mc) in mp.iter().enumerate() {
                        prod[a + c] ^= mc;
                    }
                }
                g = prod;
            }
            i += 2;
        }
        assert_eq!(g.len(), b.r + 1, "generator degree");
        let mut gen = 0u128;
        for (k, &c) in g.iter().enumerate().take(b.r) {
            if c != 0 {
                gen |= 1u128 << k;
            }
        }
        b.gen = gen;
        b
    }

    /// Correctable errors per codeword.
    #[must_use]
    pub fn t(&self) -> usize {
        self.t
    }

    /// Parity bits.
    #[must_use]
    pub fn parity_bits(&self) -> usize {
        self.r
    }

    /// Bytes the parity takes (the last byte is padded with zero bits).
    #[must_use]
    pub fn parity_bytes(&self) -> usize {
        self.r.div_ceil(8)
    }

    fn mul(&self, a: u16, b: u16) -> u16 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[self.log[a as usize] as usize + self.log[b as usize] as usize]
        }
    }

    fn div(&self, a: u16, b: u16) -> u16 {
        debug_assert!(b != 0);
        if a == 0 {
            0
        } else {
            self.exp[self.log[a as usize] as usize + N - self.log[b as usize] as usize]
        }
    }

    /// Parity of `data` (`parity_bytes()` bytes, most significant parity bit first).
    pub fn encode(&self, data: &[u8], parity: &mut [u8]) {
        let r = self.r;
        let mask: u128 = if r == 128 { u128::MAX } else { (1u128 << r) - 1 };
        let mut reg = 0u128;
        for &byte in data {
            for bit in (0..8).rev() {
                let fb = ((reg >> (r - 1)) as u8 & 1) ^ ((byte >> bit) & 1);
                reg = (reg << 1) & mask;
                if fb != 0 {
                    reg ^= self.gen;
                }
            }
        }
        for p in &mut parity[..self.parity_bytes()] {
            *p = 0;
        }
        for k in 0..r {
            if (reg >> (r - 1 - k)) & 1 != 0 {
                parity[k / 8] |= 0x80 >> (k % 8);
            }
        }
    }

    /// Check `data` against `parity` and fix up to `t` bit errors in either, in place.
    pub fn decode(&self, data: &mut [u8], parity: &mut [u8]) -> Decoded {
        let pb = self.parity_bytes();
        let mut fresh = [0u8; 16];
        self.encode(data, &mut fresh);
        if fresh[..pb] == parity[..pb] {
            return Decoded::Corrected(0);
        }
        let data_bits = data.len() * 8;
        let total = data_bits + self.r;
        let t2 = 2 * self.t;
        // syndromes S[1..=2t] (S[0] unused)
        let mut s = [0u16; 2 * MAX_T + 1];
        let bit_at = |k: usize, data: &[u8], parity: &[u8]| -> bool {
            if k < data_bits {
                data[k / 8] & (0x80 >> (k % 8)) != 0
            } else {
                let q = k - data_bits;
                parity[q / 8] & (0x80 >> (q % 8)) != 0
            }
        };
        for j in (1..=t2).step_by(2) {
            let mut acc = 0u16;
            for k in 0..total {
                if bit_at(k, data, parity) {
                    let p = total - 1 - k;
                    acc ^= self.exp[(j * p) % N];
                }
            }
            s[j] = acc;
        }
        for j in (2..=t2).step_by(2) {
            let h = s[j / 2];
            s[j] = if h == 0 { 0 } else { self.exp[(2 * self.log[h as usize] as usize) % N] };
        }
        if s[1..=t2].iter().all(|&v| v == 0) {
            return Decoded::Uncorrectable; // parity differs but every syndrome is zero: not a pattern this code explains
        }
        // Berlekamp-Massey
        let mut c = [0u16; 2 * MAX_T + 2];
        let mut b = [0u16; 2 * MAX_T + 2];
        c[0] = 1;
        b[0] = 1;
        let (mut l, mut m, mut bd) = (0usize, 1usize, 1u16);
        for n in 0..t2 {
            let mut d = s[n + 1];
            for i in 1..=l {
                d ^= self.mul(c[i], s[n + 1 - i]);
            }
            if d == 0 {
                m += 1;
            } else if 2 * l <= n {
                let tmp = c;
                let f = self.div(d, bd);
                for i in 0..(2 * MAX_T + 2 - m) {
                    c[i + m] ^= self.mul(f, b[i]);
                }
                l = n + 1 - l;
                b = tmp;
                bd = d;
                m = 1;
            } else {
                let f = self.div(d, bd);
                for i in 0..(2 * MAX_T + 2 - m) {
                    c[i + m] ^= self.mul(f, b[i]);
                }
                m += 1;
            }
        }
        if l > self.t {
            return Decoded::Uncorrectable;
        }
        // Chien search over the positions of the (shortened) word
        let mut roots = [0usize; MAX_T];
        let mut found = 0usize;
        for p in 0..total {
            let mut v = 0u16;
            for (k, &ck) in c.iter().enumerate().take(l + 1) {
                if ck != 0 {
                    v ^= self.exp[self.log[ck as usize] as usize + (N - (p * k) % N) % N];
                }
            }
            if v == 0 {
                if found == MAX_T {
                    return Decoded::Uncorrectable;
                }
                roots[found] = p;
                found += 1;
            }
        }
        if found != l {
            return Decoded::Uncorrectable;
        }
        for &p in &roots[..found] {
            let k = total - 1 - p;
            if k < data_bits {
                data[k / 8] ^= 0x80 >> (k % 8);
            } else {
                let q = k - data_bits;
                parity[q / 8] ^= 0x80 >> (q % 8);
            }
        }
        Decoded::Corrected(l as u32)
    }
}
