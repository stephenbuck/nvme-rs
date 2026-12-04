//! The LDPC engine of the NAND controller (`src/hw/ldpc.rs`, feature `ecc-ldpc`): clean words, random errors corrected in data and parity,
//! the shortened record code, and words with far too many errors refused.
//!
//! Run:  cargo test --release --features sim,ecc-ldpc --test ldpc_tests

use nvme_rs::crypto::rng::SimRng;
use nvme_rs::ldpc::*;

/// Flip `n` distinct random bits of `msg` ++ `par`.
fn flip(rng: &mut SimRng, msg: &mut [u8], par: &mut [u8], n: usize) {
    let bits = (msg.len() + par.len()) * 8;
    let mut done = std::collections::BTreeSet::new();
    while done.len() < n {
        let b = rng.next_u32() as usize % bits;
        if done.insert(b) {
            let (buf, i) = if b / 8 < msg.len() { (&mut *msg, b / 8) } else { (&mut *par, b / 8 - msg.len()) };
            buf[i] ^= 1 << (b % 8);
        }
    }
}

/// Of `trials` words of `len` bytes with `errors` random bit errors each: how many came back exactly right.
fn corrected(len: usize, errors: usize, trials: u32, seed: u64) -> u32 {
    let mut rng = SimRng::new(seed);
    let mut l = Ldpc::new();
    let mut ok = 0;
    for _ in 0..trials {
        let mut msg = vec![0u8; len];
        rng.fill(&mut msg);
        let mut par = vec![0u8; parity_bytes(len)];
        l.encode(&msg, &mut par);
        let (m0, p0) = (msg.clone(), par.clone());
        flip(&mut rng, &mut msg, &mut par, errors);
        if l.decode(&mut msg, &mut par) == Decoded::Corrected(errors as u32) && msg == m0 && par == p0 {
            ok += 1;
        }
    }
    ok
}

/// Of `trials` words of `len` bytes with `errors` random bit errors each: how many were refused (never corrected to another word).
fn refused(len: usize, errors: usize, trials: u32, seed: u64) -> u32 {
    let mut rng = SimRng::new(seed);
    let mut l = Ldpc::new();
    let mut n = 0;
    for _ in 0..trials {
        let mut msg = vec![0u8; len];
        rng.fill(&mut msg);
        let mut par = vec![0u8; parity_bytes(len)];
        l.encode(&msg, &mut par);
        flip(&mut rng, &mut msg, &mut par, errors);
        if l.decode(&mut msg, &mut par) == Decoded::Uncorrectable {
            n += 1;
        }
    }
    n
}

#[test]
fn clean_words_decode_unchanged() {
    let mut rng = SimRng::new(1);
    let mut l = Ldpc::new();
    for len in [512usize, 128, 32, 1] {
        let mut msg = vec![0u8; len];
        rng.fill(&mut msg);
        let mut par = vec![0u8; parity_bytes(len)];
        l.encode(&msg, &mut par);
        let (m0, p0) = (msg.clone(), par.clone());
        assert_eq!(l.decode(&mut msg, &mut par), Decoded::Corrected(0), "{len} bytes");
        assert_eq!((msg, par), (m0, p0));
    }
    assert_eq!((parity_bytes(512), parity_bytes(32)), (128, 32));
}

#[test]
fn a_sector_with_64_bit_errors_is_corrected() {
    // eight times what BCH with t = 8 corrects in the same 512 bytes (the limit is near 80: tests/ldpc_tests.rs `measure`)
    assert_eq!(corrected(512, 64, 100, 7), 100);
    assert_eq!(corrected(512, 1, 50, 8), 50);
}

#[test]
fn the_shortened_record_code_corrects_24_bit_errors() {
    assert_eq!(corrected(32, 24, 100, 9), 100);
    assert_eq!(corrected(100, 12, 50, 10), 50); // less padding, so fewer certain bits for the decoder
}

#[test]
fn words_with_far_too_many_errors_are_refused() {
    assert_eq!(refused(512, 200, 50, 11), 50);
    assert_eq!(refused(32, 80, 50, 12), 50);
}

#[test]
#[ignore = "a measurement: prints the correction rate by error count"]
fn measure() {
    for (len, errors) in [(512usize, &[64usize, 80, 96, 112][..]), (32, &[16, 24, 32, 40][..])] {
        for &e in errors {
            println!("{len:3} bytes, {e:3} errors: {}/200 corrected", corrected(len, e, 200, e as u64));
        }
    }
}
