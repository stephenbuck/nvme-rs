//! The BCH engine on its own: encode, decode, the limits.
//!
//! Run:  cargo test --release --features sim --test bch_tests

use ssd_dma_fw_embassy::bch::*;

fn rnd(x: &mut u64) -> u64 {
    *x ^= *x << 13;
    *x ^= *x >> 7;
    *x ^= *x << 17;
    *x
}

fn word(seed: u64, n: usize) -> Vec<u8> {
    let mut x = seed | 1;
    (0..n).map(|_| rnd(&mut x) as u8).collect()
}

fn flip(data: &mut [u8], parity: &mut [u8], pbits: usize, positions: &[usize]) {
    let db = data.len() * 8;
    for &k in positions {
        let k = k % (db + pbits);
        if k < db {
            data[k / 8] ^= 0x80 >> (k % 8);
        } else {
            let q = k - db;
            parity[q / 8] ^= 0x80 >> (q % 8);
        }
    }
}

#[test]
fn a_clean_word_decodes_unchanged() {
    let b = Bch::new(8);
    assert_eq!((b.parity_bits(), b.parity_bytes()), (104, 13));
    let d = word(1, 512);
    let mut par = vec![0u8; b.parity_bytes()];
    b.encode(&d, &mut par);
    let mut d2 = d.clone();
    assert_eq!(b.decode(&mut d2, &mut par), Decoded::Corrected(0));
    assert_eq!(d, d2);
}

#[test]
fn up_to_t_errors_are_corrected_anywhere_in_the_word() {
    for t in [1usize, 4, 8, 9] {
        let b = Bch::new(t);
        let mut x = 0x1234_5678_9abc_def1u64;
        for case in 0..60 {
            let d = word(case + 7, 512);
            let mut par = vec![0u8; b.parity_bytes()];
            b.encode(&d, &mut par);
            let (mut d2, mut p2) = (d.clone(), par.clone());
            let n = 1 + (case as usize % t);
            let mut pos: Vec<usize> = Vec::new();
            while pos.len() < n {
                let q = (rnd(&mut x) as usize) % (512 * 8 + b.parity_bits());
                if !pos.contains(&q) {
                    pos.push(q);
                }
            }
            flip(&mut d2, &mut p2, b.parity_bits(), &pos);
            assert_eq!(b.decode(&mut d2, &mut p2), Decoded::Corrected(n as u32), "t={t} n={n} case {case}");
            assert_eq!(d, d2, "data repaired (t={t}, case {case})");
            assert_eq!(par, p2, "parity repaired");
        }
    }
}

#[test]
fn more_than_t_errors_are_reported_or_at_least_never_pass_as_clean() {
    let b = Bch::new(8);
    let mut x = 99u64;
    let mut unc = 0;
    for case in 0..80 {
        let d = word(case + 100, 512);
        let mut par = vec![0u8; b.parity_bytes()];
        b.encode(&d, &mut par);
        let (mut d2, mut p2) = (d.clone(), par.clone());
        let n = 9 + (case as usize % 8);
        let mut pos: Vec<usize> = Vec::new();
        while pos.len() < n {
            let q = (rnd(&mut x) as usize) % (512 * 8 + b.parity_bits());
            if !pos.contains(&q) {
                pos.push(q);
            }
        }
        flip(&mut d2, &mut p2, b.parity_bits(), &pos);
        match b.decode(&mut d2, &mut p2) {
            Decoded::Uncorrectable => unc += 1,
            Decoded::Corrected(k) => {
                // a miscorrection: the word is now a valid codeword, but not the one that was written
                assert!(k as usize <= 8);
                assert_ne!(d, d2, "{n} errors cannot be repaired back to the original");
            }
        }
    }
    assert!(unc >= 60, "most over-limit patterns are detected: {unc} of 80");
}

#[test]
fn parity_is_a_function_of_the_data_only() {
    let b = Bch::new(8);
    let d = word(5, 512);
    let (mut p1, mut p2) = (vec![0u8; 13], vec![0xAAu8; 13]);
    b.encode(&d, &mut p1);
    b.encode(&d, &mut p2);
    assert_eq!(p1, p2);
    let mut e = d.clone();
    e[17] ^= 1;
    let mut p3 = vec![0u8; 13];
    b.encode(&e, &mut p3);
    assert_ne!(p1, p3);
}
