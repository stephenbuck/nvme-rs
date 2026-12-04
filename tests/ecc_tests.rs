//! The NAND controller's page ECC backends (`src/hw/ecc.rs`): a page image (data, out-of-band record, parity) round-trips through each
//! backend this build has, with bit errors corrected up to the backend's strength and refused beyond it.
//!
//! Run:  cargo test --release --features sim --test ecc_tests            (BCH)
//!       cargo test --release --features sim,ecc-ldpc --test ecc_tests   (BCH and LDPC; the controller then uses LDPC)

use nvme_rs::config::PAGE_SIZE;
use nvme_rs::crypto::rng::SimRng;
use nvme_rs::ecc::*;

/// A page image with random data and record, encoded by `e`.
fn image(e: &impl PageEcc, seed: u64) -> Vec<u8> {
    let mut img = vec![0u8; PAGE_SIZE + RECORD + e.parity_len()];
    SimRng::new(seed).fill(&mut img[..PAGE_SIZE + RECORD]);
    e.encode(&mut img);
    img
}

/// Flip `per` random bits in each 512-byte sector and `per_rec` in the record.
fn damage(img: &mut [u8], per: usize, per_rec: usize, seed: u64) {
    let mut rng = SimRng::new(seed);
    let mut flip = |lo: usize, len: usize, n: usize| {
        let mut done = std::collections::BTreeSet::new();
        while done.len() < n {
            let b = lo * 8 + rng.next_u32() as usize % (len * 8);
            if done.insert(b) {
                img[b / 8] ^= 1 << (b % 8);
            }
        }
    };
    for k in 0..PAGE_SIZE / 512 {
        flip(k * 512, 512, per);
    }
    flip(PAGE_SIZE, RECORD, per_rec);
}

fn round_trip(mut e: impl PageEcc, per: usize, per_rec: usize) {
    let clean = image(&e, 1);
    let mut img = clean.clone();
    assert_eq!(e.decode(&mut img), Some((0, 0)), "{}: a clean page", e.name());
    damage(&mut img, per, per_rec, 2);
    let (worst, total) = e.decode(&mut img).unwrap_or_else(|| panic!("{}: {per} errors per sector", e.name()));
    assert_eq!(img[..PAGE_SIZE + RECORD], clean[..PAGE_SIZE + RECORD], "{}", e.name());
    assert!(worst >= per as u32 && total == (8 * per + per_rec) as u32, "{}: worst {worst}, total {total}", e.name());
}

#[test]
fn bch_corrects_t_errors_per_sector_and_record() {
    // the record rides in the first codeword with sector 0, so the first codeword takes both counts: t = 8 shared as 6 + 2
    round_trip(BchPage::new(8).unwrap(), 6, 2);
    assert_eq!(BchPage::new(8).unwrap().parity_len(), 8 * 13);
}

#[test]
fn bch_refuses_more_than_t() {
    let mut e = BchPage::new(4).unwrap();
    let mut img = image(&e, 3);
    damage(&mut img, 12, 0, 4);
    assert_eq!(e.decode(&mut img), None);
    assert!(BchPage::new(0).is_none() && BchPage::new(10).is_none());
}

#[test]
fn the_builds_backend_is_chosen_by_feature() {
    let e = EccBackend::for_chip(8).unwrap();
    assert_eq!(e.name(), if cfg!(feature = "ecc-ldpc") { "ldpc" } else { "bch" });
    assert!(EccBackend::for_chip(0).is_none());
    assert!(RECORD + e.parity_len() < nvme_rs::onfi::SPARE_SIZE, "the parity fits the die's spare area");
}

#[cfg(feature = "ecc-ldpc")]
#[test]
fn ldpc_corrects_eight_times_what_bch_does() {
    round_trip(LdpcPage::new(), 64, 24);
    assert_eq!(LdpcPage::new().parity_len(), 8 * 128 + 32);
}

#[cfg(feature = "ecc-ldpc")]
#[test]
fn ldpc_refuses_a_page_with_far_too_many_errors() {
    let mut e = LdpcPage::new();
    let mut img = image(&e, 5);
    damage(&mut img, 200, 0, 6);
    assert_eq!(e.decode(&mut img), None);
}
