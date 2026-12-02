//! The hand-written LMS (src/hw/rot.rs: LMS_SHA256_M32_H5 with LMOTS_SHA256_N32_W8) against RustCrypto's `lms-signature`, an
//! independent implementation of RFC 8554 (a dev-dependency only: the release candidate needs `getrandom` and does not build for the
//! boards, so the firmware keeps its own verifier).
//!
//! Same seed and identifier give the same public key (both derive keys as in RFC 8554 Appendix A); every signature one side makes,
//! the other verifies; a changed message or signature is rejected by both.
//!
//! Run:  cargo test --release --features sim --test lms_interop_tests

use lms_signature::lms::{LmsSha256M32H5, Signature, SigningKey, VerifyingKey};
use lms_signature::ots::LmsOtsSha256N32W8;
use signature::{RandomizedSignerMut, Verifier};
use ssd_dma_fw_embassy::rot::lms::LmsKey;
use ssd_dma_fw_embassy::rot::{lms_verify, LMS_PUBKEY_LEN, LMS_SIG_LEN};

type Mode = LmsSha256M32H5<LmsOtsSha256N32W8>;

const SEED: [u8; 32] = [0x5e; 32];
const ID: [u8; 16] = *b"nvme-rs interop!";

/// RFC 8554 encoding of their public key.
fn encode(vk: VerifyingKey<Mode>) -> Vec<u8> {
    let a: hybrid_array::Array<u8, _> = vk.into();
    a.to_vec()
}

fn theirs_verify(pk: &[u8], msg: &[u8], sig: &[u8]) -> bool {
    let Ok(vk) = VerifyingKey::<Mode>::try_from(pk) else { return false };
    let Ok(s) = Signature::<Mode>::try_from(sig) else { return false };
    vk.verify(msg, &s).is_ok()
}

#[test]
fn the_same_seed_gives_the_same_public_key() {
    let ours = LmsKey::new(SEED, ID).public_key();
    let theirs = encode(SigningKey::<Mode>::new_from_seed(ID.into(), SEED).unwrap().public());
    assert_eq!(ours.len(), LMS_PUBKEY_LEN);
    assert_eq!(&ours[..], &theirs[..]);
}

#[test]
fn our_signatures_verify_with_lms_signature() {
    let mut k = LmsKey::new(SEED, ID);
    let pk = k.public_key();
    // first, second and last leaf of the 32
    for q in 0..32u32 {
        let msg = format!("image {q}");
        let sig = k.sign(msg.as_bytes()).expect("a one-time key left");
        assert_eq!(sig.len(), LMS_SIG_LEN);
        if q < 2 || q == 31 {
            assert!(theirs_verify(&pk, msg.as_bytes(), &sig), "leaf {q}");
            assert!(!theirs_verify(&pk, b"other", &sig), "leaf {q}: another message");
            let mut bad = sig.clone();
            bad[LMS_SIG_LEN - 1] ^= 1;
            assert!(!theirs_verify(&pk, msg.as_bytes(), &bad), "leaf {q}: a changed path");
        }
    }
    assert!(k.sign(b"33rd").is_none(), "all 32 one-time keys are used");
}

#[test]
fn lms_signature_signatures_verify_with_ours() {
    let mut sk = SigningKey::<Mode>::new_from_seed(ID.into(), SEED).unwrap();
    let pk = encode(sk.public());
    let mut rng = getrandom::SysRng;
    for q in 0..3 {
        let msg = format!("their image {q}");
        let sig: Vec<u8> = sk.try_sign_with_rng(&mut rng, msg.as_bytes()).unwrap().into();
        assert!(lms_verify(&pk, msg.as_bytes(), &sig), "leaf {q}");
        assert!(!lms_verify(&pk, b"other", &sig), "leaf {q}: another message");
        let mut bad = sig.clone();
        bad[40] ^= 1; // inside the one-time signature
        assert!(!lms_verify(&pk, msg.as_bytes(), &bad), "leaf {q}: a changed signature");
    }
}
