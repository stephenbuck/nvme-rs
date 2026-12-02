//! Root of trust: SHA-256 / HMAC, LMS signatures, signed firmware, secure boot, anti-rollback, attestation.
//!
//! Run:  cargo test --release --features sim --test rot_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::fwupdate::*;
use ssd_dma_fw_embassy::nvme::NvmeStatus;
use ssd_dma_fw_embassy::otp::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::rot::lms::LmsKey;
use ssd_dma_fw_embassy::rot::*;
use ssd_dma_fw_embassy::vendor::*;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

fn key(n: u8) -> LmsKey {
    LmsKey::new([n; 32], [n ^ 0x5A; 16])
}

fn payload(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)).collect()
}

fn image(rev: &str, n: usize) -> Vec<u8> {
    build_fw_image(rev, 0, &payload(n, rev.as_bytes()[0]))
}

const UDS: [u32; 8] = [0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8];

fn words(h: &[u8; 32]) -> Vec<u32> {
    h.chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect()
}

fn uds_bytes() -> [u8; 32] {
    let mut b = [0u8; 32];
    for (i, w) in UDS.iter().enumerate() {
        b[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
    }
    b
}

/// Provision and secure a device that trusts `k0` (and optionally `k1`).
async fn secure(ssd: &Ssd, k0: &LmsKey, k1: Option<&LmsKey>, cfg: u32) {
    ssd.otp_advance_lifecycle(Lifecycle::Manufacturing).await.unwrap();
    for (i, w) in [0xD0u32, 0xD1, 0xD2, 0xD3].iter().enumerate() {
        ssd.otp_program(W_UID + i, *w).await.unwrap();
    }
    for (i, w) in UDS.iter().enumerate() {
        ssd.otp_program(W_UDS + i, *w).await.unwrap();
    }
    ssd.otp_advance_lifecycle(Lifecycle::Provisioned).await.unwrap();
    for (i, w) in words(&sha256(&k0.public_key())).iter().enumerate() {
        ssd.otp_program(W_ROTPK0 + i, *w).await.unwrap();
    }
    if let Some(k1) = k1 {
        for (i, w) in words(&sha256(&k1.public_key())).iter().enumerate() {
            ssd.otp_program(W_ROTPK1 + i, *w).await.unwrap();
        }
    }
    ssd.otp_program(W_CONFIG, cfg).await.unwrap();
    ssd.otp_advance_lifecycle(Lifecycle::Secured).await.unwrap();
}

async fn commit(ssd: &Ssd, img: &[u8], slot: u8, ca: u8) -> NvmeStatus {
    ssd.fw_download(img).await.unwrap();
    ssd.fw_commit(slot, ca).await
}

// ---- primitives ---------------------------------------------------------------------------------

#[test]
fn sha256_vectors() {
    assert_eq!(hex(&sha256(b"")), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    assert_eq!(hex(&sha256(b"abc")), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    assert_eq!(hex(&sha256(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq")), "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    // one million 'a', fed in odd sized pieces
    let mut h = Sha256::new();
    let chunk = vec![b'a'; 997];
    let mut left = 1_000_000usize;
    while left > 0 {
        let n = left.min(chunk.len());
        h.update(&chunk[..n]);
        left -= n;
    }
    assert_eq!(hex(&h.finalize()), "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    // padding boundaries: 55, 56, 63, 64 bytes agree with the one-shot over split input
    for n in [55usize, 56, 63, 64, 65, 119, 120] {
        let d = payload(n, 3);
        let mut h = Sha256::new();
        h.update(&d[..n / 2]);
        h.update(&d[n / 2..]);
        assert_eq!(h.finalize(), sha256(&d), "{n}");
    }
}

#[test]
fn hmac_vectors() {
    // RFC 4231 test case 1 and 2
    assert_eq!(hex(&hmac_sha256(&[0x0b; 20], b"Hi There")), "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7");
    assert_eq!(hex(&hmac_sha256(b"Jefe", b"what do ya want for nothing?")), "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
    // a key longer than the block is hashed first (RFC 4231 test case 6)
    assert_eq!(
        hex(&hmac_sha256(&[0xaa; 131], b"Test Using Larger Than Block-Size Key - Hash Key First")),
        "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54"
    );
}

/// RFC 8554 Appendix F, test case 2 (LMS_SHA256_M32_H5 / LMOTS_SHA256_N32_W8, q = 4), as published in Botan's `pubkey/lms.vec`:
/// the seed, the message, the public key and the SHA-256 of the signature (the RFC prints the signature itself; the hash pins every byte).
/// The identifier I comes from the public key.  An independent Python implementation of RFC 8554 gave the same hash.
#[test]
fn lms_matches_the_rfc_8554_test_case_2() {
    fn unhex(s: &str) -> Vec<u8> {
        (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap()).collect()
    }
    let seed: [u8; 32] = unhex("a1c4696e2608035a886100d05cd99945eb3370731884a8235e2fb3d4d71f2547").try_into().unwrap();
    let pk = unhex("0000000500000004215f83b7ccb9acbcd08db97b0d04dc2ba1cd035833e0e90059603f26e07ad2aad152338e7a5e5984bcd5f7bb4eba40b7");
    let msg = b"The enumeration in the Constitution, of certain rights, shall not be construed to deny or disparage others retained by the people.\n";
    let id: [u8; 16] = pk[8..24].try_into().unwrap();
    let mut k = LmsKey::new(seed, id).with_used(4);
    assert_eq!(&k.public_key()[..], &pk[..], "public key (the whole tree of 32 one-time keys)");
    let sig = k.sign(msg).unwrap();
    assert_eq!(sig.len(), LMS_SIG_LEN);
    assert_eq!(hex(&sha256(&sig)), "987a83f7670a93837c484888fde579ca3653db8b66c9339b3c03b1e9b949d771", "signature bytes");
    assert!(lms_verify(&pk, msg, &sig));
    // any change to the message, the signature or the key is caught
    assert!(!lms_verify(&pk, &msg[..msg.len() - 1], &sig));
    for at in [0usize, 7, 8, 39, 40, 500, 1100, sig.len() - 33, sig.len() - 1] {
        let mut bad = sig.clone();
        bad[at] ^= 1;
        assert!(!lms_verify(&pk, msg, &bad), "flipped byte {at}");
    }
    let mut other = pk.clone();
    other[40] ^= 1;
    assert!(!lms_verify(&other, msg, &sig));
}

#[test]
fn lms_sign_and_verify() {
    let mut k = key(1);
    let pk = k.public_key();
    assert_eq!(pk.len(), LMS_PUBKEY_LEN);
    assert_eq!(&pk[0..4], &5u32.to_be_bytes());
    assert_eq!(&pk[4..8], &4u32.to_be_bytes());
    let sig = k.sign(b"message").unwrap();
    assert_eq!(sig.len(), LMS_SIG_LEN);
    assert!(lms_verify(&pk, b"message", &sig));
    assert!(!lms_verify(&pk, b"messagE", &sig), "other message");
    assert!(!lms_verify(&key(2).public_key(), b"message", &sig), "other key");
    // every part of the signature matters
    for at in [0usize, 5, 8, 39, 40, 41, 1000, 40 + 34 * 32 - 1, 40 + 34 * 32 + 3, LMS_SIG_LEN - 1] {
        let mut bad = sig.clone();
        bad[at] ^= 0x01;
        assert!(!lms_verify(&pk, b"message", &bad), "flip at {at}");
    }
    assert!(!lms_verify(&pk, b"message", &sig[..sig.len() - 1]));
    assert!(!lms_verify(&pk[..55], b"message", &sig));
    // a second one-time key gives a different, also valid signature; leaves are used once each
    let s2 = k.sign(b"message").unwrap();
    assert_ne!(s2, sig);
    assert!(lms_verify(&pk, b"message", &s2));
    assert_eq!(k.remaining(), 30);
    // the leaf index is part of what is signed: a signature moved to another leaf fails
    let mut moved = sig.clone();
    moved[3] ^= 0x02;
    assert!(!lms_verify(&pk, b"message", &moved));
    // the tree is exhausted after 32
    let mut k = key(3);
    for _ in 0..32 {
        assert!(k.sign(b"x").is_some());
    }
    assert!(k.sign(b"x").is_none());
}

// ---- images and secure boot -------------------------------------------------------------------------

#[test]
fn image_verification_rules() {
    let (mut k0, mut other) = (key(10), key(11));
    let ssd = Ssd::new();
    run(&ssd, async {
        secure(&ssd, &k0, None, CFG_SECURE_BOOT | CFG_ROLLBACK).await;
        let img = image("2.0.0", 5000);
        assert_eq!(ssd.rot_verify_image(&img), Err(RotError::Unsigned));
        assert_eq!(ssd.rot_verify_image(&img[..10]), Err(RotError::BadImage));
        let good = k0.sign_image(&img, 3).unwrap();
        let info = ssd.rot_verify_image(&good).unwrap();
        assert_eq!((info.svn, info.slot), (3, 0));
        assert_eq!(info.digest, sha256(&img));
        assert_eq!(info.key_hash, sha256(&k0.public_key()));
        // a key nobody fused
        assert_eq!(ssd.rot_verify_image(&other.sign_image(&img, 3).unwrap()), Err(RotError::UntrustedKey));
        // tampering with the payload (CRC is not the root of trust: fix it up), the SVN, or the signature
        let mut t = good.clone();
        t[IMG_HEADER_LEN + 100] ^= 1;
        assert_eq!(ssd.rot_verify_image(&t), Err(RotError::BadImage), "the image CRC catches it first");
        let mut t = good.clone();
        let n = img.len();
        t[n + 8] ^= 1; // SVN 3 -> 2
        assert_eq!(ssd.rot_verify_image(&t), Err(RotError::BadSignature));
        let mut t = good.clone();
        let last = t.len() - 1;
        t[last] ^= 1;
        assert_eq!(ssd.rot_verify_image(&t), Err(RotError::BadSignature));
        // a re-signed image with another payload under a trusted key is fine, and a truncated trailer is not
        assert!(ssd.rot_verify_image(&k0.sign_image(&image("2.0.1", 100), 3).unwrap()).is_ok());
        assert_eq!(ssd.rot_verify_image(&good[..good.len() - 1]), Err(RotError::Unsigned));
        // rollback: burn the SVN counter above the image
        ssd.otp_program(W_SVN, 0b1111).await.unwrap();
        assert_eq!(ssd.rot_verify_image(&good), Err(RotError::Rollback { svn: 3, min: 4 }));
        assert!(ssd.rot_verify_image(&k0.sign_image(&img, 4).unwrap()).is_ok());
    });
}

#[test]
fn key_rotation_with_revocation() {
    let (mut k0, mut k1) = (key(20), key(21));
    let ssd = Ssd::new();
    run(&ssd, async {
        secure(&ssd, &k0, Some(&k1), CFG_SECURE_BOOT).await;
        // frozen by securing: the second slot was fused before, so both keys work
        let img = image("3.0.0", 300);
        assert_eq!(ssd.rot_verify_image(&k0.sign_image(&img, 1).unwrap()).unwrap().slot, 0);
        assert_eq!(ssd.rot_verify_image(&k1.sign_image(&img, 1).unwrap()).unwrap().slot, 1);
        // revoking key 0 (allowed after securing) stops its images
        ssd.otp_program(W_CONFIG, CFG_REVOKE0).await.unwrap();
        assert_eq!(ssd.rot_verify_image(&k0.sign_image(&img, 1).unwrap()), Err(RotError::UntrustedKey));
        assert!(ssd.rot_verify_image(&k1.sign_image(&img, 1).unwrap()).is_ok());
    });
}

#[test]
fn commit_is_gated_by_the_signature() {
    let (mut k0, mut other) = (key(30), key(31));
    let ssd = Ssd::new();
    run(&ssd, async {
        // before securing anything is accepted
        assert_eq!(commit(&ssd, &image("1.5.0", 400), 2, CA_REPLACE).await, NvmeStatus::SUCCESS);
        secure(&ssd, &k0, None, CFG_SECURE_BOOT).await;
        let before = ssd.rot_stats().commit_rejects;
        assert_eq!(commit(&ssd, &image("2.0.0", 400), 3, CA_REPLACE).await, NvmeStatus::FW_INVALID_IMAGE, "unsigned");
        assert_eq!(commit(&ssd, &other.sign_image(&image("2.0.0", 400), 1).unwrap(), 3, CA_REPLACE).await, NvmeStatus::FW_INVALID_IMAGE, "untrusted key");
        assert_eq!(ssd.rot_stats().commit_rejects, before + 2);
        assert_eq!(ssd.fw_slot_info().await.unwrap().revs[2], None, "nothing was stored");
        assert_eq!(commit(&ssd, &k0.sign_image(&image("2.0.0", 400), 1).unwrap(), 3, CA_REPLACE).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fw_slot_info().await.unwrap().revs[2].as_deref(), Some("2.0.0"));
        // a signature with the download only partly covering the trailer is a failed signature
        let mut s = k0.sign_image(&image("2.1.0", 400), 1).unwrap();
        let n = s.len();
        s[n - 40] ^= 0xFF;
        assert_eq!(commit(&ssd, &s, 2, CA_REPLACE).await, NvmeStatus::FW_INVALID_IMAGE);
    });
}

/// Boot partition images need a trusted signature once the secure boot fuse is blown.
#[cfg(feature = "bootpart")]
#[test]
fn boot_partition_images_are_gated_by_the_signature() {
    let (mut k0, mut other) = (key(60), key(61));
    let ssd = Ssd::new();
    let img = image("5.0.0", 700);
    run(&ssd, async {
        let bp = |id: u32| 6u32 << 3 | id << 31; // Firmware Commit, replace boot partition
        // before securing, anything is a boot partition image
        ssd.fw_download(&payload(300, 1)).await.unwrap();
        assert_eq!(ssd.fw_commit_raw(bp(0)).await, NvmeStatus::SUCCESS);
        secure(&ssd, &k0, None, CFG_SECURE_BOOT).await;
        ssd.fw_download(&payload(300, 2)).await.unwrap();
        assert_eq!(ssd.fw_commit_raw(bp(1)).await, NvmeStatus::FW_INVALID_IMAGE, "opaque data");
        ssd.fw_download(&img).await.unwrap();
        assert_eq!(ssd.fw_commit_raw(bp(1)).await, NvmeStatus::FW_INVALID_IMAGE, "unsigned");
        ssd.fw_download(&other.sign_image(&img, 1).unwrap()).await.unwrap();
        assert_eq!(ssd.fw_commit_raw(bp(1)).await, NvmeStatus::FW_INVALID_IMAGE, "untrusted key");
        assert!(ssd.bp_state().image(1).is_empty(), "nothing was stored");
        let signed = k0.sign_image(&img, 1).unwrap();
        ssd.fw_download(&signed).await.unwrap();
        assert_eq!(ssd.fw_commit_raw(bp(1)).await, NvmeStatus::SUCCESS);
        assert_eq!(&ssd.bp_state().image(1)[..signed.len()], &signed[..]);
    });
}

/// With secure boot the slot that holds the factory image is read-only: it is the golden image the boot ROM falls back to, and it has no copy.
#[test]
fn the_factory_slot_is_read_only_under_secure_boot() {
    let mut k0 = key(70);
    let ssd = Ssd::new();
    run(&ssd, async {
        secure(&ssd, &k0, None, CFG_SECURE_BOOT).await;
        let signed = |k: &mut LmsKey, r: &str| k.sign_image(&image(r, 300), 1).unwrap();
        // naming the slot, and letting the controller choose, with the factory image in slot 1
        assert_eq!(commit(&ssd, &signed(&mut k0, "6.0.0"), 1, CA_REPLACE).await, NvmeStatus::FW_INVALID_SLOT);
        for r in ["6.0.1", "6.0.2", "6.0.3"] {
            assert_eq!(commit(&ssd, &signed(&mut k0, r), 0, CA_REPLACE).await, NvmeStatus::SUCCESS, "{r}");
            let info = ssd.fw_slot_info().await.unwrap();
            assert!(info.revs[0].as_deref() != Some(r), "the factory slot was not chosen for {r}");
        }
        assert_eq!(ssd.fw_slot_info().await.unwrap().revs[0].as_deref(), Some("0.2.0"), "the factory image is still there");
        // a slot with another image is not locked
        assert_eq!(commit(&ssd, &signed(&mut k0, "6.1.0"), 2, CA_REPLACE).await, NvmeStatus::SUCCESS);
    });
    // before the fuse the factory slot can be replaced, as it always could
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(commit(&ssd, &image("9.0.0", 300), 1, CA_REPLACE).await, NvmeStatus::SUCCESS);
    });
}

/// Damage to a signed image, its trailer or its signature, and short or long downloads, are never accepted and never crash the verifier.
#[test]
fn a_damaged_signed_image_is_never_accepted() {
    let mut k0 = key(71);
    let ssd = Ssd::new();
    let good = k0.sign_image(&image("7.0.0", 600), 1).unwrap();
    run(&ssd, async {
        secure(&ssd, &k0, None, CFG_SECURE_BOOT).await;
        assert!(ssd.rot_verify_image(&good).is_ok());
        let size = parse_fw_image(&good).unwrap().size as usize;
        // one flipped bit at a time: all of the header and trailer fields, then every 13th byte of the rest
        let mut at: Vec<usize> = (0..64).chain(size..size + 12 + 56 + 8).collect();
        at.extend((size + 76..good.len()).step_by(13));
        for &i in &at {
            for bit in [0u8, 7] {
                let mut b = good.clone();
                b[i] ^= 1 << bit;
                assert!(ssd.rot_verify_image(&b).is_err(), "byte {i} bit {bit} was accepted");
            }
        }
        // every length from nothing to one byte past the end, at the interesting places
        for n in (0..good.len()).filter(|n| *n < 80 || (size.saturating_sub(4)..size + 90).contains(n) || good.len() - n < 40) {
            assert!(ssd.rot_verify_image(&good[..n]).is_err(), "length {n} was accepted");
        }
        // zero padding after the trailer (a download is a multiple of 4 KiB) is ignored: the signed bytes are what was verified
        let mut padded = good.clone();
        padded.resize(good.len() + 100, 0);
        assert!(ssd.rot_verify_image(&padded).is_ok());
        // the signature of one image on another
        let other = k0.sign_image(&image("7.0.1", 600), 1).unwrap();
        let mut spliced = good[..size].to_vec();
        spliced.extend_from_slice(&other[other.len() - TRAILER_LEN..]);
        assert!(ssd.rot_verify_image(&spliced).is_err());
        // the SVN field is signed too
        let mut b = good.clone();
        b[size + 8] = 9;
        assert!(ssd.rot_verify_image(&b).is_err());
    });
}

#[test]
fn boot_runs_the_signed_image_and_measures_it() {
    let mut k0 = key(40);
    let ssd = Ssd::new();
    let img = image("4.0.0", 900);
    let signed = k0.sign_image(&img, 2).unwrap();
    run(&ssd, async {
        secure(&ssd, &k0, None, CFG_SECURE_BOOT).await;
        assert_eq!(commit(&ssd, &signed, 2, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    let b = ssd.rot_boot_record();
    assert_eq!((b.status, b.slot, b.svn, b.golden), (BootStatus::Verified, 2, 2, false));
    assert_eq!(b.fw_hash, sha256(&img));
    assert_eq!(b.key_hash, sha256(&k0.public_key()));
    run(&ssd, async {
        assert_eq!(ssd.identify_controller().await.unwrap().fr, "4.0.0");
        // the controller can be enabled
        ssd.ctrl_disable().await.unwrap();
        ssd.ctrl_enable(8, ssd.host_alloc(4096), ssd.host_alloc(4096)).await.unwrap();
    });
}

#[test]
fn a_corrupted_image_falls_back_to_the_previous_slot_or_the_golden_image() {
    let mut k0 = key(50);
    let ssd = Ssd::new();
    run(&ssd, async {
        secure(&ssd, &k0, None, CFG_SECURE_BOOT).await;
        assert_eq!(commit(&ssd, &k0.sign_image(&image("5.0.0", 700), 1).unwrap(), 2, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    // flash bit rot in slot 2 before the next boot
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.rot_boot_record().slot, 2);
        assert_eq!(commit(&ssd, &k0.sign_image(&image("5.1.0", 700), 1).unwrap(), 3, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    assert!(ssd.rot_corrupt_slot(3, 1000));
    let ssd = ssd.power_cycle();
    let b = ssd.rot_boot_record();
    assert_eq!((b.status, b.slot), (BootStatus::FellBack, 1), "the lowest verifying slot: the golden factory image in slot 1");
    assert!(b.golden);
    assert_eq!(ssd.rot_stats().fallbacks, 1);
    run(&ssd, async {
        assert_eq!(ssd.fw_slot_info().await.unwrap().active, 1);
        assert_eq!(ssd.identify_controller().await.unwrap().fr, "0.2.0");
        ssd.quiesce().await;
    });
    // corrupt slot 2 as well and ask for it to run: still comes up on the golden image
    assert!(ssd.rot_corrupt_slot(2, 1200));
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.rot_boot_record().slot, 1);
}

#[test]
fn nothing_verifies_the_controller_does_not_come_up() {
    let mut k0 = key(60);
    let ssd = Ssd::new();
    run(&ssd, async {
        // the factory image was replaced before the fuse was blown (afterwards its slot is read-only): no golden image is left
        assert_eq!(commit(&ssd, &image("1.0.0", 500), 1, CA_REPLACE).await, NvmeStatus::SUCCESS);
        secure(&ssd, &k0, None, CFG_SECURE_BOOT).await;
        // replace that image in slot 1 with a signed one and run it
        assert_eq!(commit(&ssd, &k0.sign_image(&image("6.0.0", 500), 1).unwrap(), 1, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.rot_boot_record().status, BootStatus::Verified);
    run(&ssd, async {
        ssd.quiesce().await;
    });
    // no golden image is left (slot 1 was replaced and every slot but 1 is empty) and slot 1 rots
    assert!(ssd.rot_corrupt_slot(1, 700));
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.rot_boot_record().status, BootStatus::Failed);
    assert_eq!(ssd.rot_stats().failures as usize, FW_SLOTS, "the active slot and the empty ones");
    // the controller that came up with the boot is fatal and not ready
    assert_ne!(ssd.reg_read32(REG_CSTS) & CSTS_CFS, 0);
    assert_eq!(ssd.reg_read32(REG_CSTS) & CSTS_RDY, 0);
    run(&ssd, async {
        // CC.EN = 1 ends in CSTS.CFS and never ready
        ssd.reg_write32(REG_CC, 0);
        let (asq, acq) = (ssd.host_alloc(4096), ssd.host_alloc(4096));
        assert!(ssd.ctrl_enable(8, asq, acq).await.is_err());
        assert_ne!(ssd.reg_read32(REG_CSTS) & CSTS_CFS, 0);
        assert_eq!(ssd.reg_read32(REG_CSTS) & CSTS_RDY, 0);
        assert_eq!(ssd.rot_attest(&[0; 32]), Err(RotError::BootFailed));
    });
}

#[test]
fn unsecured_devices_boot_anything_and_only_measure() {
    let ssd = Ssd::new();
    let img = image("7.0.0", 256);
    run(&ssd, async {
        assert_eq!(commit(&ssd, &img, 2, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    let b = ssd.rot_boot_record();
    assert_eq!((b.status, b.slot), (BootStatus::Unsecured, 2));
    assert_eq!(b.fw_hash, sha256(&img));
    // without the fuse there is no signature check, but the image CRC still catches bit rot: fall back
    run(&ssd, async {
        ssd.quiesce().await;
    });
    assert!(ssd.rot_corrupt_slot(2, 100));
    let ssd = ssd.power_cycle();
    assert_eq!((ssd.rot_boot_record().status, ssd.rot_boot_record().slot), (BootStatus::FellBack, 1));
}

#[test]
fn anti_rollback_burns_fuses_when_a_newer_image_boots() {
    let mut k0 = key(70);
    let ssd = Ssd::new();
    run(&ssd, async {
        secure(&ssd, &k0, None, CFG_SECURE_BOOT | CFG_ROLLBACK).await;
        assert_eq!(commit(&ssd, &k0.sign_image(&image("8.0.0", 200), 1).unwrap(), 2, CA_REPLACE).await, NvmeStatus::SUCCESS);
        assert_eq!(commit(&ssd, &k0.sign_image(&image("8.1.0", 200), 5).unwrap(), 3, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.otp_min_svn(), 0);
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.rot_boot_record().slot, 3);
    assert_eq!(ssd.otp_min_svn(), 5, "the boot raised the floor");
    assert_eq!(ssd.rot_stats().svn_burns, 5);
    run(&ssd, async {
        // the old image (SVN 1) can no longer be committed, and slot 2's copy no longer boots
        assert_eq!(commit(&ssd, &k0.sign_image(&image("8.0.1", 200), 1).unwrap(), 2, CA_REPLACE).await, NvmeStatus::FW_INVALID_IMAGE);
        assert_eq!(ssd.fw_commit(2, CA_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    let b = ssd.rot_boot_record();
    assert_eq!((b.status, b.slot), (BootStatus::FellBack, 1), "slot 2 is below the floor, slot 1 is the golden image");
}

#[test]
fn without_the_rollback_fuse_the_counter_stays_put() {
    let mut k0 = key(75);
    let ssd = Ssd::new();
    run(&ssd, async {
        secure(&ssd, &k0, None, CFG_SECURE_BOOT).await;
        assert_eq!(commit(&ssd, &k0.sign_image(&image("9.0.0", 200), 9).unwrap(), 2, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.rot_boot_record().slot, 2);
    assert_eq!(ssd.otp_min_svn(), 0);
}

// ---- attestation -------------------------------------------------------------------------------------

#[test]
fn attestation_report() {
    let mut k0 = key(80);
    let ssd = Ssd::new();
    let img = image("A.0.0", 640);
    let nonce = [0x77u8; 32];
    run(&ssd, async {
        assert_eq!(ssd.rot_attest(&nonce), Err(RotError::NotProvisioned));
        secure(&ssd, &k0, None, CFG_SECURE_BOOT | CFG_DEBUG_LOCK).await;
        assert_eq!(commit(&ssd, &k0.sign_image(&img, 4).unwrap(), 2, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    let r = ssd.rot_attest(&nonce).unwrap();
    assert_eq!(r.len(), ATTEST_LEN);
    // the manufacturer, who knows the UDS, checks it
    let a = verify_attestation(&uds_bytes(), &r).expect("MAC verifies");
    assert_eq!(a.lifecycle, Lifecycle::Secured);
    assert!(a.secure_boot && a.debug_locked && !a.rollback_protection && !a.fell_back && !a.golden);
    assert_eq!((a.svn, a.min_svn), (4, 0));
    assert_eq!(a.uid[..4], 0xD0u32.to_le_bytes());
    assert_eq!(a.fw_hash, sha256(&img));
    assert_eq!(a.key_hash, sha256(&k0.public_key()));
    assert_eq!(a.nonce, nonce);
    // wrong secret, any flipped bit, other length
    let mut wrong = uds_bytes();
    wrong[0] ^= 1;
    assert!(verify_attestation(&wrong, &r).is_none());
    for at in [0usize, 6, 7, 8, 20, 40, 70, 100, 128, 159] {
        let mut t = r;
        t[at] ^= 1;
        assert!(verify_attestation(&uds_bytes(), &t).is_none(), "flip at {at}");
    }
    assert!(verify_attestation(&uds_bytes(), &r[..159]).is_none());
    // a fresh nonce gives a different report; the same nonce the same one
    assert_ne!(ssd.rot_attest(&[1; 32]).unwrap(), r);
    assert_eq!(ssd.rot_attest(&nonce).unwrap(), r);
    // different firmware, different key: the alias key moves with the measurement, so a report cannot be forged
    // by presenting one firmware's report as another's
    let mut forged = r;
    forged[32..64].copy_from_slice(&sha256(b"other"));
    assert!(verify_attestation(&uds_bytes(), &forged).is_none());
    assert_eq!(ssd.rot_stats().attestations, 3);
}

#[test]
fn attestation_reports_a_fallback_to_the_golden_image() {
    let mut k0 = key(85);
    let ssd = Ssd::new();
    run(&ssd, async {
        secure(&ssd, &k0, None, CFG_SECURE_BOOT).await;
        assert_eq!(commit(&ssd, &k0.sign_image(&image("B.0.0", 640), 1).unwrap(), 2, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        ssd.quiesce().await;
    });
    assert!(ssd.rot_corrupt_slot(2, 900));
    let ssd = ssd.power_cycle();
    // the committed image was activated by the first reset; the corrupted one is the running one now
    let a = verify_attestation(&uds_bytes(), &ssd.rot_attest(&[0; 32]).unwrap()).unwrap();
    assert!(a.fell_back && a.golden);
    assert_eq!(a.svn, 0);
}

#[test]
fn vendor_interface() {
    let mut k0 = key(90);
    let ssd = Ssd::new();
    run(&ssd, async {
        // not provisioned: no attestation
        assert_eq!(ssd.vendor_admin_cmd(VND_ADMIN_ROT_ATTEST, 0, [0; 4], &[1; 32], ATTEST_LEN).await.unwrap_err(), NvmeStatus::COMMAND_SEQUENCE_ERROR);
        let (st, _) = ssd.vendor_admin_cmd(VND_ADMIN_ROT_STATUS, 0, [0; 4], &[], 48).await.unwrap();
        assert_eq!((st[0], st[1]), (0, 0));
        secure(&ssd, &k0, None, CFG_SECURE_BOOT | CFG_ROLLBACK).await;
        assert_eq!(commit(&ssd, &k0.sign_image(&image("C.0.0", 640), 2).unwrap(), 2, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let (st, _) = ssd.vendor_admin_cmd(VND_ADMIN_ROT_STATUS, 0, [0; 4], &[], 48).await.unwrap();
        assert_eq!((st[0], st[1], st[2]), (Lifecycle::Secured.to_u8(), 2, 2), "secured, verified, slot 2");
        assert_eq!(u32::from_le_bytes(st[4..8].try_into().unwrap()), 2, "min SVN");
        assert_eq!(u32::from_le_bytes(st[8..12].try_into().unwrap()), 2, "SVN");
        let nonce = [0x42u8; 32];
        let (rep, _) = ssd.vendor_admin_cmd(VND_ADMIN_ROT_ATTEST, 0, [0; 4], &nonce, ATTEST_LEN).await.unwrap();
        assert_eq!(rep, ssd.rot_attest(&nonce).unwrap().to_vec());
        assert!(verify_attestation(&uds_bytes(), &rep).is_some());
        // the fuses cannot be rewritten through the vendor commands once secured
        let w = 0xFFu32.to_le_bytes();
        assert_eq!(ssd.vendor_admin_cmd(VND_ADMIN_OTP_PROGRAM, 0, [W_ROTPK0 as u32, 0, 0, 0], &w, 0).await.unwrap_err(), NvmeStatus::ACCESS_DENIED);
    });
}
