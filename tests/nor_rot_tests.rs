//! Signed firmware commits and power cuts: with secure boot on and the firmware slots in NOR flash, the power is cut at every program and erase
//! step of a Firmware Commit.  After each cut the drive is mounted again and must boot something that verifies: a slot is either absent or holds a
//! whole image that passes the root of trust (never a half written or half signed one), and the boot ROM never ends in `Failed`.
//!
//! The fuses are not in the NOR in this model (they are in `Ssd`), so every boot programs the same fuses again before the boot ROM runs, as the
//! same chip would have them.
//!
//! Run:  cargo test --release --features sim,rot --test nor_rot_tests

use std::future::Future;

use ssd_dma_fw_embassy::fwupdate::*;
use ssd_dma_fw_embassy::nor::*;
use ssd_dma_fw_embassy::nvme::NvmeStatus;
use ssd_dma_fw_embassy::otp::*;
use ssd_dma_fw_embassy::rot::lms::LmsKey;
use ssd_dma_fw_embassy::rot::*;
use ssd_dma_fw_embassy::{sim, Ssd};

const FLASH: usize = 4 * 1024 * 1024 + 4096 * 8;
const UDS: [u32; 8] = [0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8];

fn boot_with<R, B: Future<Output = R>>(f: &SimNor, body: impl FnOnce(&'static Ssd) -> B) -> R {
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    sim::run(ssd.drive_with_nor(f.clone(), body(ssd))).expect("mount")
}

fn words(h: &[u8; 32]) -> Vec<u32> {
    h.chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect()
}

/// Provision and secure a device that trusts `k0`.
async fn secure(ssd: &Ssd, k0: &LmsKey) {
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
    ssd.otp_program(W_CONFIG, CFG_SECURE_BOOT).await.unwrap();
    ssd.otp_advance_lifecycle(Lifecycle::Secured).await.unwrap();
}

fn image(rev: &str, n: usize) -> Vec<u8> {
    let payload: Vec<u8> = (0..n).map(|i| (i as u8).wrapping_mul(7).wrapping_add(rev.as_bytes()[1])).collect();
    build_fw_image(rev, 0, &payload)
}

/// What the drive must look like after any cut: slot 2 holds nothing or one of `known` (rev, plain image) whole, and boot verifies.
async fn check_after(ssd: &Ssd, k0: &LmsKey, known: &[(&str, &[u8])], what: &str) -> bool {
    secure(ssd, k0).await;
    let log = ssd.fw_slot_info().await.unwrap();
    ssd.rot_boot();
    let b = ssd.rot_boot_record();
    assert_ne!(b.status, BootStatus::Failed, "{what}: nothing verified");
    match log.revs[1].as_deref() {
        None => {
            assert_ne!(b.slot, 2, "{what}: an absent slot ran");
            false
        }
        Some(rev) => {
            let (_, plain) = known.iter().find(|(r, _)| *r == rev).unwrap_or_else(|| panic!("{what}: slot 2 holds an unknown revision {rev:?}"));
            // the slot was activated by the commit: it is the one that runs, verified, and it is the image that was signed
            assert_eq!((b.status, b.slot), (BootStatus::Verified, 2), "{what}: {b:?}");
            assert_eq!(b.fw_hash, sha256(plain), "{what}: the running image is not the committed one");
            true
        }
    }
}

/// Commit `signed` to slot 2 with the power cut after `n` flash operations; `true` when the commit completed before the cut.
fn commit_with_cut(f: &SimNor, k0: &LmsKey, signed: &[u8], n: u64) -> bool {
    let done = boot_with(f, |ssd| {
        let f = f.clone();
        let signed = signed.to_vec();
        async move {
            secure(ssd, k0).await;
            ssd.fw_download(&signed).await.unwrap();
            f.cut_power_after(n);
            let st = ssd.fw_commit(2, CA_REPLACE_ACTIVATE_NOW).await;
            if st == NvmeStatus::SUCCESS {
                // the command waits for the flash: it is durable
                assert!(!f.is_dead(), "cut {n}: success on a dead flash");
                true
            } else {
                assert_eq!(st, NvmeStatus::INTERNAL_ERROR, "cut {n}");
                false
            }
        }
    });
    f.restore_power();
    done
}

/// A first signed commit into an empty slot 2, cut at every step.
#[test]
fn a_cut_during_the_first_signed_commit_leaves_no_half_image() {
    let mut k0 = LmsKey::new([61; 32], [61 ^ 0x5A; 16]);
    let plain = image("v1", 6000);
    let signed = k0.sign_image(&plain, 1).unwrap();
    let mut ended = None;
    let (mut present, mut absent) = (0, 0);
    for n in 1..400u64 {
        let f = SimNor::new(FLASH);
        let done = commit_with_cut(&f, &k0, &signed, n);
        let kept = boot_with(&f, |ssd| {
            let k0 = &k0;
            let plain = &plain;
            async move { check_after(ssd, k0, &[("v1", plain)], &format!("cut {n}")).await }
        });
        assert_eq!(f.violations(), 0, "cut {n}: a write needed 0 -> 1");
        if done {
            assert!(kept, "the commit succeeded but the image is gone (cut {n})");
            ended = Some(n);
            break;
        }
        if kept {
            present += 1
        } else {
            absent += 1
        }
    }
    let ended = ended.expect("the commit never completed within 400 steps");
    assert!(ended >= 5, "the sweep covered only {ended} flash operations");
    assert!(absent > 0, "early cuts leave the slot empty");
    // a cut in the last step (the table update) may or may not have kept it; a half image is never offered either way
    eprintln!("signed commit: {ended} steps, slot kept at {present} cuts, empty at {absent}");
}

/// A replacement: slot 2 holds a good signed v1, v2 is committed over it and the power is cut at every step.  The slot ends as v1, as v2 or empty
/// (the old image's sector is erased before the new one is written): never a mixture.
#[test]
fn a_cut_during_a_replacing_signed_commit_never_mixes_two_images() {
    let mut k0 = LmsKey::new([62; 32], [62 ^ 0x5A; 16]);
    let (p1, p2) = (image("v1", 6000), image("v2", 7000));
    let s1 = k0.sign_image(&p1, 1).unwrap();
    let s2 = k0.sign_image(&p2, 2).unwrap();
    let mut completed = false;
    let (mut old, mut new, mut empty) = (0, 0, 0);
    for n in 1..600u64 {
        let f = SimNor::new(FLASH);
        assert!(commit_with_cut(&f, &k0, &s1, 100_000), "the first commit completes"); // no cut
        let done = commit_with_cut(&f, &k0, &s2, n);
        let rev = boot_with(&f, |ssd| {
            let (k0, p1, p2) = (&k0, &p1, &p2);
            async move {
                let kept = check_after(ssd, k0, &[("v1", p1), ("v2", p2)], &format!("cut {n}")).await;
                kept.then(|| ssd.rot_boot_record().fw_hash)
            }
        });
        match rev {
            None => empty += 1,
            Some(h) if h == sha256(&p1) => old += 1,
            Some(h) => {
                assert_eq!(h, sha256(&p2));
                new += 1
            }
        }
        if done {
            assert_eq!(rev, Some(sha256(&p2)), "the commit succeeded: v2 must be there (cut {n})");
            completed = true;
            break;
        }
    }
    assert!(completed, "the commit never completed within 600 steps");
    eprintln!("replacing commit: old kept {old}, new {new}, empty {empty}");
    assert!(new >= 1);
}
