//! One-time-programmable memory (fuses).
//!
//! Run:  cargo test --release --features sim --test otp_tests


use ssd_dma_fw_embassy::nvme::NvmeStatus;
use ssd_dma_fw_embassy::otp::*;
use ssd_dma_fw_embassy::time::now_ns;
use ssd_dma_fw_embassy::vendor::*;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

async fn burn(ssd: &Ssd, base: usize, words: &[u32]) {
    for (i, w) in words.iter().enumerate() {
        ssd.otp_program(base + i, *w).await.unwrap();
    }
}

/// Manufacturing -> Provisioned with an identity.
async fn provision(ssd: &Ssd) {
    ssd.otp_advance_lifecycle(Lifecycle::Manufacturing).await.unwrap();
    burn(ssd, W_UID, &[1, 2, 3, 4]).await;
    burn(ssd, W_UDS, &[0x11; 8]).await;
    ssd.otp_advance_lifecycle(Lifecycle::Provisioned).await.unwrap();
}

#[test]
fn blank_array() {
    let ssd = Ssd::new();
    assert_eq!(ssd.otp_lifecycle(), Lifecycle::Blank);
    assert_eq!(ssd.otp_min_svn(), 0);
    assert!(ssd.debug_allowed());
    for w in 0..OTP_WORDS {
        if (W_UDS..W_UDS + 8).contains(&w) {
            assert_eq!(ssd.otp_read(w), Err(OtpError::Secret));
        } else {
            assert_eq!(ssd.otp_read(w), Ok(0));
        }
    }
    assert_eq!(ssd.otp_read(OTP_WORDS), Err(OtpError::OutOfRange));
}

#[test]
fn fuses_only_blow() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let t0 = now_ns();
        assert_eq!(ssd.otp_program(W_OEM, 0b1010).await, Ok(0b1010));
        assert!(now_ns() - t0 >= OTP_BLOW_NS, "blowing takes time");
        assert_eq!(ssd.otp_program(W_OEM, 0b0101).await, Ok(0b1111), "bits add up, nothing clears");
        assert_eq!(ssd.otp_program(W_OEM, 0b0001).await, Ok(0b1111));
        assert_eq!(ssd.otp_program_exact(W_OEM, 0b0111).await, Err(OtpError::WouldClearBit));
        assert_eq!(ssd.otp_program_exact(W_OEM, 0xFF).await, Ok(0xFF));
        assert_eq!(ssd.otp_read(W_OEM), Ok(0xFF));
        assert_eq!(ssd.otp_program(OTP_WORDS, 1).await, Err(OtpError::OutOfRange));
        let s = ssd.otp_stats();
        assert_eq!(s.bits_blown, 8);
        assert_eq!(s.programs, 4);
        assert_eq!(s.rejected, 1);
    });
}

#[test]
fn lifecycle_order_and_prerequisites() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // the lifecycle word is not programmable directly, and states cannot be skipped
        assert_eq!(ssd.otp_program(W_LIFECYCLE, LC_RMA).await, Err(OtpError::Denied));
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Provisioned).await, Err(OtpError::BadTransition));
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Secured).await, Err(OtpError::BadTransition));
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Blank).await, Err(OtpError::BadTransition));
        ssd.otp_advance_lifecycle(Lifecycle::Manufacturing).await.unwrap();
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Manufacturing).await, Err(OtpError::BadTransition));
        // Provisioned needs the identity: UID and UDS
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Provisioned).await, Err(OtpError::BadTransition));
        burn(&ssd, W_UID, &[9, 0, 0, 0]).await;
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Provisioned).await, Err(OtpError::BadTransition));
        burn(&ssd, W_UDS, &[0, 0, 0, 0, 0, 0, 0, 1]).await;
        ssd.otp_advance_lifecycle(Lifecycle::Provisioned).await.unwrap();
        // Secured needs a trusted key
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Secured).await, Err(OtpError::BadTransition));
        burn(&ssd, W_ROTPK0, &[0, 0, 0, 0, 0, 0, 0, 0x80]).await;
        ssd.otp_advance_lifecycle(Lifecycle::Secured).await.unwrap();
        assert_eq!(ssd.otp_lifecycle(), Lifecycle::Secured);
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Provisioned).await, Err(OtpError::BadTransition), "no way back");
    });
}

#[test]
fn a_revoked_key_cannot_be_the_secured_key() {
    let ssd = Ssd::new();
    run(&ssd, async {
        provision(&ssd).await;
        burn(&ssd, W_ROTPK0, &[1; 8]).await;
        ssd.otp_program(W_CONFIG, CFG_REVOKE0).await.unwrap();
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Secured).await, Err(OtpError::BadTransition));
    });
}

#[test]
fn region_locks() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.otp_program(W_OEM + 3, 5).await.unwrap();
        assert_eq!(ssd.otp_program(W_LOCKS, 0x100).await, Err(OtpError::Denied), "no such lock");
        ssd.otp_program(W_LOCKS, LOCK_OEM).await.unwrap();
        assert_eq!(ssd.otp_program(W_OEM + 3, 2).await, Err(OtpError::Locked));
        assert_eq!(ssd.otp_program(W_OEM, 1).await, Err(OtpError::Locked));
        assert_eq!(ssd.otp_read(W_OEM + 3), Ok(5));
        // other regions are unaffected; the reserved word is not programmable
        ssd.otp_program(W_UID, 1).await.unwrap();
        assert_eq!(ssd.otp_program(3, 1).await, Err(OtpError::Denied));
        ssd.otp_program(W_LOCKS, LOCK_UID).await.unwrap();
        assert_eq!(ssd.otp_program(W_UID + 1, 1).await, Err(OtpError::Locked));
        // config bits: only the defined ones
        assert_eq!(ssd.otp_program(W_CONFIG, 1 << 20).await, Err(OtpError::Denied));
        ssd.otp_program(W_CONFIG, CFG_ROLLBACK).await.unwrap();
        ssd.otp_program(W_LOCKS, LOCK_CONFIG).await.unwrap();
        assert_eq!(ssd.otp_program(W_CONFIG, CFG_SECURE_BOOT).await, Err(OtpError::Locked));
    });
}

#[test]
fn securing_freezes_identity_and_keys() {
    let ssd = Ssd::new();
    run(&ssd, async {
        provision(&ssd).await;
        burn(&ssd, W_ROTPK0, &[7; 8]).await;
        ssd.otp_program(W_CONFIG, CFG_SECURE_BOOT).await.unwrap();
        ssd.otp_advance_lifecycle(Lifecycle::Secured).await.unwrap();
        for w in [W_UID, W_UDS, W_ROTPK0] {
            assert_eq!(ssd.otp_program(w, 0x8000_0000).await, Err(OtpError::Locked), "word {w}");
        }
        assert_eq!(ssd.otp_program(W_ROTPK1, 1).await, Err(OtpError::Locked), "the second key slot is frozen empty too");
        // what still works: SVN, revocation, OEM, locks
        assert_eq!(ssd.otp_program(W_SVN, 1).await, Ok(1));
        ssd.otp_program(W_OEM, 1).await.unwrap();
        assert_eq!(ssd.otp_program(W_CONFIG, CFG_DEBUG_LOCK).await, Err(OtpError::Locked), "no new policy once secured");
        ssd.otp_program(W_CONFIG, CFG_REVOKE1).await.unwrap();
        // and RMA freezes the lot
        ssd.otp_advance_lifecycle(Lifecycle::Rma).await.unwrap();
        for w in [W_OEM, W_SVN, W_CONFIG, W_LOCKS] {
            assert_eq!(ssd.otp_program(w, 2).await, Err(OtpError::Locked));
        }
        assert_eq!(ssd.otp_advance_lifecycle(Lifecycle::Rma).await, Err(OtpError::BadTransition));
    });
}

#[test]
fn security_version_counter_is_unary() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.otp_program(W_SVN, 0b0111).await, Ok(0b0111));
        assert_eq!(ssd.otp_min_svn(), 3);
        assert_eq!(ssd.otp_program(W_SVN, 0b1_0000).await, Err(OtpError::Denied), "a gap would make the counter ambiguous");
        assert_eq!(ssd.otp_program(W_SVN, 0b1111).await, Ok(0b1111));
        assert_eq!(ssd.otp_program(W_SVN + 1, 1).await, Err(OtpError::Denied), "the second word only after the first is full");
        assert_eq!(ssd.otp_program(W_SVN, u32::MAX).await, Ok(u32::MAX));
        assert_eq!(ssd.otp_program(W_SVN + 1, 0b11).await, Ok(0b11));
        assert_eq!(ssd.otp_min_svn(), 34);
    });
}

#[test]
fn both_keys_cannot_be_revoked() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.otp_program(W_CONFIG, CFG_REVOKE0).await.unwrap();
        assert_eq!(ssd.otp_program(W_CONFIG, CFG_REVOKE1).await, Err(OtpError::Denied));
    });
}

#[test]
fn fuses_survive_resets_and_power_cycles() {
    let ssd = Ssd::new();
    run(&ssd, async {
        provision(&ssd).await;
        ssd.otp_program(W_OEM, 0xABCD).await.unwrap();
        ssd.otp_program(W_SVN, 0b11).await.unwrap();
        ssd.otp_program(W_CONFIG, CFG_ROLLBACK).await.unwrap();
        ssd.ctrl_disable().await.unwrap();
        assert_eq!(ssd.otp_read(W_OEM), Ok(0xABCD), "a controller reset does not touch fuses");
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.otp_lifecycle(), Lifecycle::Provisioned);
    assert_eq!(ssd.otp_read(W_OEM), Ok(0xABCD));
    assert_eq!(ssd.otp_read(W_UID + 3), Ok(4));
    assert_eq!(ssd.otp_min_svn(), 2);
    assert_eq!(ssd.otp_read(W_CONFIG), Ok(CFG_ROLLBACK));
    assert!(ssd.otp_stats().bits_blown > 0);
}

#[test]
fn vendor_manufacturing_interface() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let le = |v: &[u32]| v.iter().flat_map(|x| x.to_le_bytes()).collect::<Vec<u8>>();
        let t0 = now_ns();
        // C9h: program two OEM words, DW0 = value of the last
        let (_, dw0) = ssd.vendor_admin_cmd(VND_ADMIN_OTP_PROGRAM, 0, [W_OEM as u32, 0, 0, 0], &le(&[0xF0, 0x0F]), 0).await.unwrap();
        assert_eq!(dw0, 0x0F);
        assert!(now_ns() - t0 >= 2 * OTP_BLOW_NS);
        // CAh: read them back
        let (d, _) = ssd.vendor_admin_cmd(VND_ADMIN_OTP_READ, 0, [W_OEM as u32, 2, 0, 0], &[], 8).await.unwrap();
        assert_eq!(d, le(&[0xF0, 0x0F]));
        // the UDS is never readable, ranges are checked
        let e = ssd.vendor_admin_cmd(VND_ADMIN_OTP_READ, 0, [W_UDS as u32, 1, 0, 0], &[], 4).await.unwrap_err();
        assert_eq!(e, NvmeStatus::ACCESS_DENIED);
        let e = ssd.vendor_admin_cmd(VND_ADMIN_OTP_READ, 0, [W_UDS as u32 - 1, 2, 0, 0], &[], 8).await.unwrap_err();
        assert_eq!(e, NvmeStatus::ACCESS_DENIED, "a range that touches it");
        let e = ssd.vendor_admin_cmd(VND_ADMIN_OTP_READ, 0, [OTP_WORDS as u32 - 1, 2, 0, 0], &[], 8).await.unwrap_err();
        assert_eq!(e, NvmeStatus::INVALID_FIELD);
        let e = ssd.vendor_admin_cmd(VND_ADMIN_OTP_READ, 0, [0, 0, 0, 0], &[], 4).await.unwrap_err();
        assert_eq!(e, NvmeStatus::INVALID_FIELD);
        // programming errors map to statuses; a partial program keeps what was blown before the error
        let e = ssd.vendor_admin_cmd(VND_ADMIN_OTP_PROGRAM, 0, [3, 0, 0, 0], &le(&[1]), 0).await.unwrap_err();
        assert_eq!(e, NvmeStatus::ACCESS_DENIED, "reserved word");
        let e = ssd.vendor_admin_cmd(VND_ADMIN_OTP_PROGRAM, 0, [OTP_WORDS as u32, 0, 0, 0], &le(&[1]), 0).await.unwrap_err();
        assert_eq!(e, NvmeStatus::INVALID_FIELD);
        // CCh: lifecycle
        assert_eq!(ssd.vendor_admin_cmd(VND_ADMIN_OTP_LIFECYCLE, 0, [2, 0, 0, 0], &[], 0).await.unwrap_err(), NvmeStatus::COMMAND_SEQUENCE_ERROR);
        assert_eq!(ssd.vendor_admin_cmd(VND_ADMIN_OTP_LIFECYCLE, 0, [9, 0, 0, 0], &[], 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        let (_, dw0) = ssd.vendor_admin_cmd(VND_ADMIN_OTP_LIFECYCLE, 0, [1, 0, 0, 0], &[], 0).await.unwrap();
        assert_eq!(dw0, 1);
        assert_eq!(ssd.otp_lifecycle(), Lifecycle::Manufacturing);
        // the commands are advertised
        let log = ssd.get_log_page(0x05, 4096, true).await.unwrap();
        for op in [VND_ADMIN_OTP_PROGRAM, VND_ADMIN_OTP_READ, VND_ADMIN_OTP_LIFECYCLE] {
            assert_ne!(u32::from_le_bytes(log[op as usize * 4..op as usize * 4 + 4].try_into().unwrap()) & 1, 0, "{op:#x}");
        }
    });
}

#[cfg(feature = "shell")]
#[test]
fn debug_lock_closes_the_shell() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("status").await.len() > 4);
        ssd.otp_program(W_CONFIG, CFG_DEBUG_LOCK).await.unwrap();
        assert!(!ssd.debug_allowed());
        assert!(ssd.shell_exec("status").await.contains("locked"));
        assert!(ssd.shell_exec("nor").await.contains("locked"));
        assert!(!ssd.shell_exec("help").await.contains("locked"));
    });
}
