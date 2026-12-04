//! Self-encrypting drive (feature `encryption`) and the Opal additions (`opal-*`): ciphertext on the media, keys across a power cycle,
//! ranges sealed under the passwords, cryptographic erases, and the MBR shadow, DataStore, Random, Single User Mode, session timeouts
//! and ComID management.
//!
//! Run:  cargo test --release --features sim --test encryption_tests
//! Also without Opal and with the null cipher: `just test-sed` (keys per namespace; data stored as written).
#![cfg(all(feature = "encryption", feature = "host"))]

use nvme_rs::config::*;
use nvme_rs::nvme::*;
#[cfg(feature = "tcg")]
use nvme_rs::opal::*;
use nvme_rs::{Ssd, Status};

mod common;
use common::{boot_with, run};
#[cfg(feature = "tcg")]
use common::{activate, admin1, SID};

fn pattern(lba: u64) -> Vec<u8> {
    (0..PAGE_SIZE).map(|i| (i as u64 * 31 + lba * 7) as u8).collect()
}

async fn put(ssd: &Ssd, lba: u64) {
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.host_copy_in(hb, &pattern(lba));
    assert_eq!(ssd.write(lba, 1, hb).await, Status::Success);
}

async fn get(ssd: &Ssd, lba: u64) -> (Status, Vec<u8>) {
    let hb = ssd.host_alloc(PAGE_SIZE);
    let s = ssd.read(lba, 1, hb).await;
    (s, ssd.host_copy_out(hb, PAGE_SIZE))
}

/// The block as stored on the media (below the cipher).
async fn raw(ssd: &Ssd, lba: u64) -> Vec<u8> {
    let mut b = vec![0u8; PAGE_SIZE];
    let mut g = ssd.ftl.lock().await;
    let m: &mut nvme_rs::media::AnyMedia = &mut g;
    m.read(lba as u32, &mut b).await.unwrap();
    b
}

#[cfg(feature = "tcg")]
/// Range 1 over `start..start+len` of NSID 1, read and write locking enabled, locked or not, locking again at power on.
async fn range1(ssd: &Ssd, start: u64, len: u64, locked: bool) {
    let s = admin1(ssd).await;
    let l = u64::from(locked);
    ssd.opal_set(&s, uid_range(1), &[(3, V::Int(start)), (4, V::Int(len)), (5, V::Int(1)), (6, V::Int(1)), (7, V::Int(l)), (8, V::Int(l)), (9, V::List(vec![V::Int(0)]))]).await.unwrap();
    assert!(ssd.opal_end_session(&s).await);
}

#[cfg(not(feature = "cipher-null"))]
#[test]
fn the_media_holds_ciphertext_and_the_host_reads_plaintext() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for lba in [0, 5, 6] {
            put(&ssd, lba).await;
        }
        let (st, d) = get(&ssd, 5).await;
        assert_eq!((st, d == pattern(5)), (Status::Success, true));
        let (r5, r6) = (raw(&ssd, 5).await, raw(&ssd, 6).await);
        assert!(r5 != pattern(5), "no plaintext on the flash");
        assert!(!r5.windows(64).any(|w| pattern(5).windows(64).next() == Some(w)));
        assert!(r5 != r6);
        let (_, z) = get(&ssd, 100).await;
        assert!(z.iter().all(|&b| b == 0), "an unwritten block still reads as zeros (it is not decrypted)");
        assert!(ssd.media_encrypted());
        #[cfg(feature = "tcg")]
        assert!(ssd.opal_discovery().await.unwrap().media_encryption, "Level 0 reports media encryption");
        let v = ssd.crypt_view();
        assert!(v.stats.encrypted >= 3 && v.stats.decrypted >= 1);
    });
}

#[test]
fn keys_survive_a_power_cycle_and_garbage_collection_moves_ciphertext() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for round in 0..3u64 {
            for lba in 0..200 {
                put(&ssd, lba + round % 2).await;
            }
        }
        let before = ssd.crypt_view().stats;
        while ssd.ftl.lock().await.background().await {} // GC and wear levelling: no engine work
        assert_eq!(ssd.crypt_view().stats.encrypted, before.encrypted);
        assert_eq!(ssd.crypt_view().stats.decrypted, before.decrypted);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        for lba in [0u64, 1, 150, 200] {
            let (st, d) = get(&ssd, lba).await;
            assert_eq!(st, Status::Success);
            assert!(d == pattern(lba), "block {lba} after a power cycle");
        }
    });
}

#[cfg(feature = "tcg")]
#[test]
fn a_locked_range_is_sealed_until_its_password_opens_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 10).await;
        put(&ssd, 20).await;
        activate(&ssd).await;
        range1(&ssd, 8, 8, false).await; // 8..16: data written before the range existed moves to its key
        let (st, d) = get(&ssd, 10).await;
        assert_eq!((st, d == pattern(10)), (Status::Success, true), "redefining a range keeps its data readable");
        let v = ssd.crypt_view();
        let s1 = v.slots.iter().find(|s| s.slot == 1).expect("range 1 has a key");
        assert!(s1.sealed, "lock on reset: sealed under the passwords");
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let v = ssd.crypt_view();
        let s1 = v.slots.iter().find(|s| s.slot == 1).unwrap();
        assert!(!s1.loaded, "after power on the range's key is not in RAM");
        assert!(v.slots.iter().find(|s| s.slot == 0).unwrap().loaded, "the global range's key is");
        assert_eq!(get(&ssd, 20).await.1, pattern(20));
        assert_eq!(get(&ssd, 10).await.0, Status::Other(NvmeStatus::ACCESS_DENIED));
        // a wrong password opens nothing
        assert!(ssd.opal_start_session(UID_LOCKING_SP, true, Some((UID_AUTH_ADMIN1, b"wrong"))).await.is_err());
        assert!(!ssd.crypt_view().slots.iter().find(|s| s.slot == 1).unwrap().loaded);
        // Admin1 unlocks: the key comes back and so does the data
        let s = admin1(&ssd).await;
        ssd.opal_set(&s, uid_range(1), &[(7, V::Int(0)), (8, V::Int(0))]).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        let (st, d) = get(&ssd, 10).await;
        assert_eq!((st, d == pattern(10)), (Status::Success, true));
    });
}

#[cfg(feature = "tcg")]
#[test]
fn genkey_and_revert_replace_keys() {
    let ssd = Ssd::new();
    run(&ssd, async {
        activate(&ssd).await;
        range1(&ssd, 0, 16, false).await;
        put(&ssd, 3).await;
        #[cfg(not(feature = "cipher-null"))]
        let raw_before = raw(&ssd, 3).await;
        let gen0 = ssd.crypt_view().slots.iter().find(|s| s.slot == 1).unwrap().kgen;
        let s = admin1(&ssd).await;
        ssd.opal_method(&s, uid_key(1), UID_M_GENKEY, Enc::new()).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        assert_eq!(ssd.crypt_view().slots.iter().find(|s| s.slot == 1).unwrap().kgen, gen0 + 1);
        assert!(get(&ssd, 3).await.1.iter().all(|&b| b == 0), "erased");
        put(&ssd, 3).await;
        #[cfg(not(feature = "cipher-null"))]
        assert!(raw(&ssd, 3).await != raw_before, "the same data under the new key is other ciphertext");
        let erases = ssd.crypt_view().erases;
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.unwrap();
        ssd.opal_method(&s, UID_ADMIN_SP, UID_M_REVERT, Enc::new()).await.unwrap();
        assert!(ssd.crypt_view().erases > erases, "Revert replaces every key");
    });
}

#[cfg(feature = "crypto-erase")]
#[test]
fn format_ses2_and_sanitize_crypto_erase() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let id = build_identify_controller(NvmeVersion::V2_4);
        assert_ne!(id[524] & FNA_CRYPTO_ERASE, 0, "FNA: crypto erase");
        assert_ne!(u32::from_le_bytes(id[328..332].try_into().unwrap()) & SANICAP_CES, 0, "SANICAP: Crypto Erase");
        put(&ssd, 7).await;
        let e = ssd.crypt_view().erases;
        assert!(ssd.format_nvm(2).await.is_success());
        assert!(ssd.crypt_view().erases > e);
        assert!(get(&ssd, 7).await.1.iter().all(|&b| b == 0));
        put(&ssd, 7).await;
        let e = ssd.crypt_view().erases;
        assert!(ssd.admin(AdminCmd::sanitize(SANACT_CRYPTO_ERASE, false, false)).await.status.is_success());
        assert!(ssd.crypt_view().erases > e);
    });
}

#[test]
fn the_crypto_shell_command_names_the_backends() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let o = ssd.shell_exec("crypto").await.to_string();
        let engine = ssd.crypt_view().engine;
        for s in ["media cipher", engine, "protocol random", "ChaCha20", "operating system", "sha2", "aes-kw"] {
            assert!(o.contains(s), "missing {s} in:\n{o}");
        }
        put(&ssd, 1).await;
        let k = ssd.shell_exec("crypto keys").await.to_string();
        assert!(k.contains(&format!("slot {}", nvme_rs::crypto::keystore::DRIVE_SLOT)) && k.contains("key map"), "the drive slot: {k}");
        let r = ssd.shell_exec("crypto random 16").await.to_string();
        assert_eq!(r.lines().next().unwrap().len(), 32);
    });
}

// ---- Opal additions -------------------------------------------------------------------------------------------

#[cfg(feature = "opal-random")]
#[test]
fn random_gives_fresh_bytes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let s = ssd.opal_start_session(UID_ADMIN_SP, false, None).await.unwrap();
        let a = ssd.opal_method(&s, UID_THISSP, UID_M_RANDOM, Enc::new().int(32)).await.unwrap();
        let b = ssd.opal_method(&s, UID_THISSP, UID_M_RANDOM, Enc::new().int(32)).await.unwrap();
        let bytes = |v: &[V]| v.iter().find_map(|x| if let V::Bytes(b) = x { Some(b.clone()) } else { None }).unwrap();
        assert_eq!(bytes(&a).len(), 32);
        assert_ne!(bytes(&a), bytes(&b));
        assert_eq!(ssd.opal_method(&s, UID_THISSP, UID_M_RANDOM, Enc::new().int(33)).await, Err(MS_INVALID_PARAMETER));
    });
}

#[cfg(feature = "opal-mbr")]
#[test]
fn the_mbr_shadow_answers_reads_until_done() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 0).await;
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        let image = vec![0xA5u8; 100];
        ssd.opal_method(&s, UID_MBR, UID_M_SET, Enc::new().v(&V::named(0, V::Int(4096))).v(&V::named(1, V::Bytes(image.clone())))).await.unwrap();
        ssd.opal_set(&s, UID_MBRCONTROL, &[(1, V::Int(1))]).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        let (st, d) = get(&ssd, 1).await;
        assert_eq!(st, Status::Success);
        assert_eq!(&d[..100], &image[..], "block 1 is the MBR table's second 4 KiB");
        assert!(d[100..].iter().all(|&b| b == 0));
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(2, 1, hb).await, Status::Other(NvmeStatus::ACCESS_DENIED), "the shadow is read-only");
        let s = admin1(&ssd).await;
        ssd.opal_set(&s, UID_MBRCONTROL, &[(2, V::Int(1))]).await.unwrap(); // Done: the pre-boot software finished
        assert!(ssd.opal_end_session(&s).await);
        assert_eq!(get(&ssd, 0).await.1, pattern(0), "the media again");
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.opal_mbr_state(), (true, false, true), "Done clears at power on");
        let l0 = ssd.opal_discovery().await.unwrap();
        assert!(l0.locking_enabled);
    });
}

#[cfg(feature = "opal-datastore")]
#[test]
fn the_datastore_keeps_what_admin1_writes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        ssd.opal_method(&s, UID_DATASTORE, UID_M_SET, Enc::new().v(&V::named(0, V::Int(10))).v(&V::named(1, V::Bytes(b"hello".to_vec())))).await.unwrap();
        let r = ssd.opal_method(&s, UID_DATASTORE, UID_M_GET, Enc::new().start_list().v(&V::named(1, V::Int(8))).v(&V::named(2, V::Int(16))).end_list()).await.unwrap();
        let b = r.iter().find_map(|x| if let V::Bytes(b) = x { Some(b.clone()) } else { None }).unwrap();
        assert_eq!(b, b"\0\0hello\0\0");
        let too_far = Enc::new().v(&V::named(0, V::Int(DATASTORE_SIZE as u64 - 2))).v(&V::named(1, V::Bytes(b"abc".to_vec())));
        assert_eq!(ssd.opal_method(&s, UID_DATASTORE, UID_M_SET, too_far).await, Err(MS_INVALID_PARAMETER));
        assert!(ssd.opal_end_session(&s).await);
        let anon = ssd.opal_start_session(UID_LOCKING_SP, false, None).await.unwrap();
        assert_eq!(ssd.opal_method(&anon, UID_DATASTORE, UID_M_GET, Enc::new().start_list().end_list()).await, Err(MS_NOT_AUTHORIZED));
    });
}

#[cfg(feature = "opal-sum")]
#[test]
fn single_user_mode_gives_a_range_to_its_user() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.opal_take_ownership(SID).await.unwrap();
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.unwrap();
        let sel = Enc::new().v(&V::named(0x06_0000, V::List(vec![V::Bytes(uid_range(1).to_be_bytes().to_vec())])));
        ssd.opal_method(&s, UID_LOCKING_SP, UID_M_ACTIVATE, sel).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        assert_eq!(ssd.opal_sum_rows(), 1 << 1);
        // Admin1 may not configure range 1 nor set its user's password
        let a = admin1(&ssd).await;
        assert_eq!(ssd.opal_set(&a, uid_range(1), &[(5, V::Int(1))]).await, Err(MS_NOT_AUTHORIZED));
        assert_eq!(ssd.opal_set(&a, uid_cpin_user(2), &[(3, V::Bytes(b"x".to_vec()))]).await, Err(MS_NOT_AUTHORIZED));
        assert!(ssd.opal_end_session(&a).await);
        // User2 (range 1's user) starts with an empty password and owns the range
        let u = ssd.opal_start_session(UID_LOCKING_SP, true, Some((uid_auth_user(2), b""))).await.unwrap();
        ssd.opal_set(&u, uid_cpin_user(2), &[(3, V::Bytes(b"user2-pw".to_vec()))]).await.unwrap();
        ssd.opal_set(&u, uid_range(1), &[(3, V::Int(0)), (4, V::Int(8)), (5, V::Int(1)), (6, V::Int(1)), (7, V::Int(1)), (8, V::Int(1))]).await.unwrap();
        assert!(ssd.opal_end_session(&u).await);
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.read(2, 1, hb).await, Status::Other(NvmeStatus::ACCESS_DENIED));
        let a = admin1(&ssd).await;
        assert_eq!(ssd.opal_set(&a, uid_range(1), &[(7, V::Int(0))]).await, Err(MS_NOT_AUTHORIZED), "Admin1 cannot unlock it");
        assert!(ssd.opal_end_session(&a).await);
    });
}

#[cfg(feature = "opal-sessions")]
#[test]
fn idle_sessions_time_out_and_comid_management_resets_the_stack() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let p = ssd.opal_properties().await.unwrap();
        assert!(p.iter().any(|(n, v)| n == "DefSessionTimeout" && *v > 0), "{p:?}");
        // a session left idle past the default timeout is gone
        let s = ssd.opal_start_session(UID_ADMIN_SP, false, None).await.unwrap();
        embassy_time::Timer::after_secs(31).await;
        assert!(ssd.opal_get(&s, UID_CPIN_MSID, 3, 3).await.is_err(), "the idle session ended");
        let s2 = ssd.opal_start_session(UID_ADMIN_SP, false, None).await.expect("a new session may start");
        // VERIFY_COMID_VALID: associated (a session is open); STACK_RESET ends it
        let req = |code: u32| {
            let mut v = COMID_BASE.to_be_bytes().to_vec();
            v.extend_from_slice(&[0, 0]);
            v.extend_from_slice(&code.to_be_bytes());
            v
        };
        assert!(ssd.security_send(SECP_BLOCK_SID, COMID_BASE, &req(COMID_VERIFY)).await.is_success());
        let r = ssd.security_receive(SECP_BLOCK_SID, COMID_BASE, 64).await.unwrap();
        assert_eq!(u32::from_be_bytes(r[12..16].try_into().unwrap()), 3, "associated");
        assert!(ssd.security_send(SECP_BLOCK_SID, COMID_BASE, &req(COMID_STACK_RESET)).await.is_success());
        let r = ssd.security_receive(SECP_BLOCK_SID, COMID_BASE, 64).await.unwrap();
        assert_eq!(u32::from_be_bytes(r[12..16].try_into().unwrap()), 0, "success");
        assert!(ssd.opal_get(&s2, UID_CPIN_MSID, 3, 3).await.is_err(), "the stack reset ended the session");
    });
}

/// A restart (a new process: only the NOR flash and the NAND survive) brings the keys back from the NOR log.  The model's NAND is not
/// carried over by `Ssd::new`, so the test carries one block's ciphertext across by hand.
#[test]
fn keys_come_back_from_the_nor_log_after_a_restart() {
    use nvme_rs::nor::SimNor;
    let f = SimNor::new(4 * 1024 * 1024 + 4096 * 8);
    let cipher = boot_with(&f, |ssd| async move {
        put(ssd, 9).await;
        ssd.nor_flush().await.unwrap();
        raw(ssd, 9).await
    });
    boot_with(&f, |ssd| async move {
        {
            let mut g = ssd.ftl.lock().await;
            let m: &mut nvme_rs::media::AnyMedia = &mut g;
            m.write(9, &cipher).await.unwrap();
        }
        let (st, d) = get(ssd, 9).await;
        assert_eq!((st, d == pattern(9)), (Status::Success, true), "the restored key decrypts what the old one wrote");
    });
}

/// With programmed fuses the NOR record holds the device secret wrapped under a UDS-derived key: a restart on the same chip (same
/// fuses) gets the keys back, and the record alone (a chip with other fuses) does not.
#[cfg(all(feature = "otp", not(feature = "cipher-null")))]
#[test]
fn the_key_record_is_bound_to_the_fuses() {
    use nvme_rs::nor::SimNor;
    use nvme_rs::otp::*;
    async fn fuses(ssd: &Ssd, uds: u32) {
        ssd.otp_advance_lifecycle(Lifecycle::Manufacturing).await.unwrap();
        for i in 0..8 {
            ssd.otp_program(W_UDS + i, uds + i as u32).await.unwrap();
        }
    }
    fn boot_with<R, B: std::future::Future<Output = R>>(f: &SimNor, uds: u32, body: impl FnOnce(&'static Ssd) -> B) -> R {
        let ssd = common::leaked();
        nvme_rs::sim::run(fuses(ssd, uds)); // the fuses are there before the NOR log is read
        common::boot_on(ssd, f, body(ssd))
    }
    let f = SimNor::new(4 * 1024 * 1024 + 4096 * 8);
    let cipher = boot_with(&f, 0xA0, |ssd| async move {
        put(ssd, 9).await;
        ssd.nor_flush().await.unwrap();
        raw(ssd, 9).await
    });
    // the same chip first (a chip that cannot read the record starts with new keys and writes them over it)
    for (uds, readable) in [(0xA0, true), (0xB0, false)] {
        let cipher = cipher.clone();
        let ok = boot_with(&f, uds, |ssd| async move {
            {
                let mut m = ssd.ftl.lock().await;
                let m: &mut nvme_rs::media::AnyMedia = &mut m;
                m.write(9, &cipher).await.unwrap();
            }
            get(ssd, 9).await.1 == pattern(9)
        });
        assert_eq!(ok, readable, "UDS {uds:#x}");
    }
}

/// The null backend: keys are made, kept and counted, the data is stored as written, and the drive says it does not encrypt.
#[cfg(feature = "cipher-null")]
#[test]
fn the_null_cipher_stores_data_as_written() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 5).await;
        assert!(raw(&ssd, 5).await == pattern(5), "stored as written");
        assert!(get(&ssd, 5).await.1 == pattern(5));
        assert!(!ssd.media_encrypted());
        #[cfg(feature = "tcg")]
        assert!(!ssd.opal_discovery().await.unwrap().media_encryption);
        let v = ssd.crypt_view();
        assert_eq!(v.engine, "null (no encryption)");
        assert!(!v.slots.is_empty() && v.stats.encrypted >= 1);
    });
}

/// Without Opal every namespace has its own key: a new namespace gets one, a deleted one's key is replaced (its blocks cannot be read
/// back by whatever namespace gets them next).
#[cfg(all(not(feature = "tcg"), feature = "nsmgmt"))]
#[test]
fn without_opal_each_namespace_has_a_key_and_delete_erases_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let slots = |ssd: &Ssd| ssd.crypt_view().slots.iter().map(|s| (s.slot, s.kgen)).collect::<Vec<_>>();
        assert!(slots(&ssd).iter().any(|s| s.0 == 1), "NSID 1: {:?}", slots(&ssd));
        put(&ssd, 3).await;
        ssd.ns_delete(1).await.unwrap();
        let e = ssd.crypt_view().erases;
        assert!(e >= 1, "the deleted namespace's key is replaced");
        let n = ssd.ns_create(64).await.unwrap();
        ssd.ns_attach(n).await.unwrap();
        assert!(slots(&ssd).iter().any(|s| s.0 == n as usize), "NSID {n}: {:?}", slots(&ssd));
    });
}
