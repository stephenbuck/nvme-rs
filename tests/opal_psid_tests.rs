//! TCG Opal PSID: the physical-presence authority that can only Revert the drive.
//!
//! Run:  cargo test --release --features sim,shell --test opal_psid_tests

use nvme_rs::config::*;
use nvme_rs::opal::*;
use nvme_rs::{Ssd, Status};

mod common;
use common::run;

const SID: &[u8] = b"lost-sid";

async fn put(ssd: &Ssd, lba: u64, byte: u8) {
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(hb, PAGE_SIZE, byte);
    assert_eq!(ssd.write(lba, 1, hb).await, Status::Success);
}

async fn first_byte(ssd: &Ssd, lba: u64) -> u8 {
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(hb, PAGE_SIZE, 0xEE);
    assert_eq!(ssd.read(lba, 1, hb).await, Status::Success);
    ssd.host_copy_out(hb, 1)[0]
}

#[test]
fn psid_reverts_without_the_sid_password() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 10, 0x77).await;
        ssd.opal_take_ownership(SID).await.unwrap();
        ssd.opal_activate(SID).await.unwrap();
        assert!(ssd.opal_discovery().await.unwrap().locking_enabled);
        ssd.opal_psid_revert(PSID).await.unwrap();
        assert!(!ssd.opal_discovery().await.unwrap().locking_enabled);
        assert_eq!(first_byte(&ssd, 10).await, 0, "data erased");
        // the SID password is back to MSID
        let m = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, MSID))).await.unwrap();
        assert!(ssd.opal_end_session(&m).await);
        assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.err(), Some(MS_NOT_AUTHORIZED));
    });
}

#[test]
fn psid_can_do_nothing_but_revert() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_PSID, PSID))).await.unwrap();
        // not the SID password, not Activate, and its own PIN is unreadable and unchangeable
        assert_eq!(ssd.opal_set(&s, UID_CPIN_SID, &[(3, V::Bytes(b"x".to_vec()))]).await.err(), Some(MS_NOT_AUTHORIZED));
        assert_eq!(ssd.opal_set(&s, UID_CPIN_PSID, &[(3, V::Bytes(b"x".to_vec()))]).await.err(), Some(MS_NOT_AUTHORIZED));
        assert_eq!(ssd.opal_method(&s, UID_LOCKING_SP, UID_M_ACTIVATE, Enc::new()).await.err(), Some(MS_NOT_AUTHORIZED));
        let r = ssd.opal_get(&s, UID_CPIN_PSID, 3, 3).await;
        assert!(r.map_or(true, |v| v.iter().all(|(c, x)| !(*c == 3 && *x == V::Bytes(PSID.to_vec())))), "the PSID PIN must not be readable");
        assert!(ssd.opal_end_session(&s).await);
    });
}

#[test]
fn wrong_psid_counts_toward_the_try_limit_and_power_cycle_keeps_psid() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for _ in 0..TRY_LIMIT {
            assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_PSID, b"wrong"))).await.err(), Some(MS_NOT_AUTHORIZED));
        }
        assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_PSID, PSID))).await.err(), Some(MS_AUTHORITY_LOCKED_OUT));
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        ssd.opal_psid_revert(PSID).await.unwrap();
    });
}

#[cfg(feature = "shell")]
#[test]
fn shell_command_reverts() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.opal_take_ownership(SID).await.unwrap();
        assert!(ssd.shell_exec("crypto opal psid-revert nope confirm").await.contains("failed"));
        assert!(ssd.shell_exec("crypto opal psid-revert").await.contains("usage"));
        let r = ssd.shell_exec(&format!("crypto opal psid-revert {} confirm", std::str::from_utf8(PSID).unwrap())).await;
        assert!(r.contains("reverted"), "{r}");
    });
}

#[test]
fn block_sid_refuses_sid_until_power_cycle_but_not_psid() {
    let ssd = Ssd::new();
    let ssd = {
        run(&ssd, async {
            ssd.opal_take_ownership(SID).await.unwrap();
            let l = ssd.opal_discovery().await.unwrap();
            assert!(l.sid_owned && !l.sid_blocked);
            assert_eq!(ssd.opal_block_sid().await, nvme_rs::nvme::NvmeStatus::SUCCESS);
            assert!(ssd.opal_discovery().await.unwrap().sid_blocked);
            // SID authentication is refused, even with the right password, and no try is counted against it
            for _ in 0..TRY_LIMIT + 2 {
                assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.err(), Some(MS_NOT_AUTHORIZED));
            }
            // an anonymous session and PSID still work
            let a = ssd.opal_start_session(UID_ADMIN_SP, false, None).await.unwrap();
            assert!(ssd.opal_end_session(&a).await);
        });
        ssd.power_cycle()
    };
    run(&ssd, async {
        assert!(!ssd.opal_discovery().await.unwrap().sid_blocked, "the block ends with the power cycle");
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        ssd.opal_block_sid().await;
        ssd.opal_psid_revert(PSID).await.unwrap();
        assert!(ssd.opal_discovery().await.unwrap().sid_blocked, "Revert does not lift the block");
    });
}

#[test]
fn password_compare_does_not_accept_prefixes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.opal_take_ownership(SID).await.unwrap();
        for bad in [&SID[..SID.len() - 1], &[SID, b"x"].concat()[..], b""] {
            assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, bad))).await.err(), Some(MS_NOT_AUTHORIZED));
        }
    });
}

#[cfg(feature = "shell")]
#[test]
fn shell_shows_and_sets_the_sid_block() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("crypto opal").await.contains("SID authentication allowed"));
        assert!(ssd.shell_exec("crypto opal block-sid").await.contains("usage"));
        assert!(ssd.shell_exec("crypto opal block-sid confirm").await.contains("blocked until the next power cycle"));
        assert!(ssd.shell_exec("crypto opal").await.contains("BLOCKED"));
    });
}
