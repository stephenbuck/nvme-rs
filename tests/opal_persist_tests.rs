//! TCG Opal state across a restart: every boot is a new `Ssd` on the same simulated NOR chip (what a new process on the same drive
//! directory, or a board's reboot, sees), so nothing is carried over in memory as `power_cycle` does.
//!
//! Run:  cargo test --release --features sim,tcg --test opal_persist_tests

use std::future::Future;

use nvme_rs::config::*;
use nvme_rs::nor::SimNor;
use nvme_rs::nvme::*;
use nvme_rs::opal::*;
use nvme_rs::{sim, Ssd, Status};

const SID: &[u8] = b"sid-secret";
const DENIED: Status = Status::Other(NvmeStatus::ACCESS_DENIED);

fn chip() -> SimNor {
    SimNor::new(4 * 1024 * 1024 + 4096 * 8)
}

/// Boot a fresh controller on `f` and run `body` on it.
fn boot<R, B: Future<Output = R>>(f: &SimNor, body: impl FnOnce(&'static Ssd) -> B) -> R {
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    sim::run(ssd.drive_with_nor(f.clone(), body(ssd))).expect("mount")
}

async fn get(ssd: &Ssd, lba: u64) -> (Status, u8) {
    let hb = ssd.host_alloc(PAGE_SIZE);
    let s = ssd.read(lba, 1, hb).await;
    (s, ssd.host_copy_out(hb, 1)[0])
}

async fn admin1(ssd: &Ssd) -> TcgSession {
    ssd.opal_start_session(UID_LOCKING_SP, true, Some((UID_AUTH_ADMIN1, SID))).await.unwrap()
}

async fn set_range(ssd: &Ssd, s: &TcgSession, n: usize, start: u64, len: u64) {
    ssd.opal_set(s, uid_range(n), &[(3, V::Int(start)), (4, V::Int(len)), (5, V::Int(1)), (6, V::Int(1))]).await.unwrap();
}

async fn lock(ssd: &Ssd, s: &TcgSession, n: usize, on: bool) -> Result<(), u8> {
    ssd.opal_set(s, uid_range(n), &[(7, V::Int(on as u64)), (8, V::Int(on as u64))]).await
}

fn ace(users: &[usize]) -> V {
    V::List(users.iter().map(|&n| V::Named(Box::new(V::Bytes(vec![0, 0, 0, 0x0C, 5, 0, 0, 0])), Box::new(V::Bytes(uid_auth_user(n).to_be_bytes().to_vec())))).collect())
}

#[test]
fn ownership_users_ranges_and_locks_survive_a_restart() {
    let f = chip();
    boot(&f, |ssd| async move {
        ssd.opal_take_ownership(SID).await.unwrap();
        ssd.opal_activate(SID).await.unwrap();
        let a = admin1(ssd).await;
        set_range(ssd, &a, 1, 100, 50).await;
        lock(ssd, &a, 1, true).await.unwrap();
        ssd.opal_set(&a, uid_cpin_user(1), &[(3, V::Bytes(b"u1".to_vec()))]).await.unwrap();
        ssd.opal_set(&a, uid_auth_user(1), &[(5, V::Int(1))]).await.unwrap();
        ssd.opal_set(&a, uid_ace_rd(1), &[(3, ace(&[1]))]).await.unwrap();
        ssd.opal_set(&a, uid_ace_wr(1), &[(3, ace(&[1]))]).await.unwrap();
        assert!(ssd.opal_end_session(&a).await);
        assert_eq!(get(ssd, 100).await.0, DENIED);
        assert!(!ssd.nor_record_unsaved());
        // no clean shutdown: the state was made durable by the commands themselves
    });
    boot(&f, |ssd| async move {
        // the SID password is the owner's, not the MSID
        assert!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, MSID))).await.is_err(), "still owned");
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        assert!(ssd.opal_discovery().await.unwrap().locking_enabled, "the Locking SP is still active");
        // the range is still defined and locked; User1 (password, enabled, ACE) can unlock it
        assert_eq!(get(ssd, 100).await.0, DENIED);
        assert_eq!(get(ssd, 99).await.0, Status::Success, "outside the range");
        let u = ssd.opal_start_session(UID_LOCKING_SP, true, Some((uid_auth_user(1), b"u1"))).await.unwrap();
        lock(ssd, &u, 1, false).await.unwrap();
        assert!(ssd.opal_end_session(&u).await);
        assert_eq!(get(ssd, 100).await.0, Status::Success, "unlocked (the media is RAM here: its data did not outlive the boot)");
    });
    // unlocked when the power went: LockOnReset (the default) locks it again
    boot(&f, |ssd| async move {
        assert_eq!(get(ssd, 100).await.0, DENIED, "LockOnReset");
    });
}

#[test]
fn a_transaction_is_durable_only_when_it_commits() {
    let f = chip();
    boot(&f, |ssd| async move {
        ssd.opal_take_ownership(SID).await.unwrap();
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.unwrap();
        ssd.opal_start_transaction(&s).await.unwrap();
        ssd.opal_set(&s, UID_CPIN_SID, &[(3, V::Bytes(b"uncommitted".to_vec()))]).await.unwrap();
        // power goes with the transaction open
    });
    boot(&f, |ssd| async move {
        assert!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, b"uncommitted"))).await.is_err());
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.unwrap();
        ssd.opal_start_transaction(&s).await.unwrap();
        ssd.opal_set(&s, UID_CPIN_SID, &[(3, V::Bytes(b"committed".to_vec()))]).await.unwrap();
        ssd.opal_end_transaction(&s, true).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
    });
    boot(&f, |ssd| async move {
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, b"committed"))).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
    });
}

#[test]
fn a_psid_revert_is_durable_too() {
    let f = chip();
    boot(&f, |ssd| async move {
        ssd.opal_take_ownership(SID).await.unwrap();
        ssd.opal_activate(SID).await.unwrap();
        let a = admin1(ssd).await;
        set_range(ssd, &a, 1, 0, 10).await;
        lock(ssd, &a, 1, true).await.unwrap();
        assert!(ssd.opal_end_session(&a).await);
        ssd.opal_psid_revert(PSID).await.unwrap();
    });
    boot(&f, |ssd| async move {
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, MSID))).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        assert!(!ssd.opal_discovery().await.unwrap().locking_enabled);
        assert_eq!(get(ssd, 5).await.0, Status::Success, "nothing locked");
    });
}

#[test]
fn a_fully_configured_tper_fits_the_nor_log_beside_a_full_error_log() {
    let f = chip();
    boot(&f, |ssd| async move {
        // fill every error log key of the NOR log (its biggest tenant): errors are flushed 100 ms after they happen, the newest each time
        let hb = ssd.host_alloc(PAGE_SIZE);
        for i in 0..2 * NOR_ERRLOG_ENTRIES as u64 {
            assert_ne!(ssd.read(LOGICAL_BLOCKS as u64 + i, 1, hb).await, Status::Success);
            if i % 8 == 7 {
                embassy_time::Timer::after_millis(200).await;
            }
        }
        ssd.opal_take_ownership(SID).await.unwrap();
        ssd.opal_activate(SID).await.unwrap();
        let a = admin1(ssd).await;
        // every range of NSID 1 far out on the LBA space, every user with a password, an ACE on every range
        for n in 1..=MAX_RANGES {
            let start = LOGICAL_BLOCKS as u64 - 1000 + 100 * n as u64;
            set_range(ssd, &a, n, start, 50).await;
            lock(ssd, &a, n, true).await.unwrap();
            ssd.opal_set(&a, uid_ace_rd(n), &[(3, ace(&[1, 2, 3, 4, 5, 6, 7, 8]))]).await.unwrap();
            ssd.opal_set(&a, uid_ace_wr(n), &[(3, ace(&[1, 2, 3, 4, 5, 6, 7, 8]))]).await.unwrap();
        }
        for u in 1..=USERS {
            ssd.opal_set(&a, uid_cpin_user(u), &[(3, V::Bytes(format!("user-{u}").into_bytes()))]).await.unwrap();
            ssd.opal_set(&a, uid_auth_user(u), &[(5, V::Int(1))]).await.unwrap();
        }
        assert!(ssd.opal_end_session(&a).await);
        assert!(!ssd.nor_record_unsaved(), "the Opal record did not fit");
    });
    boot(&f, |ssd| async move {
        let u = ssd.opal_start_session(UID_LOCKING_SP, true, Some((uid_auth_user(8), b"user-8"))).await.unwrap();
        lock(ssd, &u, MAX_RANGES, false).await.unwrap();
        assert!(ssd.opal_end_session(&u).await);
        assert_eq!(get(ssd, LOGICAL_BLOCKS as u64 - 1000 + 100 * MAX_RANGES as u64).await.0, Status::Success);
        assert_eq!(get(ssd, LOGICAL_BLOCKS as u64 - 1000 + 100).await.0, DENIED, "range 1 is still locked");
        assert!(!ssd.error_log(true).await.unwrap().is_empty(), "and the error log came back");
    });
}
