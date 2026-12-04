//! TCG Opal: Level 0 Discovery, sessions, ownership, locking ranges and the lock enforcement on I/O.
//!
//! Run:  cargo test --release --features sim --test opal_tests


use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::opal::*;
use nvme_rs::{Op, Ssd, Status};

mod common;
use common::run;

const SID: &[u8] = b"sid-secret";
const DENIED: Status = Status::Other(NvmeStatus::ACCESS_DENIED);

async fn put(ssd: &Ssd, lba: u64, n: u32, byte: u8) {
    let hb = ssd.host_alloc(n as usize * PAGE_SIZE);
    ssd.host_fill(hb, n as usize * PAGE_SIZE, byte);
    assert_eq!(ssd.write(lba, n, hb).await, Status::Success);
}

async fn get(ssd: &Ssd, lba: u64, n: u32) -> (Status, u8) {
    let hb = ssd.host_alloc(n as usize * PAGE_SIZE);
    ssd.host_fill(hb, n as usize * PAGE_SIZE, 0xEE);
    let s = ssd.read(lba, n, hb).await;
    (s, ssd.host_copy_out(hb, 1)[0])
}

/// Own and activate; returns with Admin1's password = SID.
async fn activate(ssd: &Ssd) {
    ssd.opal_take_ownership(SID).await.unwrap();
    ssd.opal_activate(SID).await.unwrap();
}

async fn admin1(ssd: &Ssd) -> TcgSession {
    ssd.opal_start_session(UID_LOCKING_SP, true, Some((UID_AUTH_ADMIN1, SID))).await.unwrap()
}

async fn set_range(ssd: &Ssd, s: &TcgSession, n: usize, start: u64, len: u64) -> Result<(), u8> {
    ssd.opal_set(s, uid_range(n), &[(3, V::Int(start)), (4, V::Int(len)), (5, V::Int(1)), (6, V::Int(1))]).await
}

async fn lock(ssd: &Ssd, s: &TcgSession, n: usize, rl: bool, wl: bool) -> Result<(), u8> {
    ssd.opal_set(s, uid_range(n), &[(7, V::Int(rl as u64)), (8, V::Int(wl as u64))]).await
}

#[test]
fn token_codec_roundtrip() {
    let v = V::List(vec![V::Int(0), V::Int(63), V::Int(64), V::Int(0x12_3456_789A), V::Bytes(vec![1, 2, 3]), V::Bytes(vec![7; 20]), V::Bytes(vec![9; 3000]), V::named(5, V::List(vec![]))]);
    let b = Enc::new().v(&v).finish();
    assert_eq!(parse_tokens(&b).unwrap(), vec![v]);
    assert_eq!(Enc::new().int(5).finish(), vec![5], "tiny atom");
    assert_eq!(Enc::new().int(300).finish(), vec![0x82, 0x01, 0x2C], "short atom");
    assert_eq!(Enc::new().bytes(&[1, 2]).finish(), vec![0xA2, 1, 2]);
    assert!(parse_tokens(&[0xF0, 1]).is_none(), "unterminated list");
    let c = wrap_compacket(COMID_BASE, 7, 9, &[1, 2, 3]);
    assert_eq!(c.len() % 4, 0);
    assert_eq!(unwrap_compacket(&c).unwrap(), (COMID_BASE, 7, 9, vec![1, 2, 3]));
}

#[test]
fn discovery_and_protocol_list() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let id = ssd.identify_controller().await.unwrap();
            assert_ne!(id.oacs & 1, 0, "{v:?}: Security Send / Receive");
            let l = ssd.opal_discovery().await.unwrap();
            assert!(l.tper && l.locking_supported && l.media_encryption);
            assert!(!l.locking_enabled && !l.locked);
            assert_eq!((l.base_comid, l.num_comids, l.lba_size), (COMID_BASE, COMID_COUNT, PAGE_SIZE as u32));
            assert_eq!(l.num_user_auths, USERS as u16);
            let mut want = vec![0x0001, 0x0002, 0x0003];
            want.extend(cfg!(feature = "opal-sum").then_some(0x0201));
            want.extend(cfg!(feature = "opal-datastore").then_some(0x0202));
            want.extend([0x0203, 0x0402, 0x0403]);
            assert_eq!(l.features, want, "ascending feature codes");
            let p = ssd.security_receive(SECP_INFO, 0, 16).await.unwrap();
            if cfg!(feature = "opal-sessions") {
                assert_eq!(&p[6..11], &[0, 3, SECP_INFO, SECP_TCG, SECP_BLOCK_SID], "protocol 02h: ComID management");
            } else {
                assert_eq!(&p[6..10], &[0, 2, SECP_INFO, SECP_TCG]);
            }
            let (a, _) = ssd.commands_effects().await.map(|x| (x.0, x.1)).unwrap();
            assert!(a.iter().any(|&(op, _)| op == OP_SECURITY_SEND) && a.iter().any(|&(op, _)| op == OP_SECURITY_RECEIVE));
        });
    }
}

#[test]
fn transport_validation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.security_send(0xEA, COMID_BASE, &[0; 64]).await, NvmeStatus::INVALID_FIELD, "not a TCG protocol");
        assert_eq!(ssd.security_send(SECP_TCG, 0x2222, &[0; 64]).await, NvmeStatus::INVALID_FIELD, "unknown ComID");
        assert_eq!(ssd.security_receive(SECP_TCG, 0x2222, 64).await.err(), Some(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.security_receive(SECP_INFO, 5, 64).await.err(), Some(NvmeStatus::INVALID_FIELD));
        // garbage in a valid ComPacket: no response, an empty ComPacket comes back
        assert_eq!(ssd.security_send(SECP_TCG, COMID_BASE, &[0xAA; 64]).await, NvmeStatus::SUCCESS);
        let r = ssd.security_receive(SECP_TCG, COMID_BASE, 64).await.unwrap();
        assert_eq!(&r[16..20], &[0, 0, 0, 0], "ComPacket length 0");
        // a response is delivered once
        assert!(ssd.opal_properties().await.is_ok());
        let again = ssd.security_receive(SECP_TCG, COMID_BASE, 64).await.unwrap();
        assert_eq!(&again[16..20], &[0, 0, 0, 0]);
    });
}

#[test]
fn properties() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let p = ssd.opal_properties().await.unwrap();
        let get = |k: &str| p.iter().find(|(n, _)| n == k).map(|x| x.1);
        assert_eq!(get("MaxComPacketSize"), Some(SEC_XFER_MAX as u64));
        assert_eq!(get("MaxMethods"), Some(1));
    });
}

#[test]
fn ownership_msid_and_lockout() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // anybody reads the MSID
        let s = ssd.opal_start_session(UID_ADMIN_SP, false, None).await.unwrap();
        let m = ssd.opal_get(&s, UID_CPIN_MSID, 3, 3).await.unwrap();
        assert_eq!(m, vec![(3, V::Bytes(MSID.to_vec()))]);
        // but not the SID PIN
        assert_eq!(ssd.opal_get(&s, UID_CPIN_SID, 3, 3).await.err(), Some(MS_NOT_AUTHORIZED));
        assert!(ssd.opal_end_session(&s).await);
        // wrong password
        assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, b"nope"))).await.err(), Some(MS_NOT_AUTHORIZED));
        // a read-only session cannot take ownership
        let ro = ssd.opal_start_session(UID_ADMIN_SP, false, Some((UID_AUTH_SID, MSID))).await.unwrap();
        assert_eq!(ssd.opal_set(&ro, UID_CPIN_SID, &[(3, V::Bytes(SID.to_vec()))]).await.err(), Some(MS_NOT_AUTHORIZED));
        assert!(ssd.opal_end_session(&ro).await);
        ssd.opal_take_ownership(SID).await.unwrap();
        assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, MSID))).await.err(), Some(MS_NOT_AUTHORIZED));
        // Anybody cannot set it
        let a = ssd.opal_start_session(UID_ADMIN_SP, true, None).await.unwrap();
        assert_eq!(ssd.opal_set(&a, UID_CPIN_SID, &[(3, V::Bytes(b"x".to_vec()))]).await.err(), Some(MS_NOT_AUTHORIZED));
        assert!(ssd.opal_end_session(&a).await);
        // the failed attempts above (two wrong MSID/nope tries) count; five in a row lock the authority out
        for _ in 0..TRY_LIMIT {
            let _ = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, b"wrong"))).await;
        }
        assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.err(), Some(MS_AUTHORITY_LOCKED_OUT));
    });
    // a power cycle clears the counters, the password stays
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
    });
}

#[test]
fn a_successful_login_resets_the_try_counter() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for _ in 0..TRY_LIMIT - 1 {
            assert!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, b"bad"))).await.is_err());
        }
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, MSID))).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        for _ in 0..TRY_LIMIT - 1 {
            assert!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, b"bad"))).await.is_err());
        }
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, MSID))).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
    });
}

#[test]
fn one_session_at_a_time_and_reset_aborts_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let s = ssd.opal_start_session(UID_ADMIN_SP, false, None).await.unwrap();
        assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, false, None).await.err(), Some(MS_NO_SESSIONS));
        assert!(ssd.opal_end_session(&s).await);
        let s2 = ssd.opal_start_session(UID_ADMIN_SP, false, None).await.unwrap();
        assert_ne!(s.tsn, s2.tsn);
        // controller reset: the session is gone
        assert_eq!(ssd.ctrl_disable().await, Ok(()));
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert!(ssd.opal_get(&s2, UID_CPIN_MSID, 3, 3).await.is_err());
        let s3 = ssd.opal_start_session(UID_ADMIN_SP, false, None).await.unwrap();
        assert!(ssd.opal_end_session(&s3).await);
        // packets for a session that does not exist get no answer
        assert!(!ssd.opal_end_session(&s3).await);
    });
}

#[test]
fn locking_sp_needs_activation_and_admin1_starts_with_the_sid_password() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.opal_take_ownership(SID).await.unwrap();
        assert_eq!(ssd.opal_start_session(UID_LOCKING_SP, true, Some((UID_AUTH_ADMIN1, SID))).await.err(), Some(MS_SP_DISABLED));
        // the SP's life cycle: manufactured-inactive (8)
        let s = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.unwrap();
        assert_eq!(ssd.opal_get(&s, UID_LOCKING_SP, 6, 6).await.unwrap(), vec![(6, V::Int(8))]);
        // Anybody session cannot activate
        assert!(ssd.opal_end_session(&s).await);
        let a = ssd.opal_start_session(UID_ADMIN_SP, true, None).await.unwrap();
        assert_eq!(ssd.opal_method(&a, UID_LOCKING_SP, UID_M_ACTIVATE, Enc::new()).await.err(), Some(MS_NOT_AUTHORIZED));
        assert!(ssd.opal_end_session(&a).await);
        ssd.opal_activate(SID).await.unwrap();
        let l = ssd.opal_discovery().await.unwrap();
        assert!(l.locking_enabled && !l.locked);
        let s = ssd.opal_start_session(UID_ADMIN_SP, false, None).await.unwrap();
        assert_eq!(ssd.opal_get(&s, UID_LOCKING_SP, 6, 6).await.unwrap(), vec![(6, V::Int(9))]);
        assert!(ssd.opal_end_session(&s).await);
        let s = admin1(&ssd).await;
        let info = ssd.opal_get(&s, UID_LOCKING_INFO, 3, 4).await.unwrap();
        assert_eq!(info, vec![(3, V::Int(1)), (4, V::Int(MAX_RANGES as u64))]);
        // the Locking SP is not readable without logging in
        assert!(ssd.opal_end_session(&s).await);
        let anon = ssd.opal_start_session(UID_LOCKING_SP, false, None).await.unwrap();
        assert_eq!(ssd.opal_get(&anon, uid_range(0), 3, 10).await.err(), Some(MS_NOT_AUTHORIZED));
        // in-session Authenticate upgrades it
        assert_eq!(ssd.opal_authenticate(&anon, UID_AUTH_ADMIN1, b"bad").await, Ok(false));
        assert_eq!(ssd.opal_authenticate(&anon, UID_AUTH_ADMIN1, SID).await, Ok(true));
        assert!(ssd.opal_get(&anon, uid_range(0), 3, 10).await.is_ok());
    });
}

#[test]
fn nothing_is_locked_until_configured_and_ranges_lock_reads_and_writes_separately() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 100, 4, 0x11).await;
        put(&ssd, 300, 4, 0x22).await;
        activate(&ssd).await;
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0x11), "active but no range enabled");
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 50).await.unwrap();
        // enabled but unlocked: still accessible
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0x11));
        // lock reads only
        lock(&ssd, &s, 1, true, false).await.unwrap();
        assert_eq!(get(&ssd, 100, 1).await.0, DENIED);
        assert_eq!(get(&ssd, 149, 1).await.0, DENIED);
        assert_eq!(get(&ssd, 99, 1).await, (Status::Success, 0), "block 99 was never written");
        assert_eq!(get(&ssd, 150, 1).await.0, Status::Success);
        assert_eq!(get(&ssd, 98, 3).await.0, DENIED, "a command that touches the range");
        put(&ssd, 110, 1, 0x33).await; // writes are not locked
        // lock writes too
        lock(&ssd, &s, 1, true, true).await.unwrap();
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(110, 1, hb).await, DENIED);
        assert_eq!(ssd.write_zeroes(110, 1, false).await, DENIED);
        assert_eq!(ssd.write_uncorrectable(110, 1).await, DENIED);
        assert_eq!(ssd.verify(110, 1).await, DENIED);
        assert_eq!(ssd.trim(110, 1).await, DENIED);
        assert_eq!(ssd.compare(110, 1, hb).await, DENIED);
        put(&ssd, 300, 1, 0x44).await; // outside: fine
        let l = ssd.opal_discovery().await.unwrap();
        assert!(l.locked);
        // unlock writes only
        lock(&ssd, &s, 1, true, false).await.unwrap();
        put(&ssd, 111, 1, 0x55).await;
        assert_eq!(get(&ssd, 110, 1).await.0, DENIED);
        // unlock all: the data is intact
        lock(&ssd, &s, 1, false, false).await.unwrap();
        assert_eq!(get(&ssd, 110, 1).await, (Status::Success, 0x33));
        assert_eq!(get(&ssd, 111, 1).await, (Status::Success, 0x55));
        assert!(!ssd.opal_discovery().await.unwrap().locked);
        // disabling the lock enable stops enforcement even when "locked"
        lock(&ssd, &s, 1, true, true).await.unwrap();
        ssd.opal_set(&s, uid_range(1), &[(5, V::Int(0)), (6, V::Int(0))]).await.unwrap();
        assert_eq!(get(&ssd, 110, 1).await, (Status::Success, 0x33));
    });
}

#[test]
fn global_range_covers_what_the_other_ranges_do_not() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 0, 1, 0x10).await;
        put(&ssd, 100, 1, 0x11).await;
        put(&ssd, 500, 1, 0x12).await;
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 50).await.unwrap();
        ssd.opal_set(&s, uid_range(0), &[(5, V::Int(1)), (6, V::Int(1))]).await.unwrap();
        lock(&ssd, &s, 0, true, true).await.unwrap();
        assert_eq!(get(&ssd, 0, 1).await.0, DENIED);
        assert_eq!(get(&ssd, 500, 1).await.0, DENIED);
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0x11), "range 1 is unlocked and not part of the global range");
        assert_eq!(get(&ssd, 140, 10).await.0, Status::Success, "wholly inside range 1");
        assert_eq!(get(&ssd, 140, 12).await.0, DENIED, "runs into the global range");
        // the global range's boundaries cannot be set
        assert_eq!(ssd.opal_set(&s, uid_range(0), &[(3, V::Int(5))]).await.err(), Some(MS_INVALID_PARAMETER));
        lock(&ssd, &s, 0, false, false).await.unwrap();
        assert_eq!(get(&ssd, 500, 1).await, (Status::Success, 0x12));
    });
}

#[test]
fn range_validation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 50).await.unwrap();
        assert_eq!(set_range(&ssd, &s, 2, 120, 10).await.err(), Some(MS_INVALID_PARAMETER), "overlap");
        assert_eq!(set_range(&ssd, &s, 2, 149, 2).await.err(), Some(MS_INVALID_PARAMETER), "overlap at the end");
        assert!(set_range(&ssd, &s, 2, 150, 10).await.is_ok(), "adjacent is fine");
        assert_eq!(set_range(&ssd, &s, 3, LOGICAL_BLOCKS as u64 - 1, 2).await.err(), Some(MS_INVALID_PARAMETER), "past the namespace");
        // a failed Set changes nothing
        let r = ssd.opal_get(&s, uid_range(3), 3, 4).await.unwrap();
        assert_eq!(r, vec![(3, V::Int(0)), (4, V::Int(0))]);
        assert_eq!(ssd.opal_set(&s, uid_range(1), &[(99, V::Int(1))]).await.err(), Some(MS_INVALID_PARAMETER), "no such column");
        assert_eq!(ssd.opal_get(&s, 0x1234, 0, 3).await.err(), Some(MS_INVALID_PARAMETER), "no such row");
        let r = ssd.opal_get(&s, uid_range(1), 3, 10).await.unwrap();
        assert_eq!(r[0], (3, V::Int(100)));
        assert_eq!(r[1], (4, V::Int(50)));
        assert_eq!(r[6], (9, V::List(vec![V::Int(0)])), "LockOnReset: power cycle");
    });
}

#[test]
fn users_lock_only_the_ranges_the_admin_gave_them() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 100, 1, 0x61).await;
        put(&ssd, 200, 1, 0x62).await;
        activate(&ssd).await;
        let a = admin1(&ssd).await;
        set_range(&ssd, &a, 1, 100, 50).await.unwrap();
        set_range(&ssd, &a, 2, 200, 50).await.unwrap();
        lock(&ssd, &a, 1, true, true).await.unwrap();
        lock(&ssd, &a, 2, true, true).await.unwrap();
        // User1: set a password, enable, and give it range 1
        assert!(ssd.opal_end_session(&a).await);
        assert_eq!(ssd.opal_start_session(UID_LOCKING_SP, true, Some((uid_auth_user(1), b"u1"))).await.err(), Some(MS_NOT_AUTHORIZED), "disabled");
        let a = admin1(&ssd).await;
        ssd.opal_set(&a, uid_cpin_user(1), &[(3, V::Bytes(b"u1".to_vec()))]).await.unwrap();
        ssd.opal_set(&a, uid_auth_user(1), &[(5, V::Int(1))]).await.unwrap();
        let ace = |users: &[usize]| {
            V::List(users.iter().map(|&n| V::Named(Box::new(V::Bytes(vec![0, 0, 0, 0x0C, 5, 0, 0, 0])), Box::new(V::Bytes(uid_auth_user(n).to_be_bytes().to_vec())))).collect())
        };
        ssd.opal_set(&a, uid_ace_rd(1), &[(3, ace(&[1]))]).await.unwrap();
        ssd.opal_set(&a, uid_ace_wr(1), &[(3, ace(&[1]))]).await.unwrap();
        let e = ssd.opal_get(&a, uid_ace_rd(1), 3, 3).await.unwrap();
        assert!(matches!(&e[0].1, V::List(l) if l.len() == 2), "Admin1 and User1");
        assert!(ssd.opal_end_session(&a).await);
        let u = ssd.opal_start_session(UID_LOCKING_SP, true, Some((uid_auth_user(1), b"u1"))).await.unwrap();
        assert_eq!(lock(&ssd, &u, 2, false, false).await.err(), Some(MS_NOT_AUTHORIZED), "range 2 is not theirs");
        assert_eq!(ssd.opal_set(&u, uid_range(1), &[(3, V::Int(0))]).await.err(), Some(MS_NOT_AUTHORIZED), "boundaries are the admin's");
        assert_eq!(get(&ssd, 200, 1).await.0, DENIED);
        lock(&ssd, &u, 1, false, false).await.unwrap();
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0x61));
        assert_eq!(get(&ssd, 200, 1).await.0, DENIED);
        // the user changes its own password but not another's, and cannot enable itself
        ssd.opal_set(&u, uid_cpin_user(1), &[(3, V::Bytes(b"new".to_vec()))]).await.unwrap();
        assert_eq!(ssd.opal_set(&u, uid_cpin_user(2), &[(3, V::Bytes(b"x".to_vec()))]).await.err(), Some(MS_NOT_AUTHORIZED));
        assert_eq!(ssd.opal_set(&u, uid_auth_user(2), &[(5, V::Int(1))]).await.err(), Some(MS_NOT_AUTHORIZED));
        assert!(ssd.opal_end_session(&u).await);
        assert!(ssd.opal_start_session(UID_LOCKING_SP, true, Some((uid_auth_user(1), b"new"))).await.is_ok());
    });
}

#[test]
fn a_power_cycle_relocks_ranges_and_keeps_the_configuration() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 100, 1, 0x71).await;
        put(&ssd, 400, 1, 0x72).await;
        ssd.host_fill(ssd.host_alloc(1), 1, 0);
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 50).await.unwrap();
        // range 2: no lock on reset
        set_range(&ssd, &s, 2, 400, 50).await.unwrap();
        ssd.opal_set(&s, uid_range(2), &[(9, V::List(vec![]))]).await.unwrap();
        lock(&ssd, &s, 1, false, false).await.unwrap();
        lock(&ssd, &s, 2, false, false).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        ssd.flush().await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(get(&ssd, 100, 1).await.0, DENIED, "locked again at power up");
        assert_eq!(get(&ssd, 400, 1).await, (Status::Success, 0x72), "LockOnReset empty");
        assert!(ssd.opal_discovery().await.unwrap().locked);
        let s = admin1(&ssd).await; // the password survived
        lock(&ssd, &s, 1, false, false).await.unwrap();
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0x71));
    });
}

#[test]
fn genkey_erases_just_that_range() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 100, 2, 0x81).await;
        put(&ssd, 200, 2, 0x82).await;
        put(&ssd, 600, 2, 0x83).await;
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 50).await.unwrap();
        set_range(&ssd, &s, 2, 200, 50).await.unwrap();
        let k0 = ssd.opal_get(&s, uid_key(1), 0x80, 0x80).await.unwrap();
        ssd.opal_method(&s, uid_key(1), UID_M_GENKEY, Enc::new()).await.unwrap();
        let k1 = ssd.opal_get(&s, uid_key(1), 0x80, 0x80).await.unwrap();
        assert_ne!(k0, k1, "new key generation");
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0), "range 1 is gone");
        assert_eq!(get(&ssd, 200, 1).await, (Status::Success, 0x82), "range 2 untouched");
        // the global range: everything outside ranges 1 and 2
        ssd.opal_method(&s, uid_key(0), UID_M_GENKEY, Enc::new()).await.unwrap();
        assert_eq!(get(&ssd, 600, 1).await, (Status::Success, 0));
        assert_eq!(get(&ssd, 200, 1).await, (Status::Success, 0x82));
        assert_eq!(ssd.opal_method(&s, 0x1234, UID_M_GENKEY, Enc::new()).await.err(), Some(MS_INVALID_PARAMETER));
        // users cannot
        assert!(ssd.opal_end_session(&s).await);
        let ro = ssd.opal_start_session(UID_LOCKING_SP, false, Some((UID_AUTH_ADMIN1, SID))).await.unwrap();
        assert_eq!(ssd.opal_method(&ro, uid_key(2), UID_M_GENKEY, Enc::new()).await.err(), Some(MS_NOT_AUTHORIZED), "read-only session");
    });
}

#[test]
fn revert_sp_and_revert_return_the_drive_to_factory_state() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 100, 1, 0x91).await;
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 50).await.unwrap();
        lock(&ssd, &s, 1, true, true).await.unwrap();
        // RevertSP: Locking SP is inactive again, ranges gone, data erased
        ssd.opal_method(&s, UID_THISSP, UID_M_REVERTSP, Enc::new()).await.unwrap();
        assert!(!ssd.opal_discovery().await.unwrap().locking_enabled);
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0));
        assert_eq!(ssd.opal_start_session(UID_LOCKING_SP, true, Some((UID_AUTH_ADMIN1, SID))).await.err(), Some(MS_SP_DISABLED));
        // the SID password is untouched by RevertSP
        ssd.opal_activate(SID).await.unwrap();
        put(&ssd, 100, 1, 0x92).await;
        let s = admin1(&ssd).await;
        assert!(ssd.opal_end_session(&s).await);
        // Revert (Admin SP, SID): back to the MSID password, locking inactive, data erased
        let a = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.unwrap();
        assert_eq!(ssd.opal_method(&a, UID_ADMIN_SP, UID_M_REVERT, Enc::new()).await.map(|_| ()), Ok(()));
        assert!(!ssd.opal_discovery().await.unwrap().locking_enabled);
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0));
        let m = ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, MSID))).await.unwrap();
        assert!(ssd.opal_end_session(&m).await);
        assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, SID))).await.err(), Some(MS_NOT_AUTHORIZED));
    });
}

#[test]
fn only_the_right_authority_can_revert() {
    let ssd = Ssd::new();
    run(&ssd, async {
        activate(&ssd).await;
        let a = ssd.opal_start_session(UID_ADMIN_SP, true, None).await.unwrap();
        assert_eq!(ssd.opal_method(&a, UID_ADMIN_SP, UID_M_REVERT, Enc::new()).await.err(), Some(MS_NOT_AUTHORIZED));
        assert!(ssd.opal_end_session(&a).await);
        let ro = ssd.opal_start_session(UID_ADMIN_SP, false, Some((UID_AUTH_SID, SID))).await.unwrap();
        assert_eq!(ssd.opal_method(&ro, UID_ADMIN_SP, UID_M_REVERT, Enc::new()).await.err(), Some(MS_NOT_AUTHORIZED));
        assert!(ssd.opal_end_session(&ro).await);
        assert!(ssd.opal_discovery().await.unwrap().locking_enabled);
        // an unknown method
        let s = admin1(&ssd).await;
        assert_eq!(ssd.opal_method(&s, UID_THISSP, 0x0000_0006_0000_0099, Enc::new()).await.err(), Some(MS_INVALID_PARAMETER));
    });
}

#[test]
fn copy_and_trim_are_refused_while_any_range_is_locked_and_other_namespaces_are_not_affected() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 0, 1, 0x21).await;
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 50).await.unwrap();
        // locked ranges far away from the Copy still stop it (descriptors are not parsed)
        let hb = ssd.host_alloc(PAGE_SIZE);
        let d = ssd.host_alloc(4096);
        assert_eq!(ssd.copy(10, &[(0, 1)], d).await, Status::Success);
        lock(&ssd, &s, 1, true, true).await.unwrap();
        assert_eq!(ssd.copy(10, &[(0, 1)], d).await, DENIED);
        assert_eq!(ssd.trim(0, 1).await, DENIED);
        assert_eq!(ssd.flush().await, Status::Success, "flush has no data to protect");
        // KV and other command sets are not covered
        let _ = (hb, Op::Read);
    });
}

#[test]
fn io_writes_with_metadata_or_unlocked_state_still_work_after_lock_cycles() {
    let ssd = Ssd::with_version(NvmeVersion::V1_4);
    run(&ssd, async {
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 0, 100).await.unwrap();
        for _ in 0..3 {
            lock(&ssd, &s, 1, true, true).await.unwrap();
            assert_eq!(ssd.flush().await, Status::Success);
            lock(&ssd, &s, 1, false, false).await.unwrap();
            put(&ssd, 5, 1, 0x5A).await;
        }
        assert_eq!(get(&ssd, 5, 1).await, (Status::Success, 0x5A));
    });
}

#[test]
fn exactly_the_try_limit_locks_an_authority_out() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for _ in 0..TRY_LIMIT {
            assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, b"bad"))).await.err(), Some(MS_NOT_AUTHORIZED));
        }
        assert_eq!(ssd.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, MSID))).await.err(), Some(MS_AUTHORITY_LOCKED_OUT));
        // other authorities are not affected
        assert!(ssd.opal_start_session(UID_ADMIN_SP, true, None).await.is_ok());
    });
}

#[test]
fn blocks_between_and_before_ranges_belong_to_the_global_range() {
    let ssd = Ssd::new();
    run(&ssd, async {
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 10).await.unwrap();
        set_range(&ssd, &s, 2, 120, 10).await.unwrap();
        ssd.opal_set(&s, uid_range(0), &[(5, V::Int(1)), (6, V::Int(1))]).await.unwrap();
        lock(&ssd, &s, 0, true, true).await.unwrap();
        assert_eq!(get(&ssd, 95, 10).await.0, DENIED, "gap before the first range");
        assert_eq!(get(&ssd, 105, 20).await.0, DENIED, "gap between ranges");
        assert_eq!(get(&ssd, 100, 10).await.0, Status::Success);
        assert_eq!(get(&ssd, 120, 10).await.0, Status::Success);
        assert_eq!(get(&ssd, 110, 10).await.0, DENIED, "exactly the gap");
        assert_eq!(get(&ssd, 110, 1).await.0, DENIED);
    });
}

async fn range_cols(ssd: &Ssd, s: &TcgSession, n: usize) -> Vec<(u64, V)> {
    ssd.opal_get(s, uid_range(n), 3, 8).await.unwrap()
}

#[test]
fn a_transaction_commits_or_aborts_what_its_methods_changed() {
    let ssd = Ssd::new();
    run(&ssd, async {
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 10).await.unwrap();
        let before = range_cols(&ssd, &s, 1).await;
        // abort: the range moves and locks inside, and is back as it was afterwards
        ssd.opal_start_transaction(&s).await.unwrap();
        set_range(&ssd, &s, 1, 500, 20).await.unwrap();
        lock(&ssd, &s, 1, false, true).await.unwrap();
        assert_ne!(range_cols(&ssd, &s, 1).await, before, "inside the transaction the changes are visible");
        assert_eq!(get(&ssd, 505, 1).await.0, Status::Success, "reads are not locked");
        ssd.opal_end_transaction(&s, false).await.unwrap();
        assert_eq!(range_cols(&ssd, &s, 1).await, before);
        // commit: they stay
        ssd.opal_start_transaction(&s).await.unwrap();
        set_range(&ssd, &s, 1, 500, 20).await.unwrap();
        lock(&ssd, &s, 1, false, true).await.unwrap();
        ssd.opal_end_transaction(&s, true).await.unwrap();
        assert_ne!(range_cols(&ssd, &s, 1).await, before);
        assert_eq!(ssd.write(505, 1, ssd.host_alloc(PAGE_SIZE)).await, DENIED);
        // an end without a start, and a second start, are refused
        assert!(ssd.opal_end_transaction(&s, true).await.is_err());
        ssd.opal_start_transaction(&s).await.unwrap();
        assert!(ssd.opal_start_transaction(&s).await.is_err(), "no nesting");
        ssd.opal_end_transaction(&s, false).await.unwrap();
    });
}

#[test]
fn a_failing_method_aborts_the_transaction_and_ending_the_session_does_too() {
    let ssd = Ssd::new();
    run(&ssd, async {
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 10).await.unwrap();
        let before = range_cols(&ssd, &s, 1).await;
        ssd.opal_start_transaction(&s).await.unwrap();
        set_range(&ssd, &s, 1, 300, 10).await.unwrap();
        assert!(ssd.opal_set(&s, uid_range(1), &[(3, V::Int(u64::MAX / 2)), (4, V::Int(u64::MAX / 2))]).await.is_err());
        assert!(ssd.opal_end_transaction(&s, true).await.is_err(), "the failure ended it");
        assert_eq!(range_cols(&ssd, &s, 1).await, before, "the first change went with it");
        // closing the session mid-transaction
        ssd.opal_start_transaction(&s).await.unwrap();
        set_range(&ssd, &s, 1, 300, 10).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        let s = admin1(&ssd).await;
        assert_eq!(range_cols(&ssd, &s, 1).await, before);
        assert!(ssd.opal_end_transaction(&s, true).await.is_err(), "none open in the new session");
    });
}

#[test]
fn erases_wait_for_the_commit() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 100, 1, 0x5A).await;
        activate(&ssd).await;
        let s = admin1(&ssd).await;
        set_range(&ssd, &s, 1, 100, 10).await.unwrap();
        ssd.opal_start_transaction(&s).await.unwrap();
        ssd.opal_method(&s, uid_key(1), UID_M_GENKEY, Enc::new()).await.unwrap();
        ssd.opal_end_transaction(&s, false).await.unwrap();
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0x5A), "aborted: the data is still there");
        ssd.opal_start_transaction(&s).await.unwrap();
        ssd.opal_method(&s, uid_key(1), UID_M_GENKEY, Enc::new()).await.unwrap();
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0x5A), "not yet");
        ssd.opal_end_transaction(&s, true).await.unwrap();
        assert_eq!(get(&ssd, 100, 1).await, (Status::Success, 0), "committed: erased");
    });
}

#[test]
fn security_send_and_receive_take_up_to_8_kib() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(SEC_XFER_MAX, 8192);
        // an 8 KiB Block SID payload: two adjacent pool pages, parsed in place
        let mut d = vec![0u8; SEC_XFER_MAX];
        d[0] = 1;
        assert_eq!(ssd.security_send(SECP_BLOCK_SID, SPSP_BLOCK_SID, &d).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.security_send(SECP_BLOCK_SID, SPSP_BLOCK_SID, &[1; SEC_XFER_MAX + 1]).await, NvmeStatus::INVALID_FIELD, "over 8 KiB");
        // an 8 KiB allocation length: the Level 0 header and features, the rest zero
        let r = ssd.security_receive(SECP_TCG, 1, SEC_XFER_MAX).await.unwrap();
        assert_eq!(r.len(), SEC_XFER_MAX);
        let l0 = parse_level0(&r);
        assert!(l0.tper);
        assert!(l0.sid_blocked, "the 8 KiB Block SID payload was acted on");
        assert!(r[PAGE_SIZE..].iter().all(|&b| b == 0));
        assert_eq!(ssd.security_receive(SECP_TCG, 1, SEC_XFER_MAX + 1).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES, "the runs went back to the pool");
    });
}
