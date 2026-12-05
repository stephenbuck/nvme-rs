//! TCG Opal Configurable Namespace Locking: locking rows bound to namespaces, per-namespace lock checks,
//! namespace delete / create, GenKey and revert, power cycles.  The table layout is the crate's own reading of CNL
//! (from memory, unchecked).
//!
//! Run:  cargo test --release --features sim --test opal_cnl_tests


use nvme_rs::compute::*;
use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::opal::*;
use nvme_rs::{AdminCmd, Ssd, Status};

mod common;
use common::run;

const SID: &[u8] = b"sid-secret";
const DENIED: Status = Status::Other(NvmeStatus::ACCESS_DENIED);
const NS_BLOCKS: u64 = 1000;
const COL_NSID: u64 = 0x0E;
const COL_GLOBAL: u64 = 0x0F;

async fn put(ssd: &Ssd, nsid: u32, lba: u64, byte: u8) -> Status {
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(hb, PAGE_SIZE, byte);
    ssd.write_ns(nsid, lba, 1, hb).await
}

async fn get(ssd: &Ssd, nsid: u32, lba: u64) -> (Status, u8) {
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(hb, PAGE_SIZE, 0xEE);
    let s = ssd.read_ns(nsid, lba, 1, hb).await;
    (s, ssd.host_copy_out(hb, 1)[0])
}

/// Delete the default namespace, create three of `NS_BLOCKS` (NSID 1, 6 and 7), attached.
async fn two_namespaces(ssd: &Ssd) {
    ssd.ns_delete(1).await.unwrap();
    for want in [1, 6, 7] {
        let n = ssd.ns_create(NS_BLOCKS).await.unwrap();
        assert_eq!(n, want);
        ssd.ns_attach(n).await.unwrap();
    }
}

async fn activate(ssd: &Ssd) -> TcgSession {
    ssd.opal_take_ownership(SID).await.unwrap();
    ssd.opal_activate(SID).await.unwrap();
    admin1(ssd).await
}

async fn admin1(ssd: &Ssd) -> TcgSession {
    ssd.opal_start_session(UID_LOCKING_SP, true, Some((UID_AUTH_ADMIN1, SID))).await.unwrap()
}

/// Bind row `n` to `nsid` and give it a range, lock-enabled for reads and writes.
async fn bind(ssd: &Ssd, s: &TcgSession, n: usize, nsid: u32, start: u64, len: u64) -> Result<(), u8> {
    ssd.opal_set(s, uid_range(n), &[(COL_NSID, V::Int(nsid as u64))]).await?;
    ssd.opal_set(s, uid_range(n), &[(3, V::Int(start)), (4, V::Int(len)), (5, V::Int(1)), (6, V::Int(1))]).await
}

async fn lock(ssd: &Ssd, s: &TcgSession, n: usize, rl: bool, wl: bool) -> Result<(), u8> {
    ssd.opal_set(s, uid_range(n), &[(7, V::Int(rl as u64)), (8, V::Int(wl as u64))]).await
}

async fn col(ssd: &Ssd, s: &TcgSession, n: usize, c: u64) -> V {
    ssd.opal_get(s, uid_range(n), c, c).await.unwrap().remove(0).1
}

#[test]
fn rows_start_on_their_default_namespaces_and_discovery_advertises_cnl() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let l = ssd.opal_discovery().await.unwrap();
        assert!(l.features.contains(&0x0403));
        let s = activate(&ssd).await;
        for (n, ns, global) in [(0, 1, true), (1, 1, false), (8, 1, false), (9, 4, true), (10, 5, true), (11, 6, true), (21, 16, true), (22, 0, false), (29, 0, false), (30, 2, true), (31, 3, true)] {
            assert_eq!(col(&ssd, &s, n, COL_NSID).await, V::Int(ns), "row {n}");
            assert_eq!(col(&ssd, &s, n, COL_GLOBAL).await, V::Int(global as u64), "row {n}");
        }
        assert!(ssd.opal_get(&s, uid_range(ROWS), 3, 4).await.is_err(), "no row past the table");
    });
}

#[test]
fn namespaces_lock_independently_and_lbas_are_namespace_relative() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        two_namespaces(&ssd).await;
        for ns in [6, 7] {
            assert_eq!(put(&ssd, ns, 10, 0x60 + ns as u8).await, Status::Success);
            assert_eq!(put(&ssd, ns, 500, 0x70 + ns as u8).await, Status::Success);
        }
        let s = activate(&ssd).await;
        bind(&ssd, &s, 22, 6, 0, 100).await.unwrap(); // NS 6, blocks 0..100
        lock(&ssd, &s, 22, true, true).await.unwrap();
        assert_eq!(get(&ssd, 6, 10).await.0, DENIED);
        assert_eq!(put(&ssd, 6, 10, 1).await, DENIED);
        assert_eq!(get(&ssd, 6, 500).await, (Status::Success, 0x76), "outside the range, in the (unlocked) global range");
        assert_eq!(get(&ssd, 7, 10).await, (Status::Success, 0x67), "same LBA, other namespace");
        // NS 7's global range locks all of NS 7 and nothing of NS 6's other blocks
        ssd.opal_set(&s, uid_range(12), &[(5, V::Int(1)), (6, V::Int(1))]).await.unwrap();
        lock(&ssd, &s, 12, true, false).await.unwrap();
        assert_eq!(get(&ssd, 7, 500).await.0, DENIED);
        assert_eq!(get(&ssd, 7, 10).await.0, DENIED);
        assert_eq!(put(&ssd, 7, 10, 2).await, Status::Success, "only reads are locked");
        assert_eq!(get(&ssd, 6, 500).await, (Status::Success, 0x76));
        lock(&ssd, &s, 22, false, false).await.unwrap();
        assert_eq!(get(&ssd, 6, 10).await, (Status::Success, 0x66));
    });
}

#[test]
fn a_range_of_one_namespace_can_overlap_a_range_of_another_but_not_its_own() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        two_namespaces(&ssd).await;
        let s = activate(&ssd).await;
        bind(&ssd, &s, 22, 6, 100, 100).await.unwrap();
        bind(&ssd, &s, 23, 7, 100, 100).await.unwrap(); // same blocks, other namespace
        assert_eq!(bind(&ssd, &s, 24, 6, 150, 10).await, Err(MS_INVALID_PARAMETER), "overlaps row 24 on NS 6");
        // a failed Set changed nothing
        assert_eq!(col(&ssd, &s, 24, 4).await, V::Int(0));
        assert_eq!(bind(&ssd, &s, 24, 6, NS_BLOCKS - 5, 10).await, Err(MS_INVALID_PARAMETER), "past the end of NS 6");
        assert_eq!(bind(&ssd, &s, 24, 7, NS_BLOCKS, 1).await, Err(MS_INVALID_PARAMETER));
        assert_eq!(bind(&ssd, &s, 24, 6, NS_BLOCKS - 10, 10).await, Ok(()), "exactly to the end");
    });
}

#[test]
fn binding_rules() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        two_namespaces(&ssd).await;
        let s = activate(&ssd).await;
        let set = |row: usize, v: u64| {
            let (ssd, s) = (&ssd, &s);
            async move { ssd.opal_set(s, uid_range(row), &[(COL_NSID, V::Int(v))]).await }
        };
        assert_eq!(set(22, 8).await, Err(MS_INVALID_PARAMETER), "NSID 8 does not exist");
        assert_eq!(set(22, 3).await, Err(MS_INVALID_PARAMETER), "not a namespace with locking rows");
        assert_eq!(set(22, 1 << 33).await, Err(MS_INVALID_PARAMETER));
        assert_eq!(set(11, 7).await, Err(MS_INVALID_PARAMETER), "a global range row cannot move");
        assert_eq!(set(0, 6).await, Err(MS_INVALID_PARAMETER));
        assert_eq!(ssd.opal_set(&s, uid_range(11), &[(COL_GLOBAL, V::Int(0))]).await, Err(MS_INVALID_PARAMETER), "read only");
        // MAX_RANGES per namespace: the 8 spare rows fit on NS 6, and a 9th (row 1 moves over) does not
        for n in 22..22 + MAX_RANGES {
            set(n, 6).await.unwrap();
        }
        assert_eq!(set(1, 6).await, Err(MS_INVALID_PARAMETER));
        set(1, 7).await.unwrap(); // NS 7 has room
        // rebinding resets the row: no range or lock travels with it
        bind(&ssd, &s, 22, 6, 0, 50).await.unwrap();
        lock(&ssd, &s, 22, true, true).await.unwrap();
        set(22, 7).await.unwrap();
        assert_eq!((col(&ssd, &s, 22, 4).await, col(&ssd, &s, 22, 5).await, col(&ssd, &s, 22, 7).await, col(&ssd, &s, 22, 8).await), (V::Int(0), V::Int(0), V::Int(0), V::Int(0)));
        // users cannot rebind rows, even ones whose lock they control
        assert!(ssd.opal_end_session(&s).await);
        let s = admin1(&ssd).await;
        ssd.opal_set(&s, uid_cpin_user(1), &[(3, V::Bytes(b"u1".to_vec()))]).await.unwrap();
        ssd.opal_set(&s, uid_auth_user(1), &[(5, V::Int(1))]).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        let u = ssd.opal_start_session(UID_LOCKING_SP, true, Some((uid_auth_user(1), b"u1"))).await.unwrap();
        assert_eq!(ssd.opal_set(&u, uid_range(23), &[(COL_NSID, V::Int(6))]).await, Err(MS_NOT_AUTHORIZED));
    });
}

#[test]
fn deleting_a_namespace_clears_its_rows_and_a_new_one_starts_unlocked() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        two_namespaces(&ssd).await;
        put(&ssd, 6, 5, 0x11).await;
        let s = activate(&ssd).await;
        bind(&ssd, &s, 22, 6, 0, 100).await.unwrap();
        lock(&ssd, &s, 22, true, true).await.unwrap();
        ssd.opal_set(&s, uid_range(11), &[(5, V::Int(1)), (6, V::Int(1))]).await.unwrap();
        lock(&ssd, &s, 11, true, true).await.unwrap();
        let k_row = ssd.opal_get(&s, uid_key(22), 0x80, 0x80).await.unwrap();
        let k_glob = ssd.opal_get(&s, uid_key(11), 0x80, 0x80).await.unwrap();
        assert!(ssd.opal_end_session(&s).await);
        ssd.ns_detach(6).await.unwrap();
        ssd.ns_delete(6).await.unwrap();
        let s = admin1(&ssd).await;
        assert_eq!(col(&ssd, &s, 22, COL_NSID).await, V::Int(0), "the spare row is unassigned again");
        assert_eq!(col(&ssd, &s, 22, 4).await, V::Int(0));
        assert_eq!(col(&ssd, &s, 22, 7).await, V::Int(0));
        assert_eq!(col(&ssd, &s, 11, COL_NSID).await, V::Int(6), "the global row stays with NSID 6");
        assert_eq!((col(&ssd, &s, 11, 5).await, col(&ssd, &s, 11, 7).await), (V::Int(0), V::Int(0)));
        assert_ne!(ssd.opal_get(&s, uid_key(22), 0x80, 0x80).await.unwrap(), k_row, "the keys changed");
        assert_ne!(ssd.opal_get(&s, uid_key(11), 0x80, 0x80).await.unwrap(), k_glob);
        // the row cannot be bound to the deleted namespace, but can once it exists again
        assert_eq!(ssd.opal_set(&s, uid_range(22), &[(COL_NSID, V::Int(6))]).await, Err(MS_INVALID_PARAMETER));
        let n = ssd.ns_create(NS_BLOCKS).await.unwrap();
        assert_eq!(n, 6);
        ssd.ns_attach(6).await.unwrap();
        assert_eq!(put(&ssd, 6, 5, 0x12).await, Status::Success, "no stale lock on the new namespace");
        ssd.opal_set(&s, uid_range(22), &[(COL_NSID, V::Int(6))]).await.unwrap();
        // the other namespace was never touched
        assert_eq!(get(&ssd, 7, 5).await.0, Status::Success);
    });
}

#[test]
fn genkey_erases_only_the_blocks_of_its_namespace() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        two_namespaces(&ssd).await;
        for ns in [6, 7] {
            for lba in [10, 200, 500] {
                put(&ssd, ns, lba, 0x10 * ns as u8 + (lba / 100) as u8).await;
            }
        }
        let s = activate(&ssd).await;
        bind(&ssd, &s, 22, 6, 0, 100).await.unwrap();
        bind(&ssd, &s, 23, 7, 0, 100).await.unwrap();
        ssd.opal_method(&s, uid_key(22), UID_M_GENKEY, Enc::new()).await.unwrap();
        assert_eq!(get(&ssd, 6, 10).await, (Status::Success, 0), "NS 6 range erased");
        assert_eq!(get(&ssd, 6, 200).await, (Status::Success, 0x62));
        assert_eq!(get(&ssd, 7, 10).await, (Status::Success, 0x70), "NS 7 has the same LBAs and keeps them");
        // NS 7's global range: its blocks outside row 23
        ssd.opal_method(&s, uid_key(12), UID_M_GENKEY, Enc::new()).await.unwrap();
        assert_eq!(get(&ssd, 7, 200).await, (Status::Success, 0));
        assert_eq!(get(&ssd, 7, 500).await, (Status::Success, 0));
        assert_eq!(get(&ssd, 7, 10).await, (Status::Success, 0x70), "inside row 23: not part of the global range");
        assert_eq!(get(&ssd, 6, 500).await, (Status::Success, 0x65), "NS 6 untouched by NS 7's global key");
        // a row with no namespace holds nothing: GenKey is a no-op that still succeeds
        ssd.opal_method(&s, uid_key(25), UID_M_GENKEY, Enc::new()).await.unwrap();
        assert_eq!(get(&ssd, 6, 200).await, (Status::Success, 0x62));
    });
}

#[test]
fn reverting_the_locking_sp_erases_every_namespace_and_unbinds_the_rows() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        two_namespaces(&ssd).await;
        for ns in [6, 7] {
            put(&ssd, ns, 3, 0x30 + ns as u8).await;
        }
        let s = activate(&ssd).await;
        bind(&ssd, &s, 22, 6, 0, 100).await.unwrap();
        ssd.opal_method(&s, UID_LOCKING_SP, UID_M_REVERTSP, Enc::new()).await.unwrap();
        assert_eq!(get(&ssd, 6, 3).await, (Status::Success, 0));
        assert_eq!(get(&ssd, 7, 3).await, (Status::Success, 0));
        ssd.opal_activate(SID).await.unwrap();
        let s = admin1(&ssd).await;
        assert_eq!(col(&ssd, &s, 22, COL_NSID).await, V::Int(0), "factory binding");
    });
}

#[test]
fn locks_on_reset_hold_for_every_namespace_after_a_power_cycle() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        two_namespaces(&ssd).await;
        put(&ssd, 6, 5, 0x66).await;
        put(&ssd, 7, 5, 0x77).await;
        let s = activate(&ssd).await;
        bind(&ssd, &s, 22, 6, 0, 100).await.unwrap();
        ssd.opal_set(&s, uid_range(12), &[(5, V::Int(1)), (6, V::Int(1))]).await.unwrap(); // NS 7 global
        assert!(ssd.opal_end_session(&s).await);
        ssd.flush().await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(get(&ssd, 6, 5).await.0, DENIED, "row 24 re-locked");
        assert_eq!(get(&ssd, 7, 5).await.0, DENIED, "NS 7's global range re-locked");
        let s = admin1(&ssd).await;
        assert_eq!(col(&ssd, &s, 22, COL_NSID).await, V::Int(6), "the binding survived");
        lock(&ssd, &s, 22, false, false).await.unwrap();
        assert_eq!(get(&ssd, 6, 5).await, (Status::Success, 0x66));
        assert_eq!(get(&ssd, 7, 5).await.0, DENIED, "NS 7 stays locked");
    });
}

#[test]
fn namespaces_without_locking_rows_are_never_locked() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let s = activate(&ssd).await;
        ssd.opal_set(&s, uid_range(0), &[(5, V::Int(1)), (6, V::Int(1)), (7, V::Int(1)), (8, V::Int(1))]).await.unwrap();
        assert_eq!(get(&ssd, 1, 0).await.0, DENIED);
        // NSID 2..5 (other command sets) and unattached NSIDs are outside Opal's reach here
        assert_ne!(get(&ssd, 2, 0).await.0, DENIED);
    });
}

/// Format NVM and Sanitize respect the locking state: a namespace with a write-locked range cannot be formatted, and nothing can be sanitized while any
/// namespace has one; the other namespaces are not held up by it, and read locks alone do not bar either.
#[cfg(all(feature = "hbs", feature = "copy"))] // cross-namespace Copy formats are enabled through Host Behavior Support
#[test]
fn a_cross_namespace_copy_needs_its_source_range_read_unlocked() {
    let ssd = common::with_kv_zns(Ssd::new());
    let desc = ssd.host_alloc(4096);
    run(&ssd, async {
        ssd.hbs_enable_copy_formats().await.unwrap(); // cross-namespace Copy formats need CDFE
        two_namespaces(&ssd).await;
        assert_eq!(put(&ssd, 6, 10, 0x66).await, Status::Success);
        assert_eq!(put(&ssd, 6, 200, 0x62).await, Status::Success);
        let s = activate(&ssd).await;
        bind(&ssd, &s, 22, 6, 0, 100).await.unwrap(); // NS 6 blocks 0..100
        lock(&ssd, &s, 22, true, false).await.unwrap();
        // NS 6's locked range cannot be the source of a copy into NS 7; its unlocked blocks can
        assert_eq!(ssd.copy_across(7, 0, &[(6, 10, 1)], desc).await, Status::Other(NvmeStatus::ACCESS_DENIED));
        assert_eq!(ssd.copy_across(7, 0, &[(6, 200, 1)], desc).await, Status::Success);
        assert_eq!(get(&ssd, 7, 0).await, (Status::Success, 0x62));
        lock(&ssd, &s, 22, false, false).await.unwrap();
        assert_eq!(ssd.copy_across(7, 1, &[(6, 10, 1)], desc).await, Status::Success);
        assert_eq!(get(&ssd, 7, 1).await, (Status::Success, 0x66));
    });
}

#[cfg(all(feature = "format", feature = "sanitize"))]
#[test]
fn format_and_sanitize_respect_the_locks() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        two_namespaces(&ssd).await;
        for ns in [6, 7] {
            assert_eq!(put(&ssd, ns, 10, 0x60 + ns as u8).await, Status::Success);
        }
        let s = activate(&ssd).await;
        let format = |nsid: u32| ssd.admin(AdminCmd::format_nvm(nsid, 0, 0));
        // nothing is locked yet (the ranges are only defined): formatting is fine, and reading shows the data is gone only where it was formatted
        bind(&ssd, &s, 22, 6, 0, 100).await.unwrap(); // a range of NS 6, lock-enabled, not locked
        assert!(format(7).await.status.is_success());
        assert_eq!(put(&ssd, 7, 10, 0x77).await, Status::Success);
        // read lock only: Format writes nothing a read lock protects
        lock(&ssd, &s, 22, true, false).await.unwrap();
        assert!(format(6).await.status.is_success(), "a read lock does not bar a format");
        assert_eq!(put(&ssd, 6, 10, 0x66).await, Status::Success, "reads are locked, writes are not");
        // write lock on the range of NS 6
        lock(&ssd, &s, 22, false, true).await.unwrap();
        assert_eq!(format(6).await.status, NvmeStatus::ACCESS_DENIED);
        assert_eq!(format(NSID_ALL).await.status, NvmeStatus::ACCESS_DENIED, "all namespaces: one of them is locked");
        assert!(format(7).await.status.is_success(), "NS 7 has no lock");
        assert_eq!(get(&ssd, 6, 10).await, (Status::Success, 0x66), "the data of the locked namespace is still there");
        #[cfg(feature = "sanitize")]
        {
            assert_eq!(ssd.admin(AdminCmd::sanitize(SANACT_BLOCK_ERASE, false, false)).await.status, NvmeStatus::ACCESS_DENIED);
            assert_eq!(get(&ssd, 6, 10).await, (Status::Success, 0x66));
        }
        // a global range locks the whole namespace
        lock(&ssd, &s, 22, false, false).await.unwrap();
        ssd.opal_set(&s, uid_range(12), &[(5, V::Int(1)), (6, V::Int(1))]).await.unwrap(); // NS 7's global range
        lock(&ssd, &s, 12, false, true).await.unwrap();
        assert_eq!(format(7).await.status, NvmeStatus::ACCESS_DENIED);
        assert!(format(6).await.status.is_success());
        // unlocked: everything works again, and so does Sanitize
        lock(&ssd, &s, 12, false, false).await.unwrap();
        assert!(format(NSID_ALL).await.status.is_success());
        #[cfg(feature = "sanitize")]
        assert!(ssd.admin(AdminCmd::sanitize(SANACT_BLOCK_ERASE, false, false)).await.status.is_success());
    });
}

/// The compute, SLM, KV and zoned namespaces have a global range each (rows 30 and 31; the KV and zoned ones the rows of their pool NSIDs): a lock on it covers every command of that namespace, and its
/// GenKey erases what the namespace holds.
#[cfg(all(feature = "cs", feature = "kv", feature = "zns"))]
#[test]
fn the_other_command_sets_namespaces_have_locking_rows() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let s = activate(&ssd).await;
        let denied = NvmeStatus::ACCESS_DENIED;
        const COMPUTE: usize = 30;
        const SLM: usize = 31;
        const KV: usize = 9; // NSID 4
        const ZNS: usize = 10; // NSID 5
        for (row, ns) in [(COMPUTE, 2u32), (SLM, 3), (KV, 4), (ZNS, 5)] {
            assert_eq!(col(&ssd, &s, row, COL_NSID).await, V::Int(ns as u64));
            assert_eq!(col(&ssd, &s, row, COL_GLOBAL).await, V::Int(1));
        }
        // lock-enable them; nothing is locked yet
        for row in [COMPUTE, SLM, KV, ZNS] {
            ssd.opal_set(&s, uid_range(row), &[(5, V::Int(1)), (6, V::Int(1))]).await.unwrap();
        }
        ssd.slm_write(0, &[7; 64]).await.unwrap();
        ssd.kv_store(b"key", b"value").await.unwrap();
        ssd.zns_write(0, &vec![9u8; PAGE_SIZE]).await.unwrap();

        // write lock: reads still work
        lock(&ssd, &s, SLM, false, true).await.unwrap();
        assert_eq!(ssd.slm_write(0, &[1; 64]).await.unwrap_err(), denied);
        assert_eq!(ssd.slm_fill(0, 64).await.unwrap_err(), denied);
        assert_eq!(ssd.slm_read(0, 64).await.unwrap(), vec![7; 64]);
        lock(&ssd, &s, KV, false, true).await.unwrap();
        assert_eq!(ssd.kv_store(b"key", b"other").await.unwrap_err(), denied);
        assert_eq!(ssd.kv_delete(b"key").await.unwrap_err(), denied);
        assert_eq!(ssd.kv_retrieve(b"key").await.unwrap(), b"value");
        lock(&ssd, &s, ZNS, false, true).await.unwrap();
        assert_eq!(ssd.zns_write(1, &vec![1u8; PAGE_SIZE]).await.unwrap_err(), denied);
        assert_eq!(ssd.zns_append(0, &vec![1u8; PAGE_SIZE]).await.unwrap_err(), denied);
        assert_eq!(ssd.zns_send_all(1).await.unwrap_err(), denied, "zone management writes");
        assert_eq!(ssd.zns_read(0, 1).await.unwrap(), vec![9u8; PAGE_SIZE]);
        // the other namespaces are untouched by each other's locks
        lock(&ssd, &s, SLM, false, false).await.unwrap();
        ssd.slm_write(0, &[2; 64]).await.unwrap();
        assert_eq!(ssd.kv_store(b"key", b"other").await.unwrap_err(), denied);

        // read lock: reads are denied, writes work
        lock(&ssd, &s, KV, true, false).await.unwrap();
        assert_eq!(ssd.kv_retrieve(b"key").await.unwrap_err(), denied);
        assert_eq!(ssd.kv_exist(b"key").await.unwrap_err(), denied);
        assert_eq!(ssd.kv_list(b"").await.unwrap_err(), denied);
        ssd.kv_store(b"key2", b"v2").await.unwrap();
        lock(&ssd, &s, ZNS, true, false).await.unwrap();
        assert_eq!(ssd.zns_read(0, 1).await.unwrap_err(), denied);
        lock(&ssd, &s, SLM, true, false).await.unwrap();
        assert_eq!(ssd.slm_read(0, 64).await.unwrap_err(), denied);

        // Execute runs programs over the SLM, so a lock on either the compute or the SLM namespace stops it
        let exec = || ssd.cp_execute(DP_SUM32 as u16, RangeSel::Ranges(&[(0, 4)]), &[], 0, 0);
        lock(&ssd, &s, SLM, false, false).await.unwrap();
        lock(&ssd, &s, COMPUTE, true, false).await.unwrap();
        assert_eq!(exec().await.unwrap_err(), denied);
        lock(&ssd, &s, COMPUTE, false, false).await.unwrap();
        assert_ne!(exec().await.unwrap_err(), denied, "unlocked: the program itself is another matter (it is not activated here)");

        // Format and Sanitize are barred while a write lock is engaged
        lock(&ssd, &s, KV, false, true).await.unwrap();
        #[cfg(feature = "sanitize")]
        assert_eq!(ssd.admin(AdminCmd::sanitize(SANACT_BLOCK_ERASE, false, false)).await.status, NvmeStatus::ACCESS_DENIED);
        assert_eq!(ssd.kv_retrieve(b"key2").await.unwrap(), b"v2");
        lock(&ssd, &s, KV, false, false).await.unwrap();

        // GenKey: each namespace's rows erase its own contents
        lock(&ssd, &s, ZNS, false, false).await.unwrap();
        ssd.opal_method(&s, uid_key(KV), UID_M_GENKEY, Enc::new()).await.unwrap();
        assert!(!ssd.kv_exist(b"key").await.unwrap());
        ssd.opal_method(&s, uid_key(SLM), UID_M_GENKEY, Enc::new()).await.unwrap();
        assert_eq!(ssd.slm_read(0, 64).await.unwrap(), vec![0; 64]);
        ssd.opal_method(&s, uid_key(ZNS), UID_M_GENKEY, Enc::new()).await.unwrap();
        assert_eq!(ssd.zns_read(0, 1).await.unwrap(), vec![0u8; PAGE_SIZE]);
    });
}
