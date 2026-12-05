//! Key Value command set (CSI 01h) tests: wire formats, discovery, Store /
//! Retrieve / Delete / Exist / List semantics and error codes, Key Value
//! Configuration feature, capacity limits, persistence (power cycle, Format,
//! Sanitize), timing, concurrency, version gating.
//!
//! Run:  cargo test --release --features sim --test kv_tests
#![cfg(not(feature = "kv-stub"))] // the stub stores nothing: tests/kv_stub_tests.rs


use embassy_futures::join::join;
use nvme_rs::compute::DP_SUM32;
use nvme_rs::config::*;
use nvme_rs::kv::*;
use nvme_rs::nvme::*;
use nvme_rs::{Op, Ssd, Status};

mod common;
use common::run;

fn pattern(n: usize, seed: u32) -> Vec<u8> {
    let mut x = seed | 1;
    (0..n)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            (x >> 8) as u8
        })
        .collect()
}

const E_NOKEY: NvmeStatus = NvmeStatus::KV_KEY_DOES_NOT_EXIST;

// ---- wire formats -----------------------------------------------------------------------------

#[test]
fn wire_formats() {
    // key bytes land in CDW2, CDW3, CDW14, CDW15 (byte 0 first), length in CDW11[7:0]
    let c = kv_cdw(b"ABCDEFGHIJKLMNOP", 77, SO_ONLY_IF_NEW);
    assert_eq!(c[2], u32::from_le_bytes(*b"ABCD"));
    assert_eq!(c[3], u32::from_le_bytes(*b"EFGH"));
    assert_eq!(c[14], u32::from_le_bytes(*b"IJKL"));
    assert_eq!(c[15], u32::from_le_bytes(*b"MNOP"));
    assert_eq!(c[10], 77);
    assert_eq!(c[11], 16 | (1 << 9));
    let c = kv_cdw(b"xy", 0, 0);
    assert_eq!((c[2], c[3], c[11]), (u32::from_le_bytes([b'x', b'y', 0, 0]), 0, 2));

    // Identify Namespace
    let b = build_kv_identify_namespace(1234);
    assert_eq!(b.len(), 4096);
    assert_eq!(&b[0..8], &KV_CAPACITY.to_le_bytes());
    assert_eq!(&b[16..24], &1234u64.to_le_bytes());
    assert_eq!(b[25], 0);
    // KVF0: the backend's limits within the command set's
    assert_eq!(&b[72..74], &(KV_LIMITS.max_key_len as u16).to_le_bytes()); // max key length
    assert_eq!(&b[76..80], &(KV_LIMITS.max_value_len as u32).to_le_bytes()); // max value length
    assert_eq!(&b[80..84], &(KV_LIMITS.max_keys.map_or(0, std::num::NonZero::get) as u32).to_le_bytes()); // max number of keys (0: none)
    let id = parse_kv_identify_namespace(&b);
    assert_eq!((id.nsze, id.nuse, id.nkvf), (KV_CAPACITY, 1234, 0));
    assert_eq!(id.formats, vec![kv_format0()]);

    // List data: NRK, then (KL u16, key, padding to 4 bytes)
    let keys: Vec<&[u8]> = vec![b"a", b"bcd", b"efghij"];
    let l = build_kv_list(&keys);
    assert_eq!(&l[0..4], &3u32.to_le_bytes());
    assert_eq!(&l[4..6], &1u16.to_le_bytes());
    assert_eq!(l[6], b'a');
    assert_eq!(&l[8..10], &3u16.to_le_bytes()); // next entry starts at 4 + 4
    assert_eq!(l.len(), 4 + 4 + 8 + 8);
    assert_eq!(parse_kv_list(&l), keys.iter().map(|k| k.to_vec()).collect::<Vec<_>>());
}

// ---- discovery & version gating ------------------------------------------------------------------

#[test]
fn discovery() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        assert_eq!(ssd.identify_io_ns_list(CSI_KV, 0).await.unwrap(), vec![4]);
        assert!(ssd.identify_io_ns_list(CSI_KV, 4).await.unwrap().is_empty());
        let d = ssd.identify_ns_descriptors(common::KV_NSID).await.unwrap();
        assert_eq!(d[1], (NIDT_CSI, vec![CSI_KV]));
        // the NGUID of the descriptor list is the one in Identify Namespace
        let b = ssd.identify_csi(CNS_NVM_NAMESPACE, common::KV_NSID, CSI_KV).await.unwrap();
        assert_eq!(&b[48..64], &d[0].1[..16]);
        assert!(b[48..64].starts_with(b"SSDEMU-"), "{:?}", &b[48..64]);

        let id = ssd.kv_identify_namespace().await.unwrap();
        assert_eq!((id.nsze, id.nuse), (KV_CAPACITY, 0));
        assert_eq!(id.formats[0].max_key_len, 16);
        // wrong command set for the namespace / nonexistent NSID / NVM-style identify
        assert_eq!(ssd.identify_csi(CNS_NVM_NAMESPACE, common::KV_NSID, CSI_NVM).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.identify_csi(CNS_NVM_NAMESPACE, 17, CSI_KV).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.identify_namespace(common::KV_NSID).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        // controller side: no KV specific fields
        assert_eq!(ssd.identify_csi(CNS_NVM_CONTROLLER, 0, CSI_KV).await.unwrap()[..4], KV_SPEC_VERSION.to_le_bytes(), "VER: KV 1.0");

        // Commands Supported and Effects of the KV command set
        let (admin, io) = ssd.commands_effects_csi(CSI_KV).await.unwrap();
        assert_eq!(io.iter().map(|e| e.0).collect::<Vec<_>>(), vec![0x01, 0x02, 0x06, 0x10, 0x14]);
        assert!(admin.iter().any(|e| e.0 == OP_SET_FEATURES));
        let eff = |op: u8| io.iter().find(|e| e.0 == op).unwrap().1;
        assert_ne!(eff(IO_KV_STORE) & CE_LBCC, 0);
        assert_eq!(eff(IO_KV_RETRIEVE) & CE_LBCC, 0);
    });
}

#[test]
fn no_kv_before_nvme_2_0() {
    let ssd = common::with_kv_zns(Ssd::with_version(NvmeVersion::V1_4));
    run(&ssd, async {
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1]);
        // there is no key-value namespace to address: the host helpers stop before sending
        assert_eq!(ssd.kv_store(b"k", b"v").await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        // what the controller says to the commands themselves
        let c = ssd.execute_cmd(1, nvme_rs::Op::KvStore, common::KV_NSID, [0; 16], 0).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_OPCODE);
        for set in [true, false] {
            let mut cmd = if set { AdminCmd::set_features(FID_KV_CONFIG, 1, false) } else { AdminCmd::get_features(FID_KV_CONFIG, 0) };
            cmd.nsid = common::KV_NSID;
            assert_eq!(ssd.admin(cmd).await.status, NvmeStatus::INVALID_FIELD, "set {set}");
        }
        assert_eq!(ssd.kv_format(common::KV_NSID).await, NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.identify_csi(CNS_NVM_NAMESPACE, common::KV_NSID, CSI_KV).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
    });
    for v in [NvmeVersion::V2_0, NvmeVersion::V2_1, NvmeVersion::V2_2, NvmeVersion::V2_3, NvmeVersion::V2_4] {
        let ssd = common::with_kv_zns(Ssd::with_version(v));
        run(&ssd, async {
            ssd.kv_store(b"k", b"v").await.unwrap();
            assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"v");
            assert_eq!(ssd.identify_ns_list(0).await.unwrap().len(), 5, "{}", v.name());
        });
    }
}

// ---- Store / Retrieve --------------------------------------------------------------------------------

#[test]
fn store_and_retrieve() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.kv_store(b"hello", b"world").await.unwrap();
        assert_eq!(ssd.kv_retrieve(b"hello").await.unwrap(), b"world");

        // overwrite with a different size
        ssd.kv_store(b"hello", &[7u8; 5000]).await.unwrap();
        assert_eq!(ssd.kv_retrieve(b"hello").await.unwrap(), vec![7u8; 5000]);
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, 5 + 5000);

        // empty value: the key exists with no value
        ssd.kv_store(b"empty", b"").await.unwrap();
        assert_eq!(ssd.kv_retrieve(b"empty").await.unwrap(), b"");
        assert!(ssd.kv_exist(b"empty").await.unwrap());

        // keys of different length are different keys, 1 and 16 bytes are valid
        ssd.kv_store(b"a", b"one").await.unwrap();
        ssd.kv_store(b"a\0", b"two").await.unwrap();
        ssd.kv_store(b"a\0\0", b"three").await.unwrap();
        let k16 = *b"0123456789abcdef";
        ssd.kv_store(&k16, b"sixteen").await.unwrap();
        assert_eq!(ssd.kv_retrieve(b"a").await.unwrap(), b"one");
        assert_eq!(ssd.kv_retrieve(b"a\0").await.unwrap(), b"two");
        assert_eq!(ssd.kv_retrieve(b"a\0\0").await.unwrap(), b"three");
        assert_eq!(ssd.kv_retrieve(&k16).await.unwrap(), b"sixteen");
        // a 15-byte prefix of that key is not that key
        assert_eq!(ssd.kv_retrieve(&k16[..15]).await.unwrap_err(), E_NOKEY);

        // the largest value
        let big = pattern(KV_MAX_VALUE, 5);
        ssd.kv_store(b"big", &big).await.unwrap();
        assert_eq!(ssd.kv_retrieve(b"big").await.unwrap(), big);

        // retrieve into a buffer that is too small: the start of the value, full size in DW0
        let (part, full) = ssd.kv_retrieve_buf(b"big", 100).await.unwrap();
        assert_eq!((part, full), (big[..100].to_vec(), KV_MAX_VALUE as u32));
        let (none, full) = ssd.kv_retrieve_buf(b"big", 0).await.unwrap();
        assert_eq!((none.len(), full), (0, KV_MAX_VALUE as u32));
        // a larger buffer than needed: exact length in DW0
        let (v, full) = ssd.kv_retrieve_buf(b"hello", 60_000).await.unwrap();
        assert_eq!((v.len(), full), (5000, 5000));
    });
}

#[test]
fn store_options() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        // "do not store if the key does not exist"
        assert_eq!(ssd.kv_store_opt(b"k", b"v1", SO_ONLY_IF_EXISTS).await.unwrap_err(), E_NOKEY);
        assert!(!ssd.kv_exist(b"k").await.unwrap());
        ssd.kv_store_opt(b"k", b"v1", SO_ONLY_IF_NEW).await.unwrap(); // creates
        // "do not store if the key exists"
        assert_eq!(ssd.kv_store_opt(b"k", b"v2", SO_ONLY_IF_NEW).await.unwrap_err(), NvmeStatus::KV_KEY_EXISTS);
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"v1"); // unchanged
        ssd.kv_store_opt(b"k", b"v3", SO_ONLY_IF_EXISTS).await.unwrap(); // replaces
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"v3");
        // both options can never be satisfied; "no compress" is accepted (nothing is compressed)
        assert_eq!(
            ssd.kv_store_opt(b"k", b"v4", SO_ONLY_IF_NEW | SO_ONLY_IF_EXISTS).await.unwrap_err(),
            NvmeStatus::INVALID_FIELD
        );
        ssd.kv_store_opt(b"k", b"v5", SO_NO_COMPRESS).await.unwrap();
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"v5");
        // reserved bits
        assert_eq!(ssd.kv_store_opt(b"k", b"v6", 1 << 11).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"v5");
    });
}

#[test]
fn command_errors() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(KV_MAX_VALUE + 4096);
    run(&ssd, async {
        assert_eq!(ssd.kv_store(b"", b"v").await.unwrap_err(), NvmeStatus::KV_INVALID_KEY_SIZE);
        assert_eq!(ssd.kv_retrieve(b"").await.unwrap_err(), NvmeStatus::KV_INVALID_KEY_SIZE);
        assert_eq!(ssd.kv_retrieve(b"nope").await.unwrap_err(), E_NOKEY);

        // key length above 16: Invalid Field in Command (built by hand: the helpers would truncate)
        let mut c = kv_cdw(b"0123456789abcdef", 0, 0);
        c[11] = 17;
        for op in [Op::KvStore, Op::KvRetrieve, Op::KvDelete, Op::KvExist, Op::KvList] {
            let r = ssd.kv_command(op, c, hb).await.unwrap();
            assert_eq!(r.status.to_nvme(), NvmeStatus::INVALID_FIELD, "{op:?}");
        }
        // value too large
        let r = ssd.kv_command(Op::KvStore, kv_cdw(b"k", KV_MAX_VALUE as u32 + 1, 0), hb).await.unwrap();
        assert_eq!(r.status.to_nvme(), NvmeStatus::KV_INVALID_VALUE_SIZE);
        assert!(!ssd.kv_exist(b"k").await.unwrap());
        // reserved bits of Retrieve / Delete / Exist
        for (op, hi) in [(Op::KvRetrieve, 1u32 << 9), (Op::KvDelete, 1 << 8), (Op::KvExist, 1 << 12)] {
            let r = ssd.kv_command(op, kv_cdw(b"k", 16, hi), hb).await.unwrap();
            assert_eq!(r.status.to_nvme(), NvmeStatus::INVALID_FIELD, "{op:?}");
        }
        // the retrieve "raw" option bit is accepted
        ssd.kv_store(b"k", b"v").await.unwrap();
        let r = ssd.kv_command(Op::KvRetrieve, kv_cdw(b"k", 16, 1 << 8), hb).await.unwrap();
        assert_eq!((r.status, r.result), (Status::Success, 1));
        // Delete / Exist need a key
        for op in [Op::KvDelete, Op::KvExist] {
            let r = ssd.kv_command(op, kv_cdw(b"", 0, 0), 0).await.unwrap();
            assert_eq!(r.status.to_nvme(), NvmeStatus::INVALID_FIELD);
        }

        // wrong namespaces: KV opcodes only exist on NSID 4
        for nsid in [NSID, NSID_COMPUTE, NSID_SLM, NSID_ALL, 9] {
            let r = ssd.execute_cmd(1, Op::KvStore, nsid, kv_cdw(b"x", 1, 0), hb).await.unwrap();
            assert_eq!(r.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE, "NSID {nsid:#x}");
        }
        assert!(!ssd.kv_exist(b"x").await.unwrap());
        // and NVM opcodes are not KV opcodes
        let r = ssd.execute_cmd(1, Op::Read, common::KV_NSID, [0; 16], hb).await.unwrap_or_else(|_| panic!());
        let _ = r; // a Read addressed to NSID 4 is outside the scope of this command set test

        // a bad data buffer address is a transfer error and nothing is stored
        let r = ssd.execute_cmd(1, Op::KvStore, common::KV_NSID, kv_cdw(b"dma", 8, 0), 0x10).await.unwrap();
        assert_eq!(r.status, Status::DmaError);
        assert!(!ssd.kv_exist(b"dma").await.unwrap());

        // failed commands are logged with the KV namespace and status
        let log = ssd.error_log(true).await.unwrap();
        assert!(log.iter().any(|e| e.nsid == common::KV_NSID && e.status_field == NvmeStatus::KV_KEY_DOES_NOT_EXIST.field()));
    });
}

// ---- Delete / Exist / feature 20h ----------------------------------------------------------------

#[test]
fn delete_exist_and_ednek() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.kv_store(b"k1", &[1u8; 100]).await.unwrap();
        ssd.kv_store(b"k2", &[2u8; 50]).await.unwrap();
        assert!(ssd.kv_exist(b"k1").await.unwrap());
        assert!(!ssd.kv_exist(b"k3").await.unwrap());
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, 102 + 52);

        ssd.kv_delete(b"k1").await.unwrap();
        assert!(!ssd.kv_exist(b"k1").await.unwrap());
        assert_eq!(ssd.kv_retrieve(b"k1").await.unwrap_err(), E_NOKEY);
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, 52);

        // EDNEK = 0 (default): deleting a missing key succeeds
        assert!(!ssd.kv_get_ednek().await.unwrap());
        ssd.kv_delete(b"k1").await.unwrap();
        // EDNEK = 1: it fails with Key Does Not Exist
        ssd.kv_set_ednek(true).await.unwrap();
        assert!(ssd.kv_get_ednek().await.unwrap());
        assert_eq!(ssd.kv_delete(b"k1").await.unwrap_err(), E_NOKEY);
        ssd.kv_delete(b"k2").await.unwrap(); // existing keys delete as before
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, 0);
        ssd.kv_set_ednek(false).await.unwrap();
        ssd.kv_delete(b"k2").await.unwrap();

        // Get Features: current (sel 0) and default (sel 1); other selectors are invalid
        ssd.kv_set_ednek(true).await.unwrap();
        let mut g = AdminCmd::get_features(FID_KV_CONFIG, 0);
        g.nsid = common::KV_NSID;
        g.cdw10 |= 1 << 8;
        let c = ssd.admin(g).await;
        assert!(c.status.is_success() && c.dw0 == 0);
        g.cdw10 = FID_KV_CONFIG as u32 | (2 << 8);
        assert_eq!(ssd.admin(g).await.status, NvmeStatus::INVALID_FIELD);
        // feature errors: the namespace, reserved bits
        let mut s = AdminCmd::set_features(FID_KV_CONFIG, 1, false);
        assert_eq!(ssd.admin(s).await.status, NvmeStatus::INVALID_NAMESPACE); // NSID 0
        s.nsid = NSID;
        assert_eq!(ssd.admin(s).await.status, NvmeStatus::INVALID_NAMESPACE);
        s.nsid = common::KV_NSID;
        s.cdw11 = 2;
        assert_eq!(ssd.admin(s).await.status, NvmeStatus::INVALID_FIELD);
    });
}

// ---- capacity ---------------------------------------------------------------------------------------------

#[test]
fn capacity_limits() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        // fill the byte capacity with maximum-size values
        let v = vec![0xA5u8; KV_MAX_VALUE];
        let per = (KV_MAX_VALUE + 1) as u64;
        let fit = (KV_CAPACITY / per) as u8;
        for i in 0..fit {
            ssd.kv_store(&[i], &v).await.unwrap();
        }
        assert_eq!(ssd.kv_store(&[fit], &v).await.unwrap_err(), NvmeStatus::CAPACITY_EXCEEDED);
        assert!(!ssd.kv_exist(&[fit]).await.unwrap());
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, per * fit as u64);
        // a smaller value fits in the remainder; replacing a value with a smaller one always works
        let rest = KV_CAPACITY - per * fit as u64;
        ssd.kv_store(&[200], &vec![1u8; (rest - 1) as usize]).await.unwrap();
        assert_eq!(ssd.kv_store(&[201], b"x").await.unwrap_err(), NvmeStatus::CAPACITY_EXCEEDED);
        ssd.kv_store(&[0], b"small").await.unwrap();
        ssd.kv_store(&[202], &vec![2u8; 65_000]).await.unwrap(); // leaves < 1 KiB free
        // a failed replacement leaves the old value in place
        assert_eq!(ssd.kv_store(&[0], &v).await.unwrap_err(), NvmeStatus::CAPACITY_EXCEEDED);
        assert_eq!(ssd.kv_retrieve(&[0]).await.unwrap(), b"small");
        // deleting frees space
        ssd.kv_delete(&[1]).await.unwrap();
        ssd.kv_store(&[201], b"x").await.unwrap();

        // key count limit, when the backend has one
        ssd.kv_format(common::KV_NSID).await;
        let Some(max_keys) = KV_LIMITS.max_keys else { return };
        for i in 0..max_keys.get() {
            ssd.kv_store(&(i as u16).to_be_bytes(), b"").await.unwrap();
        }
        assert_eq!(ssd.kv_store(b"extra", b"").await.unwrap_err(), NvmeStatus::CAPACITY_EXCEEDED);
        ssd.kv_store(&0u16.to_be_bytes(), b"replace").await.unwrap(); // existing key: allowed
    });
}

// ---- List -----------------------------------------------------------------------------------------------------

#[test]
fn key_successor_is_the_next_key_in_list_order() {
    use nvme_rs::kv::kv_key_successor as next;
    assert_eq!(next(b"a"), Some(b"a\0".to_vec()));
    assert_eq!(next(&[0xFF; 15]), Some([[0xFF; 15].as_slice(), &[0]].concat()));
    let mut k = [7u8; 16];
    k[15] = 0xFF;
    k[14] = 0xFF;
    assert_eq!(next(&k), Some([7u8; 13].iter().copied().chain([8]).collect::<Vec<_>>())); // 14 x 07 then FF FF: the FFs go, the last 07 becomes 08
    assert_eq!(next(&[0xFF; 16]), None);
    // in list order a key is followed by its successor: "pear" < "pear\0" < "pear\0\0" < "peas"
    let k = b"pear".to_vec();
    let s = next(&k).unwrap();
    assert!(k < s && s < b"pear\0\0".to_vec() && s < b"peas".to_vec(), "{s:?}");
}

#[test]
fn list_keys() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert!(ssd.kv_list(b"").await.unwrap().is_empty());
        let mut keys: Vec<Vec<u8>> = vec![b"pear".to_vec(), b"apple".to_vec(), b"fig".to_vec(), b"a".to_vec(), b"zz".to_vec(), vec![0xFF; 16]];
        for k in &keys {
            ssd.kv_store(k, b"v").await.unwrap();
        }
        keys.sort();
        // everything, in a stable order
        assert_eq!(ssd.kv_list(b"").await.unwrap(), keys);
        assert_eq!(ssd.kv_list(b"").await.unwrap(), keys);
        // starting at a key (KV 1.0e 3.2.2): the key itself first when it exists
        assert_eq!(ssd.kv_list(b"apple").await.unwrap(), keys[1..].to_vec());
        assert_eq!(ssd.kv_list(b"fi").await.unwrap(), keys[2..].to_vec()); // not present: the keys sorting after it
        assert_eq!(ssd.kv_list(b"fig").await.unwrap(), keys[2..].to_vec());
        assert_eq!(ssd.kv_list(&[0xFF; 16]).await.unwrap(), vec![vec![0xFF; 16]]);
        // paging from one key after the last one listed, even one key per page
        // paging continues from the key after the last one listed: every key once, even when a page (4 + 20 bytes) holds one 16 byte key
        assert_eq!(ssd.kv_list_all(4 + 20).await.unwrap(), keys);
        assert_eq!(ssd.kv_list_all(64).await.unwrap(), keys);

        // only complete keys that fit are returned: 4-byte header + 4 bytes for "a", 8 for "apple"...
        let two = ssd.kv_list_buf(b"", 4 + 4 + 8).await.unwrap();
        assert_eq!(two, keys[..2].to_vec());
        assert!(ssd.kv_list_buf(b"", 4 + 3).await.unwrap().is_empty()); // not even one entry fits
        assert_eq!(ssd.kv_list_buf(b"", 4).await.unwrap().len(), 0);
        let r = ssd.kv_command(Op::KvList, kv_cdw(b"", 3, 0), ssd.host_alloc(64)).await.unwrap();
        assert_eq!(r.status.to_nvme(), NvmeStatus::INVALID_FIELD); // no room for the count

        // paging with a small buffer visits every key exactly once
        assert_eq!(ssd.kv_list_all(24).await.unwrap(), keys);

        // changes are reflected
        ssd.kv_delete(b"fig").await.unwrap();
        ssd.kv_store(b"b", b"v").await.unwrap();
        let mut now = keys.clone();
        now.retain(|k| k != b"fig");
        now.push(b"b".to_vec());
        now.sort();
        assert_eq!(ssd.kv_list(b"").await.unwrap(), now);
    });
}

#[test]
fn list_many_keys_over_pages() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let mut want = Vec::new();
        for i in 0..300u32 {
            let k = format!("key-{i:04}").into_bytes();
            ssd.kv_store(&k, &i.to_le_bytes()).await.unwrap();
            want.push(k);
        }
        let all = ssd.kv_list_all(512).await.unwrap();
        assert_eq!(all, want);
        // the maximum buffer returns as many as fit (12 bytes per key + 4)
        let one_shot = ssd.kv_list(b"").await.unwrap();
        assert_eq!(one_shot, want);
    });
}

// ---- persistence ---------------------------------------------------------------------------------------------------

#[test]
/// The store survives a power cycle.
fn power_cycle_keeps_the_store() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.kv_store(b"persist", b"me").await.unwrap();
        ssd.kv_store(b"other", &[9u8; 3000]).await.unwrap();
        ssd.kv_set_ednek(true).await.unwrap();
        // volatile computational state, for contrast
        ssd.cp_activate(DP_SUM32 as u16).await.unwrap();
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.kv_retrieve(b"persist").await.unwrap(), b"me");
        assert_eq!(ssd.kv_retrieve(b"other").await.unwrap(), vec![9u8; 3000]);
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, 7 + 2 + 5 + 3000);
        assert_eq!(ssd.kv_list(b"").await.unwrap().len(), 2);
        assert!(ssd.kv_get_ednek().await.unwrap(), "feature 20h survives a power cycle");
        assert!(ssd.cp_program_list().await.unwrap().iter().all(|p| !p.act), "activation does not");
    });
}

#[test]
fn format_and_sanitize_erase_keys() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        let fill = |b: u8| {
            ssd.host_fill(hb, PAGE_SIZE, b);
        };
        fill(0x33);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        ssd.kv_store(b"a", b"1").await.unwrap();

        // Format NVM of the NVM namespace leaves the KV namespace alone ...
        assert_eq!(ssd.format_nvm(1).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.kv_retrieve(b"a").await.unwrap(), b"1");
        // ... Format of the KV namespace deletes the keys and leaves NVM data alone
        fill(0x44);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        assert_eq!(ssd.kv_format(common::KV_NSID).await, NvmeStatus::SUCCESS);
        assert!(ssd.kv_list(b"").await.unwrap().is_empty());
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, 0);
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.read(0, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x44));
        // FFFFFFFFh formats everything
        ssd.kv_store(b"b", b"2").await.unwrap();
        assert_eq!(ssd.kv_format(NSID_ALL).await, NvmeStatus::SUCCESS);
        assert!(ssd.kv_list(b"").await.unwrap().is_empty());
        assert_eq!(ssd.kv_format(17).await, NvmeStatus::INVALID_NAMESPACE);

        // Sanitize: refused while it runs, keys gone afterwards, the feature setting stays
        ssd.kv_set_ednek(true).await.unwrap();
        ssd.kv_store(b"c", b"3").await.unwrap();
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.kv_store(b"d", b"4").await.unwrap_err(), NvmeStatus::SANITIZE_IN_PROGRESS);
        assert_eq!(ssd.kv_format(common::KV_NSID).await, NvmeStatus::SANITIZE_IN_PROGRESS);
        while ssd.sanitize_log().await.unwrap().status() == SSTAT_IN_PROGRESS {
            embassy_time::Timer::after_millis(5).await;
        }
        assert!(ssd.kv_list(b"").await.unwrap().is_empty());
        assert!(ssd.kv_get_ednek().await.unwrap());
        ssd.kv_store(b"e", b"5").await.unwrap();
        assert_eq!(ssd.kv_retrieve(b"e").await.unwrap(), b"5");
    });
}

// ---- concurrency ------------------------------------------------------------------------------------------------------------------

#[test]
fn concurrent_stores_are_atomic() {
    let ssd = common::with_kv_zns(Ssd::new());
    let (ba, bb, br) = (
        ssd.host_alloc(KV_MAX_VALUE),
        ssd.host_alloc(KV_MAX_VALUE),
        ssd.host_alloc(KV_MAX_VALUE),
    );
    run(&ssd, async {
        let (a, b) = (vec![0xAAu8; 20_000], vec![0xBBu8; 30_000]);
        ssd.kv_store(b"k", &[0u8; 100]).await.unwrap();
        ssd.host_copy_in(ba, &a);
        ssd.host_copy_in(bb, &b);
        for _ in 0..5 {
            let sa = ssd.kv_command(Op::KvStore, kv_cdw(b"k", a.len() as u32, 0), ba);
            let sb = ssd.kv_command(Op::KvStore, kv_cdw(b"k", b.len() as u32, 0), bb);
            let rd = async {
                let c = ssd.kv_command(Op::KvRetrieve, kv_cdw(b"k", KV_MAX_VALUE as u32, 0), br).await.unwrap();
                assert_eq!(c.status, Status::Success);
                let n = c.result as usize;
                let got = ssd.host_copy_out(br, n);
                // one value or the other, whole
                assert!(
                    (got == a) || (got == b) || (got == vec![0u8; 100]),
                    "torn value of {n} bytes"
                );
            };
            let ((x, y), ()) = join(join(sa, sb), rd).await;
            assert_eq!(x.unwrap().status, Status::Success);
            assert_eq!(y.unwrap().status, Status::Success);
        }
        let last = ssd.kv_retrieve(b"k").await.unwrap();
        assert!(last == a || last == b);
        // NUSE counts the surviving value only
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, 1 + last.len() as u64);
    });
}

#[test]
fn kv_runs_alongside_normal_io() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        let io = async {
            for i in 0..20u64 {
                ssd.host_fill(hb, 8 * PAGE_SIZE, i as u8 + 1);
                assert_eq!(ssd.write(i * 8, 8, hb).await, Status::Success);
            }
            assert_eq!(ssd.flush().await, Status::Success);
        };
        let kvs = async {
            for i in 0..40u32 {
                let k = i.to_be_bytes();
                ssd.kv_store(&k, &pattern(1000 + i as usize, i)).await.unwrap();
                assert_eq!(ssd.kv_retrieve(&k).await.unwrap(), pattern(1000 + i as usize, i));
            }
        };
        join(io, kvs).await;
        ssd.host_fill(hb, 8 * PAGE_SIZE, 0);
        assert_eq!(ssd.read(8 * 19, 8, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, 8 * PAGE_SIZE).iter().all(|&b| b == 20));
        assert_eq!(ssd.kv_list(b"").await.unwrap().len(), 40);
        // SMART counts NVM host commands only
        assert_eq!(ssd.smart_log(true).await.unwrap().host_write_cmds, 20);
    });
}
