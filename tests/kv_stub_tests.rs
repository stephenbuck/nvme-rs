//! The key-value namespace with the stub backend (`kv-stub`): it exists and identifies, but every command answers Namespace Not Ready (a
//! host may retry), and the stub's limits are the command set's ceilings.  (With a redb backend this file is empty.)
//!
//! Run:  cargo test --release --features sim,kv-stub --test kv_stub_tests
#![cfg(feature = "kv-stub")]

use nvme_rs::config::*;
use nvme_rs::kv::*;
use nvme_rs::nvme::*;
use nvme_rs::Ssd;

mod common;
use common::run;

#[test]
fn every_command_answers_not_ready() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert!(KV_BACKEND.starts_with("stub"), "{KV_BACKEND}");
        assert_eq!(KV_LIMITS, KvLimits { max_key_len: KV_MAX_KEY_LEN, max_value_len: KV_MAX_VALUE, max_keys: None });
        let id = ssd.kv_identify_namespace().await.unwrap();
        assert_eq!((id.nsze, id.nuse), (KV_CAPACITY, 0));
        assert_eq!(id.formats, vec![kv_format0()]);
        let nr = NvmeStatus::NAMESPACE_NOT_READY;
        assert!(!nr.dnr, "the host may retry");
        assert_eq!(ssd.kv_store(b"k", b"v").await, Err(nr));
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap_err(), nr);
        assert_eq!(ssd.kv_exist(b"k").await.unwrap_err(), nr);
        assert_eq!(ssd.kv_delete(b"k").await.unwrap_err(), nr);
        assert_eq!(ssd.kv_list(b"").await.unwrap_err(), nr);
        assert_eq!(ssd.kv_set_ednek(true).await, Err(nr));
        // Format and Sanitize have nothing to erase: they succeed (a Format of every namespace is not held up by the stub)
        assert!(ssd.admin(AdminCmd::format_nvm(NSID_ALL, 0, 0)).await.status.is_success());
        // the namespace itself is managed as usual
        assert_eq!(ssd.ns_delete(common::KV_NSID).await, Ok(()));
        // creating it works without a store: the new namespace answers Not Ready like the first
        assert_eq!(ssd.ns_create_kv(4096).await, Ok(common::KV_NSID));
        assert_eq!(ssd.kv_store(b"k", b"v").await, Err(nr));
    });
}
