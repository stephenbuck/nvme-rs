//! Sanitize Namespace (Base 2.3 section 5.2.23; features `sanitize` and `crypto-erase`).
//!
//! Run:  cargo test --release --features sim --test sanitize_ns_tests
#![cfg(all(feature = "sanitize", feature = "crypto-erase"))]

use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::{AdminCmd, Ssd, Status};

mod common;
use common::run;

fn san_ns(nsid: u32, sanact: u32) -> AdminCmd {
    AdminCmd { opcode: OP_SANITIZE_NS, nsid, cdw10: sanact, ..Default::default() }
}

/// The Sanitize Status log for namespace `nsid` as the sanitization target.
async fn ns_log(ssd: &Ssd, nsid: u32) -> SanitizeLog {
    let buf = ssd.host_alloc(512);
    let c = ssd.admin(AdminCmd::get_log_page(LID_SANITIZE, nsid, buf, 512, true, 0)).await;
    assert!(c.status.is_success(), "{:?}", c.status);
    parse_sanitize_log(&ssd.host_copy_out(buf, 512))
}

#[test]
fn a_namespace_sanitize_erases_one_namespace_and_reports_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let buf = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(buf, PAGE_SIZE, 0x5A);
        assert_eq!(ssd.write(3, 1, buf).await, Status::Success);
        ssd.kv_store(b"key", b"value").await.unwrap();
        // the NVM namespace is erased; the key-value namespace keeps its key
        assert_eq!(ssd.admin(san_ns(NSID, u32::from(SANACT_CRYPTO_ERASE))).await.status, NvmeStatus::SUCCESS);
        assert_eq!(ssd.read(3, 1, buf).await, Status::Success);
        assert!(ssd.host_copy_out(buf, PAGE_SIZE).iter().all(|&b| b == 0));
        assert_eq!(ssd.kv_retrieve(b"key").await.unwrap(), b"value");
        // the log for that namespace: completed, Namespace Data Erased, its NSID and CDW10; one at a time
        let l = ns_log(&ssd, NSID).await;
        assert_eq!((l.stnsid, l.mnsoip, l.scdw10, l.sprog), (NSID, 1, u32::from(SANACT_CRYPTO_ERASE), 0xFFFF));
        assert_eq!(l.sstat & 7, SSTAT_COMPLETED);
        assert_ne!(l.sstat & SSTAT_NDE, 0);
        // a write clears NDE
        assert_eq!(ssd.write(0, 1, buf).await, Status::Success);
        assert_eq!(ns_log(&ssd, NSID).await.sstat & SSTAT_NDE, 0);
        // the key-value namespace on its own
        assert_eq!(ssd.admin(san_ns(nvme_rs::ns::FACTORY_KV_NSID, 4)).await.status, NvmeStatus::SUCCESS);
        assert_eq!(ssd.kv_exist(b"key").await, Ok(false));
        assert_eq!(ns_log(&ssd, nvme_rs::ns::FACTORY_KV_NSID).await.stnsid, nvme_rs::ns::FACTORY_KV_NSID);
        // the memory namespace is zeroed
        ssd.slm_write(0, &[7; 16]).await.unwrap();
        assert_eq!(ssd.admin(san_ns(NSID_SLM, 4)).await.status, NvmeStatus::SUCCESS);
        assert_eq!(ssd.slm_read(0, 16).await.unwrap(), vec![0; 16]);
        // the subsystem view (NSID FFFFFFFFh) names no target
        assert_eq!(ssd.sanitize_log().await.unwrap().stnsid, 0);
    });
}

#[test]
fn sanitize_namespace_refuses_what_it_should() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for nsid in [0, NSID_ALL, 0x7777] {
            assert_eq!(ssd.admin(san_ns(nsid, 4)).await.status, NvmeStatus::INVALID_NAMESPACE, "{nsid:#x}");
        }
        // Block Erase and Overwrite are not namespace sanitize types; no media verification (NVERS = 0)
        for a in [2, 3, 5, 0] {
            assert_eq!(ssd.admin(san_ns(NSID, a)).await.status, NvmeStatus::INVALID_FIELD, "SANACT {a}");
        }
        // Exit Failure Mode: nothing ever fails
        assert_eq!(ssd.admin(san_ns(NSID, 1)).await.status, NvmeStatus::SUCCESS);
        // Commands Supported and Effects: 8Ch supported, changes logical block content
        let e = ssd.get_log_page(LID_CMD_EFFECTS, 4096, true).await.unwrap();
        let w = u32::from_le_bytes(e[OP_SANITIZE_NS as usize * 4..][..4].try_into().unwrap());
        assert_eq!(w & 3, 3);
    });
}

/// The Sanitize Namespace Status List (7Fh): the completed list holds the sanitized namespace until it is written; nothing is ever in
/// progress; GENCTR counts the changes.
#[test]
fn the_status_list_reports_the_completed_namespace() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let list = |nlt: u32| {
            let ssd = &ssd;
            async move {
                let buf = ssd.host_alloc(4096);
                let mut c = AdminCmd::get_log_page(LID_SANITIZE_NS_LIST, NSID_ALL, buf, 4096, true, 0);
                c.cdw10 |= nlt << 8;
                assert!(ssd.admin(c).await.status.is_success());
                let b = ssd.host_copy_out(buf, 20);
                let n = u64::from_le_bytes(b[8..16].try_into().unwrap());
                (u64::from_le_bytes(b[0..8].try_into().unwrap()), (n > 0).then(|| u32::from_le_bytes(b[16..20].try_into().unwrap())), n)
            }
        };
        assert_eq!(list(1).await, (0, None, 0));
        assert_eq!(ssd.admin(san_ns(NSID, u32::from(SANACT_CRYPTO_ERASE))).await.status, NvmeStatus::SUCCESS);
        assert_eq!(list(1).await, (1, Some(NSID), 1));
        assert_eq!(list(0).await, (1, None, 0), "in progress: never");
        let buf = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(0, 1, buf).await, Status::Success);
        assert_eq!(list(1).await, (2, None, 0), "a write ends Namespace Data Erased");
    });
}
