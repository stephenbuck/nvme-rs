//! Namespace Write Protection (feature `nswp`, FID 84h).
//!
//! Run:  cargo test --release --features sim --test nswp_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nswp::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{AdminCmd, Op, Ssd, Status};

const PROT: Status = Status::Other(NvmeStatus::NAMESPACE_WRITE_PROTECTED);

mod common;
use common::run;

async fn put(ssd: &Ssd, nsid: u32, lba: u64, byte: u8) -> Status {
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(hb, PAGE_SIZE, byte);
    ssd.write_ns(nsid, lba, 1, hb).await
}

async fn idraw(ssd: &Ssd, cns: u8, nsid: u32) -> Vec<u8> {
    let buf = ssd.host_alloc(PAGE_SIZE);
    assert!(ssd.admin(AdminCmd::identify(cns, nsid, buf)).await.status.is_success());
    ssd.host_copy_out(buf, PAGE_SIZE)
}

/// Delete the default namespace and create attached namespaces of `sizes` blocks.
async fn carve(ssd: &Ssd, sizes: &[u64]) -> Vec<u32> {
    ssd.ns_delete(NSID).await.unwrap();
    let mut v = Vec::new();
    for &s in sizes {
        let n = ssd.ns_create(s).await.unwrap();
        ssd.ns_attach(n).await.unwrap();
        v.push(n);
    }
    v
}

async fn get(ssd: &Ssd, nsid: u32, lba: u64) -> Result<u8, Status> {
    let hb = ssd.host_alloc(PAGE_SIZE);
    match ssd.read_ns(nsid, lba, 1, hb).await {
        Status::Success => Ok(ssd.host_copy_out(hb, PAGE_SIZE)[0]),
        s => Err(s),
    }
}

#[test]
fn identify_advertises_the_feature_and_reports_the_state() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let id = idraw(&ssd, CNS_CONTROLLER, 0).await;
        assert_eq!(id[531], NWPC_VALUE);
        let ns = idraw(&ssd, CNS_NAMESPACE, NSID).await;
        assert_eq!(ns[99] & 1, 0, "not protected");
        assert_eq!(ssd.ns_set_write_protect(NSID, WP_PROTECT).await, NvmeStatus::SUCCESS);
        let ns = idraw(&ssd, CNS_NAMESPACE, NSID).await;
        assert_eq!(ns[99] & 1, 1, "NSATTR bit 0");
        assert_eq!(ssd.ns_set_write_protect(NSID, WP_NONE).await, NvmeStatus::SUCCESS);
        assert_eq!(idraw(&ssd, CNS_NAMESPACE, NSID).await[99] & 1, 0);
    });
}

#[test]
fn writes_are_refused_reads_are_not() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(put(&ssd, NSID, 5, 0x11).await, Status::Success);
        assert_eq!(ssd.ns_set_write_protect(NSID, WP_PROTECT).await, NvmeStatus::SUCCESS);
        assert_eq!(put(&ssd, NSID, 5, 0x22).await, PROT);
        assert_eq!(get(&ssd, NSID, 5).await, Ok(0x11), "data untouched");
        let hb = ssd.host_alloc(PAGE_SIZE);
        for op in [Op::Trim, Op::WriteZeroes, Op::WriteUncorrectable] {
            assert_eq!(ssd.execute_ns(op, NSID, 5, 1, hb).await, PROT, "{op:?}");
        }
        assert_eq!(ssd.execute_ns(Op::Flush, NSID, 0, 0, hb).await, Status::Success, "flush is not a write");
        assert_eq!(get(&ssd, NSID, 5).await, Ok(0x11));
        assert_eq!(ssd.nswp_denied(), 4);
        assert_eq!(ssd.ns_set_write_protect(NSID, WP_NONE).await, NvmeStatus::SUCCESS);
        assert_eq!(put(&ssd, NSID, 5, 0x33).await, Status::Success);
        assert_eq!(get(&ssd, NSID, 5).await, Ok(0x33));
    });
}

#[test]
fn protection_is_per_namespace() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let v = carve(&ssd, &[64, 64]).await;
        let (n, m) = (v[0], v[1]);
        assert_eq!(ssd.ns_set_write_protect(n, WP_PROTECT).await, NvmeStatus::SUCCESS);
        assert_eq!(put(&ssd, n, 0, 1).await, PROT);
        assert_eq!(put(&ssd, m, 0, 1).await, Status::Success);
        assert_eq!(ssd.ns_get_write_protect(n).await, Ok(WP_PROTECT));
        assert_eq!(ssd.ns_get_write_protect(m).await, Ok(WP_NONE));
    });
}

#[test]
fn argument_checks() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.ns_set_write_protect(NSID, 4).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.ns_set_write_protect(NSID_ALL, 1).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.ns_set_write_protect(0, 1).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.ns_set_write_protect(77, 1).await, NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.ns_get_write_protect(NSID_ALL).await, Err(NvmeStatus::INVALID_FIELD));
        // selects: 1 default, 3 capabilities
        let mut g = AdminCmd::get_features(FID_NS_WRITE_PROTECT, 1);
        g.nsid = NSID;
        assert_eq!(ssd.admin(g).await.dw0, 0);
        assert_eq!(ssd.ns_set_write_protect(NSID, WP_PROTECT).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.admin(g).await.dw0, 0, "default is still none");
        g.cdw10 = FID_NS_WRITE_PROTECT as u32 | 3 << 8;
        assert_eq!(ssd.admin(g).await.dw0, 0b110);
        g.cdw10 = FID_NS_WRITE_PROTECT as u32 | 4 << 8;
        assert_eq!(ssd.admin(g).await.status, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn reset_keeps_all_states_power_cycle_drops_until_power_cycle() {
    let ssd = Ssd::new();
    let (c, a, b) = run(&ssd, async {
        let v = carve(&ssd, &[64, 64, 64]).await;
        let (c, a, b) = (v[0], v[1], v[2]);
        assert_eq!(ssd.ns_set_write_protect(c, WP_PROTECT).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ns_set_write_protect(a, WP_UNTIL_POWER_CYCLE).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ns_set_write_protect(b, WP_PERMANENT).await, NvmeStatus::SUCCESS);
        ssd.ctrl_disable().await.unwrap();
        let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.ns_get_write_protect(c).await, Ok(WP_PROTECT));
        assert_eq!(ssd.ns_get_write_protect(a).await, Ok(WP_UNTIL_POWER_CYCLE));
        assert_eq!(ssd.ns_get_write_protect(b).await, Ok(WP_PERMANENT));
        (c, a, b)
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.ns_get_write_protect(c).await, Ok(WP_PROTECT));
        assert_eq!(ssd.ns_get_write_protect(a).await, Ok(WP_NONE), "until power cycle ended");
        assert_eq!(ssd.ns_get_write_protect(b).await, Ok(WP_PERMANENT));
    });
}

#[test]
fn permanent_cannot_be_undone() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.ns_set_write_protect(NSID, WP_PERMANENT).await, NvmeStatus::SUCCESS);
        for w in [WP_NONE, WP_PROTECT, WP_UNTIL_POWER_CYCLE] {
            assert_eq!(ssd.ns_set_write_protect(NSID, w).await, NvmeStatus::NAMESPACE_WRITE_PROTECTED);
        }
        assert_eq!(ssd.ns_set_write_protect(NSID, WP_PERMANENT).await, NvmeStatus::SUCCESS, "same state again");
        assert_eq!(ssd.ns_get_write_protect(NSID).await, Ok(WP_PERMANENT));
        assert_eq!(put(&ssd, NSID, 0, 1).await, PROT);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(put(&ssd, NSID, 0, 1).await, PROT);
    });
}

#[test]
fn protected_namespaces_cannot_be_formatted_or_deleted() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let n = carve(&ssd, &[64]).await[0];
        assert_eq!(put(&ssd, n, 3, 0x44).await, Status::Success);
        assert_eq!(ssd.ns_set_write_protect(n, WP_PROTECT).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ns_delete(n).await, Err(NvmeStatus::NAMESPACE_WRITE_PROTECTED));
        let mut f = AdminCmd { opcode: OP_FORMAT_NVM, ..Default::default() };
        f.nsid = n;
        assert_eq!(ssd.admin(f).await.status, NvmeStatus::NAMESPACE_WRITE_PROTECTED);
        assert_eq!(ssd.format_nvm(0).await, NvmeStatus::NAMESPACE_WRITE_PROTECTED, "format of all namespaces too");
        assert_eq!(ssd.admin(AdminCmd::ns_delete(NSID_ALL)).await.status, NvmeStatus::NAMESPACE_WRITE_PROTECTED, "delete all");
        assert_eq!(get(&ssd, n, 3).await, Ok(0x44));
        // unprotect, delete, create again: the new namespace starts unprotected
        assert_eq!(ssd.ns_set_write_protect(n, WP_NONE).await, NvmeStatus::SUCCESS);
        ssd.ns_delete(n).await.unwrap();
        let m = ssd.ns_create(64).await.unwrap();
        assert_eq!(ssd.ns_get_write_protect(m).await.unwrap_or(0), WP_NONE);
    });
}

#[test]
fn the_feature_is_in_the_effects_log() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = ssd.get_log_page(LID_FEATURE_EFFECTS, 4096, false).await.unwrap();
        assert_ne!(u32::from_le_bytes(b[0x84 * 4..0x84 * 4 + 4].try_into().unwrap()) & FE_FSUPP, 0);
    });
}
