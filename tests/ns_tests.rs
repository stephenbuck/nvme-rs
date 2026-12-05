//! Namespace Management and Attachment: create / delete / attach / detach, identify structures and lists,
//! isolation between namespaces, deallocation on delete, events and the Changed Namespace List log,
//! persistence (power cycle, NOR) and power cuts during management commands.
//!
//! Run:  cargo test --release --features sim --test ns_tests

use std::future::Future;

use embassy_futures::join::join;
use nvme_rs::config::*;
use nvme_rs::nor::*;
use nvme_rs::ns::*;
use nvme_rs::nvme::*;
use nvme_rs::{sim, AdminCmd, Ssd, Status};

mod common;
use common::run;

const BAD_NS: Status = Status::Other(NvmeStatus::INVALID_NAMESPACE);

fn nbytes() -> usize {
    PAGE_SIZE
}

async fn put(ssd: &Ssd, nsid: u32, lba: u64, byte: u8, hb: u64) -> Status {
    ssd.host_fill(hb, nbytes(), byte);
    ssd.write_ns(nsid, lba, 1, hb).await
}

/// First byte of a block, or the status of a failed read.
async fn get(ssd: &Ssd, nsid: u32, lba: u64, hb: u64) -> Result<u8, Status> {
    ssd.host_fill(hb, nbytes(), 0xEE);
    match ssd.read_ns(nsid, lba, 1, hb).await {
        Status::Success => {
            let d = ssd.host_copy_out(hb, nbytes());
            assert!(d.iter().all(|&b| b == d[0]), "block is not uniform");
            Ok(d[0])
        }
        s => Err(s),
    }
}

/// Delete the default namespace and create `sizes`, attached.  Returns the NSIDs.
async fn carve(ssd: &Ssd, sizes: &[u64]) -> Vec<u32> {
    ssd.ns_delete(1).await.unwrap();
    let mut v = Vec::new();
    for &s in sizes {
        let n = ssd.ns_create(s).await.unwrap();
        ssd.ns_attach(n).await.unwrap();
        v.push(n);
    }
    v
}

fn fresh(v: NvmeVersion) -> Ssd {
    common::with_kv_zns(Ssd::with_version(v))
}

// ---- defaults, discovery ----------------------------------------------------------------------------

#[test]
fn defaults_and_capacity() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let id = ssd.identify_controller().await.unwrap();
        assert_eq!(id.oacs & 0x8, 0x8, "OACS bit 3: namespace management");
        assert_eq!(id.nn, NS_DYN_FIRST - 1 + NS_DYN_COUNT);
        let (tot, unalloc) = ssd.nvm_capacity().await.unwrap();
        assert_eq!(tot, LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64);
        assert_eq!(unalloc, 0, "NSID 1 spans the media");
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        let ns1 = ssd.identify_allocated_ns(1).await.unwrap();
        assert_eq!((ns1.nsze, ns1.ncap), (LOGICAL_BLOCKS as u64, LOGICAL_BLOCKS as u64));
        assert_eq!(ssd.identify_ns_controllers(1).await.unwrap(), vec![0]);
        assert_eq!(ssd.identify_controller_list(0).await.unwrap(), vec![0]);
        assert!(ssd.identify_controller_list(1).await.unwrap().is_empty());
        // the effects log tells the host these commands change the namespace inventory
        let (admin, _) = ssd.commands_effects().await.unwrap();
        for op in [OP_NS_MGMT, OP_NS_ATTACH] {
            let e = admin.iter().find(|a| a.0 == op).unwrap().1;
            assert_ne!(e & CE_CSUPP, 0);
            assert_ne!(e & CE_NIC, 0);
        }
    });
}

#[test]
fn not_available_before_2_0() {
    {
        let v = NvmeVersion::V1_4;
        let ssd = fresh(v);
        let buf = ssd.host_alloc(4096);
        run(&ssd, async {
            let id = ssd.identify_controller().await.unwrap();
            assert_eq!(id.oacs & 0x8, 0);
            assert_eq!(id.nn, 1);
            assert_eq!(ssd.admin(AdminCmd::ns_delete(1)).await.status, NvmeStatus::INVALID_OPCODE);
            assert_eq!(ssd.admin(AdminCmd::ns_create(buf)).await.status, NvmeStatus::INVALID_OPCODE);
            assert_eq!(ssd.admin(AdminCmd::identify(CNS_ALLOC_NS_LIST, 0, buf)).await.status, NvmeStatus::INVALID_FIELD);
            assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1]);
            let hb = ssd.host_alloc(PAGE_SIZE);
            assert_eq!(put(&ssd, 1, 3, 0x5A, hb).await, Status::Success);
            assert_eq!(get(&ssd, 1, 3, hb).await, Ok(0x5A));
        });
    }
}

// ---- create / delete -------------------------------------------------------------------------------

#[test]
fn create_assigns_ids_and_accounts_capacity() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![2, 3, 4, 5]);
        assert_eq!(ssd.nvm_capacity().await.unwrap().1, LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64);
        let a = ssd.ns_create(1000).await.unwrap();
        let b = ssd.ns_create(500).await.unwrap();
        let c = ssd.ns_create(2000).await.unwrap();
        assert_eq!((a, b, c), (1, 6, 7), "lowest free NSID first");
        for want in 8..NS_DYN_FIRST + NS_DYN_COUNT {
            assert_eq!(ssd.ns_create(100).await.unwrap(), want, "every creatable NSID, in order");
        }
        assert_eq!(ssd.ns_create(1).await.unwrap_err(), NvmeStatus::NS_ID_UNAVAILABLE);
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), (1..NS_DYN_FIRST + NS_DYN_COUNT).collect::<Vec<u32>>());
        // created namespaces start detached: not in the active list
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![2, 3, 4, 5]);
        let un = ssd.nvm_capacity().await.unwrap().1;
        assert_eq!(un, (LOGICAL_BLOCKS as u64 - 3500 - 100 * u64::from(NS_DYN_FIRST + NS_DYN_COUNT - 8)) * PAGE_SIZE as u64);
        let n = ssd.identify_allocated_ns(6).await.unwrap();
        assert_eq!((n.nsze, n.ncap, n.nuse), (500, 500, 0));
        assert_eq!(n.lbads, 12);
        assert_eq!(n.nsfeat & 1, 0, "created namespaces are not thin provisioned");
    });
}

#[test]
fn space_is_first_fit_contiguous() {
    let ssd = common::with_kv_zns(Ssd::new());
    let total = LOGICAL_BLOCKS as u64;
    run(&ssd, async {
        let ids = carve(&ssd, &[total / 4, total / 4, total / 4]).await;
        assert_eq!(ids, vec![1, 6, 7]);
        // a quarter is left: a quarter fits, one block more does not
        let left = total - 3 * (total / 4); // a quarter and the remainder of the division
        assert_eq!(ssd.ns_create(left + 1).await.unwrap_err(), NvmeStatus::NS_INSUFFICIENT_CAPACITY);
        // free the middle one: the hole holds one quarter, the end another
        ssd.ns_delete(6).await.unwrap();
        let (_, unalloc) = ssd.nvm_capacity().await.unwrap();
        assert!(unalloc >= (total / 2) * PAGE_SIZE as u64);
        // but they are not adjacent, so half does not fit
        assert_eq!(ssd.ns_create(total / 2 - 10).await.unwrap_err(), NvmeStatus::NS_INSUFFICIENT_CAPACITY);
        // the hole is reused first
        let n = ssd.ns_create(total / 4).await.unwrap();
        assert_eq!(n, 6);
        ssd.ns_attach(6).await.unwrap();
        let hb = ssd.host_alloc(PAGE_SIZE);
        // first blocks of 1 and 6 are different physical LBAs: no aliasing
        assert_eq!(put(&ssd, 1, 0, 1, hb).await, Status::Success);
        assert_eq!(put(&ssd, 6, 0, 2, hb).await, Status::Success);
        assert_eq!(put(&ssd, 7, 0, 3, hb).await, Status::Success);
        assert_eq!(get(&ssd, 1, 0, hb).await, Ok(1));
        assert_eq!(get(&ssd, 6, 0, hb).await, Ok(2));
        assert_eq!(get(&ssd, 7, 0, hb).await, Ok(3));
    });
}

#[test]
fn create_validation() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        let mk = |f: &dyn Fn(&mut Vec<u8>)| {
            let mut d = build_ns_create_data(100, 100);
            f(&mut d);
            d
        };
        let e = |r: Result<u32, NvmeStatus>| r.unwrap_err();
        assert_eq!(e(ssd.ns_create_raw(&build_ns_create_data(0, 0), 0).await), NvmeStatus::INVALID_FIELD);
        assert_eq!(e(ssd.ns_create_raw(&build_ns_create_data(10, 20), 0).await), NvmeStatus::INVALID_FIELD);
        assert_eq!(e(ssd.ns_create_raw(&build_ns_create_data(20, 10), 0).await), NvmeStatus::THIN_PROVISIONING_NOT_SUPPORTED);
        // FLBAS and DPS are checked as Format NVM checks them (tests/pi_tests.rs has the formats with metadata)
        assert_eq!(e(ssd.ns_create_raw(&mk(&|d| d[26] = nvme_rs::pi::LBAF_COUNT as u8), 0).await), NvmeStatus::INVALID_FORMAT); // no such format
        assert_eq!(e(ssd.ns_create_raw(&mk(&|d| d[26] = 0x20), 0).await), NvmeStatus::INVALID_FORMAT); // format index bits 5:4
        assert_eq!(e(ssd.ns_create_raw(&mk(&|d| d[29] = 1), 0).await), NvmeStatus::INVALID_FORMAT); // PI on a format without metadata
        assert_eq!(e(ssd.ns_create_raw(&mk(&|d| d[29] = 0x10), 0).await), NvmeStatus::INVALID_FORMAT); // DPS reserved bits
        assert_eq!(e(ssd.ns_create_raw(&mk(&|d| d[30] = 2), 0).await), NvmeStatus::INVALID_FIELD); // NMIC
        assert_eq!(e(ssd.ns_create_raw(&mk(&|d| d[92] = 9), 0).await), NvmeStatus::ANA_GROUP_ID_INVALID); // ANAGRPID beyond the groups (1 to 4 are valid, see subsystem_tests)
        assert_eq!(e(ssd.ns_create_raw(&mk(&|d| d[100] = 1), 0).await), NvmeStatus::INVALID_FIELD); // NVMSETID
        // a second key-value namespace beside the first one (any number fit, at free pool NSIDs)
        let kv = ssd.ns_create_raw(&mk(&|_| {}), CSI_KV).await;
        #[cfg(feature = "kv")]
        let shared_full = nvme_rs::kv::KV_SHARED_CAP.is_some(); // the first one took the whole shared store
        #[cfg(not(feature = "kv"))]
        let shared_full = false;
        if shared_full {
            assert_eq!(kv, Err(NvmeStatus::NS_INSUFFICIENT_CAPACITY));
        } else if cfg!(feature = "kv") {
            let n = kv.expect("a second key-value namespace");
            ssd.ns_delete(n).await.unwrap();
        } else {
            assert_eq!(kv, Err(NvmeStatus::INVALID_IO_COMMAND_SET));
        }
        let zns_there = if cfg!(feature = "zns") { NvmeStatus::INVALID_FIELD } else { NvmeStatus::INVALID_IO_COMMAND_SET };
        assert_eq!(e(ssd.ns_create_raw(&mk(&|_| {}), CSI_ZNS).await), zns_there, "a zoned namespace is whole zones");
        assert_eq!(e(ssd.ns_create_raw(&build_ns_create_data(LOGICAL_BLOCKS as u64 + 1, LOGICAL_BLOCKS as u64 + 1), 0).await), NvmeStatus::NS_INSUFFICIENT_CAPACITY);
        // a specific NSID in a Create is not accepted
        let buf = ssd.admin_host_buf();
        ssd.host_copy_in(buf, &build_ns_create_data(10, 10));
        let mut c = AdminCmd::ns_create(buf);
        c.nsid = 6;
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_FIELD);
        let mut c = AdminCmd::ns_create(buf);
        c.cdw10 = 2; // reserved SEL
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_FIELD);
        // NMIC = 1 (shared) is fine with one controller
        assert!(ssd.ns_create_raw(&mk(&|d| d[30] = 1), 0).await.is_ok());
        // nothing but the last one was created
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
    });
}

#[test]
fn delete_validation() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        // the compute, memory and zoned namespaces can be deleted once (without their command set, the NSID is not one to delete)
        // the memory and compute namespaces are not Namespace Management's (SLM 1.2 section 4.1.8, CP 1.2 section 4.1.7)
        assert_eq!(ssd.ns_delete(3).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "fixed NSID 3");
        assert_eq!(ssd.ns_delete(2).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "fixed NSID 2");
        for n in [5] {
            if ssd.ns_kind(n).is_some() {
                assert_eq!(ssd.ns_delete(n).await, Ok(()), "fixed NSID {n}");
                assert_eq!(ssd.ns_delete(n).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE, "fixed NSID {n}, deleted");
            } else {
                assert_eq!(ssd.ns_delete(n).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "fixed NSID {n}");
            }
        }
        assert_eq!(ssd.ns_delete(6).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE); // not allocated
        assert_eq!(ssd.ns_delete(17).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE); // beyond NN
        assert_eq!(ssd.ns_delete(0).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        ssd.ns_delete(1).await.unwrap();
        assert_eq!(ssd.ns_delete(1).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        // all of them
        let free = (NS_DYN_FIRST..).find(|&n| ssd.ns_kind(n).is_none()).unwrap();
        let ids = {
            let mut v = Vec::new();
            for s in [100u64, 200] {
                let n = ssd.ns_create(s).await.unwrap();
                ssd.ns_attach(n).await.unwrap();
                v.push(n);
            }
            v
        };
        assert_eq!(ids, vec![1, free], "NSID 1, then the lowest free pool NSID");
        ssd.ns_delete(NSID_ALL).await.unwrap();
        // every namespace goes, the key-value and zoned ones too; the compute and memory namespaces are not Namespace Management's
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![NSID_COMPUTE, NSID_SLM]);
        assert_eq!(ssd.nvm_capacity().await.unwrap().1, LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64);
    });
}

// ---- attach / detach ----------------------------------------------------------------------------------

#[test]
fn attach_and_detach_rules() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        let n = ssd.ns_create(64).await.unwrap();
        let hb = ssd.host_alloc(PAGE_SIZE);
        // detached: not addressable, Identify (active) is zero filled
        assert_eq!(put(&ssd, n, 0, 1, hb).await, BAD_NS);
        assert_eq!(get(&ssd, n, 0, hb).await, Err(BAD_NS));
        assert_eq!(ssd.flush_ns(n).await, BAD_NS);
        assert_eq!(ssd.identify_namespace(n).await.unwrap().nsze, 0);
        assert_eq!(ssd.identify_allocated_ns(n).await.unwrap().nsze, 64);
        assert!(ssd.identify_ns_controllers(n).await.unwrap().is_empty());
        assert_eq!(ssd.identify_ns_descriptors(n).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.ns_detach(n).await.unwrap_err(), NvmeStatus::NS_NOT_ATTACHED);

        ssd.ns_attach(n).await.unwrap();
        assert_eq!(ssd.ns_attach(n).await.unwrap_err(), NvmeStatus::NS_ALREADY_ATTACHED);
        assert_eq!(ssd.identify_ns_controllers(n).await.unwrap(), vec![0]);
        assert_eq!(ssd.identify_namespace(n).await.unwrap().nsze, 64);
        assert_eq!(put(&ssd, n, 63, 7, hb).await, Status::Success);
        assert_eq!(ssd.flush_ns(n).await, Status::Success);
        assert!(ssd.identify_ns_list(0).await.unwrap().contains(&n));
        assert!(ssd.identify_ns_descriptors(n).await.is_ok());

        // controller lists: must hold controller 0, ascending, non-empty
        assert_eq!(ssd.ns_attach_ids(n, false, &[]).await.unwrap_err(), NvmeStatus::CONTROLLER_LIST_INVALID);
        assert_eq!(ssd.ns_attach_ids(n, false, &[nvme_rs::virt::NSEC + 1]).await.unwrap_err(), NvmeStatus::CONTROLLER_LIST_INVALID);
        assert_eq!(ssd.ns_attach_ids(n, false, &[0, 0]).await.unwrap_err(), NvmeStatus::CONTROLLER_LIST_INVALID);
        assert_eq!(ssd.ns_attach_ids(n, false, &[1, 0]).await.unwrap_err(), NvmeStatus::CONTROLLER_LIST_INVALID);
        // unallocated, fixed and out of range namespaces
        assert_eq!(ssd.ns_attach(6).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.ns_attach(2).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.ns_detach(5).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.ns_attach(99).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.ns_attach(NSID_ALL).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        // reserved SEL
        let buf = ssd.admin_host_buf();
        ssd.host_copy_in(buf, &build_ctrl_list(&[0]));
        let mut c = AdminCmd::ns_attachment(n, true, buf);
        c.cdw10 = 2;
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_FIELD);

        // detach keeps the data
        ssd.ns_detach(n).await.unwrap();
        assert_eq!(get(&ssd, n, 63, hb).await, Err(BAD_NS));
        ssd.ns_attach(n).await.unwrap();
        assert_eq!(get(&ssd, n, 63, hb).await, Ok(7));
    });
}

// ---- data path --------------------------------------------------------------------------------------

#[test]
fn namespaces_are_isolated_and_bounded() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let ids = carve(&ssd, &[100, 50]).await;
        let (a, b) = (ids[0], ids[1]);
        let hb = ssd.host_alloc(16 * PAGE_SIZE);
        // same LBA in two namespaces: two different blocks
        assert_eq!(put(&ssd, a, 0, 0xAA, hb).await, Status::Success);
        assert_eq!(put(&ssd, b, 0, 0xBB, hb).await, Status::Success);
        assert_eq!(put(&ssd, a, 99, 0xA9, hb).await, Status::Success);
        assert_eq!(put(&ssd, b, 49, 0xB9, hb).await, Status::Success);
        assert_eq!(get(&ssd, a, 0, hb).await, Ok(0xAA));
        assert_eq!(get(&ssd, b, 0, hb).await, Ok(0xBB));
        assert_eq!(get(&ssd, a, 99, hb).await, Ok(0xA9));
        assert_eq!(get(&ssd, b, 49, hb).await, Ok(0xB9));
        // beyond the end of the namespace (but inside the media)
        assert_eq!(put(&ssd, a, 100, 1, hb).await, Status::InvalidField);
        assert_eq!(put(&ssd, b, 50, 1, hb).await, Status::InvalidField);
        assert_eq!(get(&ssd, b, 50, hb).await, Err(Status::InvalidField));
        assert_eq!(ssd.read_ns(b, 49, 2, hb).await, Status::InvalidField); // straddles the end
        assert_eq!(ssd.write_ns(a, 95, 6, hb).await, Status::InvalidField);
        assert_eq!(ssd.write_ns(a, 94, 6, hb).await, Status::Success); // exactly to the end
        // a neighbour's data was not touched by the rejected writes
        assert_eq!(get(&ssd, b, 0, hb).await, Ok(0xBB));
        // an unmapped block reads zeros
        assert_eq!(get(&ssd, a, 10, hb).await, Ok(0));
        // trim stays inside
        assert_eq!(ssd.trim_ns(a, 0, 100).await, Status::Success);
        assert_eq!(get(&ssd, a, 0, hb).await, Ok(0));
        assert_eq!(get(&ssd, b, 0, hb).await, Ok(0xBB));
        // trim in a namespace that does not start at 0 hits its own blocks only
        assert_eq!(put(&ssd, a, 0, 0xAA, hb).await, Status::Success);
        assert_eq!(ssd.trim_ns(b, 0, 1).await, Status::Success);
        assert_eq!(get(&ssd, b, 0, hb).await, Ok(0));
        assert_eq!(get(&ssd, a, 0, hb).await, Ok(0xAA));
        assert_eq!(ssd.trim_ns(b, 40, 11).await, Status::InvalidField);
        assert_eq!(get(&ssd, b, 49, hb).await, Ok(0xB9));
        // flush for the controller (all namespaces) and for each
        assert_eq!(ssd.flush_ns(NSID_ALL).await, Status::Success);
        assert_eq!(ssd.flush_ns(a).await, Status::Success);
        // a namespace that is not NVM
        assert_eq!(ssd.flush_ns(9).await, BAD_NS);
        assert_eq!(put(&ssd, 0, 0, 1, hb).await, BAD_NS);
        assert_eq!(put(&ssd, 2, 0, 1, hb).await, BAD_NS); // compute namespace: no block I/O
    });
}

#[test]
fn nuse_counts_per_namespace() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let ids = carve(&ssd, &[100, 100]).await;
        let hb = ssd.host_alloc(16 * PAGE_SIZE);
        for l in 0..7 {
            put(&ssd, ids[0], l, 1, hb).await;
        }
        for l in 0..3 {
            put(&ssd, ids[1], l, 1, hb).await;
        }
        ssd.quiesce().await;
        assert_eq!(ssd.identify_namespace(ids[0]).await.unwrap().nuse, 7);
        assert_eq!(ssd.identify_namespace(ids[1]).await.unwrap().nuse, 3);
        ssd.trim_ns(ids[0], 0, 4).await;
        assert_eq!(ssd.identify_namespace(ids[0]).await.unwrap().nuse, 3);
    });
}

#[test]
fn delete_deallocates_and_the_next_owner_sees_zeros() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let ids = carve(&ssd, &[64, 64]).await;
        let hb = ssd.host_alloc(PAGE_SIZE);
        for l in 0..64 {
            assert_eq!(put(&ssd, ids[0], l, 0x11, hb).await, Status::Success);
            assert_eq!(put(&ssd, ids[1], l, 0x22, hb).await, Status::Success);
        }
        let g1 = ssd.identify_ns_descriptors(ids[0]).await.unwrap();
        let before = ssd.ftl.borrow().valid_pages();
        ssd.ns_delete(ids[0]).await.unwrap();
        // the flash space is released at once, not when the extent is reused
        assert_eq!(ssd.ftl.borrow().valid_pages(), before - 64);
        assert_eq!(get(&ssd, ids[0], 0, hb).await, Err(BAD_NS));
        // the neighbour is intact
        assert_eq!(get(&ssd, ids[1], 5, hb).await, Ok(0x22));
        // the same NSID and extent come back; nothing of the old data is readable
        let n = ssd.ns_create(64).await.unwrap();
        assert_eq!(n, ids[0]);
        ssd.ns_attach(n).await.unwrap();
        for l in [0, 1, 31, 63] {
            assert_eq!(get(&ssd, n, l, hb).await, Ok(0), "lba {l}");
        }
        assert_eq!(ssd.identify_namespace(n).await.unwrap().nuse, 0);
        // a recreated namespace is a new namespace: its NGUID changed
        let g2 = ssd.identify_ns_descriptors(n).await.unwrap();
        assert_ne!(g1[0], g2[0], "NGUID must change when the NSID is reused");
        assert_eq!(g1[1], g2[1]); // CSI
    });
}

#[test]
fn format_nvm_on_one_namespace() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let ids = carve(&ssd, &[64, 64]).await;
        let hb = ssd.host_alloc(PAGE_SIZE);
        put(&ssd, ids[0], 3, 0x11, hb).await;
        put(&ssd, ids[1], 3, 0x22, hb).await;
        // secure erase of part of the media is refused, plain format works
        assert_eq!(ssd.admin(AdminCmd::format_nvm(ids[0], 0, 1)).await.status, NvmeStatus::INVALID_FIELD);
        assert!(ssd.admin(AdminCmd::format_nvm(ids[0], 0, 0)).await.status.is_success());
        assert_eq!(get(&ssd, ids[0], 3, hb).await, Ok(0));
        assert_eq!(get(&ssd, ids[1], 3, hb).await, Ok(0x22));
        // formatting everything
        assert!(ssd.admin(AdminCmd::format_nvm(NSID_ALL, 0, 0)).await.status.is_success());
        assert_eq!(get(&ssd, ids[1], 3, hb).await, Ok(0));
        // a detached or unknown namespace cannot be formatted
        ssd.ns_detach(ids[1]).await.unwrap();
        assert_eq!(ssd.admin(AdminCmd::format_nvm(ids[1], 0, 0)).await.status, NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.admin(AdminCmd::format_nvm(8, 0, 0)).await.status, NvmeStatus::INVALID_NAMESPACE);
        // the whole-media namespace takes the secure erase path as before
        ssd.ns_delete(NSID_ALL).await.unwrap();
        let n = ssd.ns_create(LOGICAL_BLOCKS as u64).await.unwrap();
        ssd.ns_attach(n).await.unwrap();
        assert!(ssd.admin(AdminCmd::format_nvm(n, 0, 1)).await.status.is_success());
    });
}

#[test]
fn delete_while_io_is_running() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let ids = carve(&ssd, &[256, 256]).await;
        let (a, b) = (ids[0], ids[1]);
        let hb = ssd.host_alloc(16 * PAGE_SIZE);
        let hb2 = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(put(&ssd, b, 0, 0x77, hb2).await, Status::Success);
        // a stream of writes to `a` while it is deleted, and reads of `b` that must all work
        let done = std::cell::Cell::new(0u32);
        let writer = async {
            let mut ok = 0;
            let mut gone = 0;
            for i in 0..200u64 {
                done.set(i as u32);
                ssd.host_fill(hb, 4 * PAGE_SIZE, 0x99);
                match ssd.write_ns(a, (i * 4) % 250, 4, hb).await {
                    Status::Success => ok += 1,
                    s if s == BAD_NS => gone += 1,
                    s => panic!("unexpected {s:?}"),
                }
            }
            (ok, gone)
        };
        let reader = async {
            let mut n = 0;
            for _ in 0..100 {
                assert_eq!(get(&ssd, b, 0, hb2).await, Ok(0x77));
                n += 1;
            }
            n
        };
        let deleter = async {
            // a third of the way into the stream (the other tasks run while this one yields)
            while done.get() < 60 {
                embassy_futures::yield_now().await;
            }
            ssd.ns_delete(a).await.unwrap();
        };
        let ((ok, gone), n, _) = {
            let ((w, r), d) = join(join(writer, reader), deleter).await;
            (w, r, d)
        };
        assert_eq!(n, 100);
        assert!(ok > 0 && gone > 0, "the delete must land inside the stream (ok {ok}, gone {gone})");
        // no write may land after the extent was deallocated
        ssd.quiesce().await;
        assert_eq!(ssd.ftl.borrow().valid_pages(), 1, "only the block of the neighbour is mapped");
        let n = ssd.ns_create(256).await.unwrap();
        ssd.ns_attach(n).await.unwrap();
        for l in (0..256).step_by(7) {
            assert_eq!(get(&ssd, n, l, hb2).await, Ok(0), "lba {l}");
        }
        assert_eq!(ssd.identify_namespace(n).await.unwrap().nuse, 0);
    });
}

// ---- events and the Changed Namespace List ----------------------------------------------------------------

#[test]
fn changed_namespace_list_and_event() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // events off: the list still records the change, nothing is raised
        let t = ssd.async_event_request().unwrap();
        ssd.ns_delete(1).await.unwrap();
        let n = ssd.ns_create(32).await.unwrap(); // created detached: not an attribute change of an active NS
        assert_eq!(ssd.aer_outstanding(), 1);
        assert_eq!(ssd.changed_ns_list(true).await.unwrap(), vec![1]); // the delete of attached NSID 1
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, AEC_NS_ATTR_NOTICE).await.status.is_success());
        ssd.ns_attach(n).await.unwrap();
        let ev = ssd.admin_wait(t).await;
        assert_eq!(ev.dw0, AET_NOTICE as u32 | (AEI_NOTICE_NS_CHANGED as u32) << 8 | (LID_CHANGED_NS as u32) << 16);
        // list is ascending without duplicates; the event stays masked until the log is read
        let n2 = ssd.ns_create(32).await.unwrap();
        ssd.ns_attach(n2).await.unwrap();
        ssd.ns_detach(n).await.unwrap();
        assert_eq!(ssd.aer_outstanding(), 0);
        let t2 = ssd.async_event_request().unwrap();
        assert_eq!(ssd.changed_ns_list(true).await.unwrap(), vec![1, n2]); // RAE: not cleared, not re-armed
        assert_eq!(ssd.changed_ns_list(true).await.unwrap(), vec![1, n2]);
        let _ = t2;
        assert_eq!(ssd.changed_ns_list(false).await.unwrap(), vec![1, n2]); // clears
        assert!(ssd.changed_ns_list(false).await.unwrap().is_empty());
        // re-armed: the next change raises again
        ssd.ns_detach(n2).await.unwrap();
        let ev = ssd.admin_wait(t2).await;
        assert_eq!(ev.dw0 & 0xFF, AET_NOTICE as u32);
        assert_eq!(ssd.changed_ns_list(false).await.unwrap(), vec![n2]);
    });
}

#[test]
fn failed_commands_do_not_report_changes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _ = ssd.ns_attach(1).await; // already attached
        let _ = ssd.ns_delete(17).await; // beyond NN
        let _ = ssd.ns_create_raw(&build_ns_create_data(1, 1), CSI_COMPUTE).await; // there already
        assert!(ssd.changed_ns_list(true).await.unwrap().is_empty());
    });
}

#[test]
fn lists_follow_attachment() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let ids = carve(&ssd, &[10, 10, 10]).await;
        assert_eq!(ids, vec![1, 6, 7]);
        ssd.ns_detach(6).await.unwrap();
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5, 6, 7]);
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5, 7]);
        assert_eq!(ssd.identify_ns_list(1).await.unwrap(), vec![2, 3, 4, 5, 7]);
        assert_eq!(ssd.identify_allocated_ns_list(5).await.unwrap(), vec![6, 7]);
        assert_eq!(ssd.identify_ns_list(7).await.unwrap(), Vec::<u32>::new());
        // per command set
        assert_eq!(ssd.identify_active_list_csi(0, CSI_NVM).await.unwrap(), vec![1, 7]);
        assert_eq!(ssd.identify_active_list_csi(0, CSI_KV).await.unwrap(), vec![4]);
        assert_eq!(ssd.identify_active_list_csi(1, CSI_NVM).await.unwrap(), vec![7]);
        // unique identifiers
        let mut g = Vec::new();
        for n in [1, 7] {
            g.push(ssd.identify_ns_descriptors(n).await.unwrap()[0].1.clone());
        }
        assert_ne!(g[0], g[1]);
        // the CSI-specific / independent structures work for a created namespace
        assert!(ssd.identify_csi(CNS_NVM_NAMESPACE, 7, CSI_NVM).await.is_ok());
        assert_eq!(ssd.identify_csi(CNS_NVM_NAMESPACE, 6, CSI_NVM).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        // Get Log Page accepts an unattached NSID but not one beyond NN
        assert!(ssd.get_log_page(LID_SMART, 512, true).await.is_ok());
        let buf = ssd.host_alloc(4096);
        assert!(ssd.admin(AdminCmd::get_log_page(LID_SMART, 6, buf, 512, true, 0)).await.status.is_success());
        assert_eq!(ssd.admin(AdminCmd::get_log_page(LID_SMART, 17, buf, 512, true, 0)).await.status, NvmeStatus::INVALID_NAMESPACE);
    });
}

// ---- other namespaces are unaffected -----------------------------------------------------------------------------

#[cfg(all(feature = "kv", not(feature = "kv-stub")))]
#[test]
fn fixed_namespaces_keep_working() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        // deleting NSID 1 leaves the namespaces of the other command sets working
        ssd.ns_delete(NSID).await.unwrap();
        assert!(ssd.kv_store(b"a", b"b").await.is_ok());
        // "all" takes every namespace, the key-value and zoned ones too; not the compute and memory namespaces
        ssd.ns_delete(NSID_ALL).await.unwrap();
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![NSID_COMPUTE, NSID_SLM]);
        assert_eq!(ssd.kv_store(b"k", b"v").await, Err(NvmeStatus::INVALID_NAMESPACE));
        assert_eq!(ssd.ns_create_kv(4096).await, Ok(NS_DYN_FIRST), "the lowest free pool NSID: NSID 1 stays an NVM namespace's");
        assert_eq!(ssd.kv_store(b"k", b"v").await, Ok(()));
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"v".to_vec());
        // and block I/O to NSID 1 is gone
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(put(&ssd, 1, 0, 1, hb).await, BAD_NS);
    });
}

// ---- persistence -----------------------------------------------------------------------------------------------------

#[test]
fn survives_power_cycle() {
    let ssd = common::with_kv_zns(Ssd::new());
    let ids = run(&ssd, async { carve(&ssd, &[300, 200]).await });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5, 6]);
        assert_eq!(ssd.identify_allocated_ns(ids[1]).await.unwrap().nsze, 200);
        ssd.ns_detach(6).await.unwrap();
        // data written before the cycle is read through the same offsets
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5, 6]);
    });
}

#[test]
fn data_survives_power_cycle_in_the_same_extent() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        let ids = carve(&ssd, &[100, 100]).await;
        put(&ssd, ids[0], 5, 0x31, hb).await;
        put(&ssd, ids[1], 5, 0x32, hb).await;
        ssd.flush().await;
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(get(&ssd, 1, 5, hb).await, Ok(0x31));
        assert_eq!(get(&ssd, 6, 5, hb).await, Ok(0x32));
    });
}

const FLASH: usize = 4 * 1024 * 1024 + 4096 * 8;

fn boot_with<R, B: Future<Output = R>>(f: &SimNor, body: impl FnOnce(&'static Ssd) -> B) -> R {
    let ssd: &'static Ssd = Box::leak(Box::new(common::with_kv_zns(Ssd::new())));
    sim::run(ssd.drive_with_nor(f.clone(), body(ssd))).expect("mount")
}

#[test]
fn nor_keeps_the_table() {
    let f = SimNor::new(FLASH);
    boot_with(&f, |ssd| async move {
        let ids = carve(ssd, &[111, 222]).await;
        assert_eq!(ids, vec![1, 6]);
        ssd.ns_detach(6).await.unwrap();
        ssd.ns_delete(1).await.unwrap();
        let n = ssd.ns_create(33).await.unwrap(); // NSID 1 again, generation 2
        assert_eq!(n, 1);
    });
    // a different Ssd (a new controller) on the same chip
    boot_with(&f, |ssd| async move {
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5, 6]);
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![2, 3, 4, 5]); // 1 created detached, 6 detached
        assert_eq!(ssd.identify_allocated_ns(1).await.unwrap().nsze, 33);
        assert_eq!(ssd.identify_allocated_ns(6).await.unwrap().nsze, 222);
        // generations survive: re-creating NSID 1 gives yet another identity
        let before = ssd.identify_ns_descriptors(2).await.unwrap();
        let _ = before;
        ssd.ns_delete(1).await.unwrap();
        ssd.ns_create(33).await.unwrap();
        ssd.ns_attach(1).await.unwrap();
        let d3 = ssd.identify_ns_descriptors(1).await.unwrap()[0].1.clone();
        assert_eq!(String::from_utf8_lossy(&d3).trim(), String::from_utf8(ns_name(1, 3).as_bytes().to_vec()).unwrap());
    });
}

#[test]
fn a_management_command_is_durable_when_it_completes() {
    let f = SimNor::new(FLASH);
    boot_with(&f, |ssd| async move {
        ssd.ns_delete(1).await.unwrap();
        ssd.ns_create(500).await.unwrap();
        // no flush call, no shutdown: the command completion is the promise
    });
    f.restore_power();
    boot_with(&f, |ssd| async move {
        assert_eq!(ssd.identify_allocated_ns(1).await.unwrap().nsze, 500);
    });
}

#[test]
fn power_cut_at_every_step_leaves_a_valid_table() {
    // the sequence; each state after a completed command is one of these
    type State = Vec<(u32, u64, bool)>; // (nsid, nsze, attached) of the managed namespaces
    let states: Vec<State> = vec![
        vec![(1, LOGICAL_BLOCKS as u64, true)],
        vec![],
        vec![(1, 100, false)],
        vec![(1, 100, true)],
        vec![(1, 100, true), (6, 50, false)],
        vec![(6, 50, false)],
    ];
    async fn seq(ssd: &Ssd) {
        let _ = ssd.ns_delete(1).await;
        let _ = ssd.ns_create(100).await;
        let _ = ssd.ns_attach(1).await;
        let _ = ssd.ns_create(50).await;
        let _ = ssd.ns_delete(1).await;
    }
    async fn snapshot(ssd: &Ssd) -> State {
        let mut v = Vec::new();
        for n in ssd.identify_allocated_ns_list(0).await.unwrap() {
            if n == 1 || n >= 6 {
                let i = ssd.identify_allocated_ns(n).await.unwrap();
                let att = ssd.identify_ns_controllers(n).await.unwrap().len() == 1;
                v.push((n, i.nsze, att));
            }
        }
        v
    }
    // total programs / erases of the sequence
    let f = SimNor::new(FLASH);
    boot_with(&f, |ssd| async move { seq(ssd).await });
    let total = f.ops();
    assert!(total > 5);
    let mut seen = std::collections::BTreeSet::new();
    for n in 1..=total {
        let f = SimNor::new(FLASH);
        boot_with(&f, |ssd| {
            let f = f.clone();
            async move {
                f.cut_power_after(n);
                seq(ssd).await;
            }
        });
        f.restore_power();
        boot_with(&f, |ssd| {
            let states = states.clone();
            async move {
                let s = snapshot(ssd).await;
                assert!(states.contains(&s), "cut {n}: table {s:?} is not one the sequence passes through");
                // and the controller still works
                let nn = ssd.ns_create(10).await;
                assert!(nn.is_ok() || nn == Err(NvmeStatus::NS_INSUFFICIENT_CAPACITY));
            }
        });
        seen.insert(n % 3);
    }
    let _ = seen;
}

#[test]
fn a_corrupt_table_record_falls_back_to_the_default() {
    // inconsistent tables (overlap, out of range, fixed NSID) are rejected, not trusted
    let mut ok = NsState::new();
    let b = ok.to_bytes();
    assert!(NsState::from_bytes(&b).is_some());
    for (i, tamper) in [(2 + 4 * NS_SLOTS, 2u8), (2 + 4 * NS_SLOTS + 12 + 7, 0xFF)] {
        let mut x = b.clone();
        x[i] = tamper; // a fixed NSID / an absurd size
        assert!(NsState::from_bytes(&x).is_none(), "tamper at {i}");
    }
    // two namespaces on the same blocks
    let two = NsState::new();
    two.restore((
        NsTable::from_slice(&[
            NsEntry { nsid: 1, base: 0, nsze: 100, ncap: 100, attached: true, gen: 1, extra: 0, shared: false },
            NsEntry { nsid: 6, base: 100, nsze: 50, ncap: 50, attached: true, gen: 1, extra: 0, shared: false },
        ]),
        core::array::from_fn(|i| u32::from(i == 0 || i == 1)),
    ));
    let tb = two.to_bytes();
    assert!(NsState::from_bytes(&tb).is_some());
    let mut ov = tb.clone();
    ov[2 + 4 * NS_SLOTS + 34 + 4] = 50; // second base 100 -> 50: overlaps the first
    assert!(NsState::from_bytes(&ov).is_none());
    assert!(NsState::from_bytes(&b[..b.len() - 1]).is_none());
    assert!(NsState::from_bytes(&[]).is_none());
    ok = NsState::new();
    let _ = ok;
}

// ---- the shell ---------------------------------------------------------------------------------------------------------

#[cfg(feature = "shell")]
#[test]
fn shell_lists_namespaces() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let _ = carve(&ssd, &[100, 50]).await;
        ssd.ns_detach(6).await.unwrap();
        let s = ssd.shell_exec("ns").await;
        assert!(s.contains("nsid 1  base 0  size 100 blocks  attached"), "{s}");
        assert!(s.contains("nsid 6  base 100  size 50 blocks  detached"), "{s}");
        assert!(s.contains(&format!("free {} blocks", LOGICAL_BLOCKS as u64 - 150)), "{s}");
    });
}

#[cfg(all(feature = "shell", feature = "kv", not(feature = "kv-stub")))] // the stub cannot create one: tests/kv_stub_tests.rs
#[test]
fn shell_creates_the_key_value_namespace() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let s = ssd.shell_exec("ns").await;
        assert!(s.contains(&format!("nsid 4  key-value, {KV_CAPACITY} bytes ({})  gen 1", nvme_rs::kv::KV_BACKEND)), "{s}");
        // a second one beside it, at the next free pool NSID (5 holds the zoned namespace), unless the first took the whole shared store
        let s = ssd.shell_exec("ns create 30000 kv").await;
        if nvme_rs::kv::KV_SHARED_CAP.is_some() {
            assert!(s.contains("create failed: Namespace Insufficient Capacity"), "{s}");
        } else {
            assert!(s.contains("created key-value namespace 6"), "{s}");
            assert!(ssd.shell_exec("ns delete 6 confirm").await.contains("deleted namespace 6"));
        }
        assert!(ssd.shell_exec("ns delete 4 confirm").await.contains("deleted namespace 4"));
        let s = ssd.shell_exec("ns create 30000 kv").await;
        assert!(s.contains(&format!("created key-value namespace 4 (30000 bytes of keys + values, {})", nvme_rs::kv::KV_BACKEND)), "{s}");
        assert!(ssd.shell_exec("ns").await.contains("key-value, 30000 bytes"));
        assert!(ssd.shell_exec("kv").await.contains("namespace 4: 0 keys, 0 of 30000 bytes used"));
    });
}

// ---- the key-value namespace -------------------------------------------------------------------------------------------

/// NSID 4 is deleted, created again with the capacity given in the create data, and survives a power cycle with it.  It takes no LBAs.
#[cfg(all(not(feature = "kv-stub"), any(feature = "kv-nand", feature = "kv-redb-file")))] // a backend that keeps the keys
#[test]
fn the_key_value_namespace_is_sized_at_create() {
    let ssd = common::with_kv_zns(Ssd::new());
    let cap = 20_000u64;
    run(&ssd, async {
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nsze, KV_CAPACITY, "the first one");
        ssd.kv_store(b"old", b"value").await.unwrap();
        assert_eq!(ssd.ns_delete(common::KV_NSID).await, Ok(()));
        assert_eq!(ssd.ns_delete(common::KV_NSID).await, Err(NvmeStatus::INVALID_NAMESPACE), "already gone");
        assert!(!ssd.identify_ns_list(0).await.unwrap().contains(&common::KV_NSID));
        assert!(!ssd.identify_allocated_ns_list(0).await.unwrap().contains(&common::KV_NSID));
        assert_eq!(ssd.nvm_capacity().await.unwrap().1, 0, "it held no LBAs");
        assert_eq!(ssd.kv_set_ednek(true).await, Err(NvmeStatus::INVALID_NAMESPACE));
        assert_eq!(ssd.kv_store(b"k", b"v").await, Err(NvmeStatus::INVALID_NAMESPACE));

        // bad create data, and a capacity over the maximum
        assert_eq!(ssd.ns_create_kv(0).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.ns_create_raw(&build_ns_create_data(cap, cap - 1), CSI_KV).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.ns_create_kv(KV_CAPACITY_MAX + 1).await, Err(NvmeStatus::NS_INSUFFICIENT_CAPACITY));

        assert_eq!(ssd.ns_create_kv(cap).await, Ok(common::KV_NSID));
        // another one is a namespace of its own: the first one's capacity and keys are not its
        let second = ssd.ns_create_kv(cap).await.expect("a second key-value namespace");
        ssd.ns_delete(second).await.unwrap();
        let id = ssd.kv_identify_namespace().await.unwrap();
        assert_eq!((id.nsze, id.nuse), (cap, 0));
        assert_eq!(ssd.kv_retrieve(b"old").await.unwrap_err(), NvmeStatus::KV_KEY_DOES_NOT_EXIST, "a new namespace is empty");
        assert_eq!(ssd.kv_get_ednek().await, Ok(false));

        // the capacity is the new one: 2 x 9000-byte values fit, a third does not
        let v = vec![0x5Au8; 9000];
        ssd.kv_store(b"a", &v).await.unwrap();
        ssd.kv_store(b"b", &v).await.unwrap();
        assert_eq!(ssd.kv_store(b"c", &v).await, Err(NvmeStatus::CAPACITY_EXCEEDED));
        // a new NGUID
        let d = ssd.identify_ns_descriptors(common::KV_NSID).await.unwrap();
        assert!(d.iter().any(|(t, v)| *t == NIDT_NGUID && v.starts_with(b"SSDEMU-4.2")), "generation 2: {d:?}");
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nsze, cap, "the table keeps the new size");
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, 2 * (1 + 9000));
        assert_eq!(ssd.kv_retrieve(b"b").await.unwrap(), vec![0x5Au8; 9000], "and the store its keys");
        // deleting and creating again starts from nothing
        ssd.ns_delete(common::KV_NSID).await.unwrap();
        assert_eq!(ssd.ns_create_kv(cap).await, Ok(common::KV_NSID));
        assert_eq!(ssd.kv_retrieve(b"b").await.unwrap_err(), NvmeStatus::KV_KEY_DOES_NOT_EXIST);
    });
}

// ---- the compute, memory and zoned namespaces -----------------------------------------------------------------------

/// Create data for a namespace of `n` (blocks or bytes).
fn create_data(n: u64) -> Vec<u8> {
    build_ns_create_data(n, n)
}

#[cfg(all(feature = "zns", feature = "cs"))]
#[test]
fn the_zoned_compute_and_memory_namespaces_can_be_deleted_and_created_again() {
    use nvme_rs::zns::NSZE_BLOCKS;
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let gen0 = ssd.identify_ns_descriptors(common::ZNS_NSID).await.unwrap();
        ssd.zns_write(0, &[0x5A; PAGE_SIZE]).await.unwrap();
        ssd.slm_write(0, &[7; 16]).await.unwrap();
        ssd.cp_activate(0).await.unwrap();
        let _ = ssd.changed_ns_list(false).await;
        // one at a time; each leaves the active and allocated lists, and is reported changed
        assert_eq!(ssd.ns_delete(common::ZNS_NSID).await, Ok(()));
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4]);
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![1, 2, 3, 4]);
        assert_eq!(ssd.changed_ns_list(false).await.unwrap(), vec![common::ZNS_NSID]);
        assert_eq!(ssd.zns_read(0, 1).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE, "I/O to a deleted namespace");
        assert_eq!(ssd.ns_delete(common::ZNS_NSID).await, Err(NvmeStatus::INVALID_NAMESPACE), "deleted already");
        // the compute and memory namespaces are not Namespace Management's (CP 1.2 section 4.1.7, SLM 1.2 section 4.1.8)
        assert_eq!(ssd.ns_delete(NSID_COMPUTE).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.ns_delete(NSID_SLM).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4]);
        assert_eq!(ssd.changed_ns_list(false).await.unwrap(), Vec::<u32>::new());
        // created again with their command sets: zoned ones of whole zones, as many as the zones hold
        assert_eq!(ssd.ns_create_raw(&create_data(ZNS_ZONE_SIZE + 1), CSI_ZNS).await, Err(NvmeStatus::INVALID_FIELD), "part of a zone");
        if ZNS_ZONES >= 2 {
            let half = (ZNS_ZONES as u64 / 2) * ZNS_ZONE_SIZE;
            let a = ssd.ns_create_raw(&create_data(half), CSI_ZNS).await.unwrap();
            let b = ssd.ns_create_raw(&create_data(NSZE_BLOCKS - half), CSI_ZNS).await.unwrap();
            assert_eq!(ssd.ns_create_raw(&create_data(ZNS_ZONE_SIZE), CSI_ZNS).await, Err(NvmeStatus::NS_INSUFFICIENT_CAPACITY), "every zone is taken");
            ssd.ns_delete(b).await.unwrap();
            ssd.ns_delete(a).await.unwrap();
        }
        assert_eq!(ssd.ns_create_raw(&create_data(NSZE_BLOCKS + 1), CSI_ZNS).await, Err(NvmeStatus::NS_INSUFFICIENT_CAPACITY));
        let mut f = create_data(NSZE_BLOCKS);
        f[26] = 1;
        assert_eq!(ssd.ns_create_raw(&f, CSI_ZNS).await, Err(NvmeStatus::INVALID_FORMAT));
        assert_eq!(ssd.ns_create_raw(&create_data(NSZE_BLOCKS), CSI_ZNS).await, Ok(common::ZNS_NSID));
        assert_eq!(ssd.ns_create_raw(&create_data(NSZE_BLOCKS), CSI_ZNS).await, Err(NvmeStatus::NS_INSUFFICIENT_CAPACITY), "every zone is taken");
        assert_eq!(ssd.ns_create_raw(&create_data(ssd.slm_size()), CSI_SLM).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.ns_create_raw(&create_data(1), CSI_COMPUTE).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        // empty, and a new identity
        assert_eq!(ssd.zns_read(0, 1).await.unwrap(), vec![0; PAGE_SIZE]);
        assert_eq!(ssd.zns_zone(0).await.unwrap().wp, 0, "the zones are empty");
        assert_ne!(ssd.identify_ns_descriptors(common::ZNS_NSID).await.unwrap(), gen0, "a new NGUID");
    });
}

#[cfg(all(feature = "zns", feature = "cs"))]
#[test]
fn deleting_every_namespace_takes_the_fixed_ones_too_and_survives_a_power_cycle() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.ns_delete(NSID_ALL).await.unwrap();
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![NSID_COMPUTE, NSID_SLM], "NVM, KV and zoned: all gone; compute and memory stay");
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.identify_allocated_ns_list(0).await.unwrap(), vec![NSID_COMPUTE, NSID_SLM], "the deleted ones stay deleted");
    });
}

#[test]
fn the_table_record_keeps_the_kv_and_zoned_namespaces() {
    use nvme_rs::ns::ZoneRun;
    let st = NsState::new();
    let mut t = NsTable::from_slice(&[NsEntry { nsid: 1, base: 0, nsze: 100, ncap: 100, attached: true, gen: 0, extra: 0, shared: false }]);
    t.set_kv(9, 4096);
    t.set_kv(5, 8192);
    t.set_zns(12, ZoneRun { first: 0, count: 1 });
    t.set_zns(7, ZoneRun { first: 1, count: 1 });
    st.restore((t, [0; NS_SLOTS]));
    let b = st.to_bytes();
    let (back, _) = NsState::from_bytes(&b).unwrap();
    assert_eq!(back.kvs().map(|k| (k.nsid, k.cap)).collect::<Vec<_>>(), [(5, 8192), (9, 4096)]);
    assert_eq!(back.zoned().collect::<Vec<_>>(), [(7, ZoneRun { first: 1, count: 1 }), (12, ZoneRun { first: 0, count: 1 })]);
    // a record of another format: the factory table
    assert!(NsState::from_bytes(&b[..b.len() - 3]).is_none());
    let mut old = b.clone();
    old[0] = NsState::RECORD_VERSION - 1;
    assert!(NsState::from_bytes(&old).is_none(), "the format byte is checked");
    // the last entry (zoned NSID 12) moved onto a key-value namespace's NSID, then onto the zones of NSID 7
    let n = b.len();
    let mut bad = b.clone();
    bad[n - 13] = 9;
    assert!(NsState::from_bytes(&bad).is_none(), "one namespace per NSID");
    let mut bad = b.clone();
    bad[n - 8] = 1;
    assert!(NsState::from_bytes(&bad).is_none(), "zoned runs do not overlap");

}

/// The Changed Allocated Namespace List (1Ch) lists a created namespace that is not attached, and is cleared by its own read.
#[test]
fn the_changed_allocated_list_sees_create_and_delete() {
    let ssd = common::with_kv_zns(Ssd::with_version(NvmeVersion::V2_3));
    run(&ssd, async {
        let read = |rae: bool| {
            let ssd = &ssd;
            async move {
                let buf = ssd.host_alloc(4096);
                assert!(ssd.admin(AdminCmd::get_log_page(LID_CHANGED_ALLOC_NS, NSID_ALL, buf, 4096, rae, 0)).await.status.is_success());
                ssd.host_copy_out(buf, 4096).chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).take_while(|&n| n != 0).collect::<Vec<_>>()
            }
        };
        ssd.ns_delete(1).await.unwrap(); // room
        read(false).await;
        let a = ssd.ns_create(100).await.unwrap();
        assert_eq!(read(false).await, vec![a]);
        assert!(read(false).await.is_empty(), "read clears it");
        ssd.ns_delete(a).await.unwrap();
        assert_eq!(read(false).await, vec![a]);
    });
}

/// A new drive has NSID 1 and the fixed compute and memory namespaces only: the key-value and zoned namespaces are made with Namespace
/// Management (here, the shell), at the lowest free pool NSIDs; with them absent, the whole pool is for NVM namespaces.
#[test]
fn the_factory_has_no_key_value_or_zoned_namespace() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!((ssd.kv_nsid(), ssd.zns_nsid()), (None, None));
        let l = ssd.identify_allocated_ns_list(0).await.unwrap();
        assert!(l.iter().all(|&n| n < NS_DYN_FIRST), "{l:?}");
        #[cfg(all(feature = "shell", feature = "zns"))]
        {
            let s = ssd.shell_exec("ns create zns").await;
            assert!(s.contains(&format!("created zoned namespace {NS_DYN_FIRST} ({} blocks)\n", nvme_rs::zns::NSZE_BLOCKS)), "{s}");
            assert!(ssd.shell_exec("ns create zns").await.contains("create failed: Namespace Insufficient Capacity"), "every zone is taken");
            ssd.ns_delete(NS_DYN_FIRST).await.unwrap();
        }
        // NSID 1 and every pool NSID
        ssd.ns_delete(1).await.unwrap();
        let mut got = Vec::new();
        for _ in 0..NS_SLOTS {
            got.push(ssd.ns_create(8).await.unwrap());
        }
        let want: Vec<u32> = core::iter::once(1).chain(NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT).collect();
        assert_eq!(got, want);
        assert_eq!(ssd.ns_create(8).await, Err(NvmeStatus::NS_ID_UNAVAILABLE));
    });
}

/// NSID 1 is an NVM namespace's or nobody's: with it deleted, the key-value and zoned namespaces still take pool NSIDs, and the next
/// NVM namespace gets NSID 1 back.
#[test]
fn the_key_value_and_zoned_namespaces_never_take_nsid_1() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        #[cfg(feature = "kv")]
        assert_eq!(ssd.ns_create_kv(4096).await, Ok(NS_DYN_FIRST));
        #[cfg(feature = "zns")]
        assert!(ssd.ns_create_zns().await.is_ok_and(|n| n >= NS_DYN_FIRST));
        assert_eq!(ssd.ns_create(8).await, Ok(1));
        assert_eq!(ssd.ns_kind(1), Some(NsKind::Nvm));
    });
}

/// The shell with several zoned and key-value namespaces: `ns create zns <blocks>` takes part of the zones, `zones` says which
/// namespace holds which, and `kv use` picks the namespace the `kv` commands address.
#[cfg(all(feature = "shell", feature = "zns", feature = "kv"))]
#[test]
fn the_shell_handles_several_zoned_and_key_value_namespaces() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let two = 2 * ZNS_ZONE_SIZE;
        let s = ssd.shell_exec(&format!("ns create zns {two}")).await;
        assert!(s.contains(&format!("created zoned namespace {NS_DYN_FIRST} ({two} blocks)")), "{s}");
        let s = ssd.shell_exec(&format!("ns create zns {two}")).await;
        assert!(s.contains(&format!("created zoned namespace {} ({two} blocks)", NS_DYN_FIRST + 1)), "{s}");
        assert!(ssd.shell_exec("ns create zns 1").await.contains("create failed: Invalid Field"), "whole zones");
        let s = ssd.shell_exec("zones").await;
        assert!(s.contains(&format!("nsid {NS_DYN_FIRST}: zones 0..2")) && s.contains(&format!("nsid {}: zones 2..4", NS_DYN_FIRST + 1)), "{s}");
        let s = ssd.shell_exec("ns").await;
        assert!(s.contains(&format!("nsid {}  zoned  gen 1  zones 2..4", NS_DYN_FIRST + 1)), "{s}");
        // two key-value namespaces (small enough for a store they share)
        let a = ssd.ns_create_kv(1000).await.unwrap();
        let b = ssd.ns_create_kv(1000).await.unwrap();
        assert!(ssd.shell_exec(&format!("kv use {b}")).await.contains(&format!("kv commands address namespace {b}")));
        assert!(ssd.shell_exec("kv put k in-b").await.contains("stored"));
        assert!(ssd.shell_exec(&format!("kv use {a}")).await.contains(&format!("namespace {a}")));
        assert!(!ssd.shell_exec("kv get k").await.contains("in-b"), "a has none of b's keys");
        assert!(ssd.shell_exec("kv use 1").await.contains("1 is no key-value namespace"));
    });
}
