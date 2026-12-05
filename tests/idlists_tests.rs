//! Identify CNS 16h-1Ch: namespace granularity, UUID, domain and endurance group lists, allocated namespace lists and
//! structures per command set, I/O command set data structure.  The layouts are the crate's reading from memory (unverified).
//!
//! Run:  cargo test --release --features sim --test idlists_tests


use nvme_rs::config::*;
use nvme_rs::idlists::*;
use nvme_rs::nvme::*;
use nvme_rs::{AdminCmd, Ssd};

mod common;
use common::run;

async fn id(ssd: &Ssd, cns: u8, nsid: u32, cdw11: u32) -> Result<Vec<u8>, NvmeStatus> {
    let buf = ssd.admin_host_buf();
    ssd.host_fill(buf, 4096, 0xAA);
    let mut c = AdminCmd::identify(cns, nsid, buf);
    c.cdw11 = cdw11;
    let r = ssd.admin(c).await;
    if r.status.is_success() {
        Ok(ssd.host_copy_out(buf, 4096))
    } else {
        Err(r.status)
    }
}

fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes(b[o..o + 2].try_into().unwrap())
}
fn u64_at(b: &[u8], o: usize) -> u64 {
    u64::from_le_bytes(b[o..o + 8].try_into().unwrap())
}
fn nsids(b: &[u8]) -> Vec<u32> {
    b.chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap())).take_while(|&n| n != 0).collect()
}

#[test]
fn ctratt_advertises_the_granularity_and_uuid_lists() {
    for v in NvmeVersion::ALL {
        let c = build_identify_controller(v);
        let t = u32::from_le_bytes(c[96..100].try_into().unwrap());
        assert_ne!(t & CTRATT_NS_GRANULARITY, 0, "{v:?}");
        assert_ne!(t & CTRATT_UUID_LIST, 0, "{v:?}");
        assert_ne!(t & 8, 0, "{v:?}: read recovery levels still set");
        // Endurance Groups (bit 4) from 2.0, with Identify list 19h and ENDGID in Identify Namespace
        assert_eq!(t & 16 != 0, v >= NvmeVersion::V2_0, "{v:?}: endurance groups");
    }
}

#[test]
fn namespace_granularity_list() {
    for v in NvmeVersion::ALL {
        let ssd = common::with_kv_zns(Ssd::with_version(v));
        run(&ssd, async {
            // the page is zero filled apart from the descriptor (the helper pre-fills with 0xAA)
            let b = id(&ssd, CNS_NS_GRANULARITY, 0, 0).await.unwrap();
            assert_eq!(&b[0..4], &[0; 4], "{v:?}");
            assert_eq!(b[4], 0, "{v:?}: one descriptor");
            assert_eq!(u64_at(&b, 16), PAGE_SIZE as u64, "{v:?}");
            assert_eq!(u64_at(&b, 24), PAGE_SIZE as u64, "{v:?}");
            assert!(b[32..].iter().all(|&x| x == 0), "{v:?}");
        });
    }
}

#[test]
fn uuid_list() {
    for v in NvmeVersion::ALL {
        let ssd = common::with_kv_zns(Ssd::with_version(v));
        run(&ssd, async {
            let b = id(&ssd, CNS_UUID_LIST, 0, 0).await.unwrap();
            for (i, u) in UUIDS.iter().enumerate() {
                assert_eq!(b[32 * i] & 3, 1, "{v:?}: association of UUID {}", i + 1);
                assert_eq!(&b[32 * i + 16..32 * i + 32], u, "{v:?}");
            }
            assert_ne!(UUIDS[0], UUIDS[1]);
            assert!(b[32 * UUIDS.len()..].iter().all(|&x| x == 0), "{v:?}: the rest is empty");
        });
    }
}

#[test]
fn domain_and_endurance_group_lists_exist_from_2_0() {
    for v in NvmeVersion::ALL {
        let ssd = common::with_kv_zns(Ssd::with_version(v));
        run(&ssd, async {
            if v < NvmeVersion::V2_0 {
                for cns in [CNS_DOMAIN_LIST, CNS_ENDURANCE_GROUP_LIST, CNS_ALLOC_NS_LIST_CS, CNS_ALLOC_NS_CS, CNS_IO_CMD_SET] {
                    assert_eq!(id(&ssd, cns, 1, 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "{v:?} CNS {cns:#x}");
                }
                return;
            }
            let b = id(&ssd, CNS_ENDURANCE_GROUP_LIST, 0, 0).await.unwrap();
            assert_eq!((u16_at(&b, 0), u16_at(&b, 2), u16_at(&b, 4)), (1, ENDURANCE_GROUP_ID, 0), "{v:?}");
            let b = id(&ssd, CNS_ENDURANCE_GROUP_LIST, 0, ENDURANCE_GROUP_ID as u32 + 1).await.unwrap();
            assert_eq!((u16_at(&b, 0), u16_at(&b, 2)), (0, 0), "{v:?}: nothing at or above 2");
            let b = id(&ssd, CNS_ENDURANCE_GROUP_LIST, 0, ENDURANCE_GROUP_ID as u32).await.unwrap();
            assert_eq!(u16_at(&b, 0), 1, "{v:?}: the starting id is included");

            let total = LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64;
            let b = id(&ssd, CNS_DOMAIN_LIST, 0, 0).await.unwrap();
            assert_eq!((u16_at(&b, 0), u16_at(&b, 16)), (1, DOMAIN_ID), "{v:?}");
            assert_eq!((u64_at(&b, 32), u64_at(&b, 64)), (total, total), "{v:?}: total and max endurance group capacity");
            assert_eq!(u64_at(&b, 48), 0, "{v:?}: NS 1 takes everything");
            assert!(b[144..].iter().all(|&x| x == 0), "{v:?}: one entry");
            let b = id(&ssd, CNS_DOMAIN_LIST, 0, DOMAIN_ID as u32 + 1).await.unwrap();
            assert_eq!(u16_at(&b, 0), 0, "{v:?}");

            // free capacity follows the namespaces
            ssd.ns_delete(1).await.unwrap();
            let b = id(&ssd, CNS_DOMAIN_LIST, 0, 0).await.unwrap();
            assert_eq!(u64_at(&b, 48), total, "{v:?}: everything free");
            let n = ssd.ns_create(500).await.unwrap();
            let b = id(&ssd, CNS_DOMAIN_LIST, 0, 0).await.unwrap();
            assert_eq!(u64_at(&b, 48), total - 500 * PAGE_SIZE as u64, "{v:?}: after creating NS {n}");
        });
    }
}

#[test]
fn allocated_namespace_lists_per_command_set() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        let a = ssd.ns_create(100).await.unwrap();
        let d = ssd.ns_create(100).await.unwrap(); // allocated and attached
        ssd.ns_attach(d).await.unwrap();
        let all = nsids(&id(&ssd, CNS_ALLOC_NS_LIST, 0, 0).await.unwrap());
        assert!(all.contains(&a) && all.contains(&d), "{all:?}");
        let nvm = nsids(&id(&ssd, CNS_ALLOC_NS_LIST_CS, 0, (CSI_NVM as u32) << 24).await.unwrap());
        assert!(nvm.contains(&a) && nvm.contains(&d), "allocated, attached or not: {nvm:?}");
        // the fixed namespaces appear under their own command set only
        let mut seen = vec![];
        for (csi, fixed) in [(CSI_COMPUTE, 2u32), (CSI_SLM, 3), (CSI_KV, 4), (CSI_ZNS, 5)] {
            match id(&ssd, CNS_ALLOC_NS_LIST_CS, 0, (csi as u32) << 24).await {
                Ok(b) => {
                    let l = nsids(&b);
                    assert!(l.iter().all(|&n| ssd.ns_kind(n).map(nvme_rs::ns::NsKind::csi) == Some(csi)), "CSI {csi}: {l:?}");
                    assert_eq!(l, vec![fixed], "CSI {csi}: just its fixed namespace");
                    seen.push((csi, l));
                }
                Err(e) => assert_eq!(e, NvmeStatus::INVALID_FIELD, "CSI {csi} is not in this build"),
            }
        }
        for (csi, l) in &seen {
            assert!(!l.contains(&a) && !l.contains(&d), "CSI {csi}: NVM namespaces do not show");
            assert!(!nvm.iter().any(|n| l.contains(n)), "CSI {csi}: no overlap with NVM");
        }
        // the list starts above the NSID in the command
        let after = nsids(&id(&ssd, CNS_ALLOC_NS_LIST_CS, a, (CSI_NVM as u32) << 24).await.unwrap());
        assert!(!after.contains(&a) && after.contains(&d));
        // a command set that does not exist
        assert_eq!(id(&ssd, CNS_ALLOC_NS_LIST_CS, 0, 0x7F << 24).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        // deleting removes it
        ssd.ns_delete(a).await.unwrap();
        assert!(!nsids(&id(&ssd, CNS_ALLOC_NS_LIST_CS, 0, 0).await.unwrap()).contains(&a));
    });
}

#[test]
fn allocated_namespace_structure_per_command_set() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        let a = ssd.ns_create(100).await.unwrap(); // allocated, not attached
        let nvm = (CSI_NVM as u32) << 24;
        // 05h wants an active namespace; 1Bh takes an allocated one
        assert_eq!(id(&ssd, CNS_NVM_NAMESPACE, a, nvm).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        let b = id(&ssd, CNS_ALLOC_NS_CS, a, nvm).await.unwrap();
        // the same NVM specific structure as an attached namespace has: the PI fields (LBSTM, PIC, ELBAF, with `pi`) and the read and
        // large-deallocate hints (NVM Command Set 1.2 Figure 118); nothing past them
        assert!(b[288..].iter().all(|&x| x == 0), "nothing past the hints");
        assert_ne!(u32::from_le_bytes(b[268..272].try_into().unwrap()), 0, "NPDGL");
        // the command set must match the namespace
        assert_eq!(id(&ssd, CNS_ALLOC_NS_CS, a, (CSI_ZNS as u32) << 24).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        // a managed NSID that is not allocated: zero filled
        let free = (NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT).find(|&n| ssd.ns_kind(n).is_none()).unwrap();
        assert!(id(&ssd, CNS_ALLOC_NS_CS, free, nvm).await.unwrap().iter().all(|&x| x == 0));
        assert_eq!(id(&ssd, CNS_ALLOC_NS_CS, free, 0x7F << 24).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        // out of range
        assert_eq!(id(&ssd, CNS_ALLOC_NS_CS, 0, nvm).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(id(&ssd, CNS_ALLOC_NS_CS, 99, nvm).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        // a fixed namespace that is not in this build is invalid; one that is gives its structure
        for (nsid, csi) in [(2u32, CSI_COMPUTE), (3, CSI_SLM), (4, CSI_KV), (5, CSI_ZNS)] {
            let cs = (csi as u32) << 24;
            match ssd.ns_kind(nsid) {
                Some(_) => {
                    let b = id(&ssd, CNS_ALLOC_NS_CS, nsid, cs).await.unwrap();
                    let same = id(&ssd, CNS_NVM_NAMESPACE, nsid, cs).await.unwrap();
                    assert_eq!(b, same, "NS {nsid}: same structure as 05h");
                    assert_eq!(id(&ssd, CNS_ALLOC_NS_CS, nsid, nvm).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "NS {nsid}");
                }
                None => assert_eq!(id(&ssd, CNS_ALLOC_NS_CS, nsid, cs).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE, "NS {nsid}"),
            }
        }
    });
}

#[test]
fn io_command_set_data_structure() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let b = id(&ssd, CNS_IO_CMD_SET, 0, 0).await.unwrap();
        let v0 = u64_at(&b, 0);
        assert_eq!(v0, command_set_bits());
        assert_eq!(v0 & 1, 1, "NVM command set");
        assert_eq!(v0 >> CSI_KV & 1 == 1, cfg!(feature = "kv"));
        assert_eq!(v0 >> CSI_ZNS & 1 == 1, cfg!(feature = "zns"));
        assert_eq!(v0 >> CSI_SLM & 1 == 1, cfg!(feature = "cs"));
        assert_eq!(v0 >> CSI_COMPUTE & 1 == 1, cfg!(feature = "cs"));
        let (combos, n) = combinations();
        assert!(n >= 2, "the full set and at least one smaller one");
        for (k, c) in combos.iter().take(n).enumerate() {
            assert_eq!(u64_at(&b, 8 * k), *c);
        }
        assert!(b[8 * n..4096].iter().all(|&x| x == 0), "nothing after the combinations");
        // every command set it claims has a namespace in the allocated list for that CSI
        for csi in 0..64u8 {
            if v0 >> csi & 1 == 1 {
                assert!(id(&ssd, CNS_ALLOC_NS_LIST_CS, 0, (csi as u32) << 24).await.is_ok(), "CSI {csi}");
            }
        }
    });
}
