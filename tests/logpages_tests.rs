//! Log pages 09h, 0Ah, 0Bh, 0Ch, 0Fh, 10h, 11h, 13h, 14h, 15h, 16h, 18h, 19h: contents, errors, and no heap allocation on the
//! firmware side.  Layouts are the crate's reading from memory (unverified).
//!
//! Run:  cargo test --release --features sim,mctp --test logpages_tests -- --nocapture

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use nvme_rs::config::*;
use nvme_rs::idlists::*;
use nvme_rs::logpages::*;
use nvme_rs::nvme::*;
use nvme_rs::{AdminCmd, Ssd, Status};

thread_local! {
    static COUNT: Cell<u64> = const { Cell::new(0) };
    static ON: Cell<bool> = const { Cell::new(false) };
    /// Allocations made on a firmware worker's stack (as opposed to the host helper code of this crate, which models the host).
    static FW_COUNT: Cell<u64> = const { Cell::new(0) };
}

struct Counting;

/// Count one allocation, unless it comes from the simulator's own scheduler (test infrastructure, not firmware).
fn note() {
    let _ = ON.try_with(|on| {
        if on.get() {
            on.set(false); // the backtrace allocates
            let bt = std::backtrace::Backtrace::force_capture().to_string();
            if !bt.contains("sim::advance_to_next") {
                if std::env::var_os("ALLOC_BT").is_some() {
                    // debugging aid: where does the allocation come from?
                    let lines: Vec<&str> = bt.lines().filter(|l| (l.contains("nvme_rs") || l.contains("at ./src")) && !l.contains("logpages_tests")).take(8).collect();
                    eprintln!("ALLOC from: {lines:#?}");
                }
                let _ = COUNT.try_with(|c| c.set(c.get() + 1));
                if ["Ssd>::worker::{closure", "Ssd>::admin_task", "Ssd>::selftest_task", "Ssd>::bg_task", "Ssd>::dispatcher", "Ssd>::irq_coalescer", "Ssd>::regs_task"].iter().any(|t| bt.contains(t)) {
                    let _ = FW_COUNT.try_with(|c| c.set(c.get() + 1));
                }
            }
            on.set(true);
        }
    });
}

// SAFETY: every method forwards to an allocator that meets `GlobalAlloc`\'s contract and only counts what it returns.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            note();
            System.alloc(l)
        }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            System.dealloc(p, l);
        }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            note();
            System.realloc(p, l, n)
        }
    }
}

#[global_allocator]
static A: Counting = Counting;



mod common;
use common::run;

/// Get Log Page with a log specific identifier (CDW11 bits 31:16) and log specific parameter (CDW10 bits 11:8).
async fn log(ssd: &Ssd, lid: u8, lsi: u16, lsp: u8) -> Result<Vec<u8>, NvmeStatus> {
    let buf = ssd.admin_host_buf();
    ssd.host_fill(buf, 4096, 0); // only the bytes the log reports are written
    let mut c = AdminCmd::get_log_page(lid, NSID_ALL, buf, 4096, true, 0);
    c.cdw10 |= (lsp as u32) << 8;
    c.cdw11 |= (lsi as u32) << 16;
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
fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}
fn u64_at(b: &[u8], o: usize) -> u64 {
    u64::from_le_bytes(b[o..o + 8].try_into().unwrap())
}

const ALL_LIDS: [(u8, NvmeVersion); 12] = [
    (LID_ENDURANCE_GROUP_INFO, NvmeVersion::V1_4),
    (LID_PREDICTABLE_LATENCY, NvmeVersion::V1_4),
    (LID_PREDICTABLE_LATENCY_EVENTS, NvmeVersion::V1_4),
    (LID_ANA, NvmeVersion::V1_4),
    (LID_ENDURANCE_GROUP_EVENTS, NvmeVersion::V1_4),
    (LID_MEDIA_UNIT_STATUS, NvmeVersion::V2_0),
    (LID_CAPACITY_CONFIGS, NvmeVersion::V2_0),
    (LID_MI_COMMANDS, NvmeVersion::V2_0),
    (LID_LOCKDOWN, NvmeVersion::V2_0),
    (LID_BOOT_PARTITION, NvmeVersion::V2_0),
    (LID_ROTATIONAL_MEDIA, NvmeVersion::V2_1),
    (LID_MGMT_ADDRESS_LIST, NvmeVersion::V2_1),
];

#[test]
fn listed_by_version_and_readable() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let lids = ssd.supported_log_pages().await.unwrap_or_default();
            for (lid, since) in ALL_LIDS {
                let want = v >= since && (cfg!(feature = "mctp") || !matches!(lid, LID_MI_COMMANDS | LID_MGMT_ADDRESS_LIST));
                if v >= NvmeVersion::V2_0 {
                    assert_eq!(lids.contains(&lid), want, "{v:?}: LID {lid:#x} listed");
                }
                // EGID / NVM set 1 are the valid identifiers for the pages that take one
                let r = log(&ssd, lid, 1, 0).await;
                assert_eq!(r.is_ok(), want, "{v:?}: LID {lid:#x} {r:?}");
                if !want {
                    assert_eq!(r.unwrap_err(), NvmeStatus::INVALID_LOG_PAGE, "{v:?}: LID {lid:#x}");
                }
            }
        });
    }
}

#[test]
fn endurance_group_information() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let total = LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64;
        let b = log(&ssd, LID_ENDURANCE_GROUP_INFO, ENDURANCE_GROUP_ID, 0).await.unwrap();
        assert_eq!(b[0] & 0x0D, b[0], "critical warning bits");
        assert_eq!(b[3], 100, "available spare");
        assert_eq!(u16_at(&b, 6), DOMAIN_ID);
        assert_eq!(u64_at(&b, 160), total, "total capacity");
        assert_eq!(u64_at(&b, 176), 0, "NS 1 takes everything");
        assert_eq!(u64_at(&b, 168), 0, "high half of the 128-bit field");
        assert!(u64_at(&b, 32) > 0, "endurance estimate");
        assert_eq!(u64_at(&b, 64), 0, "nothing written yet");
        let hb = ssd.host_alloc(PAGE_SIZE * 8);
        ssd.host_fill(hb, PAGE_SIZE * 8, 0x5A);
        for l in 0..8 {
            assert_eq!(ssd.write_ns(1, 100 + l, 1, hb).await, Status::Success);
        }
        assert_eq!(ssd.read_ns(1, 100, 1, hb).await, Status::Success);
        let b2 = log(&ssd, LID_ENDURANCE_GROUP_INFO, ENDURANCE_GROUP_ID, 0).await.unwrap();
        assert!(u64_at(&b2, 64) > 0, "data units written");
        assert!(u64_at(&b2, 112) >= 8, "host write commands");
        assert!(u64_at(&b2, 96) >= 1, "host read commands");
        // media units written follows the flash programs (needs a flush to reach the media)
        ssd.flush().await;
        let b3 = log(&ssd, LID_ENDURANCE_GROUP_INFO, ENDURANCE_GROUP_ID, 0).await.unwrap();
        assert!(u64_at(&b3, 80) > 0, "media units written");
        // the unallocated capacity follows Namespace Management
        ssd.ns_delete(1).await.unwrap();
        assert_eq!(u64_at(&log(&ssd, LID_ENDURANCE_GROUP_INFO, ENDURANCE_GROUP_ID, 0).await.unwrap(), 176), total);
        // only the group that exists
        for bad in [0, 2, 0xFFFF] {
            assert_eq!(log(&ssd, LID_ENDURANCE_GROUP_INFO, bad, 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "EGID {bad}");
        }
    });
}

#[test]
fn predictable_latency_and_event_pages_are_empty() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = log(&ssd, LID_PREDICTABLE_LATENCY, NVM_SET_ID, 0).await.unwrap();
        assert_eq!(b[0], 0, "no predictable latency window");
        assert_eq!(u16_at(&b, 8), NVM_SET_ID);
        assert!(b[10..512].iter().all(|&x| x == 0));
        for bad in [0, 2] {
            assert_eq!(log(&ssd, LID_PREDICTABLE_LATENCY, bad, 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "set {bad}");
        }
        for lid in [LID_PREDICTABLE_LATENCY_EVENTS, LID_ENDURANCE_GROUP_EVENTS] {
            let b = log(&ssd, lid, 0, 0).await.unwrap();
            assert_eq!(u64_at(&b, 0), 0, "LID {lid:#x}: no events");
            assert!(b.iter().all(|&x| x == 0));
        }
    });
}

#[test]
fn ana_log_lists_the_active_namespaces_in_one_optimized_group() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        let ids = ssd.identify_ns_list(0).await.unwrap();
        let b = log(&ssd, LID_ANA, 0, 0).await.unwrap();
        assert_eq!(u64_at(&b, 0), 0, "change count");
        assert_eq!(u16_at(&b, 8), 1, "one group");
        assert_eq!((u32_at(&b, 16), u32_at(&b, 20), b[32]), (ANA_GROUP_ID, ids.len() as u32, ANA_OPTIMIZED));
        let got: Vec<u32> = (0..ids.len()).map(|i| u32_at(&b, 48 + 4 * i)).collect();
        assert_eq!(got, ids);
        assert_eq!(u32_at(&b, 48 + 4 * ids.len()), 0);
        // return group descriptors only (LSP bit 0): the count stays, the ids go
        let g = log(&ssd, LID_ANA, 0, 1).await.unwrap();
        assert_eq!(u32_at(&g, 20), ids.len() as u32);
        assert!(g[48..].iter().all(|&x| x == 0));
        // a created and attached namespace joins the group
        ssd.ns_delete(1).await.unwrap();
        let n = ssd.ns_create(100).await.unwrap();
        let detached = log(&ssd, LID_ANA, 0, 0).await.unwrap();
        assert!(!(0..16).any(|i| u32_at(&detached, 48 + 4 * i) == n), "allocated but not attached");
        ssd.ns_attach(n).await.unwrap();
        let b = log(&ssd, LID_ANA, 0, 0).await.unwrap();
        assert!((0..16).any(|i| u32_at(&b, 48 + 4 * i) == n));
        assert_eq!(u32_at(&b, 20), ssd.identify_ns_list(0).await.unwrap().len() as u32);
    });
}

#[test]
fn media_units_capacity_configs_boot_partition_and_rotational_media() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        let b = log(&ssd, LID_MEDIA_UNIT_STATUS, 0, 0).await.unwrap();
        assert_eq!((u16_at(&b, 0), u16_at(&b, 2)), (NUM_CHANNELS as u16, NUM_CHANNELS as u16));
        for ch in 0..NUM_CHANNELS {
            let d = 16 + 16 * ch;
            assert_eq!(u16_at(&b, d), ch as u16);
            assert_eq!((u16_at(&b, d + 2), u16_at(&b, d + 4), u16_at(&b, d + 6)), (DOMAIN_ID, ENDURANCE_GROUP_ID, NVM_SET_ID));
            assert_eq!((b[d + 10], b[d + 12], b[d + 13]), (100, 1, ch as u8));
        }
        assert!(b[16 + 16 * NUM_CHANNELS..].iter().all(|&x| x == 0));

        let total = LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64;
        let b = log(&ssd, LID_CAPACITY_CONFIGS, 0, 0).await.unwrap();
        assert_eq!((b[0], u16_at(&b, 16), u16_at(&b, 18)), (1, CAPACITY_CONFIG_ID, 1));
        assert_eq!((u64_at(&b, 64), u64_at(&b, 112)), (total, total));
        assert_eq!(u64_at(&b, 80), (TOTAL_PAGES - LOGICAL_BLOCKS) as u64 * PAGE_SIZE as u64, "spare = the over-provisioned part");
        assert!(log(&ssd, LID_CAPACITY_CONFIGS, DOMAIN_ID, 0).await.is_ok());
        assert_eq!(log(&ssd, LID_CAPACITY_CONFIGS, 7, 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD);

        let b = log(&ssd, LID_BOOT_PARTITION, 0, 0).await.unwrap();
        assert_eq!(b[0], LID_BOOT_PARTITION);
        if cfg!(feature = "bootpart") {
            assert_eq!(&b[4..8], &1u32.to_le_bytes(), "BPINFO: BPSZ 1, no read, BP0 active");
            assert!(b[8..].iter().all(|&x| x == 0));
        } else {
            assert!(b[1..].iter().all(|&x| x == 0), "no boot partition");
        }

        let b = log(&ssd, LID_ROTATIONAL_MEDIA, ENDURANCE_GROUP_ID, 0).await.unwrap();
        assert_eq!(u16_at(&b, 0), ENDURANCE_GROUP_ID);
        assert!(b[2..].iter().all(|&x| x == 0), "no spindles");
        assert_eq!(log(&ssd, LID_ROTATIONAL_MEDIA, 2, 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
    });
}

#[cfg(feature = "mctp")]
#[test]
fn mi_commands_and_management_addresses() {
    use nvme_rs::mctp::*;
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        let b = log(&ssd, LID_MI_COMMANDS, 0, 0).await.unwrap();
        for op in 0..=MI_SHUTDOWN {
            assert_eq!(u32_at(&b, 4 * op as usize) & 1, 1, "MI opcode {op:#x} supported");
        }
        assert_eq!(u32_at(&b, 4 * MI_CONFIG_SET as usize) & CE_CCC, CE_CCC);
        assert_eq!(u32_at(&b, 4 * MI_SUBSYSTEM_HEALTH as usize) & CE_CCC, 0, "a read changes nothing");
        assert!(b[4 * (MI_SHUTDOWN as usize + 1)..].iter().all(|&x| x == 0));

        // no address until the bus owner assigns an endpoint id
        assert_eq!(log(&ssd, LID_MGMT_ADDRESS_LIST, 0, 0).await.unwrap()[0], 0);
        let r = ssd.mctp_control_request(0, 0x0A, CTL_SET_EID, &[0, 0x1D]).await.unwrap();
        assert_eq!(r[3], CC_SUCCESS);
        let b = log(&ssd, LID_MGMT_ADDRESS_LIST, 0, 0).await.unwrap();
        assert_eq!((b[0], b[16], b[17], b[18]), (1, MAT_MCTP_EID, 1, 0x1D));
    });
}

#[test]
fn lockdown_log_lists_the_prohibited_commands() {
    use nvme_rs::lockdown::*;
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        assert_eq!(u32_at(&log(&ssd, LID_LOCKDOWN, 0, 0).await.unwrap(), 0), 0);
        assert!(ssd.lockdown(SCP_SET_FEATURES, true, 0, 0x0D).await.status.is_success());
        assert!(ssd.lockdown(SCP_MI, true, 1, 0x07).await.status.is_success());
        let b = log(&ssd, LID_LOCKDOWN, 0, 0).await.unwrap();
        assert_eq!(u32_at(&b, 0), 2);
        let mut e: Vec<(u8, u8, u8)> = (0..2).map(|i| (b[16 + 8 * i], b[17 + 8 * i], b[18 + 8 * i])).collect();
        e.sort();
        assert_eq!(e, vec![(SCP_SET_FEATURES, 0x0D, IFC_INBAND), (SCP_MI, 0x07, IFC_OOB)]);
        assert!(b[32..].iter().all(|&x| x == 0));
        // allowing it again removes the entry
        assert!(ssd.lockdown(SCP_MI, false, 1, 0x07).await.status.is_success());
        assert_eq!(u32_at(&log(&ssd, LID_LOCKDOWN, 0, 0).await.unwrap(), 0), 1);
    });
}

#[cfg(feature = "pwrmeas")]
fn pm(ssd: &Ssd, cdw11: u32) -> impl std::future::Future<Output = nvme_rs::AdminCqe> + '_ {
    ssd.admin(AdminCmd::set_features(nvme_rs::pwrmeas::FID_POWER_MEASUREMENT, cdw11, false))
}

/// Power Measurement (Base 2.3 section 8.1.19.1): Feature 25h starts and stops collection; log 25h reports the count, the average and
/// maximum interval power and the histogram; a stop time ends it; the record survives a power cycle.
#[test]
#[cfg(feature = "pwrmeas")]
fn power_measurement_collects_while_enabled() {
    use nvme_rs::pwrmeas::*;
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        let id = ssd.identify_csi(1, 0, 0).await.unwrap();
        assert_ne!(u32_at(&id, 96) & CTRATT_PMS, 0, "PMS");
        assert_eq!(u16::from_le_bytes([id[392], id[393]]), IPMSR);
        // never measured: all zero but the constant fields
        let b = log(&ssd, LID_POWER_MEASUREMENT, 0, 0).await.unwrap();
        assert_eq!((b[1], u32_at(&b, 4), u32_at(&b, 8)), (0, 64, 0));
        assert_eq!((u16::from_le_bytes([b[26], b[27]]), u16::from_le_bytes([b[28], b[29]])), (250, NPHDS as u16));
        // a type other than total power, a reserved action, the save bit: refused
        assert_eq!(pm(&ssd, 1 | 1 << 4).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(pm(&ssd, 2).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.admin(AdminCmd::set_features(FID_POWER_MEASUREMENT, 1, true)).await.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        // start, with a 1 minute stop time
        assert!(pm(&ssd, 1 | 1 << 16).await.status.is_success());
        let g = ssd.admin(AdminCmd::get_features(FID_POWER_MEASUREMENT, 0)).await;
        assert_eq!(g.dw0, 1 << 16 | 1 << 8 | 1, "SMTR 1, PMGN 1, PME");
        embassy_time::Timer::after_secs(10).await;
        let b = log(&ssd, LID_POWER_MEASUREMENT, 0, 0).await.unwrap();
        assert_eq!(b[2] & 1, 1, "PME");
        assert_eq!(b[2] & 4, 4, "estimated");
        assert_eq!(u32_at(&b, 8), 10, "one measurement a second");
        let nphd = u16::from_le_bytes([b[12], b[13]]) as usize;
        assert!(nphd > 0 && u32_at(&b, 4) as usize == 64 + 8 * nphd);
        let counts: u32 = (0..nphd).map(|i| u32_at(&b, 64 + 8 * i)).sum();
        assert_eq!(counts, 10, "the histogram holds every measurement");
        assert_eq!(u32_at(&b, 64 + 4), 2 << 16, "descriptor 0 starts at 0 W");
        let (avg, max) = (u32_at(&b, 40) & 0xFFFF, u32_at(&b, 44) & 0xFFFF);
        assert!(avg > 0 && avg <= max && max <= 900, "{avg} {max} (0.01 W)");
        // the stop time ends it after 60 measurements
        embassy_time::Timer::after_secs(70).await;
        let b = log(&ssd, LID_POWER_MEASUREMENT, 0, 0).await.unwrap();
        assert_eq!((b[2] & 1, u32_at(&b, 8), u16::from_le_bytes([b[14], b[15]])), (0, 60, 0));
        assert_ne!(u64::from_le_bytes(b[16..24].try_into().unwrap()), 0, "SMTS");
        // start again: a new generation, the count from 0; stop
        assert!(pm(&ssd, 1).await.status.is_success());
        embassy_time::Timer::after_secs(3).await;
        assert!(pm(&ssd, 0).await.status.is_success());
        let b = log(&ssd, LID_POWER_MEASUREMENT, 0, 0).await.unwrap();
        assert_eq!((b[1], b[2] & 1, u32_at(&b, 8)), (2, 0, 3));
        assert!(pm(&ssd, 0).await.status.is_success(), "stopping when stopped is not an error");
    });
    // the log survives a power cycle
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let b = log(&ssd, LID_POWER_MEASUREMENT, 0, 0).await.unwrap();
        assert_eq!((b[1], u32_at(&b, 8)), (2, 3));
    });
}

// ---- no heap ----------------------------------------------------------------------------------

#[test]
fn log_pages_stay_off_the_heap() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    let rows = run(&ssd, async {
        let mut rows: Vec<(String, u64)> = Vec::new();
        // warm up: the first host command sizes the stand-in queues
        for (lid, _) in ALL_LIDS {
            let _ = log(&ssd, lid, 1, 0).await;
        }
        let _ = ssd.lockdown(nvme_rs::lockdown::SCP_SET_FEATURES, true, 0, 0x0D).await;
        let _ = ssd.mctp_control_request(0, 0x0A, nvme_rs::mctp::CTL_SET_EID, &[0, 0x1D]).await;
        for (lid, _) in ALL_LIDS {
            let buf = ssd.admin_host_buf();
            let mut c = AdminCmd::get_log_page(lid, NSID_ALL, buf, 4096, true, 0);
            c.cdw11 |= 1 << 16;
            FW_COUNT.with(|c| c.set(0));
            ON.with(|o| o.set(true));
            let r = ssd.admin(c).await;
            ON.with(|o| o.set(false));
            assert!(r.status.is_success(), "LID {lid:#x}");
            rows.push((format!("LID {lid:#04x}"), FW_COUNT.with(Cell::get)));
        }
        rows
    });
    let mut bad = 0;
    for (n, c) in &rows {
        eprintln!("{c:3}  {n}");
        bad += c;
    }
    assert_eq!(bad, 0, "log pages allocated");
}
