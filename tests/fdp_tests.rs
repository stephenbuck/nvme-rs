//! Flexible Data Placement (`src/features/fdp.rs`): enable rules, configurations, placement handle lists, placed writes,
//! Reclaim Unit Handle Update, status, usage, statistics and events, both isolation modes, and the write amplification of a
//! hot / cold workload with and without placement.  Layouts are the crate's reading of the kernel / libnvme / SPDK headers.
//!
//! Run:  cargo test --release --features sim --test fdp_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::fdp::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{AdminCmd, Ssd, Status};

mod common;
use common::run;

/// Delete the default namespace, enable FDP configuration `cfg`, create and attach a namespace of `blocks` with `handles`.
async fn setup(ssd: &Ssd, cfg: u8, blocks: u64, handles: &[u16]) -> u32 {
    ssd.ns_delete(1).await.unwrap();
    assert_eq!(ssd.fdp_set(true, cfg).await, NvmeStatus::SUCCESS);
    let n = ssd.ns_create_fdp(blocks, handles).await.unwrap();
    ssd.ns_attach(n).await.unwrap();
    n
}

fn pat(lba: u64, n: u32) -> Vec<u8> {
    (0..n as usize * PAGE_SIZE).map(|i| (lba as usize + i / PAGE_SIZE + i * 7) as u8).collect()
}

thread_local! {
    static BUF: std::cell::Cell<(usize, u64)> = const { std::cell::Cell::new((0, 0)) };
}

/// One 16-block host buffer per controller.
fn buf(ssd: &Ssd) -> u64 {
    BUF.with(|b| {
        if b.get().0 != ssd as *const Ssd as usize {
            b.set((ssd as *const Ssd as usize, ssd.host_alloc(16 * PAGE_SIZE)));
        }
        b.get().1
    })
}

async fn wr(ssd: &Ssd, nsid: u32, lba: u64, n: u32, pid: Option<u16>) -> Status {
    let h = buf(ssd);
    ssd.host_copy_in(h, &pat(lba, n));
    match pid {
        Some(p) => ssd.write_placed(nsid, lba, n, h, p).await,
        None => ssd.write_dtype(nsid, lba, n, h, 0, 0).await,
    }
}

#[test]
fn off_by_default() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.fdp_get().await, Ok((false, 0)));
        let buf = ssd.admin_host_buf();
        assert!(ssd.admin(AdminCmd::identify(1, 0, buf)).await.status.is_success());
        let c = ssd.host_copy_out(buf, 4096);
        assert_ne!(u32::from_le_bytes(c[96..100].try_into().unwrap()) & CTRATT_FDPS, 0, "the controller advertises FDP");
        assert_eq!(ssd.write_placed(1, 0, 1, ssd.host_alloc(PAGE_SIZE), 0).await, Status::InvalidField, "DTYPE 2 while FDP is off");
        assert_eq!(ssd.ruh_status(1).await, Err(Status::Other(NvmeStatus::INVALID_OPCODE)));
        assert_eq!(ssd.ruh_update(1, &[0]).await, Status::Other(NvmeStatus::INVALID_OPCODE));
    });
}

#[test]
fn enabling_needs_an_empty_group_and_a_valid_configuration() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.fdp_set(true, 0).await, NvmeStatus::COMMAND_SEQUENCE_ERROR, "a namespace exists");
        ssd.ns_delete(1).await.unwrap();
        assert_eq!(ssd.fdp_set(true, 2).await, NvmeStatus::INVALID_FIELD, "no such configuration");
        let c = AdminCmd { opcode: OP_SET_FEATURES, cdw10: FID_FDP as u32, cdw11: 1 | 7 << 16, ..Default::default() };
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_FIELD, "wrong endurance group");
        assert_eq!(ssd.fdp_set(true, 1).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fdp_get().await, Ok((true, 1)));
        let n = ssd.ns_create_fdp(100, &[]).await.unwrap();
        assert_eq!(ssd.fdp_set(false, 1).await, NvmeStatus::COMMAND_SEQUENCE_ERROR, "disabling with a namespace");
        ssd.ns_delete(n).await.unwrap();
        assert_eq!(ssd.fdp_set(false, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fdp_get().await, Ok((false, 0)));
    });
}

#[test]
fn configuration_log() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c = ssd.fdp_configs().await.unwrap();
        assert_eq!(c.len(), 2);
        // (nrg, nruh, rgif, ruh type, RU bytes)
        assert_eq!(c[0], (NUM_CHANNELS as u32, 4, 1, RUHT_INITIALLY_ISOLATED, (NUM_DIES / NUM_CHANNELS * PAGES_PER_BLOCK * PAGE_SIZE) as u64));
        assert_eq!(c[1], (1, 2, 0, RUHT_PERSISTENTLY_ISOLATED, (NUM_DIES * PAGES_PER_BLOCK * PAGE_SIZE) as u64));
        // wrong group
        let buf = ssd.admin_host_buf();
        let cmd = AdminCmd { opcode: OP_GET_LOG_PAGE, prp1: buf, cdw10: LID_FDP_CONFIGS as u32 | 127 << 16, cdw11: 5 << 16, ..Default::default() };
        assert_eq!(ssd.admin(cmd).await.status, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn placement_handle_lists() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        // without FDP the list is ignored
        let plain = ssd.ns_create_fdp(100, &[3, 3]).await;
        assert!(plain.is_ok(), "ignored while FDP is off");
        ssd.ns_delete(plain.unwrap()).await.unwrap();
        assert_eq!(ssd.fdp_set(true, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ns_create_fdp(100, &[0, 4]).await, Err(NvmeStatus::INVALID_FIELD), "handle out of range");
        assert_eq!(ssd.ns_create_fdp(100, &[1, 1]).await, Err(NvmeStatus::INVALID_FIELD), "duplicate");
        let a = ssd.ns_create_fdp(100, &[2, 0]).await.unwrap();
        ssd.ns_attach(a).await.unwrap();
        let b = ssd.ns_create_fdp(100, &[]).await.unwrap();
        ssd.ns_attach(b).await.unwrap();
        // status: one descriptor per (placement handle, reclaim group); placement handle n of `a` is RUH [2, 0][n]
        let s = ssd.ruh_status(a).await.unwrap();
        assert_eq!(s.len(), 2 * NUM_CHANNELS);
        let ru = (NUM_DIES / NUM_CHANNELS * PAGES_PER_BLOCK) as u64;
        for d in &s {
            assert_eq!(d.ruamw, ru, "nothing written yet");
        }
        assert_eq!((s[0].pid, s[0].ruhid), (ssd.fdp_pid(0, 0), 2));
        assert_eq!((s[1].pid, s[1].ruhid), (ssd.fdp_pid(1, 0), 2));
        assert_eq!((s[2].pid, s[2].ruhid), (ssd.fdp_pid(0, 1), 0));
        assert_eq!(ssd.ruh_status(b).await.unwrap().len(), 4 * NUM_CHANNELS, "empty list = every handle");
        assert_eq!(ssd.fdp_pid(1, 1), 1 << 15 | 1, "RGIF 1: the group is bit 15");
    });
}

#[test]
fn writes_fill_the_named_reclaim_unit_and_update_closes_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let n = setup(&ssd, 0, 1000, &[]).await;
        let ru = (NUM_DIES / NUM_CHANNELS * PAGES_PER_BLOCK) as u64;
        let avail = |s: &[RuhStatus], rg: usize, ph: usize| s.iter().find(|d| d.pid == if rg == 0 { ph as u16 } else { 1 << 15 | ph as u16 }).unwrap().ruamw;
        // 10 blocks to (group 1, handle 2)
        assert_eq!(wr(&ssd, n, 0, 10, Some(ssd.fdp_pid(1, 2))).await, Status::Success);
        let s = ssd.ruh_status(n).await.unwrap();
        assert_eq!(avail(&s, 1, 2), ru - 10);
        assert_eq!(avail(&s, 0, 2), ru, "other group untouched");
        assert_eq!(avail(&s, 1, 0), ru, "other handle untouched");
        assert_eq!(avail(&s, 1, 3), ru);
        // data reads back
        let h = ssd.host_alloc(10 * PAGE_SIZE);
        assert_eq!(ssd.read(0, 10, h).await, Status::Success);
        assert_eq!(ssd.host_copy_out(h, 10 * PAGE_SIZE), pat(0, 10));
        // update closes the unit: the next write opens a fresh one, availability is back to a full unit first
        assert_eq!(ssd.ruh_update(n, &[ssd.fdp_pid(1, 2)]).await, Status::Success);
        assert_eq!(avail(&ssd.ruh_status(n).await.unwrap(), 1, 2), ru);
        assert_eq!(wr(&ssd, n, 20, 4, Some(ssd.fdp_pid(1, 2))).await, Status::Success);
        assert_eq!(avail(&ssd.ruh_status(n).await.unwrap(), 1, 2), ru - 4);
        // an update naming an invalid identifier
        assert_eq!(ssd.ruh_update(n, &[ssd.fdp_pid(0, 9)]).await, Status::Other(NvmeStatus::INVALID_FIELD));
        // unplaced writes go to handle 0
        assert_eq!(wr(&ssd, n, 40, 6, None).await, Status::Success);
        let s = ssd.ruh_status(n).await.unwrap();
        assert_eq!(avail(&s, 0, 0) + avail(&s, 1, 0), 2 * ru - 6);
        // placed writes hit the host write counters only
        let st = ssd.fdp_stats().await.unwrap();
        assert_eq!(st.hbmw, (10 + 4 + 6) as u128 * PAGE_SIZE as u128);
        assert!(st.mbmw >= st.hbmw);
    });
}

#[test]
fn invalid_identifiers_fall_back_and_raise_an_event_when_enabled() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let n = setup(&ssd, 0, 1000, &[1, 3]).await;
        let bad = ssd.fdp_pid(0, 5); // handle 5 does not exist
        assert_eq!(wr(&ssd, n, 0, 2, Some(bad)).await, Status::Success, "not an error");
        assert!(ssd.fdp_events(true).await.unwrap().is_empty(), "events are off by default");
        assert_eq!(ssd.fdp_set_events(n, 0, &[EV_INVALID_PID], true).await, NvmeStatus::SUCCESS);
        let en = ssd.fdp_get_events(n, 0).await.unwrap();
        assert!(en.contains(&(EV_INVALID_PID, true)) && en.contains(&(EV_RU_NOT_WRITTEN, false)));
        assert_eq!(wr(&ssd, n, 2, 2, Some(bad)).await, Status::Success);
        let ev = ssd.fdp_events(true).await.unwrap();
        assert_eq!(ev.len(), 1);
        assert_eq!((ev[0].ty, ev[0].pid, ev[0].nsid), (EV_INVALID_PID, bad, n));
        assert!(ssd.fdp_events(false).await.unwrap().is_empty(), "controller events are a separate list");
        // the data went to the first handle of the list (RUH 1)
        let s = ssd.ruh_status(n).await.unwrap();
        let ru = (NUM_DIES / NUM_CHANNELS * PAGES_PER_BLOCK) as u64;
        assert!(s.iter().filter(|d| d.ruhid == 1).map(|d| d.ruamw).sum::<u64>() < 2 * ru);
        assert_eq!(s.iter().filter(|d| d.ruhid == 3).map(|d| d.ruamw).sum::<u64>(), 2 * ru);
        // bad requests
        assert_eq!(ssd.fdp_set_events(n, 9, &[EV_INVALID_PID], true).await, NvmeStatus::INVALID_FIELD, "handle");
        assert_eq!(ssd.fdp_set_events(n, 0, &[0x55], true).await, NvmeStatus::INVALID_FIELD, "type");
        assert_eq!(ssd.fdp_set_events(n, 0, &[EV_INVALID_PID], false).await, NvmeStatus::SUCCESS);
        assert_eq!(wr(&ssd, n, 4, 1, Some(bad)).await, Status::Success);
        assert_eq!(ssd.fdp_events(true).await.unwrap().len(), 1, "disabled again");
    });
}

#[test]
fn an_update_of_a_partly_written_unit_is_an_event() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let n = setup(&ssd, 1, 1000, &[]).await;
        assert_eq!(ssd.fdp_set_events(n, 0, &[EV_RU_NOT_WRITTEN], true).await, NvmeStatus::SUCCESS);
        let p = ssd.fdp_pid(0, 1);
        assert_eq!(ssd.ruh_update(n, &[p]).await, Status::Success);
        assert!(ssd.fdp_events(true).await.unwrap().is_empty(), "nothing was written: not partial");
        assert_eq!(wr(&ssd, n, 0, 3, Some(p)).await, Status::Success);
        assert_eq!(ssd.ruh_update(n, &[p]).await, Status::Success);
        let ev = ssd.fdp_events(true).await.unwrap();
        assert_eq!(ev.len(), 1);
        assert_eq!((ev[0].ty, ev[0].nsid, ev[0].ruh), (EV_RU_NOT_WRITTEN, n, 1));
    });
}

#[test]
fn streams_and_placement_exclude_each_other() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let n = setup(&ssd, 0, 100, &[]).await;
        let h = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write_dtype(n, 0, 1, h, 1, 1).await, Status::InvalidField, "DTYPE 1 while FDP is on");
        assert_eq!(ssd.write_dtype(n, 0, 1, h, 3, 0).await, Status::InvalidField, "unknown DTYPE");
        assert_eq!(ssd.write_dtype(n, 0, 1, h, 2, 0).await, Status::Success);
    });
}

#[test]
fn usage_log_and_usage_attributes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.fdp_usage().await.unwrap().is_empty(), "FDP off: no handles");
        let n = setup(&ssd, 0, 100, &[]).await;
        assert_eq!(ssd.fdp_usage().await.unwrap(), vec![RUHA_CTRL_SPECIFIED, RUHA_UNUSED, RUHA_UNUSED, RUHA_UNUSED]);
        assert_eq!(wr(&ssd, n, 0, 1, Some(ssd.fdp_pid(0, 2))).await, Status::Success);
        assert_eq!(ssd.fdp_usage().await.unwrap(), vec![RUHA_CTRL_SPECIFIED, RUHA_UNUSED, RUHA_HOST_SPECIFIED, RUHA_UNUSED]);
    });
}

/// Hot / cold workload: the cold region is written once, interleaved with hot overwrites; returns (pages GC moved, erases).
fn churn(placed: bool, cfg: u8) -> (u64, u64, bool) {
    let ssd = Ssd::new();
    run(&ssd, async {
        let n = setup(&ssd, cfg, 4096, &[]).await;
        let (hot, cold) = (0u64..256, 256u64..3072);
        let hot_pid = ssd.fdp_pid(0, 0);
        let cold_pid = ssd.fdp_pid(0, 1);
        let mut c = cold.start;
        let mut round = 0u64;
        while c < cold.end || round < 220 {
            for k in 0..8u64 {
                let l = hot.start + (round * 8 + k) * 8 % hot.end;
                let st = wr(&ssd, n, l - l % 8, 8, placed.then_some(hot_pid)).await;
                assert_eq!(st, Status::Success);
            }
            if c < cold.end {
                assert_eq!(wr(&ssd, n, c, 8, placed.then_some(cold_pid)).await, Status::Success);
                c += 8;
            }
            round += 1;
        }
        ssd.quiesce().await;
        // everything reads back
        let h = buf(&ssd);
        let mut ok = true;
        for l in (0..3072u64).step_by(8) {
            assert_eq!(ssd.read(l, 8, h).await, Status::Success);
            ok &= ssd.host_copy_out(h, 8 * PAGE_SIZE) == pat(l, 8);
        }
        let f = ssd.ftl.borrow();
        (f.stats().gc_pages_moved, f.nand_stats().block_erases, ok)
    })
}

#[test]
fn placement_cuts_garbage_collection_copying() {
    let (plain, plain_erases, ok1) = churn(false, 0);
    let (placed, placed_erases, ok2) = churn(true, 0);
    println!("plain: moved {plain}, erases {plain_erases}; placed: moved {placed}, erases {placed_erases}");
    assert!(ok1 && ok2, "data intact");
    assert!(plain > 0, "the workload does make garbage collection copy");
    assert!(placed * 2 < plain, "separating hot from cold at least halves the copying ({placed} vs {plain})");
}

#[test]
fn persistent_isolation_keeps_data_and_separation() {
    let (placed, _, ok) = churn(true, 1);
    let (plain, _, _) = churn(false, 1);
    println!("config 1: plain moved {plain}, placed moved {placed}");
    assert!(ok, "data intact");
    assert!(placed * 2 < plain);
}
