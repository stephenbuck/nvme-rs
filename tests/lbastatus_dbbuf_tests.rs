//! Get LBA Status (86h), Doorbell Buffer Config (7Ch) and the Software Progress Marker feature.
//!
//! Run:  cargo test --release --features sim --test lbastatus_dbbuf_tests


use nvme_rs::dbbuf::*;
use nvme_rs::lbastatus::*;
use nvme_rs::nvme::*;
use nvme_rs::{AdminCmd, Op, Ssd, Status};

mod common;
use common::run;

async fn wr(ssd: &Ssd, lba: u64, n: u32) {
    let hb = ssd.host_alloc(4096 * n as usize);
    ssd.host_fill(hb, 4096 * n as usize, 0x5A);
    assert_eq!(ssd.write(lba, n, hb).await, Status::Success);
}

// ---- Get LBA Status -----------------------------------------------------------------------------

#[test]
fn a_fresh_drive_is_one_deallocated_run() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let s = ssd.get_lba_status(1, 0, 0, 64).await.unwrap();
        assert!(!s.more);
        assert_eq!(s.runs.len(), 1);
        assert_eq!((s.runs[0].slba, s.runs[0].status), (0, LBAS_DEALLOCATED));
        assert_eq!(s.runs[0].nlb as u64, ssd.identify_namespace(1).await.unwrap().nsze);
    });
}

#[test]
fn written_blocks_are_mapped_runs_and_trim_deallocates_again() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        wr(&ssd, 10, 3).await;
        wr(&ssd, 20, 1).await;
        ssd.flush().await;
        let s = ssd.get_lba_status(1, 0, 32, 64).await.unwrap();
        let v: Vec<_> = s.runs.iter().map(|r| (r.slba, r.nlb, r.status)).collect();
        assert_eq!(v, vec![(0, 10, 1), (10, 3, 0), (13, 7, 1), (20, 1, 0), (21, 11, 1)]);
        assert_eq!(ssd.trim(11, 1).await, Status::Success);
        let s = ssd.get_lba_status(1, 8, 8, 64).await.unwrap();
        let v: Vec<_> = s.runs.iter().map(|r| (r.slba, r.nlb, r.status)).collect();
        assert_eq!(v, vec![(8, 2, 1), (10, 1, 0), (11, 1, 1), (12, 1, 0), (13, 3, 1)]);
    });
}

#[test]
fn the_buffer_limit_truncates_and_says_so() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        for l in [2u64, 4, 6, 8] {
            wr(&ssd, l, 1).await;
        }
        // 4 dwords = just the header: no runs fit, and the range has more
        let s = ssd.get_lba_status(1, 0, 12, 4).await.unwrap();
        assert!(s.more && s.runs.is_empty());
        // 16 dwords = header + 3 descriptors
        let s = ssd.get_lba_status(1, 0, 12, 16).await.unwrap();
        assert!(s.more);
        assert_eq!(s.runs.len(), 3);
        let v: Vec<_> = s.runs.iter().map(|r| (r.slba, r.nlb, r.status)).collect();
        assert_eq!(v, vec![(0, 2, 1), (2, 1, 0), (3, 1, 1)]);
    });
}

#[test]
fn more_runs_than_one_page_holds() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        // every other LBA written: 600 runs of one block, 9.4 KiB of descriptors (one page holds 255 after the header)
        for l in (1..600u64).step_by(2) {
            wr(&ssd, l, 1).await;
        }
        ssd.flush().await;
        let s = ssd.get_lba_status(1, 0, 600, (16 + 600 * 16) / 4).await.unwrap();
        assert!(!s.more);
        assert_eq!(s.runs.len(), 600);
        for (i, r) in s.runs.iter().enumerate() {
            assert_eq!((r.slba, r.nlb, r.status), (i as u64, 1, if i % 2 == 1 { LBAS_MAPPED } else { LBAS_DEALLOCATED }), "run {i}");
        }
        // one run short of room: the last is left out and flagged
        let s = ssd.get_lba_status(1, 0, 600, (16 + 599 * 16) / 4).await.unwrap();
        assert!(s.more);
        assert_eq!(s.runs.len(), 599);
        // the data stops at MDTS whatever MNDW says
        let s = ssd.get_lba_status(1, 0, 0, u32::MAX).await.unwrap();
        assert_eq!(s.runs.len(), 601, "600 runs and the rest of the namespace");
    });
}

#[test]
fn bad_arguments() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let nsze = ssd.identify_namespace(1).await.unwrap().nsze;
        assert_eq!(ssd.get_lba_status(0, 0, 0, 64).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.get_lba_status(NSID_ALL, 0, 0, 64).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.get_lba_status(17, 0, 0, 64).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.get_lba_status(1, nsze, 0, 64).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE);
        assert_eq!(ssd.get_lba_status(1, nsze - 1, 2, 64).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE);
        assert!(ssd.get_lba_status(1, nsze - 1, 1, 64).await.is_ok());
        assert_eq!(ssd.get_lba_status(1, 0, 0, 3).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "not even a header");
        // action types other than 10h
        let buf = ssd.admin_host_buf();
        let c = ssd.admin(AdminCmd { opcode: OP_GET_LBA_STATUS, nsid: 1, prp1: buf, cdw12: 63, cdw13: 0x11 << 24, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn oacs_advertises_both_commands_and_the_effects_log_lists_them() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let id = ssd.identify_controller().await.unwrap();
        assert_ne!(id.oacs & 0x100, 0, "Doorbell Buffer Config");
        assert_ne!(id.oacs & 0x200, 0, "Get LBA Status");
        let (admin, _) = ssd.commands_effects().await.unwrap();
        for op in [OP_DBBUF_CONFIG, OP_GET_LBA_STATUS] {
            assert!(admin.iter().any(|e| e.0 == op && e.1 & CE_CSUPP != 0), "{op:#x}");
        }
    });
}

// ---- Doorbell Buffer Config ----------------------------------------------------------------------

#[test]
fn need_event_matches_the_driver_formula() {
    assert!(need_event(5, 6, 5), "event == old: ring");
    assert!(!need_event(4, 6, 5), "event behind old: the controller is still busy");
    assert!(need_event(5, 9, 5), "a batch that crosses the event");
    assert!(!need_event(9, 9, 5), "event at new: not yet");
    assert!(need_event(0xFFFF, 0, 0xFFFF), "wraps");
}

#[test]
fn configuration_checks_and_without_it_nothing_is_counted() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert!(!ssd.dbbuf_stats().enabled);
        let (a, b) = (ssd.host_alloc(4096), ssd.host_alloc(4096));
        assert_eq!(ssd.dbbuf_config(a, a).await, NvmeStatus::INVALID_FIELD, "same page");
        assert_eq!(ssd.dbbuf_config(a + 8, b).await, NvmeStatus::INVALID_FIELD, "not page aligned");
        assert_eq!(ssd.dbbuf_config(0, b).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.dbbuf_config(a, 0xFFFF_0000_0000).await, NvmeStatus::INVALID_FIELD, "not host memory");
        wr(&ssd, 0, 1).await;
        assert_eq!(ssd.dbbuf_stats(), DbBufStats::default());
        assert!(ssd.dbbuf_config(a, b).await.is_success());
        assert!(ssd.dbbuf_stats().enabled);
    });
}

#[test]
fn a_serial_host_rings_every_time_and_the_shadow_pages_follow_the_queues() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let (sh, ev) = (ssd.host_alloc(4096), ssd.host_alloc(4096));
        assert!(ssd.dbbuf_config(sh, ev).await.is_success());
        let st = ssd.dbbuf_stats();
        assert_eq!((st.sq_rung, st.sq_skipped), (0, 0), "the config command itself was submitted before it was on");
        for i in 0..5u64 {
            wr(&ssd, i, 1).await;
        }
        let st = ssd.dbbuf_stats();
        assert_eq!((st.sq_rung, st.sq_skipped), (5, 0), "one command at a time: the controller has always caught up");
        assert_eq!((st.cq_rung, st.cq_skipped), (5, 0));
        let w = |p: u64, o: u64| u32::from_le_bytes(ssd.host_copy_out(p + o, 4).try_into().unwrap());
        // queue 1: SQ tail at 8, CQ head at 12; five commands on a queue of QUEUE_DEPTH entries
        let size = 5 % nvme_rs::config::QUEUE_DEPTH as u32;
        assert_eq!(w(sh, 8), size);
        assert_eq!(w(sh, 12), size);
        assert_eq!(w(ev, 8), size, "the controller's SQ head");
    });
}

#[test]
fn a_burst_skips_doorbells_while_the_controller_is_behind() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let (sh, ev) = (ssd.host_alloc(4096), ssd.host_alloc(4096));
        assert!(ssd.dbbuf_config(sh, ev).await.is_success());
        let hb = ssd.host_alloc(4096 * 8);
        let mut t = Vec::new();
        for i in 0..8u64 {
            t.push(ssd.submit(Op::Write, i, 1, hb + i * 4096).unwrap());
        }
        let st = ssd.dbbuf_stats();
        assert_eq!(st.sq_rung, 1, "only the first of a back-to-back burst");
        assert_eq!(st.sq_skipped, 7);
        for x in t {
            ssd.wait(x).await;
        }
    });
}

#[test]
fn admin_commands_use_queue_zero_and_a_reset_turns_it_off() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let (sh, ev) = (ssd.host_alloc(4096), ssd.host_alloc(4096));
        assert!(ssd.dbbuf_config(sh, ev).await.is_success());
        ssd.identify_controller().await.unwrap();
        ssd.identify_controller().await.unwrap();
        let w = u32::from_le_bytes(ssd.host_copy_out(sh, 4).try_into().unwrap());
        assert_eq!(w, 2, "admin SQ tail");
        assert_eq!(ssd.dbbuf_stats().sq_rung, 2);
        ssd.reg_write32(nvme_rs::regs::REG_CC, 0); // CC.EN = 0: controller reset
        embassy_time::Timer::after_millis(500).await;
        assert_eq!(ssd.dbbuf_stats(), DbBufStats::default());
    });
}

// ---- Software Progress Marker --------------------------------------------------------------------

#[test]
fn software_progress_marker_reads_back_what_was_set() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert!(ssd.set_feature(0x80, 3).await.status.is_success());
        assert_eq!(ssd.get_feature(0x80).await.dw0, 3);
    });
}

// ---- LBA Status Information log (0Eh) -----------------------------------------------------------

#[test]
fn the_lba_status_log_lists_uncorrectable_ranges_and_clears_with_writes() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert!(ssd.supported_log_pages().await.unwrap().contains(&LID_LBA_STATUS));
        let l = ssd.lba_status_log(0, false).await.unwrap();
        assert_eq!((l.generation, l.namespaces.len()), (0, 0), "nothing marked yet");
        assert_eq!(ssd.write_uncorrectable(10, 3).await, Status::Success);
        assert_eq!(ssd.write_uncorrectable(13, 2).await, Status::Success, "adjacent: one run");
        assert_eq!(ssd.write_uncorrectable(100, 1).await, Status::Success);
        let l = ssd.lba_status_log(0, false).await.unwrap();
        assert_eq!(l.namespaces, vec![(1, vec![(10, 5), (100, 1)])]);
        let g = l.generation;
        assert_ne!(g, 0);
        assert_eq!(ssd.lba_status_log(1, false).await.unwrap().generation, g, "reading does not change it");
        // a write to part of a run splits it
        wr(&ssd, 12, 1).await;
        let l = ssd.lba_status_log(1, false).await.unwrap();
        assert_eq!(l.namespaces, vec![(1, vec![(10, 2), (13, 2), (100, 1)])]);
        assert_ne!(l.generation, g);
        // another namespace id selects nothing
        assert_eq!(ssd.lba_status_log(6, false).await.unwrap().namespaces.len(), 0);
        // Format NVM clears it all
        assert!(ssd.format_nvm(0).await.is_success());
        let l = ssd.lba_status_log(0, false).await.unwrap();
        assert!(l.namespaces.is_empty());
        assert_ne!(l.generation, g);
    });
}

#[test]
fn the_lba_status_log_is_per_namespace_and_namespace_relative() {
    let ssd = common::with_kv_zns(Ssd::with_version(NvmeVersion::V2_0));
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        for _ in 0..2 {
            let n = ssd.ns_create(500).await.unwrap();
            ssd.ns_attach(n).await.unwrap();
        }
        // the second namespace starts after the first: its LBA 7 is not the drive's block 7
        assert_eq!(ssd.execute_ns(Op::WriteUncorrectable, 6, 7, 1, 0).await, Status::Success);
        let l = ssd.lba_status_log(0, false).await.unwrap();
        assert_eq!(l.namespaces, vec![(6, vec![(7, 1)])]);
        assert!(ssd.lba_status_log(1, false).await.unwrap().namespaces.is_empty());
    });
}

#[test]
fn a_write_uncorrectable_raises_the_alert_when_enabled_and_once_until_the_log_is_read() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, AEC_LBA_STATUS_NOTICE).await.status.is_success());
        let aer = ssd.async_event_request().unwrap();
        assert_eq!(ssd.write_uncorrectable(5, 1).await, Status::Success);
        let ev = ssd.admin_wait(aer).await;
        assert_eq!(ev.dw0 & 0xFF, AET_NOTICE as u32);
        assert_eq!((ev.dw0 >> 8) & 0xFF, AEI_NOTICE_LBA_STATUS as u32);
        assert_eq!((ev.dw0 >> 16) & 0xFF, LID_LBA_STATUS as u32);
        // masked until the log is read without RAE
        let aer2 = ssd.async_event_request().unwrap();
        assert_eq!(ssd.write_uncorrectable(6, 1).await, Status::Success);
        assert_eq!(ssd.aer_outstanding(), 1, "second alert held back");
        ssd.lba_status_log(0, false).await.unwrap();
        assert_eq!(ssd.write_uncorrectable(7, 1).await, Status::Success);
        let _ = ssd.admin_wait(aer2).await;
    });
}

#[test]
fn the_alert_is_off_unless_enabled() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let _aer = ssd.async_event_request().unwrap();
        assert_eq!(ssd.write_uncorrectable(5, 1).await, Status::Success);
        assert_eq!(ssd.aer_outstanding(), 1);
    });
}
