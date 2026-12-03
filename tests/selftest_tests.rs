//! Device Self-test (admin 14h) and the Device Self-test log (LID 06h).
//!
//! Run:  cargo test --release --features sim --test selftest_tests


use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::selftest::*;
use nvme_rs::{Op, Ssd, Status};

mod common;
use common::run;

async fn wait_done(ssd: &Ssd) -> SelfTestLog {
    loop {
        let l = ssd.self_test_log().await.unwrap();
        if l.current == 0 {
            return l;
        }
        embassy_time::Timer::after_millis(2).await;
    }
}

async fn put(ssd: &Ssd, lba: u64, n: u32, byte: u8) {
    let hb = ssd.host_alloc(n as usize * PAGE_SIZE);
    ssd.host_fill(hb, n as usize * PAGE_SIZE, byte);
    assert_eq!(ssd.write(lba, n, hb).await, Status::Success);
}

#[test]
fn advertised_in_identify_log_list_and_effects() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let id = ssd.identify_controller().await.unwrap();
            assert_ne!(id.oacs & (1 << 4), 0, "{v:?}: OACS Device Self-test");
            assert!(id.edstt >= 1);
            assert_eq!(id.dsto & 1, 1, "one test at a time for the controller");
            let lids = ssd.supported_log_pages().await;
            assert!(lids.map_or(true, |l| l.contains(&0x06)), "{v:?}");
            let (admin, _) = ssd.commands_effects().await.unwrap();
            assert!(admin.iter().any(|e| e.0 == 0x14), "{v:?}: opcode 14h listed");
            let l = ssd.self_test_log().await.unwrap();
            assert_eq!((l.current, l.percent, l.results.len()), (0, 0, 0));
        });
    }
}

#[test]
fn short_test_completes_and_is_logged() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for i in 0..4 {
            put(&ssd, i * 16, 16, 0x5A).await;
        }
        ssd.self_test_hold(Some(0));
        assert!(ssd.self_test_start(false, None).await.is_success());
        let l = ssd.self_test_log().await.unwrap();
        assert_eq!((l.current, l.percent), (STC_SHORT, 0));
        ssd.self_test_hold(None);
        let l = wait_done(&ssd).await;
        assert_eq!(l.results.len(), 1);
        let r = l.results[0];
        assert_eq!((r.status, r.code, r.segment), (DST_OK, STC_SHORT, 0));
        assert_eq!((r.nsid, r.flba, r.sct, r.sc), (None, None, None, None));
    });
}

#[test]
fn extended_test_scans_the_namespace_and_reports_progress() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for i in 0..8 {
            put(&ssd, 100 * i, 16, 0x21).await;
        }
        // one step at a time, looking at the log after each
        ssd.self_test_hold(Some(0));
        assert!(ssd.self_test_start(true, Some(1)).await.is_success());
        let mut last = 0;
        let mut seen = std::collections::BTreeSet::new();
        loop {
            ssd.self_test_hold(Some(1));
            let l = ssd.self_test_log().await.unwrap();
            if l.current == 0 {
                break;
            }
            assert_eq!(l.current, STC_EXTENDED);
            assert!(l.percent >= last && l.percent <= 99, "{} after {last}", l.percent);
            last = l.percent;
            seen.insert(l.percent / 10);
            embassy_time::Timer::after_micros(10).await;
        }
        assert!(seen.len() >= 4, "progress is reported along the way: {seen:?}");
        let l = ssd.self_test_log().await.unwrap();
        assert_eq!((l.results[0].status, l.results[0].code), (DST_OK, STC_EXTENDED));
    });
}

#[test]
fn one_test_at_a_time_and_abort() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.self_test_hold(Some(0)); // parked at its first step: in progress until released
        assert!(ssd.self_test_start(true, None).await.is_success());
        assert_eq!(ssd.self_test_start(false, None).await, NvmeStatus::SELF_TEST_IN_PROGRESS);
        assert_eq!(ssd.self_test_start(true, Some(1)).await, NvmeStatus::SELF_TEST_IN_PROGRESS);
        assert!(ssd.self_test_abort().await.is_success());
        let l = ssd.self_test_log().await.unwrap();
        assert_eq!(l.current, 0);
        assert_eq!((l.results[0].status, l.results[0].code), (DST_ABORT_CMD, STC_EXTENDED));
        // nothing running: abort is a no-op and adds no entry
        assert!(ssd.self_test_abort().await.is_success());
        assert_eq!(ssd.self_test_log().await.unwrap().results.len(), 1);
        // and a new test can start; the aborted one does not write a second result when its task wakes up
        ssd.self_test_hold(None);
        assert!(ssd.self_test_start(false, None).await.is_success());
        let l = wait_done(&ssd).await;
        assert_eq!(l.results.len(), 2);
        assert_eq!(l.results[0].status, DST_OK);
    });
}

#[test]
fn bad_requests() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for stc in [0u8, 3, 4, 0xE] {
            let c = ssd.admin(AdminCmd::device_self_test(NSID_ALL, stc)).await;
            assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "STC {stc}");
        }
        assert_eq!(ssd.self_test_start(false, Some(3)).await, NvmeStatus::INVALID_NAMESPACE, "not an NVM namespace");
        assert_eq!(ssd.self_test_start(false, Some(7)).await, NvmeStatus::INVALID_NAMESPACE, "not created");
        assert_eq!(ssd.self_test_start(false, Some(99)).await, NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.self_test_log().await.unwrap().results.len(), 0, "failed starts leave no trace");
    });
}

#[test]
fn an_unreadable_block_fails_the_media_segment() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 0, 16, 0x44).await;
        put(&ssd, 16, 16, 0x44).await;
        assert_eq!(ssd.write_uncorrectable(10, 1).await, Status::Success);
        assert!(ssd.self_test_start(true, Some(1)).await.is_success());
        let r = wait_done(&ssd).await.results[0];
        assert_eq!((r.status, r.code, r.segment), (DST_FAILED_SEGMENT, STC_EXTENDED, 3));
        assert_eq!((r.nsid, r.flba), (Some(1), Some(10)));
        assert_eq!((r.sct, r.sc), (Some(2), Some(0x81)), "Unrecovered Read Error");
        // the short test samples block 0 and the blocks `nsze / SELFTEST_SAMPLE` apart: poison one of them
        assert_eq!(ssd.write_uncorrectable(0, 1).await, Status::Success);
        assert!(ssd.self_test_start(false, None).await.is_success());
        let r = wait_done(&ssd).await.results[0];
        assert_eq!((r.status, r.segment, r.flba), (DST_FAILED_SEGMENT, 3, Some(0)));
        // rewriting the block heals it
        put(&ssd, 0, 1, 1).await;
        put(&ssd, 10, 1, 1).await;
        assert!(ssd.self_test_start(true, None).await.is_success());
        assert_eq!(wait_done(&ssd).await.results[0].status, DST_OK);
    });
}

#[test]
fn an_overheated_sensor_fails_the_first_segment() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.nvme_set_temperature(Some(TEMP_CRIT_K + 5));
        assert!(ssd.self_test_start(false, None).await.is_success());
        let r = wait_done(&ssd).await.results[0];
        assert_eq!((r.status, r.segment), (DST_FAILED_SEGMENT, 1));
        assert_eq!(r.nsid, None);
        assert_eq!(r.sct.zip(r.sc), Some((0, 0x06)));
    });
}

#[test]
fn reset_format_and_namespace_removal_abort_the_test() {
    // controller reset
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.self_test_hold(Some(0)); // parked at its first step: in progress until released
        assert!(ssd.self_test_start(true, None).await.is_success());
        assert_eq!(ssd.ctrl_disable().await, Ok(()));
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        let l = ssd.self_test_log().await.unwrap();
        assert_eq!((l.current, l.results[0].status), (0, DST_ABORT_RESET));
    });
    // Format NVM
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.self_test_hold(Some(0)); // parked at its first step: in progress until released
        assert!(ssd.self_test_start(true, None).await.is_success());
        assert!(ssd.format_nvm(0).await.is_success());
        let l = ssd.self_test_log().await.unwrap();
        assert_eq!((l.current, l.results[0].status), (0, DST_ABORT_FORMAT));
    });
    // Sanitize
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.self_test_hold(Some(0)); // parked at its first step: in progress until released
        assert!(ssd.self_test_start(true, None).await.is_success());
        assert!(ssd.sanitize_block_erase().await.is_success());
        assert_eq!(ssd.self_test_log().await.unwrap().results[0].status, DST_ABORT_CMD);
        assert_eq!(ssd.self_test_start(false, None).await, NvmeStatus::SANITIZE_IN_PROGRESS);
    });
    // namespace under test deleted; another namespace's removal does not matter
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.self_test_hold(Some(0)); // parked at its first step: in progress until released
        ssd.ns_delete(1).await.unwrap();
        let a = ssd.ns_create(2300).await.unwrap();
        let b = ssd.ns_create(2300).await.unwrap();
        ssd.ns_attach(a).await.unwrap();
        ssd.ns_attach(b).await.unwrap();
        assert!(ssd.self_test_start(true, Some(a)).await.is_success());
        ssd.ns_delete(b).await.unwrap();
        assert_eq!(ssd.self_test_log().await.unwrap().current, STC_EXTENDED, "another namespace went away");
        ssd.ns_delete(a).await.unwrap();
        let l = ssd.self_test_log().await.unwrap();
        assert_eq!((l.current, l.results[0].status), (0, DST_ABORT_NS_REMOVED));
    });
}

#[test]
fn log_keeps_twenty_results_newest_first() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for i in 0..22u32 {
            let ext = i % 2 == 1;
            if i == 21 {
                ssd.nvme_set_temperature(Some(TEMP_CRIT_K + 1)); // the newest one fails
            }
            assert!(ssd.self_test_start(ext, None).await.is_success(), "test {i}");
            wait_done(&ssd).await;
        }
        let l = ssd.self_test_log().await.unwrap();
        assert_eq!(l.results.len(), 20);
        assert_eq!(l.results[0].status, DST_FAILED_SEGMENT);
        assert_eq!(l.results[0].code, STC_EXTENDED);
        assert_eq!(l.results[1].code, STC_SHORT);
        assert!(l.results[1..].iter().all(|r| r.status == DST_OK));
        assert!(l.results.windows(2).all(|w| w[0].power_on_hours >= w[1].power_on_hours));
    });
}

#[test]
fn host_io_keeps_working_during_a_test() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.self_test_hold(Some(3)); // into the media scan, then parked there
        assert!(ssd.self_test_start(true, None).await.is_success());
        let hb = ssd.host_alloc(PAGE_SIZE);
        for i in 0..20u64 {
            ssd.host_fill(hb, PAGE_SIZE, i as u8 + 1);
            assert_eq!(ssd.write(300 + i, 1, hb).await, Status::Success);
        }
        assert_eq!(ssd.self_test_log().await.unwrap().current, STC_EXTENDED, "the test is still going");
        ssd.self_test_hold(None);
        assert_eq!(wait_done(&ssd).await.results[0].status, DST_OK);
    });
}

#[test]
fn a_power_cycle_loses_the_test_and_the_results() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.self_test_start(false, None).await.is_success());
        wait_done(&ssd).await;
        assert!(ssd.self_test_start(true, None).await.is_success());
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let l = ssd.self_test_log().await.unwrap();
        assert_eq!((l.current, l.results.len()), (0, 0));
        assert!(ssd.self_test_start(false, None).await.is_success());
    });
}

#[test]
fn short_test_only_samples_and_failing_lba_is_namespace_relative() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        let a = ssd.ns_create(2300).await.unwrap();
        let b = ssd.ns_create(2300).await.unwrap();
        ssd.ns_attach(a).await.unwrap();
        ssd.ns_attach(b).await.unwrap();
        for ns in [a, b] {
            let hb = ssd.host_alloc(PAGE_SIZE);
            ssd.host_fill(hb, PAGE_SIZE, 0x31);
            for lba in [0u64, 1, 2, 7] {
                assert_eq!(ssd.execute_nvm(Op::Write, ns, lba, 1, hb, [0; 16]).await, Status::Success);
            }
        }
        // block 7 of the second namespace is bad: it is not one of the sampled blocks (0, 143, ...)
        assert_eq!(ssd.execute_nvm(Op::WriteUncorrectable, b, 7, 1, 0, [0; 16]).await, Status::Success);
        assert!(ssd.self_test_start(false, Some(b)).await.is_success());
        assert_eq!(wait_done(&ssd).await.results[0].status, DST_OK, "the short test does not scan the whole namespace");
        assert!(ssd.self_test_start(true, Some(b)).await.is_success());
        let r = wait_done(&ssd).await.results[0];
        assert_eq!((r.status, r.nsid, r.flba), (DST_FAILED_SEGMENT, Some(b), Some(7)), "LBA relative to the namespace");
    });
}

#[test]
fn an_aborted_test_does_not_complete_its_successor() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.self_test_hold(Some(0)); // parked at its first step: in progress until released
        assert!(ssd.self_test_start(true, None).await.is_success());
        assert!(ssd.self_test_abort().await.is_success());
        assert!(ssd.self_test_start(true, None).await.is_success());
        // the first test's runner takes a step, finds itself aborted and stops; the new test runs and parks at its first step
        ssd.self_test_hold(Some(1));
        embassy_time::Timer::after_millis(1).await;
        let l = ssd.self_test_log().await.unwrap();
        assert_eq!(l.current, STC_EXTENDED);
        assert_eq!(l.results.len(), 1, "only the abort is recorded so far");
    });
}
