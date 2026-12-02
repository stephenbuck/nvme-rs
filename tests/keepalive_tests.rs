//! Keep Alive command (18h) and the Keep Alive Timer feature (FID 0Fh).
//!
//! Run:  cargo test --release --features sim --test keepalive_tests


use embassy_time::Timer;
use ssd_dma_fw_embassy::keepalive::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::{HostError, Ssd};

mod common;
use common::run;

fn cfs(ssd: &Ssd) -> bool {
    ssd.reg_read32(REG_CSTS) & CSTS_CFS != 0
}

#[test]
fn identify_advertises_the_granularity() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(4096);
        assert!(ssd.admin(AdminCmd::identify(CNS_CONTROLLER, 0, hb)).await.status.is_success());
        let b = ssd.host_copy_out(hb, 4096);
        assert_eq!(u16::from_le_bytes([b[320], b[321]]), 1, "KAS: units of 100 ms");
    });
}

#[test]
fn kato_is_off_by_default_and_rounds_up_to_the_granularity() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.get_kato().await, Ok(0));
        assert_eq!(ssd.keep_alive_remaining_ns(), None);
        assert!(ssd.set_kato(1).await.is_success());
        assert_eq!(ssd.get_kato().await, Ok(100));
        assert!(ssd.set_kato(250).await.is_success());
        assert_eq!(ssd.get_kato().await, Ok(300));
        assert!(ssd.set_kato(300).await.is_success());
        assert_eq!(ssd.get_kato().await, Ok(300));
        assert!(ssd.set_kato(0).await.is_success());
        assert_eq!(ssd.get_kato().await, Ok(0));
        assert_eq!(ssd.keep_alive_remaining_ns(), None, "0 stops the timer");
        // a value too large to round is refused
        assert_eq!(ssd.set_kato(u32::MAX).await, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn kato_selects_report_default_and_capabilities() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let save = AdminCmd { cdw11: 500, ..AdminCmd::set_features(FID_KATO, 0, true) };
        assert_eq!(ssd.get_kato().await, Ok(0));
        assert!(ssd.set_kato(500).await.is_success());
        let sel = |s| AdminCmd::get_features(FID_KATO, s);
        assert_eq!(ssd.admin(sel(0)).await.dw0, 500);
        assert_eq!(ssd.admin(sel(1)).await.dw0, 0, "default");
        assert_eq!(ssd.admin(sel(2)).await.dw0, 0, "nothing saved yet");
        assert_eq!(ssd.admin(sel(3)).await.dw0, 0b101, "saveable, changeable");
        assert!(ssd.admin(save).await.status.is_success());
        assert_eq!(ssd.admin(sel(2)).await.dw0, 500, "saved");
        assert_eq!(ssd.admin(sel(4)).await.status, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn keep_alive_commands_hold_the_timer_off() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_kato(500).await.is_success());
        for _ in 0..8 {
            Timer::after_millis(300).await; // 2400 ms in all, far over KATO
            assert!(ssd.keep_alive().await.is_success());
            assert!(!cfs(&ssd));
        }
        assert_eq!(ssd.keep_alive_expirations(), 0);
        assert_eq!(ssd.keep_alive_received(), 8);
        let left = ssd.keep_alive_remaining_ns().unwrap();
        assert!(left > 400_000_000 && left <= 500_000_000, "{left}");
    });
}

#[test]
fn the_timer_runs_from_set_features_and_restarts_on_every_keep_alive() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_kato(1000).await.is_success());
        Timer::after_millis(900).await;
        assert!(ssd.keep_alive().await.is_success()); // 900 ms in: restarts the full 1000 ms
        Timer::after_millis(900).await;
        assert!(!cfs(&ssd), "1800 ms after Set Features, but only 900 after the keep alive");
        Timer::after_millis(150).await; // 1050 ms after the keep alive
        assert!(cfs(&ssd));
    });
}

#[test]
fn a_missed_keep_alive_is_a_fatal_error_and_stops_all_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_kato(500).await.is_success());
        Timer::after_millis(480).await;
        assert!(!cfs(&ssd));
        Timer::after_millis(40).await;
        assert!(cfs(&ssd), "CSTS.CFS");
        assert_eq!(ssd.keep_alive_expirations(), 1);
        assert_eq!(ssd.keep_alive_remaining_ns(), None, "the timer stopped");
        // nothing is accepted any more, including the Keep Alive itself and I/O
        assert!(matches!(ssd.admin_submit(AdminCmd::keep_alive()), Err(HostError::NotReady)));
        assert!(matches!(ssd.admin_submit(AdminCmd::identify(CNS_CONTROLLER, 0, 0)), Err(HostError::NotReady)));
        let hb = ssd.host_alloc(4096);
        assert_eq!(ssd.submit(ssd_dma_fw_embassy::Op::Read, 0, 1, hb).err(), Some(HostError::NotReady));
        // it is counted once, however often it is looked at
        for _ in 0..3 {
            assert!(cfs(&ssd));
        }
        assert_eq!(ssd.keep_alive_expirations(), 1);
    });
}

#[test]
fn a_command_submitted_after_the_deadline_is_refused_even_if_nobody_read_csts() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_kato(200).await.is_success());
        Timer::after_millis(250).await;
        // the first thing the host does is send a Keep Alive: too late
        assert!(matches!(ssd.admin_submit(AdminCmd::keep_alive()), Err(HostError::NotReady)));
        assert_eq!(ssd.keep_alive_expirations(), 1);
        assert_eq!(ssd.keep_alive_received(), 0, "a refused Keep Alive does not count");
    });
}

#[test]
fn other_traffic_does_not_restart_the_timer() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_kato(500).await.is_success());
        for _ in 0..4 {
            Timer::after_millis(100).await;
            ssd.identify_controller().await.unwrap();
        }
        assert!(!cfs(&ssd));
        for _ in 0..4 {
            Timer::after_millis(100).await;
            let _ = ssd.identify_controller().await;
        }
        assert!(cfs(&ssd), "TBKAS = 0: only Keep Alive counts");
    });
}

#[test]
fn keep_alive_with_the_timer_off_succeeds_and_starts_nothing() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.keep_alive().await.is_success());
        assert_eq!(ssd.keep_alive_remaining_ns(), None);
        Timer::after_millis(2000).await;
        assert!(!cfs(&ssd));
    });
}

#[test]
fn a_controller_reset_clears_the_fatal_status_and_switches_keep_alive_off() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_kato(300).await.is_success());
        Timer::after_millis(400).await;
        assert!(cfs(&ssd));
        ssd.ctrl_disable().await.ok();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert!(!cfs(&ssd));
        assert_eq!(ssd.get_kato().await, Ok(0), "KATO is back at its default");
        assert_eq!(ssd.keep_alive_remaining_ns(), None);
        Timer::after_millis(2000).await;
        assert!(!cfs(&ssd));
        // and it can be armed again
        assert!(ssd.set_kato(300).await.is_success());
        Timer::after_millis(400).await;
        assert!(cfs(&ssd));
        assert_eq!(ssd.keep_alive_expirations(), 2);
    });
}

#[test]
fn a_running_timer_is_stopped_by_a_controller_reset() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_kato(300).await.is_success());
        Timer::after_millis(100).await;
        ssd.ctrl_disable().await.ok();
        Timer::after_millis(1000).await;
        assert!(!cfs(&ssd), "disabled controllers do not time out");
        assert_eq!(ssd.keep_alive_expirations(), 0);
    });
}

#[test]
fn the_command_and_feature_are_listed_in_the_effects_logs() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (admin, _) = ssd.commands_effects().await.unwrap();
        assert!(admin.iter().any(|a| a.0 == OP_KEEP_ALIVE && a.1 == CE_CSUPP));
        assert!(ssd.feature_effects().await.unwrap().iter().any(|e| e.0 == FID_KATO));
    });
}

#[test]
fn works_on_every_version() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            assert!(ssd.set_kato(200).await.is_success(), "{v:?}");
            assert!(ssd.keep_alive().await.is_success(), "{v:?}");
            assert_eq!(ssd.get_kato().await, Ok(200), "{v:?}");
        });
    }
}

#[test]
fn expiry_leaves_a_trace_for_telemetry() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_kato(100).await.is_success());
        Timer::after_millis(150).await;
        assert!(cfs(&ssd));
        ssd.ctrl_disable().await.ok();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        let t = ssd.telemetry_create().await.unwrap();
        assert!(t.da[2].contains("keep alive timer expired"), "{}", t.da[2]);
        let c = ssd.telemetry_controller(true).await.unwrap();
        assert!(c.da[2].contains("keep alive timer expired"));
    });
}

#[test]
fn an_io_submission_after_the_deadline_is_refused_even_if_nobody_read_csts() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_kato(200).await.is_success());
        Timer::after_millis(250).await;
        let hb = ssd.host_alloc(4096);
        assert_eq!(ssd.submit(ssd_dma_fw_embassy::Op::Read, 0, 1, hb).err(), Some(HostError::NotReady));
        assert_eq!(ssd.keep_alive_expirations(), 1);
    });
}
