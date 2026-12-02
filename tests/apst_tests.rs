//! Power states and Autonomous Power State Transition (FID 0Ch).
//!
//! Run:  cargo test --release --features sim --test apst_tests


use embassy_time::Timer;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::power::*;
use ssd_dma_fw_embassy::time::now_ns;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

fn e(itps: u8, itpt_ms: u32) -> ApstEntry {
    ApstEntry { itps, itpt_ms }
}

/// 0 -> 2 after 100 ms idle, 2 -> 3 after another 200 ms.
fn std_table() -> Vec<ApstEntry> {
    vec![e(2, 100), e(0, 0), e(3, 200)]
}

const MS: u64 = 1_000_000;

#[test]
fn identify_describes_four_power_states_and_apst_support() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(4096);
        assert!(ssd.admin(AdminCmd::identify(CNS_CONTROLLER, 0, hb)).await.status.is_success());
        let b = ssd.host_copy_out(hb, 4096);
        assert_eq!(b[263], NPSS, "NPSS");
        assert_eq!(b[265] & 1, 1, "APSTA");
        for (i, want) in POWER_STATES.iter().enumerate() {
            let d = parse_power_state_descriptor(&b[2048 + 32 * i..2048 + 32 * i + 32]);
            assert_eq!(&d, want, "PS{i}");
        }
        assert!(!POWER_STATES[0].nops && !POWER_STATES[1].nops && POWER_STATES[2].nops && POWER_STATES[3].nops);
        assert!(POWER_STATES.windows(2).all(|w| w[0].mp_cw > w[1].mp_cw), "deeper means less power");
        // the state after the last one is empty
        assert!(b[2048 + 32 * PS_COUNT..2048 + 32 * PS_COUNT + 32].iter().all(|&x| x == 0));
    });
}

#[test]
fn the_apst_table_wire_format() {
    let b = build_apst_table(&[e(3, 0x0A_BCDE), e(0, 0), e(31, 1)]);
    assert_eq!(b.len(), 256);
    // ITPS in bits 7:3, ITPT in bits 31:8, little endian
    assert_eq!(&b[0..4], &[3 << 3, 0xDE, 0xBC, 0x0A]);
    assert_eq!(&b[4..8], &[0, 0, 0, 0]);
    assert_eq!(&b[16..20], &[31 << 3, 1, 0, 0]);
    let t = parse_apst_table(&b);
    assert_eq!(t.len(), 32);
    assert_eq!(t[0], e(3, 0x0A_BCDE));
    assert_eq!(t[2], e(31, 1));
    assert_eq!(t[5], e(0, 0));
}

#[test]
fn the_power_management_feature_takes_the_four_states() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.get_feature(FID_POWER_MGMT).await.dw0, 0);
        for ps in 0..=3u8 {
            assert!(ssd.set_power_state(ps).await.is_success());
            assert_eq!(ssd.get_feature(FID_POWER_MGMT).await.dw0, ps as u32);
        }
        assert_eq!(ssd.set_power_state(4).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.set_power_state(31).await, NvmeStatus::INVALID_FIELD);
        // the workload hint (bits 7:5) is accepted and ignored
        assert!(ssd.set_feature(FID_POWER_MGMT, (3 << 5) | 1).await.status.is_success());
        assert_eq!(ssd.get_feature(FID_POWER_MGMT).await.dw0 & 0x1F, 1);
    });
}

#[test]
fn apst_is_off_by_default_and_the_table_reads_back() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (en, t) = ssd.get_apst().await.unwrap();
        assert!(!en);
        assert!(t.iter().all(|x| *x == ApstEntry::default()));
        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        let (en, t) = ssd.get_apst().await.unwrap();
        assert!(en);
        assert_eq!(&t[..3], &std_table()[..]);
        assert!(t[3..].iter().all(|x| *x == ApstEntry::default()));
        // default / saved report disabled and empty, capabilities: changeable
        assert_eq!(ssd.get_apst_sel(1).await.unwrap(), (false, vec![ApstEntry::default(); 32]));
        assert_eq!(ssd.get_apst_sel(2).await.unwrap(), (false, vec![ApstEntry::default(); 32]));
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_APST, 3)).await.dw0, 0b10);
        assert_eq!(ssd.get_apst_sel(4).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        // disabling keeps the table
        assert!(ssd.set_apst(false, &std_table()).await.is_success());
        assert!(!ssd.get_apst().await.unwrap().0);
    });
}

#[test]
fn bad_tables_are_refused_and_change_nothing() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        let bad: Vec<Vec<ApstEntry>> = vec![
            vec![e(4, 100)],            // no such power state
            vec![e(0, 0), e(1, 100)],   // ITPS must be higher than the entry's own state
            vec![e(0x1F, 100)],         // 31
            vec![e(0, 0), e(0, 0), e(2, 100)], // itps == own state
        ];
        for t in bad {
            assert_eq!(ssd.set_apst(true, &t).await, NvmeStatus::INVALID_FIELD, "{t:?}");
        }
        // reserved bits in the table and in CDW11
        let buf = ssd.host_alloc(4096);
        let mut raw = build_apst_table(&std_table());
        raw[0] |= 1;
        ssd.host_copy_in(buf, &raw);
        let c = AdminCmd { prp1: buf, cdw11: 1, ..AdminCmd::set_features(FID_APST, 0, false) };
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_FIELD);
        raw[0] &= !1;
        raw[4] = 1; // reserved dword
        ssd.host_copy_in(buf, &raw);
        let c = AdminCmd { prp1: buf, cdw11: 1, ..AdminCmd::set_features(FID_APST, 0, false) };
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_FIELD);
        ssd.host_copy_in(buf, &build_apst_table(&std_table()));
        let c = AdminCmd { prp1: buf, cdw11: 3, ..AdminCmd::set_features(FID_APST, 0, false) };
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_FIELD, "CDW11 bit 1 is reserved");
        // not saveable
        let c = AdminCmd { prp1: buf, cdw11: 1, ..AdminCmd::set_features(FID_APST, 0, true) };
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        // the good table survived all of that
        let (en, t) = ssd.get_apst().await.unwrap();
        assert!(en);
        assert_eq!(&t[..3], &std_table()[..]);
    });
}

#[test]
fn an_idle_controller_steps_down_on_schedule() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.power_state_now(), 0);
        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        let t0 = now_ns();
        Timer::after_millis(90).await;
        assert_eq!(ssd.power_state_now(), 0);
        Timer::after_millis(20).await; // 110 ms: PS0 -> PS2 at 100
        assert_eq!(ssd.power_state_now(), 2);
        Timer::after_millis(150).await; // 260 ms: PS2 -> PS3 not before 300
        assert_eq!(ssd.power_state_now(), 2);
        Timer::after_millis(60).await; // 320 ms
        assert_eq!(ssd.power_state_now(), 3);
        Timer::after_millis(5000).await;
        assert_eq!(ssd.power_state_now(), 3, "PS3 has no entry: it stays");
        let s = ssd.power_stats();
        assert_eq!(s.transitions, 2);
        assert_eq!(s.wakeups, 0);
        // exact residency: PS0 until the 100 ms mark (measured from when the table was set)
        let total: u64 = s.residency_ns.iter().sum();
        assert!(total >= now_ns() - t0);
        assert!(s.residency_ns[2] >= 200 * MS && s.residency_ns[2] <= 201 * MS, "{:?}", s.residency_ns);
        assert_eq!(s.residency_ns[1], 0);
    });
}

#[test]
fn nothing_happens_while_apst_is_disabled() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(false, &std_table()).await.is_success());
        Timer::after_millis(1000).await;
        assert_eq!(ssd.power_state_now(), 0);
        assert_eq!(ssd.power_stats().transitions, 0);
    });
}

#[test]
fn entries_with_no_target_or_no_time_do_nothing() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(true, &[e(0, 100)]).await.is_success()); // ITPS 0
        Timer::after_millis(500).await;
        assert_eq!(ssd.power_state_now(), 0);
        assert!(ssd.set_apst(true, &[e(2, 0)]).await.is_success()); // ITPT 0
        Timer::after_millis(500).await;
        assert_eq!(ssd.power_state_now(), 0);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_command_wakes_the_controller_and_pays_the_exit_latency() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(4096);
        // baseline latency of an admin command and of a read
        let t = now_ns();
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        let admin_base = now_ns() - t;
        ssd.write(0, 1, hb).await;
        let t = now_ns();
        ssd.read(0, 1, hb).await;
        let read_base = now_ns() - t;

        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        Timer::after_millis(150).await;
        assert_eq!(ssd.power_state_now(), 2);
        let t = now_ns();
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        let woke = now_ns() - t;
        let ex2 = POWER_STATES[2].exlat_us as u64 * 1000;
        // (the wait runs from the moment the command arrives, so it overlaps the doorbell)
        assert!(woke >= ex2 && woke <= admin_base + ex2 + 20_000, "{woke} vs {admin_base} + {ex2}");
        assert_eq!(ssd.power_state_now(), 0, "back in the operational state");

        // from the deep state: PS3's exit latency, this time on an I/O command
        Timer::after_millis(1000).await;
        assert_eq!(ssd.power_state_now(), 3);
        let t = now_ns();
        ssd.read(0, 1, hb).await;
        let woke = now_ns() - t;
        let ex3 = POWER_STATES[3].exlat_us as u64 * 1000;
        assert!(woke >= ex3 && woke <= read_base + ex3 + 150_000, "{woke} vs {read_base} + {ex3}");
        let s = ssd.power_stats();
        assert_eq!((s.wakeups, s.wake_latency_us), (2, 5_000 + 100_000));
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn only_the_first_command_pays_for_a_wake_up() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        Timer::after_millis(1000).await;
        assert_eq!(ssd.power_state_now(), 3);
        let t = now_ns();
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        assert!(now_ns() - t >= 100 * MS);
        let t = now_ns();
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        assert!(now_ns() - t < MS, "already awake");
        assert_eq!(ssd.power_stats().wakeups, 1);
    });
}

#[test]
fn the_idle_clock_restarts_after_every_command() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        for _ in 0..6 {
            Timer::after_millis(80).await; // always under the 100 ms
            assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        }
        assert_eq!(ssd.power_state_now(), 0);
        assert_eq!(ssd.power_stats().transitions, 0);
        Timer::after_millis(120).await;
        assert_eq!(ssd.power_state_now(), 2);
    });
}

#[test]
fn a_busy_controller_does_not_idle_down_and_a_parked_aer_does_not_count() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        // an Asynchronous Event Request waits for an event for ever: that is not activity
        let _ev = ssd.async_event_request().unwrap();
        Timer::after_millis(150).await;
        assert_eq!(ssd.power_state_now(), 2);
    });
}

#[test]
fn the_host_choice_decides_where_a_wake_up_goes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_power_state(1).await.is_success());
        assert_eq!(ssd.power_state_now(), 1);
        assert!(ssd.set_apst(true, &[e(0, 0), e(2, 50)]).await.is_success());
        Timer::after_millis(100).await;
        assert_eq!(ssd.power_state_now(), 2);
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        assert_eq!(ssd.power_state_now(), 1, "back to PS1, the operational state the host chose");
        // the host feature itself is unchanged by all of this
        assert_eq!(ssd.get_feature(FID_POWER_MGMT).await.dw0, 1);
        // choosing a non-operational state puts the controller there at once; a command wakes it to the last
        // operational choice
        assert!(ssd.set_power_state(3).await.is_success());
        assert_eq!(ssd.power_state_now(), 3);
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        assert_eq!(ssd.power_state_now(), 1);
    });
}

#[test]
fn setting_a_new_table_restarts_the_dwell_timer() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        Timer::after_millis(80).await;
        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        Timer::after_millis(80).await; // 160 ms since the first table, 80 since the second
        assert_eq!(ssd.power_state_now(), 0);
        Timer::after_millis(40).await;
        assert_eq!(ssd.power_state_now(), 2);
    });
}

#[test]
fn an_operational_target_returns_without_latency() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(true, &[e(1, 50)]).await.is_success());
        Timer::after_millis(100).await;
        assert_eq!(ssd.power_state_now(), 1);
        let t = now_ns();
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        assert!(now_ns() - t < MS);
        assert_eq!(ssd.power_state_now(), 0);
        assert_eq!(ssd.power_stats().wakeups, 0);
    });
}

#[test]
fn a_controller_reset_turns_apst_off_and_returns_to_ps0() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_power_state(1).await.is_success());
        assert!(ssd.set_apst(true, &[e(0, 0), e(2, 100)]).await.is_success());
        Timer::after_millis(150).await;
        assert_eq!(ssd.power_state_now(), 2);
        ssd.ctrl_disable().await.ok();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.power_state_now(), 0);
        let (en, t) = ssd.get_apst().await.unwrap();
        assert!(!en && t.iter().all(|x| *x == ApstEntry::default()));
        assert_eq!(ssd.get_feature(FID_POWER_MGMT).await.dw0, 0);
        Timer::after_millis(500).await;
        assert_eq!(ssd.power_state_now(), 0);
    });
}

#[test]
fn residency_adds_up_to_elapsed_time() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(true, &std_table()).await.is_success());
        for _ in 0..3 {
            Timer::after_millis(500).await;
            let _ = ssd.get_feature(FID_ARBITRATION).await;
        }
        let s = ssd.power_stats();
        let sum: u64 = s.residency_ns.iter().sum();
        let now = now_ns();
        assert!(sum <= now && now - sum < 2 * MS, "{sum} of {now}");
        assert!(s.residency_ns[0] > 0 && s.residency_ns[2] > 0 && s.residency_ns[3] > 0);
    });
}

#[test]
fn the_feature_is_in_the_effects_log() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.feature_effects().await.unwrap().iter().any(|f| f.0 == FID_APST));
    });
}

#[test]
fn a_transition_is_never_early() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_apst(true, &[e(2, 100)]).await.is_success());
        Timer::after_micros(99_000).await;
        assert_eq!(ssd.power_state_now(), 0, "99 ms is not 100 ms");
        Timer::after_micros(2_000).await;
        assert_eq!(ssd.power_state_now(), 2);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_controller_busy_with_one_long_command_does_not_idle_down() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(4096);
        for l in 0..400u64 {
            assert_eq!(ssd.write(l, 1, hb).await, ssd_dma_fw_embassy::Status::Success);
        }
        assert!(ssd.set_apst(true, &[e(2, 1)]).await.is_success());
        let t0 = now_ns();
        let (st, seen) = embassy_futures::join::join(ssd.flush(), async {
            Timer::after_micros(2_500).await; // well past the 1 ms idle time, still inside the format
            ssd.power_state_now()
        })
        .await;
        assert_eq!(st, ssd_dma_fw_embassy::Status::Success);
        assert!(now_ns() - t0 > 3 * MS, "the flush must outlast the probe ({} ns)", now_ns() - t0);
        assert_eq!(seen, 0, "a command is outstanding: not idle");
        Timer::after_millis(5).await;
        assert_eq!(ssd.power_state_now(), 2, "idle again");
    });
}
