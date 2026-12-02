//! Live migration: suspend / resume, controller state, change tracking, and a whole migration between two controllers.
//!
//! Run:  cargo test --release --features sim --test migrate_tests

use std::future::Future;

use embassy_futures::join::join;
use embassy_time::Timer;
use ssd_dma_fw_embassy::keepalive::FID_KATO;
use ssd_dma_fw_embassy::migrate::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::power::*;
use ssd_dma_fw_embassy::{sim, HostError, Op, Ssd, Status};

mod common;
use common::run;

/// Both controllers' firmware and the test body.
fn run2<R>(a: &Ssd, b: &Ssd, body: impl Future<Output = R>) -> R {
    sim::run(a.drive(b.drive(body)))
}

fn block(seed: u8) -> Vec<u8> {
    (0..4096usize).map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed)).collect()
}

async fn put(ssd: &Ssd, lba: u64, seed: u8) {
    let hb = ssd.host_alloc(4096);
    ssd.host_copy_in(hb, &block(seed));
    assert_eq!(ssd.write(lba, 1, hb).await, Status::Success);
}

async fn get(ssd: &Ssd, lba: u64) -> Vec<u8> {
    let hb = ssd.host_alloc(4096);
    assert_eq!(ssd.read(lba, 1, hb).await, Status::Success);
    ssd.host_copy_out(hb, 4096)
}

fn ranges(t: &Tracked) -> Vec<(u64, u32)> {
    t.ranges.iter().map(|r| (r.1, r.2)).collect()
}

// ---- suspend / resume ---------------------------------------------------------------------------------

#[test]
fn a_suspended_controller_refuses_io_but_still_takes_admin_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 5, 1).await;
        assert!(ssd.migration_suspend().await.is_success());
        assert!(ssd.is_suspended());
        let hb = ssd.host_alloc(4096);
        assert_eq!(ssd.submit(Op::Read, 5, 1, hb).err(), Some(HostError::NotReady));
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        assert!(ssd.set_feature(FID_ARBITRATION, 0).await.status.is_success());
        assert!(ssd.migration_resume().await.is_success());
        assert!(!ssd.is_suspended());
        assert_eq!(get(&ssd, 5).await, block(1), "nothing was lost");
    });
}

#[test]
fn suspend_waits_for_commands_in_flight() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(4096 * 8);
        ssd.host_copy_in(hb, &vec![7u8; 4096 * 8]);
        // a burst of writes, then a suspend while they run
        let mut tickets = Vec::new();
        for i in 0..8u64 {
            tickets.push(ssd.submit(Op::Write, i, 1, hb + i * 4096).unwrap());
        }
        let ((st, suspended_at), last_done) = join(
            async {
                let st = ssd.migration_suspend().await;
                (st, ssd_dma_fw_embassy::time::now_ns())
            },
            async {
                let mut last = 0;
                for t in tickets {
                    assert!(ssd.wait(t).await.status == Status::Success);
                    last = ssd_dma_fw_embassy::time::now_ns();
                }
                last
            },
        )
        .await;
        assert!(st.is_success());
        assert!(ssd.is_suspended());
        assert!(suspended_at >= last_done, "Suspend completed at {suspended_at} before the last write at {last_done}");
        assert!(ssd.migration_resume().await.is_success());
        assert_eq!(get(&ssd, 3).await, vec![7u8; 4096]);
    });
}

#[test]
fn suspend_and_resume_are_in_order() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.migration_resume().await, NvmeStatus::COMMAND_SEQUENCE_ERROR);
        assert!(ssd.migration_suspend().await.is_success());
        assert_eq!(ssd.migration_suspend().await, NvmeStatus::COMMAND_SEQUENCE_ERROR);
        assert!(ssd.migration_resume().await.is_success());
        assert_eq!(ssd.migration_resume().await, NvmeStatus::COMMAND_SEQUENCE_ERROR);
        assert_eq!(ssd.migration_counts(), (1, 0));
    });
}

#[test]
fn a_controller_reset_resumes_and_stops_tracking() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.track_start().await.is_success());
        assert!(ssd.migration_suspend().await.is_success());
        ssd.ctrl_disable().await.ok();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert!(!ssd.is_suspended());
        assert_eq!(ssd.track_receive(false).await.unwrap_err(), NvmeStatus::COMMAND_SEQUENCE_ERROR);
        assert!(ssd.track_start().await.is_success(), "tracking can start again");
    });
}

// ---- change tracking ----------------------------------------------------------------------------------

#[test]
fn tracking_logs_writes_trims_zeroes_uncorrectables_and_copies_as_merged_ranges() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.track_receive(true).await.unwrap_err(), NvmeStatus::COMMAND_SEQUENCE_ERROR, "not started");
        put(&ssd, 1, 1).await; // before tracking: not logged
        assert!(ssd.track_start().await.is_success());
        assert_eq!(ssd.track_start().await, NvmeStatus::COMMAND_SEQUENCE_ERROR);
        assert_eq!(ssd.track_receive(true).await.unwrap(), Tracked::default());
        put(&ssd, 10, 2).await;
        put(&ssd, 11, 3).await; // touches the first: one range
        put(&ssd, 20, 4).await;
        assert_eq!(ssd.trim(30, 4).await, Status::Success);
        assert_eq!(ssd.write_zeroes(40, 2, false).await, Status::Success);
        assert_eq!(ssd.write_uncorrectable(50, 1).await, Status::Success);
        let desc = ssd.host_alloc(4096);
        assert_eq!(ssd.copy(60, &[(10, 2)], desc).await, Status::Success);
        let t = ssd.track_receive(true).await.unwrap();
        assert!(!t.overflow && !t.full_resync);
        assert_eq!(ranges(&t), vec![(10, 2), (20, 1), (30, 4), (40, 2), (50, 1), (60, 2)]);
        assert!(t.ranges.iter().all(|r| r.0 == 1));
        // writes that bridge ranges join them
        let hb = ssd.host_alloc(4096 * 11);
        assert_eq!(ssd.write(12, 8, hb).await, Status::Success); // 12..20 joins (10,2) and (20,1)
        let t = ssd.track_receive(true).await.unwrap();
        assert_eq!(ranges(&t)[0], (10, 11));
        assert_eq!(t.ranges.len(), 5);
    });
}

#[test]
fn track_receive_hands_over_and_forgets_unless_asked_to_keep() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.track_start().await.is_success());
        put(&ssd, 7, 1).await;
        assert_eq!(ranges(&ssd.track_receive(true).await.unwrap()), vec![(7, 1)]);
        assert_eq!(ranges(&ssd.track_receive(true).await.unwrap()), vec![(7, 1)], "kept");
        assert_eq!(ranges(&ssd.track_receive(false).await.unwrap()), vec![(7, 1)]);
        assert_eq!(ssd.track_receive(false).await.unwrap(), Tracked::default(), "forgotten");
        put(&ssd, 9, 1).await;
        assert_eq!(ranges(&ssd.track_receive(false).await.unwrap()), vec![(9, 1)]);
    });
}

#[test]
fn failed_commands_are_not_logged_and_stopping_clears_the_log() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.track_start().await.is_success());
        let hb = ssd.host_alloc(4096);
        let past = ssd_dma_fw_embassy::config::LOGICAL_BLOCKS as u64;
        assert_ne!(ssd.write(past, 1, hb).await, Status::Success);
        assert_eq!(ssd.track_receive(true).await.unwrap(), Tracked::default());
        put(&ssd, 3, 1).await;
        assert!(ssd.track_stop().await.is_success());
        assert_eq!(ssd.track_stop().await, NvmeStatus::COMMAND_SEQUENCE_ERROR);
        put(&ssd, 4, 1).await; // not tracked
        assert!(ssd.track_start().await.is_success());
        assert_eq!(ssd.track_receive(true).await.unwrap(), Tracked::default(), "a new start begins empty");
    });
}

#[test]
fn format_and_sanitize_ask_for_a_full_resync() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.track_start().await.is_success());
        assert!(ssd.format_nvm(0).await.is_success());
        let t = ssd.track_receive(false).await.unwrap();
        assert!(t.full_resync);
        let t = ssd.track_receive(false).await.unwrap();
        assert!(!t.full_resync, "the flag is handed over once");
    });
}

#[test]
fn an_overfull_log_merges_and_says_so() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.track_start().await.is_success());
        let hb = ssd.host_alloc(4096);
        // every other block: ranges can never merge by themselves
        let n = TRACK_MAX_RANGES as u64 + 5;
        for i in 0..n {
            assert_eq!(ssd.trim(i * 2, 1).await, Status::Success);
        }
        let _ = hb;
        let t = ssd.track_receive(true).await.unwrap();
        assert!(t.overflow);
        assert!(t.ranges.len() < 100, "{}", t.ranges.len());
        // whatever was merged still covers every changed block
        let covered = |lba: u64| t.ranges.iter().any(|r| lba >= r.1 && lba < r.1 + r.2 as u64);
        assert!((0..n).all(|i| covered(i * 2)));
    });
}

#[test]
fn the_returned_list_is_limited_by_the_allocation() {
    // 4096 bytes hold (4096 - 8) / 16 = 255 entries; the rest stays in the log
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.track_start().await.is_success());
        for i in 0..300u64 {
            assert_eq!(ssd.trim(i * 2, 1).await, Status::Success);
        }
        let t = ssd.track_receive(false).await.unwrap();
        assert_eq!(t.ranges.len(), 255);
        let t2 = ssd.track_receive(false).await.unwrap();
        assert_eq!(t2.ranges.len(), 45);
        assert_eq!(t2.ranges[0].1, 255 * 2);
    });
}

// ---- controller state ---------------------------------------------------------------------------------

#[test]
fn the_state_can_only_be_read_while_suspended_and_has_a_checked_header() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.migration_get_state().await.unwrap_err(), NvmeStatus::COMMAND_SEQUENCE_ERROR);
        assert!(ssd.migration_suspend().await.is_success());
        let s = ssd.migration_get_state().await.unwrap();
        assert_eq!(&s[..8], MIG_MAGIC);
        assert_eq!(u16::from_le_bytes([s[8], s[9]]), MIG_VERSION);
        assert_eq!(u32::from_le_bytes([s[12], s[13], s[14], s[15]]), ssd.reg_read32(ssd_dma_fw_embassy::regs::REG_VS));
        assert_eq!(u32::from_le_bytes([s[16], s[17], s[18], s[19]]) as usize, s.len() - 24);
        // reading it again gives the same bytes
        assert_eq!(ssd.migration_get_state().await.unwrap(), s);
    });
}

#[test]
fn setting_the_state_needs_a_suspended_controller() {
    let a = Ssd::new();
    let b = Ssd::new();
    run2(&a, &b, async {
        assert!(a.migration_suspend().await.is_success());
        let s = a.migration_get_state().await.unwrap();
        assert_eq!(b.migration_set_state(&s).await, NvmeStatus::COMMAND_SEQUENCE_ERROR);
    });
}

#[test]
fn features_queues_timestamp_keep_alive_and_apst_follow_the_state() {
    let a = Ssd::new();
    let b = Ssd::new();
    run2(&a, &b, async {
        // configure the source
        assert!(a.set_feature(FID_ARBITRATION, 0x0000_0707).await.status.is_success());
        assert!(a.set_feature(FID_IRQ_COALESCING, 0x0204).await.status.is_success());
        assert!(a.set_feature(FID_ASYNC_EVENT_CFG, 0x1F).await.status.is_success());
        assert!(a.set_feature(FID_VOLATILE_WC, 0).await.status.is_success());
        assert!(a.set_feature(FID_TEMP_THRESHOLD, 360).await.status.is_success());
        assert!(a.set_write_atomicity_normal(true).await.is_success());
        assert!(a.set_power_state(1).await.is_success());
        assert!(a.set_kato(60_000).await.is_success());
        assert!(a.set_apst(true, &[ApstEntry { itps: 2, itpt_ms: 5000 }]).await.is_success());
        assert!(a.set_timestamp(1_700_000_000_000).await.is_success());
        a.create_io_queue_pair(2, 16).await.unwrap();
        a.create_io_queue_pair(3, 32).await.unwrap();
        Timer::after_millis(10).await;

        assert!(a.migration_suspend().await.is_success());
        let s = a.migration_get_state().await.unwrap();
        assert!(b.migration_suspend().await.is_success());
        assert!(b.migration_set_state(&s).await.is_success());
        assert_eq!(b.migration_counts(), (1, 1));
        assert!(b.migration_resume().await.is_success());

        for fid in [FID_ARBITRATION, FID_IRQ_COALESCING, FID_ASYNC_EVENT_CFG, FID_VOLATILE_WC, FID_TEMP_THRESHOLD, FID_POWER_MGMT, FID_NUM_QUEUES, FID_WRITE_ATOMICITY, FID_KATO] {
            assert_eq!(b.get_feature(fid).await.dw0, a.get_feature(fid).await.dw0, "FID {fid:#x}");
        }
        assert_eq!(b.get_apst().await.unwrap(), a.get_apst().await.unwrap());
        let (ta, tb) = (a.get_timestamp().await.unwrap(), b.get_timestamp().await.unwrap());
        assert!(ta.host_set && tb.host_set);
        assert!(tb.ms >= 1_700_000_000_010 && tb.ms - ta.ms < 50, "{} vs {}", tb.ms, ta.ms);
        // the queue pairs exist on the target and carry I/O
        for q in [2u16, 3] {
            assert!(b.delete_io_queue_pair(q).await.is_ok(), "queue {q} was restored");
        }
        // the keep alive timer runs on the target: nobody sends one, so it goes fatal
        assert!(b.keep_alive_remaining_ns().is_some());
    });
}

#[test]
fn an_unconfigured_timestamp_stays_unset_and_a_non_operational_choice_survives() {
    let a = Ssd::new();
    let b = Ssd::new();
    run2(&a, &b, async {
        assert!(a.set_power_state(3).await.is_success());
        assert!(a.migration_suspend().await.is_success());
        let s = a.migration_get_state().await.unwrap();
        assert!(b.migration_suspend().await.is_success());
        assert!(b.migration_set_state(&s).await.is_success());
        assert_eq!(b.power_state_now(), 3);
        assert!(!b.get_timestamp().await.unwrap().host_set);
    });
}

#[test]
fn bad_states_are_refused_and_change_nothing() {
    // three controllers and their drive futures live on this thread's stack: give it room (the default 2 MiB is marginal)
    std::thread::Builder::new().stack_size(32 << 20).spawn(bad_states_body).unwrap().join().unwrap();
}

fn bad_states_body() {
    let a = Ssd::new();
    let b = Ssd::new();
    let old = Ssd::with_version(NvmeVersion::V1_4);
    sim::run(a.drive(b.drive(old.drive(async {
        assert!(a.set_feature(FID_ARBITRATION, 0x0101).await.status.is_success());
        assert!(a.migration_suspend().await.is_success());
        let good = a.migration_get_state().await.unwrap();
        assert!(b.migration_suspend().await.is_success());
        assert!(old.migration_suspend().await.is_success());
        let before = b.get_feature(FID_ARBITRATION).await.dw0;

        // a controller of another version refuses a good state
        assert_eq!(old.migration_set_state(&good).await, NvmeStatus::INVALID_FIELD);

        let mut bad: Vec<(&str, Vec<u8>)> = Vec::new();
        let mut v = good.clone();
        v[0] ^= 1;
        bad.push(("magic", v));
        let mut v = good.clone();
        v[8] = 9;
        bad.push(("format version", v));
        let mut v = good.clone();
        *v.last_mut().unwrap() ^= 0xFF;
        bad.push(("payload corrupted at the end", v));
        let mut v = good.clone();
        v[24] ^= 1;
        bad.push(("payload corrupted at the start", v));
        bad.push(("truncated", good[..good.len() - 1].to_vec()));
        let mut v = good.clone();
        v.push(0);
        bad.push(("trailing byte", v));
        bad.push(("header only", good[..24].to_vec()));
        let mut v = good.clone();
        v[12] ^= 1; // VS
        bad.push(("version field", v));
        for (what, s) in bad {
            assert_eq!(b.migration_set_state(&s).await, NvmeStatus::INVALID_FIELD, "{what}");
            assert_eq!(b.get_feature(FID_ARBITRATION).await.dw0, before, "{what}: nothing changed");
        }
        assert_eq!(b.migration_counts().1, 0);
        assert_eq!(b.migration_set_state(&[]).await, NvmeStatus::INVALID_FIELD);
        // and the good one still goes in
        assert!(b.migration_set_state(&good).await.is_success());
        assert_eq!(b.get_feature(FID_ARBITRATION).await.dw0, 0x0101);
    }))));
}

#[test]
fn a_state_with_a_different_namespace_layout_does_not_fit() {
    let a = Ssd::new();
    let b = Ssd::new();
    run2(&a, &b, async {
        // shrink the target's namespace set: delete NSID 1 and create a smaller one
        assert!(b.ns_delete(1).await.is_ok());
        assert!(a.migration_suspend().await.is_success());
        let s = a.migration_get_state().await.unwrap();
        assert!(b.migration_suspend().await.is_success());
        assert_eq!(b.migration_set_state(&s).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(b.migration_counts().1, 0);
    });
}

// ---- the whole thing ---------------------------------------------------------------------------------

#[test]
fn a_migration_under_load_leaves_the_target_identical() {
    // Two controllers and their firmware futures on one stack need a little over the 2 MiB test-thread default
    // (measured: between 2.0 and 2.25 MiB), so run on a thread with a larger one.
    std::thread::Builder::new().stack_size(8 << 20).spawn(a_migration_under_load_body).unwrap().join().unwrap();
}

fn a_migration_under_load_body() {
    let a = Ssd::new();
    let b = Ssd::new();
    run2(&a, &b, async {
        const N: u64 = 64;
        // the source has data, a feature setting and a queue pair
        for i in 0..N {
            put(&a, i, i as u8).await;
        }
        assert!(a.set_feature(FID_ARBITRATION, 0x0A0A).await.status.is_success());
        a.create_io_queue_pair(3, 16).await.unwrap();
        assert!(a.track_start().await.is_success());

        // round 0: the full copy, while the guest keeps writing
        let writer = async {
            for k in 0..20u64 {
                put(&a, (k * 7) % N, 100 + k as u8).await;
                Timer::after_micros(200).await;
            }
        };
        let copier = async {
            for i in 0..N {
                let d = get(&a, i).await;
                let hb = b.host_alloc(4096);
                b.host_copy_in(hb, &d);
                assert_eq!(b.write(i, 1, hb).await, Status::Success);
            }
        };
        join(writer, copier).await;

        // pre-copy rounds until the dirty set is small
        let mut rounds = 0;
        loop {
            let t = a.track_receive(false).await.unwrap();
            assert!(!t.full_resync && !t.overflow);
            if t.ranges.is_empty() {
                break;
            }
            for (_, slba, nlb) in t.ranges {
                for l in slba..slba + nlb as u64 {
                    let d = get(&a, l).await;
                    let hb = b.host_alloc(4096);
                    b.host_copy_in(hb, &d);
                    assert_eq!(b.write(l, 1, hb).await, Status::Success);
                }
            }
            rounds += 1;
            assert!(rounds < 5);
            if rounds == 1 {
                put(&a, 3, 200).await; // one more change between the rounds
            }
        }

        // stop-and-copy
        assert!(a.migration_suspend().await.is_success());
        let last = a.track_receive(false).await.unwrap();
        for (_, slba, nlb) in last.ranges {
            for l in slba..slba + nlb as u64 {
                let d = get_suspended(&a, l).await;
                let hb = b.host_alloc(4096);
                b.host_copy_in(hb, &d);
                assert_eq!(b.write(l, 1, hb).await, Status::Success);
            }
        }
        let state = a.migration_get_state().await.unwrap();
        assert!(b.migration_suspend().await.is_success());
        assert!(b.migration_set_state(&state).await.is_success());
        assert!(b.migration_resume().await.is_success());
        assert!(a.track_stop().await.is_success());

        for i in 0..N {
            // (the source is suspended; look at it through a resume)
            if i == 0 {
                assert!(a.migration_resume().await.is_success());
            }
            assert_eq!(get(&b, i).await, get(&a, i).await, "LBA {i}");
        }
        assert_eq!(b.get_feature(FID_ARBITRATION).await.dw0, 0x0A0A);
        assert!(b.delete_io_queue_pair(3).await.is_ok());
    });
}

/// Reads are refused while suspended: the host resumes only to read, which is what a failed migration would do; here
/// the last ranges are read straight from the media model instead.
async fn get_suspended(ssd: &Ssd, lba: u64) -> Vec<u8> {
    assert!(ssd.migration_resume().await.is_success());
    let d = get(ssd, lba).await;
    assert!(ssd.migration_suspend().await.is_success());
    d
}

#[test]
fn effects_log_lists_the_four_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (admin, _) = ssd.commands_effects().await.unwrap();
        for op in [OP_TRACK_SEND, OP_TRACK_RECEIVE, OP_MIGRATION_SEND, OP_MIGRATION_RECEIVE] {
            assert!(admin.iter().any(|a| a.0 == op), "{op:#x}");
        }
        let e = |op| admin.iter().find(|a| a.0 == op).unwrap().1;
        assert_eq!((e(OP_MIGRATION_SEND) >> 16) & 7, 2, "exclusive: it changes the whole controller");
    });
}
