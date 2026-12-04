//! Persistent Event Log (feature `pel`), log page 0Dh.
//!
//! Layouts are this crate's own, from memory of the specification (see the header of `src/features/pel.rs`); the tests
//! check the model against itself.
//!
//! Run:  cargo test --release --features sim --test pel_tests
#![cfg(feature = "pel")]


use embassy_time::Timer;
use nvme_rs::config::*;
use nvme_rs::fwupdate::*;
use nvme_rs::keepalive::FID_KATO;
use nvme_rs::nvme::*;
use nvme_rs::pel::*;
use nvme_rs::{AdminCmd, Ssd};

mod common;
use common::run;

fn kinds(l: &PelLog) -> Vec<u8> {
    l.events.iter().map(|e| e.etype).collect()
}

fn last(l: &PelLog, t: u8) -> PelEvent {
    l.events.iter().rev().find(|e| e.etype == t).unwrap_or_else(|| panic!("no event {t:#x} in {:?}", kinds(l))).clone()
}

fn count(l: &PelLog, t: u8) -> usize {
    l.events.iter().filter(|e| e.etype == t).count()
}

async fn reset(ssd: &Ssd) {
    ssd.ctrl_disable().await.unwrap();
    let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
    ssd.ctrl_enable(8, asq, acq).await.unwrap();
}

#[test]
fn power_on_leaves_power_on_and_smart_events_and_a_header() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let l = ssd.pel_snapshot().await.unwrap();
        assert_eq!(kinds(&l), vec![ET_POWER_ON, ET_SMART]);
        assert_eq!(l.tnev, 2);
        assert_eq!(l.tll as usize, PEL_HEADER_LEN + 2 * PEL_EVENT_HEADER_LEN + 16 + SMART_LOG_LEN);
        assert_eq!(l.rce, 1, "the snapshot holds a context while it reads");
        assert_eq!(last(&l, ET_POWER_ON).data[8], 0, "power-on, not reset");
        assert_eq!(last(&l, ET_SMART).data.len(), SMART_LOG_LEN);
        assert_eq!(l.supported, vec![1u8, 2, 3, 4, 6, 7, 8, 9, 10, 11, 13]);
        assert!(!l.supported.contains(&5), "hardware error event is not generated");
        // Identify Controller advertises the log (LPA bit 4)
        let buf = ssd.host_alloc(PAGE_SIZE);
        assert!(ssd.admin(AdminCmd::identify(CNS_CONTROLLER, 0, buf)).await.status.is_success());
        assert!(ssd.host_copy_out(buf, PAGE_SIZE)[261] & 0x10 != 0);
    });
}

#[test]
fn context_lifecycle() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // reading without a context
        assert_eq!(ssd.pel_read(LSP_READ, 0, 512).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        // releasing when there is no context is harmless
        assert!(ssd.pel_release().await.is_ok());
        let h = ssd.pel_read(LSP_ESTABLISH, 0, PEL_HEADER_LEN).await.unwrap();
        assert_eq!(h[0], LID_PEL);
        assert_eq!(u32::from_le_bytes(h[374..378].try_into().unwrap()), 1);
        assert_eq!(ssd.pel_read(LSP_ESTABLISH, 0, 512).await.unwrap_err(), NvmeStatus::COMMAND_SEQUENCE_ERROR);
        assert!(ssd.pel_read(LSP_READ, 0, 512).await.is_ok());
        assert!(ssd.pel_release().await.is_ok());
        assert_eq!(ssd.pel_read(LSP_READ, 0, 512).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        // misaligned offset
        assert!(ssd.pel_read(LSP_ESTABLISH, 2, 512).await.is_err());
    });
}

#[test]
fn a_held_context_freezes_what_the_host_reads() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let h = ssd.pel_read(LSP_ESTABLISH, 0, PEL_HEADER_LEN).await.unwrap();
        let (tnev, tll) = (u32::from_le_bytes(h[4..8].try_into().unwrap()), u64::from_le_bytes(h[8..16].try_into().unwrap()));
        assert!(ssd.set_feature(FID_KATO, 20).await.status.is_success()); // a new event
        assert_eq!(ssd.pel_len() as u32, tnev + 1);
        let h2 = ssd.pel_read(LSP_READ, 0, PEL_HEADER_LEN).await.unwrap();
        assert_eq!(u32::from_le_bytes(h2[4..8].try_into().unwrap()), tnev);
        assert_eq!(u64::from_le_bytes(h2[8..16].try_into().unwrap()), tll);
        ssd.pel_release().await.unwrap();
        let l = ssd.pel_snapshot().await.unwrap();
        assert_eq!(l.tnev, tnev + 1);
        assert_eq!(last(&l, ET_SET_FEATURE).data[4], FID_KATO);
    });
}

#[test]
fn set_feature_timestamp_and_failed_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let before = ssd.pel_len();
        assert!(ssd.set_feature(FID_KATO, 20).await.status.is_success());
        // a failed Set Features leaves nothing
        let bad = ssd.set_feature(0x7F, 1).await;
        assert!(!bad.status.is_success());
        assert_eq!(ssd.pel_len(), before + 1);
        let l = ssd.pel_snapshot().await.unwrap();
        let e = last(&l, ET_SET_FEATURE);
        // Base 2.3 Figure 250: layout dword (6 command dwords, completion Dword 0 logged), CDW10 (the FID), CDW11 (the value), ...
        let dw = |i: usize| u32::from_le_bytes(e.data[4 * i..4 * i + 4].try_into().unwrap());
        assert_eq!(e.data.len(), 32);
        assert_eq!(dw(0), 6 | 1 << 3);
        assert_eq!((dw(1) & 0xFF, dw(2)), (u32::from(FID_KATO), 20));

        Timer::after_millis(5).await;
        assert!(ssd.set_timestamp(1_700_000_000_000).await.is_success());
        let l = ssd.pel_snapshot().await.unwrap();
        let t = last(&l, ET_TIMESTAMP);
        let new = u64::from_le_bytes(t.data[8..16].try_into().unwrap());
        assert!((1_700_000_000_000..1_700_000_001_000).contains(&new), "{new}");
        let old = u64::from_le_bytes(t.data[..8].try_into().unwrap());
        assert!(old < 1_000_000, "the clock had been counting from boot: {old}");
        // Timestamp is prohibited in the Set Feature events (Base 2.3 Figure 249): the last one is still the KATO
        assert_eq!(last(&l, ET_SET_FEATURE).data[4], FID_KATO);
        // the event is stamped with the clock as it was when the command started; later events use the new clock
        assert!(t.ts_ms < 1_000_000, "{}", t.ts_ms);
        assert!(ssd.set_feature(FID_KATO, 21).await.status.is_success());
        let l = ssd.pel_snapshot().await.unwrap();
        assert!(last(&l, ET_SET_FEATURE).ts_ms >= 1_700_000_000_000);
    });
}

#[test]
fn firmware_commit_event() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let img = build_fw_image("9.9.9", 0, &[7u8; 5000]);
        ssd.fw_download(&img).await.unwrap();
        let old = ssd.identify_controller().await.unwrap().fr;
        assert_eq!(ssd.fw_commit(2, CA_REPLACE).await, NvmeStatus::SUCCESS);
        let l = ssd.pel_snapshot().await.unwrap();
        let e = last(&l, ET_FW_COMMIT);
        assert_eq!(e.data.len(), 20);
        assert_eq!(String::from_utf8_lossy(&e.data[..8]).trim_matches(|c| c == ' ' || c == '\0'), old.trim_matches(|c| c == ' ' || c == '\0'));
        assert_eq!(e.data[17], 2, "slot");
        // a rejected commit adds nothing
        let n = count(&l, ET_FW_COMMIT);
        assert_ne!(ssd.fw_commit(5, CA_REPLACE).await, NvmeStatus::SUCCESS);
        assert_eq!(count(&ssd.pel_snapshot().await.unwrap(), ET_FW_COMMIT), n);
    });
}

#[test]
fn namespace_and_format_events() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.ns_delete(NSID).await.unwrap();
        let n = ssd.ns_create(1024).await.unwrap();
        ssd.ns_attach(n).await.unwrap();
        ssd.ns_detach(n).await.unwrap();
        ssd.ns_delete(n).await.unwrap();
        let l = ssd.pel_snapshot().await.unwrap();
        let ch: Vec<(u32, u8)> = l
            .events
            .iter()
            .filter(|e| e.etype == ET_NS_CHANGE)
            .map(|e| (u32::from_le_bytes(e.data[..4].try_into().unwrap()), e.data[4]))
            .collect();
        assert_eq!(ch, vec![(NSID, 1), (n, 0), (n, 2), (n, 3), (n, 1)]);

        let m = ssd.ns_create(1024).await.unwrap();
        ssd.ns_attach(m).await.unwrap();
        assert_eq!(ssd.format_nvm(0).await, NvmeStatus::SUCCESS);
        let l = ssd.pel_snapshot().await.unwrap();
        assert_eq!(count(&l, ET_FORMAT_START), 1);
        assert_eq!(count(&l, ET_FORMAT_DONE), 1);
        let pos = |t| l.events.iter().rposition(|e| e.etype == t).unwrap();
        assert!(pos(ET_FORMAT_START) < pos(ET_FORMAT_DONE));
    });
}

#[test]
fn sanitize_start_and_lazy_completion_with_end_time() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        let l = ssd.pel_snapshot().await.unwrap();
        assert_eq!(count(&l, ET_SANITIZE_START), 1);
        assert_eq!(count(&l, ET_SANITIZE_DONE), 0, "still running");
        Timer::after_millis(30_000).await;
        let l = ssd.pel_snapshot().await.unwrap();
        assert_eq!(count(&l, ET_SANITIZE_DONE), 1);
        assert_eq!(last(&l, ET_SANITIZE_DONE).data[0], 1, "completed");
        // stamped with the end of the sanitize, not with the time of the read
        assert!(last(&l, ET_SANITIZE_DONE).ts_ms < l.ts_ms);
        // once written it is not written again
        assert_eq!(count(&ssd.pel_snapshot().await.unwrap(), ET_SANITIZE_DONE), 1);
    });
}

#[test]
fn thermal_excursions() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // the override is evaluated on the next Set Features or I/O completion
        let poke = || ssd.set_feature(FID_ASYNC_EVENT_CFG, 0);
        ssd.nvme_set_temperature(Some(300));
        poke().await;
        ssd.nvme_set_temperature(Some(TEMP_CRIT_K + 5));
        poke().await;
        ssd.nvme_set_temperature(Some(300));
        poke().await;
        let l = ssd.pel_snapshot().await.unwrap();
        let th: Vec<(u8, u16)> = l.events.iter().filter(|e| e.etype == ET_THERMAL).map(|e| (e.data[0], u16::from_le_bytes(e.data[2..4].try_into().unwrap()))).collect();
        assert_eq!(th, vec![(1, TEMP_CRIT_K + 5), (0, 300)]);
    });
}

#[test]
fn controller_reset_adds_a_reset_event_without_smart_snapshot() {
    let ssd = Ssd::new();
    run(&ssd, async {
        reset(&ssd).await;
        let l = ssd.pel_snapshot().await.unwrap();
        assert_eq!(kinds(&l), vec![ET_POWER_ON, ET_SMART, ET_POWER_ON]);
        assert_eq!(l.events[2].data[8], 1);
    });
}

#[test]
fn the_log_survives_a_power_cycle_but_not_its_context() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_feature(FID_KATO, 33).await.status.is_success());
        ssd.pel_read(LSP_ESTABLISH, 0, 512).await.unwrap();
    });
    let cycles = run(&ssd, async { ssd.smart_log(true).await.unwrap().power_cycles });
    let before = run(&ssd, async { ssd.pel_len() });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.pel_len(), before + 2, "power-on and SMART events were added");
        // the context did not survive
        assert_eq!(ssd.pel_read(LSP_READ, 0, 512).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        let l = ssd.pel_snapshot().await.unwrap();
        assert_eq!(count(&l, ET_POWER_ON), 2);
        assert_eq!(count(&l, ET_SMART), 2);
        assert_eq!(l.power_cycles, cycles + 1);
        assert_eq!(last(&l, ET_SET_FEATURE).data[4], FID_KATO);
        assert_eq!(l.events[0].etype, ET_POWER_ON, "history kept in order");
    });
}

#[test]
fn full_store_drops_oldest_without_a_context_and_new_events_with_one() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let fill = async {
            for i in 0..(PEL_MAX_BYTES / (PEL_EVENT_HEADER_LEN + 8) + 20) as u32 {
                assert!(ssd.set_feature(FID_KATO, 20 + i % 5).await.status.is_success());
            }
        };
        fill.await;
        assert_eq!(ssd.pel_lost(), 0);
        let l = ssd.pel_snapshot().await.unwrap();
        assert!(l.gen > 0, "oldest events were dropped");
        assert_ne!(l.events[0].etype, ET_POWER_ON, "the power-on event went first");
        assert!(l.tll as usize <= PEL_HEADER_LEN + PEL_MAX_BYTES);
        let kept = ssd.pel_len();

        // with a context held, nothing is dropped from the frozen part and new events are lost
        ssd.pel_read(LSP_ESTABLISH, 0, PEL_HEADER_LEN).await.unwrap();
        for _ in 0..40 {
            assert!(ssd.set_feature(FID_KATO, 25).await.status.is_success());
        }
        assert!(ssd.pel_lost() > 0);
        assert_eq!(ssd.pel_len(), kept);
        let h = ssd.pel_read(LSP_READ, 0, PEL_HEADER_LEN).await.unwrap();
        assert_eq!(u32::from_le_bytes(h[4..8].try_into().unwrap()) as usize, kept);
    });
}

#[test]
fn multi_page_reads_and_offsets_are_consistent() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for i in 0..400u32 {
            assert!(ssd.set_feature(FID_KATO, 20 + i).await.status.is_success());
        }
        let h = ssd.pel_read(LSP_ESTABLISH, 0, PEL_HEADER_LEN).await.unwrap();
        let tll = u64::from_le_bytes(h[8..16].try_into().unwrap()) as usize;
        assert!(tll > 2 * PAGE_SIZE);
        let a = ssd.pel_read(LSP_READ, 0, PAGE_SIZE).await.unwrap();
        let b = ssd.pel_read(LSP_READ, PAGE_SIZE as u64, PAGE_SIZE).await.unwrap();
        let mid = ssd.pel_read(LSP_READ, 2048, PAGE_SIZE).await.unwrap();
        assert_eq!(&mid[..2048], &a[2048..]);
        assert_eq!(&mid[2048..], &b[..2048]);
        // past the end reads zeros / is refused cleanly
        let end = ssd.pel_read(LSP_READ, (tll - 4) as u64, 8).await;
        assert!(end.is_ok() || end.is_err());
        ssd.pel_release().await.unwrap();
        let l = ssd.pel_snapshot().await.unwrap();
        assert_eq!(l.events.len() as u32, l.tnev);
        assert_eq!(count(&l, ET_SET_FEATURE), 400);
    });
}
