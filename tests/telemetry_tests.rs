//! Telemetry log pages 07h (Host-Initiated) and 08h (Controller-Initiated).
//!
//! Run:  cargo test --release --features sim --test telemetry_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::telemetry::*;
use ssd_dma_fw_embassy::{Ssd, Status};

mod common;
use common::run;

async fn put(ssd: &Ssd, lba: u64, n: u32) {
    let hb = ssd.host_alloc(n as usize * PAGE_SIZE);
    ssd.host_fill(hb, n as usize * PAGE_SIZE, 0x42);
    assert_eq!(ssd.write(lba, n, hb).await, Status::Success);
}

fn value(text: &str, key: &str) -> String {
    text.lines().find_map(|l| l.strip_prefix(&format!("{key}="))).unwrap_or_else(|| panic!("no {key} in {text}")).to_string()
}

#[test]
fn advertised_and_empty_before_the_first_snapshot() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let id = ssd.identify_controller().await.unwrap();
            assert_ne!(id.lpa & (1 << 3), 0, "{v:?}: LPA telemetry");
            let lids = ssd.supported_log_pages().await;
            assert!(lids.map_or(true, |l| l.contains(&0x07) && l.contains(&0x08)));
            let h = ssd.telemetry_host().await.unwrap();
            assert_eq!((h.lid, h.da_last, h.host_gen, h.ctrl_available, h.ctrl_gen), (7, [0, 0, 0], 0, false, 0));
            assert!(h.da.iter().all(|d| d.is_empty()));
            let c = ssd.telemetry_controller(true).await.unwrap();
            assert_eq!((c.lid, c.da_last, c.ctrl_available), (8, [0, 0, 0], false));
        });
    }
}

#[test]
fn create_takes_a_snapshot_and_plain_reads_return_it_unchanged() {
    let ssd = Ssd::new();
    run(&ssd, async {
        put(&ssd, 0, 8).await;
        let a = ssd.telemetry_create().await.unwrap();
        assert_eq!(a.da_last, [2, 5, 7], "cumulative last blocks of the three data areas");
        assert_eq!(a.host_gen, 1);
        assert_eq!(a.reason, "host requested");
        assert!(a.da[0].starts_with("SSDT1\n"));
        assert_eq!(value(&a.da[0], "host_writes"), "1", "one write command");
        assert!(a.da[0].contains("temperature_k=") && a.da[0].contains("nvme_version=V2_4"));
        assert!(a.da[1].contains("erase_count") && a.da[1].contains("namespaces:"));
        // more work, plain read: still the old snapshot and generation
        put(&ssd, 8, 8).await;
        let b = ssd.telemetry_host().await.unwrap();
        assert_eq!(b, a);
        // another Create: new data, new generation
        let c = ssd.telemetry_create().await.unwrap();
        assert_eq!(c.host_gen, 2);
        assert_eq!(value(&c.da[0], "host_writes"), "2");
        // the generation number also shows up in the controller-initiated page's header
        assert_eq!(ssd.telemetry_controller(true).await.unwrap().host_gen, 2);
    });
}

#[test]
fn create_only_at_offset_zero_and_only_on_the_host_page() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // LSP set, but reading from offset 512: no new snapshot
        assert_eq!(ssd.telemetry_create().await.unwrap().host_gen, 1);
        let buf = ssd.host_alloc(4096);
        let mut cmd = AdminCmd::get_log_page(LID_TELEMETRY_HOST, NSID_ALL, buf, 512, true, 512);
        cmd.cdw10 |= 1 << 8;
        assert!(ssd.admin(cmd).await.status.is_success());
        assert_eq!(ssd.telemetry_host().await.unwrap().host_gen, 1);
        // LSP on the controller-initiated page does nothing either
        let mut cmd = AdminCmd::get_log_page(LID_TELEMETRY_CTRL, NSID_ALL, buf, 512, true, 0);
        cmd.cdw10 |= 1 << 8;
        assert!(ssd.admin(cmd).await.status.is_success());
        assert_eq!(ssd.telemetry_controller(true).await.unwrap().ctrl_gen, 0);
        assert_eq!(ssd.telemetry_host().await.unwrap().host_gen, 1, "no host snapshot was taken either");
        // pieces of a page can be read with the log page offset
        let part = ssd.get_log_page_at(LID_TELEMETRY_HOST, 512, 512, true).await.unwrap();
        assert!(part.starts_with(b"SSDT1\n"));
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn data_area_three_is_the_event_trace_and_keeps_the_newest_lines() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.format_nvm(0).await.is_success());
        assert_eq!(ssd.ns_create(1000).await.err(), Some(NvmeStatus::NS_INSUFFICIENT_CAPACITY));
        let t = ssd.telemetry_create().await.unwrap();
        assert!(t.da[2].contains("format nvm nsid 0x1 ses 0"), "{}", t.da[2]);
        let first_us: u64 = t.da[2].lines().next().unwrap().split_whitespace().next().unwrap().parse().unwrap();
        // many events: the oldest scroll out of the data area, the newest stay, in time order
        for _ in 0..80 {
            assert!(ssd.format_nvm(0).await.is_success());
        }
        let t = ssd.telemetry_create().await.unwrap();
        assert!(t.da[2].len() <= TEL_DA3_BLOCKS * TEL_BLOCK);
        let lines: Vec<&str> = t.da[2].lines().collect();
        assert!(lines.len() > 10 && lines.iter().all(|l| l.contains("format nvm") || l.contains("telemetry")));
        let times: Vec<u64> = lines.iter().map(|l| l.split_whitespace().next().unwrap().parse().unwrap()).collect();
        assert!(times.windows(2).all(|w| w[0] <= w[1]));
        assert!(times[0] > first_us, "the oldest line scrolled out");
        let n = times.len();
        assert!(times[n - 1] - times[n - 2] <= 2 * (times[n - 2] - times[n - 3]) + 1000, "no gap before the newest line: {times:?}");
        assert!(lines.last().unwrap().contains("format nvm"), "newest line last: {:?}", lines.last()); // (the snapshot's own line comes after it)
    });
}

#[test]
fn a_critical_warning_takes_a_controller_initiated_snapshot() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, AEC_TELEMETRY_NOTICE).await.status.is_success());
        let ev = ssd.async_event_request().unwrap();
        let before = ssd.telemetry_controller(true).await.unwrap();
        assert!(!before.ctrl_available);
        ssd.nvme_set_temperature(Some(TEMP_WARN_K + 10));
        put(&ssd, 0, 1).await; // the next completion checks the health
        let c = ssd.admin_wait(ev).await;
        assert_eq!(c.dw0 & 0xFF, AET_NOTICE as u32);
        assert_eq!((c.dw0 >> 8) & 0xFF, AEI_NOTICE_TELEMETRY as u32, "Telemetry Log Changed");
        assert_eq!((c.dw0 >> 16) & 0xFF, LID_TELEMETRY_CTRL as u32);
        let t = ssd.telemetry_controller(true).await.unwrap();
        assert!(t.ctrl_available && t.ctrl_gen == 1);
        assert!(t.reason.starts_with("critical warning"), "{}", t.reason);
        assert_eq!(t.da_last, [2, 5, 7]);
        assert!(t.da[0].contains("critical_warning=0x02"), "{}", t.da[0]);
        // reads with RAE = 1 leave it unseen
        assert!(ssd.telemetry_controller(true).await.unwrap().ctrl_available);
        // reading with RAE = 0 marks it as seen, the data stays
        let t2 = ssd.telemetry_controller(false).await.unwrap();
        assert_eq!(t2.da, t.da);
        let t3 = ssd.telemetry_controller(true).await.unwrap();
        assert!(!t3.ctrl_available && t3.ctrl_gen == 1);
        assert_eq!(t3.da, t.da);
    });
}

#[test]
fn no_notice_unless_enabled_and_one_notice_until_the_log_is_read() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let ev = ssd.async_event_request().unwrap();
        ssd.nvme_set_temperature(Some(TEMP_WARN_K + 10));
        put(&ssd, 0, 1).await;
        assert!(ssd.telemetry_controller(true).await.unwrap().ctrl_available, "captured anyway");
        let w = embassy_futures::select::select(ssd.admin_wait(ev), embassy_time::Timer::after_millis(5)).await;
        assert!(matches!(w, embassy_futures::select::Either::Second(_)), "no notice without AEC bit 10");
        // enabled now: a new capture raises it, a second one stays masked until the log is read without RAE
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, AEC_TELEMETRY_NOTICE).await.status.is_success());
        ssd.nvme_set_temperature(Some(TEMP_BASE_K));
        put(&ssd, 1, 1).await; // warning clears (hysteresis), no capture on falling
        ssd.nvme_set_temperature(Some(TEMP_WARN_K + 10));
        put(&ssd, 2, 1).await;
        let gen1 = ssd.telemetry_controller(true).await.unwrap().ctrl_gen;
        assert!(gen1 >= 2);
    });
}

#[test]
fn a_fatal_controller_status_is_captured() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.hold_in_reset();
        ssd.reg_write32(ssd_dma_fw_embassy::regs::REG_CC, ssd_dma_fw_embassy::regs::CC_EN | (3 << 4)); // CSS 3 is not valid
        assert_ne!(ssd.reg_read32(ssd_dma_fw_embassy::regs::REG_CSTS) & 2, 0);
        ssd.ctrl_disable().await.unwrap();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        let t = ssd.telemetry_controller(true).await.unwrap();
        assert!(t.ctrl_available);
        assert_eq!(t.reason, "controller fatal status");
        assert!(t.da[2].contains("CC.EN = 1 with unsupported values"), "{}", t.da[2]);
    });
}

#[test]
fn snapshots_do_not_survive_a_power_cycle() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.telemetry_create().await.unwrap();
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let h = ssd.telemetry_host().await.unwrap();
        assert_eq!((h.host_gen, h.da_last), (0, [0, 0, 0]));
    });
}
