//! Features 03h LBA Range Type, 05h Error Recovery (TLER, DULBE) and 12h Read Recovery Level.
//!
//! Run:  cargo test --release --features sim --test errrec_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::errrec::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::time::now_ns;
use ssd_dma_fw_embassy::{Ssd, Status};

mod common;
use common::run;

const UNWRITTEN: Status = Status::Other(NvmeStatus::DEALLOCATED_OR_UNWRITTEN);

async fn write_ns(ssd: &Ssd, nsid: u32, lba: u64, byte: u8) {
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(hb, PAGE_SIZE, byte);
    assert_eq!(ssd.write_ns(nsid, lba, 1, hb).await, Status::Success);
}

async fn read_ns(ssd: &Ssd, nsid: u32, lba: u64) -> (Status, u8) {
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.host_fill(hb, PAGE_SIZE, 0xEE);
    let s = ssd.read_ns(nsid, lba, 1, hb).await;
    (s, ssd.host_copy_out(hb, 1)[0])
}

async fn two_namespaces(ssd: &Ssd) {
    ssd.ns_delete(1).await.unwrap();
    for _ in 0..2 {
        let n = ssd.ns_create(500).await.unwrap();
        ssd.ns_attach(n).await.unwrap();
    }
}

#[test]
fn advertised_in_identify_and_the_supported_lists() {
    for v in NvmeVersion::ALL {
        let c = build_identify_controller(v);
        assert_ne!(u32::from_le_bytes(c[96..100].try_into().unwrap()) & 8, 0, "{v:?}: CTRATT read recovery levels");
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            assert_ne!(ssd.identify_namespace(1).await.unwrap().nsfeat & 4, 0, "NSFEAT DULBE");
            if v >= NvmeVersion::V2_0 {
                let fe = parse_feature_effects(&ssd.get_log_page(LID_FEATURE_EFFECTS, 4096, false).await.unwrap());
                for f in [FID_LBA_RANGE_TYPE, FID_ERROR_RECOVERY, FID_READ_RECOVERY_LEVEL] {
                    assert!(fe.iter().any(|&(x, _)| x == f), "{v:?}: FID {f:#x}");
                }
            }
        });
    }
}

#[test]
fn read_recovery_level_set_get_and_validation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.get_read_recovery_level(0).await, Ok(15), "default: most recovery");
        assert!(ssd.set_read_recovery_level(1, 4).await.is_success());
        assert_eq!(ssd.get_read_recovery_level(0).await, Ok(4));
        assert_eq!(ssd.set_read_recovery_level(1, 16).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.set_read_recovery_level(2, 1).await, NvmeStatus::INVALID_FIELD, "only one NVM set");
        assert_eq!(ssd.get_read_recovery_level(0).await, Ok(4), "refused sets change nothing");
        // not saveable
        let c = ssd.admin(AdminCmd { cdw12: 1, ..AdminCmd::set_features(FID_READ_RECOVERY_LEVEL, 0, true) }).await;
        assert_eq!(c.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        // default / capabilities selects
        let d = ssd.admin(AdminCmd::get_features(FID_READ_RECOVERY_LEVEL, 1)).await;
        assert_eq!(d.dw0, 15);
        let cap = ssd.admin(AdminCmd::get_features(FID_READ_RECOVERY_LEVEL, 3)).await;
        assert_eq!(cap.dw0 & 0b111, 0b100);
    });
}

#[test]
fn error_recovery_set_get_and_validation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.get_error_recovery(1).await, Ok((0, false)));
        assert!(ssd.set_error_recovery(1, 50, true).await.is_success());
        assert_eq!(ssd.get_error_recovery(1).await, Ok((50, true)));
        assert_eq!(ssd.set_error_recovery(1, 0, false).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.get_error_recovery(1).await, Ok((0, false)));
        let bad = |nsid, v| AdminCmd { nsid, ..AdminCmd::set_features(FID_ERROR_RECOVERY, v, false) };
        assert_eq!(ssd.admin(bad(1, 1 << 17)).await.status, NvmeStatus::INVALID_FIELD, "reserved bits");
        assert_eq!(ssd.admin(bad(0, 1)).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.admin(bad(3, 1)).await.status, NvmeStatus::INVALID_NAMESPACE, "not an NVM namespace");
        assert_eq!(ssd.admin(bad(7, 1)).await.status, NvmeStatus::INVALID_NAMESPACE, "does not exist");
        assert_eq!(ssd.admin(AdminCmd { nsid: 1, ..AdminCmd::set_features(FID_ERROR_RECOVERY, 1, true) }).await.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        assert_eq!(ssd.get_error_recovery(NSID_ALL).await, Err(NvmeStatus::INVALID_FIELD));
        let cap = ssd.admin(AdminCmd { nsid: 1, ..AdminCmd::get_features(FID_ERROR_RECOVERY, 3) }).await;
        assert_eq!(cap.dw0 & 0b111, 0b110, "namespace specific, changeable, not saveable");
    });
}

#[test]
fn dulbe_turns_deallocated_and_unwritten_blocks_into_an_error() {
    let ssd = Ssd::new();
    run(&ssd, async {
        write_ns(&ssd, 1, 5, 0x55).await;
        assert_eq!(read_ns(&ssd, 1, 9).await, (Status::Success, 0), "off: zeros");
        assert!(ssd.set_error_recovery(1, 0, true).await.is_success());
        assert_eq!(read_ns(&ssd, 1, 9).await.0, UNWRITTEN, "never written");
        assert_eq!(read_ns(&ssd, 1, 5).await, (Status::Success, 0x55), "written");
        let hb = ssd.host_alloc(2 * PAGE_SIZE);
        assert_eq!(ssd.read_ns(1, 5, 2, hb).await, UNWRITTEN, "a range with one unwritten block");
        // deallocating makes it an error again
        assert_eq!(ssd.trim(5, 1).await, Status::Success);
        assert_eq!(read_ns(&ssd, 1, 5).await.0, UNWRITTEN);
        // writing it back fixes it, switching DULBE off restores zeros
        write_ns(&ssd, 1, 5, 0x66).await;
        assert_eq!(read_ns(&ssd, 1, 5).await, (Status::Success, 0x66));
        assert!(ssd.set_error_recovery(1, 0, false).await.is_success());
        assert_eq!(read_ns(&ssd, 1, 9).await, (Status::Success, 0));
        // Write Uncorrectable is still a media error, not this
        ssd.write_uncorrectable(11, 1).await;
        assert!(ssd.set_error_recovery(1, 0, true).await.is_success());
        assert_eq!(read_ns(&ssd, 1, 11).await.0, Status::MediaError);
    });
}

#[test]
fn dulbe_is_per_namespace_and_nsid_all_sets_every_one() {
    let ssd = Ssd::new();
    run(&ssd, async {
        two_namespaces(&ssd).await;
        assert!(ssd.set_error_recovery(6, 0, true).await.is_success());
        assert_eq!(read_ns(&ssd, 6, 3).await.0, UNWRITTEN);
        assert_eq!(read_ns(&ssd, 1, 3).await, (Status::Success, 0));
        assert!(ssd.set_error_recovery(NSID_ALL, 7, true).await.is_success());
        assert_eq!(read_ns(&ssd, 1, 3).await.0, UNWRITTEN);
        assert_eq!(ssd.get_error_recovery(1).await, Ok((7, true)));
        assert_eq!(ssd.get_error_recovery(6).await, Ok((7, true)));
        // deleting a namespace takes its setting with it
        ssd.ns_detach(6).await.unwrap();
        ssd.ns_delete(6).await.unwrap();
        let n = ssd.ns_create(500).await.unwrap();
        assert_eq!(n, 6);
        ssd.ns_attach(6).await.unwrap();
        assert_eq!(ssd.get_error_recovery(6).await, Ok((0, false)));
        assert_eq!(read_ns(&ssd, 6, 3).await, (Status::Success, 0));
    });
}

/// Seconds-scale virtual time of one failing read of `lba`.
async fn failing_read_ms(ssd: &Ssd, nsid: u32, lba: u64) -> u64 {
    let hb = ssd.host_alloc(PAGE_SIZE);
    let t0 = now_ns();
    assert_eq!(ssd.read_ns(nsid, lba, 1, hb).await, Status::MediaError);
    (now_ns() - t0) / 1_000_000
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn an_unrecoverable_read_spends_the_recovery_level_and_tler_limits_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        write_ns(&ssd, 1, 3, 0x33).await;
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        let ppn = ssd.ftl.borrow().lookup(3).unwrap();
        ssd.ftl.borrow_mut().inject_read_errors(ppn, 100);
        let near = |ms: u64, want: u64| ms >= want && ms < want + 50;
        let full = failing_read_ms(&ssd, 1, 3).await;
        assert!(near(full, 1500), "level 15: {full} ms");
        assert!(ssd.set_read_recovery_level(1, 2).await.is_success());
        let two = failing_read_ms(&ssd, 1, 3).await;
        assert!(near(two, 200), "level 2: {two} ms");
        assert!(ssd.set_read_recovery_level(1, 0).await.is_success());
        assert!(failing_read_ms(&ssd, 1, 3).await < 50, "level 0 gives up at once");
        // TLER caps the time of a deep level, in 100 ms units, per namespace
        assert!(ssd.set_read_recovery_level(1, 15).await.is_success());
        assert!(ssd.set_error_recovery(1, 5, false).await.is_success());
        let capped = failing_read_ms(&ssd, 1, 3).await;
        assert!(near(capped, 500), "TLER 5: {capped} ms");
        assert!(ssd.set_error_recovery(1, 100, false).await.is_success());
        let loose = failing_read_ms(&ssd, 1, 3).await;
        assert!(near(loose, 1500), "TLER above the level changes nothing: {loose} ms");
    });
}

fn entry(typ: u8, attr: u8, slba: u64, nlb: u64, g: u8) -> LbaRangeEntry {
    LbaRangeEntry { typ, attr, slba, nlb, guid: [g; 16] }
}

#[test]
fn lba_range_type_defaults_to_one_filesystem_range_and_roundtrips() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let nsze = ssd.identify_namespace(1).await.unwrap().nsze;
        assert_eq!(ssd.get_lba_range_type(1).await.unwrap(), vec![entry(1, 1, 0, nsze, 0)]);
        let set = vec![entry(2, 0, 0, 100, 7), entry(3, 3, 100, 50, 8), entry(4, 1, 1000, 1, 9)];
        assert!(ssd.set_lba_range_type(1, &set).await.is_success());
        assert_eq!(ssd.get_lba_range_type(1).await.unwrap(), set);
        // default select ignores what was set; the full 64 ranges fit
        let c = ssd.admin(AdminCmd { nsid: 1, ..AdminCmd::get_features(FID_LBA_RANGE_TYPE, 3) }).await;
        assert_eq!(c.dw0 & 0b110, 0b110);
        let many: Vec<_> = (0..64).map(|i| entry(1, 0, i * 10, 10, i as u8)).collect();
        assert!(ssd.set_lba_range_type(1, &many).await.is_success());
        assert_eq!(ssd.get_lba_range_type(1).await.unwrap(), many);
    });
}

#[test]
fn lba_range_type_validation_changes_nothing_when_refused() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let good = vec![entry(1, 1, 0, 100, 1)];
        assert!(ssd.set_lba_range_type(1, &good).await.is_success());
        let nsze = ssd.identify_namespace(1).await.unwrap().nsze;
        for (why, bad) in [
            ("type 0", vec![entry(0, 0, 0, 10, 0)]),
            ("type 5", vec![entry(5, 0, 0, 10, 0)]),
            ("reserved attribute bits", vec![entry(1, 4, 0, 10, 0)]),
            ("empty range", vec![entry(1, 0, 0, 0, 0)]),
            ("past the end", vec![entry(1, 0, nsze - 1, 2, 0)]),
            ("overflow", vec![entry(1, 0, u64::MAX, 2, 0)]),
            ("overlap", vec![entry(1, 0, 0, 10, 0), entry(2, 0, 5, 10, 0)]),
            ("a good range then a bad one", vec![entry(1, 0, 0, 10, 0), entry(9, 0, 20, 10, 0)]),
        ] {
            assert_eq!(ssd.set_lba_range_type(1, &bad).await, NvmeStatus::INVALID_FIELD, "{why}");
        }
        assert_eq!(ssd.get_lba_range_type(1).await.unwrap(), good, "refused sets changed nothing");
        assert_eq!(ssd.set_lba_range_type(7, &good).await, NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.set_lba_range_type(0, &good).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.get_lba_range_type(NSID_ALL).await, Err(NvmeStatus::INVALID_FIELD));
        let c = ssd.admin(AdminCmd { nsid: 1, prp1: ssd.host_alloc(4096), ..AdminCmd::set_features(FID_LBA_RANGE_TYPE, 1 << 6, false) }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "NUM reserved bits");
    });
}

#[test]
fn lba_ranges_are_per_namespace_and_go_with_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        two_namespaces(&ssd).await;
        assert!(ssd.set_lba_range_type(6, &[entry(3, 0, 10, 20, 5)]).await.is_success());
        assert_eq!(ssd.get_lba_range_type(6).await.unwrap(), vec![entry(3, 0, 10, 20, 5)]);
        assert_eq!(ssd.get_lba_range_type(1).await.unwrap(), vec![entry(1, 1, 0, 500, 0)]);
        assert_eq!(ssd.set_lba_range_type(6, &[entry(1, 0, 400, 101, 0)]).await, NvmeStatus::INVALID_FIELD, "NS 6 has 500 blocks");
        ssd.ns_detach(6).await.unwrap();
        ssd.ns_delete(6).await.unwrap();
        let n = ssd.ns_create(300).await.unwrap();
        ssd.ns_attach(n).await.unwrap();
        assert_eq!(ssd.get_lba_range_type(6).await.unwrap(), vec![entry(1, 1, 0, 300, 0)]);
    });
}
