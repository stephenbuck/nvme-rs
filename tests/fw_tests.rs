//! Firmware update: Firmware Image Download (11h), Firmware Commit (10h), slots, activation.
//!
//! Run:  cargo test --release --features sim --test fw_tests


use embassy_time::Instant;
use nvme_rs::config::*;
use nvme_rs::fwupdate::*;
use nvme_rs::nvme::*;
use nvme_rs::{AdminCmd, NvmeVersion, Ssd, Status};

mod common;
use common::run;

fn payload(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)).collect()
}

fn img(rev: &str, flags: u32, n: usize) -> Vec<u8> {
    build_fw_image(rev, flags, &payload(n, rev.as_bytes()[0]))
}

async fn fr(ssd: &Ssd) -> String {
    ssd.identify_controller().await.unwrap().fr
}

// ---- pure ---------------------------------------------------------------------------------------

#[test]
fn image_format() {
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    let i = img("1.2.3", IMG_FLAG_REQUIRES_RESET, 5000);
    assert_eq!(i.len(), IMG_HEADER_LEN + 5000);
    let p = parse_fw_image(&i).unwrap();
    assert_eq!((p.activation, p.size, &p.rev), (Activation::ControllerReset, i.len() as u32, b"1.2.3   "));
    // trailing padding is ignored; a flipped bit, wrong magic or truncation are not
    let mut padded = i.clone();
    padded.extend([0u8; 100]);
    assert_eq!(parse_fw_image(&padded), Some(p));
    let mut bad = i.clone();
    bad[IMG_HEADER_LEN + 10] ^= 1;
    assert!(parse_fw_image(&bad).is_none());
    let mut bad = i.clone();
    bad[0] = b'X';
    assert!(parse_fw_image(&bad).is_none());
    assert!(parse_fw_image(&i[..i.len() - 1]).is_none());
    assert!(parse_fw_image(&i[..10]).is_none());
    // slot log layout
    let s = Some(p);
    let l = build_fw_slot_log_for(2, 3, &[None, s, s]);
    assert_eq!((l[0], l.len()), (0x32, 512));
    assert_eq!(&l[16..24], b"1.2.3   ");
    assert_eq!(&l[8..16], &[0u8; 8]);
    let parsed = parse_fw_slot_log(&l);
    assert_eq!((parsed.active, parsed.next), (2, 3));
    assert_eq!(parsed.revs[1].as_deref(), Some("1.2.3"));
    assert_eq!(parsed.revs[0], None);
}

// ---- discovery ------------------------------------------------------------------------------------

#[test]
fn identify_log_and_effects() {
    for v in [NvmeVersion::V1_4, NvmeVersion::V2_4] {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let id = ssd.identify_controller().await.unwrap();
            assert_eq!(id.oacs & 0x4, 0x4, "Firmware Commit / Image Download supported");
            assert_eq!(id.frmw, ((FW_SLOTS as u8) << 1) | 0x10); // slots, activation without reset, slot 1 writable
            assert_eq!((id.fwug, id.mtfa), (FW_FWUG, FW_MTFA));
            assert_eq!(id.fr, "0.2.0");
            let l = ssd.fw_slot_info().await.unwrap();
            assert_eq!((l.active, l.next), (1, 0));
            assert_eq!(l.revs[0].as_deref(), Some("0.2.0"));
            assert!(l.revs[1..].iter().all(Option::is_none));
            let (adm, _) = ssd.commands_effects().await.unwrap();
            let e = |op: u8| adm.iter().find(|x| x.0 == op).map(|x| x.1);
            assert_eq!(e(OP_FW_DOWNLOAD), Some(CE_CSUPP));
            assert_eq!(e(OP_FW_COMMIT), Some(CE_CSUPP | CE_CCC));
        });
    }
}

// ---- download -----------------------------------------------------------------------------------------

#[test]
fn download_validation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c4k = vec![0xAAu8; 4096];
        // offset must be a multiple of the update granularity (4 KiB)
        assert_eq!(ssd.fw_download_chunk(1024, &c4k[..1024]).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.fw_download_chunk(4096 + 4, &c4k[..8]).await, Err(NvmeStatus::INVALID_FIELD));
        // beyond the download area
        assert_eq!(ssd.fw_download_chunk(FW_IMAGE_MAX, &c4k[..4]).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.fw_download_chunk(FW_IMAGE_MAX - 4096, &c4k).await, Ok(()));
        // more than one command can carry
        let buf = ssd.host_alloc(4096);
        let c = ssd
            .admin(AdminCmd { opcode: OP_FW_DOWNLOAD, prp1: buf, cdw10: 1024, cdw11: 0, ..Default::default() })
            .await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);

        // overlap with data already received -> Overlapping Range; the same range again replaces it
        assert_eq!(ssd.fw_download_chunk(0, &c4k).await, Ok(()));
        assert_eq!(ssd.fw_download_chunk(0, &c4k[..2048]).await, Err(NvmeStatus::OVERLAPPING_RANGE));
        assert_eq!(ssd.fw_download_chunk(0, &c4k).await, Ok(()));
        assert_eq!(NvmeStatus::OVERLAPPING_RANGE.sct, 1);
        assert_eq!(NvmeStatus::OVERLAPPING_RANGE.sc, 0x14);

        // a failed data transfer changes nothing
        let c = ssd
            .admin(AdminCmd { opcode: OP_FW_DOWNLOAD, prp1: 0x1000, cdw10: 1023, cdw11: 2 * 1024, ..Default::default() })
            .await;
        assert_eq!(c.status, NvmeStatus::DATA_TRANSFER_ERROR);
        assert_eq!(ssd.fw_download_chunk(8192, &c4k).await, Ok(())); // that range is still free
    });
}

#[test]
fn retransmitted_chunk_replaces_the_data() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let image = img("2.0.0", 0, 9000);
        let mut garbled = image.clone();
        garbled[4096 + 50] ^= 0xFF;
        ssd.fw_download(&garbled).await.unwrap();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE).await, NvmeStatus::FW_INVALID_IMAGE); // CRC fails
        // resend only the damaged chunk
        ssd.fw_download_chunk(4096, &image[4096..8192]).await.unwrap();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fw_slot_info().await.unwrap().revs[1].as_deref(), Some("2.0.0"));
    });
}

// ---- commit: replace / activate at reset ---------------------------------------------------------------------

#[test]
fn replace_without_activation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.fw_download(&img("1.0.0", 0, 20_000)).await.unwrap();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE).await, NvmeStatus::SUCCESS);
        let l = ssd.fw_slot_info().await.unwrap();
        assert_eq!((l.active, l.next), (1, 0));
        assert_eq!(l.revs[1].as_deref(), Some("1.0.0"));
        assert_eq!(fr(&ssd).await, "0.2.0"); // still running the old one
        // the download area was consumed
        assert_eq!(ssd.fw_commit(3, CA_REPLACE).await, NvmeStatus::FW_INVALID_IMAGE);
    });
}

#[test]
fn replace_and_activate_at_reset_survives_power_cycle() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.host_fill(hb, PAGE_SIZE, 0x42);
        assert_eq!(ssd.write(7, 1, hb).await, Status::Success);
        ssd.fw_download(&img("1.1.0", IMG_FLAG_REQUIRES_RESET, 6000)).await.unwrap();
        assert_eq!(ssd.fw_commit(3, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        let l = ssd.fw_slot_info().await.unwrap();
        assert_eq!((l.active, l.next), (1, 3));
        assert_eq!(fr(&ssd).await, "0.2.0");
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let l = ssd.fw_slot_info().await.unwrap();
        assert_eq!((l.active, l.next), (3, 0));
        assert_eq!(l.revs[0].as_deref(), Some("0.2.0")); // the old image is still in slot 1
        assert_eq!(l.revs[2].as_deref(), Some("1.1.0"));
        assert_eq!(fr(&ssd).await, "1.1.0");
        // and it keeps running the new one across further cycles
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.fw_slot_info().await.unwrap().active, 3);
        assert_eq!(fr(&ssd).await, "1.1.0");
    });
}

#[test]
fn activate_existing_slot_at_reset() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.fw_download(&img("1.0.0", 0, 100)).await.unwrap();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE).await, NvmeStatus::SUCCESS);
        // slot 0, an empty slot, and a slot that does not exist
        for fs in [0u8, 3, 4, 7] {
            assert_eq!(ssd.fw_commit(fs, CA_ACTIVATE_AT_RESET).await, NvmeStatus::FW_INVALID_SLOT, "slot {fs}");
        }
        assert_eq!(ssd.fw_commit(2, CA_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 2);
        // a later choice wins
        assert_eq!(ssd.fw_commit(1, CA_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 1);
        assert_eq!(ssd.fw_commit(2, CA_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(fr(&ssd).await, "1.0.0");
        // roll back to the factory image
        assert_eq!(ssd.fw_commit(1, CA_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(fr(&ssd).await, "0.2.0");
        assert_eq!(ssd.fw_slot_info().await.unwrap().active, 1);
    });
}

#[test]
fn controller_picks_the_slot() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for rev in ["1.0.0", "1.0.1", "1.0.2"] {
            ssd.fw_download(&img(rev, 0, 64)).await.unwrap();
            assert_eq!(ssd.fw_commit(0, CA_REPLACE).await, NvmeStatus::SUCCESS);
            let l = ssd.fw_slot_info().await.unwrap();
            // slot 1 (running) is never chosen: 2, then 3, then the lowest non-running slot again
            assert_eq!(l.revs[0].as_deref(), Some("0.2.0"), "after {rev}");
        }
        let l = ssd.fw_slot_info().await.unwrap();
        assert_eq!(l.revs[1].as_deref(), Some("1.0.2")); // slot 2 was reused for the third image
        assert_eq!(l.revs[2].as_deref(), Some("1.0.1"));
    });
}

#[test]
fn replacing_the_pending_slot_cancels_the_activation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.fw_download(&img("1.0.0", 0, 64)).await.unwrap();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 2);
        ssd.fw_download(&img("1.0.1", 0, 64)).await.unwrap();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 0);
    });
}

#[test]
fn commit_validation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // nothing downloaded
        assert_eq!(ssd.fw_commit(2, CA_REPLACE).await, NvmeStatus::FW_INVALID_IMAGE);
        let image = img("1.0.0", 0, 9000);
        // a gap: chunks 0 and 2 only
        ssd.fw_download_chunk(0, &image[..4096]).await.unwrap();
        ssd.fw_download_chunk(8192, &image[8192..]).await.unwrap();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE).await, NvmeStatus::FW_INVALID_IMAGE);
        ssd.fw_download_chunk(4096, &image[4096..8192]).await.unwrap(); // fill the gap
        // slot out of range is checked before the image
        assert_eq!(ssd.fw_commit(4, CA_REPLACE).await, NvmeStatus::FW_INVALID_SLOT);
        assert_eq!(ssd.fw_commit(7, CA_REPLACE).await, NvmeStatus::FW_INVALID_SLOT);
        // reserved / unsupported commit actions, boot partition id, reserved bits
        for ca in [4u8, 5, 6, 7] {
            assert_eq!(ssd.fw_commit(2, ca).await, NvmeStatus::INVALID_FIELD, "CA {ca}");
        }
        assert_eq!(ssd.fw_commit_raw(2 | (1 << 31)).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.fw_commit_raw(2 | (1 << 8)).await, NvmeStatus::INVALID_FIELD);
        // none of that consumed the image
        assert_eq!(ssd.fw_commit(2, CA_REPLACE).await, NvmeStatus::SUCCESS);
        // statuses
        assert_eq!((NvmeStatus::FW_INVALID_SLOT.sct, NvmeStatus::FW_INVALID_SLOT.sc), (1, 6));
        assert_eq!((NvmeStatus::FW_INVALID_IMAGE.sct, NvmeStatus::FW_INVALID_IMAGE.sc), (1, 7));
    });
}

// ---- live activation -----------------------------------------------------------------------------------------------

#[test]
fn live_activation_without_reset() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.host_fill(hb, PAGE_SIZE, 0x5C);
        assert_eq!(ssd.write(11, 1, hb).await, Status::Success);
        ssd.fw_download(&img("3.0.0", 0, 30_000)).await.unwrap();
        let t0 = Instant::now();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE_ACTIVATE_NOW).await, NvmeStatus::SUCCESS);
        let took = Instant::now().as_micros() - t0.as_micros();
        assert!(took * 1000 < FW_MTFA as u64 * 100_000_000, "activation exceeded MTFA: {took} us");
        let l = ssd.fw_slot_info().await.unwrap();
        assert_eq!((l.active, l.next), (2, 0));
        assert_eq!(fr(&ssd).await, "3.0.0");
        // the drive kept its data and works
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.read(11, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x5C));
    });
}

#[test]
fn live_activation_holds_io_and_lets_in_flight_commands_finish() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, async {
        ssd.host_fill(hb, 16 * PAGE_SIZE, 1);
        ssd.fw_download(&img("3.0.0", 0, 100)).await.unwrap();
        // a write is in flight (held at the media) when the commit arrives
        let media = ssd.ftl.lock().await;
        let w1 = ssd.submit(nvme_rs::Op::Write, 0, 16, hb).unwrap();
        for _ in 0..20 {
            embassy_futures::yield_now().await;
        }
        let t = ssd.admin_submit(AdminCmd { opcode: OP_FW_COMMIT, cdw10: 2 | ((CA_REPLACE_ACTIVATE_NOW as u32) << 3), ..Default::default() }).unwrap();
        for _ in 0..20 {
            embassy_futures::yield_now().await;
        }
        // a command submitted during the activation waits for it to end
        let r = ssd.submit(nvme_rs::Op::Read, 0, 1, hb).unwrap();
        let order = std::cell::RefCell::new(Vec::new());
        let note = |s: &'static str| order.borrow_mut().push(s);
        let release = async {
            for _ in 0..50 {
                embassy_futures::yield_now().await;
            }
            note("release");
            drop(media);
        };
        let (c1, ca, c2, ()) = embassy_futures::join::join4(
            async {
                let c = ssd.wait(w1).await;
                note("write");
                c
            },
            async {
                let c = ssd.admin_wait(t).await;
                note("commit");
                c
            },
            async {
                let c = ssd.wait(r).await;
                note("read");
                c
            },
            release,
        )
        .await;
        assert_eq!((c1.status, c2.status, ca.status), (Status::Success, Status::Success, NvmeStatus::SUCCESS));
        let order = order.into_inner();
        assert_eq!(order[0], "release", "nothing completed while the write was held: {order:?}");
        let pos = |s| order.iter().position(|x| *x == s).unwrap();
        assert!(pos("write") < pos("commit"), "the activation waited for the in-flight write: {order:?}");
        assert!(pos("commit") <= pos("read"), "the read was held until the activation ended: {order:?}");
        assert_eq!(ssd.fw_slot_info().await.unwrap().active, 2, "slot 2 runs");
    });
}

#[test]
fn live_activation_notice_event() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let aer = ssd.async_event_request().unwrap();
        // not enabled: no event
        ssd.fw_download(&img("3.0.0", 0, 100)).await.unwrap();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE_ACTIVATE_NOW).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.aer_outstanding(), 1);
        // enabled (AEC bit 9): Firmware Activation Starting, log page 03h
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, AEC_FW_ACTIVATION_NOTICE).await.status.is_success());
        ssd.fw_download(&img("3.0.1", 0, 100)).await.unwrap();
        assert_eq!(ssd.fw_commit(3, CA_REPLACE_ACTIVATE_NOW).await, NvmeStatus::SUCCESS);
        let ev = ssd.admin_wait(aer).await;
        assert_eq!(ev.dw0, AET_NOTICE as u32 | (AEI_NOTICE_FW_ACTIVATION as u32) << 8 | (LID_FW_SLOT as u32) << 16);
        // masked until the slot log is read
        let aer2 = ssd.async_event_request().unwrap();
        ssd.fw_download(&img("3.0.2", 0, 100)).await.unwrap();
        assert_eq!(ssd.fw_commit(2, CA_REPLACE_ACTIVATE_NOW).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.aer_outstanding(), 1);
        ssd.get_log_page(LID_FW_SLOT, 512, false).await.unwrap(); // re-arm
        ssd.fw_download(&img("3.0.3", 0, 100)).await.unwrap();
        assert_eq!(ssd.fw_commit(3, CA_REPLACE_ACTIVATE_NOW).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.admin_wait(aer2).await.status, NvmeStatus::SUCCESS);
    });
}

#[test]
fn immediate_activation_of_an_image_that_needs_a_reset() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.fw_download(&img("4.0.0", IMG_FLAG_REQUIRES_RESET, 100)).await.unwrap();
        let s = ssd.fw_commit(2, CA_REPLACE_ACTIVATE_NOW).await;
        assert_eq!(s, NvmeStatus::FW_ACT_REQUIRES_CTRL_RESET);
        assert_eq!((s.sct, s.sc, s.dnr), (1, 0x11, false));
        // committed and pending, not running
        let l = ssd.fw_slot_info().await.unwrap();
        assert_eq!((l.active, l.next), (1, 2));
        assert_eq!(l.revs[1].as_deref(), Some("4.0.0"));
        assert_eq!(fr(&ssd).await, "0.2.0");
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(fr(&ssd).await, "4.0.0");
    });
}

#[test]
fn each_reset_kind_has_its_own_status_and_activates_at_the_next_reset() {
    for (flags, want, sc) in [
        (IMG_FLAG_REQUIRES_CONVENTIONAL_RESET, NvmeStatus::FW_ACT_REQUIRES_CONVENTIONAL_RESET, 0x0B),
        (IMG_FLAG_REQUIRES_NSSR, NvmeStatus::FW_ACT_REQUIRES_NSSR, 0x10),
        (IMG_FLAG_REQUIRES_RESET | IMG_FLAG_EXCEEDS_MTFA, NvmeStatus::FW_ACT_REQUIRES_CTRL_RESET, 0x11), // a reset need outranks the time
        (IMG_FLAG_REQUIRES_CONVENTIONAL_RESET | IMG_FLAG_REQUIRES_NSSR | IMG_FLAG_REQUIRES_RESET, NvmeStatus::FW_ACT_REQUIRES_CONVENTIONAL_RESET, 0x0B),
    ] {
        let ssd = Ssd::new();
        run(&ssd, async {
            ssd.fw_download(&img("5.0.0", flags, 100)).await.unwrap();
            let s = ssd.fw_commit(2, CA_REPLACE_ACTIVATE_NOW).await;
            assert_eq!(s, want, "flags {flags:#x}");
            assert_eq!((s.sct, s.sc, s.dnr), (1, sc, false));
            let l = ssd.fw_slot_info().await.unwrap();
            assert_eq!((l.active, l.next), (1, 2), "stored and pending");
            assert_eq!(fr(&ssd).await, "0.2.0");
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            assert_eq!(fr(&ssd).await, "5.0.0", "flags {flags:#x}");
        });
    }
}

#[test]
fn an_image_whose_activation_exceeds_mtfa_is_stored_but_not_activated() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.fw_download(&img("6.0.0", IMG_FLAG_EXCEEDS_MTFA, 100)).await.unwrap();
        let s = ssd.fw_commit(2, CA_REPLACE_ACTIVATE_NOW).await;
        assert_eq!(s, NvmeStatus::FW_ACT_MAX_TIME_VIOLATION);
        assert_eq!((s.sct, s.sc, s.dnr), (1, 0x12, false));
        // stored, not running and not pending: the host activates it with a reset (Commit Action 010b)
        let l = ssd.fw_slot_info().await.unwrap();
        assert_eq!((l.active, l.next), (1, 0));
        assert_eq!(l.revs[1].as_deref(), Some("6.0.0"));
        assert_eq!(fr(&ssd).await, "0.2.0");
        assert_eq!(ssd.fw_commit(2, CA_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        // the other actions take it as before
        ssd.fw_download(&img("6.0.1", IMG_FLAG_EXCEEDS_MTFA, 100)).await.unwrap();
        assert_eq!(ssd.fw_commit(3, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(fr(&ssd).await, "6.0.1");
    });
}

#[test]
fn activation_kinds_round_trip_through_their_nor_code() {
    for a in [Activation::Live, Activation::ControllerReset, Activation::SubsystemReset, Activation::ConventionalReset, Activation::ExceedsMtfa] {
        assert_eq!(Activation::from_code(a as u8), a);
    }
    assert_eq!(Activation::from_code(9), Activation::ConventionalReset, "an unknown code is treated as needing the strongest reset");
}

#[test]
fn no_live_activation_during_sanitize() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.fw_download(&img("5.0.0", 0, 100)).await.unwrap();
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fw_commit(2, CA_REPLACE_ACTIVATE_NOW).await, NvmeStatus::FW_ACTIVATION_PROHIBITED);
        assert_eq!(ssd.fw_slot_info().await.unwrap().active, 1);
        // the image is still there: store it, activate it at the next reset
        assert_eq!(ssd.fw_commit(2, CA_REPLACE_ACTIVATE_AT_RESET).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 2);
    });
}
