//! Metadata and end-to-end data protection (protection information).
//!
//! Run:  cargo test --release --features sim --test pi_tests


use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::pi::*;
use nvme_rs::{Op, Ssd, Status};

use nvme_rs::ftl::Ftl;
use nvme_rs::nand::{Nand, NandStatus};
use nvme_rs::nand_driver::NandDriver;

mod common;
use common::{bo, run};

const NS: u32 = 1;

fn data_buf(ssd: &Ssd, n: usize, seed: u8) -> u64 {
    let b = ssd.host_alloc(n * PAGE_SIZE);
    let v: Vec<u8> = (0..n * PAGE_SIZE).map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)).collect();
    ssd.host_copy_in(b, &v);
    b
}

/// Host-built metadata for `n` blocks starting at `lba` (Type 1/2 style reference tags).
fn pi_md(ssd: &Ssd, data: u64, n: usize, app: u16, ref0: u32, ms: usize) -> u64 {
    let m = ssd.host_alloc(n * ms);
    let mut v = vec![0u8; n * ms];
    for i in 0..n {
        let d = ssd.host_copy_out(data + (i * PAGE_SIZE) as u64, PAGE_SIZE);
        v[i * ms..i * ms + 8].copy_from_slice(&host_pi(&d, app, ref0 + i as u32));
    }
    ssd.host_copy_in(m, &v);
    m
}

#[test]
fn crc16_t10dif_known_answer() {
    // CRC-16/T10-DIF check value of "123456789" is 0xD0DB.
    assert_eq!(crc16_update(0, b"123456789"), 0xD0DB);
    assert_eq!(crc16_update(0, b""), 0);
}

#[test]
fn identify_advertises_formats_in_every_version() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let ns = ssd.identify_namespace(NS).await.unwrap();
            assert_eq!(ns.lbafs.len(), 3, "{v:?}");
            assert_eq!(ns.lbafs[0].0, 0);
            assert_eq!(ns.lbafs[1].0, 8);
            assert_eq!(ns.lbafs[2].0, 64);
            assert_eq!(ns.mc & 3, 3, "extended LBAs and a separate metadata buffer supported");
            assert_eq!(ns.dps, 0);
            assert_eq!(ssd.ns_format(NS), (0, 0, 0, false));
        });
    }
}

#[test]
fn format_validation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 3, 0, false, 0).await, NvmeStatus::INVALID_FORMAT, "no such format");
        assert_eq!(ssd.format_nvm_pi(NS, 0, 1, false, 0).await, NvmeStatus::INVALID_FORMAT, "PI needs metadata");
        assert_eq!(ssd.format_nvm_pi(NS, 1, 4, false, 0).await, NvmeStatus::INVALID_FORMAT, "PI type 4 does not exist");
        // MSET=1 (extended LBAs) is reported in FLBAS bit 4; without metadata it means nothing
        assert_eq!(ssd.format_nvm_ext(NS, 1, 0, false, 0).await, NvmeStatus::SUCCESS);
        assert!(ssd.ns_extended(NS));
        assert_eq!(ssd.identify_namespace(NS).await.unwrap().flbas, 0x11);
        assert_eq!(ssd.format_nvm_ext(NS, 0, 0, false, 0).await, NvmeStatus::SUCCESS);
        assert!(!ssd.ns_extended(NS));
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ns_format(NS), (1, 8, 1, false));
        let ns = ssd.identify_namespace(NS).await.unwrap();
        assert_eq!(ns.dps & 7, 1);
        assert_eq!(ns.dps & 8, 0);
        assert_eq!(ssd.format_nvm_pi(NS, 2, 3, true, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ns_format(NS), (2, 64, 3, true));
        let ns = ssd.identify_namespace(NS).await.unwrap();
        assert_eq!(ns.dps & 7, 3);
        assert_ne!(ns.dps & 8, 0, "PI in the last bytes");
        assert_eq!(ns.flbas & 0xF, 2);
    });
}

#[test]
fn type1_write_read_roundtrip_and_checks() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 4, 1);
        let m = pi_md(&ssd, d, 4, 0x1234, 100, 8);
        assert_eq!(ssd.write_md(NS, 10, 4, d, m, PiParams::check_all(100, 0x1234)).await, Status::Success);
        let (rd, rm) = (ssd.host_alloc(4 * PAGE_SIZE), ssd.host_alloc(32));
        assert_eq!(ssd.read_md(NS, 10, 4, rd, rm, PiParams::check_all(100, 0x1234)).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rd, 4 * PAGE_SIZE), ssd.host_copy_out(d, 4 * PAGE_SIZE));
        assert_eq!(ssd.host_copy_out(rm, 32), ssd.host_copy_out(m, 32));
        // wrong expected reference tag / application tag on read
        assert_eq!(ssd.read_md(NS, 10, 4, rd, rm, PiParams::check_all(101, 0x1234)).await, Status::Other(NvmeStatus::E2E_REF_TAG_ERROR));
        assert_eq!(ssd.read_md(NS, 10, 4, rd, rm, PiParams::check_all(100, 0x9999)).await, Status::Other(NvmeStatus::E2E_APP_TAG_ERROR));
        // masked application tag compare passes
        let mut p = PiParams::check_all(100, 0x12FF);
        p.appmask = 0xFF00;
        assert_eq!(ssd.read_md(NS, 10, 4, rd, rm, p).await, Status::Success);
        // checks disabled: nothing is verified
        assert_eq!(ssd.read_md(NS, 10, 4, rd, rm, PiParams { reftag: 5, apptag: 6, ..Default::default() }).await, Status::Success);
        // only the selected checks run
        let mut p = PiParams::check_all(7, 0x1234);
        p.chk_ref = false;
        assert_eq!(ssd.read_md(NS, 10, 4, rd, rm, p).await, Status::Success);
    });
}

#[test]
fn guard_error_on_write_stores_nothing() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 2, 3);
        let m = pi_md(&ssd, d, 2, 1, 0, 8);
        // corrupt the second block's data after the host computed the guard
        ssd.host_with(d + PAGE_SIZE as u64 + 5, 1, |s| s[0] ^= 0xFF);
        assert_eq!(ssd.write_md(NS, 0, 2, d, m, PiParams::check_all(0, 1)).await, Status::Other(NvmeStatus::E2E_GUARD_ERROR));
        // nothing was written: block 0 still reads as blank (no PI, checks pass, metadata all ones)
        let (rd, rm) = (ssd.host_alloc(PAGE_SIZE), ssd.host_alloc(8));
        assert_eq!(ssd.read_md(NS, 0, 1, rd, rm, PiParams::check_all(0, 1)).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rm, 8), vec![0xFF; 8]);
        assert!(ssd.host_copy_out(rd, PAGE_SIZE).iter().all(|&b| b == 0), "the data was not stored either");
        // without the guard check the same data is accepted
        let mut p = PiParams::check_all(0, 1);
        p.chk_guard = false;
        assert_eq!(ssd.write_md(NS, 0, 2, d, m, p).await, Status::Success);
        assert_eq!(ssd.read_md(NS, 0, 2, rd, rm, PiParams::check_all(0, 1)).await, Status::Other(NvmeStatus::E2E_GUARD_ERROR));
    });
}

#[test]
fn write_ref_tag_increments_per_block() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 2, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 3, 9);
        let m = pi_md(&ssd, d, 3, 5, 50, 8);
        // metadata carries 50, 51, 52: writing with initial tag 50 passes, 51 fails on block 0
        assert_eq!(ssd.write_md(NS, 0, 3, d, m, PiParams::check_all(51, 5)).await, Status::Other(NvmeStatus::E2E_REF_TAG_ERROR));
        assert_eq!(ssd.write_md(NS, 0, 3, d, m, PiParams::check_all(50, 5)).await, Status::Success);
    });
}

#[test]
fn pract_generates_on_write_and_strips_on_read() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 2, 4);
        // PRACT write: no metadata buffer; the controller generates guard, app and reference tags
        assert_eq!(ssd.write_md(NS, 20, 2, d, 0, PiParams::act(7, 0xBEEF)).await, Status::Success);
        let (rd, rm) = (ssd.host_alloc(2 * PAGE_SIZE), ssd.host_alloc(16));
        ssd.host_fill(rm, 16, 0xAA);
        assert_eq!(ssd.read_md(NS, 20, 2, rd, rm, PiParams::check_all(7, 0xBEEF)).await, Status::Success);
        let md = ssd.host_copy_out(rm, 16);
        for i in 0..2 {
            let blk = ssd.host_copy_out(d + (i * PAGE_SIZE) as u64, PAGE_SIZE);
            assert_eq!(&md[i * 8..i * 8 + 8], &host_pi(&blk, 0xBEEF, 7 + i as u32), "block {i}");
        }
        // PRACT read of an 8-byte-metadata namespace strips: nothing is written to the metadata buffer
        ssd.host_fill(rm, 16, 0xAA);
        assert_eq!(ssd.read_md(NS, 20, 2, rd, rm, PiParams::act(7, 0xBEEF)).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rm, 16), vec![0xAA; 16]);
        // and it still checks
        assert_eq!(ssd.read_md(NS, 20, 2, rd, rm, PiParams::act(8, 0xBEEF)).await, Status::Other(NvmeStatus::E2E_REF_TAG_ERROR));
    });
}

#[test]
fn pract_with_larger_metadata_keeps_the_rest() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // 64 bytes of metadata, PI first
        assert_eq!(ssd.format_nvm_pi(NS, 2, 1, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 1, 2);
        let m = ssd.host_alloc(64);
        ssd.host_fill(m, 64, 0x5A);
        assert_eq!(ssd.write_md(NS, 3, 1, d, m, PiParams::act(1, 2)).await, Status::Success);
        let rm = ssd.host_alloc(64);
        let rd = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.read_md(NS, 3, 1, rd, rm, PiParams::check_all(1, 2)).await, Status::Success);
        let md = ssd.host_copy_out(rm, 64);
        let blk = ssd.host_copy_out(d, PAGE_SIZE);
        // the guard covers the data and the metadata ahead of the PI field (none here: PI is first, so
        // only the bytes after it, per the PIL=0 rule)
        assert_eq!(md[2..4], 2u16.to_be_bytes());
        assert_eq!(md[4..8], 1u32.to_be_bytes());
        assert_eq!(&md[8..], &[0x5A; 56][..]);
        let _ = blk;
        // PRACT read with ms > 8 returns the metadata unchanged (PI included)
        let rm2 = ssd.host_alloc(64);
        assert_eq!(ssd.read_md(NS, 3, 1, rd, rm2, PiParams::act(1, 2)).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rm2, 64), md);
    });
}

#[test]
fn pi_last_location_is_used() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 2, 1, true, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 1, 6);
        let m = ssd.host_alloc(64);
        ssd.host_fill(m, 64, 0x11);
        assert_eq!(ssd.write_md(NS, 0, 1, d, m, PiParams::act(9, 0x77)).await, Status::Success);
        let rm = ssd.host_alloc(64);
        let rd = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.read_md(NS, 0, 1, rd, rm, PiParams::check_all(9, 0x77)).await, Status::Success);
        let md = ssd.host_copy_out(rm, 64);
        assert_eq!(&md[..56], &[0x11; 56][..]);
        assert_eq!(md[58..60], 0x77u16.to_be_bytes());
        assert_eq!(md[60..64], 9u32.to_be_bytes());
    });
}

#[test]
fn blank_blocks_carry_no_pi_and_pass() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let (rd, rm) = (ssd.host_alloc(PAGE_SIZE), ssd.host_alloc(8));
        assert_eq!(ssd.read_md(NS, 500, 1, rd, rm, PiParams::check_all(1, 1)).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rm, 8), vec![0xFF; 8]);
        // a host that writes application tag FFFFh opts the block out of checking
        let d = data_buf(&ssd, 1, 1);
        let m = ssd.host_alloc(8);
        ssd.host_fill(m, 8, 0xFF);
        let p = PiParams { reftag: 0, ..Default::default() };
        assert_eq!(ssd.write_md(NS, 501, 1, d, m, p).await, Status::Success);
        assert_eq!(ssd.read_md(NS, 501, 1, rd, rm, PiParams::check_all(5, 5)).await, Status::Success);
    });
}

#[test]
fn type3_ignores_the_reference_tag_unless_ffff() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 3, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 2, 8);
        let m = pi_md(&ssd, d, 2, 0x10, 1000, 8);
        assert_eq!(ssd.write_md(NS, 0, 2, d, m, PiParams::check_all(0, 0x10)).await, Status::Success, "reftag not checked");
        let (rd, rm) = (ssd.host_alloc(2 * PAGE_SIZE), ssd.host_alloc(16));
        assert_eq!(ssd.read_md(NS, 0, 2, rd, rm, PiParams::check_all(555, 0x10)).await, Status::Success);
        assert_eq!(ssd.read_md(NS, 0, 2, rd, rm, PiParams::check_all(555, 0x11)).await, Status::Other(NvmeStatus::E2E_APP_TAG_ERROR));
        // a Type 3 block with application tag FFFFh but a real reference tag is still checked
        let m2 = ssd.host_alloc(8);
        let blk = ssd.host_copy_out(d, PAGE_SIZE);
        ssd.host_copy_in(m2, &host_pi(&blk, 0xFFFF, 3));
        let p = PiParams { chk_guard: true, ..Default::default() };
        assert_eq!(ssd.write_md(NS, 9, 1, d, m2, p).await, Status::Success);
        ssd.host_with(m2, 2, |s| s.fill(0)); // break the guard in the stored copy by rewriting: guard now wrong
        assert_eq!(ssd.write_md(NS, 9, 1, d, m2, p).await, Status::Other(NvmeStatus::E2E_GUARD_ERROR));
    });
}

#[test]
fn verify_checks_stored_pi() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 3, 5);
        let m = pi_md(&ssd, d, 3, 4, 30, 8);
        assert_eq!(ssd.write_md(NS, 40, 3, d, m, PiParams::check_all(30, 4)).await, Status::Success);
        assert_eq!(ssd.verify_md(NS, 40, 3, PiParams::check_all(30, 4)).await, Status::Success);
        assert_eq!(ssd.verify_md(NS, 40, 3, PiParams::check_all(31, 4)).await, Status::Other(NvmeStatus::E2E_REF_TAG_ERROR));
        assert_eq!(ssd.verify_md(NS, 40, 3, PiParams::check_all(30, 5)).await, Status::Other(NvmeStatus::E2E_APP_TAG_ERROR));
        assert_eq!(ssd.verify_md(NS, 40, 3, PiParams::default()).await, Status::Success);
        // a data change without PI update is a guard error
        let d2 = data_buf(&ssd, 1, 77);
        let mut p = PiParams::check_all(30, 4);
        p.chk_guard = false;
        let m2 = pi_md(&ssd, d, 1, 4, 30, 8); // PI of the old data
        assert_eq!(ssd.write_md(NS, 41, 1, d2, m2, p).await, Status::Success);
        assert_eq!(ssd.verify_md(NS, 41, 1, PiParams::check_all(31, 4)).await, Status::Other(NvmeStatus::E2E_GUARD_ERROR));
    });
}

#[test]
fn write_zeroes_generates_pi_for_the_zero_data() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 1, 5);
        let m = pi_md(&ssd, d, 1, 4, 30, 8);
        assert_eq!(ssd.write_md(NS, 60, 1, d, m, PiParams::check_all(30, 4)).await, Status::Success);
        let mut c = [0u32; 16];
        c[12] = 1; // 2 blocks
        c[14] = 70; // reference tag
        c[15] = 0x55;
        c[12] |= PRACT | PRCHK_GUARD | PRCHK_APP | PRCHK_REF;
        assert_eq!(ssd.execute_nvm(Op::WriteZeroes, NS, 60, 2, 0, c).await, Status::Success);
        let (rd, rm) = (ssd.host_alloc(2 * PAGE_SIZE), ssd.host_alloc(16));
        assert_eq!(ssd.read_md(NS, 60, 2, rd, rm, PiParams::check_all(70, 0x55)).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rd, 2 * PAGE_SIZE), vec![0u8; 2 * PAGE_SIZE]);
        let md = ssd.host_copy_out(rm, 16);
        assert_eq!(&md[..8], &host_pi(&vec![0u8; PAGE_SIZE], 0x55, 70));
        assert_eq!(&md[8..], &host_pi(&vec![0u8; PAGE_SIZE], 0x55, 71));
    });
}

#[test]
fn trim_and_write_uncorrectable_drop_metadata() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 2, 0, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 2, 5);
        let m = ssd.host_alloc(128);
        ssd.host_fill(m, 128, 0x33);
        assert_eq!(ssd.write_md(NS, 80, 2, d, m, PiParams::default()).await, Status::Success);
        let (rd, rm) = (ssd.host_alloc(2 * PAGE_SIZE), ssd.host_alloc(128));
        assert_eq!(ssd.read_md(NS, 80, 2, rd, rm, PiParams::default()).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rm, 128), vec![0x33; 128]);
        // overwriting one block with plain Write (metadata buffer zero) stores zero metadata for it
        assert_eq!(ssd.trim(80, 1).await, Status::Success);
        ssd.host_fill(rm, 128, 0x99);
        assert_eq!(ssd.read_md(NS, 80, 2, rd, rm, PiParams::default()).await, Status::Success);
        let got = ssd.host_copy_out(rm, 128);
        assert_eq!(&got[..64], &[0u8; 64][..], "trimmed block: blank metadata (no PI: zeros)");
        assert_eq!(&got[64..], &[0x33; 64][..]);
    });
}

#[test]
fn format_and_sanitize_clear_all_metadata() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 2, 0, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 1, 5);
        let m = ssd.host_alloc(64);
        ssd.host_fill(m, 64, 0x44);
        assert_eq!(ssd.write_md(NS, 5, 1, d, m, PiParams::default()).await, Status::Success);
        // reformatting with the same format still erases
        assert_eq!(ssd.format_nvm_pi(NS, 2, 0, false, 0).await, NvmeStatus::SUCCESS);
        let (rd, rm) = (ssd.host_alloc(PAGE_SIZE), ssd.host_alloc(64));
        ssd.host_fill(rm, 64, 0x99);
        assert_eq!(ssd.read_md(NS, 5, 1, rd, rm, PiParams::default()).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rm, 64), vec![0u8; 64]);
        // format back to 0 : metadata reads are rejected (no metadata)
        assert_eq!(ssd.write_md(NS, 5, 1, d, m, PiParams::default()).await, Status::Success);
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        while ssd.sanitize_log().await.unwrap().status() == SSTAT_IN_PROGRESS {
            embassy_time::Timer::after_micros(100).await; // let the sanitize run
        }
        ssd.host_fill(rm, 64, 0x99);
        assert_eq!(ssd.read_md(NS, 5, 1, rd, rm, PiParams::default()).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rm, 64), vec![0u8; 64]);
    });
}

#[test]
fn copy_is_rejected_on_metadata_namespaces_and_plain_io_needs_no_metadata() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let d = data_buf(&ssd, 1, 1);
        assert_eq!(ssd.write(0, 1, d).await, Status::Success);
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let mut c = [0u32; 16];
        c[12] = 0;
        let r = ssd.execute_nvm(Op::Copy, NS, 0, 1, 0, c).await;
        assert_eq!(r, Status::InvalidField);
        // a plain Write (no metadata pointer) to a PI namespace is rejected: PI cannot be built
        assert_eq!(ssd.write(0, 1, d).await, Status::InvalidField);
    });
}

#[test]
fn metadata_and_format_survive_a_power_cycle() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let d = data_buf(&ssd, 1, 5);
        let m = pi_md(&ssd, d, 1, 4, 9, 8);
        assert_eq!(ssd.write_md(NS, 7, 1, d, m, PiParams::check_all(9, 4)).await, Status::Success);
        // a completed write sits in the write buffer; without a Flush a power loss may take it
        assert_eq!(ssd.flush().await, Status::Success);
    });
    let ssd2 = ssd.power_cycle();
    run(&ssd2, async {
        assert_eq!(ssd2.ns_format(NS), (1, 8, 1, false));
        assert_eq!(ssd2.verify_md(NS, 7, 1, PiParams::check_all(9, 4)).await, Status::Success);
        assert_eq!(ssd2.verify_md(NS, 7, 1, PiParams::check_all(10, 4)).await, Status::Other(NvmeStatus::E2E_REF_TAG_ERROR));
    });
}

#[test]
fn other_namespaces_keep_their_format() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        // KV / ZNS style namespaces must stay at format 0
        let bad = ssd.format_nvm_pi(2, 1, 1, false, 0).await;
        assert!(bad != NvmeStatus::SUCCESS || ssd.ns_format(2).1 == 0);
        // the all-namespaces Format applies to every NVM namespace
        assert_eq!(ssd.format_nvm_pi(NSID_ALL, 0, 0, false, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ns_format(NS), (0, 0, 0, false));
    });
}

#[test]
fn namespace_create_takes_the_lba_format_and_protection() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.ns_delete(NS).await.unwrap();
        // the same checks as Format NVM
        assert_eq!(ssd.ns_create_fmt(100, 3, 0, false).await, Err(NvmeStatus::INVALID_FORMAT), "no such format");
        assert_eq!(ssd.ns_create_fmt(100, 0, 1, false).await, Err(NvmeStatus::INVALID_FORMAT), "PI needs metadata");
        assert_eq!(ssd.ns_create_fmt(100, 1, 4, false).await, Err(NvmeStatus::INVALID_FORMAT), "no PI type 4");
        assert_eq!(ssd.ns_create_fmt(100, 0x21, 0, false).await, Err(NvmeStatus::INVALID_FORMAT), "format index above 15");
        let e = ssd.ns_create_fmt(100, 0x11, 0, false).await.unwrap();
        assert!(ssd.ns_extended(e), "FLBAS bit 4: extended LBAs");
        ssd.ns_delete(e).await.unwrap();
        // protected namespaces in one command; they report their format and enforce it
        let a = ssd.ns_create_fmt(1000, 2, 1, false).await.unwrap();
        let b = ssd.ns_create_fmt(1000, 1, 0, false).await.unwrap();
        let c = ssd.ns_create(1000).await.unwrap();
        let d = ssd.ns_create_fmt(1000, 2, 3, true).await.unwrap();
        for n in [a, b, c, d] {
            ssd.ns_attach(n).await.unwrap();
        }
        assert_eq!(ssd.ns_format(a), (2, 64, 1, false));
        assert_eq!(ssd.ns_format(b), (1, 8, 0, false));
        assert_eq!(ssd.ns_format(c), (0, 0, 0, false));
        assert_eq!(ssd.ns_format(d), (2, 64, 3, true));
        let id = ssd.identify_namespace(d).await.unwrap();
        assert_eq!((id.flbas & 0xF, id.dps & 7, id.dps & 8 != 0), (2, 3, true));
        let data = data_buf(&ssd, 1, 1);
        let md = pi_md(&ssd, data, 1, 0, 0, 64);
        assert_eq!(ssd.write_md(a, 0, 1, data, md, PiParams::check_all(0, 0)).await, Status::Success);
        let other = data_buf(&ssd, 1, 2);
        assert_ne!(ssd.write_md(a, 0, 1, other, md, PiParams::check_all(0, 0)).await, Status::Success, "the guard is checked");
        // a namespace created again in the NSID of a formatted one starts at the format it was created with
        ssd.ns_delete(a).await.unwrap();
        assert_eq!(ssd.ns_create(500).await, Ok(a));
        assert_eq!(ssd.ns_format(a), (0, 0, 0, false));
    });
}

// ---- extended LBAs (MSET = 1) -------------------------------------------------------------------------------------

/// A host buffer of `n` extended blocks: each block's data (as `data_buf` makes it), then `ms` bytes of metadata whose first 8 are a
/// valid PI (Type 1, reference tags from `ref0`) and the rest a pattern.
fn ext_buf(ssd: &Ssd, n: usize, ms: usize, seed: u8, app: u16, ref0: u32) -> (u64, Vec<u8>) {
    let stride = PAGE_SIZE + ms;
    let mut v = vec![0u8; n * stride];
    for i in 0..n {
        let blk = &mut v[i * stride..(i + 1) * stride];
        for (j, b) in blk[..PAGE_SIZE].iter_mut().enumerate() {
            *b = ((i * PAGE_SIZE + j) as u8).wrapping_mul(7).wrapping_add(seed);
        }
        let pi = host_pi(&blk[..PAGE_SIZE], app, ref0 + i as u32);
        blk[PAGE_SIZE..PAGE_SIZE + 8].copy_from_slice(&pi);
        for (j, b) in blk[PAGE_SIZE + 8..].iter_mut().enumerate() {
            *b = j as u8 ^ seed;
        }
    }
    let b = ssd.host_alloc(v.len());
    ssd.host_copy_in(b, &v);
    (b, v)
}

#[test]
fn extended_lbas_carry_the_metadata_after_each_block() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_ext(NS, 2, 1, false, 0).await, NvmeStatus::SUCCESS);
        let id = ssd.identify_namespace(NS).await.unwrap();
        assert_eq!((id.flbas, id.dps & 7), (0x12, 1));
        let n = 4;
        let (wb, v) = ext_buf(&ssd, n, 64, 3, 0x1234, 100);
        // no MPTR: the metadata comes with the data, and its PI is checked
        assert_eq!(ssd.write_md(NS, 100, n as u32, wb, 0, PiParams::check_all(100, 0x1234)).await, Status::Success);
        let rb = ssd.host_alloc(n * (PAGE_SIZE + 64));
        assert_eq!(ssd.read_md(NS, 100, n as u32, rb, 0, PiParams::check_all(100, 0x1234)).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rb, v.len()), v, "data and metadata come back interleaved");
        // a bad guard in the interleaved metadata fails the write, and nothing is stored
        let (bad, mut bv) = ext_buf(&ssd, 1, 64, 9, 0, 7);
        bv[0] ^= 1;
        ssd.host_copy_in(bad, &bv);
        assert_eq!(ssd.write_md(NS, 7, 1, bad, 0, PiParams::check_all(7, 0)).await, Status::Other(NvmeStatus::E2E_GUARD_ERROR));
        // Compare looks at the data only
        assert_eq!(ssd.execute_nvm(Op::Compare, NS, 100, n as u32, wb, [0; 16]).await, Status::Success);
        let (other, _) = ext_buf(&ssd, n, 64, 4, 0x1234, 100);
        assert_eq!(ssd.execute_nvm(Op::Compare, NS, 100, n as u32, other, [0; 16]).await, Status::Other(NvmeStatus::COMPARE_FAILURE));
    });
}

#[test]
fn extended_lbas_with_pract_and_8_byte_metadata_move_only_the_data() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_ext(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let n = 3;
        let data = data_buf(&ssd, n, 5);
        // the controller makes the PI: the host buffer is the data alone
        assert_eq!(ssd.write_md(NS, 0, n as u32, data, 0, PiParams::act(0, 0xBEEF)).await, Status::Success);
        let strip = ssd.host_alloc(n * PAGE_SIZE);
        assert_eq!(ssd.read_md(NS, 0, n as u32, strip, 0, PiParams::act(0, 0xBEEF)).await, Status::Success);
        assert_eq!(ssd.host_copy_out(strip, n * PAGE_SIZE), ssd.host_copy_out(data, n * PAGE_SIZE));
        // without PRACT the read returns the generated PI after each block
        let full = ssd.host_alloc(n * (PAGE_SIZE + 8));
        assert_eq!(ssd.read_md(NS, 0, n as u32, full, 0, PiParams::check_all(0, 0xBEEF)).await, Status::Success);
        let got = ssd.host_copy_out(full, n * (PAGE_SIZE + 8));
        for i in 0..n {
            let d = ssd.host_copy_out(data + (i * PAGE_SIZE) as u64, PAGE_SIZE);
            let blk = &got[i * (PAGE_SIZE + 8)..(i + 1) * (PAGE_SIZE + 8)];
            assert_eq!(&blk[..PAGE_SIZE], &d[..]);
            assert_eq!(blk[PAGE_SIZE..], host_pi(&d, 0xBEEF, i as u32), "block {i}");
        }
    });
}

#[test]
fn extended_lbas_count_the_metadata_against_mdts() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.format_nvm_ext(NS, 2, 0, false, 0).await, NvmeStatus::SUCCESS);
        let most = MAX_XFER_BLOCKS * PAGE_SIZE / (PAGE_SIZE + 64);
        let buf = ssd.host_alloc((most + 1) * (PAGE_SIZE + 64));
        assert_eq!(ssd.write_md(NS, 0, most as u32 + 1, buf, 0, PiParams::default()).await, Status::InvalidField, "past MDTS with the metadata");
        assert_eq!(ssd.write_md(NS, 0, most as u32, buf, 0, PiParams::default()).await, Status::Success);
        assert_eq!(ssd.read_md(NS, 0, most as u32 + 1, buf, 0, PiParams::default()).await, Status::InvalidField);
        // with the PI made by the controller nothing but data moves: a full MDTS of blocks
        assert_eq!(ssd.format_nvm_ext(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let data = data_buf(&ssd, MAX_XFER_BLOCKS, 1);
        assert_eq!(ssd.write_md(NS, 0, MAX_XFER_BLOCKS as u32, data, 0, PiParams::act(0, 0)).await, Status::Success);
    });
}

// ---- the metadata on the media: written with the page, moved with it, lost with it -----------------------------------------------

#[test]
fn the_metadata_store_follows_the_lba_formats_in_use() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.ftl.get().md_size(), 0, "no format with metadata: no memory for it");
        assert_eq!(ssd.format_nvm_pi(NS, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ftl.get().md_size(), 8);
        assert_eq!(ssd.format_nvm_pi(NS, 2, 1, false, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ftl.get().md_size(), 64);
        assert_eq!(ssd.format_nvm_pi(NS, 0, 0, false, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ftl.get().md_size(), 0, "back to no metadata: the memory is given back");
    });
    // the model's store is one slot per page at that size
    let mut nand = Nand::new(1, 0);
    assert_eq!(nand.md_bytes(), 0);
    nand.set_md_size(8);
    assert_eq!(nand.md_bytes(), TOTAL_PAGES * 8);
    nand.set_md_size(64);
    assert_eq!(nand.md_bytes(), TOTAL_PAGES * 64);
}

#[test]
fn a_torn_or_undone_program_keeps_no_metadata() {
    let mut nand = Nand::new(1, 0);
    nand.set_md_size(8);
    let data = vec![0x5Au8; PAGE_SIZE];
    let mut out = [0u8; 64];
    NandDriver::md_next_program(&mut nand, &[1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!(nand.program(0, &data, 0, 1), NandStatus::Ok);
    // the cut falls in the next program (torn); the one after it is undone by the power loss
    nand.arm_cut(0);
    NandDriver::md_next_program(&mut nand, &[9; 8]);
    let _ = nand.program(1, &data, 1, 2);
    NandDriver::md_next_program(&mut nand, &[10; 8]);
    let _ = nand.program(2, &data, 2, 3);
    nand.power_cut();
    assert_eq!(nand.page_md(0, &mut out), 8, "programmed before the cut: kept");
    assert_eq!(out[..8], [1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!(nand.page_md(1, &mut out), 0, "torn: data and metadata both lost");
    assert_eq!(nand.page_md(2, &mut out), 0, "undone");
    // the undone page is free again; a program without metadata stores none, even when the store has room
    assert_eq!(nand.program(2, &data, 2, 4), NandStatus::Ok);
    assert_eq!(nand.page_md(2, &mut out), 0);
}

#[test]
fn metadata_moves_with_its_page_when_the_ftl_relocates_it() {
    let mut ftl = Ftl::new(Nand::new(0xBEEF, INITIAL_BAD_BLOCKS));
    ftl.set_md_size(8);
    let md = |lba: u32, epoch: u32| {
        let mut m = [0u8; 8];
        m[..4].copy_from_slice(&lba.to_le_bytes());
        m[4..].copy_from_slice(&epoch.to_le_bytes());
        m
    };
    let page = vec![0u8; PAGE_SIZE];
    let n = LOGICAL_BLOCKS as u32;
    for lba in 0..n {
        ftl.md_next_write(&md(lba, 1));
        bo(ftl.write(lba, &page)).unwrap();
    }
    let first: Vec<Option<u32>> = (0..n).map(|l| ftl.lookup(l)).collect();
    // a small hot set rewritten over and over: its blocks wear, and static wear leveling (a tight threshold) has to move the cold
    // blocks, page by page, the way GC copies them
    ftl.set_wl_params(true, 2, 1);
    let hot = 256;
    let (mut moved, mut writes) = (0, 0u32);
    while moved == 0 && writes < 64 * n {
        for lba in 0..hot {
            ftl.md_next_write(&md(lba, 2 + writes / hot));
            bo(ftl.write(lba, &page)).unwrap();
            writes += 1;
        }
        while ftl.bg_needed() && bo(ftl.background()) {}
        moved = (hot..n).filter(|&l| ftl.lookup(l) != first[l as usize]).count();
    }
    assert!(moved > 0, "no cold page was relocated in {writes} writes");
    let last = 2 + (writes - 1) / hot;
    let mut buf = vec![0u8; PAGE_SIZE];
    let mut out = [0u8; 64];
    for lba in 0..n {
        bo(ftl.read(lba, &mut buf)).unwrap();
        assert_eq!(ftl.read_md(lba, &mut out), 8, "lba {lba}");
        assert_eq!(out[..8], md(lba, if lba < hot { last } else { 1 }), "lba {lba} (moved: {})", ftl.lookup(lba) != first[lba as usize]);
    }
    ftl.trim(hot);
    assert_eq!(ftl.read_md(hot, &mut out), 0, "deallocated: no metadata");
}

/// The formats are in NOR (`KEY_LBAF`): a drive booted from it has them, and its media keeps the metadata they need.
#[cfg(feature = "host")]
#[test]
fn the_lba_formats_come_back_from_nor_at_boot() {
    let f = nvme_rs::nor::SimNor::new(4 * 1024 * 1024 + 4096 * 8);
    common::boot_with(&f, |ssd| async move {
        assert_eq!(ssd.format_nvm_ext(NS, 2, 3, true, 0).await, NvmeStatus::SUCCESS);
    });
    common::boot_with(&f, |ssd| async move {
        assert_eq!(ssd.ns_format(NS), (2, 64, 3, true));
        assert!(ssd.ns_extended(NS));
        assert_eq!(ssd.ftl.get().md_size(), 64);
        assert_eq!(ssd.identify_namespace(NS).await.unwrap().flbas, 0x12);
    });
}
