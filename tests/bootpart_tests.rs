//! NVMe Boot Partitions (feature `bootpart`): registers read with the controller disabled, Firmware Commit actions 6 / 7, log page 15h.
//! The register layout is from memory of the specification and is checked here only against this crate's own reading of it.
//!
//! Run:  cargo test --release --features sim,bootpart --test bootpart_tests

use embassy_time::Timer;
use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::{AdminCmd, NvmeVersion, Ssd};

mod common;
use common::run;

const BPINFO: u32 = 0x40;
const BPRSEL: u32 = 0x44;
const BPMBL: u32 = 0x48;
const PART: usize = 128 * 1024;

fn pat(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(13).wrapping_add(seed)).collect()
}

fn brs(ssd: &Ssd) -> u32 {
    (ssd.reg_read32(BPINFO) >> 24) & 3
}

fn sel(units: u32, off_units: u32, id: u32) -> u32 {
    units | off_units << 10 | id << 31
}

/// A 4 KiB aligned host buffer of `len` bytes.
fn buf(ssd: &Ssd, len: usize) -> u64 {
    (ssd.host_alloc(len + 4096) + 4095) & !4095
}

async fn wait_done(ssd: &Ssd) -> u32 {
    for _ in 0..1000 {
        let b = brs(ssd);
        if b != 1 {
            return b;
        }
        Timer::after_micros(20).await;
    }
    panic!("read never finished");
}

async fn read_bp(ssd: &Ssd, id: u32, off_units: u32, units: u32) -> (u32, Vec<u8>) {
    let b = buf(ssd, units as usize * 4096);
    ssd.host_fill(b, units as usize * 4096, 0xEE);
    ssd.reg_write64(BPMBL, b);
    ssd.reg_write32(BPRSEL, sel(units, off_units, id));
    let st = wait_done(ssd).await;
    (st, ssd.host_copy_out(b, units as usize * 4096))
}

/// Set Features 85h (Boot Partition Write Protection Config): BP0WPS, BP1WPS.
async fn set_wp(ssd: &Ssd, bp0: u32, bp1: u32) -> NvmeStatus {
    ssd.admin(AdminCmd::set_features(0x85, bp0 | bp1 << 3, false)).await.status
}

async fn get_wp(ssd: &Ssd) -> u32 {
    ssd.admin(AdminCmd::get_features(0x85, 0)).await.dw0
}

async fn write_bp(ssd: &Ssd, id: u32, img: &[u8]) {
    assert_eq!(set_wp(ssd, 1, 1).await, NvmeStatus::SUCCESS); // Write Unlocked
    ssd.fw_download(img).await.unwrap();
    assert_eq!(ssd.fw_commit_raw(6 << 3 | id << 31).await, NvmeStatus::SUCCESS);
}

#[test]
fn capability_and_defaults() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        assert_ne!(ssd.reg_read64(0) & (1 << 45), 0, "CAP.BPS");
        let i = ssd.reg_read32(BPINFO);
        assert_eq!((i & 0x7FFF, (i >> 24) & 3, i >> 31), (1, 0, 0), "BPSZ 1 x 128 KiB, no read, BP0 active");
        let l = ssd.get_log_page(0x15, 32, true).await.unwrap();
        assert_eq!((l[0], u32::from_le_bytes(l[4..8].try_into().unwrap())), (0x15, i));
    });
}

#[test]
fn write_then_read_with_the_controller_disabled() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        let a = pat(10_000, 1);
        let b = pat(PART, 2);
        write_bp(&ssd, 0, &a).await;
        write_bp(&ssd, 1, &b).await;
        ssd.hold_in_reset(); // CC.EN = 0: no queues, the registers still work
        assert_eq!(ssd.reg_read32(0x14) & 1, 0);
        let (st, d) = read_bp(&ssd, 0, 0, 2).await;
        assert_eq!((st, &d[..]), (2, &a[..8192]));
        // the area after the image is zero
        let (_, d) = read_bp(&ssd, 0, 2, 2).await;
        assert_eq!(&d[..10_000 - 2 * 4096], &a[2 * 4096..]);
        assert!(d[10_000 - 2 * 4096..].iter().all(|&x| x == 0));
        let (_, d) = read_bp(&ssd, 0, 3, 1).await;
        assert!(d.iter().all(|&x| x == 0), "past the image");
        // partition 1, an offset read of the last 8 KiB
        let (st, d) = read_bp(&ssd, 1, 30, 2).await;
        assert_eq!((st, &d[..]), (2, &b[PART - 8192..]));
    });
}

#[test]
fn a_read_completes_and_is_counted() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        write_bp(&ssd, 0, &pat(4096, 3)).await;
        let b = buf(&ssd, 4096);
        ssd.reg_write64(BPMBL, b);
        let s = sel(1, 0, 0);
        ssd.reg_write32(BPRSEL, s);
        assert_eq!(wait_done(&ssd).await, 2);
        assert_eq!(ssd.reg_read32(BPRSEL) & 0x3FF, s & 0x3FF);
        assert_eq!(ssd.host_copy_out(b, 4096), pat(4096, 3));
        assert_eq!(ssd.bp_state().counters().1, 1);
    });
}

#[test]
fn bad_requests_set_the_error_status_and_a_retry_works() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        write_bp(&ssd, 0, &pat(4096, 4)).await;
        let b = buf(&ssd, 4096);
        // no buffer
        ssd.reg_write32(BPRSEL, sel(1, 0, 0));
        assert_eq!(brs(&ssd), 3, "BPMBL not set");
        ssd.reg_write64(BPMBL, b);
        for s in [sel(0, 0, 0), sel(2, 31, 0), sel(33, 0, 0)] {
            ssd.reg_write32(BPRSEL, s);
            assert_eq!(brs(&ssd), 3, "select {s:#x}");
        }
        ssd.reg_write64(BPMBL, 0x1000); // outside the host memory window
        ssd.reg_write32(BPRSEL, sel(1, 0, 0));
        assert_eq!(brs(&ssd), 3);
        ssd.reg_write64(BPMBL, b);
        ssd.reg_write32(BPRSEL, sel(1, 0, 0));
        assert_eq!(wait_done(&ssd).await, 2);
        // BPMBL ignores its low 12 bits
        ssd.reg_write64(BPMBL, b + 0x123);
        assert_eq!(ssd.reg_read32(BPMBL), b as u32);
    });
}

#[test]
fn commit_actions_and_their_errors() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        assert_eq!(set_wp(&ssd, 1, 1).await, NvmeStatus::SUCCESS);
        // nothing downloaded
        assert_eq!(ssd.fw_commit_raw(6 << 3).await, NvmeStatus::FW_INVALID_IMAGE);
        // activate an empty partition
        assert_eq!(ssd.fw_commit_raw(7 << 3 | 1 << 31).await, NvmeStatus::FW_INVALID_IMAGE);
        // slot field must be 0, reserved bits must be 0; the download is kept after a rejected command
        ssd.fw_download(&pat(4096, 5)).await.unwrap();
        assert_eq!(ssd.fw_commit_raw(6 << 3 | 1).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.fw_commit_raw(6 << 3 | 1 << 8).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.fw_commit_raw(6 << 3).await, NvmeStatus::SUCCESS);
        // a hole (4 KiB at offset 8 KiB only) is not an image, and the host has to start over
        ssd.fw_download_chunk(8192, &pat(4096, 6)).await.unwrap();
        assert_eq!(ssd.fw_commit_raw(6 << 3 | 1 << 31).await, NvmeStatus::FW_INVALID_IMAGE);
        // too large for a partition
        ssd.fw_download(&pat(PART + 4096, 7)).await.unwrap();
        assert_eq!(ssd.fw_commit_raw(6 << 3).await, NvmeStatus::FW_INVALID_IMAGE);
        // switch the active partition
        write_bp(&ssd, 1, &pat(8192, 8)).await;
        assert_eq!(ssd.fw_commit_raw(7 << 3 | 1 << 31).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.reg_read32(BPINFO) >> 31, 1);
        let l = ssd.get_log_page(0x15, 32, true).await.unwrap();
        assert_eq!(u32::from_le_bytes(l[4..8].try_into().unwrap()) >> 31, 1);
        assert_eq!(ssd.fw_commit_raw(7 << 3).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.reg_read32(BPINFO) >> 31, 0);
        // the controller firmware slots are untouched
        assert_eq!(ssd.identify_controller().await.unwrap().fr, "0.2.0");
    });
}

#[test]
fn controller_reset_clears_the_read_status_but_not_the_images() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        write_bp(&ssd, 1, &pat(4096, 9)).await;
        assert_eq!(ssd.fw_commit_raw(7 << 3 | 1 << 31).await, NvmeStatus::SUCCESS);
        let (st, _) = read_bp(&ssd, 1, 0, 1).await;
        assert_eq!(st, 2);
        ssd.hold_in_reset();
        assert_eq!(brs(&ssd), 0);
        assert_eq!(ssd.reg_read32(BPMBL), 0);
        assert_eq!(ssd.reg_read32(BPINFO) >> 31, 1, "the active partition survives");
        let (st, d) = read_bp(&ssd, 1, 0, 1).await;
        assert_eq!((st, &d[..]), (2, &pat(4096, 9)[..]));
    });
}

#[test]
fn block_size_constants() {
    assert_eq!(PAGE_SIZE, 4096);
    assert_eq!(nvme_rs::bootpart::BP_BYTES, PART);
}

/// Boot Partition write protection (Base 2.3 section 8.1.3.3.1, Feature 85h): locked at power-up, unlocked by Set Features,
/// Write Locked Until Power Cycle cannot be changed; a controller reset keeps the states, a power cycle locks both again.
#[test]
fn write_protection_states() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        assert_eq!(ssd.identify_csi(1, 0, 0).await.unwrap()[102], 0b101, "BPCAP: SFBPWPS, no RPMB protection");
        assert_eq!(get_wp(&ssd).await, 2 | 2 << 3, "both Write Locked");
        // locked: the commit fails and the download is kept
        ssd.fw_download(&pat(4096, 1)).await.unwrap();
        assert_eq!(ssd.fw_commit_raw(6 << 3).await, NvmeStatus::BP_WRITE_PROHIBITED);
        assert_eq!(set_wp(&ssd, 1, 0).await, NvmeStatus::SUCCESS); // BP1 unchanged
        assert_eq!(get_wp(&ssd).await, 1 | 2 << 3);
        assert_eq!(ssd.fw_commit_raw(6 << 3).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.bp_state().image(0), pat(4096, 1));
        // RPMB (4), reserved (5..7), saving: refused, nothing changes
        for v in [4, 5, 7] {
            assert_eq!(set_wp(&ssd, 2, v).await, NvmeStatus::INVALID_FIELD);
        }
        assert_eq!(ssd.admin(AdminCmd::set_features(0x85, 2, true)).await.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        assert_eq!(get_wp(&ssd).await, 1 | 2 << 3);
        // locked until power cycle: no change allowed, the same value is not a change
        assert_eq!(set_wp(&ssd, 3, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(set_wp(&ssd, 1, 0).await, NvmeStatus::FEATURE_NOT_CHANGEABLE);
        assert_eq!(set_wp(&ssd, 3, 1).await, NvmeStatus::SUCCESS);
        assert_eq!(get_wp(&ssd).await, 3 | 1 << 3);
        // a controller reset keeps them
        ssd.ctrl_disable().await.unwrap();
        let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(get_wp(&ssd).await, 3 | 1 << 3);
        // default and capabilities
        assert_eq!(ssd.admin(AdminCmd::get_features(0x85, 1)).await.dw0, 2 | 2 << 3);
        assert_eq!(ssd.admin(AdminCmd::get_features(0x85, 3)).await.dw0, 0b100);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(get_wp(&ssd).await, 2 | 2 << 3, "a power cycle locks both");
    });
}
