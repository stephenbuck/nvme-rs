//! NVMe Boot Partitions (feature `bootpart`): registers read with the controller disabled, Firmware Commit actions 6 / 7, log page 15h.
//! The register layout is from memory of the specification and is checked here only against this crate's own reading of it.
//!
//! Run:  cargo test --release --features sim,bootpart --test bootpart_tests

use embassy_time::Timer;
use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::{NvmeVersion, Ssd};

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

async fn write_bp(ssd: &Ssd, id: u32, img: &[u8]) {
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
#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
fn read_takes_time_and_a_second_select_is_ignored() {
    let ssd = Ssd::with_version(NvmeVersion::V2_4);
    run(&ssd, async {
        write_bp(&ssd, 0, &pat(4096, 3)).await;
        let b = buf(&ssd, 4096);
        ssd.reg_write64(BPMBL, b);
        let s = sel(1, 0, 0);
        ssd.reg_write32(BPRSEL, s);
        assert_eq!(brs(&ssd), 1, "in progress right after the write");
        ssd.reg_write32(BPRSEL, sel(8, 0, 1)); // ignored
        assert_eq!(ssd.reg_read32(BPRSEL), s);
        assert_eq!(wait_done(&ssd).await, 2);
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
