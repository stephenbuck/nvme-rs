//! Persistent Memory Region (feature `pmr`): registers, BAR4, readiness, persistence across resets and power cycles, the write barrier and what a
//! power loss takes back, the file backing.  Layouts are the crate's reading of the specification, from memory (unverified).
//!
//! Run:  cargo test --release --features sim,pmr --test pmr_tests

use embassy_time::Timer;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::pcie::{CMD_BME, CMD_MSE};
use ssd_dma_fw_embassy::pmr::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

const CBA: u64 = BAR4_DEFAULT;

/// Enable memory space and the region, and wait for it to be ready.
async fn up(ssd: &Ssd) {
    ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
    assert!(ssd.pmr_enable(CBA));
    Timer::after_micros(PMR_READY_NS / 1000 + 10).await;
}

#[test]
fn registers_describe_the_region() {
    let ssd = Ssd::new();
    assert_ne!(ssd.reg_read64(REG_CAP) >> 56 & 1, 0, "CAP.PMRS");
    let cap = ssd.reg_read32(REG_PMRCAP);
    assert_eq!(cap >> 3 & 3, 3, "RDS and WDS");
    assert_eq!(cap >> 5 & 7, 4, "BIR: BAR4");
    assert_eq!(cap >> 10 & 0xF, PMRWBM_READ);
    assert_eq!(ssd.reg_read32(REG_PMREBS) & 0xF, 1, "KiB units");
    let swtp = ssd.reg_read32(REG_PMRSWTP);
    assert_eq!((swtp & 0xF, swtp >> 8), (2, PMR_MBPS));
    assert_ne!(ssd.reg_read32(REG_PMRSTS) & PMRSTS_NRDY, 0, "not ready before it is enabled");
    for r in [REG_PMRCAP, REG_PMRSTS, REG_PMREBS, REG_PMRSWTP] {
        let before = ssd.reg_read32(r);
        ssd.reg_write32(r, 0xFFFF_FFFF);
        assert_eq!(ssd.reg_read32(r), before, "register {r:#x} is read only");
    }
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn enabling_takes_time_and_a_usable_base_address() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
        assert!(ssd.pmr_enable(CBA));
        assert_ne!(ssd.reg_read32(REG_PMRSTS) & PMRSTS_NRDY, 0, "not ready at once");
        assert_eq!(ssd.pcie_mem_read(CBA, 4), None, "a read before ready is an unsupported request");
        Timer::after_micros(PMR_READY_NS / 1000 + 10).await;
        assert_eq!(ssd.reg_read32(REG_PMRSTS) & PMRSTS_NRDY, 0);
        assert!(ssd.pcie_mem_write(CBA, 4, 0xDEAD_BEEF));
        // disabling is immediate
        ssd.reg_write32(REG_PMRCTL, 0);
        assert_ne!(ssd.reg_read32(REG_PMRSTS) & PMRSTS_NRDY, 0);
        assert!(!ssd.pcie_mem_write(CBA, 4, 1));
        // unusable base addresses
        assert!(!ssd.pmr_enable(0), "zero");
        assert_ne!(ssd.reg_read32(REG_PMRSTS) & PMRSTS_CBAI, 0);
        assert!(!ssd.pmr_enable(HOST_MEM_BASE), "inside host memory");
        assert!(ssd.pmr_enable(CBA), "a good one clears CBAI");
        assert_eq!(ssd.reg_read32(REG_PMRSTS) & PMRSTS_CBAI, 0);
    });
}

#[test]
fn bar4_sizes_maps_and_moves_data() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.pcie_cfg_read(0x20) & 0xF, 0xC, "64-bit, prefetchable");
        ssd.pcie_cfg_write(0x20, 0xFFFF_FFFF);
        ssd.pcie_cfg_write(0x24, 0xFFFF_FFFF);
        let (lo, hi) = (ssd.pcie_cfg_read(0x20), ssd.pcie_cfg_read(0x24));
        assert_eq!(!(((hi as u64) << 32) | (lo & !0xF) as u64) + 1, PMR_SIZE as u64, "the size the host finds");
        ssd.pcie_cfg_write(0x20, CBA as u32);
        ssd.pcie_cfg_write(0x24, (CBA >> 32) as u32);
        assert_eq!(ssd.pcie_bar4(), CBA);
        up(&ssd).await;
        assert!(ssd.pcie_mem_write(CBA + 0x100, 8, 0x1122_3344_5566_7788));
        assert_eq!(ssd.pcie_mem_read(CBA + 0x100, 8), Some(0x1122_3344_5566_7788));
        assert_eq!(ssd.pcie_mem_read(CBA + 0x102, 2), Some(0x5566));
        assert_eq!(ssd.pmr_read(0x100, 8).unwrap(), 0x1122_3344_5566_7788u64.to_le_bytes());
        // the last bytes, and past the end
        assert!(ssd.pcie_mem_write(CBA + PMR_SIZE as u64 - 4, 4, 0xAABB_CCDD));
        assert!(!ssd.pcie_mem_write(CBA + PMR_SIZE as u64 - 2, 4, 0), "crosses the end");
        assert!(!ssd.pcie_mem_write(CBA, 3, 0), "no 3 byte accesses");
        assert!(!ssd.pmr_write(PMR_SIZE - 1, &[1, 2]));
        assert_eq!(ssd.pmr_read(PMR_SIZE, 1), None);
        // memory space off: unsupported
        ssd.pcie_cfg_write(0x04, CMD_BME as u32);
        assert!(!ssd.pcie_mem_write(CBA, 4, 1));
    });
}

#[test]
fn contents_survive_a_controller_reset_and_a_power_cycle() {
    let ssd = Ssd::new();
    run(&ssd, async {
        up(&ssd).await;
        assert!(ssd.pmr_write(64, b"persistent bytes"));
        // a controller reset: the registers go back to disabled, the contents stay
        ssd.reg_write32(REG_CC, 0);
        Timer::after_millis(5).await;
        assert_eq!(ssd.reg_read32(REG_PMRCTL), 0);
        assert_eq!(ssd.reg_read32(REG_PMRMSCL), 0);
        assert_eq!(ssd.pmr_read(64, 16).unwrap(), b"persistent bytes");
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.pmr_read(64, 16).unwrap(), b"persistent bytes", "and a power cycle");
    assert_eq!(ssd.reg_read32(REG_PMRCTL), 0, "the registers did not");
    assert_ne!(ssd.reg_read32(REG_PMRSTS) & PMRSTS_NRDY, 0);
}

#[test]
fn a_power_cut_loses_only_what_was_not_made_persistent() {
    let ssd = Ssd::new();
    ssd.pmr_set_lossy(true);
    run(&ssd, async {
        up(&ssd).await;
        assert!(ssd.pmr_write(0, &[1; 8]));
        assert_eq!(ssd.pmr_unflushed(), 1);
        // a read of the region is the barrier
        assert_eq!(ssd.pcie_mem_read(CBA, 8), Some(0x0101_0101_0101_0101));
        assert_eq!(ssd.pmr_unflushed(), 0);
        assert!(ssd.pcie_mem_write(CBA + 8, 8, 0x2222_2222_2222_2222)); // not persistent
        assert!(ssd.pmr_write(16, &[3; 8]));
        ssd.pmr_flush(); // this and the one before are
        assert!(ssd.pmr_write(24, &[4; 8])); // not persistent
        assert!(ssd.pmr_write(0, &[9; 4])); // overwrites persistent bytes, not persistent itself
        assert_eq!(ssd.pmr_read(0, 4).unwrap(), [9; 4]);
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.pmr_read(0, 8).unwrap(), [1; 8], "the overwrite was rolled back");
    assert_eq!(ssd.pmr_read(8, 8).unwrap(), 0x2222_2222_2222_2222u64.to_le_bytes(), "flushed");
    assert_eq!(ssd.pmr_read(16, 8).unwrap(), [3; 8]);
    assert_eq!(ssd.pmr_read(24, 8).unwrap(), [0; 8], "never persistent: gone");
    let s = ssd.pmr_stats();
    assert_eq!((s.lost_writes, s.lost_bytes), (2, 12));
    assert_eq!(s.flushes, 2);
}

#[test]
fn without_the_lossy_option_every_write_is_durable() {
    let ssd = Ssd::new();
    assert!(ssd.pmr_write(0, &[7; 4]));
    assert_eq!(ssd.pmr_unflushed(), 0);
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.pmr_read(0, 4).unwrap(), [7; 4]);
    assert_eq!(ssd.pmr_stats().lost_writes, 0);
}

#[test]
fn the_undo_log_overflows_into_durable_data() {
    let ssd = Ssd::new();
    ssd.pmr_set_lossy(true);
    for i in 0..UNDO_MAX + 10 {
        assert!(ssd.pmr_write(i * 8, &[(i % 250 + 1) as u8; 8]));
    }
    assert_eq!(ssd.pmr_unflushed(), UNDO_MAX);
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.pmr_read(0, 8).unwrap(), [1; 8], "the oldest writes became durable");
    assert_eq!(ssd.pmr_read(9 * 8, 8).unwrap(), [10; 8]);
    assert_eq!(ssd.pmr_read(10 * 8, 8).unwrap(), [0; 8], "the rest was lost");
    // turning the option off makes what is pending durable
    let ssd = {
        ssd.pmr_set_lossy(true);
        ssd.pmr_write(4000, &[5; 4]);
        ssd.pmr_set_lossy(false);
        ssd.power_cycle()
    };
    assert_eq!(ssd.pmr_read(4000, 4).unwrap(), [5; 4]);
}

#[test]
fn an_abrupt_subsystem_reset_is_a_power_loss_for_the_region() {
    let ssd = Ssd::new();
    ssd.pmr_set_lossy(true);
    run(&ssd, async {
        assert!(ssd.pmr_write(0, &[6; 8]));
        assert_eq!(ssd.ctrl_subsystem_reset().await, Ok(()));
        assert_eq!(ssd.pmr_read(0, 8).unwrap(), [0; 8]);
        assert_eq!(ssd.pmr_stats().lost_writes, 1);
    });
}

#[cfg(feature = "shell")]
#[test]
fn the_shell_shows_and_controls_the_region() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let o = ssd.shell_exec("pmr").await.to_string();
        assert!(o.contains("disabled") && o.contains("not ready"), "{o}");
        up(&ssd).await;
        let o = ssd.shell_exec("pmr").await.to_string();
        assert!(o.contains("enabled") && o.contains("ready") && !o.contains("not ready"), "{o}");
        assert!(ssd.shell_exec("pmr lossy on").await.to_string().contains("loses the rest"));
        ssd.pmr_write(0, &[1]);
        assert!(ssd.shell_exec("pmr").await.to_string().contains("not yet persistent: 1"));
        assert!(ssd.shell_exec("pmr flush").await.to_string().contains("flushed"));
        assert!(ssd.shell_exec("pmr").await.to_string().contains("not yet persistent: 0"));
        assert!(ssd.shell_exec("pmr bogus").await.to_string().contains("usage"));
    });
}

#[cfg(feature = "file-media")]
mod file {
    use super::*;
    use ssd_dma_fw_embassy::file_pmr::PmrFile;

    fn path(name: &str) -> std::path::PathBuf {
        let p = std::env::temp_dir().join(format!("pmr_{}_{}.img", name, std::process::id()));
        let _ = std::fs::remove_file(&p);
        p
    }

    #[test]
    fn the_file_keeps_what_is_persistent() {
        let p = path("keep");
        {
            let ssd = Ssd::new();
            ssd.pmr_attach_backing(Box::new(PmrFile::new(&p))).unwrap();
            assert_eq!(std::fs::metadata(&p).unwrap().len(), PMR_SIZE as u64);
            ssd.pmr_write(100, b"on disk");
            ssd.pmr_set_lossy(true);
            ssd.pmr_write(200, b"only in memory");
            ssd.pmr_write(100, b"XX"); // an unflushed overwrite
        }
        // a new process: the file has the persistent bytes only
        let ssd = Ssd::new();
        ssd.pmr_attach_backing(Box::new(PmrFile::new(&p))).unwrap();
        assert_eq!(ssd.pmr_read(100, 7).unwrap(), b"on disk");
        assert_eq!(ssd.pmr_read(200, 14).unwrap(), [0; 14]);
        // a flush writes through
        ssd.pmr_set_lossy(true);
        ssd.pmr_write(300, b"flushed");
        ssd.pmr_flush();
        let raw = std::fs::read(&p).unwrap();
        assert_eq!(&raw[300..307], b"flushed");
        // the backing follows the region through a power cycle
        let ssd = ssd.power_cycle();
        ssd.pmr_write(400, b"after");
        assert_eq!(&std::fs::read(&p).unwrap()[400..405], [0; 5], "still lossy: not persistent yet");
        ssd.pmr_flush();
        assert_eq!(&std::fs::read(&p).unwrap()[400..405], b"after");
        let _ = std::fs::remove_file(&p);
    }

    #[test]
    fn an_image_of_another_size_is_refused() {
        let p = path("size");
        std::fs::write(&p, [1u8; 100]).unwrap();
        let ssd = Ssd::new();
        assert!(ssd.pmr_attach_backing(Box::new(PmrFile::new(&p))).is_err());
        let _ = std::fs::remove_file(&p);
    }
}

/// `ssd-dump pmr` knows the image size by its own constant (the binary does not link the library): they must agree.
#[test]
fn ssd_dump_uses_the_same_region_size() {
    assert_eq!(ssd_dma_fw_embassy::pmr::PMR_SIZE, 128 * 1024);
    let src = include_str!("../src/bin/ssd_dump.rs");
    assert!(src.contains("const PMR_BYTES: usize = 128 * 1024;"));
}
