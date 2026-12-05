//! A drive on files (`src/hw/file_drive.rs`): the block namespace and the zoned namespace come back from `flash.img`, the key-value store from `kv/`,
//! the fuses from `otp.bin`.  Written and run on a PC only.
//!
//! Run:  cargo test --release --features sim,file-media,otp --test file_drive_tests

use std::path::PathBuf;

use nvme_rs::config::*;
use nvme_rs::file_drive::*;
use nvme_rs::file_otp::OtpFile;
use nvme_rs::otp::{BackingError, Lifecycle, OtpBacking, OtpStats, OTP_WORDS};
use nvme_rs::zns::ZoneState;
use nvme_rs::{sim, NvmeVersion, Ssd, Status};

mod common;

struct Dir(PathBuf);

impl Dir {
    fn new(name: &str) -> Dir {
        let p = std::env::temp_dir().join(format!("ssddrive_{}_{}", name, std::process::id()));
        let _ = std::fs::remove_dir_all(&p);
        Dir(p)
    }
    fn files(&self) -> DriveFiles {
        DriveFiles::in_dir(&self.0)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn open(d: &Dir) -> Ssd {
    sim::run(open_drive(&d.files(), NvmeVersion::default())).expect("open the drive")
}

/// Run the firmware on `ssd` as a drive on files does: with `nor.img` mounted.  With feature `encryption` this is where the media keys
/// are kept; without it, a reopened drive would make new ones and read its old data as noise.
fn on_files<R>(ssd: &Ssd, d: &Dir, body: impl std::future::Future<Output = R>) -> R {
    sim::run(drive_files(ssd, &d.files(), body)).expect("the NOR file")
}

fn val(seed: u8, n: usize) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed)).collect()
}

#[test]
fn block_kv_and_zones_come_back_when_the_drive_is_reopened() {
    let d = Dir::new("all");
    {
        let ssd = open(&d);
        assert!(d.files().flash.exists() && d.files().otp.exists());
        on_files(&ssd, &d, async {
            common::kv_zns(&ssd).await;
            let hb = ssd.host_alloc(2 * PAGE_SIZE);
            ssd.host_fill(hb, 2 * PAGE_SIZE, 0x5A);
            assert_eq!(ssd.write(10, 2, hb).await, Status::Success);
            ssd.kv_store(b"persist", &val(1, 9000)).await.unwrap();
            ssd.kv_store(b"other", b"small").await.unwrap();
            ssd.kv_set_ednek(true).await.unwrap();
            // zone 0: three blocks written; zone 1: finished early; zone 2: filled
            ssd.zns_write(0, &val(2, 3 * PAGE_SIZE)).await.unwrap();
            ssd.zns_write(ZNS_ZONE_SIZE, &val(3, PAGE_SIZE)).await.unwrap();
            ssd.zns_finish(ZNS_ZONE_SIZE).await.unwrap();
            ssd.zns_write(2 * ZNS_ZONE_SIZE, &val(4, ZNS_ZONE_CAP as usize * PAGE_SIZE / 8 * 8)).await.ok();
            ssd.zns_inject_read_only(5).await;
            ssd.zns_inject_offline(6).await;
            ssd.flush().await;
            ssd.quiesce().await;
        });
    } // the drive is closed without any shutdown: only the files remain
    let ssd = open(&d);
    on_files(&ssd, &d, async {
        let hb = ssd.host_alloc(2 * PAGE_SIZE);
        assert_eq!(ssd.read(10, 2, hb).await, Status::Success);
        assert_eq!(ssd.host_copy_out(hb, 2 * PAGE_SIZE), vec![0x5A; 2 * PAGE_SIZE]);
        assert_eq!(ssd.kv_retrieve(b"persist").await.unwrap(), val(1, 9000));
        assert_eq!(ssd.kv_retrieve(b"other").await.unwrap(), b"small");
        assert!(ssd.kv_get_ednek().await.unwrap());
        let z0 = ssd.zns_zone(0).await.unwrap();
        assert_eq!((z0.state, z0.wp), (ZoneState::Closed, 3), "an open zone comes back Closed");
        assert_eq!(ssd.zns_read(0, 3).await.unwrap(), val(2, 3 * PAGE_SIZE));
        let z1 = ssd.zns_zone(ZNS_ZONE_SIZE).await.unwrap();
        assert_eq!(z1.state, ZoneState::Full, "a finished zone stays finished");
        assert_eq!(ssd.zns_read(ZNS_ZONE_SIZE, 1).await.unwrap(), val(3, PAGE_SIZE));
        assert_eq!(ssd.zns_zone(5 * ZNS_ZONE_SIZE).await.unwrap().state, ZoneState::ReadOnly);
        assert_eq!(ssd.zns_zone(6 * ZNS_ZONE_SIZE).await.unwrap().state, ZoneState::Offline);
        // and the reopened drive carries on
        ssd.zns_write(3, &val(5, PAGE_SIZE)).await.unwrap();
        ssd.kv_store(b"more", b"x").await.unwrap();
    });
    drop(ssd);
    let ssd = open(&d);
    on_files(&ssd, &d, async {
        assert_eq!(ssd.zns_zone(0).await.unwrap().wp, 4);
        assert_eq!(ssd.kv_list(b"").await.unwrap().len(), 3);
    });
}

#[test]
fn the_kv_store_lives_in_kv_and_the_zones_in_the_flash_image() {
    let d = Dir::new("img");
    let before;
    {
        let ssd = open(&d);
        before = std::fs::read(&d.files().flash).unwrap();
        on_files(&ssd, &d, async {
            common::kv_zns(&ssd).await;
            ssd.kv_store(b"key", &[0xC3u8; 4000]).await.unwrap();
            ssd.zns_write(0, &vec![0xD4u8; PAGE_SIZE]).await.unwrap();
        });
    }
    let after = std::fs::read(&d.files().flash).unwrap();
    assert_eq!(before.len(), after.len());
    // the zone's data is in the image: as written, or (encryption) only as ciphertext, never in the clear
    let plain = after.windows(512).any(|w| w.iter().all(|&b| b == 0xD4));
    assert_eq!(plain, !cfg!(feature = "encryption") || cfg!(feature = "cipher-null"), "the zone's data in the image, in the clear: {plain}");
    let db = std::fs::read(d.files().kv.join("ns4.g1.redb")).expect("the KV namespace's database is in kv/");
    assert!(db.windows(512).any(|w| w.iter().all(|&b| b == 0xC3)), "the key's value is in its database");
    assert!(!after.windows(512).any(|w| w.iter().all(|&b| b == 0xC3)), "and not in the image");
}

#[test]
fn the_fuses_are_in_their_own_file_and_come_back() {
    let d = Dir::new("otp");
    {
        let ssd = open(&d);
        common::run(&ssd, async {
            assert_eq!(ssd.otp_lifecycle(), Lifecycle::Blank);
            ssd.otp_advance_lifecycle(Lifecycle::Manufacturing).await.unwrap();
            ssd.otp_program(34, 0xA5A5_0000).await.unwrap(); // OEM data
            ssd.otp_program(20, 0x1111_2222).await.unwrap(); // UID
        });
    }
    let ssd = open(&d);
    common::run(&ssd, async {
        assert_eq!(ssd.otp_lifecycle(), Lifecycle::Manufacturing);
        assert_eq!(ssd.otp_read(34).unwrap(), 0xA5A5_0000);
        assert_eq!(ssd.otp_read(20).unwrap(), 0x1111_2222);
        assert_eq!(ssd.otp_stats().programs, 3);
        // blowing more bits adds to what is there; nothing can clear one
        ssd.otp_program(34, 0x0000_00FF).await.unwrap();
        assert_eq!(ssd.otp_read(34).unwrap(), 0xA5A5_00FF);
    });
    // a power cycle reads the file again
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.otp_read(34).unwrap(), 0xA5A5_00FF);
}

#[test]
fn a_damaged_or_foreign_fuse_file_is_not_taken_for_a_blank_chip() {
    let d = Dir::new("badotp");
    drop(open(&d));
    let mut b = std::fs::read(&d.files().otp).unwrap();
    assert_eq!(b.len(), 300);
    b[40] ^= 0x01; // one fuse flipped behind the CRC's back
    std::fs::write(&d.files().otp, &b).unwrap();
    let r = sim::run(open_drive(&d.files(), NvmeVersion::default()));
    assert!(r.is_err(), "the drive refuses to start on a damaged OTP file");
    std::fs::write(&d.files().otp, b"not a fuse file").unwrap();
    assert!(sim::run(open_drive(&d.files(), NvmeVersion::default())).is_err());
}

#[test]
fn the_file_refuses_to_clear_a_blown_fuse() {
    let d = Dir::new("clear");
    std::fs::create_dir_all(&d.0).unwrap();
    let mut f = OtpFile::new(d.0.join("otp.bin"));
    assert_eq!(f.load().unwrap(), None);
    let mut w = [0u32; OTP_WORDS];
    w[34] = 0xF0;
    f.store(&w, &OtpStats::default()).unwrap();
    w[34] = 0x0F; // would clear bits 4..8
    assert_eq!(f.store(&w, &OtpStats::default()), Err(BackingError::WouldClear));
    w[34] = 0xFF;
    f.store(&w, &OtpStats { programs: 2, bits_blown: 8, rejected: 0 }).unwrap();
    let (r, s) = f.load().unwrap().unwrap();
    assert_eq!((r[34], s.programs), (0xFF, 2));
}

#[cfg(feature = "nor-media")]
#[test]
fn smart_and_saved_features_come_back_from_the_nor_file() {
    use nvme_rs::file_nor::FileNor;
    let d = Dir::new("nor");
    {
        let ssd = open(&d);
        sim::run(drive_files(&ssd, &d.files(), async {
            // a saved feature (Set Features with the Save bit) is in the NOR file when the command completes
            let c = ssd.admin(nvme_rs::AdminCmd::set_features(nvme_rs::nvme::FID_ASYNC_EVENT_CFG, 0x3, true)).await;
            assert!(c.status.is_success(), "{:?}", c.status);
            let hb = ssd.host_alloc(PAGE_SIZE);
            ssd.host_fill(hb, PAGE_SIZE, 1);
            assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
            ssd.nor_clean_shutdown().await.unwrap();
        }))
        .unwrap()
    }
    let len = std::fs::metadata(&d.files().nor).unwrap().len() as usize;
    assert_eq!(len, nvme_rs::file_nor::FILE_NOR_SIZE);
    let ssd = open(&d);
    sim::run(drive_files(&ssd, &d.files(), async {
        let log = ssd.smart_log(false).await.unwrap();
        assert!(log.host_write_cmds >= 1, "SMART counters were restored: {log:?}");
        assert_eq!(log.unsafe_shutdowns, 0, "the shutdown was clean");
        let c = ssd.admin(nvme_rs::AdminCmd::get_features(nvme_rs::nvme::FID_ASYNC_EVENT_CFG, 0)).await;
        assert_eq!(c.dw0 & 0xFF, 0x3, "the saved feature is back after a restart");
    }))
    .unwrap();
    // a file of the wrong size is refused
    std::fs::write(&d.files().nor, b"short").unwrap();
    assert!(FileNor::open(&d.files().nor).is_err());
}

/// A signed update committed to the drive is still trusted after the drive is closed and opened again: the NOR file keeps the image with its signature
/// trailer, and the root of trust is rebuilt from it.  (Before, a restart left the root of trust with no copy: secure boot fell back to the factory image.)
#[cfg(feature = "nor-media")]
#[test]
fn a_signed_update_survives_a_restart_of_a_secure_drive() {
    use nvme_rs::fwupdate::*;
    use nvme_rs::otp::*;
    use nvme_rs::rot::lms::LmsKey;
    use nvme_rs::rot::*;
    let d = Dir::new("signed");
    let mut k = LmsKey::new([77; 32], [0x5A ^ 77; 16]);
    let img = build_fw_image("4.0.0", 0, &(0..900).map(|i| (i as u8).wrapping_mul(3)).collect::<Vec<u8>>());
    let signed = k.sign_image(&img, 2).unwrap();
    {
        let ssd = open(&d);
        sim::run(drive_files(&ssd, &d.files(), async {
            ssd.otp_advance_lifecycle(Lifecycle::Manufacturing).await.unwrap();
            for i in 0..4 {
                ssd.otp_program(W_UID + i, 0xD0 + i as u32).await.unwrap();
            }
            for i in 0..8 {
                ssd.otp_program(W_UDS + i, 0xA1 + i as u32).await.unwrap();
            }
            ssd.otp_advance_lifecycle(Lifecycle::Provisioned).await.unwrap();
            for (i, c) in sha256(&k.public_key()).chunks(4).enumerate() {
                ssd.otp_program(W_ROTPK0 + i, u32::from_le_bytes(c.try_into().unwrap())).await.unwrap();
            }
            ssd.otp_program(W_CONFIG, CFG_SECURE_BOOT).await.unwrap();
            ssd.otp_advance_lifecycle(Lifecycle::Secured).await.unwrap();
            ssd.fw_download(&signed).await.unwrap();
            assert!(ssd.fw_commit(2, CA_REPLACE_ACTIVATE_NOW).await.is_success());
            ssd.nor_clean_shutdown().await.unwrap();
        }))
        .unwrap()
    }
    let ssd = open(&d);
    sim::run(drive_files(&ssd, &d.files(), async {
        assert_eq!(ssd.identify_controller().await.unwrap().fr, "4.0.0", "the update is the running firmware");
        ssd.rot_boot(); // the boot ROM runs again on what the NOR file holds
        let b = ssd.rot_boot_record();
        assert_eq!((b.status, b.slot, b.svn, b.golden), (BootStatus::Verified, 2, 2, false), "{b:?}");
        assert_eq!(b.fw_hash, sha256(&img));
    }))
    .unwrap();
}

#[cfg(feature = "pmr")]
#[test]
fn the_persistent_memory_region_is_kept_in_pmr_img() {
    let d = Dir::new("pmr");
    {
        let ssd = open(&d);
        assert!(d.files().pmr.exists());
        ssd.pmr_write(10, b"survives the process");
    }
    let ssd = open(&d);
    assert_eq!(ssd.pmr_read(10, 20).unwrap(), b"survives the process");
}
