//! `FileNand`: the drive's flash in an ordinary file (`src/hw/file_nand.rs`).  Written and run on a PC only.
//!
//! Run:  cargo test --release --features sim,file-media --test file_media_tests

use std::path::PathBuf;

use nvme_rs::config::*;
use nvme_rs::file_nand::*;
use nvme_rs::ftl::Ftl;
use nvme_rs::nand::NandStatus;
use nvme_rs::nand_async::{AsyncNandDriver, Cached};
use nvme_rs::{NvmeVersion, Ssd, Status};

mod common;
use common::bo;

struct Tmp(PathBuf);

impl Tmp {
    fn new(name: &str) -> Tmp {
        let p = std::env::temp_dir().join(format!("ssdfnand_{}_{}.img", name, std::process::id()));
        let _ = std::fs::remove_file(&p);
        Tmp(p)
    }
}

impl Drop for Tmp {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

fn page(tag: u32) -> Vec<u8> {
    (0..PAGE_SIZE).map(|i| (i as u32).wrapping_mul(31).wrapping_add(tag * 7) as u8).collect()
}

fn oob(lba: u32, seq: u64) -> nvme_rs::nand::Oob {
    nvme_rs::nand::Oob { lba, seq, programmed: true, ..Default::default() }
}

#[test]
fn a_new_image_is_erased_and_reopens() {
    let t = Tmp::new("new");
    assert!(matches!(FileNand::open(&t.0), Err(FileNandError::Missing)));
    {
        let mut f = FileNand::create(&t.0).unwrap();
        let mut b = vec![0u8; PAGE_SIZE];
        let r = bo(f.read(5, &mut b));
        assert_eq!(r.status, NandStatus::Ok);
        assert!(b.iter().all(|&x| x == 0xFF));
        assert!(bo(f.read_oob(5)).is_none());
    }
    FileNand::open(&t.0).unwrap();
    FileNand::open_or_create(&t.0).unwrap();
}

#[test]
fn a_page_programmed_stays_in_the_file_across_a_reopen() {
    let t = Tmp::new("prog");
    {
        let mut f = FileNand::create(&t.0).unwrap();
        assert_eq!(bo(f.program(10, &page(1), oob(77, 5))), NandStatus::Ok);
        f.sync().unwrap();
    }
    let mut f = FileNand::open(&t.0).unwrap();
    let mut b = vec![0u8; PAGE_SIZE];
    assert_eq!(bo(f.read(10, &mut b)).status, NandStatus::Ok);
    assert_eq!(b, page(1));
    let o = bo(f.read_oob(10)).unwrap();
    assert_eq!((o.lba, o.seq, o.torn), (77, 5, false));
}

#[test]
fn erase_clears_the_block_counts_the_cycle_and_the_count_persists() {
    let t = Tmp::new("erase");
    {
        let mut f = FileNand::create(&t.0).unwrap();
        bo(f.program(PAGES_PER_BLOCK as u32, &page(2), oob(1, 1)));
        assert_eq!(bo(f.erase(1)), NandStatus::Ok);
        assert_eq!(bo(f.erase(1)), NandStatus::Ok);
        assert!(bo(f.read_oob(PAGES_PER_BLOCK as u32)).is_none());
    }
    let mut f = FileNand::open(&t.0).unwrap();
    assert_eq!(bo(f.block_state(1)), (false, 2));
    assert_eq!(bo(f.block_state(0)), (false, 0));
}

#[test]
fn a_block_over_its_endurance_goes_bad_and_stays_bad() {
    let t = Tmp::new("worn");
    {
        let mut f = FileNand::create(&t.0).unwrap();
        f.set_endurance(2);
        assert_eq!(bo(f.erase(3)), NandStatus::Ok);
        assert_eq!(bo(f.erase(3)), NandStatus::Ok);
        assert_eq!(bo(f.erase(3)), NandStatus::EraseFail);
        assert_eq!(bo(f.erase(3)), NandStatus::BadBlock);
    }
    let mut f = FileNand::open(&t.0).unwrap();
    assert!(bo(f.block_state(3)).0);
}

#[test]
fn a_damaged_page_is_torn_not_garbage() {
    let t = Tmp::new("torn");
    let mut f = FileNand::create(&t.0).unwrap();
    bo(f.program(20, &page(3), oob(5, 9)));
    bo(f.program(21, &page(4), oob(6, 10)));
    // a program cut short: the front of the slot written, the record not
    f.poke(FileNand::slot_offset(21) + 100, &[0xAB; 16]).unwrap();
    // and a page whose record was lost entirely
    let mut b = vec![0u8; PAGE_SIZE];
    assert_eq!(bo(f.read(20, &mut b)).status, NandStatus::Ok);
    let r = bo(f.read(21, &mut b));
    assert_eq!(r.status, NandStatus::Uncorrectable);
    assert!(b.iter().all(|&x| x == 0));
    let o = bo(f.read_oob(21)).unwrap();
    assert!(o.torn && o.programmed);
    assert_eq!(f.stats.torn_pages_seen, 1);
}

#[test]
fn a_foreign_file_or_another_geometry_is_refused() {
    let t = Tmp::new("fmt");
    std::fs::write(&t.0, vec![0x55u8; 8192]).unwrap();
    assert!(matches!(FileNand::open(&t.0), Err(FileNandError::Format(m)) if m.contains("magic")));
    {
        FileNand::create(&t.0).unwrap();
    }
    // change the page size in the header and fix the CRC the way a tool for another geometry would
    let mut h = std::fs::read(&t.0).unwrap();
    h[12..16].copy_from_slice(&8192u32.to_le_bytes());
    let c = nvme_rs::util::crc::crc32_parts(&[&h[..28]]);
    h[28..32].copy_from_slice(&c.to_le_bytes());
    std::fs::write(&t.0, &h).unwrap();
    match FileNand::open(&t.0) {
        Err(FileNandError::Format(m)) => assert!(m.contains("geometry") && m.contains("8192"), "{m}"),
        other => panic!("{:?}", other.map(|_| ())),
    }
    // a damaged header
    let mut h2 = h.clone();
    h2[20] ^= 1;
    std::fs::write(&t.0, &h2).unwrap();
    assert!(matches!(FileNand::open(&t.0), Err(FileNandError::Format(m)) if m.contains("CRC")));
}

#[test]
fn an_ftl_on_the_file_finds_its_data_after_the_file_is_closed_and_opened_again() {
    let t = Tmp::new("ftl");
    let n = 700usize;
    let mut want = vec![0u8; n];
    bo(async {
        let nand = Cached::attach(FileNand::create(&t.0).unwrap()).await;
        let mut ftl = Ftl::new(nand);
        let mut x = 5u64;
        for i in 0..3500u32 {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let lba = (x % n as u64) as u32;
            let v = (i % 250) as u8 + 1;
            ftl.write(lba, &vec![v; PAGE_SIZE]).await.unwrap();
            want[lba as usize] = v;
            if i % 30 == 29 {
                while ftl.bg_needed() && ftl.background().await {}
            }
        }
        ftl.flush_meta().await.unwrap();
        let mut f = ftl.into_nand().into_driver();
        f.sync().unwrap();
        drop(f);
        // the process "restarts": open the image again and mount
        let nand2 = Cached::attach(FileNand::open(&t.0).unwrap()).await;
        let mut f2 = Ftl::new(nand2);
        f2.mount().await;
        let mut b = vec![0u8; PAGE_SIZE];
        for l in 0..n as u32 {
            f2.peek(l, &mut b).await;
            if want[l as usize] != 0 {
                assert_eq!(b[0], want[l as usize], "lba {l}");
                assert_eq!(b[PAGE_SIZE - 1], want[l as usize]);
            }
        }
    });
}

#[test]
fn a_page_torn_in_the_file_is_skipped_at_mount() {
    let t = Tmp::new("tornmount");
    bo(async {
        let nand = Cached::attach(FileNand::create(&t.0).unwrap()).await;
        let mut ftl = Ftl::new(nand);
        for lba in 0..50u32 {
            ftl.write(lba, &vec![lba as u8 + 1; PAGE_SIZE]).await.unwrap();
        }
        let victim = ftl.lookup(49).unwrap();
        let mut f = ftl.into_nand().into_driver();
        f.poke(FileNand::slot_offset(victim) + 10, &[0xEE; 8]).unwrap(); // the last page was cut short
        drop(f);
        let nand2 = Cached::attach(FileNand::open(&t.0).unwrap()).await;
        let mut f2 = Ftl::new(nand2);
        let st = f2.mount().await;
        assert!(st.torn_pages >= 1, "{st:?}");
        let mut b = vec![0u8; PAGE_SIZE];
        for lba in 0..49u32 {
            f2.peek(lba, &mut b).await;
            assert_eq!(b[0], lba as u8 + 1, "lba {lba}");
        }
        assert!(f2.lookup(49).is_none(), "the torn page is not mapped");
    });
}

#[test]
fn the_whole_firmware_runs_on_a_file_and_survives_a_power_cycle() {
    let t = Tmp::new("ssd");
    let nand = bo(Cached::attach(FileNand::create(&t.0).unwrap()));
    let mut ssd = Ssd::with_media(Ftl::new(nand), NvmeVersion::default());
    common::run(&ssd, async {
        let hb = ssd.host_alloc(8 * PAGE_SIZE);
        for round in 0..20u8 {
            ssd.host_fill(hb, 8 * PAGE_SIZE, 0x20 + round);
            assert_eq!(ssd.write((round as u64 % 4) * 8, 8, hb).await, Status::Success);
        }
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
    });
    ssd = ssd.power_cycle();
    common::run(&ssd, async {
        let hb = ssd.host_alloc(8 * PAGE_SIZE);
        for k in 0..4u64 {
            ssd.host_fill(hb, 8 * PAGE_SIZE, 0);
            assert_eq!(ssd.read(k * 8, 8, hb).await, Status::Success);
            let last_round = 16 + k as u8; // the last round that wrote region k
            assert!(ssd.host_copy_out(hb, 8 * PAGE_SIZE).iter().all(|&b| b == 0x20 + last_round), "region {k}");
        }
    });
}

#[test]
fn the_metadata_is_in_the_page_slot_and_covered_by_its_check() {
    let t = Tmp::new("md");
    let md: Vec<u8> = (1..=8).collect();
    {
        let mut f = FileNand::create(&t.0).unwrap();
        assert_eq!(f.md_capacity(), nvme_rs::nand::PAGE_MD_MAX);
        f.set_md_size(8);
        f.md_next_program(&md);
        assert_eq!(bo(f.program(10, &page(1), oob(77, 5))), NandStatus::Ok);
        assert_eq!(bo(f.program(11, &page(2), oob(78, 6))), NandStatus::Ok); // no metadata given: none stored
        f.sync().unwrap();
    }
    let mut f = FileNand::open(&t.0).unwrap();
    f.set_md_size(8);
    let mut b = vec![0u8; PAGE_SIZE];
    let mut out = [0u8; 64];
    assert_eq!(bo(f.read(10, &mut b)).status, NandStatus::Ok);
    assert_eq!(f.page_md(10, &mut out), 8, "after a reopen");
    assert_eq!(out[..8], md[..]);
    assert_eq!(f.page_md(11, &mut out), 0, "valid only for the page just read");
    assert_eq!(bo(f.read(11, &mut b)).status, NandStatus::Ok);
    assert_eq!(f.page_md(11, &mut out), 0, "programmed without metadata");
    // the record's check covers the metadata: a damaged metadata byte makes the page torn, like damaged data
    f.poke(FileNand::slot_offset(10) + PAGE_SIZE as u64 + 32 + 3, &[0xEE]).unwrap();
    assert_eq!(bo(f.read(10, &mut b)).status, NandStatus::Uncorrectable);
    assert_eq!(f.page_md(10, &mut out), 0);
}

#[test]
fn protection_information_on_a_file_drive_survives_a_power_cycle() {
    use nvme_rs::nvme::{NvmeStatus, NSID};
    use nvme_rs::pi::{host_pi, PiParams};
    let t = Tmp::new("pi");
    let nand = bo(Cached::attach(FileNand::create(&t.0).unwrap()));
    let mut ssd = Ssd::with_media(Ftl::new(nand), NvmeVersion::default());
    let mut mv = vec![0u8; 32];
    for i in 0..4 {
        mv[i * 8..i * 8 + 8].copy_from_slice(&host_pi(&page(i as u32), 0x4321, 50 + i as u32));
    }
    common::run(&ssd, async {
        assert_eq!(ssd.format_nvm_pi(NSID, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let d = ssd.host_alloc(4 * PAGE_SIZE);
        let m = ssd.host_alloc(4 * 8);
        for i in 0..4 {
            ssd.host_copy_in(d + (i * PAGE_SIZE) as u64, &page(i as u32));
        }
        ssd.host_copy_in(m, &mv);
        assert_eq!(ssd.write_md(NSID, 50, 4, d, m, PiParams::check_all(50, 0x4321)).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
    });
    ssd = ssd.power_cycle();
    common::run(&ssd, async {
        assert_eq!(ssd.verify_md(NSID, 50, 4, PiParams::check_all(50, 0x4321)).await, Status::Success);
        assert_eq!(ssd.verify_md(NSID, 50, 4, PiParams::check_all(51, 0x4321)).await, Status::Other(NvmeStatus::E2E_REF_TAG_ERROR));
        let rd = ssd.host_alloc(4 * PAGE_SIZE);
        let rm = ssd.host_alloc(32);
        assert_eq!(ssd.read_md(NSID, 50, 4, rd, rm, PiParams::check_all(50, 0x4321)).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rm, 32), mv);
    });
}


/// `ssd-dump flash` checks the record with its metadata and decodes the protection information (it needs `rot`, like the binary).
#[cfg(all(feature = "rot", feature = "pi"))]
#[test]
fn ssd_dump_shows_a_pages_metadata_and_its_protection_information() {
    use nvme_rs::pi::{crc16_update, host_pi};
    let t = Tmp::new("dump");
    {
        let mut f = FileNand::create(&t.0).unwrap();
        f.set_md_size(8);
        f.md_next_program(&host_pi(&page(1), 0x1234, 7));
        assert_eq!(bo(f.program(0, &page(1), oob(5, 1))), NandStatus::Ok);
        assert_eq!(bo(f.program(1, &page(2), oob(6, 2))), NandStatus::Ok);
        f.sync().unwrap();
    }
    let dump = |args: &[&str]| {
        let out = std::process::Command::new(env!("CARGO_BIN_EXE_ssd-dump")).arg("flash").arg(&t.0).args(args).output().unwrap();
        assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
        String::from_utf8(out.stdout).unwrap().split_whitespace().collect::<String>()
    };
    let guard = format!("\"{:04x}\"", crc16_update(0, &page(1)));
    let j = dump(&["--page", "0"]);
    assert!(j.contains("\"state\":\"programmed\""), "{j}");
    assert_eq!(j.matches(&guard).count(), 2, "the stored guard and the data's: {j}");
    assert!(j.contains("\"application_tag\":\"1234\"") && j.contains("\"reference_tag\":\"00000007\""), "{j}");
    let j = dump(&["--lba", "5"]);
    assert!(j.contains("\"metadata_bytes\":8") && j.contains("\"pi_if_first\""), "{j}");
    let j = dump(&["--page", "1"]);
    assert!(j.contains("\"state\":\"programmed\"") && !j.contains("\"metadata\""), "no metadata stored: {j}");
    assert!(dump(&[]).contains("\"with_metadata\":1"));
}

/// A 64b guard tuple: `ssd-dump flash` decodes it (guard, 48 bit reference tag) and computes the data's CRC-64/NVME to compare.
#[cfg(all(feature = "rot", feature = "pi"))]
#[test]
fn ssd_dump_decodes_the_16_byte_tuples_of_the_wide_guards() {
    use nvme_rs::pi::{guard_over, host_pi_fmt, Pif};
    let t = Tmp::new("dump64");
    {
        let mut f = FileNand::create(&t.0).unwrap();
        f.set_md_size(16);
        f.md_next_program(&host_pi_fmt(3, &page(1), 0x2222, 0, 0x1_0000_0009));
        assert_eq!(bo(f.program(0, &page(1), oob(5, 1))), NandStatus::Ok);
        f.sync().unwrap();
    }
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_ssd-dump")).args(["flash", &t.0.to_string_lossy(), "--page", "0"]).output().unwrap();
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    let j: String = String::from_utf8(out.stdout).unwrap().split_whitespace().collect();
    let guard = format!("\"{:016x}\"", guard_over(Pif::G64, &[&page(1)]));
    assert!(j.contains("\"pi_64b\"") && j.contains("\"pi_32b\""), "{j}");
    assert_eq!(j.matches(&guard).count(), 2, "the stored 64b guard and the data's: {j}");
    assert!(j.contains("\"reference_tag\":\"000100000009\""), "{j}");
}
