//! `FileNand`: the drive's flash in an ordinary file (`src/hw/file_nand.rs`).  Written and run on a PC only.
//!
//! Run:  cargo test --release --features sim,file-media --test file_media_tests

use std::path::PathBuf;

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::file_nand::*;
use ssd_dma_fw_embassy::ftl::Ftl;
use ssd_dma_fw_embassy::nand::NandStatus;
use ssd_dma_fw_embassy::nand_async::{AsyncNandDriver, Cached};
use ssd_dma_fw_embassy::{NvmeVersion, Ssd, Status};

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

fn oob(lba: u32, seq: u64) -> ssd_dma_fw_embassy::nand::Oob {
    ssd_dma_fw_embassy::nand::Oob { lba, seq, programmed: true, ..Default::default() }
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
    let c = ssd_dma_fw_embassy::util::crc::crc32_parts(&[&h[..28]]);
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
        let mut tm = 1_000_000u64;
        for i in 0..3500u32 {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let lba = (x % n as u64) as u32;
            let v = (i % 250) as u8 + 1;
            tm = tm.max(ftl.write(lba, &vec![v; PAGE_SIZE], tm).await.unwrap()) + 1;
            want[lba as usize] = v;
            if i % 30 == 29 {
                while ftl.bg_needed() && ftl.background(tm).await.is_some() {}
            }
        }
        tm = ftl.flush_meta(tm).await.unwrap();
        let _ = tm;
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
        let mut tm = 1_000_000u64;
        for lba in 0..50u32 {
            tm = tm.max(ftl.write(lba, &vec![lba as u8 + 1; PAGE_SIZE], tm).await.unwrap()) + 1;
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
    let mut ssd = Ssd::with_media(Box::new(Ftl::new(nand)), NvmeVersion::default());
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
fn latency_makes_the_file_behave_like_a_slow_chip_on_the_firmware_clock() {
    let t = Tmp::new("lat");
    let nand = bo(Cached::attach(FileNand::create(&t.0).unwrap().with_latency(50_000, 400_000, 3_000_000)));
    let ssd = Ssd::with_media(Box::new(Ftl::new(nand)), NvmeVersion::default());
    let spent = common::run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x77);
        let t0 = ssd_dma_fw_embassy::time::now_ns();
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        ssd_dma_fw_embassy::time::now_ns() - t0
    });
    assert!(spent >= 400_000, "a program took {spent} ns of virtual time");
}
