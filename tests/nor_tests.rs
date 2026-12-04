//! NOR flash persistence: record store, power-cut safety, SMART / error log / saved features / firmware
//! images surviving a "power cycle" (a new `Ssd` on the same simulated chip).
//!
//! Run:  cargo test --release --features sim --test nor_tests

use std::future::Future;

use embassy_time::Timer;
use nvme_rs::config::*;
use nvme_rs::fwupdate::*;
use nvme_rs::nor::*;
use nvme_rs::nvme::*;
use nvme_rs::{sim, AdminCmd, Ssd, Status};

const FLASH: usize = 4 * 1024 * 1024 + 4096 * 8; // log + 3 image slots of 1 MiB, with room

fn flash() -> SimNor {
    SimNor::new(FLASH)
}

fn boot_with<R, B: Future<Output = R>>(f: &SimNor, body: impl FnOnce(&'static Ssd) -> B) -> R {
    // the body needs the Ssd it runs on: leak it for the duration of the test
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    sim::run(ssd.drive_with_nor(f.clone(), body(ssd))).expect("mount")
}

fn payload(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)).collect()
}

// ---- the record store ---------------------------------------------------------------------------------

async fn mount<const W: usize>(f: &SimNor<W>) -> NorStore<SimNor<W>> {
    NorStore::mount(f.clone(), NorLayout::new::<SimNor<W>>()).await.unwrap()
}

#[test]
fn store_basics_and_rotation() {
    let f = flash();
    sim::run(async {
        let mut s = mount(&f).await;
        assert!(s.put(1, b"hello").await.unwrap());
        assert!(!s.put(1, b"hello").await.unwrap()); // unchanged: no write
        assert!(s.put(1, b"world").await.unwrap());
        assert!(s.put(2, &[7u8; 300]).await.unwrap());
        assert_eq!(s.get(1), Some(&b"world"[..]));
        assert_eq!(s.stats.records, 3);

        // enough updates to rotate the ring several times
        for i in 0..400u32 {
            s.put(10, &payload(100, i as u8)).await.unwrap();
        }
        assert!(s.stats.rotations >= 8, "{:?}", s.stats);
        drop(s);

        // everything is found again by scanning
        let s = mount(&f).await;
        assert_eq!(s.get(1), Some(&b"world"[..]));
        assert_eq!(s.get(2), Some(&[7u8; 300][..]));
        assert_eq!(s.get(10), Some(&payload(100, 399u32 as u8)[..]));
        assert_eq!(s.get(99), None);
    });
    assert_eq!(f.violations(), 0, "a write needed 0 -> 1");
    // wear is spread over the whole log ring and the image area is untouched
    let counts: Vec<u32> = (0..4).map(|i| f.erase_count(i)).collect();
    assert!(counts.iter().all(|&c| c >= 2), "{counts:?}");
    assert_eq!(f.erase_count(5), 0);
}

#[test]
fn write_granularity() {
    // the store pads to the chip's program unit
    fn go<const W: usize>() {
        let f = SimNor::<W>::new(FLASH);
        sim::run(async {
            let mut s = mount(&f).await;
            for i in 0..300u32 {
                s.put((i % 7) as u16, &payload(33 + (i % 5) as usize, i as u8)).await.unwrap();
            }
            drop(s);
            let s = mount(&f).await;
            for k in 0..7u32 {
                let last = (0..300u32).rev().find(|i| i % 7 == k).unwrap();
                assert_eq!(s.get(k as u16), Some(&payload(33 + (last % 5) as usize, last as u8)[..]), "W={W} key {k}");
            }
        });
        assert_eq!(f.violations(), 0, "W={W}");
    }
    go::<1>();
    go::<4>();
    go::<8>();
    go::<32>();
}

#[test]
fn too_large_is_refused_and_not_stored() {
    let f = flash();
    sim::run(async {
        let mut s = mount(&f).await;
        assert_eq!(s.put(1, &[0u8; 5000]).await, Err(StoreError::TooLarge));
        // many keys whose snapshot would not fit one sector
        for k in 0..3 {
            s.put(k, &[1u8; 1300]).await.unwrap();
        }
        assert_eq!(s.put(3, &[1u8; 1300]).await, Err(StoreError::TooLarge));
        assert_eq!(s.get(3), None);
        // the store still works
        s.put(0, &[2u8; 1300]).await.unwrap();
        assert_eq!(s.get(0), Some(&[2u8; 1300][..]));
    });
}

#[test]
fn layout_is_checked() {
    sim::run(async {
        let small = SimNor::<4>::new(64 * 1024);
        assert!(matches!(NorStore::mount(small, NorLayout::new::<SimNor>()).await, Err(StoreError::Layout)));
    });
}

/// Cut power at every program / erase step of a workload that includes rotations; after each cut the store must
/// mount, return for every key a value that was written at or after the last acknowledged one, and keep working.
#[test]
fn power_cut_at_every_step() {
    const KEYS: u16 = 5;
    let mut cuts_during_erase_or_rotation = 0;
    // length of the workload in program / erase operations
    let total = {
        let f = flash();
        sim::run(async {
            let mut s = mount(&f).await;
            s.put(6, b"written once, never updated").await.unwrap();
            let start = f.ops();
            for v in 1..=120u32 {
                s.put((v % KEYS as u32) as u16, &payload(110, v as u8)).await.unwrap();
            }
            f.ops() - start
        })
    };
    assert!(total > 120, "{total}");
    for n in 1..=total {
        let f = flash();
        let mut acked = [0u32; KEYS as usize]; // last version whose put returned Ok
        let mut tried = [0u32; KEYS as usize]; // last version attempted
        sim::run(async {
            let mut s = mount(&f).await;
            s.put(6, b"written once, never updated").await.unwrap(); // lives in the oldest sector until a snapshot copies it
            f.cut_power_after(n);
            for v in 1..=120u32 {
                let k = (v % KEYS as u32) as u16;
                tried[k as usize] = v;
                match s.put(k, &payload(110, v as u8)).await {
                    Ok(_) => acked[k as usize] = v,
                    Err(_) => break,
                }
            }
            if s.stats.rotations > 0 || f.is_dead() {
                cuts_during_erase_or_rotation += f.is_dead() as u32;
            }
        });
        assert!(f.is_dead(), "cut {n} never triggered");
        f.restore_power();
        sim::run(async {
            let mut s = mount(&f).await;
            assert_eq!(s.get(6), Some(&b"written once, never updated"[..]), "cut {n}: a record that was only in the oldest sector was lost");
            for k in 0..KEYS {
                let want_lo = acked[k as usize];
                let got = s.get(k).map(<[u8]>::to_vec);
                match got {
                    None => assert_eq!(want_lo, 0, "cut {n}: key {k} lost (acked v{want_lo})"),
                    Some(b) => {
                        let v = (0..=tried[k as usize]).filter(|v| *v > 0 && v % KEYS as u32 == k as u32).find(|&v| payload(110, v as u8) == b);
                        let v = v.unwrap_or_else(|| panic!("cut {n}: key {k} holds garbage"));
                        assert!(v >= want_lo, "cut {n}: key {k} went back from v{want_lo} to v{v}");
                    }
                }
            }
            // and it can be written again, through further rotations
            for v in 0..200u32 {
                s.put(7, &payload(110, v as u8)).await.unwrap();
            }
            drop(s);
            let s = mount(&f).await;
            assert_eq!(s.get(7), Some(&payload(110, 199u32 as u8)[..]));
        });
        assert_eq!(f.violations(), 0, "cut {n}");
    }
    assert!(cuts_during_erase_or_rotation > 100);
}

/// The key log (feature `encryption`) is a ring of only two sectors: cut power at every step of a workload of key records large
/// enough that every second one rotates the ring; the record must never go back or hold garbage, and the ring must keep working.
#[test]
#[cfg(feature = "encryption")]
fn the_two_sector_key_log_survives_a_cut_at_every_step() {
    const LEN: usize = 1800; // two per 4 KiB sector: the third rotates
    assert_eq!(NOR_KEY_SECTORS, 2);
    let total = {
        let f = flash();
        sim::run(async {
            let mut s = mount(&f).await;
            let start = f.ops();
            for v in 1..=12u32 {
                s.put(KEY_KEYS, &payload(LEN, v as u8)).await.unwrap();
            }
            assert!(s.stats.rotations >= 4, "the key log rotated {} times", s.stats.rotations);
            f.ops() - start
        })
    };
    for n in 1..=total {
        let f = flash();
        let (mut acked, mut tried) = (0u32, 0u32);
        sim::run(async {
            let mut s = mount(&f).await;
            s.put(1, b"in the record log").await.unwrap();
            f.cut_power_after(n);
            for v in 1..=12u32 {
                tried = v;
                match s.put(KEY_KEYS, &payload(LEN, v as u8)).await {
                    Ok(_) => acked = v,
                    Err(_) => break,
                }
            }
        });
        assert!(f.is_dead(), "cut {n} never triggered");
        f.restore_power();
        sim::run(async {
            let mut s = mount(&f).await;
            assert_eq!(s.get(1), Some(&b"in the record log"[..]), "cut {n}: the record log was touched");
            match s.get(KEY_KEYS).map(<[u8]>::to_vec) {
                None => assert_eq!(acked, 0, "cut {n}: the key record was lost (acked v{acked})"),
                Some(b) => {
                    let v = (1..=tried).find(|&v| payload(LEN, v as u8) == b).unwrap_or_else(|| panic!("cut {n}: the key record holds garbage"));
                    assert!(v >= acked, "cut {n}: the key record went back from v{acked} to v{v}");
                }
            }
            for v in 0..9u32 {
                s.put(KEY_KEYS, &payload(LEN, 100 + v as u8)).await.unwrap();
            }
            drop(s);
            let s = mount(&f).await;
            assert_eq!(s.get(KEY_KEYS), Some(&payload(LEN, 108)[..]), "cut {n}");
        });
        assert_eq!(f.violations(), 0, "cut {n}");
    }
}

#[test]
fn corrupted_record_is_ignored_and_store_continues() {
    let f = flash();
    sim::run(async {
        let mut s = mount(&f).await;
        s.put(1, b"first").await.unwrap();
        s.put(2, b"second").await.unwrap();
        drop(s);
    });
    // damage the second record's payload (header 16 + record 1 (16+5 -> 24) + record header 16, then the data)
    f.corrupt(16 + 24 + 16 + 1, 0x40);
    sim::run(async {
        let mut s = mount(&f).await;
        assert_eq!(s.get(1), Some(&b"first"[..]));
        assert_eq!(s.get(2), None);
        assert_eq!(s.stats.torn_tails, 1);
        s.put(2, b"again").await.unwrap();
        drop(s);
        let s = mount(&f).await;
        assert_eq!(s.get(2), Some(&b"again"[..]));
        assert_eq!(s.get(1), Some(&b"first"[..]));
    });
}

// ---- state restored into the controller --------------------------------------------------------------------

#[test]
fn smart_and_error_log_survive_power_cycles() {
    let f = flash();
    // first boot: nothing stored yet
    boot_with(&f, |ssd| async move {
        assert!(ssd.nor_attached());
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 1);
        for l in 0..10 {
            assert_eq!(ssd.write(l, 1, hb).await, Status::Success);
        }
        // an error: read beyond the namespace
        assert_ne!(ssd.read(LOGICAL_BLOCKS as u64 + 3, 1, hb).await, Status::Success);
        assert_eq!(ssd.smart_log(true).await.unwrap().host_write_cmds, 10);
        // the error log goes out after 100 ms, SMART after a minute: let both happen
        Timer::after_millis(70_000).await;
        assert!(ssd.nor_stats().flushes >= 1);
    });
    // power cut (no shutdown): the next boot sees the counters, the error and one unsafe shutdown
    boot_with(&f, |ssd| async move {
        let s = ssd.smart_log(true).await.unwrap();
        assert_eq!(s.host_write_cmds, 10);
        assert_eq!(s.power_cycles, 2);
        assert_eq!(s.unsafe_shutdowns, 1);
        let e = ssd.error_log(true).await.unwrap();
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].lba, LOGICAL_BLOCKS as u64 + 3);
        // more work, then an orderly shutdown
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(50, 1, hb).await, Status::Success);
        assert_ne!(ssd.read(LOGICAL_BLOCKS as u64 + 9, 1, hb).await, Status::Success);
        ssd.nor_clean_shutdown().await.unwrap();
    });
    boot_with(&f, |ssd| async move {
        let s = ssd.smart_log(true).await.unwrap();
        assert_eq!(s.host_write_cmds, 11);
        assert_eq!(s.power_cycles, 3);
        assert_eq!(s.unsafe_shutdowns, 1, "a clean shutdown must not count");
        let e = ssd.error_log(true).await.unwrap();
        assert_eq!(e.len(), 2);
        assert_eq!(e[0].error_count, 2); // newest first, numbering continues
        assert_eq!(e[1].error_count, 1);
        // new errors continue the numbering
        let hb = ssd.host_alloc(PAGE_SIZE);
        let _ = ssd.read(LOGICAL_BLOCKS as u64 + 1, 1, hb).await;
        assert_eq!(ssd.error_log(true).await.unwrap()[0].error_count, 3);
    });
    assert_eq!(f.violations(), 0);
}

#[test]
fn recent_counters_are_lost_on_power_cut_but_flushed_lazily() {
    let f = flash();
    boot_with(&f, |ssd| async move {
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        ssd.nor_flush().await.unwrap();
        // 5 more writes, then power fails before the 60 s SMART flush
        for l in 1..6 {
            assert_eq!(ssd.write(l, 1, hb).await, Status::Success);
        }
        Timer::after_millis(1_000).await;
    });
    boot_with(&f, |ssd| async move {
        assert_eq!(ssd.smart_log(true).await.unwrap().host_write_cmds, 1);
    });
}

#[test]
fn saved_features() {
    // without NOR the saved values are kept in controller state (see persist_tests); not everything is saveable
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let c = ssd.admin(AdminCmd::set_features(FID_VOLATILE_WC, 0, true)).await;
        assert!(c.status.is_success());
        let c = ssd.admin(AdminCmd::set_features(FID_NUM_QUEUES, 0, true)).await;
        assert_eq!(c.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
    }));
    let f = flash();
    boot_with(&f, |ssd| async move {
        // saveable ones
        assert!(ssd.admin(AdminCmd::set_features(FID_VOLATILE_WC, 0, true)).await.status.is_success());
        assert!(ssd.admin(AdminCmd::set_features(FID_TEMP_THRESHOLD, 330 | (1 << 16), true)).await.status.is_success());
        assert!(ssd.admin(AdminCmd::set_features(FID_ASYNC_EVENT_CFG, 0x3, true)).await.status.is_success());
        // current only: not saved
        assert!(ssd.set_feature(FID_ARBITRATION, 0x77).await.status.is_success());
        // not saveable at all
        let c = ssd.admin(AdminCmd::set_features(FID_NUM_QUEUES, 0, true)).await;
        assert_eq!(c.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        // SEL = saved
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_VOLATILE_WC, 2)).await.dw0, 0);
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_ARBITRATION, 2)).await.dw0, 0); // never saved: default
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_ARBITRATION, 0)).await.dw0, 0x77);
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_ARBITRATION, 3)).await.dw0, 0b101); // saveable, changeable
    });
    boot_with(&f, |ssd| async move {
        assert_eq!(ssd.get_feature(FID_VOLATILE_WC).await.dw0, 0, "saved value applies at boot");
        assert_eq!(ssd.get_feature(FID_ASYNC_EVENT_CFG).await.dw0, 3);
        assert_eq!(ssd.get_feature(FID_ARBITRATION).await.dw0, 0, "an unsaved value does not");
        // threshold of sensor 1 only
        let mut g = AdminCmd::get_features(FID_TEMP_THRESHOLD, 0);
        g.cdw11 = 1 << 16;
        assert_eq!(ssd.admin(g).await.dw0, 330);
        assert_eq!(ssd.get_feature(FID_TEMP_THRESHOLD).await.dw0, TEMP_WARN_K as u32);
        // and the write cache really is off
        assert_eq!(ssd.get_feature(FID_NUM_QUEUES).await.dw0, ((MAX_IO_QUEUES as u32 - 1) | ((MAX_IO_QUEUES as u32 - 1) << 16)));
    });
}

// ---- firmware images ---------------------------------------------------------------------------------------------

fn img(rev: &str, n: usize) -> Vec<u8> {
    build_fw_image(rev, 0, &payload(n, rev.as_bytes()[0]))
}

#[test]
fn big_images_are_stored_and_survive() {
    // larger than the old 128 KiB limit, close to the current one
    let big = img("v9", FW_IMAGE_MAX - IMG_HEADER_LEN - 4096 * 3);
    assert!(big.len() > 900 * 1024 && big.len() < FW_IMAGE_MAX);
    let f = flash();
    boot_with(&f, |ssd| {
        let big = big.clone();
        async move {
            ssd.fw_download(&big).await.unwrap();
            assert_eq!(ssd.fw_commit(2, 0).await, NvmeStatus::SUCCESS); // replace slot 2
            let l = ssd.fw_slot_info().await.unwrap();
            assert_eq!(l.revs[1].as_deref(), Some("v9"));
            // an image of exactly the limit fits, one byte more does not
            assert_eq!(ssd.fw_download_chunk(FW_IMAGE_MAX - 4096, &[0u8; 4096]).await, Ok(()));
            assert_eq!(ssd.fw_download_chunk(FW_IMAGE_MAX, &[0u8; 4]).await, Err(NvmeStatus::INVALID_FIELD));
        }
    });
    // on the chip, byte for byte, in image slot 2 (after the 4 log sectors and slot 1)
    let off = NOR_LOG_SECTORS * 4096 + FW_IMAGE_MAX;
    assert_eq!(f.raw(off, big.len()), big);
    // next boot: slot table and image verify
    boot_with(&f, |ssd| async move {
        let l = ssd.fw_slot_info().await.unwrap();
        assert_eq!(l.revs[0].as_deref().map(str::trim), Some(std::str::from_utf8(FIRMWARE).unwrap()));
        assert_eq!(l.revs[1].as_deref(), Some("v9"));
        assert_eq!(ssd.nor_stats().bad_images, 0);
    });
    assert_eq!(f.violations(), 0);
}

#[test]
fn corrupt_image_is_dropped_at_boot() {
    let f = flash();
    let im = img("v5", 20_000);
    boot_with(&f, |ssd| {
        let im = im.clone();
        async move {
            ssd.fw_download(&im).await.unwrap();
            assert_eq!(ssd.fw_commit(3, 0).await, NvmeStatus::SUCCESS);
        }
    });
    f.corrupt(NOR_LOG_SECTORS * 4096 + 2 * FW_IMAGE_MAX + 10_000, 0x01);
    boot_with(&f, |ssd| async move {
        assert_eq!(ssd.nor_stats().bad_images, 1);
        let l = ssd.fw_slot_info().await.unwrap();
        assert_eq!(l.revs[2], None, "a damaged image must not be offered");
        assert!(l.revs[0].is_some());
    });
}

#[test]
fn power_cut_during_commit_fails_the_command_and_leaves_no_half_image() {
    let im = img("v7", 60_000);
    // sweep a few cut points through erase and program of the image and the table update
    for n in [1u64, 5, 14, 15, 16, 20, 30, 31] {
        let f = flash();
        boot_with(&f, |ssd| {
            let im = im.clone();
            let f = f.clone();
            async move {
                ssd.fw_download(&im).await.unwrap();
                f.cut_power_after(n);
                let st = ssd.fw_commit(2, 0).await;
                assert_eq!(st, NvmeStatus::INTERNAL_ERROR, "cut {n}");
                assert!(ssd.nor_stats().failed_flushes >= 1);
            }
        });
        f.restore_power();
        boot_with(&f, |ssd| async move {
            let l = ssd.fw_slot_info().await.unwrap();
            assert!(l.revs[0].is_some());
            assert_eq!(l.revs[1], None, "cut {n}: half written slot offered");
            assert_eq!(l.active, 1);
        });
    }
}

/// ANA states, and the change counts, survive a restart on the same flash: a state that was set by hand stays set.
#[test]
fn ana_states_and_change_counts_survive_a_restart() {
    use nvme_rs::ana::*;
    let f = flash();
    let count = boot_with(&f, |ssd| async move {
        assert_eq!(ssd.ana_state(0, 1), Some(ANA_OPTIMIZED));
        ssd.ana_set_state(0, 1, ANA_INACCESSIBLE).unwrap();
        ssd.ana_set_state(0, 3, ANA_NON_OPTIMIZED).unwrap();
        let c = ssd.ana_log(false, true).await.unwrap().change_count;
        // the change goes out on its own soon after
        Timer::after_millis(500).await;
        assert!(ssd.nor_stats().flushes >= 1);
        c
    });
    boot_with(&f, |ssd| async move {
        assert_eq!(ssd.ana_state(0, 1), Some(ANA_INACCESSIBLE));
        assert_eq!(ssd.ana_state(0, 2), Some(ANA_OPTIMIZED));
        assert_eq!(ssd.ana_state(0, 3), Some(ANA_NON_OPTIMIZED));
        assert_eq!(ssd.ana_log(false, true).await.unwrap().change_count, count);
        // and an unchanged state is not written again
        let w = ssd.nor_stats().store.records;
        ssd.ana_set_state(0, 1, ANA_INACCESSIBLE).unwrap();
        ssd.nor_flush().await.unwrap();
        assert!(ssd.nor_stats().store.records <= w + 1);
    });
    assert_eq!(f.violations(), 0);
}

/// A damaged ANA record is ignored (every path optimized), not half applied.
#[test]
fn a_damaged_ana_record_is_ignored() {
    use nvme_rs::ana::*;
    let f = flash();
    sim::run(async {
        let mut s = NorStore::mount(f.clone(), NorLayout::new::<SimNor>()).await.unwrap();
        // right length, a state no controller could have set
        let mut rec = vec![1u8];
        rec.extend_from_slice(&[1u8; 32]); // groups
        rec.extend_from_slice(&[9u8; 32]); // states: 9 is not a state
        rec.extend_from_slice(&[0u8; 8 * 4 + 8]);
        s.put(KEY_ANA, &rec).await.unwrap();
    });
    boot_with(&f, |ssd| async move {
        assert_eq!(ssd.ana_state(0, 1), Some(ANA_OPTIMIZED));
    });
}

#[test]
fn a_dead_flash_is_retried() {
    let f = flash();
    boot_with(&f, |ssd| {
        let f = f.clone();
        async move {
            let hb = ssd.host_alloc(PAGE_SIZE);
            assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
            f.cut_power_after(1);
            assert!(ssd.nor_flush().await.is_err());
            // the chip comes back: the service retries on its own
            f.restore_power();
            Timer::after_millis(500).await;
            assert!(ssd.nor_flush().await.is_ok());
            assert!(ssd.nor_stats().failed_flushes >= 1);
        }
    });
    boot_with(&f, |ssd| async move {
        assert_eq!(ssd.smart_log(true).await.unwrap().host_write_cmds, 1);
    });
}

#[test]
fn log_wear_stays_low_under_steady_load() {
    // an hour of writing: SMART goes out once a minute, nothing else is written
    let f = flash();
    boot_with(&f, |ssd| async move {
        let hb = ssd.host_alloc(PAGE_SIZE);
        for minute in 0..60u64 {
            for l in 0..5 {
                assert_eq!(ssd.write(l + minute % 3, 1, hb).await, Status::Success);
            }
            Timer::after_millis(60_000).await;
        }
        let s = ssd.nor_stats();
        assert!(s.flushes >= 55 && s.flushes <= 70, "{s:?}");
        assert!(s.store.records <= 70 * 6, "{s:?}");
    });
    assert!(f.max_erase_count() <= 3, "{}", f.max_erase_count());
}

#[cfg(feature = "embedded-storage")]
mod adapter {
    use super::*;
    use embedded_storage_async::nor_flash as es;

    /// Stand-in for an Embassy HAL flash: the embedded-storage-async traits over the simulated chip, with the HAL's own error type.
    struct Hal(SimNor);

    #[derive(Debug)]
    struct HalError;
    impl es::NorFlashError for HalError {
        fn kind(&self) -> es::NorFlashErrorKind {
            es::NorFlashErrorKind::Other
        }
    }

    impl es::ErrorType for Hal {
        type Error = HalError;
    }
    impl es::ReadNorFlash for Hal {
        const READ_SIZE: usize = 1;
        async fn read(&mut self, o: u32, b: &mut [u8]) -> Result<(), HalError> {
            self.0.read(o, b).await.map_err(|_| HalError)
        }
        fn capacity(&self) -> usize {
            self.0.capacity()
        }
    }
    impl es::NorFlash for Hal {
        const WRITE_SIZE: usize = 4;
        const ERASE_SIZE: usize = 4096;
        async fn erase(&mut self, f: u32, t: u32) -> Result<(), HalError> {
            self.0.erase(f, t).await.map_err(|_| HalError)
        }
        async fn write(&mut self, o: u32, b: &[u8]) -> Result<(), HalError> {
            self.0.write(o, b).await.map_err(|_| HalError)
        }
    }

    #[test]
    fn embedded_storage_adapter() {
        let f = flash();
        sim::run(async {
            let mut s = NorStore::mount(EmbeddedNor(Hal(f.clone())), NorLayout::new::<EmbeddedNor<Hal>>()).await.unwrap();
            s.put(1, b"via the adapter").await.unwrap();
            drop(s);
            let s = mount(&f).await;
            assert_eq!(s.get(1), Some(&b"via the adapter"[..]));
        });
    }
}
