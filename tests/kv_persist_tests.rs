//! The key-value store on the flash (`cmdset/kv/log.rs`): replay after a power cycle, compaction of the record log, Format / Sanitize,
//! hidden pages, and power cuts at every moment of a Store.
//!
//! Run:  cargo test --release --features sim,kv --test kv_persist_tests

use std::collections::BTreeMap;

use embassy_futures::select::{select, Either};
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{Ssd, Status};

mod common;
use common::run;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(2685821657736338717)
    }
    fn below(&mut self, n: u64) -> u64 {
        (self.next() >> 11) % n
    }
}

fn val(seed: u64, n: usize) -> Vec<u8> {
    let mut r = Rng(seed | 1);
    (0..n).map(|_| (r.next() >> 24) as u8).collect()
}

/// Every key the drive lists, with its value.
async fn dump(ssd: &Ssd) -> BTreeMap<Vec<u8>, Vec<u8>> {
    let mut m = BTreeMap::new();
    let mut after: Vec<u8> = vec![];
    loop {
        let keys = ssd.kv_list(&after).await.unwrap();
        if keys.is_empty() {
            break;
        }
        for k in &keys {
            m.insert(k.clone(), ssd.kv_retrieve(k).await.unwrap());
        }
        after = keys.last().unwrap().clone();
    }
    m
}

#[test]
fn setting_and_keys_come_back_from_the_log() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.kv_store(b"alpha", b"1").await.unwrap();
        ssd.kv_store(b"beta", &val(5, 9000)).await.unwrap(); // a record that spans pages
        ssd.kv_store(b"alpha", b"22").await.unwrap(); // overwritten
        ssd.kv_store(b"gone", b"x").await.unwrap();
        ssd.kv_delete(b"gone").await.unwrap();
        ssd.kv_set_ednek(true).await.unwrap();
        assert!(ssd.kv_mounted());
    });
    let ssd = ssd.power_cycle();
    assert!(!ssd.kv_mounted(), "nothing is carried over in RAM");
    run(&ssd, async {
        let id = ssd.kv_identify_namespace().await.unwrap();
        assert_eq!(id.nuse, (5 + 2 + 4 + 9000) as u64);
        let m = dump(&ssd).await;
        assert_eq!(m.len(), 2);
        assert_eq!(m[&b"alpha".to_vec()], b"22");
        assert_eq!(m[&b"beta".to_vec()], val(5, 9000));
        assert!(ssd.kv_get_ednek().await.unwrap());
        let ms = ssd.kv_mount_stats();
        assert_eq!(ms.records, 6, "{ms:?}"); // four stores, a delete, the setting
        assert!(!ms.truncated && !ms.aborted_snapshot, "{ms:?}");
    });
}

#[test]
fn the_log_is_compacted_and_every_state_survives() {
    let ssd = Ssd::new();
    let mut rng = Rng(7);
    let mut model: BTreeMap<Vec<u8>, Vec<u8>> = BTreeMap::new();
    let mut ssd = ssd;
    let mut max_in_use = 0u64;
    let rounds = 6;
    for round in 0..rounds {
        let ssd_ref = &ssd;
        run(ssd_ref, async {
            for i in 0..400u64 {
                let k = format!("key{:02}", rng.below(40)).into_bytes();
                match rng.below(10) {
                    0 | 1 => {
                        ssd_ref.kv_delete(&k).await.unwrap();
                        model.remove(&k);
                    }
                    _ => {
                        let n = [0usize, 10, 700, 3000, 9000][rng.below(5) as usize];
                        let v = val(round * 1000 + i, n);
                        // the capacity check is the controller's: skip what would not fit
                        let used: usize = model.iter().map(|(k, v)| k.len() + v.len()).sum::<usize>() - model.get(&k).map_or(0, |o| k.len() + o.len());
                        if used + k.len() + v.len() <= KV_CAPACITY as usize {
                            ssd_ref.kv_store(&k, &v).await.unwrap();
                            model.insert(k, v);
                        }
                    }
                }
                max_in_use = max_in_use.max(ssd_ref.kv_log_pages().0);
            }
            assert_eq!(dump(ssd_ref).await, model, "before the power cycle, round {round}");
        });
        ssd = ssd.power_cycle();
        run(&ssd, async {
            assert_eq!(dump(&ssd).await, model, "after the power cycle, round {round}");
            let ms = ssd.kv_mount_stats();
            assert!(!ms.truncated, "{ms:?}");
            assert!((ms.pages_replayed as usize) < KV_LOG_PAGES, "{ms:?}");
        });
    }
    assert!((max_in_use as usize) < KV_LOG_PAGES, "the ring never overflowed: {max_in_use} of {KV_LOG_PAGES}");
    // 2400 stores of up to 9 KB through a ring of a few hundred pages: it wrapped several times
    run(&ssd, async {
        let (used, ring) = ssd.kv_log_pages();
        assert!((used as usize) < ring);
    });
}

#[test]
fn format_of_the_kv_namespace_is_permanent_and_format_nvm_leaves_the_keys() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.kv_store(b"a", &val(1, 5000)).await.unwrap();
        ssd.kv_store(b"b", b"x").await.unwrap();
        ssd.host_fill(hb, PAGE_SIZE, 0x11);
        assert_eq!(ssd.write(3, 1, hb).await, Status::Success);
        // Format NVM of the block namespace, with a cryptographic-erase style secure erase: the keys are not part of it
        assert_eq!(ssd.format_nvm(1).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.kv_list(b"").await.unwrap().len(), 2);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.kv_retrieve(b"a").await.unwrap(), val(1, 5000), "after Format NVM and a power cycle");
        assert_eq!(ssd.kv_format(NSID_KV).await, NvmeStatus::SUCCESS);
        assert!(ssd.kv_list(b"").await.unwrap().is_empty());
        ssd.kv_store(b"c", b"3").await.unwrap();
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let m = dump(&ssd).await;
        assert_eq!(m.keys().collect::<Vec<_>>(), vec![&b"c".to_vec()], "the old keys stay deleted");
        // the whole-drive format and Sanitize delete them too
        assert_eq!(ssd.kv_format(NSID_ALL).await, NvmeStatus::SUCCESS);
        ssd.kv_store(b"d", b"4").await.unwrap();
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        embassy_time::Timer::after_millis(2000).await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert!(dump(&ssd).await.is_empty(), "Sanitize removed the key and nothing came back");
    });
}

#[test]
fn the_log_pages_are_not_host_visible() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.kv_store(b"k", b"v").await.unwrap();
        for lba in [LOGICAL_BLOCKS as u64, (LOGICAL_BLOCKS + 1) as u64, (FTL_LBAS - 1) as u64] {
            assert_ne!(ssd.write(lba, 1, hb).await, Status::Success, "write {lba}");
            assert_ne!(ssd.read(lba, 1, hb).await, Status::Success, "read {lba}");
        }
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"v");
    });
}

/// A power cut at any moment of a Store: the drive has the old state, or the old state plus the whole new record; a Store that had
/// completed is there.
#[test]
fn a_power_cut_during_a_store_never_leaves_half_a_record() {
    let mut saw_old = false;
    let mut saw_new = false;
    let mut truncated = 0u32;
    for x in (0..2_600u64).step_by(40) {
        let ssd = Ssd::new();
        let big = val(99, 10 * PAGE_SIZE + 123); // spans eleven log pages: more than the dies can program at once
        let mut finished = false;
        run(&ssd, async {
            ssd.kv_store(b"base", &val(1, 6000)).await.unwrap();
            ssd.kv_store(b"mid", &val(2, 4000)).await.unwrap();
            match select(ssd.kv_store(b"new", &big), embassy_time::Timer::after_micros(x)).await {
                Either::First(r) => {
                    r.unwrap();
                    finished = true;
                }
                Either::Second(()) => {}
            }
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let m = dump(&ssd).await;
            assert_eq!(m[&b"base".to_vec()], val(1, 6000), "cut at {x} us");
            assert_eq!(m[&b"mid".to_vec()], val(2, 4000), "cut at {x} us");
            truncated += ssd.kv_mount_stats().truncated as u32;
            match m.get(b"new".as_slice()) {
                Some(v) => {
                    assert_eq!(v, &big, "cut at {x} us: the record is whole or absent");
                    saw_new = true;
                }
                None => {
                    assert!(!finished, "cut at {x} us: a Store that completed is there");
                    saw_old = true;
                }
            }
            // and the store goes on working: appending resumes after the last whole record
            ssd.kv_store(b"after", b"ok").await.unwrap();
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let m = dump(&ssd).await;
            assert_eq!(m[&b"after".to_vec()], b"ok", "cut at {x} us, second power cycle");
            assert_eq!(m[&b"base".to_vec()], val(1, 6000));
        });
    }
    assert!(saw_old && saw_new, "the sweep covered both sides of the commit point");
    assert!(truncated > 0, "some cut left a record half written, and the mount stopped at it");
}

/// A power cut in the middle of writing a snapshot: the old log is still the truth.
#[test]
fn a_power_cut_during_compaction_keeps_the_old_log() {
    let mut aborted = 0;
    let mut committed = 0;
    // fill the ring close to a compaction, then cut during the store that triggers it
    for x in (0..14_000u64).step_by(250) {
        let ssd = Ssd::new();
        let mut model: BTreeMap<Vec<u8>, Vec<u8>> = BTreeMap::new();
        let mut alt: Option<(Vec<u8>, Vec<u8>)> = None;
        run(&ssd, async {
            for i in 0..12u64 {
                let k = format!("k{i}").into_bytes();
                let v = val(i, 20_000);
                ssd.kv_store(&k, &v).await.unwrap();
                model.insert(k, v);
            }
            // overwrite until the next store would have to compact
            let need = |bytes: usize| bytes.div_ceil(KV_LOG_PAYLOAD) + 1;
            let mut i = 0u64;
            while ssd.kv_log_pages().0 as usize + need(20_010) + KV_LIVE_PAGES + 2 <= KV_LOG_PAGES {
                let k = format!("k{}", i % 12).into_bytes();
                let v = val(1000 + i, 20_000);
                ssd.kv_store(&k, &v).await.unwrap();
                model.insert(k, v);
                i += 1;
            }
            // this store writes a snapshot first; the power goes during it
            let k = b"k3".to_vec();
            let v = val(7, 20_000);
            if let Either::First(r) = select(ssd.kv_store(&k, &v), embassy_time::Timer::after_micros(x)).await {
                r.unwrap();
                model.insert(k, v);
            } else {
                // not acknowledged: the old value or the new one may be there
                alt = Some((b"k3".to_vec(), v));
            }
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let m = dump(&ssd).await;
            for (k, v) in &model {
                let ok = m.get(k) == Some(v) || alt.as_ref().is_some_and(|(ak, av)| ak == k && m.get(k) == Some(av));
                assert!(ok, "cut at {x} us: key {}", String::from_utf8_lossy(k));
            }
            let ms = ssd.kv_mount_stats();
            if ms.aborted_snapshot {
                aborted += 1;
            } else {
                committed += 1;
            }
            ssd.kv_store(b"z", b"z").await.unwrap(); // the log is usable
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            assert_eq!(dump(&ssd).await.get(b"z".as_slice()).map(|v| v.as_slice()), Some(b"z".as_slice()));
        });
    }
    assert!(aborted > 0, "some cut fell inside the snapshot ({committed} did not)");
    assert!(committed > 0);
}
