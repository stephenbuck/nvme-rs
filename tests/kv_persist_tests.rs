//! The key-value namespace across power cycles with the redb file backend (`kv-redb-file`, the `sim` default): keys, values and the
//! setting come back, a random workload matches a model through power cycles, Format / Sanitize, and a power cut at every moment of a Store.
//! (The in-memory backend forgets everything at a power cycle and the stub stores nothing: for them this file is empty.)
//!
//! Run:  cargo test --release --features sim --test kv_persist_tests
#![cfg(all(feature = "kv-redb-file", not(any(feature = "kv-stub", feature = "kv-redb-mem"))))]

use std::collections::BTreeMap;

use embassy_futures::select::{select, Either};
use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::{Ssd, Status};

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

/// A controller reset (CC.EN cleared and set again, the I/O queues made again) leaves the store alone: it is the namespace's, not the
/// controller's.
#[test]
fn keys_survive_a_controller_reset() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.kv_store(b"alpha", b"1").await.unwrap();
        ssd.kv_store(b"beta", &val(5, 9000)).await.unwrap();
        ssd.kv_set_ednek(true).await.unwrap();
        ssd.ctrl_disable().await.unwrap();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        ssd.create_io_queue_pair(1, QUEUE_DEPTH as u16).await.unwrap();
        let m = dump(&ssd).await;
        assert_eq!(m.len(), 2);
        assert_eq!(m[&b"alpha".to_vec()], b"1");
        assert_eq!(m[&b"beta".to_vec()], val(5, 9000));
        assert_eq!(ssd.kv_identify_namespace().await.unwrap().nuse, (5 + 1 + 4 + 9000) as u64);
        // the setting is kept in the namespace's database (as across a power cycle): a reset does not return it to the default
        assert!(ssd.kv_get_ednek().await.unwrap());
        // and the store carries on
        ssd.kv_store(b"gamma", b"3").await.unwrap();
        assert_eq!(dump(&ssd).await.len(), 3);
    });
}

#[test]
fn setting_and_keys_come_back_after_a_power_cycle() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.kv_store(b"alpha", b"1").await.unwrap();
        ssd.kv_store(b"beta", &val(5, 9000)).await.unwrap(); // more than a page
        ssd.kv_store(b"alpha", b"22").await.unwrap(); // overwritten
        ssd.kv_store(b"gone", b"x").await.unwrap();
        ssd.kv_delete(b"gone").await.unwrap();
        ssd.kv_set_ednek(true).await.unwrap();
        assert!(ssd.kv_mounted());
    });
    let ssd = ssd.power_cycle();
    assert!(!ssd.kv_mounted(), "the store is opened again");
    run(&ssd, async {
        let id = ssd.kv_identify_namespace().await.unwrap();
        assert_eq!(id.nuse, (5 + 2 + 4 + 9000) as u64);
        let m = dump(&ssd).await;
        assert_eq!(m.len(), 2);
        assert_eq!(m[&b"alpha".to_vec()], b"22");
        assert_eq!(m[&b"beta".to_vec()], val(5, 9000));
        assert!(ssd.kv_get_ednek().await.unwrap());
    });
}

#[test]
fn a_random_workload_survives_every_power_cycle() {
    let ssd = Ssd::new();
    let mut rng = Rng(7);
    let mut model: BTreeMap<Vec<u8>, Vec<u8>> = BTreeMap::new();
    let mut ssd = ssd;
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
            }
            assert_eq!(dump(ssd_ref).await, model, "before the power cycle, round {round}");
        });
        ssd = ssd.power_cycle();
        run(&ssd, async {
            assert_eq!(dump(&ssd).await, model, "after the power cycle, round {round}");
        });
    }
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

/// `n` turns of the executor: the cut point of a power loss, counted in polls instead of time.
async fn turns(n: u32) {
    for _ in 0..n {
        embassy_futures::yield_now().await;
    }
}

/// A power cut at any point of a Store (the firmware is dropped after `k` turns of the executor; the KV backend keeps what it
/// committed): the drive has the old state, or the old state plus the whole new record; a Store that had completed is there.
#[test]
fn a_power_cut_during_a_store_never_leaves_half_a_record() {
    let (mut saw_old, mut saw_new) = (false, false);
    let mut k = 0;
    loop {
        let ssd = Ssd::new();
        let big = val(99, 10 * PAGE_SIZE + 123);
        let finished = run(&ssd, async {
            ssd.kv_store(b"base", &val(1, 6000)).await.unwrap();
            ssd.kv_store(b"mid", &val(2, 4000)).await.unwrap();
            ssd.quiesce().await;
            match select(ssd.kv_store(b"new", &big), turns(k)).await {
                Either::First(r) => {
                    r.unwrap();
                    true
                }
                Either::Second(()) => false, // ... and the power goes
            }
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let m = dump(&ssd).await;
            assert_eq!(m[&b"base".to_vec()], val(1, 6000), "cut at turn {k}");
            assert_eq!(m[&b"mid".to_vec()], val(2, 4000), "cut at turn {k}");
            match m.get(b"new".as_slice()) {
                Some(v) => {
                    assert_eq!(v, &big, "cut at turn {k}: the record is whole or absent");
                    saw_new = true;
                }
                None => {
                    assert!(!finished, "cut at turn {k}: a Store that completed is there");
                    saw_old = true;
                }
            }
            // and the store goes on working
            ssd.kv_store(b"after", b"ok").await.unwrap();
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let m = dump(&ssd).await;
            assert_eq!(m[&b"after".to_vec()], b"ok", "cut at turn {k}, second power cycle");
            assert_eq!(m[&b"base".to_vec()], val(1, 6000));
        });
        if finished {
            break; // the Store completed before the cut: every earlier point was tried
        }
        k += 1;
        assert!(k < 10_000, "the Store never completes");
    }
    assert!(saw_old && saw_new, "the sweep covered both sides of the commit point (cut points 0..={k})");
}

