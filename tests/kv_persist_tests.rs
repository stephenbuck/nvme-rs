//! The key-value namespace across power cycles with a backend that keeps it (`kv-redb-file`, the `sim` default, or `kv-nand`): keys, values and the
//! setting come back, a random workload matches a model through power cycles, Format / Sanitize, and a power cut at every moment of a Store.
//! (The in-memory backend forgets everything at a power cycle and the stub stores nothing: for them this file is empty.  `kv-nand` adds its own tests at the end.)
//!
//! Run:  cargo test --release --features sim --test kv_persist_tests
#![cfg(all(not(feature = "kv-stub"), any(feature = "kv-nand", feature = "kv-redb-file")))]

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
        // List starts at the key it is given: continue from the one after the last
        match nvme_rs::kv::kv_key_successor(keys.last().unwrap()) {
            Some(s) => after = s,
            None => break,
        }
    }
    m
}

/// A controller reset (CC.EN cleared and set again, the I/O queues made again) leaves the store alone: it is the namespace's, not the
/// controller's.
#[test]
fn keys_survive_a_controller_reset() {
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
        assert_eq!(ssd.kv_format(common::KV_NSID).await, NvmeStatus::SUCCESS);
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
        let ssd = common::with_kv_zns(Ssd::new());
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


// ---- the log on the drive's NAND (`kv-nand`) -------------------------------------------------------------------------------------

#[cfg(all(feature = "kv-nand", not(feature = "kv-stub")))]
mod nand {
    use super::*;

    /// Overwriting the same keys again and again fills the log ring many times over: compaction keeps it within its pages, every value comes
    /// back after each power cycle, and a mount replays no more than the ring holds.
    #[test]
    fn the_nand_log_is_compacted_and_stays_within_its_ring() {
        let mut ssd = common::with_kv_zns(Ssd::new());
        let mut model: BTreeMap<Vec<u8>, Vec<u8>> = BTreeMap::new();
        let mut max_in_use = 0;
        let mut written = 0usize;
        for round in 0..6u64 {
            run(&ssd, async {
                for i in 0..300u64 {
                    let k = format!("k{:02}", (round * 7 + i) % 24).into_bytes();
                    let v = val(round * 10_000 + i, [100usize, 2000, 9000][(i % 3) as usize]);
                    written += v.len();
                    ssd.kv_store(&k, &v).await.unwrap();
                    model.insert(k, v);
                    max_in_use = max_in_use.max(ssd.kv_log_stats().pages_in_use);
                }
            });
            ssd = ssd.power_cycle();
            run(&ssd, async {
                assert_eq!(dump(&ssd).await, model, "round {round}");
                let st = ssd.kv_log_stats();
                let (ms, in_use, ring) = (st.mount, st.pages_in_use, st.ring_pages);
                assert!(!ms.truncated && !ms.aborted_snapshot, "{ms:?}");
                assert!((ms.pages_replayed as u64) <= in_use && (in_use as usize) < ring, "{ms:?} {in_use} {ring}");
            });
        }
        let ring = ssd.kv_log_stats().ring_pages;
        assert!(written > 2 * ring * PAGE_SIZE, "the workload went round the ring several times: {written} bytes, {ring} pages");
        assert!((max_in_use as usize) < ring, "the ring never overflowed: {max_in_use} of {ring}");
    }

    /// The page programs and erases so far.
    async fn flash_ops(ssd: &Ssd) -> u64 {
        let f = ssd.ftl.lock().await;
        f.nand_stats().page_progs + f.nand_stats().block_erases
    }

    /// A power cut at each flash operation of a Store that has to compact the log first: the store comes back with every earlier key, and the
    /// new one whole or absent; a cut before the snapshot's commit page is found as an aborted snapshot and ignored.  Returns whether the Store
    /// finished before the cut, whether the mount saw an aborted snapshot, whether the new key is there, and the Store's flash operations.
    fn compaction_with_cut(cut: Option<u32>) -> (bool, bool, bool, u64) {
        let need = |bytes: usize| bytes.div_ceil(KV_LOG_PAYLOAD) + 1;
        let ssd = common::with_kv_zns(Ssd::new());
        let mut model: BTreeMap<Vec<u8>, Vec<u8>> = BTreeMap::new();
        let last = val(4242, 20_000);
        let (finished, ops) = run(&ssd, async {
            // live data, then overwrites until the next 20 000-byte Store has to compact first
            for i in 0..6u64 {
                let (k, v) = (format!("live{i}").into_bytes(), val(i, 7000));
                ssd.kv_store(&k, &v).await.unwrap();
                model.insert(k, v);
            }
            for i in 0.. {
                let st = ssd.kv_log_stats();
                if st.pages_in_use as usize + need(20_010) + KV_LIVE_PAGES + 2 > st.ring_pages {
                    break;
                }
                let v = val(100 + i, 9000);
                ssd.kv_store(b"churn", &v).await.unwrap();
                model.insert(b"churn".to_vec(), v);
            }
            ssd.quiesce().await;
            let before = flash_ops(&ssd).await;
            if let Some(k) = cut {
                ssd.ftl.lock().await.arm_cut(k); // the k-th operation from here is cut short, the later ones never reach the flash
            }
            let r = ssd.kv_store(b"last", &last).await;
            let finished = !ssd.ftl.lock().await.cut_gone();
            if finished {
                r.unwrap();
            }
            (finished, flash_ops(&ssd).await - before)
        });
        let ssd = ssd.power_cycle();
        let (aborted, landed) = run(&ssd, async {
            let mut m = dump(&ssd).await;
            let landed = match m.remove(b"last".as_slice()) {
                Some(v) => {
                    assert_eq!(v, last, "cut {cut:?}: the record is whole");
                    true
                }
                None => {
                    assert!(!finished, "cut {cut:?}: a Store that completed is there");
                    false
                }
            };
            assert_eq!(m, model, "cut {cut:?}: the keys from before");
            let aborted = ssd.kv_log_stats().mount.aborted_snapshot;
            ssd.kv_store(b"after", b"ok").await.unwrap();
            (aborted, landed)
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let m = dump(&ssd).await;
            assert_eq!(m[&b"after".to_vec()], b"ok", "cut {cut:?}, second power cycle");
            assert_eq!(m.len(), model.len() + 1 + landed as usize);
        });
        (finished, aborted, landed, ops)
    }

    #[test]
    fn a_power_cut_during_compaction_keeps_the_store() {
        let (finished, _, landed, ops) = compaction_with_cut(None);
        assert!(finished && landed);
        // the snapshot of 51 000 bytes of keys and values (13 pages), then the 20 000-byte record (5 pages)
        assert!(ops > 18, "the Store compacted the log first: {ops} flash operations");
        let (mut saw_aborted, mut saw_old, mut saw_new) = (false, false, false);
        for k in 0..ops as u32 + 2 {
            let (_, aborted, landed, _) = compaction_with_cut(Some(k));
            saw_aborted |= aborted;
            saw_old |= !landed;
            saw_new |= landed;
        }
        assert!(saw_aborted && saw_old && saw_new, "the sweep cut inside the snapshot and on both sides of the record ({ops} operations)");
    }

    /// The flash runs out under a Store (blocks worn out): the Store fails with Capacity Exceeded, the store is not marked failed, and after
    /// a power cycle exactly the Stores that succeeded are there (the failed records left nothing a mount would apply).
    #[test]
    fn running_out_of_flash_fails_the_store_but_not_the_log() {
        let mut ssd = common::with_kv_zns(Ssd::new());
        ssd.ftl.borrow_mut().set_endurance(3);
        let hb = ssd.host_alloc(PAGE_SIZE);
        let mut model: BTreeMap<Vec<u8>, Vec<u8>> = BTreeMap::new();
        let mut saw_full = false;
        run(&ssd, async {
            for i in 0..4u64 {
                let (k, v) = (format!("base{i}").into_bytes(), val(i, 3000));
                ssd.kv_store(&k, &v).await.unwrap();
                model.insert(k, v);
            }
            // wear the flash out with host writes until it reports no space
            let mut r = Rng(3);
            for _ in 0..200_000 {
                ssd.host_fill(hb, PAGE_SIZE, r.next() as u8);
                if ssd.write(r.below(3000), 1, hb).await == Status::NoSpace {
                    break;
                }
            }
            for i in 0..200u64 {
                let (k, v) = (format!("k{}", i % 8).into_bytes(), val(1000 + i, 5000));
                match ssd.kv_store(&k, &v).await {
                    Ok(()) => {
                        model.insert(k, v);
                    }
                    Err(e) => {
                        assert_eq!(e, NvmeStatus::CAPACITY_EXCEEDED, "store {i}");
                        assert!(!ssd.kv_failed(), "running out of flash does not mark the log failed");
                        saw_full = true;
                    }
                }
            }
            assert_eq!(dump(&ssd).await, model, "before the power cycle");
        });
        assert!(saw_full, "the flash ran out under a Store");
        ssd = ssd.power_cycle();
        run(&ssd, async {
            assert_eq!(dump(&ssd).await, model, "after the power cycle: every Store that succeeded, nothing of those that failed");
        });
    }

    /// A Store runs out of flash after `n` of its page writes, for every `n` it can reach: it fails with Capacity Exceeded and leaves
    /// nothing behind.  The next Store succeeds and follows cleanly, and after a power cycle exactly the Stores that succeeded are there.
    #[test]
    fn out_of_flash_at_every_page_rolls_the_record_back() {
        let big = 3 * KV_LOG_PAYLOAD + 100; // four pages of log
        for n in 0..6u32 {
            let mut ssd = common::with_kv_zns(Ssd::new());
            let mut model: BTreeMap<Vec<u8>, Vec<u8>> = BTreeMap::new();
            run(&ssd, async {
                for i in 0..3u64 {
                    let (k, v) = (format!("base{i}").into_bytes(), val(i, 700));
                    ssd.kv_store(&k, &v).await.unwrap();
                    model.insert(k, v);
                }
                ssd.ftl.borrow_mut().fail_writes_after(Some(n));
                let (k, v) = (b"big".to_vec(), val(99, big));
                match ssd.kv_store(&k, &v).await {
                    Ok(()) => {
                        model.insert(k, v);
                    }
                    Err(e) => assert_eq!(e, NvmeStatus::CAPACITY_EXCEEDED, "n={n}"),
                }
                ssd.ftl.borrow_mut().fail_writes_after(None);
                assert!(!ssd.kv_failed(), "n={n}: running out of flash does not mark the log failed");
                let (k, v) = (b"after".to_vec(), val(7, 900));
                ssd.kv_store(&k, &v).await.unwrap_or_else(|e| panic!("n={n}: the Store after the failed one: {e:?}"));
                model.insert(k, v);
                assert_eq!(dump(&ssd).await, model, "n={n}: before the power cycle");
            });
            ssd = ssd.power_cycle();
            run(&ssd, async {
                assert_eq!(dump(&ssd).await, model, "n={n}: after the power cycle");
            });
        }
    }

    /// Stores that run out of flash at random points, across several compactions of the ring, with successful Stores in between.
    #[test]
    fn out_of_flash_across_compactions() {
        let mut ssd = common::with_kv_zns(Ssd::new());
        let mut model: BTreeMap<Vec<u8>, Vec<u8>> = BTreeMap::new();
        let (mut failed, mut ok) = (0, 0);
        run(&ssd, async {
            let mut r = Rng(11);
            let mut written = 0usize;
            let mut i = 0u64;
            while written < 3 * KV_LOG_PAGES * KV_LOG_PAYLOAD {
                let (k, v) = (format!("k{}", r.below(12)).into_bytes(), val(i, 200 + r.below(3 * KV_LOG_PAYLOAD as u64) as usize));
                let limit = (r.below(3) == 0).then(|| r.below(5) as u32);
                ssd.ftl.borrow_mut().fail_writes_after(limit);
                match ssd.kv_store(&k, &v).await {
                    Ok(()) => {
                        written += v.len();
                        model.insert(k, v);
                        ok += 1;
                    }
                    Err(e) => {
                        assert_eq!(e, NvmeStatus::CAPACITY_EXCEEDED, "store {i}");
                        assert!(limit.is_some(), "store {i} failed with no limit set");
                        failed += 1;
                    }
                }
                ssd.ftl.borrow_mut().fail_writes_after(None);
                assert!(!ssd.kv_failed());
                i += 1;
            }
            assert_eq!(dump(&ssd).await, model, "before the power cycle");
        });
        assert!(failed > 10 && ok > 10, "failed {failed}, ok {ok}");
        assert!(ssd.kv_log_stats().pages_in_use < KV_LOG_PAGES as u64);
        ssd = ssd.power_cycle();
        run(&ssd, async {
            assert_eq!(dump(&ssd).await, model, "after the power cycle");
        });
    }
}

/// Several key-value namespaces: each has its own keys, capacity and EDNEK, all of them come back after a power cycle, and deleting one
/// leaves the others' keys (with the NAND log, every namespace's records share one ring).
#[test]
fn several_key_value_namespaces_keep_their_own_keys() {
    let cap = KV_CAPACITY / 2; // the NAND log holds KV_CAPACITY for all of them together
    let ssd = Ssd::new();
    let (a, b) = run(&ssd, async {
        let a = ssd.ns_create_kv(cap).await.unwrap();
        let b = ssd.ns_create_kv(cap).await.unwrap();
        assert_ne!(a, b);
        ssd.kv_select(Some(a));
        ssd.kv_store(b"k", b"in a").await.unwrap();
        ssd.kv_store(b"only-a", b"1").await.unwrap();
        ssd.kv_set_ednek(true).await.unwrap();
        ssd.kv_select(Some(b));
        ssd.kv_store(b"k", b"in b").await.unwrap();
        assert_eq!(ssd.kv_retrieve(b"only-a").await.unwrap_err(), NvmeStatus::KV_KEY_DOES_NOT_EXIST, "a's key is not b's");
        assert_eq!(ssd.kv_get_ednek().await, Ok(false), "EDNEK is per namespace");
        // b's capacity is its own: it fills at `cap` bytes of keys + values, whatever a holds
        let v = vec![0u8; nvme_rs::kv::KV_LIMITS.max_value_len.min(4096)];
        let mut stored = 0u64;
        let err = loop {
            let k = format!("f{stored}");
            match ssd.kv_store(k.as_bytes(), &v).await {
                Ok(()) => stored += 1,
                Err(e) => break e,
            }
        };
        assert_eq!(err, NvmeStatus::CAPACITY_EXCEEDED);
        assert!(stored * v.len() as u64 <= cap && (stored + 1) * (v.len() as u64 + 8) > cap, "{stored} values");
        for i in 0..stored {
            ssd.kv_delete(format!("f{i}").as_bytes()).await.unwrap();
        }
        (a, b)
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        ssd.kv_select(Some(a));
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"in a");
        assert_eq!(ssd.kv_list(b"").await.unwrap().len(), 2);
        assert_eq!(ssd.kv_get_ednek().await, Ok(true));
        ssd.kv_select(Some(b));
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"in b");
        assert_eq!(ssd.kv_list(b"").await.unwrap().len(), 1);
        assert_eq!(ssd.kv_get_ednek().await, Ok(false));
        // Format of one namespace leaves the other's keys
        assert_eq!(ssd.kv_format(b).await, NvmeStatus::SUCCESS);
        assert!(ssd.kv_list(b"").await.unwrap().is_empty());
        ssd.kv_select(Some(a));
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"in a");
        // and deleting one leaves the other's
        ssd.ns_delete(a).await.unwrap();
        assert_eq!(ssd.kv_store(b"x", b"y").await, Err(NvmeStatus::INVALID_NAMESPACE), "a is gone");
        ssd.kv_select(Some(b));
        ssd.kv_store(b"k", b"b again").await.unwrap();
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        ssd.kv_select(Some(b));
        assert_eq!(ssd.kv_retrieve(b"k").await.unwrap(), b"b again");
        // a namespace created at a's NSID again starts empty
        assert_eq!(ssd.ns_create_kv(cap).await, Ok(a));
        ssd.kv_select(Some(a));
        assert!(ssd.kv_list(b"").await.unwrap().is_empty(), "a new namespace has none of the old one's keys");
        assert_eq!(ssd.kv_get_ednek().await, Ok(false));
    });
}

/// On a store the namespaces share (the NAND log), their capacities together may not pass it.
#[test]
fn a_shared_store_limits_the_namespaces_together() {
    let Some(total) = nvme_rs::kv::KV_SHARED_CAP else { return };
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = ssd.ns_create_kv(total - 100).await.unwrap();
        assert_eq!(ssd.ns_create_kv(101).await, Err(NvmeStatus::NS_INSUFFICIENT_CAPACITY));
        let b = ssd.ns_create_kv(100).await.unwrap();
        ssd.ns_delete(a).await.unwrap();
        assert!(ssd.ns_create_kv(total - 100).await.is_ok(), "deleting one frees its share");
        ssd.ns_delete(b).await.unwrap();
    });
}

/// A namespace deleted before the log was mounted (the delete reaching the store ahead of the mount task) leaves the other namespaces'
/// keys: the store replays the log before it rewrites it.  A second, unmounted `NandKv` over the same flash plays the store at power-up.
#[cfg(feature = "kv-nand")]
#[test]
fn a_delete_before_the_mount_keeps_the_other_namespaces_keys() {
    use nvme_rs::kv::backend::KvBackend;
    use nvme_rs::kv::nand::NandKv;

    let cap = KV_CAPACITY / 2;
    let ssd = Ssd::new();
    let (a, b) = run(&ssd, async {
        let a = ssd.ns_create_kv(cap).await.unwrap();
        let b = ssd.ns_create_kv(cap).await.unwrap();
        ssd.kv_select(Some(a));
        ssd.kv_store(b"small", b"1").await.unwrap();
        ssd.kv_store(b"large", &val(7, 9000)).await.unwrap(); // more than a page
        ssd.kv_select(Some(b));
        ssd.kv_store(b"b-key", b"2").await.unwrap();
        (a, b)
    });
    let ssd = ssd.power_cycle();
    let unmounted = NandKv::new();
    assert!(!unmounted.mounted());
    common::bo(unmounted.stop(&ssd, ssd.kv_ns_of(b).expect("b is a key-value namespace")));
    run(&ssd, async {
        ssd.kv_select(Some(a));
        let m = dump(&ssd).await;
        assert_eq!(m.len(), 2, "a's keys: {:?}", m.keys().collect::<Vec<_>>());
        assert_eq!(m[&b"small".to_vec()], b"1");
        assert_eq!(m[&b"large".to_vec()], val(7, 9000));
        ssd.kv_select(Some(b));
        assert!(ssd.kv_list(b"").await.unwrap().is_empty(), "b's keys went with the stop");
    });
}
