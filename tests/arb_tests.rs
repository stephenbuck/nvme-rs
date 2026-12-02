//! Queue arbitration: round robin with burst, weighted round robin with an urgent class.
//!
//! Run:  cargo test --release --features sim --test arb_tests


use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::{Op, Ssd, Status, Ticket};

mod common;
use common::run;

/// Submit `n` one-block reads on each queue in `qs` (nothing is dispatched until the caller awaits), then wait.
async fn burst(ssd: &Ssd, qs: &[u16], n: u32) {
    let v: Vec<(u16, u32)> = qs.iter().map(|&q| (q, n)).collect();
    burst_n(ssd, &v).await
}

/// `(queue, count)` pairs; at most 15 per queue and 31 in all.
async fn burst_n(ssd: &Ssd, qs: &[(u16, u32)]) {
    let hb = ssd.host_alloc(4096);
    let mut t: Vec<Ticket> = Vec::new();
    for &(q, n) in qs {
        for i in 0..n {
            t.push(ssd.submit_on(q, Op::Read, i as u64, 1, hb).unwrap());
        }
    }
    for x in t {
        assert_eq!(ssd.wait(x).await.status, Status::Success);
    }
}

async fn queues(ssd: &Ssd, prios: &[(u16, u8)]) {
    for &(q, p) in prios {
        if ssd.create_io_queue_pair_prio(q, 16, p).await.is_err() {
            // already there (queue 1 exists at boot)
            assert_eq!(q, 1);
        }
    }
}

fn runs(v: &[u16]) -> Vec<(u16, usize)> {
    let mut r: Vec<(u16, usize)> = Vec::new();
    for &q in v {
        match r.last_mut() {
            Some(l) if l.0 == q => l.1 += 1,
            _ => r.push((q, 1)),
        }
    }
    r
}

#[test]
fn round_robin_takes_one_command_from_each_queue_in_turn() {
    let ssd = Ssd::new();
    run(&ssd, async {
        queues(&ssd, &[(2, 0), (3, 0)]).await;
        ssd.arb_clear_order();
        burst(&ssd, &[1, 2, 3], 6).await;
        let o = ssd.arb_order();
        assert_eq!(o.len(), 18);
        for round in o.chunks(3) {
            let mut r = round.to_vec();
            r.sort();
            assert_eq!(r, vec![1, 2, 3], "every queue once per round: {o:?}");
        }
        assert_eq!(ssd.arb_served()[1..4], [6, 6, 6]);
    });
}

#[test]
fn the_arbitration_burst_lets_a_queue_keep_the_turn() {
    let ssd = Ssd::new();
    run(&ssd, async {
        queues(&ssd, &[(2, 0), (3, 0)]).await;
        assert!(ssd.set_feature(FID_ARBITRATION, 2).await.status.is_success()); // AB = 2: 4 per turn
        ssd.arb_clear_order();
        burst(&ssd, &[1, 2, 3], 8).await;
        let r = runs(&ssd.arb_order());
        assert!(r.iter().all(|&(_, n)| n == 4), "bursts of 4: {r:?}");
        assert_eq!(r.len(), 6);
        // AB = 7: a queue is drained before the next is looked at
        assert!(ssd.set_feature(FID_ARBITRATION, 7).await.status.is_success());
        ssd.arb_clear_order();
        burst(&ssd, &[1, 2, 3], 8).await;
        assert!(runs(&ssd.arb_order()).iter().all(|&(_, n)| n == 8));
    });
}

#[test]
fn priorities_are_ignored_in_round_robin() {
    let ssd = Ssd::new();
    run(&ssd, async {
        queues(&ssd, &[(2, 0), (3, 3)]).await; // urgent and low
        ssd.arb_clear_order();
        burst(&ssd, &[2, 3], 6).await;
        assert!(runs(&ssd.arb_order()).iter().all(|&(_, n)| n == 1), "strictly alternating");
    });
}

/// Disable the controller and bring it up again with weighted round robin.
async fn to_wrr(ssd: &Ssd) {
    ssd.ctrl_disable().await.unwrap();
    let asq = ssd.host_alloc(8 * 64);
    let acq = ssd.host_alloc(8 * 16);
    ssd.ctrl_enable_ams(1, 8, asq, acq).await.unwrap();
    assert_eq!((ssd.reg_read32(REG_CC) >> 11) & 7, 1);
}

#[test]
fn weighted_round_robin_serves_classes_in_ratio_and_urgent_first() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_ne!(ssd.reg_read64(REG_CAP) & (1 << 17), 0, "CAP.AMS: WRR with urgent");
        to_wrr(&ssd).await;
        queues(&ssd, &[(1, 1), (2, 2), (3, 3), (4, 0)]).await; // high, medium, low, urgent
        // HPW = 3 (4 per round), MPW = 1 (2), LPW = 0 (1); burst 1
        assert!(ssd.set_feature(FID_ARBITRATION, 3 << 24 | 1 << 16).await.status.is_success());
        ssd.arb_clear_order();
        burst_n(&ssd, &[(1, 8), (2, 4), (3, 2), (4, 4)]).await;
        let o = ssd.arb_order();
        assert_eq!(o.len(), 18);
        // the urgent queue (4) is served strictly first
        assert!(o[..4].iter().all(|&q| q == 4), "{o:?}");
        // then rounds of 4 high, 2 medium, 1 low
        let rest = &o[4..];
        for round in rest.chunks(7).take(2) {
            let c = |q| round.iter().filter(|&&x| x == q).count();
            assert_eq!((c(1), c(2), c(3)), (4, 2, 1), "{round:?}");
        }
    });
}

#[test]
fn an_idle_class_does_not_stall_the_others() {
    let ssd = Ssd::new();
    run(&ssd, async {
        to_wrr(&ssd).await;
        queues(&ssd, &[(1, 1), (2, 3)]).await; // high and low only
        assert!(ssd.set_feature(FID_ARBITRATION, 1 << 24).await.status.is_success()); // HPW = 1
        ssd.arb_clear_order();
        burst(&ssd, &[1, 2], 10).await;
        let o = ssd.arb_order();
        assert_eq!(o.len(), 20);
        assert_eq!(&o[..3], &[1, 1, 2], "two high, then one low: {o:?}");
        // after the high queue runs dry the low one gets everything
        assert!(o[o.len() - 3..].iter().all(|&q| q == 2));
    });
}

#[test]
fn a_reset_goes_back_to_round_robin() {
    let ssd = Ssd::new();
    run(&ssd, async {
        to_wrr(&ssd).await;
        queues(&ssd, &[(1, 1), (2, 0)]).await;
        ssd.ctrl_disable().await.unwrap();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!((ssd.reg_read32(REG_CC) >> 11) & 7, 0);
        queues(&ssd, &[(1, 1), (2, 0)]).await;
        ssd.arb_clear_order();
        burst(&ssd, &[1, 2], 4).await;
        assert!(runs(&ssd.arb_order()).iter().all(|&(_, n)| n == 1), "the urgent queue has no priority in round robin");
    });
}

/// Priority class of queue `q` in the 16 queue layout: 1, 5, 9, 13 urgent; 2, 6, 10, 14 high; 3, 7, 11, 15 medium; 4, 8, 12, 16 low.
fn class_of(q: u16) -> u8 {
    ((q - 1) % 4) as u8
}

#[test]
fn sixteen_queue_pairs_each_have_their_own_priority_class() {
    use ssd_dma_fw_embassy::config::MAX_IO_QUEUES;
    assert_eq!(MAX_IO_QUEUES, 16);
    let ssd = Ssd::new();
    run(&ssd, async {
        to_wrr(&ssd).await;
        let _ = ssd.delete_io_queue_pair(1).await;
        let pairs: Vec<(u16, u16, u8)> = (1..=16u16).map(|q| (q, 16, class_of(q))).collect();
        ssd.create_io_queue_pairs(&pairs).await.unwrap();
        // a 17th does not exist
        assert_eq!(ssd.create_io_queue_pair_prio(17, 16, 0).await.unwrap_err(), NvmeStatus::INVALID_QID);
        let shell = ssd.shell_exec("queues").await;
        assert!(shell.contains("SQ 1: priority urgent") && shell.contains("SQ 16: priority low"), "{shell}");
        // HPW = 3, MPW = 1, LPW = 0, burst 1
        assert!(ssd.set_feature(FID_ARBITRATION, 3 << 24 | 1 << 16).await.status.is_success());
        ssd.arb_clear_order();
        let all: Vec<(u16, u32)> = (1..=16u16).map(|q| (q, 1)).collect();
        burst_n(&ssd, &all).await;
        let o = ssd.arb_order();
        assert_eq!(o.len(), 16);
        let cls: Vec<u8> = o.iter().map(|&q| class_of(q)).collect();
        assert_eq!(&cls[..4], &[0, 0, 0, 0], "the four urgent queues first: {o:?}");
        assert_eq!(&cls[4..8], &[1, 1, 1, 1], "then the high class: {o:?}");
        let first = |c: u8| cls.iter().position(|&x| x == c).unwrap();
        assert!(first(2) < first(3), "medium before low: {o:?}");
        // every queue was served exactly once
        let mut s = o.clone();
        s.sort();
        assert_eq!(s, (1..=16).collect::<Vec<u16>>());
        assert!(ssd.arb_served()[1..].iter().all(|&n| n == 1));
        // and the queues still work one by one with a plain read each
        let hb = ssd.host_alloc(4096);
        for q in 1..=16u16 {
            let t = ssd.submit_on(q, Op::Read, 0, 1, hb).unwrap();
            assert_eq!(ssd.wait(t).await.status, Status::Success);
        }
    });
}

#[test]
fn a_failed_pair_in_a_batch_is_reported_with_its_index() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let _ = ssd.delete_io_queue_pair(1).await;
        let e = ssd.create_io_queue_pairs(&[(1, 16, 0), (2, 16, 1), (2, 16, 2), (3, 16, 3)]).await.unwrap_err();
        assert_eq!(e.0, 2, "queue 2 exists already");
        assert!(ssd.shell_exec("queues").await.contains("SQ 2: priority high"));
    });
}
