//! I/O rate limiting (FID CEh): commands per second and KiB per second, per namespace and controller wide.
//!
//! Run:  cargo test --release --features sim --test ratelimit_tests


use embassy_time::Instant;

fn us() -> u64 {
    Instant::now().as_micros()
}
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::ratelimit::*;
use ssd_dma_fw_embassy::{AdminCmd, Op, Ssd, Status, Ticket};

mod common;
use common::run;

fn lim(iops: u32, kib_s: u32, burst_us: u32) -> RateLimit {
    RateLimit { iops, kib_s, burst_us }
}

/// Submit `n` one-block reads of `nsid` at once and wait for all; returns the elapsed virtual time in ns.
async fn burst(ssd: &Ssd, nsid: u32, n: usize, blocks: u32) -> u64 {
    let hb = ssd.host_alloc(4096 * blocks as usize);
    let t0 = us();
    let mut t: Vec<Ticket> = Vec::new();
    for i in 0..n {
        t.push(ssd.submit(Op::Read, i as u64 * blocks as u64, blocks, hb).unwrap());
        let _ = nsid;
    }
    for x in t {
        assert_eq!(ssd.wait(x).await.status, Status::Success);
    }
    (us() - t0) * 1000
}

#[test]
fn no_limit_by_default_and_the_feature_reads_back() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.get_rate_limit(0).await, Ok(RateLimit::default()));
        assert_eq!(ssd.get_rate_limit(1).await, Ok(RateLimit::default()));
        assert!(ssd.set_rate_limit(0, lim(1000, 2048, 500)).await.is_success());
        assert!(ssd.set_rate_limit(1, lim(5, 6, 7)).await.is_success());
        assert_eq!(ssd.get_rate_limit(0).await, Ok(lim(1000, 2048, 500)));
        assert_eq!(ssd.get_rate_limit(NSID_ALL).await, Ok(lim(1000, 2048, 500)), "FFFFFFFFh is the controller wide scope");
        assert_eq!(ssd.get_rate_limit(1).await, Ok(lim(5, 6, 7)));
        // 0 clears
        assert!(ssd.set_rate_limit(1, RateLimit::default()).await.is_success());
        assert_eq!(ssd.get_rate_limit(1).await, Ok(RateLimit::default()));
        // default and capabilities selections
        let c = ssd.admin(AdminCmd { prp1: ssd.admin_host_buf(), ..AdminCmd::get_features(FID_RATE_LIMIT, 1) }).await;
        assert!(c.status.is_success());
        let c = ssd.admin(AdminCmd { prp1: ssd.admin_host_buf(), ..AdminCmd::get_features(FID_RATE_LIMIT, 3) }).await;
        assert_eq!((c.status, c.dw0), (NvmeStatus::SUCCESS, 0b10));
    });
}

#[test]
fn argument_checks() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.set_rate_limit(9, lim(1, 0, 0)).await, NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.get_rate_limit(9).await, Err(NvmeStatus::INVALID_NAMESPACE));
        assert_eq!(ssd.set_rate_limit(0, lim(1, 0, BURST_MAX_US + 1)).await, NvmeStatus::INVALID_FIELD);
        assert!(ssd.set_rate_limit(0, lim(1, 0, BURST_MAX_US)).await.is_success());
        let save = AdminCmd { prp1: ssd.admin_host_buf(), ..AdminCmd::set_features(FID_RATE_LIMIT, 0, true) };
        assert_eq!(ssd.admin(save).await.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        // the reserved dword must be 0
        let buf = ssd.admin_host_buf();
        let mut b = [0u8; 16];
        b[12] = 1;
        ssd.host_copy_in(buf, &b);
        let c = ssd.admin(AdminCmd { prp1: buf, ..AdminCmd::set_features(FID_RATE_LIMIT, 0, false) }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        let c = ssd.admin(AdminCmd::get_features(FID_RATE_LIMIT, 5)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn an_iops_limit_spaces_the_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let free = burst(&ssd, 1, 16, 1).await;
        assert!(free < 2_000_000, "unlimited: {free} ns");
        assert!(ssd.set_rate_limit(0, lim(5000, 0, 0)).await.is_success()); // one command per 200 us
        let slow = burst(&ssd, 1, 16, 1).await;
        assert!(slow >= 15 * 200_000, "16 commands at 5000 IOPS take at least 3 ms: {slow}");
        assert!(slow < 15 * 200_000 + 600_000, "and not much more: {slow}");
        let s = ssd.rate_stats(0);
        assert_eq!(s.admitted, 16);
        assert!(s.delayed >= 14 && s.delay_ns > 0);
    });
}

#[test]
fn a_burst_allowance_lets_the_first_commands_through() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // 5000 IOPS with 2 ms of burst = about 10 commands at once
        assert!(ssd.set_rate_limit(0, lim(5000, 0, 2000)).await.is_success());
        embassy_time::Timer::after_millis(10).await; // let the bucket fill
        let t = burst(&ssd, 1, 24, 1).await;
        let s = ssd.rate_stats(0);
        assert_eq!(s.admitted, 24);
        assert!((12..=14).contains(&s.delayed), "about 24 - 11 commands wait: {}", s.delayed);
        assert!(t >= 13 * 200_000 - 400_000, "{t}");
    });
}

#[test]
fn a_bandwidth_limit_counts_blocks() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_rate_limit(0, lim(0, 4096, 0)).await.is_success()); // 4 MiB/s: a 4 KiB block takes 0.977 ms, a 4-block read 3.906 ms
        let t = burst(&ssd, 1, 3, 4).await; // three 4-block reads: 12 blocks
        assert!(t >= 7_812_500, "the last read is released after two earlier reads' worth of time: {t}");
        assert!(t < 12_000_000, "{t}");
        // commands without a host data transfer cost one command and no bytes
        assert_eq!(ssd.rate_stats(0).admitted, 3);
        let before = ssd.rate_stats(0).admitted;
        assert_eq!(ssd.trim(0, 8).await, Status::Success);
        assert_eq!(ssd.rate_stats(0).admitted, before + 1);
        let t0 = us();
        assert_eq!(ssd.trim(8, 8).await, Status::Success);
        assert!((us() - t0) < 1000, "trim is not held back by the byte limit");
    });
}

#[test]
fn flush_and_admin_commands_are_not_limited() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_rate_limit(0, lim(1, 1, 0)).await.is_success()); // one command per second
        let before = ssd.rate_stats(0).admitted;
        let t0 = us();
        for _ in 0..5 {
            assert_eq!(ssd.flush().await, Status::Success);
            ssd.identify_controller().await.unwrap();
        }
        assert!((us() - t0) / 1000 < 50);
        assert_eq!(ssd.rate_stats(0).admitted, before);
    });
}

#[test]
fn namespaces_have_their_own_limits_and_both_scopes_apply() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        let a = ssd.ns_create(1000).await.unwrap();
        let b = ssd.ns_create(1000).await.unwrap();
        ssd.ns_attach(a).await.unwrap();
        ssd.ns_attach(b).await.unwrap();
        assert!(ssd.set_rate_limit(b, lim(2000, 0, 0)).await.is_success()); // 500 us per command
        let hb = ssd.host_alloc(4096);
        let t_a = {
            let t0 = us();
            for i in 0..8u64 {
                assert_eq!(ssd.execute_ns(Op::Read, a, i, 1, hb).await, Status::Success);
            }
            us() - t0
        };
        let t_b = {
            let t0 = us();
            for i in 0..8u64 {
                assert_eq!(ssd.execute_ns(Op::Read, b, i, 1, hb).await, Status::Success);
            }
            us() - t0
        };
        assert!(t_b >= 7 * 500, "the limited namespace is spaced at 500 us: {t_b}");
        assert!(t_a < t_b, "the other namespace is free: {t_a} vs {t_b}");
        assert_eq!(ssd.rate_stats(a).admitted, 0, "no limit set on a: nothing is counted");
        assert_eq!(ssd.rate_stats(b).admitted, 8);
        // a controller wide limit applies on top
        assert!(ssd.set_rate_limit(0, lim(1000, 0, 0)).await.is_success()); // 1 ms per command, stricter than b's
        let t0 = us();
        for i in 0..5u64 {
            assert_eq!(ssd.execute_ns(Op::Read, b, i, 1, hb).await, Status::Success);
        }
        assert!((us() - t0) >= 4 * 1000);
        assert_eq!(ssd.rate_stats(0).admitted, 5);
        assert_eq!(ssd.rate_stats(b).admitted, 13);
    });
}

#[test]
fn a_reset_clears_every_limit_and_a_new_setting_starts_fresh() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_rate_limit(0, lim(100, 0, 0)).await.is_success()); // 10 ms per command
        let hb = ssd.host_alloc(4096);
        for i in 0..3 {
            assert_eq!(ssd.read(i, 1, hb).await, Status::Success);
        }
        // the debt of those commands is forgotten when the limit is set again
        assert!(ssd.set_rate_limit(0, lim(100, 0, 0)).await.is_success());
        let t0 = us();
        assert_eq!(ssd.read(5, 1, hb).await, Status::Success);
        assert!((us() - t0) / 1000 < 5, "first command after a new setting goes at once");
        ssd.ctrl_disable().await.unwrap();
        let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.get_rate_limit(0).await, Ok(RateLimit::default()));
    });
}
