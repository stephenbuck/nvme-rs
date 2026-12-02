//! Write atomicity: Identify AWUN / AWUPF / NAWUN, and the Write Atomicity Normal feature (FID 0Ah).
//!
//! Run:  cargo test --release --features sim --test atomicity_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{Op, Ssd, Status};

const N: u32 = 8;

mod common;
use common::run;

/// Block `i` of the buffer holds byte `base + i`.
fn pattern(ssd: &Ssd, buf: u64, n: u32, byte: u8) {
    for i in 0..n {
        ssd.host_fill(buf + i as u64 * PAGE_SIZE as u64, PAGE_SIZE, byte);
    }
}

/// How many of the `n` blocks at `lba` hold `byte`.
async fn count(ssd: &Ssd, lba: u64, n: u32, byte: u8, hb: u64) -> u32 {
    assert_eq!(ssd.read(lba, n, hb).await, Status::Success);
    (0..n).filter(|&i| ssd.host_copy_out(hb + i as u64 * PAGE_SIZE as u64, 1)[0] == byte).count() as u32
}

#[test]
fn identify_reports_the_atomic_write_units() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let id = ssd.identify_controller().await.unwrap();
            assert_eq!(id.awun as usize, AWUN_BLOCKS - 1, "{v:?}");
            assert_eq!(id.awupf as usize, AWUPF_BLOCKS - 1);
            assert_eq!(id.acwu as usize, MAX_XFER_BLOCKS - 1, "fused Compare and Write is atomic over a whole command");
            assert!(id.awupf <= id.awun);
            // the normal unit covers a whole command
            assert!(std::hint::black_box(AWUN_BLOCKS) >= MAX_XFER_BLOCKS);
            let ns = ssd.identify_namespace(1).await.unwrap();
            assert_ne!(ns.nsfeat & 2, 0, "NAWUN / NAWUPF valid");
            assert_eq!((ns.nawun, ns.nawupf, ns.nacwu), (id.awun, id.awupf, id.acwu));
        });
    }
}

#[test]
fn write_atomicity_feature_get_set() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.get_feature(FID_WRITE_ATOMICITY).await.dw0, 0, "normal atomicity is on by default");
        assert!(ssd.set_write_atomicity_normal(true).await.is_success());
        assert_eq!(ssd.get_feature(FID_WRITE_ATOMICITY).await.dw0, 1);
        assert_eq!(ssd.admin(AdminCmd::get_features(FID_WRITE_ATOMICITY, 1)).await.dw0, 0, "default");
        assert!(ssd.set_feature(FID_WRITE_ATOMICITY, 0xFFFF_FFFE).await.status.is_success());
        assert_eq!(ssd.get_feature(FID_WRITE_ATOMICITY).await.dw0, 0, "only DN is defined");
        let c = ssd.admin(AdminCmd::set_features(FID_WRITE_ATOMICITY, 1, true)).await;
        assert!(c.status.is_success(), "saveable now (see persist_tests)");
    });
}

/// Another command reading while the write is stored sees all of it or none of it.
#[test]
fn concurrent_reads_never_see_a_torn_write_when_atomic() {
    torn_reads(false, |torn, clean| {
        assert_eq!(torn, 0, "a read saw part of a write");
        assert!(clean > 5);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn concurrent_reads_can_see_a_torn_write_when_disabled() {
    torn_reads(true, |torn, _| assert!(torn > 0, "with DN = 1 a reader should see a partly stored write"));
}

fn torn_reads(dn: bool, check: impl Fn(u32, u32)) {
    let ssd = Ssd::new();
    let (wb, rb) = (ssd.host_alloc(N as usize * PAGE_SIZE), ssd.host_alloc(N as usize * PAGE_SIZE));
    let (mut torn, mut clean) = (0, 0);
    run(&ssd, async {
        assert!(ssd.set_write_atomicity_normal(dn).await.is_success());
        pattern(&ssd, wb, N, 0xAA);
        assert_eq!(ssd.write(100, N, wb).await, Status::Success);
        pattern(&ssd, wb, N, 0xBB);
        let t = ssd.submit(Op::Write, 100, N, wb).unwrap();
        for _ in 0..40 {
            let b = count(&ssd, 100, N, 0xBB, rb).await;
            if b == 0 || b == N {
                clean += 1;
            } else {
                torn += 1;
            }
            embassy_time::Timer::after_micros(7).await;
        }
        assert_eq!(ssd.wait(t).await.status, Status::Success);
        assert_eq!(count(&ssd, 100, N, 0xBB, rb).await, N, "the whole write lands");
    });
    check(torn, clean);
}

/// Power lost in the middle of the write: all or nothing when atomic, a mix is possible with DN = 1.
fn cut_at(dn: bool, delay_us: u64) -> u32 {
    let ssd = Ssd::new();
    let wb = ssd.host_alloc(N as usize * PAGE_SIZE);
    run(&ssd, async {
        assert!(ssd.set_write_atomicity_normal(dn).await.is_success());
        pattern(&ssd, wb, N, 0xAA);
        assert_eq!(ssd.write(200, N, wb).await, Status::Success);
        ssd.quiesce().await;
        embassy_time::Timer::after_millis(5).await;
        pattern(&ssd, wb, N, 0xBB);
        let _t = ssd.submit(Op::Write, 200, N, wb).unwrap();
        embassy_time::Timer::after_micros(delay_us).await; // ... and the power goes
    });
    let ssd = ssd.power_cycle();
    let rb = ssd.host_alloc(N as usize * PAGE_SIZE);
    run(&ssd, async { count(&ssd, 200, N, 0xBB, rb).await })
}

#[test]
fn power_loss_leaves_all_or_nothing_when_atomic() {
    let mut seen = std::collections::BTreeSet::new();
    for d in (0..2000).step_by(25) {
        let new = cut_at(false, d);
        assert!(new == 0 || new == N, "cut at {d} us left {new} of {N} blocks new");
        seen.insert(new);
    }
    assert_eq!(seen.len(), 2, "the sweep covers before and after the commit: {seen:?}");
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn power_loss_can_tear_a_write_when_disabled() {
    let mut seen = std::collections::BTreeSet::new();
    for d in (0..2000).step_by(10) {
        seen.insert(cut_at(true, d));
    }
    assert!(seen.iter().any(|&k| k > 0 && k < N), "no torn result in {seen:?}");
    assert!(seen.contains(&0) && seen.contains(&N));
}

#[test]
fn single_blocks_are_never_torn() {
    // AWUPF is one block: a one block write is whole even with DN = 1
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        assert!(ssd.set_write_atomicity_normal(true).await.is_success());
        ssd.host_fill(hb, PAGE_SIZE, 0x5A);
        assert_eq!(ssd.write(7, 1, hb).await, Status::Success);
        assert_eq!(count(&ssd, 7, 1, 0x5A, hb).await, 1);
    });
}
