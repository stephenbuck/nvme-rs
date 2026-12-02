//! Force Unit Access (CDW12 bit 30): a write with FUA completes only when its data is on the media; a read with FUA does not come from the write
//! cache.  With power-fail protection the cache is already safe and FUA costs nothing.
//!
//! Run:  cargo test --release --features sim --test fua_tests

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::fw::CDW12_FUA;
use ssd_dma_fw_embassy::time::now_ns;
use ssd_dma_fw_embassy::{Op, Ssd, Status};

mod common;
use common::run;

const NSID: u32 = 1;

fn fua() -> [u32; 16] {
    let mut c = [0u32; 16];
    c[12] = CDW12_FUA;
    c
}

/// Virtual time one command takes.
async fn timed(ssd: &Ssd, op: Op, lba: u64, n: u32, buf: u64, cdw: [u32; 16]) -> u64 {
    let t = now_ns();
    assert_eq!(ssd.execute_nvm(op, NSID, lba, n, buf, cdw).await, Status::Success);
    now_ns() - t
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_write_with_fua_waits_for_the_program() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x5A);
        let plain = timed(&ssd, Op::Write, 0, 1, hb, [0; 16]).await;
        assert_eq!(ssd.fua_waits(), 0);
        let forced = timed(&ssd, Op::Write, 8, 1, hb, fua()).await;
        assert!(plain < T_PROG_NS, "a cached write is acknowledged before the program ends ({plain} ns)");
        assert!(forced >= T_PROG_NS, "a FUA write is acknowledged after it ({forced} ns, tPROG {T_PROG_NS} ns)");
        assert_eq!(ssd.fua_waits(), 1);
        // the data is there
        let rb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.read(8, 1, rb).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rb, PAGE_SIZE), vec![0x5A; PAGE_SIZE]);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn write_zeroes_and_copy_honour_fua_too() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x77);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        ssd.quiesce().await; // let the first program end: only the commands below are measured
        let plain = timed(&ssd, Op::WriteZeroes, 4, 1, 0, [0; 16]).await;
        ssd.quiesce().await;
        let forced = timed(&ssd, Op::WriteZeroes, 5, 1, 0, fua()).await;
        assert!(plain < T_PROG_NS && forced >= T_PROG_NS, "{plain} / {forced}");
        // Simple Copy: one range of one block, from LBA 0 to LBA 16
        let mut desc = [0u8; 32];
        desc[16..18].copy_from_slice(&0u16.to_le_bytes());
        let d = ssd.host_alloc(PAGE_SIZE);
        ssd.host_copy_in(d, &desc);
        let mut c = [0u32; 16];
        c[12] = 0; // one range, format 0
        ssd.quiesce().await;
        let plain = timed(&ssd, Op::Copy, 16, 0, d, c).await;
        ssd.quiesce().await;
        c[12] |= CDW12_FUA;
        let forced = timed(&ssd, Op::Copy, 17, 0, d, c).await;
        assert!(forced >= plain && forced >= T_PROG_NS, "copy: {plain} / {forced}");
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_read_with_fua_skips_the_write_cache() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x11);
        assert_eq!(ssd.write(3, 1, hb).await, Status::Success); // still being programmed: a read is a cache hit
        let rb = ssd.host_alloc(PAGE_SIZE);
        let hit = timed(&ssd, Op::Read, 3, 1, rb, [0; 16]).await;
        assert_eq!(ssd.write(4, 1, hb).await, Status::Success);
        let media = timed(&ssd, Op::Read, 4, 1, rb, fua()).await;
        assert!(media > hit, "cache hit {hit} ns, FUA read {media} ns");
        assert!(media >= T_READ_NS, "the FUA read paid the array read ({media} ns)");
        assert_eq!(ssd.host_copy_out(rb, PAGE_SIZE), vec![0x11; PAGE_SIZE]);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn with_power_fail_protection_fua_costs_nothing() {
    let ssd = Ssd::new();
    ssd.set_plp(true);
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        let plain = timed(&ssd, Op::Write, 0, 1, hb, [0; 16]).await;
        let forced = timed(&ssd, Op::Write, 1, 1, hb, fua()).await;
        assert!(forced < T_PROG_NS, "{forced} ns");
        assert!(forced <= plain + plain / 2 + 1000, "{plain} / {forced}");
        assert_eq!(ssd.fua_waits(), 0, "the cache is safe: nothing to wait for");
    });
}
