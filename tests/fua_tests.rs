//! Force Unit Access (CDW12 bit 30): a write with FUA completes only when its data is durable (the journal that maps it is written); a read with
//! FUA reads the media.  With power-fail protection there is nothing to wait for.
//!
//! Run:  cargo test --release --features sim --test fua_tests

use nvme_rs::config::*;
use nvme_rs::fw::CDW12_FUA;
use nvme_rs::{Op, Ssd, Status};

mod common;
use common::run;

const NSID: u32 = 1;

fn fua() -> [u32; 16] {
    let mut c = [0u32; 16];
    c[12] = CDW12_FUA;
    c
}

async fn cmd(ssd: &Ssd, op: Op, lba: u64, n: u32, buf: u64, cdw: [u32; 16]) {
    assert_eq!(ssd.execute_nvm(op, NSID, lba, n, buf, cdw).await, Status::Success);
}

#[test]
fn a_write_with_fua_is_durable_when_it_completes() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x5A);
        cmd(&ssd, Op::Write, 0, 1, hb, [0; 16]).await;
        assert_eq!(ssd.fua_waits(), 0, "a plain write does not wait for the journal");
        cmd(&ssd, Op::Write, 8, 1, hb, fua()).await;
        assert_eq!(ssd.fua_waits(), 1);
    });
    // power goes without a flush or a shutdown: the FUA write is found again
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let rb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.read(8, 1, rb).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rb, PAGE_SIZE), vec![0x5A; PAGE_SIZE]);
    });
}

#[test]
fn write_zeroes_and_copy_honour_fua_too() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x77);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        cmd(&ssd, Op::WriteZeroes, 4, 1, 0, [0; 16]).await;
        assert_eq!(ssd.fua_waits(), 0);
        cmd(&ssd, Op::WriteZeroes, 5, 1, 0, fua()).await;
        assert_eq!(ssd.fua_waits(), 1);
        // Simple Copy: one range of one block, from LBA 0 to LBA 16 / 17
        let mut desc = [0u8; 32];
        desc[16..18].copy_from_slice(&0u16.to_le_bytes());
        let d = ssd.host_alloc(PAGE_SIZE);
        ssd.host_copy_in(d, &desc);
        let mut c = [0u32; 16];
        cmd(&ssd, Op::Copy, 16, 0, d, c).await;
        assert_eq!(ssd.fua_waits(), 1);
        c[12] |= CDW12_FUA;
        cmd(&ssd, Op::Copy, 17, 0, d, c).await;
        assert_eq!(ssd.fua_waits(), 2);
        let rb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.read(17, 1, rb).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rb, PAGE_SIZE), vec![0x77; PAGE_SIZE]);
    });
}

#[test]
fn a_read_with_fua_reads_the_media() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x11);
        assert_eq!(ssd.write(4, 1, hb).await, Status::Success);
        let rb = ssd.host_alloc(PAGE_SIZE);
        cmd(&ssd, Op::Read, 4, 1, rb, fua()).await;
        assert_eq!(ssd.host_copy_out(rb, PAGE_SIZE), vec![0x11; PAGE_SIZE]);
        assert_eq!(ssd.fua_waits(), 0, "a read has nothing to make durable");
    });
}

#[test]
fn with_power_fail_protection_fua_waits_for_nothing() {
    let ssd = Ssd::new();
    ssd.set_plp(true);
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        cmd(&ssd, Op::Write, 0, 1, hb, [0; 16]).await;
        cmd(&ssd, Op::Write, 1, 1, hb, fua()).await;
        assert_eq!(ssd.fua_waits(), 0, "the cache is safe: nothing to wait for");
    });
}

/// Write Zeroes that deallocates (DEAC) honours FUA as the one that programs zeros does: the deallocation survives a power cut.
#[test]
fn write_zeroes_that_deallocates_honours_fua() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x3C);
        assert_eq!(ssd.write(9, 1, hb).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success, "the data is durable before it is deallocated");
        let waits = ssd.fua_waits();
        let mut c = fua();
        c[12] |= nvme_rs::nvmcmd::WZ_DEAC;
        cmd(&ssd, Op::WriteZeroes, 9, 1, 0, c).await;
        assert_eq!(ssd.fua_waits(), waits + 1, "the deallocation is made durable before the command completes");
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let rb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.read(9, 1, rb).await, Status::Success);
        assert_eq!(ssd.host_copy_out(rb, PAGE_SIZE), vec![0; PAGE_SIZE], "the old data does not come back");
    });
}
