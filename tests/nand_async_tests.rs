//! `Cached` (src/hw/nand_async.rs): an asynchronous NAND driver under the asynchronous FTL.  The driver here is the simulated array made to complete
//! only after a few polls (like a controller waiting for its interrupt); nothing here talks to hardware.

mod common;
use common::bo;
use std::cell::Cell;
use std::future::Future;
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Poll};

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::ftl::Ftl;
use ssd_dma_fw_embassy::media::Media;
use ssd_dma_fw_embassy::nand::{Nand, NandStatus, Oob};
use ssd_dma_fw_embassy::nand_async::{AsyncNandDriver, Cached, ReadOutcome};

/// Pending `n` times, then ready (the completion interrupt arrives).
struct Wait(u32, Rc<Cell<u64>>);
impl Future for Wait {
    type Output = ();
    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        if self.0 == 0 {
            Poll::Ready(())
        } else {
            self.0 -= 1;
            self.1.set(self.1.get() + 1);
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    }
}

struct SimAsync {
    nand: Nand,
    polls_per_op: u32,
    pendings: Rc<Cell<u64>>,
}

impl AsyncNandDriver for SimAsync {
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadOutcome {
        Wait(self.polls_per_op, self.pendings.clone()).await;
        let r = self.nand.read(ppn, buf, 0);
        ReadOutcome { status: r.status, corrected_bits: r.corrected_bits }
    }
    async fn program(&mut self, ppn: u32, data: &[u8], oob: Oob) -> NandStatus {
        Wait(self.polls_per_op * 4, self.pendings.clone()).await;
        self.nand.program(ppn, data, oob.lba, oob.seq, 0).1
    }
    async fn erase(&mut self, gb: usize) -> NandStatus {
        Wait(self.polls_per_op * 10, self.pendings.clone()).await;
        self.nand.erase(gb, 0).1
    }
    async fn read_oob(&mut self, ppn: u32) -> Option<Oob> {
        let o = *self.nand.oob(ppn);
        o.programmed.then_some(o)
    }
    async fn block_state(&mut self, gb: usize) -> (bool, u32) {
        (self.nand.is_bad(gb), self.nand.pe_cycles(gb))
    }
    fn set_endurance(&mut self, pe: u32) {
        self.nand.set_endurance(pe);
    }
}

fn page(lba: u32, epoch: u32) -> Vec<u8> {
    let mut x = lba.wrapping_mul(2654435761).wrapping_add(epoch.wrapping_mul(40503)).wrapping_add(1);
    (0..PAGE_SIZE)
        .map(|_| {
            x = x.wrapping_mul(1664525).wrapping_add(1013904223);
            (x >> 24) as u8
        })
        .collect()
}

fn drive() -> Ftl<Cached<SimAsync>> {
    Ftl::new(bo(Cached::attach(SimAsync { nand: Nand::new(0xC0FFEE, INITIAL_BAD_BLOCKS), polls_per_op: 3, pendings: Rc::new(Cell::new(0)) })))
}

#[test]
fn ftl_over_an_async_driver_matches_the_data_and_counts_the_stall() {
    let mut f = drive();
    let n = LOGICAL_BLOCKS as u32;
    for lba in 0..n {
        bo(f.write(lba, &page(lba, 1), 0)).unwrap();
    }
    for lba in (0..n).step_by(2) {
        bo(f.write(lba, &page(lba, 2), 0)).unwrap(); // overwrites: garbage collection and erases run through the driver
    }
    let mut b = vec![0u8; PAGE_SIZE];
    for lba in 0..n {
        let (_, r) = bo(f.read(lba, &mut b, 0));
        r.unwrap();
        assert_eq!(b, page(lba, if lba % 2 == 0 { 2 } else { 1 }), "lba {lba}");
        bo(Media::peek(&mut f, lba, &mut b));
        assert_eq!(b, page(lba, if lba % 2 == 0 { 2 } else { 1 }), "peek {lba}");
    }
    let st = Media::nand_stats(&f);
    assert!(st.page_progs >= n as u64 + (n as u64).div_ceil(2) && st.block_erases > 0);
}

#[test]
fn remount_through_attach() {
    let mut f = drive();
    let n = LOGICAL_BLOCKS as u32;
    for lba in 0..n {
        bo(f.write(lba, &page(lba, 5), 0)).unwrap();
    }
    let erases = Media::nand_stats(&f).block_erases;
    let drv = f.into_nand().into_driver();
    let mut g = Ftl::new(bo(Cached::attach(drv))); // the cache is rebuilt from the medium
    g.rebuild();
    let mut b = vec![0u8; PAGE_SIZE];
    for lba in 0..n {
        let (_, r) = bo(g.read(lba, &mut b, 0));
        r.unwrap();
        assert_eq!(b, page(lba, 5), "lba {lba}");
    }
    let _ = erases;
    bo(g.write(0, &page(0, 6), 0)).unwrap();
}

#[test]
fn polls_are_counted() {
    use ssd_dma_fw_embassy::nand_driver::NandDriver;
    let pendings = Rc::new(Cell::new(0));
    let mut nb = bo(Cached::attach(SimAsync { nand: Nand::new(1, 0), polls_per_op: 2, pendings: pendings.clone() }));
    let before = pendings.get();
    let (_, st) = bo(nb.program(0, &page(0, 0), 0, 1, 0));
    assert_eq!(st, NandStatus::Ok);
    assert_eq!(pendings.get() - before, 8, "4 x 2 pending polls for a program");
    assert!(nb.oob(0).programmed && nb.next_page(0) == 1);
}
