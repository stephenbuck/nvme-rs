//! `NorNand` (src/hw/nor_nand.rs) over a RAM fake of a NOR flash: the FTL on top, remount, wear limits and power cuts at every kind of point.
//! The fake enforces the NOR rules a real part has: programming only clears bits, and a 256 B page is programmed once between erases.
//! Nothing here runs on a real flash part.

#![allow(clippy::needless_range_loop, clippy::explicit_counter_loop)]

mod common;
use common::bo;
use std::cell::{Cell, RefCell};
use std::rc::Rc;

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::ftl::Ftl;
use ssd_dma_fw_embassy::media::Media;
use ssd_dma_fw_embassy::nor_nand::{BlockingNor, NorFail, NorNand, OpenError, NOR_NAND_BYTES};

const PG: usize = 256;
const SEC: usize = 4096;

struct Chip {
    mem: Vec<u8>,
    written: Vec<bool>, // per 256 B page since the last erase
}

#[derive(Clone)]
struct RamNor {
    chip: Rc<RefCell<Chip>>,
    /// operations (write / erase) left before the power cut; None: no cut armed
    cut: Rc<Cell<Option<usize>>>,
    dead: Rc<Cell<bool>>,
    ops: Rc<Cell<usize>>,
}

impl RamNor {
    fn new(bytes: usize) -> Self {
        RamNor {
            chip: Rc::new(RefCell::new(Chip { mem: vec![0xFF; bytes], written: vec![false; bytes / PG] })),
            cut: Rc::new(Cell::new(None)),
            dead: Rc::new(Cell::new(false)),
            ops: Rc::new(Cell::new(0)),
        }
    }
    /// The same bytes with a healthy power supply (what a reboot sees).
    fn reboot(&self) -> Self {
        RamNor { chip: self.chip.clone(), cut: Rc::new(Cell::new(None)), dead: Rc::new(Cell::new(false)), ops: Rc::new(Cell::new(0)) }
    }
    /// Is this operation the one the power cut hits?  (then only half of it happens)
    fn hit(&self) -> Result<bool, NorFail> {
        if self.dead.get() {
            return Err(NorFail);
        }
        self.ops.set(self.ops.get() + 1);
        match self.cut.get() {
            Some(0) => {
                self.dead.set(true);
                Ok(true)
            }
            Some(n) => {
                self.cut.set(Some(n - 1));
                Ok(false)
            }
            None => Ok(false),
        }
    }
}

impl BlockingNor for RamNor {
    fn capacity(&self) -> usize {
        self.chip.borrow().mem.len()
    }
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NorFail> {
        let c = self.chip.borrow();
        buf.copy_from_slice(&c.mem[offset as usize..offset as usize + buf.len()]);
        Ok(())
    }
    fn erase(&mut self, from: u32, to: u32) -> Result<(), NorFail> {
        assert!(from as usize % SEC == 0 && to as usize % SEC == 0, "unaligned erase");
        let cut = self.hit()?;
        let (f, t) = (from as usize, to as usize);
        let t = if cut { f + (t - f) / 2 / SEC * SEC } else { t };
        let mut c = self.chip.borrow_mut();
        c.mem[f..t].fill(0xFF);
        c.written[f / PG..t / PG].fill(false);
        if cut {
            // the sector being erased is left half done
            if t < to as usize {
                c.mem[t..t + SEC / 2].fill(0xFF);
                c.mem[t + SEC / 2..t + SEC].fill(0x00);
            }
            return Err(NorFail);
        }
        Ok(())
    }
    fn write(&mut self, offset: u32, data: &[u8]) -> Result<(), NorFail> {
        assert!(offset as usize % PG == 0 && data.len() % PG == 0, "unaligned program");
        let cut = self.hit()?;
        let o = offset as usize;
        let n = if cut { data.len() / 2 / PG * PG } else { data.len() };
        let mut c = self.chip.borrow_mut();
        for i in 0..n / PG {
            assert!(!c.written[o / PG + i], "page programmed twice at {:#x}", o + i * PG);
            c.written[o / PG + i] = true;
        }
        for i in 0..n {
            c.mem[o + i] &= data[i];
        }
        if cut {
            if n < data.len() {
                // one page torn: first bytes programmed
                c.written[o / PG + n / PG] = true;
                for i in n..n + 100 {
                    c.mem[o + i] &= data[i];
                }
            }
            return Err(NorFail);
        }
        Ok(())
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

fn fresh() -> (RamNor, Ftl<NorNand<RamNor>>) {
    let nor = RamNor::new(NOR_NAND_BYTES + 3 * SEC);
    let drv = NorNand::format(nor.clone(), SEC as u32).unwrap();
    (nor, Ftl::new(drv))
}

fn remount(nor: &RamNor) -> Ftl<NorNand<RamNor>> {
    let mut f = Ftl::new(NorNand::open(nor.reboot(), SEC as u32).unwrap());
    f.rebuild();
    f
}

fn read_epoch(f: &mut Ftl<NorNand<RamNor>>, lba: u32, epochs: &[u32]) -> Option<u32> {
    let mut b = vec![0u8; PAGE_SIZE];
    let (_, r) = bo(f.read(lba, &mut b, 0));
    r.ok()?;
    epochs.iter().copied().find(|&e| b == page(lba, e))
}

#[test]
fn geometry_fits_and_blank_is_reported() {
    let nor = RamNor::new(NOR_NAND_BYTES + SEC);
    assert_eq!(NorNand::open(nor.clone(), SEC as u32).err(), Some(OpenError::Blank));
    assert_eq!(NorNand::open(RamNor::new(NOR_NAND_BYTES - SEC), 0).err(), Some(OpenError::TooSmall));
    assert!(NorNand::format(nor, SEC as u32).is_ok());
}

#[test]
fn write_overwrite_read_and_gc() {
    let (_nor, mut f) = fresh();
    let n = LOGICAL_BLOCKS as u32;
    for lba in 0..n {
        bo(f.write(lba, &page(lba, 1), 0)).unwrap();
    }
    // overwrite a third of the drive twice: forces garbage collection and erases
    for e in 2..4 {
        for lba in (0..n).step_by(3) {
            bo(f.write(lba, &page(lba, e), 0)).unwrap();
        }
    }
    for lba in 0..n {
        let want = if lba % 3 == 0 { 3 } else { 1 };
        assert_eq!(read_epoch(&mut f, lba, &[1, 2, 3]), Some(want), "lba {lba}");
    }
    assert!(Media::nand_stats(&f).block_erases > 0);
}

#[test]
fn remount_keeps_everything() {
    let (nor, mut f) = fresh();
    let n = LOGICAL_BLOCKS as u32;
    for e in 1..3 {
        for lba in 0..n {
            if (lba + e) % 2 == 0 {
                bo(f.write(lba, &page(lba, e), 0)).unwrap();
            }
        }
    }
    let want: Vec<_> = (0..n).map(|l| read_epoch(&mut f, l, &[1, 2])).collect();
    let erases: u32 = (0..TOTAL_BLOCKS).map(|b| f.block_info(b).unwrap().0).sum();
    drop(f);
    let mut g = remount(&nor);
    for lba in 0..n {
        assert_eq!(read_epoch(&mut g, lba, &[1, 2]), want[lba as usize], "lba {lba}");
    }
    assert_eq!((0..TOTAL_BLOCKS).map(|b| g.block_info(b).unwrap().0).sum::<u32>(), erases, "erase counts survive");
    // and the drive keeps working
    bo(g.write(0, &page(0, 9), 0)).unwrap();
    assert_eq!(read_epoch(&mut g, 0, &[9]), Some(9));
}

#[test]
fn endurance_retires_blocks_and_the_marker_survives() {
    let (nor, mut f) = fresh();
    Media::set_endurance(&mut f, 3);
    let n = LOGICAL_BLOCKS as u32;
    let mut e = 1;
    // churn until some block wears out (or the drive reports it is out of space)
    'outer: for _ in 0..60 {
        for lba in 0..n {
            if bo(f.write(lba, &page(lba, e), 0)).is_err() {
                break 'outer;
            }
        }
        e += 1;
    }
    let bad = (0..TOTAL_BLOCKS).filter(|&b| f.block_info(b).unwrap().1).count();
    assert!(bad > 0, "no block wore out");
    drop(f);
    let g = remount(&nor);
    assert_eq!((0..TOTAL_BLOCKS).filter(|&b| g.block_info(b).unwrap().1).count(), bad);
}

/// Cut the power at the k-th flash operation of a write workload; after the reboot every acknowledged write is there (or a newer
/// one of the same lba that was in flight), nothing else changed, and the drive accepts new writes.
#[test]
fn power_cut_at_every_kind_of_point() {
    // count the operations of the workload once
    let n = LOGICAL_BLOCKS as u32;
    let work = |f: &mut Ftl<NorNand<RamNor>>, acked: &mut Vec<u32>, inflight: &mut Option<(u32, u32)>| {
        let mut s = 0x9E37_79B9u32;
        for i in 0..(n * 2) {
            s = s.wrapping_mul(1664525).wrapping_add(1013904223);
            let lba = if i < n { i } else { (s >> 8) % n };
            let ep = 10 + i;
            *inflight = Some((lba, ep));
            if bo(f.write(lba, &page(lba, ep), 0)).is_err() {
                return false;
            }
            acked[lba as usize] = ep;
            *inflight = None;
        }
        true
    };
    let (nor, mut f) = fresh();
    let mut a = vec![0u32; n as usize];
    let mut inf = None;
    nor.ops.set(0);
    assert!(work(&mut f, &mut a, &mut inf));
    let total = nor.ops.get();
    assert!(total > 100);
    drop(f);

    let step = (total / 150).max(1);
    let mut k = 1;
    while k < total {
        let (nor, mut f) = fresh();
        nor.ops.set(0);
        nor.cut.set(Some(k));
        let mut acked = vec![0u32; n as usize];
        let mut inflight = None;
        let finished = work(&mut f, &mut acked, &mut inflight);
        assert!(!finished || nor.dead.get() || k >= total, "cut {k} never hit");
        drop(f);
        let mut g = remount(&nor);
        for lba in 0..n {
            let mut ok = vec![];
            if acked[lba as usize] != 0 {
                ok.push(acked[lba as usize]);
            }
            if let Some((l, e)) = inflight {
                if l == lba {
                    ok.push(e);
                }
            }
            if ok.is_empty() {
                assert!(!Media::is_mapped(&g, lba), "cut {k}: lba {lba} is mapped but was never written");
                continue;
            }
            // an in-flight write that was not acknowledged may or may not have survived; an acknowledged one must have
            if acked[lba as usize] == 0 && !Media::is_mapped(&g, lba) {
                continue; // the in-flight first write of this lba did not survive: allowed
            }
            let got = read_epoch(&mut g, lba, &ok);
            assert!(got.is_some(), "cut {k}: lba {lba} holds none of the allowed epochs {ok:?}");
        }
        // alive again
        bo(g.write(1, &page(1, 7777), 0)).unwrap();
        assert_eq!(read_epoch(&mut g, 1, &[7777]), Some(7777), "cut {k}");
        k += step;
    }
}
