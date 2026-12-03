//! The DMA engine's copy backend (`dma_hw::DmaCopy`): every descriptor's bytes go through the installed backend (a board puts an
//! Embassy DMA channel there), an overlapping move within one window is done by the CPU, and refused copies never reach it.
//!
//! Run:  cargo test --release --features sim --test dma_copy_tests

use std::cell::Cell;
use std::rc::Rc;

use nvme_rs::config::*;
use nvme_rs::dma_hw::{BusMemory, CpuCopy, DmaCopy};
use nvme_rs::{sim, Ssd, Status};

/// A memcpy that counts what it moved (stands in for a board's DMA channel).
#[derive(Clone, Default)]
struct Counting {
    calls: Rc<Cell<u64>>,
    bytes: Rc<Cell<u64>>,
}

impl DmaCopy for Counting {
    fn copy(&mut self, src: &[u8], dst: &mut [u8]) {
        assert_eq!(src.len(), dst.len());
        self.calls.set(self.calls.get() + 1);
        self.bytes.set(self.bytes.get() + src.len() as u64);
        dst.copy_from_slice(src);
    }
    fn name(&self) -> &'static str {
        "counting"
    }
}

#[test]
fn the_shell_names_the_backend() {
    let ssd = Ssd::new();
    let out = sim::run(ssd.drive(async { ssd.shell_exec("dma").await.to_string() }));
    assert!(out.contains("backend cpu (memcpy)"), "{out}");
    ssd.dma.set_copier(Box::new(Counting::default()));
    let out = sim::run(ssd.drive(async { ssd.shell_exec("dma").await.to_string() }));
    assert!(out.contains("backend counting"), "{out}");
    struct Unnamed;
    impl DmaCopy for Unnamed {
        fn copy(&mut self, src: &[u8], dst: &mut [u8]) {
            dst.copy_from_slice(src);
        }
    }
    ssd.dma.set_copier(Box::new(Unnamed));
    assert_eq!(ssd.dma.copier_name(), "custom", "a backend that does not name itself");
}

#[test]
fn commands_move_their_data_through_the_installed_backend() {
    let ssd = Ssd::new();
    let c = Counting::default();
    ssd.dma.set_copier(Box::new(c.clone()));
    let wb = ssd.host_alloc(4 * PAGE_SIZE);
    let rb = ssd.host_alloc(4 * PAGE_SIZE);
    ssd.host_fill(wb, 4 * PAGE_SIZE, 0xa5);
    ssd.host_fill(rb, 4 * PAGE_SIZE, 0);
    sim::run(ssd.drive(async {
        assert_eq!(ssd.write(0, 4, wb).await, Status::Success);
        assert_eq!(ssd.read(0, 4, rb).await, Status::Success);
    }));
    let mem = ssd.mem.borrow();
    let off = (rb - HOST_MEM_BASE) as usize;
    assert!(mem.host[off..off + 4 * PAGE_SIZE].iter().all(|&b| b == 0xa5), "the data came back through the backend");
    assert!(c.calls.get() > 0);
    assert_eq!(c.bytes.get(), ssd.dma.stats.borrow().bytes, "every byte the engine moved went through the backend");
    assert!(c.bytes.get() >= 8 * PAGE_SIZE as u64);
}

#[test]
fn an_overlapping_move_is_done_by_the_cpu_and_unmapped_ranges_never_reach_the_backend() {
    let mut m = BusMemory::new();
    let c = Counting::default();
    let mut dma = c.clone();
    for (i, b) in m.host[..64].iter_mut().enumerate() {
        *b = i as u8;
    }
    // disjoint, same window: the backend
    assert!(m.copy(HOST_MEM_BASE, HOST_MEM_BASE + 100, 32, &mut dma));
    assert_eq!(&m.host[100..132], &(0..32u8).collect::<Vec<_>>()[..]);
    assert_eq!(c.calls.get(), 1);
    // overlapping, same window: a memmove on the CPU
    assert!(m.copy(HOST_MEM_BASE, HOST_MEM_BASE + 8, 32, &mut dma));
    assert_eq!(&m.host[8..40], &(0..32u8).collect::<Vec<_>>()[..]);
    assert_eq!(c.calls.get(), 1, "an overlapping move does not go to the backend");
    // host -> controller DRAM: the backend
    assert!(m.copy(HOST_MEM_BASE + 100, DEV_DRAM_BASE, 32, &mut dma));
    assert_eq!(&m.dev[..32], &m.host[100..132]);
    assert_eq!(c.calls.get(), 2);
    // unmapped: a bus error, nothing moved
    assert!(!m.copy(0x10, DEV_DRAM_BASE, 32, &mut dma));
    assert_eq!(c.calls.get(), 2);
    // the default backend is a plain memcpy
    assert!(m.copy(DEV_DRAM_BASE, HOST_MEM_BASE + 200, 32, &mut CpuCopy));
    assert_eq!(&m.host[200..232], &m.dev[..32]);
}
