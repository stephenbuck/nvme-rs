//! Memory footprint probe: which allocations made while building the controller are large, and how much stays live.
//!
//! Run:  cargo test --release --features sim --test memory_probe -- --nocapture
//! It prints, ranked by size, every allocation of at least 4 KiB made by `Ssd::new()` (and by the first commands), with the
//! first frames of this crate that asked for it.  It asserts nothing about the numbers except that the report is not empty.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::{Cell, RefCell};

use nvme_rs::Ssd;

thread_local! {
    static ON: Cell<bool> = const { Cell::new(false) };
    static LIVE: Cell<i64> = const { Cell::new(0) };
    static PEAK: Cell<i64> = const { Cell::new(0) };
    static BIG: RefCell<Vec<(usize, String)>> = const { RefCell::new(Vec::new()) };
}

struct Counting;

fn note(size: usize) {
    let _ = LIVE.try_with(|l| {
        l.set(l.get() + size as i64);
        let _ = PEAK.try_with(|p| p.set(p.get().max(l.get())));
    });
    if size < 4096 {
        return;
    }
    let _ = ON.try_with(|on| {
        if on.get() {
            on.set(false);
            let bt = std::backtrace::Backtrace::force_capture().to_string();
            let who: Vec<String> = bt.lines().filter(|l| l.contains("nvme_rs::") && !l.contains("memory_probe")).map(|l| l.trim().trim_start_matches(|c: char| c.is_ascii_digit() || c == ':').trim().to_string()).take(3).collect();
            let _ = BIG.try_with(|b| b.borrow_mut().push((size, who.join(" <- "))));
            on.set(true);
        }
    });
}

// SAFETY: every method forwards to an allocator that meets `GlobalAlloc`\'s contract and only counts what it returns.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            note(l.size());
            System.alloc(l)
        }
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            note(l.size());
            System.alloc_zeroed(l)
        }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            let _ = LIVE.try_with(|c| c.set(c.get() - l.size() as i64));
            System.dealloc(p, l);
        }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            let _ = LIVE.try_with(|c| c.set(c.get() - l.size() as i64));
            note(n);
            System.realloc(p, l, n)
        }
    }
}

#[global_allocator]
static A: Counting = Counting;

#[test]
fn report_large_allocations() {
    BIG.with(|b| b.borrow_mut().clear());
    let before = LIVE.with(Cell::get);
    ON.with(|o| o.set(true));
    let ssd = Ssd::new();
    ON.with(|o| o.set(false));
    let live = LIVE.with(Cell::get) - before;
    let mut big = BIG.with(|b| b.borrow().clone());
    big.sort_by_key(|b| std::cmp::Reverse(b.0));
    eprintln!("live after Ssd::new(): {} KiB, peak {} KiB", live / 1024, PEAK.with(Cell::get) / 1024);
    let total: usize = big.iter().map(|b| b.0).sum();
    eprintln!("allocations >= 4 KiB: {} totalling {} KiB", big.len(), total / 1024);
    for (sz, who) in big.iter().take(40) {
        eprintln!("{:>8} KiB  {}", sz / 1024, who);
    }
    let rss = |k: &str| std::fs::read_to_string("/proc/self/status").ok().and_then(|t| t.lines().find(|l| l.starts_with(k)).map(ToString::to_string));
    eprintln!("size_of::<Ssd>() = {} bytes; {:?} {:?}", size_of::<Ssd>(), rss("VmRSS"), rss("VmHWM"));
    assert!(!big.is_empty());
    drop(ssd);
}
