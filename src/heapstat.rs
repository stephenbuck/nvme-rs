//! Heap counters for the shell's `heap` command.
//!
//! The firmware allocates at start-up and, as far as the allocation surveys (`tests/alloc_survey_tests.rs`) show, almost never afterwards.  To watch
//! that on a running drive, wrap the global allocator in [`Counting`]:
//!
//! ```ignore
//! #[global_allocator]
//! static A: ssd_dma_fw_embassy::heapstat::Counting<System> = ssd_dma_fw_embassy::heapstat::Counting(System);
//! ```
//!
//! Without it `heap` says that no counting allocator is installed.  The counters are atomics; nothing here allocates.

use core::alloc::{GlobalAlloc, Layout};
// `portable-atomic`: Cortex-M0+ (RP2040) has no compare-and-swap, so `fetch_add` / `fetch_max` come from its critical-section fallback there
// (the board enables `portable-atomic/critical-section`); elsewhere these are the native atomics.
use portable_atomic::{AtomicBool, AtomicUsize, Ordering::Relaxed};

static INSTALLED: AtomicBool = AtomicBool::new(false);
static ALLOCS: AtomicUsize = AtomicUsize::new(0);
static FREES: AtomicUsize = AtomicUsize::new(0);
static LIVE: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);
static MARK: AtomicUsize = AtomicUsize::new(0);

/// What the counters say.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HeapStat {
    /// Allocations and frees so far (a `realloc` counts as one of each).
    pub allocs: usize,
    pub frees: usize,
    /// Bytes allocated now, and the most there have been.
    pub live_bytes: usize,
    pub peak_bytes: usize,
    /// Allocations since [`mark`].
    pub since_mark: usize,
}

/// Is a [`Counting`] allocator in use (has it seen an allocation)?
pub fn installed() -> bool {
    INSTALLED.load(Relaxed)
}

pub fn read() -> HeapStat {
    HeapStat { allocs: ALLOCS.load(Relaxed), frees: FREES.load(Relaxed), live_bytes: LIVE.load(Relaxed), peak_bytes: PEAK.load(Relaxed), since_mark: ALLOCS.load(Relaxed).wrapping_sub(MARK.load(Relaxed)) }
}

/// Start counting "allocations since" from here (the shell's `heap mark`).
pub fn mark() {
    MARK.store(ALLOCS.load(Relaxed), Relaxed);
}

/// Forget the peak: it restarts at the live size (`heap reset`).
pub fn reset_peak() {
    PEAK.store(LIVE.load(Relaxed), Relaxed);
}

fn grew(n: usize) {
    INSTALLED.store(true, Relaxed);
    ALLOCS.fetch_add(1, Relaxed);
    let live = LIVE.fetch_add(n, Relaxed) + n;
    PEAK.fetch_max(live, Relaxed);
}

fn shrank(n: usize) {
    FREES.fetch_add(1, Relaxed);
    LIVE.fetch_sub(n, Relaxed);
}

/// A global allocator that counts what the inner one hands out.
pub struct Counting<A>(pub A);

unsafe impl<A: GlobalAlloc> GlobalAlloc for Counting<A> {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = self.0.alloc(l);
        if !p.is_null() {
            grew(l.size());
        }
        p
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        let p = self.0.alloc_zeroed(l);
        if !p.is_null() {
            grew(l.size());
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        self.0.dealloc(p, l);
        shrank(l.size());
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        let q = self.0.realloc(p, l, n);
        if !q.is_null() {
            shrank(l.size());
            grew(n);
        }
        q
    }
}
