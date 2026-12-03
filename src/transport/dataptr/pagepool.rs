//! A pool of `N` controller DRAM pages handed out as runs of adjacent pages (one page or several), so a buffer of more than a page
//! is contiguous and can be parsed or built in place.  First fit; a task that finds no run free waits and is woken whenever pages go
//! back.  A run is returned when its [`PageRun`] is dropped (also when the future holding it is dropped).
//!
//! Two pools use it: the PRP pool (`PRP_POOL_PAGES`: PRP list pages and staged admin data, see `prp.rs`) and the NVM staging pool
//! (`NVM_STAGE_POOL_PAGES`: the data of running I/O commands, see `controller/fw.rs`).

use core::cell::{Cell, RefCell};
use core::future::poll_fn;
use core::task::Poll;

use embassy_sync::waitqueue::MultiWakerRegistration;

use crate::config::{DEV_DRAM_BASE, PAGE_SIZE};

/// Tasks remembered while waiting (more are all woken at once, then they register again).
const WAITERS: usize = 8;

#[derive(Debug)]
pub struct PagePool<const N: usize> {
    /// Byte offset of page 0 in controller DRAM.
    base: usize,
    used: RefCell<[bool; N]>,
    in_use: Cell<usize>,
    waiters: RefCell<MultiWakerRegistration<WAITERS>>,
    /// Acquires that found no run free and had to wait.
    waits: Cell<u64>,
    /// Most pages in use at once.
    max_in_use: Cell<usize>,
}

impl<const N: usize> PagePool<N> {
    #[must_use]
    pub const fn new(base: usize) -> Self {
        PagePool {
            base,
            used: RefCell::new([false; N]),
            in_use: Cell::new(0),
            waiters: RefCell::new(MultiWakerRegistration::new()),
            waits: Cell::new(0),
            max_in_use: Cell::new(0),
        }
    }

    /// The first free run of `n` pages, marked used.
    fn try_take(&self, n: usize) -> Option<usize> {
        let mut u = self.used.borrow_mut();
        let first = (0..=N.checked_sub(n)?).find(|&f| u[f..f + n].iter().all(|&x| !x))?;
        u[first..first + n].fill(true);
        self.in_use.set(self.in_use.get() + n);
        self.max_in_use.set(self.max_in_use.get().max(self.in_use.get()));
        Some(first)
    }

    /// Take a run of `n` adjacent pages (1..=N), waiting until one is free.
    ///
    /// # Panics
    /// If `n` is 0 or more than the pool.
    pub async fn acquire(&self, n: usize) -> PageRun<'_, N> {
        assert!(n >= 1 && n <= N, "a run of {n} pages from a pool of {N}");
        let mut waited = false;
        let first = poll_fn(|cx| match self.try_take(n) {
            Some(f) => Poll::Ready(f),
            None => {
                if !waited {
                    waited = true;
                    self.waits.set(self.waits.get() + 1);
                }
                self.waiters.borrow_mut().register(cx.waker());
                Poll::Pending
            }
        })
        .await;
        PageRun { pool: self, first, n }
    }

    /// Pages currently free.
    pub fn free_pages(&self) -> usize {
        N - self.in_use.get()
    }
    pub fn waits(&self) -> u64 {
        self.waits.get()
    }
    pub fn max_in_use(&self) -> usize {
        self.max_in_use.get()
    }
}

/// A run of adjacent pool pages on loan; returned to the pool when dropped.
#[derive(Debug)]
pub struct PageRun<'a, const N: usize> {
    pool: &'a PagePool<N>,
    first: usize,
    n: usize,
}

impl<const N: usize> PageRun<'_, N> {
    /// Byte offset of the run in controller DRAM.
    pub(crate) fn dev_off(&self) -> usize {
        self.pool.base + self.first * PAGE_SIZE
    }
    /// Bus address of the run.
    pub(crate) fn dev_addr(&self) -> u64 {
        DEV_DRAM_BASE + self.dev_off() as u64
    }
    /// Length of the run in bytes.
    pub(crate) fn len(&self) -> usize {
        self.n * PAGE_SIZE
    }
}

impl<const N: usize> Drop for PageRun<'_, N> {
    fn drop(&mut self) {
        self.pool.used.borrow_mut()[self.first..self.first + self.n].fill(false);
        self.pool.in_use.set(self.pool.in_use.get() - self.n);
        self.pool.waiters.borrow_mut().wake();
    }
}
