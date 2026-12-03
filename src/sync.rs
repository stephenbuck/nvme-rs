//! A small FIFO async lock.
//!
//! `embassy_sync::mutex::Mutex` keeps a single waker, so several tasks waiting
//! on the same lock wake each other in turn.  The DMA channels are shared by
//! many command workers, so they use this ticket lock instead: waiters are
//! served strictly in arrival order (like the hardware's per-channel queue).
//!
//! Dropping a `lock()` future after it took a ticket but before it got the
//! lock stalls the queue (acceptable here: tasks are only dropped on power loss).

use core::cell::{Cell, RefCell};
use core::future::poll_fn;
use core::task::Poll;

use embassy_sync::waitqueue::MultiWakerRegistration;

#[derive(Debug)]
pub struct FifoLock {
    next: Cell<u32>,
    serving: Cell<u32>,
    wakers: RefCell<MultiWakerRegistration<8>>,
}

impl Default for FifoLock {
    fn default() -> Self {
        Self::new()
    }
}

impl FifoLock {
    #[must_use]
    pub fn new() -> Self {
        Self {
            next: Cell::new(0),
            serving: Cell::new(0),
            wakers: RefCell::new(MultiWakerRegistration::new()),
        }
    }

    /// Wait for our turn; the lock is released when the guard is dropped.
    pub async fn lock(&self) -> FifoGuard<'_> {
        let ticket = self.next.get();
        self.next.set(ticket.wrapping_add(1));
        poll_fn(|cx| {
            if self.serving.get() == ticket {
                Poll::Ready(())
            } else {
                self.wakers.borrow_mut().register(cx.waker());
                Poll::Pending
            }
        })
        .await;
        FifoGuard { lock: self }
    }
}

#[derive(Debug)]
pub struct FifoGuard<'a> {
    lock: &'a FifoLock,
}

impl Drop for FifoGuard<'_> {
    fn drop(&mut self) {
        self.lock.serving.set(self.lock.serving.get().wrapping_add(1));
        self.lock.wakers.borrow_mut().wake();
    }
}
