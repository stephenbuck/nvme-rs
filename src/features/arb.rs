//! Command arbitration across the I/O submission queues (Set Features 01h, CC.AMS).
//!
//! Submitted commands wait in one FIFO per SQ.  When a firmware worker is free the arbiter picks the next SQ to take a
//! command from:
//!
//! * **Round robin** (CC.AMS = 0): the queues take turns, each for up to `2^AB` commands per turn (`AB` = Arbitration
//!   Burst, FID 01h bits 2:0; 7 = no limit, a queue is drained before the next gets a turn).  Queue priorities are
//!   ignored.
//! * **Weighted round robin with urgent priority class** (CC.AMS = 1, advertised in CAP.AMS bit 17): SQs with priority
//!   *urgent* (QPRIO 00b) are served first, strictly, round robin among themselves; the *high*, *medium* and *low*
//!   classes (QPRIO 01b, 10b, 11b) then share what is left in the ratio `HPW+1 : MPW+1 : LPW+1` commands per round
//!   (FID 01h bits 31:24, 23:16, 15:8), round robin with the same burst inside each class.
//!
//! The admin queue is not arbitrated (it has its own task and is always served first).  Per queue order is always FIFO.
//! A controller reset or a change of CC.AMS restarts the arbiter state.  Not modelled: weighted classes that are empty
//! do not donate their unused credits; an empty class simply gives up the rest of its turn.
//!
//! Cargo feature `arb`: everything above.  Without it the queues are served plain round robin, one command per turn, the weighted class,
//! the burst and the dispatch log are absent, CAP.AMS bit 17 is clear and CC.AMS must be 0; Set Features 01h still stores its value
//! (the feature is mandatory) and ignores it.
//!
//! `arb_order` returns the sequence of queue ids commands were taken from (the last 8192 of them) and `arb_served`
//! the per-queue totals, so tests and the host can see what the arbiter did.

use alloc::collections::VecDeque;
#[cfg(feature = "arb")]
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use embassy_sync::signal::Signal;

use crate::config::*;
use crate::fw::Rm;
use crate::system::Ssd;
use crate::types::Sqe;

const NQ: usize = MAX_IO_QUEUES + 1;
#[cfg(feature = "arb")]
const LOG_MAX: usize = 8192;

pub struct Arb {
    q: RefCell<[VecDeque<Sqe>; NQ]>,
    pub(crate) wake: Signal<Rm, ()>,
    /// Commands queued over all queues, so `len` and the empty check of every pop are O(1) rather than a sum over `NQ` queues.
    pending: Cell<usize>,
    /// Per class (0 urgent, 1 high, 2 medium, 3 low; round robin mode uses 0): the queue served last and its burst left.
    #[cfg(feature = "arb")]
    cur: RefCell<[(usize, u32); 4]>,
    /// Weighted classes: the class whose turn it is (1..=3) and its remaining credit.
    #[cfg(feature = "arb")]
    cls: Cell<usize>,
    #[cfg(feature = "arb")]
    credit: Cell<u32>,
    #[cfg(feature = "arb")]
    wrr: Cell<bool>,
    #[cfg(feature = "arb")]
    order: RefCell<VecDeque<u16>>,
    #[cfg(feature = "arb")]
    served: RefCell<[u64; NQ]>,
    /// Plain round robin: the queue served last.
    #[cfg(not(feature = "arb"))]
    last: Cell<usize>,
}

impl core::fmt::Debug for Arb {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Arb").finish_non_exhaustive()
    }
}

impl Arb {
    #[must_use]
    pub fn new() -> Self {
        Arb {
            // reserved up front: an SQ never holds more than its depth, so pushing never allocates
            q: RefCell::new(core::array::from_fn(|_| VecDeque::with_capacity(QUEUE_DEPTH))),
            wake: Signal::new(),
            pending: Cell::new(0),
            #[cfg(feature = "arb")]
            cur: RefCell::new([(0, 0); 4]),
            #[cfg(feature = "arb")]
            cls: Cell::new(3),
            #[cfg(feature = "arb")]
            credit: Cell::new(0),
            #[cfg(feature = "arb")]
            wrr: Cell::new(false),
            #[cfg(feature = "arb")]
            order: RefCell::new(VecDeque::with_capacity(LOG_MAX + 1)),
            #[cfg(feature = "arb")]
            served: RefCell::new([0; NQ]),
            #[cfg(not(feature = "arb"))]
            last: Cell::new(0),
        }
    }

    pub(crate) fn push(&self, qid: u16, sqe: Sqe) {
        self.q.borrow_mut()[qid as usize].push_back(sqe);
        self.pending.set(self.pending.get() + 1);
        self.wake.signal(());
    }

    pub(crate) fn len(&self) -> usize {
        self.pending.get()
    }

    pub(crate) fn restart(&self) {
        #[cfg(feature = "arb")]
        {
            *self.cur.borrow_mut() = [(0, 0); 4];
            self.cls.set(3); // the first weighted turn goes to the high class
            self.credit.set(0);
        }
        #[cfg(not(feature = "arb"))]
        self.last.set(0);
    }

    pub(crate) fn reset(&self) {
        for q in self.q.borrow_mut().iter_mut() {
            q.clear();
        }
        self.pending.set(0);
        self.restart();
        #[cfg(feature = "arb")]
        {
            self.wrr.set(false);
            self.order.borrow_mut().clear();
            *self.served.borrow_mut() = [0; NQ];
        }
    }
}

impl Default for Arb {
    fn default() -> Self {
        Self::new()
    }
}

/// Round robin inside `members` for class state `c`: continue the current queue's burst, else move to the next
/// non-empty member after it.
#[cfg(feature = "arb")]
fn pick_rr(a: &Arb, c: usize, member: impl Fn(usize) -> bool, burst: u32) -> Option<usize> {
    let q = a.q.borrow();
    let mut cur = a.cur.borrow_mut();
    let (last, left) = cur[c];
    if left > 0 && member(last) && !q[last].is_empty() {
        cur[c].1 = left - 1;
        return Some(last);
    }
    let n = NQ;
    for k in 1..=n {
        let cand = (last + k) % n;
        if member(cand) && !q[cand].is_empty() {
            cur[c] = (cand, burst.saturating_sub(1));
            return Some(cand);
        }
    }
    None
}

impl Ssd {
    /// CC.AMS as last written.
    #[cfg(feature = "arb")]
    pub(crate) fn cc_ams(&self) -> u32 {
        (self.regs.cc_value() >> 11) & 7
    }

    /// The next command, chosen by the arbitration mechanism in force (`None`: nothing waiting).
    #[cfg(feature = "arb")]
    pub(crate) fn arb_pop(&self) -> Option<Sqe> {
        let a = &self.nvme.arb;
        if a.len() == 0 {
            return None;
        }
        let wrr = self.cc_ams() == 1;
        if wrr != a.wrr.get() {
            a.wrr.set(wrr);
            a.restart();
        }
        let (arb, ab) = {
            let f = self.nvme.features.borrow();
            (f.arbitration, f.arbitration & 7)
        };
        let burst = if ab == 7 { u32::MAX } else { 1 << ab };
        let qid = if !wrr {
            pick_rr(a, 0, |q| q != 0, burst)?
        } else {
            let class_of = |q: usize| self.nvme.sqs.borrow()[q].prio as usize;
            let in_class = |c: usize| move |q: usize| q != 0 && class_of(q) == c;
            if let Some(q) = pick_rr(a, 0, in_class(0), burst) {
                q
            } else {
                let w = |c: usize| ((arb >> (32 - 8 * c)) & 0xFF) + 1; // HPW 31:24, MPW 23:16, LPW 15:8
                let mut found = None;
                for _ in 0..4 {
                    let c = a.cls.get();
                    if a.credit.get() > 0 {
                        if let Some(q) = pick_rr(a, c, in_class(c), burst) {
                            a.credit.set(a.credit.get() - 1);
                            found = Some(q);
                            break;
                        }
                    }
                    let n = c % 3 + 1;
                    a.cls.set(n);
                    a.credit.set(w(n));
                }
                found?
            }
        };
        let sqe = a.q.borrow_mut()[qid].pop_front()?;
        a.pending.set(a.pending.get() - 1);
        a.served.borrow_mut()[qid] += 1;
        let mut o = a.order.borrow_mut();
        if o.len() == LOG_MAX {
            o.pop_front();
        }
        o.push_back(qid as u16);
        Some(sqe)
    }

    /// Plain round robin, one command per turn (feature `arb` off).
    #[cfg(not(feature = "arb"))]
    pub(crate) fn arb_pop(&self) -> Option<Sqe> {
        let a = &self.nvme.arb;
        let mut q = a.q.borrow_mut();
        for k in 1..=NQ {
            let cand = (a.last.get() + k) % NQ;
            if cand != 0 && !q[cand].is_empty() {
                a.last.set(cand);
                a.pending.set(a.pending.get().saturating_sub(1));
                return q[cand].pop_front();
            }
        }
        None
    }

    /// The second half of a fused pair: the entry right behind the first on queue `qid`, if it is one.
    pub(crate) fn arb_pop_fused_second(&self, qid: u16) -> Option<Sqe> {
        let a = &self.nvme.arb;
        let mut q = a.q.borrow_mut();
        if q[qid as usize].front().is_some_and(|s| s.fuse == 2) {
            #[cfg(feature = "arb")]
            {
                a.served.borrow_mut()[qid as usize] += 1;
            }
            a.pending.set(a.pending.get().saturating_sub(1));
            return q[qid as usize].pop_front();
        }
        None
    }

    /// Wait for the next command to dispatch.
    pub(crate) async fn arb_next(&self) -> Sqe {
        loop {
            if let Some(s) = self.arb_pop() {
                return s;
            }
            self.nvme.arb.wake.wait().await;
        }
    }

    /// Queue ids commands were dispatched from, oldest first (the last 8192).
    #[cfg(feature = "arb")]
    pub fn arb_order(&self) -> Vec<u16> {
        self.nvme.arb.order.borrow().iter().copied().collect()
    }

    /// Commands dispatched per SQ since reset (index = queue id; 0 is unused).
    #[cfg(feature = "arb")]
    pub fn arb_served(&self) -> [u64; NQ] {
        *self.nvme.arb.served.borrow()
    }

    /// Forget the dispatch log (not the counters).
    #[cfg(feature = "arb")]
    pub fn arb_clear_order(&self) {
        self.nvme.arb.order.borrow_mut().clear();
    }
}
