//! PRP (Physical Region Page) data pointers: the PRP list page pool, the
//! resolved [`PageList`], and the host-side PRP builders.
//!
//! A command describes its host data buffer with two PRP entries (`NVMe` Base
//! Specification, "Physical Region Page Entry and List"; memory page size
//! 4 KiB here):
//!
//! * **PRP1** points at the first data page.  Its offset within the page
//!   (dword aligned) says where the data starts; the first page holds
//!   `4096 - offset` bytes.
//! * **PRP2** is unused if the data fits PRP1's page.  If one more page is
//!   needed it is that page's address (offset 0).  Otherwise it points to a
//!   **PRP list**: an array of 8-byte entries, each pointing at the next data
//!   page (offset 0).  The list runs to the end of the page it sits in; when
//!   more entries are needed than fit, its *last* entry points to the next
//!   list page instead of to data (a chained list).
//!
//! Firmware does not DMA straight from the PRPs.  It first **resolves** them
//! into a [`PageList`] (the ordered host segments of the buffer, adjacent
//! pages coalesced) and then builds DMA descriptor chains from that list.
//! Resolving fetches each list page from host memory into a page of the
//! **PRP page pool** ([`PRP_POOL_PAGES`] pages of controller DRAM shared by all
//! command workers), decodes it, and gives the page back.  A worker holds at
//! most one pool page at a time, so the pool cannot deadlock; when all pages
//! are busy, workers wait in FIFO order (counted in [`PrpStats`]).
//!
//! Commands may also use the *flat* form (`Sqe::prp == false`): `host_addr` is a
//! contiguous buffer and no list is fetched (the original model, a shortcut for
//! hosts with physically contiguous buffers).
//!
//! Errors: a PRP that is not dword aligned (PRP1), a data PRP / chain pointer
//! with a page offset, or a list pointer that is not qword aligned → PRP Offset
//! Invalid (13h); a required PRP that is zero → Invalid Field (02h); a pointer
//! to unmapped memory (list page or data page) → Data Transfer Error (04h).

// Every narrowing cast here is of a value bounded by the page size or by the largest command (`PAGELIST_MAX_SEGS` pages), far below `u32::MAX`
// and `u8::MAX` for the pool index (`PRP_POOL_PAGES` is small); `usize` is at least 32 bits wide.
#![allow(clippy::cast_possible_truncation)]

#[cfg(feature = "host")]
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use embassy_sync::channel::Channel;

use crate::config::{DEV_DRAM_BASE, PAGE_SIZE, PRP_ENTRY_NS, PRP_LIST_SETUP_NS, PRP_POOL_OFF, PRP_POOL_PAGES};
use crate::dma_drv::DMA_CH_H2D;
use crate::dma_hw::{DescChain, DescStatus, DmaDesc};
use crate::fw::Rm;
use crate::nvme::NvmeStatus;
#[cfg(feature = "host")]
use crate::nvme::NSID;
use crate::system::Ssd;
use crate::time::sleep_ns;
use crate::types::{Cqe, HostError, Op, Sqe, Status, Ticket};

const PAGE: u64 = PAGE_SIZE as u64;
/// Size of a PRP entry in bytes.
pub const PRP_ENTRY_SIZE: usize = 8;
/// PRP entries in one full list page (the last may be a chain pointer).
pub const PRP_ENTRIES_PER_PAGE: usize = PAGE_SIZE / PRP_ENTRY_SIZE;

// ---------------------------------------------------------------------------
// PageList
// ---------------------------------------------------------------------------

/// Most host segments one resolved buffer can have.  A buffer that would need more is refused (Invalid Field for PRPs,
/// SGL Descriptor Count Invalid for SGLs); the largest command here (16 blocks) needs 17.
pub const PAGELIST_MAX_SEGS: usize = 32;

/// The resolved host buffer of a command: ordered `(bus address, length)`
/// segments.  Adjacent pages that are contiguous in host memory are merged.
///
/// The segments live in fixed storage inside the value (no heap): the page list is part of the command's context,
/// sized for the largest command, and a buffer that does not fit sets [`overflowed`](Self::overflowed).
#[derive(Clone)]
pub struct PageList {
    segs: [(u64, u32); PAGELIST_MAX_SEGS],
    n: usize,
    total: usize,
    overflow: bool,
}

impl Default for PageList {
    fn default() -> Self {
        Self::new()
    }
}

// `n` is implied by `segs`, so it is not printed.
#[allow(clippy::missing_fields_in_debug)]
impl core::fmt::Debug for PageList {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PageList").field("segs", &self.segments()).field("total", &self.total).field("overflow", &self.overflow).finish()
    }
}

impl PartialEq for PageList {
    fn eq(&self, o: &Self) -> bool {
        self.segments() == o.segments() && self.total == o.total && self.overflow == o.overflow
    }
}

impl Eq for PageList {}

impl PageList {
    #[must_use]
    pub const fn new() -> Self {
        PageList { segs: [(0, 0); PAGELIST_MAX_SEGS], n: 0, total: 0, overflow: false }
    }

    /// Append `len` bytes at `addr`; merges with the previous segment if adjacent.  A segment that does not fit
    /// sets the overflow flag and is not stored.
    pub fn push(&mut self, addr: u64, len: usize) {
        if len == 0 {
            return;
        }
        if self.n > 0 {
            let last = &mut self.segs[self.n - 1];
            if last.0 + u64::from(last.1) == addr {
                last.1 += len as u32;
                self.total += len;
                return;
            }
        }
        if self.n == PAGELIST_MAX_SEGS {
            self.overflow = true;
            return;
        }
        self.segs[self.n] = (addr, len as u32);
        self.n += 1;
        self.total += len;
    }

    /// Total bytes described.
    #[must_use]
    pub fn len(&self) -> usize {
        self.total
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.total == 0
    }

    /// More segments were pushed than [`PAGELIST_MAX_SEGS`].
    #[must_use]
    pub fn overflowed(&self) -> bool {
        self.overflow
    }

    /// The segments in order.
    #[must_use]
    pub fn segments(&self) -> &[(u64, u32)] {
        &self.segs[..self.n]
    }

    /// The host segments covering bytes `off .. off + len` of the buffer.
    pub fn range(&self, off: usize, len: usize) -> impl Iterator<Item = (u64, u32)> + '_ {
        let (mut skip, mut want) = (off, len);
        self.segments().iter().filter_map(move |&(a, l)| {
            let l = l as usize;
            if want == 0 {
                return None;
            }
            if skip >= l {
                skip -= l;
                return None;
            }
            let take = (l - skip).min(want);
            let r = (a + skip as u64, take as u32);
            want -= take;
            skip = 0;
            Some(r)
        })
    }

    /// DMA chain moving buffer bytes `off .. off + len` host -> `dev` (controller DRAM).
    #[must_use]
    pub fn descs_in(&self, off: usize, len: usize, dev: u64) -> DescChain {
        self.descs(off, len, |host, dev_side, l| DmaDesc { src: host, dst: dev + dev_side, len: l, status: DescStatus::Pending })
    }

    /// DMA chain moving `len` bytes at `dev` (controller DRAM) -> buffer bytes `off ..`.
    #[must_use]
    pub fn descs_out(&self, off: usize, len: usize, dev: u64) -> DescChain {
        self.descs(off, len, |host, dev_side, l| DmaDesc { src: dev + dev_side, dst: host, len: l, status: DescStatus::Pending })
    }

    /// One descriptor per host segment of bytes `off .. off + len`; `make(host address, offset on the device side, length)` builds it.
    fn descs(&self, off: usize, len: usize, make: impl Fn(u64, u64, u32) -> DmaDesc) -> DescChain {
        let mut acc = 0u64;
        self.range(off, len)
            .map(|(a, l)| {
                let d = make(a, acc, l);
                acc += u64::from(l);
                d
            })
            .collect()
    }
}

// ---------------------------------------------------------------------------
// Page pool
// ---------------------------------------------------------------------------

/// Counters of the PRP engine.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PrpStats {
    /// Buffers resolved (PRP mode only).
    pub walks: u64,
    /// Walks that failed.
    pub errors: u64,
    /// List pages fetched from the host.
    pub list_fetches: u64,
    /// Chain pointers followed (list page -> next list page).
    pub chain_hops: u64,
    /// PRP entries decoded (data entries + chain pointers).
    pub entries: u64,
    /// Walks that found every pool page busy and had to wait.
    pub pool_waits: u64,
    /// Most pool pages in use at once.
    pub pool_max_in_use: u32,
}

/// Controller state of the PRP engine: the pool and its counters.
pub struct PrpState {
    free: Channel<Rm, u8, PRP_POOL_PAGES>,
    in_use: Cell<usize>,
    stats: RefCell<PrpStats>,
}

impl Default for PrpState {
    fn default() -> Self {
        Self::new()
    }
}

impl PrpState {
    #[must_use]
    pub fn new() -> Self {
        let s = PrpState { free: Channel::new(), in_use: Cell::new(0), stats: RefCell::new(PrpStats::default()) };
        for i in 0..PRP_POOL_PAGES {
            let _ = s.free.try_send(i as u8);
        }
        s
    }

    /// Take a pool page, waiting (FIFO) if all are in use.
    pub(crate) async fn acquire(&self) -> PoolPage<'_> {
        let idx = if let Ok(i) = self.free.try_receive() {
            i
        } else {
            self.stats.borrow_mut().pool_waits += 1;
            self.free.receive().await
        };
        self.in_use.set(self.in_use.get() + 1);
        let mut st = self.stats.borrow_mut();
        st.pool_max_in_use = st.pool_max_in_use.max(self.in_use.get() as u32);
        PoolPage { pool: self, idx }
    }

    /// Pool pages currently free.
    pub fn free_pages(&self) -> usize {
        PRP_POOL_PAGES - self.in_use.get()
    }

    pub fn stats(&self) -> PrpStats {
        *self.stats.borrow()
    }
}

/// A pool page on loan; returned to the pool when dropped.
pub(crate) struct PoolPage<'a> {
    pool: &'a PrpState,
    idx: u8,
}

impl PoolPage<'_> {
    pub(crate) fn dev_off(&self) -> usize {
        PRP_POOL_OFF + self.idx as usize * PAGE_SIZE
    }
    pub(crate) fn dev_addr(&self) -> u64 {
        DEV_DRAM_BASE + self.dev_off() as u64
    }
}

impl Drop for PoolPage<'_> {
    fn drop(&mut self) {
        self.pool.in_use.set(self.pool.in_use.get() - 1);
        let _ = self.pool.free.try_send(self.idx);
    }
}

// ---------------------------------------------------------------------------
// Firmware: resolve PRPs
// ---------------------------------------------------------------------------

/// How a PRP list page with room for `cap` entries holds the `need` data entries still to come: `(data entries, ends in a chain pointer)`.
/// The last entry of a full page points to the next list page instead of to data.
const fn list_split(need: usize, cap: usize) -> (usize, bool) {
    if need <= cap {
        (need, false)
    } else {
        (cap - 1, true)
    }
}

/// A PRP that points at a data page or a next list page: not zero (Invalid Field) and page aligned (PRP Offset Invalid).
const fn check_page_ptr(p: u64) -> Result<(), NvmeStatus> {
    if p == 0 {
        Err(NvmeStatus::INVALID_FIELD)
    } else if p & (PAGE - 1) != 0 {
        Err(NvmeStatus::PRP_OFFSET_INVALID)
    } else {
        Ok(())
    }
}

fn to_status(s: NvmeStatus) -> Status {
    if s == NvmeStatus::DATA_TRANSFER_ERROR {
        Status::DmaError
    } else if s == NvmeStatus::INVALID_FIELD {
        Status::InvalidField
    } else {
        Status::Other(s)
    }
}

impl Ssd {
    /// The page list of a command's data buffer of `len` bytes.
    pub(crate) async fn sqe_pages(&self, sqe: &Sqe, len: usize) -> Result<PageList, Status> {
        #[cfg(feature = "sgl")]
        if sqe.sgl {
            return self.sgl_resolve(crate::sgl::SglDesc::unpack(sqe.host_addr, sqe.prp2), len).await.map_err(to_status);
        }
        if !sqe.prp {
            let mut p = PageList::new();
            p.push(sqe.host_addr, len);
            return Ok(p);
        }
        self.prp_resolve(sqe.host_addr, sqe.prp2, len).await.map_err(to_status)
    }

    /// PRP engine counters.
    pub fn prp_stats(&self) -> PrpStats {
        self.prp.stats()
    }

    /// PRP list pool pages not currently on loan.
    pub fn prp_pool_free(&self) -> usize {
        self.prp.free_pages()
    }

    /// Resolve `prp1` / `prp2` for a transfer of `len` bytes into a [`PageList`],
    /// fetching PRP list pages through the page pool.
    ///
    /// # Errors
    /// PRP Offset Invalid for a misaligned entry, Invalid Field for a required entry that is zero or a buffer of more than [`PAGELIST_MAX_SEGS`]
    /// segments, Data Transfer Error when a list page cannot be fetched.
    pub async fn prp_resolve(&self, prp1: u64, prp2: u64, len: usize) -> Result<PageList, NvmeStatus> {
        self.prp.stats.borrow_mut().walks += 1;
        let r = self.prp_walk(prp1, prp2, len).await;
        if r.is_err() {
            self.prp.stats.borrow_mut().errors += 1;
        }
        r
    }

    async fn prp_walk(&self, prp1: u64, prp2: u64, len: usize) -> Result<PageList, NvmeStatus> {
        let mut out = PageList::new();
        if len == 0 {
            return Ok(out);
        }
        if prp1 == 0 {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        if prp1 & 3 != 0 {
            return Err(NvmeStatus::PRP_OFFSET_INVALID);
        }
        let first = (PAGE - (prp1 & (PAGE - 1))).min(len as u64) as usize;
        out.push(prp1, first);
        let mut rem = len - first;
        if rem == 0 {
            return Ok(out); // PRP2 is not used
        }
        if rem <= PAGE_SIZE {
            check_page_ptr(prp2)?;
            out.push(prp2, rem);
            return Ok(out);
        }
        // PRP2 points to a PRP list.
        if prp2 == 0 {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        if prp2 & 7 != 0 {
            return Err(NvmeStatus::PRP_OFFSET_INVALID);
        }
        let mut lp = prp2;
        loop {
            let cap = ((PAGE - (lp & (PAGE - 1))) as usize) / PRP_ENTRY_SIZE; // entries up to the page end
            let need = rem.div_ceil(PAGE_SIZE);
            let (data, chain) = list_split(need, cap);
            let n = data + usize::from(chain);
            // The list page is fetched into a pool page and decoded in place, one entry at a time: no copy of the
            // entries is made.  The pool page goes back when it is dropped at the end of this iteration.
            let page = self.prp_fetch_list(lp, n).await?;
            {
                let mut st = self.prp.stats.borrow_mut();
                st.list_fetches += 1;
                st.entries += n as u64;
            }
            // One borrow of the memory model for the whole page (nothing awaits while it is held).
            let next = {
                let m = self.mem.borrow();
                let raw = &m.dev[page.dev_off()..page.dev_off() + n * PRP_ENTRY_SIZE];
                // exactly `n` entries: every chunk converts
                let mut ents = raw.chunks_exact(PRP_ENTRY_SIZE).filter_map(|c| <[u8; PRP_ENTRY_SIZE]>::try_from(c).ok()).map(u64::from_le_bytes);
                for e in ents.by_ref().take(data) {
                    check_page_ptr(e)?;
                    let l = rem.min(PAGE_SIZE);
                    out.push(e, l);
                    if out.overflowed() {
                        return Err(NvmeStatus::INVALID_FIELD); // longer than one command may be
                    }
                    rem -= l;
                }
                if !chain {
                    debug_assert_eq!(rem, 0);
                    return Ok(out);
                }
                ents.next().unwrap_or(0)
            };
            drop(page);
            check_page_ptr(next)?;
            self.prp.stats.borrow_mut().chain_hops += 1;
            lp = next;
        }
    }

    /// DMA `n` entries of the PRP list at host address `lp` into a pool page; the caller decodes them in place and
    /// drops the page.  The firmware's decode time is spent here, with the page held.
    async fn prp_fetch_list(&self, lp: u64, n: usize) -> Result<PoolPage<'_>, NvmeStatus> {
        let page = self.prp.acquire().await;
        let d = DmaDesc { src: lp, dst: page.dev_addr(), len: (n * PRP_ENTRY_SIZE) as u32, status: DescStatus::Pending };
        self.dma.transfer(DMA_CH_H2D, &DescChain::one(d)).await.map_err(|_| NvmeStatus::DATA_TRANSFER_ERROR)?;
        sleep_ns(PRP_LIST_SETUP_NS + n as u64 * PRP_ENTRY_NS).await; // firmware decodes the entries
        Ok(page)
    }
}

// ---------------------------------------------------------------------------
// Host side: build PRPs, scattered buffers, submit
// ---------------------------------------------------------------------------

/// A host data buffer described by PRPs, with the memory behind it.
#[derive(Clone, Debug)]
pub struct PrpBuf {
    pub prp1: u64,
    pub prp2: u64,
    /// Byte offset of the data in the first page.
    pub offset: usize,
    /// Data length in bytes.
    pub len: usize,
    /// The data pages, in order.
    pub pages: Vec<u64>,
    /// The PRP list pages, in chain order (empty if PRP2 is a data page or unused).
    pub list_pages: Vec<u64>,
}

impl Ssd {
    /// `n` separate host pages, handed out in *descending* address order so no two
    /// consecutive pages are adjacent (the buffer is truly scattered).
    pub fn host_alloc_pages(&self, n: usize) -> Vec<u64> {
        let base = self.host_alloc(n * PAGE_SIZE);
        (0..n as u64).rev().map(|i| base + i * PAGE).collect()
    }

    /// Build PRP1 / PRP2 (and any list pages in host memory) for a buffer of `len`
    /// bytes starting `offset` bytes into `pages[0]`.  The first list page is
    /// placed `list_offset` bytes into its page (qword aligned; a nonzero offset
    /// leaves room for only `(4096 - list_offset) / 8` entries, which forces the
    /// list to chain).
    ///
    /// # Panics
    /// If `offset` is not dword aligned, `list_offset` not qword aligned, or `pages` is not exactly the number of pages the buffer spans.
    #[cfg(feature = "host")]
    pub fn prp_build_at(&self, pages: &[u64], offset: usize, len: usize, list_offset: usize) -> PrpBuf {
        assert!(offset < PAGE_SIZE && offset % 4 == 0, "PRP1 offset must be dword aligned");
        assert!(list_offset < PAGE_SIZE && list_offset % 8 == 0, "list offset must be qword aligned");
        let npages = (offset + len).div_ceil(PAGE_SIZE).max(1);
        assert_eq!(pages.len(), npages, "need exactly {npages} data pages");
        let mut b = PrpBuf {
            prp1: pages[0] + offset as u64,
            prp2: 0,
            offset,
            len,
            pages: pages.to_vec(),
            list_pages: Vec::new(),
        };
        match npages {
            1 => {}
            2 => b.prp2 = pages[1],
            _ => {
                let mut rest = &pages[1..];
                let mut base = self.host_alloc(PAGE_SIZE) + list_offset as u64;
                b.prp2 = base;
                loop {
                    b.list_pages.push(base);
                    let cap = (PAGE_SIZE - (base as usize & (PAGE_SIZE - 1))) / PRP_ENTRY_SIZE;
                    let (data, chain) = list_split(rest.len(), cap);
                    let next = if chain { self.host_alloc(PAGE_SIZE) } else { 0 };
                    // Entries go straight into host memory, one qword each: no heap buffer and no page-sized stack buffer (which, inlined into
                    // large test futures, overflowed the stack).
                    for (k, p) in rest[..data].iter().copied().chain(chain.then_some(next)).enumerate() {
                        self.host_copy_in(base + (k * PRP_ENTRY_SIZE) as u64, &p.to_le_bytes());
                    }
                    if !chain {
                        break;
                    }
                    rest = &rest[data..];
                    base = next;
                }
            }
        }
        b
    }

    /// [`prp_build_at`](Self::prp_build_at) with the list at the start of its page.
    #[cfg(feature = "host")]
    pub fn prp_build(&self, pages: &[u64], offset: usize, len: usize) -> PrpBuf {
        self.prp_build_at(pages, offset, len, 0)
    }

    /// A scattered host buffer of `len` bytes starting `offset` bytes into its first page.
    #[cfg(feature = "host")]
    pub fn host_prp_buf(&self, len: usize, offset: usize) -> PrpBuf {
        let n = (offset + len).div_ceil(PAGE_SIZE).max(1);
        let pages = self.host_alloc_pages(n);
        self.prp_build(&pages, offset, len)
    }

    /// Scatter `data` into the buffer's pages (CPU view).
    ///
    /// # Panics
    /// If `data` is longer than the buffer.
    #[cfg(feature = "host")]
    pub fn prp_write_data(&self, b: &PrpBuf, data: &[u8]) {
        assert!(data.len() <= b.len);
        let (mut done, mut off) = (0usize, b.offset);
        for &p in &b.pages {
            if done >= data.len() {
                break;
            }
            let n = (PAGE_SIZE - off).min(data.len() - done);
            self.host_copy_in(p + off as u64, &data[done..done + n]);
            done += n;
            off = 0;
        }
    }

    /// Gather the buffer's `len` bytes (CPU view).
    #[cfg(feature = "host")]
    pub fn prp_read_data(&self, b: &PrpBuf) -> Vec<u8> {
        // One allocation for the result; each page is copied straight into it (no temporary vector per page).
        let mut out = vec![0u8; b.len];
        let (mut done, mut off) = (0usize, b.offset);
        for &p in &b.pages {
            if done >= b.len {
                break;
            }
            let n = (PAGE_SIZE - off).min(b.len - done);
            self.host_copy_out_into(p + off as u64, &mut out[done..done + n]);
            done += n;
            off = 0;
        }
        out
    }

    /// Non-blocking submit of a command whose data buffer is given by raw PRP1 / PRP2.
    ///
    /// # Errors
    /// The host-side submission errors (for example a full queue).
    #[allow(clippy::too_many_arguments)]
    pub fn submit_prp(
        &self,
        qid: u16,
        op: Op,
        nsid: u32,
        lba: u64,
        nblocks: u32,
        cdw: [u32; 16],
        prp1: u64,
        prp2: u64,
    ) -> Result<Ticket, HostError> {
        self.submit_sqe(qid, op, nsid, lba, nblocks, prp1, Some(prp2), cdw)
    }

    /// Submit with raw PRPs (retrying while the queue is full) and wait.
    ///
    /// # Errors
    /// Any submission error other than a full queue.
    #[allow(clippy::too_many_arguments)]
    pub async fn execute_prp(
        &self,
        qid: u16,
        op: Op,
        nsid: u32,
        lba: u64,
        nblocks: u32,
        cdw: [u32; 16],
        prp1: u64,
        prp2: u64,
    ) -> Result<Cqe, HostError> {
        loop {
            match self.submit_prp(qid, op, nsid, lba, nblocks, cdw, prp1, prp2) {
                Ok(t) => return Ok(self.wait(t).await),
                Err(HostError::QueueFull) => sleep_ns(1000).await,
                Err(e) => return Err(e),
            }
        }
    }

    #[cfg(feature = "host")]
    /// NVM Write of `nblocks` blocks from a PRP buffer.
    pub async fn write_prp(&self, lba: u64, nblocks: u32, b: &PrpBuf) -> Status {
        match self.execute_prp(1, Op::Write, NSID, lba, nblocks, [0; 16], b.prp1, b.prp2).await {
            Ok(c) => c.status,
            Err(_) => Status::InvalidField,
        }
    }

    #[cfg(feature = "host")]
    /// NVM Read of `nblocks` blocks into a PRP buffer.
    pub async fn read_prp(&self, lba: u64, nblocks: u32, b: &PrpBuf) -> Status {
        match self.execute_prp(1, Op::Read, NSID, lba, nblocks, [0; 16], b.prp1, b.prp2).await {
            Ok(c) => c.status,
            Err(_) => Status::InvalidField,
        }
    }
}
