//! The key-value store's log on flash.
//!
//! The index (`KvStore`) is RAM; the values, and what makes the store persistent, are a **record log** kept in `KV_LOG_PAGES` hidden LBAs of the FTL
//! (`LOGICAL_BLOCKS ..FTL_LBAS`, never reachable by a host command).  Every Store, Delete and feature change appends a record and the command
//! completes when the page(s) holding it are programmed (write-through: there is no volatile KV write cache, so nothing needs power-loss
//! protection).  Each key's slot holds the byte position of its value in the record stream, and a Retrieve reads the value from the log pages
//! ([`Ssd::kv_read_value`]).  At power-up the log is replayed to rebuild the index (`kv_mount`, once, before the first KV command or Identify of
//! the namespace): only keys, lengths and positions; the values stay on the flash.
//!
//! **Pages.** The log is a ring of `KV_LOG_PAGES` pages; page number (sequence) `s` lives in ring slot `s % KV_LOG_PAGES`, i.e. LBA
//! `LOGICAL_BLOCKS + s % KV_LOG_PAGES`.  A page is `KV_LOG_HDR` header bytes (magic, CRC-32C over the rest, `seq`, `start`, `snap_from`, `used`) and
//! `KV_LOG_PAYLOAD` bytes of the record stream.  Records straddle page boundaries.  The page being filled is rewritten (same LBA, a new physical page
//! in the FTL) every time a record is appended, with a larger `used`; the FTL's page write is atomic, so a power cut leaves the previous version.
//!
//! **Records:** `tag u8, klen u8, vlen u32, key, value`: PUT (1), DEL (2, no value), CFG (3, one value byte: the EDNEK bit).
//!
//! **Compaction.** `start` is the oldest page a mount must replay.  When the log is nearly full the live store is written again as a *snapshot*
//! (CFG, then every key in order, each value read from its old log pages) beginning on a fresh page `K`; the slots point at the new copies once
//! the snapshot is committed (the positions follow from the snapshot's layout).  While the snapshot is being written its pages carry `snap_from = K` and the *old*
//! `start`; the page that completes it carries `start = K` and no `snap_from` and so commits it in one page write.  A mount that finds the newest page
//! marked `snap_from = K` knows the snapshot was cut short and replays only the pages before `K`.  Afterwards the ring slots of the old pages are
//! trimmed so the FTL does not keep (or garbage-collect) them.  Format NVM of the KV namespace and Sanitize write an empty snapshot.
//!
//! **Mount.** Scan the ring for the valid page of highest sequence (`M`); take `start` (and `snap_from`) from it; replay pages `start..` while they
//! are valid and in sequence; stop at the first record that is incomplete or malformed.  That position is where appending resumes; pages beyond it that
//! are still valid (an aborted snapshot, the tail of a record whose first page was lost) are trimmed so a later mount cannot mistake them for newer.
//!
//! A write error in the middle of the log marks the store failed (`KvState::failed`): later writes get `KV_UNRECOVERED_ERROR` until the next power
//! cycle remounts from what is on the flash.

// The log state and the store are RefCells held across the flash awaits on purpose: every writer and the mount hold `Log::lock`, so no other
// task borrows them mutably meanwhile (readers only take shared borrows of the store).
#![allow(clippy::await_holding_refcell_ref)]

use alloc::boxed::Box;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::ftl::FtlError;
use crate::media::Media;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_until_ns};
use crate::util::crc::crc32c;

use super::KvStore;

const MAGIC: u32 = 0x4B56_4C47; // "KVLG"
pub(super) const NONE: u64 = u64::MAX;
const N: u64 = KV_LOG_PAGES as u64;

pub(super) const R_PUT: u8 = 1;
pub(super) const R_DEL: u8 = 2;
pub(super) const R_CFG: u8 = 3;
pub(super) const REC_HDR: usize = 6;

/// What the last mount found (the shell's `kv` command and the tests).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct KvMountStats {
    /// Ring pages read (the scan plus the replay).
    pub pages_read: u32,
    /// Pages the replay applied.
    pub pages_replayed: u32,
    /// Records the replay applied.
    pub records: u32,
    /// The replay stopped at a page that was missing or invalid, or at a half-written record.
    pub truncated: bool,
    /// The newest page belonged to a snapshot that was never completed; it was ignored.
    pub aborted_snapshot: bool,
    /// Stale pages trimmed after the replay.
    pub pages_trimmed: u32,
    /// Virtual time the mount took.
    pub ns: u64,
}

/// The log's write position and staging pages (allocated once).
pub(super) struct LogState {
    /// Oldest page a mount must replay (as written into the headers).
    pub start: u64,
    /// Sequence of the page being filled.
    pub head: u64,
    /// Payload bytes of `head` filled so far.
    pub fill: usize,
    /// First page of the snapshot being written, or `NONE`.
    pub snap_from: u64,
    /// The head page (header + payload).
    pub page: Box<[u8]>,
    /// Read buffer for mount.
    pub rd: Box<[u8]>,
    pub stats: KvMountStats,
    /// When the programs of the current command are issued, and when the last of them completes.
    pub t_issue: u64,
    pub t_done: u64,
}

impl LogState {
    pub fn new() -> Self {
        LogState {
            start: 0,
            head: 0,
            fill: 0,
            snap_from: NONE,
            page: alloc::vec![0u8; PAGE_SIZE].into_boxed_slice(),
            rd: alloc::vec![0u8; PAGE_SIZE].into_boxed_slice(),
            stats: KvMountStats::default(),
            t_issue: 0,
            t_done: 0,
        }
    }
    pub fn pages_in_use(&self) -> u64 {
        self.head - self.start + 1
    }
}

/// A piece of a record: bytes in hand, or a range of the worker's staging buffer.
pub(super) enum Part<'a> {
    B(&'a [u8]),
    M(usize, usize),
}

fn lba(seq: u64) -> u32 {
    (LOGICAL_BLOCKS as u64 + seq % N) as u32
}

fn le32(b: &[u8], o: usize) -> u32 {
    crate::util::bytes::get_u32(&b, o)
}
fn le64(b: &[u8], o: usize) -> u64 {
    crate::util::bytes::get_u64(&b, o)
}

#[derive(Clone, Copy)]
struct Hdr {
    seq: u64,
    start: u64,
    snap_from: u64,
    used: usize,
}

fn parse_hdr(p: &[u8]) -> Option<Hdr> {
    if le32(p, 0) != MAGIC || le32(p, 4) != crc32c(&p[8..PAGE_SIZE]) {
        return None;
    }
    let used = le32(p, 32) as usize;
    (used <= KV_LOG_PAYLOAD).then(|| Hdr { seq: le64(p, 8), start: le64(p, 16), snap_from: le64(p, 24), used })
}

/// The record header bytes.
pub(super) fn rec_hdr(tag: u8, klen: usize, vlen: usize) -> [u8; REC_HDR] {
    let v = (vlen as u32).to_le_bytes();
    [tag, klen as u8, v[0], v[1], v[2], v[3]]
}

pub(super) fn rec_pages(bytes: usize) -> usize {
    bytes.div_ceil(KV_LOG_PAYLOAD) + 1
}

/// The log's state beside the store (in `KvState`).
pub(super) struct Log {
    pub st: RefCell<LogState>,
    pub lock: crate::sync::FifoLock,
    pub mounted: Cell<bool>,
    pub failed: Cell<bool>,
}

impl Log {
    pub fn new() -> Self {
        Log { st: RefCell::new(LogState::new()), lock: crate::sync::FifoLock::new(), mounted: Cell::new(false), failed: Cell::new(false) }
    }
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// Replay
// ---------------------------------------------------------------------------------------------------------------------------------------

/// Streaming parser of the record stream; applies each complete record to the store.
struct Replay<'a> {
    store: &'a mut KvStore,
    ednek: bool,
    state: u8, // 0 header, 1 key, 2 value
    hdr: [u8; REC_HDR],
    hn: usize,
    tag: u8,
    klen: usize,
    vlen: usize,
    key: [u8; KV_MAX_KEY_LEN],
    kn: usize,
    vn: usize,
    /// Stream position of the value being replayed.
    vpos: u64,
    /// Sequence of the page being fed.
    seq: u64,
    cfg: u8,
    records: u32,
    bad: bool,
}

impl<'a> Replay<'a> {
    fn new(store: &'a mut KvStore) -> Self {
        Replay { store, ednek: false, state: 0, hdr: [0; REC_HDR], hn: 0, tag: 0, klen: 0, vlen: 0, key: [0; KV_MAX_KEY_LEN], kn: 0, vn: 0, vpos: 0, seq: 0, cfg: 0, records: 0, bad: false }
    }

    /// The header is complete: check it and get ready for the key.  `false` = malformed.
    fn begin(&mut self) -> bool {
        self.tag = self.hdr[0];
        self.klen = self.hdr[1] as usize;
        self.vlen = u32::from_le_bytes([self.hdr[2], self.hdr[3], self.hdr[4], self.hdr[5]]) as usize;
        let ok = match self.tag {
            R_PUT => self.klen >= 1 && self.klen <= KV_MAX_KEY_LEN && self.vlen <= KV_MAX_VALUE,
            R_DEL => self.klen >= 1 && self.klen <= KV_MAX_KEY_LEN && self.vlen == 0,
            R_CFG => self.klen == 0 && self.vlen == 1,
            _ => false,
        };
        if !ok {
            return false;
        }
        self.kn = 0;
        self.vn = 0;
        self.state = 1;
        true
    }

    /// Apply the finished record.  `false` = it cannot be applied (the log is damaged).
    fn finish(&mut self) -> bool {
        let key = &self.key[..self.klen];
        match self.tag {
            R_PUT => {
                if self.store.find(key).is_err() && self.store.n >= KV_MAX_KEYS {
                    return false;
                }
                self.store.commit(key, self.vpos, self.vlen);
            }
            R_DEL => {
                if let Ok(i) = self.store.find(key) {
                    self.store.remove(i);
                }
            }
            _ => self.ednek = self.cfg & 1 != 0,
        }
        self.records += 1;
        self.state = 0;
        self.hn = 0;
        true
    }

    /// The key is complete: the value starts at offset `pos` of the page being fed (pages before the last are full, so at its end this is the
    /// start of the next page).
    fn to_value(&mut self, pos: usize) {
        self.state = 2;
        self.vpos = self.seq * KV_LOG_PAYLOAD as u64 + pos as u64;
    }

    /// Feed the payload of page `seq`; returns the offset just after the last record completed in it (`None`: none did).  Sets `bad` on a
    /// malformed record.
    fn feed(&mut self, seq: u64, b: &[u8]) -> Option<usize> {
        self.seq = seq;
        let (mut pos, mut last) = (0usize, None);
        while pos < b.len() {
            match self.state {
                0 => {
                    let n = (REC_HDR - self.hn).min(b.len() - pos);
                    self.hdr[self.hn..self.hn + n].copy_from_slice(&b[pos..pos + n]);
                    self.hn += n;
                    pos += n;
                    if self.hn == REC_HDR && !self.begin() {
                        self.bad = true;
                        return last;
                    }
                }
                1 => {
                    let n = (self.klen - self.kn).min(b.len() - pos);
                    self.key[self.kn..self.kn + n].copy_from_slice(&b[pos..pos + n]);
                    self.kn += n;
                    pos += n;
                    if self.kn == self.klen {
                        self.to_value(pos);
                    }
                }
                _ => {
                    // a value stays on the flash: only its position matters (the CFG byte is read)
                    let n = (self.vlen - self.vn).min(b.len() - pos);
                    if self.tag != R_PUT && n > 0 {
                        self.cfg = b[pos];
                    }
                    self.vn += n;
                    pos += n;
                }
            }
            // a record with no key or no value left is complete as soon as its header (key) is in
            if self.state == 1 && self.kn == self.klen {
                self.to_value(pos);
            }
            if self.state == 2 && self.vn == self.vlen {
                if !self.finish() {
                    self.bad = true;
                    return last;
                }
                last = Some(pos);
            }
        }
        last
    }
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// The controller side
// ---------------------------------------------------------------------------------------------------------------------------------------

impl Ssd {
    /// Replay the log into RAM (once).  Idempotent; concurrent callers wait for the first.
    pub(crate) async fn kv_mount(&self) {
        let kv = &self.nvme.kv;
        if kv.log.mounted.get() {
            return;
        }
        let _g = kv.log.lock.lock().await;
        if kv.log.mounted.get() {
            return;
        }
        let t0 = now_ns();
        let mut m = self.ftl.lock().await;
        let mut st = kv.log.st.borrow_mut();
        let mut ms = KvMountStats::default();
        let mut t = t0;

        // 1. newest valid page
        let mut best: Option<Hdr> = None;
        for pos in 0..N {
            let l = (LOGICAL_BLOCKS as u64 + pos) as u32;
            if !m.is_mapped(l) {
                continue;
            }
            let (d, r) = m.read(l, &mut st.rd, t).await;
            t = t.max(d);
            ms.pages_read += 1;
            if r.is_err() {
                continue;
            }
            if let Some(h) = parse_hdr(&st.rd) {
                if h.seq % N == pos && best.map_or(true, |b| h.seq > b.seq) {
                    best = Some(h);
                }
            }
        }

        // 2. replay
        let (mut head, mut fill, mut start) = (0u64, 0usize, 0u64);
        let mut top = 0u64; // newest page seen
        {
            let mut store = kv.store.borrow_mut();
            store.reset();
            let mut ednek = false;
            if let Some(b) = best {
                top = b.seq;
                start = b.start;
                let end = if b.snap_from != NONE {
                    ms.aborted_snapshot = true;
                    b.snap_from
                } else {
                    b.seq + 1
                };
                let mut rp = Replay::new(&mut store);
                head = start;
                let mut s = start;
                'pages: while s < end {
                    let l = lba(s);
                    let (d, r) = m.read(l, &mut st.rd, t).await;
                    t = t.max(d);
                    ms.pages_read += 1;
                    let h = match (r, parse_hdr(&st.rd)) {
                        (Ok(()), Some(h)) if h.seq == s => h,
                        _ => {
                            ms.truncated = true;
                            break 'pages;
                        }
                    };
                    ms.pages_replayed += 1;
                    let used = h.used;
                    if let Some(off) = rp.feed(s, &st.rd[KV_LOG_HDR..KV_LOG_HDR + used]) {
                        head = s;
                        fill = off;
                    }
                    if rp.bad {
                        ms.truncated = true;
                        break 'pages;
                    }
                    if used < KV_LOG_PAYLOAD && s + 1 < end {
                        ms.truncated = true; // a short page in the middle: nothing after it is in sequence
                        break 'pages;
                    }
                    // a record boundary exactly at the end of the page: the next record starts the next page
                    if fill == KV_LOG_PAYLOAD && head == s {
                        head = s + 1;
                        fill = 0;
                    }
                    s += 1;
                }
                if rp.hn > 0 || rp.state != 0 {
                    ms.truncated = true; // the log ends inside a record: a store that never completed
                }
                ms.records = rp.records;
                ednek = rp.ednek;
            }
            drop(store);
            kv.ednek.set(ednek);
        }
        {
            let store = kv.store.borrow();
            kv.used.set(store.used());
        }

        // 3. the page appending resumes in, and the stale pages after it
        st.start = start;
        st.head = head;
        st.fill = fill;
        st.snap_from = NONE;
        st.page.fill(0);
        if fill > 0 {
            let (d, r) = m.read(lba(head), &mut st.rd, t).await;
            t = t.max(d);
            ms.pages_read += 1;
            if r.is_ok() && parse_hdr(&st.rd).is_some_and(|h| h.seq == head) {
                let st = &mut *st;
                st.page[KV_LOG_HDR..KV_LOG_HDR + fill].copy_from_slice(&st.rd[KV_LOG_HDR..KV_LOG_HDR + fill]);
            }
        }
        if best.is_some() {
            let mut s = head + 1;
            while s <= top.max(head) && s - head <= N {
                if m.is_mapped(lba(s)) {
                    m.trim(lba(s));
                    ms.pages_trimmed += 1;
                }
                s += 1;
            }
            if ms.pages_trimmed > 0 {
                if let Ok(d) = m.flush_meta(t).await {
                    t = t.max(d);
                }
            }
        }
        ms.ns = t - t0;
        st.stats = ms;
        drop(st);
        drop(m);
        kv.busy.set(kv.busy.get().max(t)); // the first command waits for the mount to be over
        kv.log.mounted.set(true);
    }

    /// Program the head page as it is.  The programs of one command are issued at the same time (they go to different dies); `st.t_done` is the
    /// latest completion.  A power cut can leave a later page of a record without an earlier one: a mount stops at the gap, and the command
    /// had not completed.
    async fn kv_flush(&self, m: &mut dyn Media, st: &mut LogState) -> Result<(), FtlError> {
        let p = &mut st.page;
        p[0..4].copy_from_slice(&MAGIC.to_le_bytes());
        p[8..16].copy_from_slice(&st.head.to_le_bytes());
        p[16..24].copy_from_slice(&st.start.to_le_bytes());
        p[24..32].copy_from_slice(&st.snap_from.to_le_bytes());
        p[32..36].copy_from_slice(&(st.fill as u32).to_le_bytes());
        p[36..40].fill(0);
        let c = crc32c(&p[8..PAGE_SIZE]);
        p[4..8].copy_from_slice(&c.to_le_bytes());
        let d = m.write(lba(st.head), &st.page, st.t_issue).await?;
        st.t_done = st.t_done.max(d);
        Ok(())
    }

    /// Append the bytes of `parts` to the stream; full pages are programmed as they fill.  The partial page is *not* (see `kv_sync`).
    pub(super) async fn kv_append(&self, m: &mut dyn Media, st: &mut LogState, parts: &[Part<'_>]) -> Result<(), FtlError> {
        for part in parts {
            let len = match part {
                Part::B(b) => b.len(),
                Part::M(_, l) => *l,
            };
            let mut done = 0;
            while done < len {
                let n = (len - done).min(KV_LOG_PAYLOAD - st.fill);
                let at = KV_LOG_HDR + st.fill;
                match part {
                    Part::B(b) => st.page[at..at + n].copy_from_slice(&b[done..done + n]),
                    Part::M(off, _) => st.page[at..at + n].copy_from_slice(&self.mem.borrow().dev[off + done..off + done + n]),
                }
                st.fill += n;
                done += n;
                if st.fill == KV_LOG_PAYLOAD {
                    self.kv_flush(m, st).await?;
                    st.head += 1;
                    st.fill = 0;
                    st.page.fill(0);
                }
            }
        }
        Ok(())
    }

    /// Make what was appended durable: program the partial head page.
    pub(super) async fn kv_sync(&self, m: &mut dyn Media, st: &mut LogState) -> Result<(), FtlError> {
        if st.fill == 0 {
            return Ok(()); // the last page went out when it filled
        }
        self.kv_flush(m, st).await
    }

    /// Make room for a record of `bytes`: write a snapshot first if the ring is too full.
    pub(super) async fn kv_make_room(&self, m: &mut dyn Media, st: &mut LogState, bytes: usize) -> Result<(), FtlError> {
        if st.pages_in_use() as usize + rec_pages(bytes) + KV_LIVE_PAGES + 2 > KV_LOG_PAGES {
            self.kv_compact(m, st).await?;
            st.t_issue = st.t_done; // the record follows the snapshot
        }
        Ok(())
    }

    /// Write the live store as a snapshot and retire the old log.  The caller holds the KV lock and the media, and has set `t_issue`.
    pub(super) async fn kv_compact(&self, m: &mut dyn Media, st: &mut LogState) -> Result<(), FtlError> {
        let kv = &self.nvme.kv;
        let old_start = st.start;
        if st.fill > 0 {
            st.head += 1; // the snapshot begins on a page of its own
            st.fill = 0;
            st.page.fill(0);
        }
        let k = st.head;
        st.snap_from = k;
        let cfg = rec_hdr(R_CFG, 0, 1);
        self.kv_append(m, st, &[Part::B(&cfg), Part::B(&[kv.ednek.get() as u8])]).await?;
        {
            // each value is read from its old log pages (still valid: they are trimmed only after the commit below), a page at a time,
            // into a buffer lent by the log state
            let mut cb = core::mem::take(&mut st.rd);
            let r = async {
                let store = kv.store.borrow();
                for sl in &store.slots[..store.n] {
                    let h = rec_hdr(R_PUT, sl.klen as usize, sl.vlen as usize);
                    self.kv_append(m, st, &[Part::B(&h), Part::B(sl.key())]).await?;
                    let (mut p, mut left) = (sl.pos, sl.vlen as usize);
                    while left > 0 {
                        let (seq, off) = (p / KV_LOG_PAYLOAD as u64, (p % KV_LOG_PAYLOAD as u64) as usize);
                        let (d, r) = m.read(lba(seq), &mut cb, st.t_issue).await;
                        r?;
                        if parse_hdr(&cb).is_none_or(|h| h.seq != seq) {
                            return Err(FtlError::Media); // the page was overwritten: the log is damaged
                        }
                        st.t_issue = st.t_issue.max(d); // the copy is programmed after it was read
                        let n = left.min(KV_LOG_PAYLOAD - off);
                        self.kv_append(m, st, &[Part::B(&cb[KV_LOG_HDR + off..KV_LOG_HDR + off + n])]).await?;
                        (p, left) = (p + n as u64, left - n);
                    }
                }
                Ok(())
            }
            .await;
            st.rd = cb;
            r?;
        }
        // the page that holds the end of the snapshot commits it: only once every page before it is on the flash
        st.t_issue = st.t_done;
        st.start = k;
        st.snap_from = NONE;
        self.kv_flush(m, st).await?;
        // the slots point at the copies now: the snapshot's layout gives their positions (CFG, then each key's header, key and value in order)
        {
            let mut store = kv.store.borrow_mut();
            let mut p = k * KV_LOG_PAYLOAD as u64 + (REC_HDR + 1) as u64;
            let n = store.n;
            for sl in &mut store.slots[..n] {
                p += (REC_HDR + sl.klen as usize) as u64;
                sl.pos = p;
                p += sl.vlen as u64;
            }
        }
        // the old pages are garbage now
        let mut s = old_start;
        while s < k {
            m.trim(lba(s));
            s += 1;
        }
        if k > old_start {
            let d = m.flush_meta(st.t_done).await?;
            st.t_done = st.t_done.max(d);
        }
        Ok(())
    }

    /// Append one record and make it durable.  Returns the time it is on the flash and the stream position where the record starts.
    pub(super) async fn kv_log_record(&self, parts: &[Part<'_>], bytes: usize) -> Result<(u64, u64), NvmeStatus> {
        let kv = &self.nvme.kv;
        if kv.log.failed.get() {
            return Err(NvmeStatus::KV_UNRECOVERED_ERROR);
        }
        let t = now_ns().max(kv.busy.get());
        let mut g = self.ftl.lock().await;
        let mut st = kv.log.st.borrow_mut();
        st.t_issue = t;
        st.t_done = t;
        let r = async {
            self.kv_make_room(&mut **g, &mut st, bytes).await?;
            let at = st.head * KV_LOG_PAYLOAD as u64 + st.fill as u64;
            self.kv_append(&mut **g, &mut st, parts).await?;
            self.kv_sync(&mut **g, &mut st).await?;
            Ok(at)
        }
        .await;
        match r {
            Ok(at) => Ok((st.t_done, at)),
            Err(e) => {
                kv.log.failed.set(true);
                Err(match e {
                    FtlError::NoSpace => NvmeStatus::CAPACITY_EXCEEDED,
                    FtlError::Media => NvmeStatus::KV_UNRECOVERED_ERROR,
                })
            }
        }
    }

    /// Format NVM of the KV namespace / Sanitize: delete every key.  The store is emptied and the log rewritten as an empty snapshot (the old
    /// pages are trimmed; the flash erase that Format with a secure-erase setting and Sanitize run next removes what is left of them).
    pub(crate) async fn kv_clear(&self) -> Result<(), NvmeStatus> {
        self.kv_mount().await;
        let kv = &self.nvme.kv;
        let _l = kv.log.lock.lock().await;
        kv.store.borrow_mut().reset();
        kv.used.set(0);
        let t = now_ns().max(kv.busy.get());
        let mut g = self.ftl.lock().await;
        let mut st = kv.log.st.borrow_mut();
        kv.log.failed.set(false); // a snapshot starts a log afresh
        st.t_issue = t;
        st.t_done = t;
        match self.kv_compact(&mut **g, &mut st).await {
            Ok(()) => {
                let t = st.t_done;
                kv.busy.set(kv.busy.get().max(t));
                drop(st);
                drop(g);
                sleep_until_ns(t).await;
                Ok(())
            }
            Err(_) => {
                kv.log.failed.set(true);
                Err(NvmeStatus::KV_UNRECOVERED_ERROR)
            }
        }
    }

    /// Read `len` bytes of the value at stream position `pos` from the log pages into controller DRAM at `dst` (the worker's staging buffer).
    /// The caller holds the log lock (no compaction moves the value meanwhile).  Returns when the last page read is done.
    pub(super) async fn kv_read_value(&self, pos: u64, len: usize, dst: usize) -> Result<u64, NvmeStatus> {
        let kv = &self.nvme.kv;
        let t0 = now_ns().max(kv.busy.get());
        let mut m = self.ftl.lock().await;
        let mut st = kv.log.st.borrow_mut();
        let (mut p, mut done, mut t) = (pos, 0usize, t0);
        while done < len {
            let (seq, off) = (p / KV_LOG_PAYLOAD as u64, (p % KV_LOG_PAYLOAD as u64) as usize);
            let (d, r) = m.read(lba(seq), &mut st.rd, t0).await;
            t = t.max(d);
            if r.is_err() || parse_hdr(&st.rd).is_none_or(|h| h.seq != seq) {
                return Err(NvmeStatus::KV_UNRECOVERED_ERROR);
            }
            let n = (len - done).min(KV_LOG_PAYLOAD - off);
            self.mem.borrow_mut().dev[dst + done..dst + done + n].copy_from_slice(&st.rd[KV_LOG_HDR + off..KV_LOG_HDR + off + n]);
            (p, done) = (p + n as u64, done + n);
        }
        Ok(t)
    }

    /// Persist the EDNEK setting (after Set Features).
    pub(crate) async fn kv_persist_cfg(&self) -> Result<(), NvmeStatus> {
        self.kv_mount().await;
        let kv = &self.nvme.kv;
        let _l = kv.log.lock.lock().await;
        let h = rec_hdr(R_CFG, 0, 1);
        let v = [kv.ednek.get() as u8];
        let (t, _) = self.kv_log_record(&[Part::B(&h), Part::B(&v)], REC_HDR + 1).await?;
        kv.busy.set(kv.busy.get().max(t));
        sleep_until_ns(t).await; // the command completes when the record is on the flash
        Ok(())
    }

    /// Firmware task: replay the log when the controller starts, so the namespace is ready before the host looks.
    pub(crate) async fn kv_mount_task(&self) -> core::convert::Infallible {
        self.kv_mount().await;
        core::future::pending().await
    }
}
