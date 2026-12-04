//! The key-value store on the drive's own flash (Cargo feature `kv-nand`).
//!
//! The index (keys, value lengths, where each value is) is in RAM; the values, and everything that makes the store persistent, are a
//! **record log** in `KV_LOG_PAGES` hidden LBAs of the FTL (`KV_LBA_BASE..`, never reachable by a host command).  Every Store, Delete and
//! setting change appends a record and returns when the page(s) holding it are programmed: there is no volatile KV write cache.  A Retrieve
//! reads the value from the log pages.  At power-up the log is replayed to rebuild the index (keys, lengths and positions only).
//!
//! **Pages.** The log is a ring: page number (sequence) `s` lives at LBA `KV_LBA_BASE + s % KV_LOG_PAGES`.  A page is `KV_LOG_HDR` header
//! bytes (magic, CRC-32C over the rest, `seq`, `start`, `snap_from`, `used`, `ns_gen`) and `KV_LOG_PAYLOAD` bytes of the record stream; records
//! straddle pages.  The page being filled is written again (same LBA, a new physical page in the FTL) each time a record is appended, with
//! a larger `used`: the FTL's page write is atomic, so a power cut leaves the previous version.  `ns_gen` is the namespace generation the page
//! belongs to: a mount ignores pages of any other, so a namespace created again never sees the keys of the one deleted before it.
//!
//! **Records:** `tag u8, klen u8, vlen u32 (LE), key, value`: PUT (1), DEL (2, no value), CFG (3, one value byte: bit 0 EDNEK).
//!
//! **Compaction.** `start` is the oldest page a mount must replay.  When the ring is nearly full the live store is written again as a
//! *snapshot* (CFG, then every key in order, each value copied from its old pages) beginning on a fresh page `K`.  The snapshot's pages carry
//! `snap_from = K` and the old `start`; the page that completes it carries `start = K` and no `snap_from`, and so commits it in one page write.
//! A mount whose newest page is marked `snap_from = K` knows the snapshot was cut short and replays only the pages before `K`.  Afterwards
//! the old pages are trimmed.  Format NVM of the KV namespace and Sanitize write an empty snapshot.
//!
//! **Mount.** Scan the ring for the valid page of this generation with the highest sequence; take `start` (and `snap_from`) from it; replay
//! pages `start..` while they are valid and in sequence; stop at the first incomplete or malformed record.  That is where appending resumes;
//! every other page of the ring is trimmed so that a later mount cannot mistake it for newer.
//!
//! A write error marks the store failed: later writes answer Unrecovered Error until a Format or the next power cycle.
//!
//! Limits: keys of 1..=16 bytes, values up to `KV_MAX_VALUE`, `KV_NAND_MAX_KEYS` keys, and a namespace of at most `KV_CAPACITY` bytes (the
//! ring is sized for a snapshot of that much; `KV_CAPACITY_MAX` follows).

use alloc::boxed::Box;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::ftl::FtlError;
use crate::nvme::NvmeStatus;
use crate::sync::FifoLock;
use crate::system::Ssd;
use crate::util::bytes::{get_u32, get_u64, put_u32, put_u64};
use crate::util::crc::crc32c;

use super::backend::{KvBackend, KvLimits, Stage};
use super::{SO_ONLY_IF_EXISTS, SO_ONLY_IF_NEW};

const MAGIC: u32 = 0x4B56_4C47; // "KVLG"
/// `snap_from` of a page written outside a snapshot.
const NO_SNAPSHOT: u64 = u64::MAX;
const N: u64 = KV_LOG_PAGES as u64;
const PAY: u64 = KV_LOG_PAYLOAD as u64;

const R_PUT: u8 = 1;
const R_DEL: u8 = 2;
const R_CFG: u8 = 3;
const REC_HDR: usize = 6;

// The page header: byte offsets of its fields (all little endian); the CRC-32C covers everything from `H_SEQ` to the end of the page.
const H_MAGIC: usize = 0;
const H_CRC: usize = 4;
const H_SEQ: usize = 8;
const H_START: usize = 16;
const H_SNAP: usize = 24;
const H_USED: usize = 32;
const H_GEN: usize = 36;
const H_END: usize = 40;
const _: () = assert!(KV_LOG_HDR >= H_END);

/// What the last mount found (the shell's `kv` and the tests).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct KvMountStats {
    /// Ring pages read (the scan plus the replay).
    pub pages_read: u32,
    /// Pages the replay applied.
    pub pages_replayed: u32,
    /// Records the replay applied.
    pub records: u32,
    /// The replay stopped at a page that was missing or invalid, or inside a record.
    pub truncated: bool,
    /// The newest page belonged to a snapshot that was never completed; it was ignored.
    pub aborted_snapshot: bool,
    /// Stale pages trimmed after the replay.
    pub pages_trimmed: u32,
}

#[derive(Clone, Copy)]
struct Slot {
    key: [u8; KV_MAX_KEY_LEN],
    klen: u8,
    vlen: u32,
    /// Stream position of the value: page `pos / KV_LOG_PAYLOAD`, offset `pos % KV_LOG_PAYLOAD` of its payload.
    pos: u64,
}

impl Slot {
    const EMPTY: Slot = Slot { key: [0; KV_MAX_KEY_LEN], klen: 0, vlen: 0, pos: 0 };
    fn key(&self) -> &[u8] {
        &self.key[..self.klen as usize]
    }
}

/// The keys in ascending byte-string order, allocated once.
struct Index {
    slots: Box<[Slot]>,
    n: usize,
}

impl Index {
    fn new() -> Self {
        Index { slots: alloc::vec![Slot::EMPTY; KV_NAND_MAX_KEYS].into_boxed_slice(), n: 0 }
    }
    /// `key`'s slot.
    fn get(&self, key: &[u8]) -> Option<&Slot> {
        self.find(key).ok().map(|i| &self.slots[i])
    }
    fn live(&self) -> &[Slot] {
        &self.slots[..self.n]
    }
    /// `Ok(index)` of `key`, or `Err(index)` where it would go.
    fn find(&self, key: &[u8]) -> Result<usize, usize> {
        self.live().binary_search_by(|s| s.key().cmp(key))
    }
    /// Bind `key` to the `len`-byte value at stream position `pos`.  The caller has checked there is room for a new key.
    fn commit(&mut self, key: &[u8], pos: u64, len: usize) {
        let i = match self.find(key) {
            Ok(i) => i,
            Err(i) => {
                self.slots.copy_within(i..self.n, i + 1);
                self.n += 1;
                let mut sl = Slot::EMPTY;
                sl.key[..key.len()].copy_from_slice(key);
                sl.klen = key.len() as u8; // at most KV_MAX_KEY_LEN (16)
                self.slots[i] = sl;
                i
            }
        };
        self.slots[i].pos = pos;
        self.slots[i].vlen = len as u32; // at most KV_MAX_VALUE
    }
    fn remove(&mut self, i: usize) {
        self.slots.copy_within(i + 1..self.n, i);
        self.n -= 1;
    }
    fn used(&self) -> u64 {
        self.live().iter().map(|s| u64::from(s.klen) + u64::from(s.vlen)).sum()
    }
}

/// The log's write position and its two page buffers (allocated once).
struct LogState {
    /// Oldest page a mount must replay.
    start: u64,
    /// Sequence of the page being filled, and the payload bytes of it filled so far.
    head: u64,
    fill: usize,
    /// First page of the snapshot being written.
    snap_from: Option<u64>,
    /// Namespace generation written into the headers.
    ns_gen: u32,
    /// The head page (header + payload).
    page: Box<[u8]>,
    /// For reading.
    rd: Box<[u8]>,
}

impl LogState {
    fn new() -> Self {
        LogState {
            start: 0,
            head: 0,
            fill: 0,
            snap_from: None,
            ns_gen: 0,
            page: alloc::vec![0u8; PAGE_SIZE].into_boxed_slice(),
            rd: alloc::vec![0u8; PAGE_SIZE].into_boxed_slice(),
        }
    }
    fn pages_in_use(&self) -> u64 {
        self.head - self.start + 1
    }
    /// An empty log at sequence 0.
    fn reset(&mut self, ns_gen: u32) {
        self.start = 0;
        self.head = 0;
        self.fill = 0;
        self.snap_from = None;
        self.ns_gen = ns_gen;
        self.page.fill(0);
    }
}

/// A piece of a record: bytes in hand, or a range of controller DRAM (the worker's staging buffer).
enum Part<'a> {
    Bytes(&'a [u8]),
    Staged(Stage),
}

fn lba(seq: u64) -> u32 {
    (KV_LBA_BASE as u64 + seq % N) as u32 // below FTL_LBAS, which fits an LBA
}

#[derive(Clone, Copy)]
struct Hdr {
    seq: u64,
    start: u64,
    snap_from: Option<u64>,
    used: usize,
    ns_gen: u32,
}

fn parse_hdr(p: &[u8]) -> Option<Hdr> {
    if get_u32(p, H_MAGIC) != MAGIC || get_u32(p, H_CRC) != crc32c(&p[H_SEQ..PAGE_SIZE]) {
        return None;
    }
    let used = get_u32(p, H_USED) as usize;
    (used <= KV_LOG_PAYLOAD).then(|| Hdr {
        seq: get_u64(p, H_SEQ),
        start: get_u64(p, H_START),
        snap_from: Some(get_u64(p, H_SNAP)).filter(|&s| s != NO_SNAPSHOT),
        used,
        ns_gen: get_u32(p, H_GEN),
    })
}

fn rec_hdr(tag: u8, klen: usize, vlen: usize) -> [u8; REC_HDR] {
    // klen is at most KV_MAX_KEY_LEN and vlen at most KV_MAX_VALUE: neither cast truncates
    let v = (vlen as u32).to_le_bytes();
    [tag, klen as u8, v[0], v[1], v[2], v[3]]
}

/// Pages a record of `bytes` can touch.
fn rec_pages(bytes: usize) -> usize {
    bytes.div_ceil(KV_LOG_PAYLOAD) + 1
}

fn status(e: FtlError) -> NvmeStatus {
    match e {
        FtlError::NoSpace => NvmeStatus::CAPACITY_EXCEEDED,
        FtlError::Media => NvmeStatus::KV_UNRECOVERED_ERROR,
        FtlError::Locked => NvmeStatus::ACCESS_DENIED,
    }
}

/// Read page `seq` of generation `ns_gen` into `buf`: `None` if it is not there (unmapped, unreadable, another page or generation).
async fn read_page(m: &mut crate::media::SealedMedia, seq: u64, ns_gen: u32, buf: &mut [u8]) -> Option<Hdr> {
    let l = lba(seq);
    if !m.is_mapped(l) || m.read(l, buf).await.is_err() {
        return None;
    }
    parse_hdr(buf).filter(|h| h.seq == seq && h.ns_gen == ns_gen)
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// Replay
// ---------------------------------------------------------------------------------------------------------------------------------------

/// What the replay is reading.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Field {
    Header,
    Key,
    Value,
}

/// Streaming parser of the record stream; applies each complete record to the index.
struct Replay<'a> {
    idx: &'a mut Index,
    cfg: u8,
    field: Field,
    hdr: [u8; REC_HDR],
    hn: usize,
    tag: u8,
    klen: usize,
    vlen: usize,
    key: [u8; KV_MAX_KEY_LEN],
    kn: usize,
    vn: usize,
    /// Stream position of the value being replayed, and the page being fed.
    vpos: u64,
    seq: u64,
    records: u32,
    bad: bool,
}

impl<'a> Replay<'a> {
    fn new(idx: &'a mut Index) -> Self {
        Replay { idx, cfg: 0, field: Field::Header, hdr: [0; REC_HDR], hn: 0, tag: 0, klen: 0, vlen: 0, key: [0; KV_MAX_KEY_LEN], kn: 0, vn: 0, vpos: 0, seq: 0, records: 0, bad: false }
    }

    /// The header is complete: check it.  `false` = malformed.
    fn begin(&mut self) -> bool {
        self.tag = self.hdr[0];
        self.klen = self.hdr[1] as usize;
        self.vlen = u32::from_le_bytes([self.hdr[2], self.hdr[3], self.hdr[4], self.hdr[5]]) as usize;
        let key_ok = (1..=KV_MAX_KEY_LEN).contains(&self.klen);
        let ok = match self.tag {
            R_PUT => key_ok && self.vlen <= KV_MAX_VALUE,
            R_DEL => key_ok && self.vlen == 0,
            R_CFG => self.klen == 0 && self.vlen == 1,
            _ => false,
        };
        (self.kn, self.vn, self.field) = (0, 0, Field::Key);
        ok
    }

    /// Apply the finished record.  `false` = it cannot be (the log is damaged).
    fn finish(&mut self) -> bool {
        let key = &self.key[..self.klen];
        match self.tag {
            R_PUT => {
                if self.idx.find(key).is_err() && self.idx.n >= KV_NAND_MAX_KEYS {
                    return false;
                }
                self.idx.commit(key, self.vpos, self.vlen);
            }
            R_DEL => {
                if let Ok(i) = self.idx.find(key) {
                    self.idx.remove(i);
                }
            }
            _ => {}
        }
        self.records += 1;
        (self.field, self.hn) = (Field::Header, 0);
        true
    }

    /// Feed the payload of page `seq`; returns the offset just after the last record completed in it (`None`: none was).
    fn feed(&mut self, seq: u64, b: &[u8]) -> Option<usize> {
        self.seq = seq;
        let (mut pos, mut last) = (0usize, None);
        loop {
            // a record with no key or no value left moves on without needing more bytes
            if self.field == Field::Key && self.kn == self.klen {
                self.field = Field::Value;
                self.vpos = self.seq * PAY + pos as u64;
            }
            if self.field == Field::Value && self.vn == self.vlen {
                if !self.finish() {
                    self.bad = true;
                    return last;
                }
                last = Some(pos);
            }
            if pos == b.len() {
                return last;
            }
            match self.field {
                Field::Header => {
                    let n = (REC_HDR - self.hn).min(b.len() - pos);
                    self.hdr[self.hn..self.hn + n].copy_from_slice(&b[pos..pos + n]);
                    self.hn += n;
                    pos += n;
                    if self.hn == REC_HDR && !self.begin() {
                        self.bad = true;
                        return last;
                    }
                }
                Field::Key => {
                    let n = (self.klen - self.kn).min(b.len() - pos);
                    self.key[self.kn..self.kn + n].copy_from_slice(&b[pos..pos + n]);
                    self.kn += n;
                    pos += n;
                }
                Field::Value => {
                    // a value stays on the flash: only its position matters (the CFG byte is read)
                    let n = (self.vlen - self.vn).min(b.len() - pos);
                    if self.tag == R_CFG {
                        self.cfg = b[pos];
                    }
                    self.vn += n;
                    pos += n;
                }
            }
        }
    }

    /// Inside a record (the log ends in the middle of one).
    fn partial(&self) -> bool {
        self.hn > 0 || self.field != Field::Header
    }
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// The backend
// ---------------------------------------------------------------------------------------------------------------------------------------

/// Which store `mount` has made ready.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mounted {
    /// Not since power-up.
    No,
    /// There is no key-value namespace.
    NoNamespace,
    /// The namespace of this generation.
    Gen(u32),
}

impl Mounted {
    fn of(ns_gen: Option<u32>) -> Self {
        ns_gen.map_or(Mounted::NoNamespace, Mounted::Gen)
    }
}

/// What the ring holds (the shell's `kv` and the tests).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KvLogStats {
    /// What the last mount found.
    pub mount: KvMountStats,
    /// Pages from the oldest one a mount replays to the head.
    pub pages_in_use: u64,
    /// The ring's size, `KV_LOG_PAGES`.
    pub ring_pages: usize,
}

/// The key-value backend kept in a record log on the drive's flash (feature `kv-nand`).
///
/// `idx` and `st` are borrowed across flash awaits by the paths that hold `lock`; whatever reads the store without the lock (the shell,
/// Identify's NUSE, `Debug`) reads the `Cell`s, which are brought up to date when each locked operation ends.
pub struct NandKv {
    idx: RefCell<Index>,
    st: RefCell<LogState>,
    /// Held by every path that writes the log or reads values from it.
    lock: FifoLock,
    mounted: Cell<Mounted>,
    failed: Cell<bool>,
    used: Cell<u64>,
    /// Keys stored and ring pages in use, as of the end of the last locked operation.
    keys: Cell<usize>,
    pages_in_use: Cell<u64>,
    stats: Cell<KvMountStats>,
}

impl NandKv {
    /// Program the head page as it is.
    async fn flush(m: &mut crate::media::SealedMedia, st: &mut LogState) -> Result<(), FtlError> {
        let p = &mut st.page;
        put_u32(p, H_MAGIC, MAGIC);
        put_u64(p, H_SEQ, st.head);
        put_u64(p, H_START, st.start);
        put_u64(p, H_SNAP, st.snap_from.unwrap_or(NO_SNAPSHOT));
        put_u32(p, H_USED, st.fill as u32); // at most a page's payload
        put_u32(p, H_GEN, st.ns_gen);
        p[H_END..KV_LOG_HDR].fill(0);
        let c = crc32c(&p[H_SEQ..PAGE_SIZE]);
        put_u32(p, H_CRC, c);
        m.write(lba(st.head), &st.page).await
    }

    /// Append `parts` to the stream; full pages are programmed as they fill, the partial one is not (`sync`).
    async fn append(ssd: &Ssd, m: &mut crate::media::SealedMedia, st: &mut LogState, parts: &[Part<'_>]) -> Result<(), FtlError> {
        for part in parts {
            let len = match part {
                Part::Bytes(b) => b.len(),
                Part::Staged(s) => s.len,
            };
            let mut done = 0;
            while done < len {
                let n = (len - done).min(KV_LOG_PAYLOAD - st.fill);
                let at = KV_LOG_HDR + st.fill;
                match part {
                    Part::Bytes(b) => st.page[at..at + n].copy_from_slice(&b[done..done + n]),
                    Part::Staged(s) => st.page[at..at + n].copy_from_slice(&ssd.mem.borrow().dev[s.off + done..s.off + done + n]),
                }
                st.fill += n;
                done += n;
                if st.fill == KV_LOG_PAYLOAD {
                    Self::flush(m, st).await?;
                    st.head += 1;
                    st.fill = 0;
                    st.page.fill(0);
                }
            }
        }
        Ok(())
    }

    /// Make what was appended durable: program the partial head page (the last full one went out when it filled).
    async fn sync(m: &mut crate::media::SealedMedia, st: &mut LogState) -> Result<(), FtlError> {
        if st.fill == 0 {
            return Ok(());
        }
        Self::flush(m, st).await
    }

    /// Write the live store (and `cfg`) as a snapshot and retire the old log.  The caller holds the lock.  An error means the snapshot was
    /// not committed: the old log and the index are as they were.
    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn compact(&self, ssd: &Ssd, m: &mut crate::media::SealedMedia, st: &mut LogState, cfg: u8) -> Result<(), FtlError> {
        let old_start = st.start;
        if st.fill > 0 {
            st.head += 1; // the snapshot begins on a page of its own
            st.fill = 0;
            st.page.fill(0);
        }
        let k = st.head;
        st.snap_from = Some(k);
        Self::append(ssd, m, st, &[Part::Bytes(&rec_hdr(R_CFG, 0, 1)), Part::Bytes(&[cfg])]).await?;
        {
            // each value is read from its old pages (still there: they are trimmed only after the commit below) into the read buffer
            let mut rd = core::mem::take(&mut st.rd);
            let r = async {
                let idx = self.idx.borrow();
                for sl in idx.live() {
                    Self::append(ssd, m, st, &[Part::Bytes(&rec_hdr(R_PUT, sl.klen as usize, sl.vlen as usize)), Part::Bytes(sl.key())]).await?;
                    let (mut p, mut left) = (sl.pos, sl.vlen as usize);
                    while left > 0 {
                        let (seq, off) = (p / PAY, (p % PAY) as usize);
                        if read_page(m, seq, st.ns_gen, &mut rd).await.is_none() {
                            return Err(FtlError::Media); // the log is damaged
                        }
                        let n = left.min(KV_LOG_PAYLOAD - off);
                        Self::append(ssd, m, st, &[Part::Bytes(&rd[KV_LOG_HDR + off..KV_LOG_HDR + off + n])]).await?;
                        (p, left) = (p + n as u64, left - n);
                    }
                }
                Ok(())
            }
            .await;
            st.rd = rd;
            r?;
        }
        // the page that holds the end of the snapshot commits it
        st.start = k;
        st.snap_from = None;
        Self::flush(m, st).await?;
        // the index points at the copies: the snapshot's layout gives their positions (CFG, then each key's header, key and value)
        {
            let mut idx = self.idx.borrow_mut();
            let mut p = k * PAY + (REC_HDR + 1) as u64;
            let n = idx.n;
            for sl in &mut idx.slots[..n] {
                p += (REC_HDR + sl.klen as usize) as u64;
                sl.pos = p;
                p += u64::from(sl.vlen);
            }
        }
        for s in old_start..k {
            m.trim(lba(s));
        }
        if k > old_start {
            // Best effort, so that nothing after the commit can fail: a lost trim leaves stale pages that the next mount trims.
            let _ = m.flush_meta().await;
        }
        Ok(())
    }

    /// Append one record of `bytes` and make it durable; the stream position just after its key (where a PUT's value is).
    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn record(&self, ssd: &Ssd, parts: &[Part<'_>], bytes: usize, klen: usize) -> Result<u64, NvmeStatus> {
        if self.failed.get() {
            return Err(NvmeStatus::KV_UNRECOVERED_ERROR);
        }
        let mut g = ssd.ftl.lock().await;
        let mut st = self.st.borrow_mut();
        // where the record begins: after the compaction, if one runs (a compaction that fails has not committed)
        let mut mark = (st.start, st.head, st.fill);
        let r = async {
            if st.pages_in_use() as usize + rec_pages(bytes) + KV_LIVE_PAGES + 2 > KV_LOG_PAGES {
                self.compact(ssd, &mut g, &mut st, u8::from(ssd.nvme.kv.ednek.get())).await?;
                mark = (st.start, st.head, st.fill);
            }
            let at = st.head * PAY + (st.fill + REC_HDR + klen) as u64;
            Self::append(ssd, &mut g, &mut st, parts).await?;
            Self::sync(&mut g, &mut st).await?;
            Ok(at)
        }
        .await;
        if let Err(FtlError::NoSpace) = r {
            // Nothing was committed: go back to where the record began, so the next one does not follow a partial one.  Pages written
            // past that point carry later sequences; the next appends overwrite them, and a mount stops at the partial record in them.
            (st.start, st.head, st.fill) = mark;
            st.snap_from = None;
            st.page.fill(0);
            if st.fill > 0 {
                let st = &mut *st;
                if read_page(&mut g, st.head, st.ns_gen, &mut st.rd).await.is_none() {
                    self.failed.set(true);
                    return Err(NvmeStatus::KV_UNRECOVERED_ERROR);
                }
                st.page[KV_LOG_HDR..KV_LOG_HDR + st.fill].copy_from_slice(&st.rd[KV_LOG_HDR..KV_LOG_HDR + st.fill]);
            }
        }
        r.map_err(|e| self.fail(e))
    }

    /// The status for a flash error in `record`.  A media error may have left the log damaged, so the store refuses writes until a Format or
    /// a power cycle; running out of flash does not (`record` has gone back to where the record began).
    fn fail(&self, e: FtlError) -> NvmeStatus {
        if matches!(e, FtlError::Media) {
            self.failed.set(true);
        }
        status(e)
    }

    /// The status for a flash error while the whole log is rewritten (Format, Sanitize, a new namespace): the index was emptied first, so
    /// the log no longer matches it and the store refuses writes, whatever the error.
    fn fail_rewrite(&self, e: FtlError) -> NvmeStatus {
        self.failed.set(true);
        status(e)
    }

    /// Trim every page of the ring (a namespace created or deleted).
    async fn wipe(ssd: &Ssd) {
        let mut m = ssd.ftl.lock().await;
        for s in 0..N {
            if m.is_mapped(lba(s)) {
                m.trim(lba(s));
            }
        }
        // Best effort: if the trims are lost, the next mount ignores the pages anyway (another generation, or none at all after a delete).
        let _ = m.flush_meta().await;
    }

    /// Replay generation `ns_gen`'s log.  The caller holds the lock.
    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn replay(&self, ssd: &Ssd, ns_gen: u32) {
        let mut m = ssd.ftl.lock().await;
        let mut st = self.st.borrow_mut();
        let st = &mut *st;
        let mut ms = KvMountStats::default();
        let mut idx = self.idx.borrow_mut();
        idx.n = 0;
        st.reset(ns_gen);

        // 1. the newest valid page of this generation
        let mut best: Option<Hdr> = None;
        for pos in 0..N {
            if !m.is_mapped(lba(pos)) || m.read(lba(pos), &mut st.rd).await.is_err() {
                continue;
            }
            ms.pages_read += 1;
            if let Some(h) = parse_hdr(&st.rd) {
                if h.ns_gen == ns_gen && h.seq % N == pos && best.is_none_or(|b| h.seq > b.seq) {
                    best = Some(h);
                }
            }
        }

        // 2. replay start..end
        let mut cfg = 0u8;
        let (mut head, mut fill) = (0u64, 0usize);
        if let Some(b) = best {
            st.start = b.start;
            let end = match b.snap_from {
                Some(k) => {
                    ms.aborted_snapshot = true;
                    k
                }
                None => b.seq + 1,
            };
            let mut rp = Replay::new(&mut idx);
            head = b.start;
            let mut s = b.start;
            while s < end {
                let Some(h) = read_page(&mut m, s, ns_gen, &mut st.rd).await else {
                    ms.truncated = true;
                    break;
                };
                ms.pages_read += 1;
                ms.pages_replayed += 1;
                if let Some(off) = rp.feed(s, &st.rd[KV_LOG_HDR..KV_LOG_HDR + h.used]) {
                    (head, fill) = (s, off);
                }
                if rp.bad || (h.used < KV_LOG_PAYLOAD && s + 1 < end) {
                    ms.truncated = true; // a damaged record, or a short page in the middle: nothing after it is in sequence
                    break;
                }
                if fill == KV_LOG_PAYLOAD && head == s {
                    (head, fill) = (s + 1, 0); // a record ended exactly at the end of the page
                }
                s += 1;
            }
            ms.truncated |= rp.partial();
            ms.records = rp.records;
            cfg = rp.cfg;
        }
        self.used.set(idx.used());
        drop(idx);
        ssd.nvme.kv.ednek.set(cfg & 1 != 0);

        // 3. the page appending resumes in (its records so far), and every other page of the ring trimmed
        st.head = head;
        st.fill = fill;
        if fill > 0 && read_page(&mut m, head, ns_gen, &mut st.rd).await.is_some() {
            ms.pages_read += 1;
            st.page[KV_LOG_HDR..KV_LOG_HDR + fill].copy_from_slice(&st.rd[KV_LOG_HDR..KV_LOG_HDR + fill]);
        }
        for pos in 0..N {
            let live = best.is_some() && (pos + N - st.start % N) % N <= head - st.start;
            if !live && m.is_mapped(lba(pos)) {
                m.trim(lba(pos));
                ms.pages_trimmed += 1;
            }
        }
        if ms.pages_trimmed > 0 {
            // Best effort: a lost trim only leaves a stale page that the next mount trims again.
            let _ = m.flush_meta().await;
        }
        self.stats.set(ms);
    }

    /// Bring the counters the lock-free readers see up to date.  Called with the lock held and no borrow of `idx` or `st` outstanding.
    fn publish(&self) {
        self.keys.set(self.idx.borrow().n);
        self.pages_in_use.set(self.st.borrow().pages_in_use());
    }

    /// The log's mount statistics and how full its ring is.  Never borrows the log, so it is safe while an operation is in flight.
    #[must_use]
    pub fn log_stats(&self) -> KvLogStats {
        KvLogStats { mount: self.stats.get(), pages_in_use: self.pages_in_use.get(), ring_pages: KV_LOG_PAGES }
    }
}

impl core::fmt::Debug for NandKv {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("NandKv").field("keys", &self.keys.get()).field("used", &self.used.get()).field("failed", &self.failed.get()).field("log", &self.log_stats()).finish_non_exhaustive()
    }
}

impl KvBackend for NandKv {
    const NAME: &'static str = "log on the drive's NAND";
    const LIMITS: KvLimits = KvLimits { max_key_len: KV_MAX_KEY_LEN, max_value_len: KV_MAX_VALUE, max_keys: core::num::NonZeroUsize::new(KV_NAND_MAX_KEYS) };
    /// Nothing: the store is on the flash and is replayed from there.
    type Persist = ();

    fn new() -> Self {
        NandKv {
            idx: RefCell::new(Index::new()),
            st: RefCell::new(LogState::new()),
            lock: FifoLock::new(),
            mounted: Cell::new(Mounted::No),
            failed: Cell::new(false),
            used: Cell::new(0),
            keys: Cell::new(0),
            pages_in_use: Cell::new(1),
            stats: Cell::new(KvMountStats::default()),
        }
    }
    fn into_persist(self) {}
    fn restore(&self, _p: ()) {}

    async fn mount(&self, ssd: &Ssd) {
        let ns_gen = ssd.ns.kv().map(|_| ssd.ns.kv_gen());
        if self.mounted.get() == Mounted::of(ns_gen) {
            return;
        }
        let _l = self.lock.lock().await;
        if self.mounted.get() == Mounted::of(ns_gen) {
            return;
        }
        match ns_gen {
            Some(g) => self.replay(ssd, g).await,
            None => {
                self.idx.borrow_mut().n = 0;
                self.used.set(0);
                ssd.nvme.kv.ednek.set(false);
            }
        }
        self.mounted.set(Mounted::of(ns_gen));
        self.publish();
    }

    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn start(&self, ssd: &Ssd) -> Result<(), NvmeStatus> {
        let _l = self.lock.lock().await;
        let ns_gen = ssd.ns.kv_gen();
        Self::wipe(ssd).await;
        self.idx.borrow_mut().n = 0;
        self.used.set(0);
        self.failed.set(false);
        self.mounted.set(Mounted::Gen(ns_gen));
        // an empty snapshot: the new generation's first page
        let mut g = ssd.ftl.lock().await;
        let mut st = self.st.borrow_mut();
        st.reset(ns_gen);
        let r = self.compact(ssd, &mut g, &mut st, 0).await;
        drop(st);
        self.publish();
        r.map_err(|e| self.fail_rewrite(e))
    }

    async fn stop(&self, ssd: &Ssd) {
        let _l = self.lock.lock().await;
        Self::wipe(ssd).await;
        self.idx.borrow_mut().n = 0;
        self.used.set(0);
        self.st.borrow_mut().reset(0);
        self.mounted.set(Mounted::NoNamespace);
        self.publish();
    }

    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn clear(&self, ssd: &Ssd) -> Result<(), NvmeStatus> {
        if self.mounted.get() == Mounted::NoNamespace {
            return Ok(()); // no namespace
        }
        let _l = self.lock.lock().await;
        self.idx.borrow_mut().n = 0;
        self.used.set(0);
        self.failed.set(false); // a snapshot starts the log afresh
        let mut g = ssd.ftl.lock().await;
        let mut st = self.st.borrow_mut();
        let r = self.compact(ssd, &mut g, &mut st, u8::from(ssd.nvme.kv.ednek.get())).await;
        drop(st);
        self.publish();
        r.map_err(|e| self.fail_rewrite(e))
    }

    async fn save_config(&self, ssd: &Ssd) -> Result<(), NvmeStatus> {
        let _l = self.lock.lock().await;
        let v = [u8::from(ssd.nvme.kv.ednek.get())];
        let r = self.record(ssd, &[Part::Bytes(&rec_hdr(R_CFG, 0, 1)), Part::Bytes(&v)], REC_HDR + 1, 0).await;
        self.publish();
        r.map(|_| ())
    }

    async fn put(&self, ssd: &Ssd, key: &[u8], val: Stage, so: u32, cap: u64) -> Result<(), NvmeStatus> {
        let _l = self.lock.lock().await;
        let old = self.idx.borrow().get(key).map(|s| s.vlen as usize);
        match old {
            None if so & SO_ONLY_IF_EXISTS != 0 => return Err(NvmeStatus::KV_KEY_DOES_NOT_EXIST),
            Some(_) if so & SO_ONLY_IF_NEW != 0 => return Err(NvmeStatus::KV_KEY_EXISTS),
            _ => {}
        }
        let nu = self.used.get() - old.map_or(0, |v| (key.len() + v) as u64) + (key.len() + val.len) as u64;
        if nu > cap.min(KV_CAPACITY) || (old.is_none() && self.idx.borrow().n >= KV_NAND_MAX_KEYS) {
            return Err(NvmeStatus::CAPACITY_EXCEEDED);
        }
        let h = rec_hdr(R_PUT, key.len(), val.len);
        let r = self.record(ssd, &[Part::Bytes(&h), Part::Bytes(key), Part::Staged(val)], REC_HDR + key.len() + val.len, key.len()).await;
        if let Ok(pos) = r {
            self.idx.borrow_mut().commit(key, pos, val.len);
            self.used.set(nu);
        }
        self.publish();
        r.map(|_| ())
    }

    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn get(&self, ssd: &Ssd, key: &[u8], dst: Stage) -> Result<usize, NvmeStatus> {
        let _l = self.lock.lock().await; // no compaction moves the value meanwhile
        let (pos, vlen) = {
            let idx = self.idx.borrow();
            let sl = idx.get(key).ok_or(NvmeStatus::KV_KEY_DOES_NOT_EXIST)?;
            (sl.pos, sl.vlen as usize)
        };
        let len = vlen.min(dst.len);
        let mut m = ssd.ftl.lock().await;
        let mut st = self.st.borrow_mut();
        let st = &mut *st;
        let (mut p, mut done) = (pos, 0usize);
        while done < len {
            let (seq, off) = (p / PAY, (p % PAY) as usize);
            read_page(&mut m, seq, st.ns_gen, &mut st.rd).await.ok_or(NvmeStatus::KV_UNRECOVERED_ERROR)?;
            let n = (len - done).min(KV_LOG_PAYLOAD - off);
            ssd.mem.borrow_mut().dev[dst.off + done..dst.off + done + n].copy_from_slice(&st.rd[KV_LOG_HDR + off..KV_LOG_HDR + off + n]);
            (p, done) = (p + n as u64, done + n);
        }
        Ok(vlen)
    }

    async fn delete(&self, ssd: &Ssd, key: &[u8]) -> Result<bool, NvmeStatus> {
        let _l = self.lock.lock().await;
        let Some(vlen) = self.idx.borrow().get(key).map(|s| u64::from(s.vlen)) else { return Ok(false) };
        let r = self.record(ssd, &[Part::Bytes(&rec_hdr(R_DEL, key.len(), 0)), Part::Bytes(key)], REC_HDR + key.len(), key.len()).await;
        if r.is_ok() {
            let mut idx = self.idx.borrow_mut();
            if let Ok(i) = idx.find(key) {
                idx.remove(i);
            }
            drop(idx);
            self.used.set(self.used.get() - key.len() as u64 - vlen);
        }
        self.publish();
        r.map(|_| true)
    }

    async fn exists(&self, _ssd: &Ssd, key: &[u8]) -> Result<bool, NvmeStatus> {
        Ok(self.idx.borrow().get(key).is_some())
    }

    async fn list(&self, _ssd: &Ssd, from: &[u8], each: &mut dyn FnMut(&[u8]) -> bool) -> Result<(), NvmeStatus> {
        let idx = self.idx.borrow();
        // List starts at the key given (KV 1.0e 3.2.2): inclusive
        let first = idx.live().partition_point(|s| s.key() < from);
        for s in &idx.live()[first..] {
            if !each(s.key()) {
                break;
            }
        }
        Ok(())
    }

    fn len(&self) -> usize {
        self.keys.get()
    }
    fn bytes_used(&self) -> u64 {
        self.used.get()
    }
    fn mounted(&self) -> bool {
        self.mounted.get() != Mounted::No
    }

    fn remount(&self) {
        self.mounted.set(Mounted::No);
        self.failed.set(false); // a log read with the wrong keys looked damaged: the replay decides again
    }
    fn failed(&self) -> bool {
        self.failed.get()
    }
}

impl Ssd {
    /// The NAND key-value log: what the last mount found and how full the ring is (tests and the shell).
    #[must_use]
    pub fn kv_log_stats(&self) -> KvLogStats {
        self.nvme.kv.be.log_stats()
    }
}
