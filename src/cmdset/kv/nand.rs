//! The key-value stores on the drive's own flash (Cargo feature `kv-nand`): one log that every key-value namespace shares.
//!
//! The index (keys, value lengths, where each value is) is in RAM; the values, and everything that makes the store persistent, are a
//! **record log** in `KV_LOG_PAGES` hidden LBAs of the FTL (`KV_LBA_BASE..`, never reachable by a host command).  Every Store, Delete and
//! setting change appends a record and returns when the page(s) holding it are programmed: there is no volatile KV write cache.  A Retrieve
//! reads the value from the log pages.  At power-up the log is replayed to rebuild the index (keys, lengths and positions only).
//!
//! **Pages.** The log is a ring: page number (sequence) `s` lives at LBA `KV_LBA_BASE + s % KV_LOG_PAGES`.  A page is `KV_LOG_HDR` header
//! bytes (magic, CRC-32C over the rest, `seq`, `start`, `snap_from`, `used`) and `KV_LOG_PAYLOAD` bytes of the record stream; records
//! straddle pages.  The page being filled is written again (same LBA, a new physical page in the FTL) each time a record is appended, with
//! a larger `used`: the FTL's page write is atomic, so a power cut leaves the previous version.
//!
//! **Records:** `tag u8, klen u8, vlen u32 (LE), ns u32 (LE), key, value`, where `ns` is the namespace's tag (`KvNs::tag`: its NSID and
//! generation, so a namespace created again never sees the keys of the one deleted before it): PUT (1), DEL (2, no value), CFG (3, one
//! value byte: bit 0 EDNEK), DROP (4, no key or value: the namespace's keys are gone).  A mount keeps the records of the namespaces the
//! table holds and drops the others'.
//!
//! **Compaction.** `start` is the oldest page a mount must replay.  When the ring is nearly full the live stores are written again as a
//! *snapshot* (for each namespace in tag order its CFG, then its keys in order, each value copied from its old pages) beginning on a fresh
//! page `K`.  The snapshot's pages carry
//! `snap_from = K` and the old `start`; the page that completes it carries `start = K` and no `snap_from`, and so commits it in one page write.
//! A mount whose newest page is marked `snap_from = K` knows the snapshot was cut short and replays only the pages before `K`.  Afterwards
//! the old pages are trimmed.  Format NVM, Sanitize and deleting a namespace drop its keys and compact, so its old pages are trimmed.
//!
//! **Mount.** Scan the ring for the valid page with the highest sequence; take `start` (and `snap_from`) from it; replay
//! pages `start..` while they are valid and in sequence; stop at the first incomplete or malformed record.  That is where appending resumes;
//! every other page of the ring is trimmed so that a later mount cannot mistake it for newer.
//!
//! A write error marks the store failed: later writes answer Unrecovered Error until a Format or the next power cycle.
//!
//! Limits: keys of 1..=16 bytes, values up to `KV_MAX_VALUE`, `KV_NAND_MAX_KEYS` keys in all, and namespaces of at most `KV_CAPACITY` bytes
//! together (the ring is sized for a snapshot of that much: a create that would pass it is refused).

use alloc::boxed::Box;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::ftl::FtlError;
use crate::nvme::{pool_index, NvmeStatus, NS_DYN_COUNT};
use crate::sync::{FifoGuard, FifoLock};
use crate::system::Ssd;
use crate::util::bytes::{get_u32, get_u64, put_u32, put_u64};
use crate::util::crc::crc32c;


use super::backend::{tag_index, KvBackend, KvLimits, KvNs, Stage, StoreIf};

const MAGIC: u32 = 0x4B56_4C32; // "KVL2": the shared log (pages of the one-namespace log, "KVLG", are not read)
/// `snap_from` of a page written outside a snapshot.
const NO_SNAPSHOT: u64 = u64::MAX;
const N: u64 = KV_LOG_PAGES as u64;
const PAY: u64 = KV_LOG_PAYLOAD as u64;

const R_PUT: u8 = 1;
const R_DEL: u8 = 2;
const R_CFG: u8 = 3;
const R_DROP: u8 = 4;
const REC_HDR: usize = 10;

// The page header: byte offsets of its fields (all little endian); the CRC-32C covers everything from `H_SEQ` to the end of the page.
const H_MAGIC: usize = 0;
const H_CRC: usize = 4;
const H_SEQ: usize = 8;
const H_START: usize = 16;
const H_SNAP: usize = 24;
const H_USED: usize = 32;
const H_END: usize = 36;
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
    /// The namespace's tag.
    ns: u32,
    key: [u8; KV_MAX_KEY_LEN],
    klen: u8,
    vlen: u32,
    /// Stream position of the value: page `pos / KV_LOG_PAYLOAD`, offset `pos % KV_LOG_PAYLOAD` of its payload.
    pos: u64,
}

impl Slot {
    const EMPTY: Slot = Slot { ns: 0, key: [0; KV_MAX_KEY_LEN], klen: 0, vlen: 0, pos: 0 };
    fn key(&self) -> &[u8] {
        &self.key[..self.klen as usize]
    }
}

/// The keys of every namespace, by namespace tag and then in ascending byte-string order (each namespace's keys are contiguous), allocated
/// once.
struct Index {
    slots: Box<[Slot]>,
    n: usize,
    /// Per pool NSID (`tag_index` of a slot's tag): its keys and their bytes of keys + values, and the bytes of all.  Kept as keys
    /// come and go, so a Store and `publish` read them instead of walking the index; exact once a mount has left one generation per NSID.
    keys: [usize; NS_DYN_COUNT as usize],
    bytes: [u64; NS_DYN_COUNT as usize],
    total: u64,
}

/// Bytes a slot's key + value take.
fn slot_bytes(s: &Slot) -> u64 {
    u64::from(s.klen) + u64::from(s.vlen)
}

impl Index {
    fn new() -> Self {
        const N: usize = NS_DYN_COUNT as usize;
        Index { slots: alloc::vec![Slot::EMPTY; KV_NAND_MAX_KEYS].into_boxed_slice(), n: 0, keys: [0; N], bytes: [0; N], total: 0 }
    }
    /// Forget every key.
    fn clear(&mut self) {
        self.n = 0;
        self.keys.fill(0);
        self.bytes.fill(0);
        self.total = 0;
    }
    /// `key`'s slot in namespace `ns`.
    fn get(&self, ns: u32, key: &[u8]) -> Option<&Slot> {
        self.find(ns, key).ok().map(|i| &self.slots[i])
    }
    fn live(&self) -> &[Slot] {
        &self.slots[..self.n]
    }
    /// The keys of namespace `ns`.
    fn of(&self, ns: u32) -> &[Slot] {
        let a = self.live().partition_point(|s| s.ns < ns);
        let b = self.live().partition_point(|s| s.ns <= ns);
        &self.live()[a..b]
    }
    /// `Ok(index)` of `key` in `ns`, or `Err(index)` where it would go.
    fn find(&self, ns: u32, key: &[u8]) -> Result<usize, usize> {
        self.live().binary_search_by(|s| s.ns.cmp(&ns).then_with(|| s.key().cmp(key)))
    }
    /// Bind `key` of `ns` to the `len`-byte value at stream position `pos`.  The caller has checked there is room for a new key.
    fn commit(&mut self, ns: u32, key: &[u8], pos: u64, len: usize) {
        let i = match self.find(ns, key) {
            Ok(i) => {
                let old = self.slots[i];
                self.count_out(&old); // the old value goes
                i
            }
            Err(i) => {
                self.slots.copy_within(i..self.n, i + 1);
                self.n += 1;
                let mut sl = Slot::EMPTY;
                sl.ns = ns;
                sl.key[..key.len()].copy_from_slice(key);
                sl.klen = key.len() as u8; // at most KV_MAX_KEY_LEN (16)
                self.slots[i] = sl;
                i
            }
        };
        self.slots[i].pos = pos;
        self.slots[i].vlen = len as u32; // at most KV_MAX_VALUE
        let new = self.slots[i];
        self.count_in(&new);
    }
    fn remove(&mut self, i: usize) {
        let s = self.slots[i];
        self.count_out(&s);
        self.slots.copy_within(i + 1..self.n, i);
        self.n -= 1;
    }
    /// Count slot `s` into its namespace's counters and the total.
    fn count_in(&mut self, s: &Slot) {
        let b = slot_bytes(s);
        if let Some(i) = tag_index(s.ns) {
            self.keys[i] += 1;
            self.bytes[i] += b;
        }
        self.total += b;
    }
    /// Take slot `s` out of the counters (it was counted in).
    fn count_out(&mut self, s: &Slot) {
        let b = slot_bytes(s);
        if let Some(i) = tag_index(s.ns) {
            self.keys[i] -= 1;
            self.bytes[i] -= b;
        }
        self.total -= b;
    }
    /// Forget every key of `ns`.
    fn drop_ns(&mut self, ns: u32) {
        self.keep(|t| t != ns);
    }
    /// Keep only the keys of the namespaces `keep` accepts.
    fn keep(&mut self, keep: impl Fn(u32) -> bool) {
        let mut w = 0;
        for r in 0..self.n {
            let s = self.slots[r];
            if keep(s.ns) {
                self.slots[w] = s;
                w += 1;
            } else {
                self.count_out(&s);
            }
        }
        self.n = w;
    }
    /// Bytes of keys + values of `ns`.
    fn used(&self, ns: u32) -> u64 {
        tag_index(ns).map_or(0, |i| self.bytes[i])
    }
    /// Bytes of keys + values of every namespace.
    fn used_all(&self) -> u64 {
        self.total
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
            page: alloc::vec![0u8; PAGE_SIZE].into_boxed_slice(),
            rd: alloc::vec![0u8; PAGE_SIZE].into_boxed_slice(),
        }
    }
    fn pages_in_use(&self) -> u64 {
        self.head - self.start + 1
    }
    /// An empty log at sequence 0.
    fn reset(&mut self) {
        self.start = 0;
        self.head = 0;
        self.fill = 0;
        self.snap_from = None;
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
    })
}

fn rec_hdr(tag: u8, ns: u32, klen: usize, vlen: usize) -> [u8; REC_HDR] {
    // klen is at most KV_MAX_KEY_LEN and vlen at most KV_MAX_VALUE: neither cast truncates
    let mut h = [tag, klen as u8, 0, 0, 0, 0, 0, 0, 0, 0];
    put_u32(&mut h, 2, vlen as u32);
    put_u32(&mut h, 6, ns);
    h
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

/// Read page `seq` into `buf`: `None` if it is not there (unmapped, unreadable, another page).
async fn read_page(m: &mut crate::media::SealedMedia, seq: u64, buf: &mut [u8]) -> Option<Hdr> {
    let l = lba(seq);
    if !m.is_mapped(l) || m.read(l, buf).await.is_err() {
        return None;
    }
    parse_hdr(buf).filter(|h| h.seq == seq)
}

/// The namespaces whose records the log holds, by tag, with their configuration bytes: at most one per pool NSID.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Cfgs {
    /// Per pool NSID (`pool_index` of the tag's NSID byte): the tag the log holds there and its configuration byte.
    e: [Option<(u32, u8)>; NS_DYN_COUNT as usize],
}

impl Cfgs {
    /// `(tag, cfg)` of each namespace, in tag order (= NSID order).
    fn iter(&self) -> impl Iterator<Item = (u32, u8)> + '_ {
        self.e.iter().flatten().copied()
    }
    fn get(&self, ns: u32) -> Option<u8> {
        self.e[tag_index(ns)?].filter(|e| e.0 == ns).map(|e| e.1)
    }
    /// Set `ns`'s byte, replacing an older generation of its NSID (a tag of no pool NSID has no slot: replay refuses such records).
    fn set(&mut self, ns: u32, v: u8) {
        if let Some(i) = tag_index(ns) {
            self.e[i] = Some((ns, v));
        }
    }
    fn remove(&mut self, ns: u32) {
        self.retain(|t| t != ns);
    }
    fn retain(&mut self, keep: impl Fn(u32) -> bool) {
        for e in &mut self.e {
            if e.is_some_and(|(t, _)| !keep(t)) {
                *e = None;
            }
        }
    }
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
    /// The namespaces the log has (a CFG or a key since their last DROP) and their configuration bytes.
    cfgs: &'a mut Cfgs,
    field: Field,
    hdr: [u8; REC_HDR],
    hn: usize,
    tag: u8,
    ns: u32,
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
    fn new(idx: &'a mut Index, cfgs: &'a mut Cfgs) -> Self {
        Replay { idx, cfgs, field: Field::Header, hdr: [0; REC_HDR], hn: 0, tag: 0, ns: 0, klen: 0, vlen: 0, key: [0; KV_MAX_KEY_LEN], kn: 0, vn: 0, vpos: 0, seq: 0, records: 0, bad: false }
    }

    /// The header is complete: check it.  `false` = malformed.
    fn begin(&mut self) -> bool {
        self.tag = self.hdr[0];
        self.klen = self.hdr[1] as usize;
        self.vlen = get_u32(&self.hdr, 2) as usize;
        self.ns = get_u32(&self.hdr, 6);
        let key_ok = (1..=KV_MAX_KEY_LEN).contains(&self.klen);
        let ok = match self.tag {
            R_PUT => key_ok && self.vlen <= KV_MAX_VALUE,
            R_DEL => key_ok && self.vlen == 0,
            R_CFG => self.klen == 0 && self.vlen == 1,
            R_DROP => self.klen == 0 && self.vlen == 0,
            _ => false,
        } && tag_index(self.ns).is_some(); // every record is a pool NSID's
        (self.kn, self.vn, self.field) = (0, 0, Field::Key);
        ok
    }

    /// Apply the finished record.  `false` = it cannot be (the log is damaged).
    fn finish(&mut self) -> bool {
        let key = &self.key[..self.klen];
        let ns = self.ns;
        match self.tag {
            R_PUT => {
                if self.idx.find(ns, key).is_err() && self.idx.n >= KV_NAND_MAX_KEYS {
                    return false;
                }
                self.idx.commit(ns, key, self.vpos, self.vlen);
            }
            R_DEL => {
                if let Ok(i) = self.idx.find(ns, key) {
                    self.idx.remove(i);
                }
            }
            R_DROP => {
                self.idx.drop_ns(ns);
                self.cfgs.remove(ns);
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
                        self.cfgs.set(self.ns, b[pos]);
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

/// The key-value backend kept in a record log on the drive's flash (feature `kv-nand`), shared by every key-value namespace.
///
/// `idx`, `cfgs` and `st` are borrowed across flash awaits by the paths that hold `lock`; whatever reads the store without the lock (the
/// shell, Identify's NUSE, `Debug`) reads the `Cell`s, which are brought up to date when each locked operation ends.
pub struct NandKv {
    idx: RefCell<Index>,
    /// The namespaces the log holds and their configuration bytes.
    cfgs: RefCell<Cfgs>,
    st: RefCell<LogState>,
    /// Held by every path that writes the log or reads values from it.
    lock: FifoLock,
    /// A mount has run since power-up (or since `remount`).
    mounted: Cell<bool>,
    /// Counts `remount`s: a mount that saw it change while it replayed read a table that was replaced meanwhile, and replays again.
    epoch: Cell<u32>,
    failed: Cell<bool>,
    /// Per pool NSID: keys and bytes used (the index's counters), as of the end of the last locked operation.
    keys: Cell<[usize; NS_DYN_COUNT as usize]>,
    used: Cell<[u64; NS_DYN_COUNT as usize]>,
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

    /// Write the live stores (each namespace's CFG, then its keys) as a snapshot and retire the old log.  The caller holds the lock.  An
    /// error means the snapshot was not committed: the old log and the index are as they were.
    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn compact(&self, ssd: &Ssd, m: &mut crate::media::SealedMedia, st: &mut LogState) -> Result<(), FtlError> {
        let old_start = st.start;
        if st.fill > 0 {
            st.head += 1; // the snapshot begins on a page of its own
            st.fill = 0;
            st.page.fill(0);
        }
        let k = st.head;
        st.snap_from = Some(k);
        let cfgs = *self.cfgs.borrow();
        {
            // each value is read from its old pages (still there: they are trimmed only after the commit below) into the read buffer
            let mut rd = core::mem::take(&mut st.rd);
            let r = async {
                let idx = self.idx.borrow();
                for (ns, cfg) in cfgs.iter() {
                    Self::append(ssd, m, st, &[Part::Bytes(&rec_hdr(R_CFG, ns, 0, 1)), Part::Bytes(&[cfg])]).await?;
                    for sl in idx.of(ns) {
                        Self::append(ssd, m, st, &[Part::Bytes(&rec_hdr(R_PUT, ns, sl.klen as usize, sl.vlen as usize)), Part::Bytes(sl.key())]).await?;
                        let (mut p, mut left) = (sl.pos, sl.vlen as usize);
                        while left > 0 {
                            let (seq, off) = (p / PAY, (p % PAY) as usize);
                            if read_page(m, seq, &mut rd).await.is_none() {
                                return Err(FtlError::Media); // the log is damaged
                            }
                            let n = left.min(KV_LOG_PAYLOAD - off);
                            Self::append(ssd, m, st, &[Part::Bytes(&rd[KV_LOG_HDR + off..KV_LOG_HDR + off + n])]).await?;
                            (p, left) = (p + n as u64, left - n);
                        }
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
        // the index points at the copies: the snapshot's layout gives their positions (per namespace its CFG, then each key's header, key
        // and value; the index has the namespaces in the same tag order)
        {
            let mut idx = self.idx.borrow_mut();
            debug_assert!(idx.live().iter().all(|s| cfgs.get(s.ns).is_some()), "every key's namespace has its settings");
            let mut p = k * PAY;
            let mut last: Option<u32> = None;
            let n = idx.n;
            for sl in &mut idx.slots[..n] {
                if last != Some(sl.ns) {
                    p += (REC_HDR + 1) as u64; // the namespace's CFG
                    last = Some(sl.ns);
                }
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
                self.compact(ssd, &mut g, &mut st).await?;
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
                if read_page(&mut g, st.head, &mut st.rd).await.is_none() {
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

    /// Rewrite the log as a snapshot of what the index holds now (a namespace's keys dropped, created or formatted): the old pages, and so
    /// the dropped keys, are trimmed.  A rewrite that works also clears a write failure.  The caller holds the lock.
    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn rewrite(&self, ssd: &Ssd) -> Result<(), NvmeStatus> {
        let mut g = ssd.ftl.lock().await;
        let mut st = self.st.borrow_mut();
        let r = self.compact(ssd, &mut g, &mut st).await;
        drop(st);
        match r {
            Ok(()) => {
                self.failed.set(false);
                Ok(())
            }
            Err(e) => {
                // the index no longer matches the log: writes are refused until a rewrite works
                self.failed.set(true);
                Err(status(e))
            }
        }
    }

    /// Replay the log, keeping the namespaces whose tags `live` holds.  The caller holds the lock.
    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn replay(&self, ssd: &Ssd, live: &[KvNs]) {
        let mut m = ssd.ftl.lock().await;
        let mut st = self.st.borrow_mut();
        let st = &mut *st;
        let mut ms = KvMountStats::default();
        let mut idx = self.idx.borrow_mut();
        let mut cfgs = self.cfgs.borrow_mut();
        idx.clear();
        *cfgs = Cfgs::default();
        st.reset();

        // 1. the newest valid page
        let mut best: Option<Hdr> = None;
        for pos in 0..N {
            if !m.is_mapped(lba(pos)) || m.read(lba(pos), &mut st.rd).await.is_err() {
                continue;
            }
            ms.pages_read += 1;
            if let Some(h) = parse_hdr(&st.rd) {
                if h.seq % N == pos && best.is_none_or(|b| h.seq > b.seq) {
                    best = Some(h);
                }
            }
        }

        // 2. replay start..end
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
            let mut rp = Replay::new(&mut idx, &mut cfgs);
            head = b.start;
            let mut s = b.start;
            while s < end {
                let Some(h) = read_page(&mut m, s, &mut st.rd).await else {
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
        }
        // the namespaces the table no longer holds (deleted, or created anew) are not served; the next compaction leaves them out
        let is_live = |t: u32| live.iter().any(|n| n.tag() == t);
        idx.keep(is_live);
        cfgs.retain(is_live);
        for ns in live {
            // one the log has no record of (created, and its first record lost) is there, empty, with its settings at 0
            let cfg = cfgs.get(ns.tag()).unwrap_or_else(|| {
                cfgs.set(ns.tag(), 0);
                0
            });
            ssd.nvme.kv.set_ednek(ns.nsid, cfg & 1 != 0);
        }
        drop((idx, cfgs));

        // 3. the page appending resumes in (its records so far), and every other page of the ring trimmed
        st.head = head;
        st.fill = fill;
        if fill > 0 && read_page(&mut m, head, &mut st.rd).await.is_some() {
            ms.pages_read += 1;
            st.page[KV_LOG_HDR..KV_LOG_HDR + fill].copy_from_slice(&st.rd[KV_LOG_HDR..KV_LOG_HDR + fill]);
        }
        for pos in 0..N {
            let in_log = best.is_some() && (pos + N - st.start % N) % N <= head - st.start;
            if !in_log && m.is_mapped(lba(pos)) {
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
        {
            let idx = self.idx.borrow();
            self.keys.set(idx.keys);
            self.used.set(idx.bytes);
        }
        self.pages_in_use.set(self.st.borrow().pages_in_use());
    }

    /// Mount (a no-op once mounted), then hold the lock.  Every operation on the log begins so: one that ran on a log it has not replayed
    /// would append at, or rewrite from, sequence 0 over the pages that hold the stores.
    async fn locked(&self, ssd: &Ssd) -> FifoGuard<'_> {
        self.mount(ssd).await;
        self.lock.lock().await
    }

    /// The log's mount statistics and how full its ring is.  Never borrows the log, so it is safe while an operation is in flight.
    #[must_use]
    pub fn log_stats(&self) -> KvLogStats {
        KvLogStats { mount: self.stats.get(), pages_in_use: self.pages_in_use.get(), ring_pages: KV_LOG_PAGES }
    }
}

impl core::fmt::Debug for NandKv {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let keys: usize = self.keys.get().iter().sum();
        f.debug_struct("NandKv").field("keys", &keys).field("failed", &self.failed.get()).field("log", &self.log_stats()).finish_non_exhaustive()
    }
}

impl KvBackend for NandKv {
    const NAME: &'static str = "log on the drive's NAND";
    const LIMITS: KvLimits = KvLimits { max_key_len: KV_MAX_KEY_LEN, max_value_len: KV_MAX_VALUE, max_keys: core::num::NonZeroUsize::new(KV_NAND_MAX_KEYS) };
    /// Nothing: the stores are on the flash and are replayed from there.
    type Persist = ();
    /// The ring is sized for a snapshot of `KV_CAPACITY` bytes of keys + values: every namespace's together.
    const SHARED_CAP: Option<u64> = Some(KV_CAPACITY);

    fn new() -> Self {
        NandKv {
            idx: RefCell::new(Index::new()),
            cfgs: RefCell::new(Cfgs::default()),
            st: RefCell::new(LogState::new()),
            lock: FifoLock::new(),
            mounted: Cell::new(false),
            epoch: Cell::new(0),
            failed: Cell::new(false),
            keys: Cell::new([0; NS_DYN_COUNT as usize]),
            used: Cell::new([0; NS_DYN_COUNT as usize]),
            pages_in_use: Cell::new(1),
            stats: Cell::new(KvMountStats::default()),
        }
    }
    fn into_persist(self) {}
    fn restore(&self, _p: ()) {}

    async fn mount(&self, ssd: &Ssd) {
        // once: from then on start / stop keep the log in step with the table (and `remount` asks again when the table is restored)
        if self.mounted.get() {
            return;
        }
        let _l = self.lock.lock().await;
        if self.mounted.get() {
            return;
        }
        // the table can be replaced while the replay waits on the flash (the NOR boot restores it, and calls `remount`): replay again
        // with the new one until a replay ends with the table it began with
        loop {
            let epoch = self.epoch.get();
            let live: alloc::vec::Vec<KvNs> = ssd.kv_namespaces().collect();
            self.replay(ssd, &live).await;
            if self.epoch.get() == epoch {
                break;
            }
        }
        self.mounted.set(true);
        self.publish();
    }

    async fn start(&self, ssd: &Ssd, ns: KvNs) -> Result<(), NvmeStatus> {
        let _l = self.locked(ssd).await;
        // whatever any generation of this NSID left goes, as its settings slot is taken over: the index then holds only namespaces with
        // settings, which the snapshot's layout counts on
        self.idx.borrow_mut().keep(|t| tag_index(t) != tag_index(ns.tag()));
        self.cfgs.borrow_mut().set(ns.tag(), 0);
        // a DROP (whatever a namespace of this tag left) and its settings; a store that refuses writes is rewritten instead, which clears that
        let r = if self.failed.get() {
            self.rewrite(ssd).await
        } else {
            let h = rec_hdr(R_DROP, ns.tag(), 0, 0);
            let c = rec_hdr(R_CFG, ns.tag(), 0, 1);
            self.record(ssd, &[Part::Bytes(&h), Part::Bytes(&c), Part::Bytes(&[0])], 2 * REC_HDR + 1, 0).await.map(|_| ())
        };
        if r.is_err() {
            self.cfgs.borrow_mut().remove(ns.tag()); // the create fails: the namespace never was
        }
        self.publish();
        r
    }

    async fn stop(&self, ssd: &Ssd, ns: KvNs) {
        let _l = self.locked(ssd).await;
        self.idx.borrow_mut().drop_ns(ns.tag());
        self.cfgs.borrow_mut().remove(ns.tag());
        // the rewrite trims the pages that held its keys (a failed one leaves them to the next mount, which drops them)
        let _ = self.rewrite(ssd).await;
        self.publish();
    }

    async fn clear(&self, ssd: &Ssd, ns: KvNs) -> Result<(), NvmeStatus> {
        let _l = self.locked(ssd).await;
        if self.cfgs.borrow().get(ns.tag()).is_none() {
            return Ok(()); // no such namespace in the log
        }
        self.idx.borrow_mut().drop_ns(ns.tag());
        let r = self.rewrite(ssd).await;
        self.publish();
        r
    }

    async fn save_config(&self, ssd: &Ssd, ns: KvNs, cfg: u8) -> Result<(), NvmeStatus> {
        let _l = self.locked(ssd).await;
        let r = self.record(ssd, &[Part::Bytes(&rec_hdr(R_CFG, ns.tag(), 0, 1)), Part::Bytes(&[cfg])], REC_HDR + 1, 0).await;
        if r.is_ok() {
            self.cfgs.borrow_mut().set(ns.tag(), cfg);
        }
        self.publish();
        r.map(|_| ())
    }

    async fn put(&self, ssd: &Ssd, ns: KvNs, key: &[u8], val: Stage, cond: StoreIf) -> Result<(), NvmeStatus> {
        let _l = self.locked(ssd).await;
        let t = ns.tag();
        let (old, used, all, n) = {
            let idx = self.idx.borrow();
            (idx.get(t, key).map(|s| s.vlen as usize), idx.used(t), idx.used_all(), idx.n)
        };
        cond.check(old.is_some())?;
        let old_bytes = old.map_or(0, |v| (key.len() + v) as u64);
        let new_bytes = (key.len() + val.len) as u64;
        // the namespace's own capacity, and what the ring holds for all of them
        if used - old_bytes + new_bytes > ns.cap || all - old_bytes + new_bytes > KV_CAPACITY || (old.is_none() && n >= KV_NAND_MAX_KEYS) {
            return Err(NvmeStatus::CAPACITY_EXCEEDED);
        }
        let h = rec_hdr(R_PUT, t, key.len(), val.len);
        let r = self.record(ssd, &[Part::Bytes(&h), Part::Bytes(key), Part::Staged(val)], REC_HDR + key.len() + val.len, key.len()).await;
        if let Ok(pos) = r {
            self.idx.borrow_mut().commit(t, key, pos, val.len);
        }
        self.publish();
        r.map(|_| ())
    }

    #[allow(clippy::await_holding_refcell_ref)] // `st` / `idx` stay borrowed across the flash awaits: the caller holds `lock`
    async fn get(&self, ssd: &Ssd, ns: KvNs, key: &[u8], dst: Stage) -> Result<usize, NvmeStatus> {
        let _l = self.locked(ssd).await; // no compaction moves the value meanwhile
        let (pos, vlen) = {
            let idx = self.idx.borrow();
            let sl = idx.get(ns.tag(), key).ok_or(NvmeStatus::KV_KEY_DOES_NOT_EXIST)?;
            (sl.pos, sl.vlen as usize)
        };
        let len = vlen.min(dst.len);
        let mut m = ssd.ftl.lock().await;
        let mut st = self.st.borrow_mut();
        let st = &mut *st;
        let (mut p, mut done) = (pos, 0usize);
        while done < len {
            let (seq, off) = (p / PAY, (p % PAY) as usize);
            read_page(&mut m, seq, &mut st.rd).await.ok_or(NvmeStatus::KV_UNRECOVERED_ERROR)?;
            let n = (len - done).min(KV_LOG_PAYLOAD - off);
            ssd.mem.borrow_mut().dev[dst.off + done..dst.off + done + n].copy_from_slice(&st.rd[KV_LOG_HDR + off..KV_LOG_HDR + off + n]);
            (p, done) = (p + n as u64, done + n);
        }
        Ok(vlen)
    }

    async fn delete(&self, ssd: &Ssd, ns: KvNs, key: &[u8]) -> Result<bool, NvmeStatus> {
        let _l = self.locked(ssd).await;
        let t = ns.tag();
        if self.idx.borrow().get(t, key).is_none() {
            return Ok(false);
        }
        let r = self.record(ssd, &[Part::Bytes(&rec_hdr(R_DEL, t, key.len(), 0)), Part::Bytes(key)], REC_HDR + key.len(), key.len()).await;
        if r.is_ok() {
            let mut idx = self.idx.borrow_mut();
            if let Ok(i) = idx.find(t, key) {
                idx.remove(i);
            }
        }
        self.publish();
        r.map(|_| true)
    }

    async fn exists(&self, _ssd: &Ssd, ns: KvNs, key: &[u8]) -> Result<bool, NvmeStatus> {
        Ok(self.idx.borrow().get(ns.tag(), key).is_some())
    }

    async fn list(&self, _ssd: &Ssd, ns: KvNs, from: &[u8], each: &mut dyn FnMut(&[u8]) -> bool) -> Result<(), NvmeStatus> {
        let idx = self.idx.borrow();
        let keys = idx.of(ns.tag());
        // List starts at the key given (KV 1.0e 3.2.2): inclusive
        let first = keys.partition_point(|s| s.key() < from);
        for s in &keys[first..] {
            if !each(s.key()) {
                break;
            }
        }
        Ok(())
    }

    fn len(&self, nsid: u32) -> usize {
        pool_index(nsid).map_or(0, |i| self.keys.get()[i])
    }
    fn bytes_used(&self, nsid: u32) -> u64 {
        pool_index(nsid).map_or(0, |i| self.used.get()[i])
    }
    fn mounted(&self) -> bool {
        self.mounted.get()
    }

    fn remount(&self) {
        self.epoch.set(self.epoch.get().wrapping_add(1));
        self.mounted.set(false);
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
