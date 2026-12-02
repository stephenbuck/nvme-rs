//! NVMe **Key Value command set** (CSI 01h), specification revision 1.0e.
//!
//! One key-value namespace, NSID 4 (exists from NVMe 2.0 on).  Keys are 1-16
//! bytes (keys of different length are different keys), values 0-`KV_MAX_VALUE`
//! bytes, at most `KV_MAX_KEYS` keys and `KV_CAPACITY` bytes of keys + values.
//!
//! Commands (I/O): Store 01h, Retrieve 02h, List 06h, Delete 10h, Exist 14h;
//! Identify Namespace (CNS 05h, CSI 01h) with KV format 0; Set/Get Features
//! FID 20h (Key Value Configuration, EDNEK).
//!
//! Persistence: the store lives on the media, so unlike the computational
//! command sets it **survives a power cycle** (as does the NAND).  Format NVM
//! of NSID 4 (or FFFFFFFFh) and Sanitize erase it.
//!
//! Storage: **no heap use per command**.  The index is a sorted table of `KV_MAX_KEYS` slots (key bytes,
//! offset, length) and the values live in one `KV_CAPACITY` byte arena; both are allocated once when the
//! subsystem is built.  A Store copies the value from the worker's staging buffer straight into the arena
//! (a new value goes to the end of the arena; when the end is reached the arena is compacted, which always
//! frees enough because keys + values never exceed `KV_CAPACITY`); Retrieve and List copy back out into the
//! staging buffer.  The PRP pool is not involved: its four pages are for transient transfers, the staging
//! buffers already carry the KV data, and the store itself is state that must outlive any command.
//!
//! Timing: one KV engine timeline.  Every command costs `KV_SETUP_NS` (index
//! lookup).  Store acknowledges once the data is staged (like a cached write)
//! but occupies the engine for the NAND program time of the pages it writes
//! (spread over all dies, `T_PROG_NS` per wave); Retrieve pays one NAND read
//! wave per `NUM_DIES` pages plus the host transfer; List pays per key.

#[path = "log.rs"]
mod log;
pub use log::KvMountStats;
use log::{rec_hdr, Part, REC_HDR, R_DEL, R_PUT};

use alloc::boxed::Box;
#[cfg(feature = "host")]
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::controller::fw::buf_off;
use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_until_ns};
use crate::types::*;

#[cfg(feature = "host")]
pub type Key = Vec<u8>;

/// One key of the index: the key bytes, and where its value is in the arena.
#[derive(Clone, Copy)]
struct Slot {
    key: [u8; KV_MAX_KEY_LEN],
    klen: u8,
    off: u32,
    vlen: u32,
}

impl Slot {
    const EMPTY: Slot = Slot { key: [0; KV_MAX_KEY_LEN], klen: 0, off: 0, vlen: 0 };
    fn key(&self) -> &[u8] {
        &self.key[..self.klen as usize]
    }
}

/// The store: a sorted index and a value arena, allocated once.  What survives a power cycle.
pub struct KvStore {
    slots: Box<[Slot]>,
    n: usize,
    arena: Box<[u8]>,
    /// Arena bytes handed out so far (values are packed up to here; deleted ones leave holes).
    tail: usize,
}

impl KvStore {
    fn new() -> Self {
        KvStore { slots: alloc::vec![Slot::EMPTY; KV_MAX_KEYS].into_boxed_slice(), n: 0, arena: alloc::vec![0u8; KV_CAPACITY as usize + KV_MAX_VALUE].into_boxed_slice(), tail: 0 }
    }

    /// `Ok(index)` of `key`, or `Err(index)` where it would be inserted (keys sort as byte strings).
    fn find(&self, key: &[u8]) -> Result<usize, usize> {
        self.slots[..self.n].binary_search_by(|s| s.key().cmp(key))
    }

    /// Slide the values together, in arena order.
    fn compact(&mut self) {
        let n = self.n;
        let mut order = [0u16; KV_MAX_KEYS];
        for (i, o) in order[..n].iter_mut().enumerate() {
            *o = i as u16;
        }
        let slots = &mut self.slots;
        order[..n].sort_unstable_by_key(|&i| slots[i as usize].off);
        let mut t = 0usize;
        for &i in &order[..n] {
            let sl = &mut slots[i as usize];
            let (o, l) = (sl.off as usize, sl.vlen as usize);
            if o != t {
                self.arena.copy_within(o..o + l, t);
            }
            sl.off = t as u32;
            t += l;
        }
        self.tail = t;
    }

    /// Reserve `len` bytes at the end of the arena (compacting first if it does not fit).  `None` if even a compacted arena has no room.
    fn alloc(&mut self, len: usize) -> Option<usize> {
        if self.tail + len > self.arena.len() {
            self.compact();
        }
        (self.tail + len <= self.arena.len()).then_some(self.tail)
    }

    /// Bind `key` to the `len` bytes at `off` (from `alloc`, filled by the caller); the key's previous value becomes garbage.
    fn commit(&mut self, key: &[u8], off: usize, len: usize) {
        let i = match self.find(key) {
            Ok(i) => i,
            Err(i) => {
                self.slots.copy_within(i..self.n, i + 1);
                self.n += 1;
                let mut sl = Slot::EMPTY;
                sl.key[..key.len()].copy_from_slice(key);
                sl.klen = key.len() as u8;
                self.slots[i] = sl;
                i
            }
        };
        self.slots[i].off = off as u32;
        self.slots[i].vlen = len as u32;
        self.tail = self.tail.max(off + len);
    }

    /// Store `value` under `key` (the caller has checked the key and capacity limits and that the value fits).
    fn put(&mut self, key: &[u8], value: &[u8]) {
        if let Ok(i) = self.find(key) {
            self.slots[i].vlen = 0; // the old value is garbage from here on
        }
        let off = self.alloc(value.len()).expect("the arena holds every value that passed the capacity check");
        self.arena[off..off + value.len()].copy_from_slice(value);
        self.commit(key, off, value.len());
    }

    /// Forget every key (and the values: Format and Sanitize leave none behind).
    fn reset(&mut self) {
        self.n = 0;
        self.tail = 0;
        self.arena.fill(0);
    }

    fn remove(&mut self, i: usize) {
        self.slots.copy_within(i + 1..self.n, i);
        self.n -= 1;
    }

    fn used(&self) -> u64 {
        self.slots[..self.n].iter().map(|s| s.klen as u64 + s.vlen as u64).sum()
    }
}

/// What the controller hands to the next power cycle.  Nothing: the store is on the flash and is replayed from there.
pub struct KvPersist;

pub struct KvState {
    store: RefCell<KvStore>,
    used: Cell<u64>,
    /// Feature 20h bit 0: Error on Delete of Non-Existent Key.
    ednek: Cell<bool>,
    busy: Cell<u64>,
    log: log::Log,
    #[cfg_attr(not(feature = "host"), allow(dead_code))]
    host_buf: Cell<Option<u64>>,
}

impl Default for KvState {
    fn default() -> Self {
        Self::new()
    }
}

impl KvState {
    pub fn new() -> Self {
        KvState {
            store: RefCell::new(KvStore::new()),
            used: Cell::new(0),
            ednek: Cell::new(false),
            busy: Cell::new(0),
            log: log::Log::new(),
            host_buf: Cell::new(None),
        }
    }
    pub fn into_persist(self) -> KvPersist {
        KvPersist
    }
    pub fn restore(&self, _p: KvPersist) {}
    /// What the last mount found.
    pub fn mount_stats(&self) -> KvMountStats {
        self.log.st.borrow().stats
    }
    /// Pages of the ring the log occupies (`head - start + 1`), and the ring size.
    pub fn log_pages(&self) -> (u64, usize) {
        (self.log.st.borrow().pages_in_use(), KV_LOG_PAGES)
    }
    pub fn mounted(&self) -> bool {
        self.log.mounted.get()
    }
    /// A write to the log failed; writes are refused until the next power cycle.
    pub fn failed(&self) -> bool {
        self.log.failed.get()
    }
    pub fn len(&self) -> usize {
        self.store.borrow().n
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    pub fn bytes_used(&self) -> u64 {
        self.used.get()
    }
    pub fn ednek(&self) -> bool {
        self.ednek.get()
    }
    pub fn set_ednek(&self, v: bool) {
        self.ednek.set(v);
    }
}

// ---------------------------------------------------------------------------
// Wire formats (pure)
// ---------------------------------------------------------------------------

/// A KV format descriptor (16 bytes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KvFormat {
    pub max_key_len: u16,
    /// 0 best .. 3 degraded.
    pub rel_perf: u8,
    pub max_value_len: u32,
    /// 0 = no maximum indicated.
    pub max_keys: u32,
}

#[cfg(feature = "host")]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KvIdNs {
    pub nsze: u64,
    pub nuse: u64,
    /// Number of KV formats, 0's based.
    pub nkvf: u8,
    /// Optimal value granularity in bytes.
    pub novg: u32,
    pub formats: Vec<KvFormat>,
}

pub fn kv_format0() -> KvFormat {
    KvFormat {
        max_key_len: KV_MAX_KEY_LEN as u16,
        rel_perf: 0,
        max_value_len: KV_MAX_VALUE as u32,
        max_keys: KV_MAX_KEYS as u32,
    }
}

#[cfg(feature = "host")]
/// Identify Namespace data structure of the KV command set (CNS 05h, CSI 01h).
pub fn build_kv_identify_namespace(nuse: u64) -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_kv_identify_namespace(nuse, &mut v);
    v
}

/// build_kv_identify_namespace into `out` (zero filled, at least 4096 bytes).
pub fn write_kv_identify_namespace(nuse: u64, out: &mut [u8]) {
    let b = &mut out[..4096];
    put_u64(b, 0, KV_CAPACITY); // NSZE
    put_u64(b, 16, nuse); // NUSE
    b[25] = 0; // NKVF: one format
    put_u32(b, 32, PAGE_SIZE as u32); // NOVG
    put_str(b, 48, 16, b"SSDEMU-NS4"); // NGUID, as in the descriptor list
    let f = kv_format0();
    put_u16(b, 72, f.max_key_len); // KVF0
    b[75] = f.rel_perf & 3;
    put_u32(b, 76, f.max_value_len);
    put_u32(b, 80, f.max_keys);
}


#[cfg(feature = "host")]
pub fn parse_kv_identify_namespace(b: &[u8]) -> KvIdNs {
    let n = b[25] as usize + 1;
    let formats = (0..n.min(16))
        .map(|i| {
            let o = 72 + 16 * i;
            KvFormat {
                max_key_len: get_u16(b, o),
                rel_perf: b[o + 3] & 3,
                max_value_len: get_u32(b, o + 4),
                max_keys: get_u32(b, o + 8),
            }
        })
        .collect();
    KvIdNs { nsze: get_u64(b, 0), nuse: get_u64(b, 16), nkvf: b[25], novg: get_u32(b, 32), formats }
}

#[cfg(feature = "host")]
/// List data: number of returned keys (u32), then per key its length (u16), the
/// key, and padding to a 4-byte boundary.
pub fn build_kv_list(keys: &[&[u8]]) -> Vec<u8> {
    let mut b = alloc::vec![0u8; 4];
    put_u32(&mut b, 0, keys.len() as u32);
    for k in keys {
        b.extend_from_slice(&(k.len() as u16).to_le_bytes());
        b.extend_from_slice(k);
        while b.len() % 4 != 0 {
            b.push(0);
        }
    }
    b
}

#[cfg(feature = "host")]
pub fn parse_kv_list(b: &[u8]) -> Vec<Key> {
    let n = get_u32(b, 0) as usize;
    let mut o = 4;
    let mut v = Vec::new();
    for _ in 0..n {
        let l = get_u16(b, o) as usize;
        v.push(b[o + 2..o + 2 + l].to_vec());
        o = (o + 2 + l + 3) & !3;
    }
    v
}

/// Command dwords of a KV command: key in CDW2-3 / CDW14-15 (little endian,
/// byte 0 first), key length in CDW11 bits 7:0.
pub fn kv_cdw(key: &[u8], cdw10: u32, cdw11_hi: u32) -> [u32; 16] {
    let mut k = [0u8; 16];
    let n = key.len().min(16);
    k[..n].copy_from_slice(&key[..n]);
    let d = |i: usize| u32::from_le_bytes([k[i], k[i + 1], k[i + 2], k[i + 3]]);
    let mut c = [0u32; 16];
    c[2] = d(0);
    c[3] = d(4);
    c[14] = d(8);
    c[15] = d(12);
    c[10] = cdw10;
    c[11] = (key.len() as u32 & 0xFF) | cdw11_hi;
    c
}

/// Store option bits (CDW11 bits 15:8).
pub const SO_ONLY_IF_EXISTS: u32 = 1 << 8; // do not store if the key does not exist
pub const SO_ONLY_IF_NEW: u32 = 1 << 9; // do not store if the key exists
pub const SO_NO_COMPRESS: u32 = 1 << 10;

// ---------------------------------------------------------------------------
// Controller side
// ---------------------------------------------------------------------------

use crate::controller::fw::{fail, IoRes};


fn pages(bytes: usize) -> u64 {
    (bytes.div_ceil(PAGE_SIZE)).max(1) as u64
}

impl Ssd {
    /// Reserve the KV engine: returns when the command may finish.  `ack_ns` is
    /// the time after the setup until the command can complete, `occupy_ns`
    /// how long the engine stays busy after the setup (>= ack_ns for writes).
    fn kv_slot(&self, ack_ns: u64, occupy_ns: u64) -> u64 {
        let kv = &self.nvme.kv;
        let start = now_ns().max(kv.busy.get()) + KV_SETUP_NS;
        kv.busy.set(start + occupy_ns.max(ack_ns));
        start + ack_ns
    }

    fn kv_xfer_ns(bytes: usize) -> u64 {
        bytes as u64 * 1000 / KV_BYTES_PER_US
    }

    /// Entry point for the KV opcodes (namespace already known to be NSID 4).
    pub(crate) async fn do_kv(&self, id: usize, sqe: &Sqe) -> IoRes {
        let c = &sqe.cdw;
        let kl = (c[11] & 0xFF) as usize;
        let mut key = [0u8; 16];
        for (i, w) in [c[2], c[3], c[14], c[15]].iter().enumerate() {
            key[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        if kl > KV_MAX_KEY_LEN {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        self.kv_mount().await; // normally done at start-up; a no-op then
        let key: &[u8] = &key[..kl]; // on the stack; only a Store that inserts makes an owned copy
        match sqe.op {
            Op::KvStore => {
                if c[11] >> 11 != 0 {
                    return fail(NvmeStatus::INVALID_FIELD); // reserved bits
                }
                self.fw_kv_store(id, sqe, key).await
            }
            Op::KvRetrieve => {
                if c[11] >> 8 & !1 != 0 {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                self.fw_kv_retrieve(id, sqe, key).await
            }
            Op::KvDelete | Op::KvExist => {
                if c[11] >> 8 != 0 || kl == 0 {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                self.kv_delete_exist(sqe.op, key).await
            }
            _ => {
                if c[11] >> 8 != 0 {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                self.fw_kv_list(id, sqe, key).await
            }
        }
    }

    async fn fw_kv_store(&self, id: usize, sqe: &Sqe, key: &[u8]) -> IoRes {
        let c = &sqe.cdw;
        let vs = c[10] as usize;
        let so = c[11];
        if key.is_empty() {
            return fail(NvmeStatus::KV_INVALID_KEY_SIZE);
        }
        if vs > KV_MAX_VALUE {
            return fail(NvmeStatus::KV_INVALID_VALUE_SIZE);
        }
        if so & SO_ONLY_IF_EXISTS != 0 && so & SO_ONLY_IF_NEW != 0 {
            return fail(NvmeStatus::INVALID_FIELD); // no store could ever satisfy both
        }
        if let Err(s) = self.dma_in(id, sqe, vs).await {
            return (s, 0, 0);
        }
        // ---- one writer at a time: check, log, then update the RAM store, with nobody else in between
        let kv = &self.nvme.kv;
        let _w = kv.log.lock.lock().await;
        let total = key.len() + vs;
        let new_used = {
            let store = kv.store.borrow();
            let old = store.find(key).ok().map(|i| store.slots[i].vlen as usize + key.len());
            match old {
                None if so & SO_ONLY_IF_EXISTS != 0 => return fail(NvmeStatus::KV_KEY_DOES_NOT_EXIST),
                Some(_) if so & SO_ONLY_IF_NEW != 0 => return fail(NvmeStatus::KV_KEY_EXISTS),
                _ => {}
            }
            let nu = kv.used.get() - old.unwrap_or(0) as u64 + total as u64;
            if nu > KV_CAPACITY || (old.is_none() && store.n >= KV_MAX_KEYS) {
                return fail(NvmeStatus::CAPACITY_EXCEEDED);
            }
            nu
        };
        // the record is on the flash before the command completes (and before the store changes: a failed write leaves the old value)
        let h = rec_hdr(R_PUT, key.len(), vs);
        let done = match self.kv_log_record(&[Part::B(&h), Part::B(key), Part::M(buf_off(id), vs)], REC_HDR + total).await {
            Ok(t) => t,
            Err(s) => return fail(s),
        };
        {
            // the value goes from the worker's staging buffer straight into the arena
            let o = buf_off(id);
            let m = self.mem.borrow();
            kv.store.borrow_mut().put(key, &m.dev[o..o + vs]);
        }
        kv.used.set(new_used);
        kv.busy.set(kv.busy.get().max(done));
        let t = self.kv_slot(Self::kv_xfer_ns(total), 0).max(done);
        (Status::Success, t, 0)
    }

    async fn fw_kv_retrieve(&self, id: usize, sqe: &Sqe, key: &[u8]) -> IoRes {
        let hbs = sqe.cdw[10] as usize;
        if key.is_empty() {
            return fail(NvmeStatus::KV_INVALID_KEY_SIZE);
        }
        let (n, vlen, total) = {
            let store = self.nvme.kv.store.borrow();
            let Ok(i) = store.find(key) else {
                return fail(NvmeStatus::KV_KEY_DOES_NOT_EXIST);
            };
            let sl = &store.slots[i];
            let (off, vl) = (sl.off as usize, sl.vlen as usize);
            let n = hbs.min(vl);
            let o = buf_off(id);
            self.mem.borrow_mut().dev[o..o + n].copy_from_slice(&store.arena[off..off + n]);
            (n, vl, key.len() + vl)
        };
        let waves = pages(total).div_ceil(NUM_DIES as u64);
        let t = self.kv_slot(waves * T_READ_NS + Self::kv_xfer_ns(n), waves * T_READ_NS);
        sleep_until_ns(t).await;
        if let Err(s) = self.dma_out(id, sqe, n).await {
            return (s, 0, 0);
        }
        // CQE DW0: the full value size, even when the buffer was smaller
        (Status::Success, 0, vlen as u64)
    }

    async fn kv_delete_exist(&self, op: Op, key: &[u8]) -> IoRes {
        let kv = &self.nvme.kv;
        if op == Op::KvExist {
            let found = kv.store.borrow().find(key).is_ok();
            return if found { (Status::Success, self.kv_slot(0, 0), 0) } else { fail(NvmeStatus::KV_KEY_DOES_NOT_EXIST) };
        }
        let _w = kv.log.lock.lock().await;
        let found = kv.store.borrow().find(key);
        let Ok(i) = found else {
            // EDNEK = 0: deleting a missing key succeeds as if it had been there
            return if kv.ednek.get() { fail(NvmeStatus::KV_KEY_DOES_NOT_EXIST) } else { (Status::Success, self.kv_slot(0, 0), 0) };
        };
        let h = rec_hdr(R_DEL, key.len(), 0);
        let done = match self.kv_log_record(&[Part::B(&h), Part::B(key)], REC_HDR + key.len()).await {
            Ok(t) => t,
            Err(s) => return fail(s),
        };
        let vl = {
            let mut store = kv.store.borrow_mut();
            let vl = store.slots[i].vlen as usize;
            store.remove(i);
            vl
        };
        kv.used.set(kv.used.get() - (key.len() + vl) as u64);
        kv.busy.set(kv.busy.get().max(done));
        (Status::Success, self.kv_slot(0, 0).max(done), 0)
    }

    /// List: the keys *after* `start` (all keys when `start` is empty) in the
    /// controller's (ascending byte-string) order, as many complete keys as fit
    /// in the host buffer.
    async fn fw_kv_list(&self, id: usize, sqe: &Sqe, start: &[u8]) -> IoRes {
        let hbs = (sqe.cdw[10] as usize).min(KV_MAX_VALUE);
        if hbs < 4 {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        // the list is written straight into the worker's staging buffer (no intermediate Vec)
        let o = buf_off(id);
        let (nrk, dlen) = {
            let store = self.nvme.kv.store.borrow();
            // first key after `start`
            let first = if start.is_empty() { 0 } else { store.find(start).map_or_else(|i| i, |i| i + 1) };
            let mut m = self.mem.borrow_mut();
            let out = &mut m.dev[o..o + hbs];
            let (mut size, mut n) = (4usize, 0u32);
            for sl in &store.slots[first..store.n] {
                let k = sl.key();
                let e = (2 + k.len() + 3) & !3;
                if size + e > hbs {
                    break;
                }
                out[size..size + 2].copy_from_slice(&(k.len() as u16).to_le_bytes());
                out[size + 2..size + 2 + k.len()].copy_from_slice(k);
                out[size + 2 + k.len()..size + e].fill(0);
                size += e;
                n += 1;
            }
            out[..4].copy_from_slice(&n.to_le_bytes());
            (n as u64, size)
        };
        let t = self.kv_slot(nrk * KV_LIST_PER_KEY_NS + Self::kv_xfer_ns(dlen), 0);
        sleep_until_ns(t).await;
        if let Err(s) = self.dma_out(id, sqe, dlen).await {
                return (s, 0, 0);
        }
        (Status::Success, 0, 0)
    }

    // ---- admin ------------------------------------------------------------------------

    pub(crate) fn kv_identify_ns(&self, b: &mut [u8]) {
        write_kv_identify_namespace(self.nvme.kv.bytes_used(), b)
    }

    /// Set Features FID 20h.
    pub(crate) fn kv_set_feature(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if self.nvme.version < NvmeVersion::V2_0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if cmd.nsid != NSID_KV {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        if cmd.cdw11 >> 1 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        self.nvme.kv.set_ednek(cmd.cdw11 & 1 != 0);
        (NvmeStatus::SUCCESS, 0)
    }

    /// Get Features FID 20h (attributes in DW0).
    pub(crate) fn kv_get_feature(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if self.nvme.version < NvmeVersion::V2_0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if cmd.nsid != NSID_KV {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        match (cmd.cdw10 >> 8) & 7 {
            0 => (NvmeStatus::SUCCESS, self.nvme.kv.ednek() as u32),
            1 => (NvmeStatus::SUCCESS, 0),
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }
}

// ---------------------------------------------------------------------------
// Host side API
// ---------------------------------------------------------------------------

#[cfg_attr(not(feature = "host"), allow(dead_code))]
impl Ssd {
    pub(crate) fn kv_buf(&self) -> u64 {
        match self.nvme.kv.host_buf.get() {
            Some(a) => a,
            None => {
                let a = self.host_alloc(KV_MAX_VALUE + 4096);
                self.nvme.kv.host_buf.set(Some(a));
                a
            }
        }
    }

    #[cfg(feature = "host")]
    /// The raw completion of a KV command to NSID 4.
    pub async fn kv_command(&self, op: Op, cdw: [u32; 16], host: u64) -> Result<Cqe, NvmeStatus> {
        self.execute_cmd(1, op, NSID_KV, cdw, host).await.map_err(|_| NvmeStatus::INVALID_QID)
    }

    fn kv_status(c: &Cqe) -> Result<u64, NvmeStatus> {
        if c.status == Status::Success { Ok(c.result) } else { Err(c.status.to_nvme()) }
    }

    #[cfg(feature = "host")]
    /// Store `value` under `key` with store options `so` (`SO_*` bits).
    pub async fn kv_store_opt(&self, key: &[u8], value: &[u8], so: u32) -> Result<(), NvmeStatus> {
        if value.len() > KV_MAX_VALUE {
            return Err(NvmeStatus::KV_INVALID_VALUE_SIZE);
        }
        let host = self.kv_buf();
        self.host_copy_in(host, value);
        let c = self.kv_command(Op::KvStore, kv_cdw(key, value.len() as u32, so), host).await?;
        Self::kv_status(&c).map(|_| ())
    }

    #[cfg(feature = "host")]
    pub async fn kv_store(&self, key: &[u8], value: &[u8]) -> Result<(), NvmeStatus> {
        self.kv_store_opt(key, value, 0).await
    }

    #[cfg(feature = "host")]
    /// Retrieve with a host buffer of `hbs` bytes: `(data that fit, full value size)`.
    pub async fn kv_retrieve_buf(&self, key: &[u8], hbs: usize) -> Result<(Vec<u8>, u32), NvmeStatus> {
        let host = self.kv_buf();
        self.host_fill(host, KV_MAX_VALUE, 0xEE);
        let c = self.kv_command(Op::KvRetrieve, kv_cdw(key, hbs as u32, 0), host).await?;
        let vs = Self::kv_status(&c)? as u32;
        Ok((self.host_copy_out(host, (vs as usize).min(hbs)), vs))
    }

    #[cfg(feature = "host")]
    pub async fn kv_retrieve(&self, key: &[u8]) -> Result<Vec<u8>, NvmeStatus> {
        Ok(self.kv_retrieve_buf(key, KV_MAX_VALUE).await?.0)
    }

    #[cfg(feature = "host")]
    pub async fn kv_delete(&self, key: &[u8]) -> Result<(), NvmeStatus> {
        let c = self.kv_command(Op::KvDelete, kv_cdw(key, 0, 0), 0).await?;
        Self::kv_status(&c).map(|_| ())
    }

    #[cfg(feature = "host")]
    /// `Ok(true)` / `Ok(false)` = key exists / does not; other errors are `Err`.
    pub async fn kv_exist(&self, key: &[u8]) -> Result<bool, NvmeStatus> {
        let c = self.kv_command(Op::KvExist, kv_cdw(key, 0, 0), 0).await?;
        match Self::kv_status(&c) {
            Ok(_) => Ok(true),
            Err(e) if e == NvmeStatus::KV_KEY_DOES_NOT_EXIST => Ok(false),
            Err(e) => Err(e),
        }
    }

    #[cfg(feature = "host")]
    /// List the keys after `start` (empty = from the beginning) that fit in `hbs` bytes.
    pub async fn kv_list_buf(&self, start: &[u8], hbs: usize) -> Result<Vec<Key>, NvmeStatus> {
        let host = self.kv_buf();
        self.host_fill(host, KV_MAX_VALUE, 0);
        let c = self.kv_command(Op::KvList, kv_cdw(start, hbs as u32, 0), host).await?;
        Self::kv_status(&c)?;
        Ok(parse_kv_list(&self.host_copy_out(host, hbs.min(KV_MAX_VALUE))))
    }

    #[cfg(feature = "host")]
    pub async fn kv_list(&self, start: &[u8]) -> Result<Vec<Key>, NvmeStatus> {
        self.kv_list_buf(start, KV_MAX_VALUE).await
    }

    #[cfg(feature = "host")]
    /// Every key, paging through `kv_list_buf` with a small buffer.
    pub async fn kv_list_all(&self, page_bytes: usize) -> Result<Vec<Key>, NvmeStatus> {
        let mut all: Vec<Key> = Vec::new();
        loop {
            let start = all.last().cloned().unwrap_or_default();
            let part = self.kv_list_buf(&start, page_bytes).await?;
            if part.is_empty() {
                return Ok(all);
            }
            all.extend(part);
        }
    }

    #[cfg(feature = "host")]
    pub async fn kv_identify_namespace(&self) -> Result<KvIdNs, NvmeStatus> {
        Ok(parse_kv_identify_namespace(&self.identify_csi(CNS_NVM_NAMESPACE, NSID_KV, CSI_KV).await?))
    }

    #[cfg(feature = "host")]
    /// Set the Key Value Configuration feature (EDNEK).
    pub async fn kv_set_ednek(&self, on: bool) -> Result<(), NvmeStatus> {
        let mut cmd = AdminCmd::set_features(FID_KV_CONFIG, on as u32, false);
        cmd.nsid = NSID_KV;
        let c = self.admin(cmd).await;
        if c.status.is_success() { Ok(()) } else { Err(c.status) }
    }

    #[cfg(feature = "host")]
    pub async fn kv_get_ednek(&self) -> Result<bool, NvmeStatus> {
        let mut cmd = AdminCmd::get_features(FID_KV_CONFIG, 0);
        cmd.nsid = NSID_KV;
        let c = self.admin(cmd).await;
        if c.status.is_success() { Ok(c.dw0 & 1 != 0) } else { Err(c.status) }
    }

    /// What the last mount of the KV log found.
    pub fn kv_mount_stats(&self) -> KvMountStats {
        self.nvme.kv.mount_stats()
    }
    /// Pages of the log ring in use, and the ring size.
    pub fn kv_log_pages(&self) -> (u64, usize) {
        self.nvme.kv.log_pages()
    }
    /// Has the log been replayed since power-up?
    pub fn kv_mounted(&self) -> bool {
        self.nvme.kv.mounted()
    }

    #[cfg(feature = "host")]
    /// Format NVM of the KV namespace (`nsid` = 4) or of everything (FFFFFFFFh).
    pub async fn kv_format(&self, nsid: u32) -> NvmeStatus {
        self.admin(AdminCmd::format_nvm(nsid, 0, 0)).await.status
    }
}
