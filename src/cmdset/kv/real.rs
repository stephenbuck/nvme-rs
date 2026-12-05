//! NVMe **Key Value command set** (CSI 01h), specification revision 1.0e.
//!
//! One key-value namespace (NVMe 2.0 on), at the pool NSID Namespace Management gave it.  Keys are 1-16
//! bytes (keys of different length are different keys), values 0-`KV_MAX_VALUE`
//! bytes, both within what the backend takes (`KV_LIMITS`), at most its number of keys, and the namespace's capacity (its NSZE, `KV_CAPACITY` for the factory one; Namespace Management can
//! delete it and create it again with another) in bytes of keys + values.
//!
//! Commands (I/O): Store 01h, Retrieve 02h, List 06h, Delete 10h, Exist 14h;
//! Identify Namespace (CNS 05h, CSI 01h) with KV format 0; Set/Get Features
//! FID 20h (Key Value Configuration, EDNEK).
//!
//! Storage: the build's backend (`backend.rs`, chosen at compile time): redb in a host file, redb in RAM, or
//! the stub.  This file is the NVMe side: it decodes the commands, moves values between host memory and the
//! worker's staging buffer, and answers Identify and Feature 20h.  Format NVM of its NSID (or FFFFFFFFh) and
//! Sanitize delete every key; whether keys survive a power cycle is the backend's (the file does, RAM does not).
//!
//! No time is modelled: a command completes when the backend has done its work (a Store or Delete is durable then).

#[path = "backend.rs"]
pub mod backend;
#[path = "client.rs"]
pub mod client;
#[cfg(all(feature = "kv-nand", not(feature = "kv-stub")))]
#[path = "nand.rs"]
pub mod nand;
#[cfg(feature = "kv-redb-file")]
#[path = "redb.rs"]
pub mod redb;

use backend::{Backend, KvBackend, Stage};
pub use backend::KvNs;

#[cfg(feature = "host")]
use alloc::vec::Vec;
use core::cell::Cell;

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::*;

/// The store behind the namespace (the shell's `kv`): the backend this build was made with.
pub const KV_BACKEND: &str = <Backend as KvBackend>::NAME;
/// Bytes of keys + values every key-value namespace together may hold, when the backend's store is shared (the NAND log); `None`: each
/// namespace's store is its own.
pub const KV_SHARED_CAP: Option<u64> = <Backend as KvBackend>::SHARED_CAP;
pub use backend::KvLimits;

/// The limits the namespace has: the backend's, within what a command can carry (`KV_MAX_KEY_LEN`, `KV_MAX_VALUE`).
pub const KV_LIMITS: KvLimits = {
    let b = <Backend as KvBackend>::LIMITS;
    KvLimits {
        max_key_len: if b.max_key_len < KV_MAX_KEY_LEN { b.max_key_len } else { KV_MAX_KEY_LEN },
        max_value_len: if b.max_value_len < KV_MAX_VALUE { b.max_value_len } else { KV_MAX_VALUE },
        max_keys: b.max_keys,
    }
};
const _: () = assert!(KV_LIMITS.max_key_len >= 1, "a KV backend must take keys of at least one byte");

#[cfg(feature = "host")]
pub type Key = Vec<u8>;

/// What the controller hands to the next power cycle: whatever the backend keeps outside the flash.
#[derive(Debug)]
pub struct KvPersist(<Backend as KvBackend>::Persist);

#[derive(Debug)]
pub struct KvState {
    /// The store.
    be: Backend,
    /// Feature 20h bit 0, per key-value namespace (`nsid - NS_DYN_FIRST`): Error on Delete of Non-Existent Key.
    ednek: [Cell<bool>; NS_DYN_COUNT as usize],
    #[cfg_attr(not(feature = "host"), allow(dead_code))]
    host_buf: Cell<Option<u64>>,
    /// The namespace the host helpers send to (`kv_select`; `None`: the lowest-numbered key-value namespace).
    #[cfg_attr(not(feature = "host"), allow(dead_code))]
    host_ns: Cell<Option<u32>>,
}

impl Default for KvState {
    fn default() -> Self {
        Self::new()
    }
}

impl KvState {
    #[must_use]
    pub fn new() -> Self {
        KvState { be: Backend::new(), ednek: core::array::from_fn(|_| Cell::new(false)), host_buf: Cell::new(None), host_ns: Cell::new(None) }
    }
    // `Persist` is `()` for the backends that keep nothing outside the flash (nand, the stub): clippy's unit_arg then fires on generic code.
    #[allow(clippy::unit_arg)] // `Persist` is `()` for some backends: the call is the same for all
    pub fn into_persist(self) -> KvPersist {
        KvPersist(self.be.into_persist())
    }
    #[allow(clippy::unit_arg)] // `Persist` is `()` for some backends: the call is the same for all
    pub fn restore(&self, p: KvPersist) {
        self.be.restore(p.0);
    }
    /// Keep the namespaces' databases in `dir` (kept, never removed): a drive on files puts them beside its flash image.  Before the
    /// store is first mounted.
    #[cfg(all(feature = "kv-redb-file", not(any(feature = "kv-stub", feature = "kv-nand"))))]
    pub fn use_dir(&self, dir: impl Into<std::path::PathBuf>) {
        self.be.restore(Some(redb::RedbDir::at(dir)));
    }
    pub fn mounted(&self) -> bool {
        self.be.mounted()
    }
    /// A write failed; writes are refused until the next power cycle.
    pub fn failed(&self) -> bool {
        self.be.failed()
    }
    /// Keys namespace `nsid` holds.
    pub fn len(&self, nsid: u32) -> usize {
        self.be.len(nsid)
    }
    pub fn is_empty(&self, nsid: u32) -> bool {
        self.len(nsid) == 0
    }
    /// Bytes of keys + values namespace `nsid` holds (NUSE).
    pub fn bytes_used(&self, nsid: u32) -> u64 {
        self.be.bytes_used(nsid)
    }
    /// EDNEK of key-value namespace `nsid` (false for any other NSID).
    pub fn ednek(&self, nsid: u32) -> bool {
        self.ednek_cell(nsid).is_some_and(Cell::get)
    }
    pub fn set_ednek(&self, nsid: u32, v: bool) {
        if let Some(c) = self.ednek_cell(nsid) {
            c.set(v);
        }
    }
    fn ednek_cell(&self, nsid: u32) -> Option<&Cell<bool>> {
        self.ednek.get(nsid.checked_sub(NS_DYN_FIRST)? as usize)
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

#[must_use]
pub fn kv_format0() -> KvFormat {
    KvFormat {
        max_key_len: KV_LIMITS.max_key_len as u16,
        rel_perf: 0,
        max_value_len: KV_LIMITS.max_value_len as u32,
        max_keys: match KV_LIMITS.max_keys {
            Some(m) => m.get() as u32,
            None => 0, // the descriptor's "no limit"
        },
    }
}

#[cfg(feature = "host")]
/// Identify Namespace data structure of the KV command set (CNS 05h, CSI 01h).
#[must_use]
pub fn build_kv_identify_namespace(nuse: u64) -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_kv_identify_namespace(nuse, &mut v);
    v
}

/// build_kv_identify_namespace into `out` (zero filled, at least 4096 bytes): the factory namespace.
pub fn write_kv_identify_namespace(nuse: u64, out: &mut [u8]) {
    write_kv_identify_namespace_of(crate::nvme::NS_DYN_FIRST, KV_CAPACITY, 0, nuse, out);
}

/// Identify Namespace (CSI 01h) of KV namespace `nsid` of `cap` bytes, generation `gen`, into `out` (zero filled, at least 4096 bytes).
pub fn write_kv_identify_namespace_of(nsid: u32, cap: u64, gen: u32, nuse: u64, out: &mut [u8]) {
    let b = &mut out[..4096];
    put_u64(b, 0, cap); // NSZE
    put_u64(b, 16, nuse); // NUSE
    b[25] = 0; // NKVF: one format
    #[cfg(feature = "rsv")]
    {
        b[27] = crate::rsv::RESCAP_VALUE; // RESCAP: reservations work on this namespace as on the NVM ones
    }
    put_u32(b, 32, PAGE_SIZE as u32); // NOVG
    put_str(b, 48, 16, &crate::ns::ns_name(nsid, gen)); // NGUID, as in the descriptor list
    let f = kv_format0();
    put_u16(b, 72, f.max_key_len); // KVF0
    b[75] = f.rel_perf & 3;
    put_u32(b, 76, f.max_value_len);
    put_u32(b, 80, f.max_keys);
}


#[cfg(feature = "host")]
#[must_use]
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
#[must_use]
pub fn build_kv_list(keys: &[&[u8]]) -> Vec<u8> {
    let mut b = alloc::vec![0u8; 4];
    put_u32(&mut b, 0, keys.len() as u32);
    for k in keys {
        b.extend_from_slice(&(k.len() as u16).to_le_bytes());
        b.extend_from_slice(k);
        while !b.len().is_multiple_of(4) {
            b.push(0);
        }
    }
    b
}

#[cfg(feature = "host")]
#[must_use]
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
#[must_use]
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

/// The smallest key that sorts after `k` (byte-string order, keys of 1 to 16 bytes), to page through List, which starts at the key it is
/// given: `k` + 00h while it is shorter than 16 bytes; else `k` without its trailing FFh bytes, the last one left plus one.  `None` when
/// nothing sorts after `k` (16 bytes of FFh).
#[must_use]
pub fn kv_key_successor(k: &[u8]) -> Option<Key> {
    if k.len() < KV_MAX_KEY_LEN {
        let mut s = k.to_vec();
        s.push(0);
        return Some(s);
    }
    let i = k.iter().rposition(|&b| b != 0xFF)?;
    let mut s = k[..=i].to_vec();
    s[i] += 1;
    Some(s)
}

/// Store option bits (CDW11 bits 15:8).
pub const SO_ONLY_IF_EXISTS: u32 = 1 << 8; // do not store if the key does not exist
pub const SO_ONLY_IF_NEW: u32 = 1 << 9; // do not store if the key exists
pub const SO_NO_COMPRESS: u32 = 1 << 10;

// ---------------------------------------------------------------------------
// Controller side
// ---------------------------------------------------------------------------

use crate::controller::fw::{fail, IoRes};


impl Ssd {
    /// Get the store ready for the namespace in the table (at start-up; again, as a no-op, before every command).
    pub(crate) async fn kv_mount(&self) {
        self.nvme.kv.be.mount(self).await;
    }

    /// The media keys were restored (NOR boot): a store kept on the media is read again at the next use.
    #[cfg_attr(not(feature = "encryption"), allow(dead_code))] // called only when the media keys are restored from NOR (feature `encryption`)
    pub(crate) fn kv_remount(&self) {
        self.nvme.kv.be.remount();
    }

    /// Key-value namespace `nsid` as the stores know it (`None`: `nsid` is not one).
    #[must_use]
    pub fn kv_ns_of(&self, nsid: u32) -> Option<KvNs> {
        self.ns.kv_of(nsid).map(|k| KvNs { nsid, gen: self.ns.gen_of(nsid), cap: k.cap })
    }
    /// Does a new key-value namespace of `cap` bytes fit the store, beside the ones there are?  (Only a store the namespaces share has a
    /// total.)
    pub(crate) fn kv_fits(&self, cap: u64) -> bool {
        Backend::SHARED_CAP.is_none_or(|total| self.kv_namespaces().map(|n| n.cap).sum::<u64>() + cap <= total)
    }

    /// Every key-value namespace, in NSID order.
    pub fn kv_namespaces(&self) -> impl Iterator<Item = KvNs> + '_ {
        // a fixed array, not a Vec: the NAND backend checks this before every command, which stays off the heap
        let mut a = [None; crate::nvme::NS_DYN_COUNT as usize];
        for (slot, k) in a.iter_mut().zip(self.ns.list().kvs()) {
            *slot = Some(KvNs { nsid: k.nsid, gen: self.ns.gen_of(k.nsid), cap: k.cap });
        }
        a.into_iter().flatten()
    }

    /// Format NVM / Sanitize / cryptographic erase of key-value namespace `nsid` (every one, with `NSID_ALL`): delete every key.  An NSID
    /// that is no key-value namespace has nothing to delete.
    pub(crate) async fn kv_clear(&self, nsid: u32) -> Result<(), NvmeStatus> {
        self.kv_mount().await;
        let mut r = Ok(());
        for ns in self.kv_namespaces().filter(|n| nsid == NSID_ALL || n.nsid == nsid) {
            if let Err(e) = self.nvme.kv.be.clear(self, ns).await {
                r = Err(e); // the others are still cleared
            }
        }
        r
    }

    /// Key-value namespace `nsid` was created (it is in the table): an empty store, EDNEK 0.
    pub(crate) async fn kv_start(&self, nsid: u32) -> Result<(), NvmeStatus> {
        let Some(ns) = self.kv_ns_of(nsid) else { return Err(NvmeStatus::INVALID_NAMESPACE) };
        self.nvme.kv.set_ednek(nsid, false);
        self.nvme.kv.be.start(self, ns).await
    }

    /// Key-value namespace `ns` is being deleted (call while it is still in the table).
    pub(crate) async fn kv_stop(&self, nsid: u32) {
        if let Some(ns) = self.kv_ns_of(nsid) {
            self.nvme.kv.set_ednek(nsid, false);
            self.nvme.kv.be.stop(self, ns).await;
        }
    }

    /// Persist namespace `nsid`'s EDNEK setting (after Set Features); the command completes when it is durable.
    pub(crate) async fn kv_persist_cfg(&self, nsid: u32) -> Result<(), NvmeStatus> {
        self.kv_mount().await;
        let Some(ns) = self.kv_ns_of(nsid) else { return Err(NvmeStatus::INVALID_NAMESPACE) };
        self.nvme.kv.be.save_config(self, ns, u8::from(self.nvme.kv.ednek(nsid))).await
    }

    /// Firmware task: get the store ready when the controller starts, so the namespace is ready before the host looks.
    pub(crate) async fn kv_mount_task(&self) -> core::convert::Infallible {
        self.kv_mount().await;
        core::future::pending().await
    }


    /// Entry point for the KV opcodes (namespace already known to be the key-value one).
    pub(crate) async fn do_kv(&self, id: usize, sqe: &Sqe) -> IoRes {
        let c = &sqe.cdw;
        let kl = (c[11] & 0xFF) as usize;
        let mut key = [0u8; 16];
        for (i, w) in [c[2], c[3], c[14], c[15]].iter().enumerate() {
            key[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        if kl > KV_MAX_KEY_LEN {
            return fail(NvmeStatus::INVALID_FIELD); // more than a command can carry
        }
        if kl > KV_LIMITS.max_key_len {
            return fail(NvmeStatus::KV_INVALID_KEY_SIZE); // more than the backend takes
        }
        self.kv_mount().await; // normally done at start-up; a no-op then
        let Some(ns) = self.kv_ns_of(sqe.nsid) else { return fail(NvmeStatus::INVALID_NAMESPACE) };
        let key: &[u8] = &key[..kl]; // on the stack; only a Store that inserts makes an owned copy
        match sqe.op {
            Op::KvStore => {
                if c[11] >> 11 != 0 {
                    return fail(NvmeStatus::INVALID_FIELD); // reserved bits
                }
                self.fw_kv_store(id, sqe, ns, key).await
            }
            Op::KvRetrieve => {
                if c[11] >> 8 & !1 != 0 {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                self.fw_kv_retrieve(id, sqe, ns, key).await
            }
            Op::KvDelete | Op::KvExist => {
                if c[11] >> 8 != 0 || kl == 0 {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                self.kv_delete_exist(sqe.op, ns, key).await
            }
            _ => {
                if c[11] >> 8 != 0 {
                    return fail(NvmeStatus::INVALID_FIELD);
                }
                self.fw_kv_list(id, sqe, ns, key).await
            }
        }
    }

    /// Flush (KV 1.3 Figure 5): a Store or Delete is durable when it completes, so there is nothing left to write; the namespace must
    /// exist and its store be up.
    pub(crate) async fn kv_flush(&self, nsid: u32) -> IoRes {
        if self.ns.kv_of(nsid).is_none() {
            return fail(NvmeStatus::INVALID_NAMESPACE);
        }
        self.kv_mount().await;
        (Status::Success, 0, 0)
    }

    async fn fw_kv_store(&self, id: usize, sqe: &Sqe, ns: KvNs, key: &[u8]) -> IoRes {
        let c = &sqe.cdw;
        let vs = c[10] as usize;
        let so = c[11];
        if key.is_empty() {
            return fail(NvmeStatus::KV_INVALID_KEY_SIZE);
        }
        if vs > KV_LIMITS.max_value_len {
            return fail(NvmeStatus::KV_INVALID_VALUE_SIZE);
        }
        if so & SO_ONLY_IF_EXISTS != 0 && so & SO_ONLY_IF_NEW != 0 {
            return fail(NvmeStatus::INVALID_FIELD); // no store could ever satisfy both
        }
        if let Err(s) = self.dma_in(id, sqe, vs).await {
            return (s, 0, 0);
        }
        if let Err(s) = self.nvme.kv.be.put(self, ns, key, Stage { off: self.buf_off(id), len: vs }, so).await {
            return fail(s);
        }
        (Status::Success, 0, 0)
    }

    async fn fw_kv_retrieve(&self, id: usize, sqe: &Sqe, ns: KvNs, key: &[u8]) -> IoRes {
        let hbs = sqe.cdw[10] as usize;
        if key.is_empty() {
            return fail(NvmeStatus::KV_INVALID_KEY_SIZE);
        }
        let vlen = match self.nvme.kv.be.get(self, ns, key, Stage { off: self.buf_off(id), len: hbs }).await {
            Ok(v) => v,
            Err(s) => return fail(s),
        };
        let n = hbs.min(vlen);
        if let Err(s) = self.dma_out(id, sqe, n).await {
            return (s, 0, 0);
        }
        // CQE DW0: the full value size, even when the buffer was smaller
        (Status::Success, 0, vlen as u64)
    }

    async fn kv_delete_exist(&self, op: Op, ns: KvNs, key: &[u8]) -> IoRes {
        let kv = &self.nvme.kv;
        if op == Op::KvExist {
            return match kv.be.exists(self, ns, key).await {
                Ok(true) => (Status::Success, 0, 0),
                Ok(false) => fail(NvmeStatus::KV_KEY_DOES_NOT_EXIST),
                Err(s) => fail(s),
            };
        }
        match kv.be.delete(self, ns, key).await {
            Ok(true) => (Status::Success, 0, 0),
            // EDNEK = 0: deleting a missing key succeeds as if it had been there
            Ok(false) if kv.ednek(ns.nsid) => fail(NvmeStatus::KV_KEY_DOES_NOT_EXIST),
            Ok(false) => (Status::Success, 0, 0),
            Err(s) => fail(s),
        }
    }

    /// List: the keys *after* `start` (all keys when `start` is empty) in the
    /// controller's (ascending byte-string) order, as many complete keys as fit
    /// in the host buffer.
    async fn fw_kv_list(&self, id: usize, sqe: &Sqe, ns: KvNs, start: &[u8]) -> IoRes {
        let hbs = (sqe.cdw[10] as usize).min(KV_MAX_VALUE);
        if hbs < 4 {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        // the list is written straight into the worker's staging buffer (no intermediate Vec)
        let o = self.buf_off(id);
        let (mut size, mut n) = (4usize, 0u32);
        let r = self
            .nvme
            .kv
            .be
            .list(self, ns, start, &mut |k| {
                let e = (2 + k.len() + 3) & !3;
                if size + e > hbs {
                    return false;
                }
                let mut m = self.mem.borrow_mut();
                let out = &mut m.dev[o..o + hbs];
                out[size..size + 2].copy_from_slice(&(k.len() as u16).to_le_bytes());
                out[size + 2..size + 2 + k.len()].copy_from_slice(k);
                out[size + 2 + k.len()..size + e].fill(0);
                size += e;
                n += 1;
                true
            })
            .await;
        if let Err(s) = r {
            return fail(s);
        }
        self.mem.borrow_mut().dev[o..o + 4].copy_from_slice(&n.to_le_bytes());
        if let Err(s) = self.dma_out(id, sqe, size).await {
                return (s, 0, 0);
        }
        (Status::Success, 0, 0)
    }

    // ---- admin ------------------------------------------------------------------------

    pub(crate) fn kv_identify_ns(&self, nsid: u32, b: &mut [u8]) {
        if let Some(g) = self.kv_ns_of(nsid) {
            write_kv_identify_namespace_of(g.nsid, g.cap, g.gen, self.nvme.kv.bytes_used(nsid), b);
        }
    }

    /// Set Features FID 20h.
    pub(crate) fn kv_set_feature(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if self.nvme.version < NvmeVersion::V2_0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if !self.kv_active(cmd.nsid) {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        if cmd.cdw11 >> 1 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        self.nvme.kv.set_ednek(cmd.nsid, cmd.cdw11 & 1 != 0);
        (NvmeStatus::SUCCESS, 0)
    }

    /// Get Features FID 20h (attributes in DW0).
    pub(crate) fn kv_get_feature(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if self.nvme.version < NvmeVersion::V2_0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if !self.kv_active(cmd.nsid) {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        match (cmd.cdw10 >> 8) & 7 {
            0 => (NvmeStatus::SUCCESS, u32::from(self.nvme.kv.ednek(cmd.nsid))),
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
    /// Send the host helpers (`kv_store`, `kv_retrieve`, ...) to key-value namespace `nsid` (`None`: the lowest-numbered one).
    pub fn kv_select(&self, nsid: Option<u32>) {
        self.nvme.kv.host_ns.set(nsid);
    }

    #[cfg(feature = "host")]
    /// NSID the host helpers send to ([`kv_select`](Self::kv_select)), or Invalid Namespace when there is no such key-value namespace
    /// (the helpers send nothing then).
    fn kv_ns(&self) -> Result<u32, NvmeStatus> {
        match self.nvme.kv.host_ns.get() {
            Some(n) => self.kv_active(n).then_some(n),
            None => self.kv_nsid(),
        }
        .ok_or(NvmeStatus::INVALID_NAMESPACE)
    }

    #[cfg(feature = "host")]
    /// The raw completion of a KV command to the key-value namespace.
    ///
    /// # Errors
    ///
    /// Invalid Namespace when there is no key-value namespace (nothing is sent); Invalid QID when the I/O queue cannot take it.
    pub async fn kv_command(&self, op: Op, cdw: [u32; 16], host: u64) -> Result<Cqe, NvmeStatus> {
        let nsid = self.kv_ns()?;
        self.execute_cmd(1, op, nsid, cdw, host).await.map_err(|_| NvmeStatus::INVALID_QID)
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
    /// List the keys from `start` on (`start` itself first, if it exists; empty = from the beginning) that fit in `hbs` bytes.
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
            // List includes the key it starts at: continue from the one after the last key listed
            let start = match all.last() {
                None => Key::new(),
                Some(k) => match kv_key_successor(k) {
                    Some(s) => s,
                    None => return Ok(all),
                },
            };
            let part = self.kv_list_buf(&start, page_bytes).await?;
            if part.is_empty() {
                return Ok(all);
            }
            all.extend(part);
        }
    }

    #[cfg(feature = "host")]
    pub async fn kv_identify_namespace(&self) -> Result<KvIdNs, NvmeStatus> {
        Ok(parse_kv_identify_namespace(&self.identify_csi(CNS_NVM_NAMESPACE, self.kv_ns()?, CSI_KV).await?))
    }

    #[cfg(feature = "host")]
    /// Set the Key Value Configuration feature (EDNEK).
    pub async fn kv_set_ednek(&self, on: bool) -> Result<(), NvmeStatus> {
        let mut cmd = AdminCmd::set_features(FID_KV_CONFIG, u32::from(on), false);
        cmd.nsid = self.kv_ns()?;
        let c = self.admin(cmd).await;
        if c.status.is_success() { Ok(()) } else { Err(c.status) }
    }

    #[cfg(feature = "host")]
    pub async fn kv_get_ednek(&self) -> Result<bool, NvmeStatus> {
        let mut cmd = AdminCmd::get_features(FID_KV_CONFIG, 0);
        cmd.nsid = self.kv_ns()?;
        let c = self.admin(cmd).await;
        if c.status.is_success() { Ok(c.dw0 & 1 != 0) } else { Err(c.status) }
    }

    /// Has the store been opened since power-up?
    pub fn kv_mounted(&self) -> bool {
        self.nvme.kv.mounted()
    }

    /// Does the store refuse writes after a write error (until a Format or a power cycle)?
    pub fn kv_failed(&self) -> bool {
        self.nvme.kv.failed()
    }

    #[cfg(feature = "host")]
    /// Format NVM of the KV namespace (`nsid` = 4) or of everything (FFFFFFFFh).
    pub async fn kv_format(&self, nsid: u32) -> NvmeStatus {
        self.admin(AdminCmd::format_nvm(nsid, 0, 0)).await.status
    }
}
