//! The store behind the key-value namespaces, chosen at compile time.
//!
//! `real.rs` speaks NVMe: it decodes the commands, checks the key length and the store options' combination, moves values between host memory
//! and the worker's staging buffer, and answers Identify and Feature 20h.  A [`KvBackend`] only keeps keys and values:
//!
//! | Cargo feature | backend | where the data is |
//! |---|---|---|
//! | `kv-nand` | [`NandKv`](super::nand::NandKv) | a record log in hidden pages of the drive's own flash (`nand.rs`) |
//! | `kv-redb-file` | redb, [`RedbFileClient`](super::redb::RedbFileClient) | a database file per namespace on the host (`std`; `sim` builds) |
//! | `kv-stub` (or none) | [`NullClient`](super::client::NullClient) | nowhere: every command answers Namespace Not Ready |
//!
//! The redb and stub backends are [`ClientKv`](super::client::ClientKv) over a [`KvClient`](super::client::KvClient).  One is compiled in ([`Backend`]): with more than one on, the first of stub, nand, redb-file.  Calls are direct (no `dyn`), so the methods are plain `async fn`.
//!
//! There may be several key-value namespaces: each call names the one it is for ([`KvNs`]: NSID, generation, capacity), and each namespace
//! has a store of its own (a database per namespace, or its records in the shared NAND log).  Every method also gets the controller (`&Ssd`)
//! for the namespace table, the worker's staging buffer and the EDNEK settings the front end keeps (`ssd.nvme.kv`, per namespace).

#![allow(async_fn_in_trait)] // called only by this crate, on one executor: no Send bound wanted

use crate::nvme::NvmeStatus;
use crate::system::Ssd;

/// What a backend can hold: the longest key, the longest value, and the most keys (`None`: no limit of its own).  The command set clamps them
/// to `KV_MAX_KEY_LEN` / `KV_MAX_VALUE` (`kv::KV_LIMITS`) and reports them in the KV format descriptor of Identify Namespace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KvLimits {
    pub max_key_len: usize,
    pub max_value_len: usize,
    pub max_keys: Option<core::num::NonZeroUsize>,
}

/// A value's place in controller DRAM: the worker's staging buffer (`ssd.mem.borrow().dev[off..off + len]`).  Borrowed only for the
/// copy, never across an await.
#[derive(Clone, Copy, Debug)]
pub struct Stage {
    pub off: usize,
    pub len: usize,
}

/// One life of a key-value namespace: its NSID, its generation (each create is a new one, with a new, empty store) and its capacity in
/// bytes of keys + values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KvNs {
    pub nsid: u32,
    pub gen: u32,
    pub cap: u64,
}

impl KvNs {
    /// The namespace's life as one number, for stores that tag their data with it: NSID (high byte) and generation (low 24 bits).  The
    /// generation part wraps after 2^24 creates of one NSID, which is accepted.
    #[must_use]
    pub const fn tag(self) -> u32 {
        self.nsid << 24 | self.gen & 0x00FF_FFFF
    }
}

/// When a Store may write its value: the Store command's option bits (CDW11 bits 9:8), of which at most one may be set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StoreIf {
    /// Whether or not the key exists.
    Always,
    /// Only over a key that exists (`SO_ONLY_IF_EXISTS`).
    Exists,
    /// Only a key that does not exist (`SO_ONLY_IF_NEW`).
    New,
}

impl StoreIf {
    /// The condition CDW11 `so` asks for; `None` when it asks for both, which no store could satisfy.
    #[must_use]
    pub const fn from_cdw11(so: u32) -> Option<Self> {
        match (so & super::SO_ONLY_IF_EXISTS != 0, so & super::SO_ONLY_IF_NEW != 0) {
            (false, false) => Some(StoreIf::Always),
            (true, false) => Some(StoreIf::Exists),
            (false, true) => Some(StoreIf::New),
            (true, true) => None,
        }
    }
    /// May the Store go ahead, given whether the key `exists`?
    ///
    /// # Errors
    ///
    /// Key Does Not Exist or Key Exists when the condition does not hold.
    pub fn check(self, exists: bool) -> Result<(), NvmeStatus> {
        match (self, exists) {
            (StoreIf::Exists, false) => Err(NvmeStatus::KV_KEY_DOES_NOT_EXIST),
            (StoreIf::New, true) => Err(NvmeStatus::KV_KEY_EXISTS),
            _ => Ok(()),
        }
    }
}

/// The pool index (`nvme::pool_index`) of the NSID in a [`KvNs::tag`]; `None` when it is no pool NSID.
#[must_use]
pub fn tag_index(tag: u32) -> Option<usize> {
    crate::nvme::pool_index(tag >> 24)
}

/// The stores of the key-value namespaces.
pub trait KvBackend: Sized {
    /// What it is (the shell's `kv`).
    const NAME: &'static str;
    /// What it can hold.
    const LIMITS: KvLimits;
    /// What one `Ssd` hands to the next across a power cycle (the redb file's directory; nothing for RAM or the stub).
    type Persist;

    fn new() -> Self;
    fn into_persist(self) -> Self::Persist;
    fn restore(&self, p: Self::Persist);

    /// Bytes of keys + values all the namespaces together may hold (`None`: each store is on its own; the NAND log is shared).
    const SHARED_CAP: Option<u64> = None;

    /// Be ready to serve the key-value namespaces the table holds now: at power-up, and again whenever the table changed under the store
    /// (restored from NOR).  A no-op when already ready.  Sets each namespace's EDNEK (`ssd.nvme.kv`) from what was stored.
    async fn mount(&self, ssd: &Ssd);
    /// `ns` was just created (it is in the table): its store starts empty.  On an error the create fails, and nothing of `ns` may be
    /// left in the store.
    async fn start(&self, ssd: &Ssd, ns: KvNs) -> Result<(), NvmeStatus>;
    /// `ns` is being deleted (host I/O drained): forget everything it held.  May come before any mount: a store that keeps its data on
    /// the media mounts first, so that it never rewrites a log it has not read.
    async fn stop(&self, ssd: &Ssd, ns: KvNs);
    /// Format NVM / Sanitize of `ns`: delete every key.
    async fn clear(&self, ssd: &Ssd, ns: KvNs) -> Result<(), NvmeStatus>;
    /// Make `ns`'s configuration byte (bit 0: EDNEK) durable.  Returns when it is.
    async fn save_config(&self, ssd: &Ssd, ns: KvNs, cfg: u8) -> Result<(), NvmeStatus>;

    /// Store the value in `val` under `key` in `ns`, if `cond` holds.  Keys + values may not exceed `ns.cap` bytes, nor the keys `kv::KV_LIMITS.max_keys`.  Returns when the value is durable.
    async fn put(&self, ssd: &Ssd, ns: KvNs, key: &[u8], val: Stage, cond: StoreIf) -> Result<(), NvmeStatus>;
    /// Copy at most `dst.len` bytes of `key`'s value into `dst`.  Returns the value's full length.
    async fn get(&self, ssd: &Ssd, ns: KvNs, key: &[u8], dst: Stage) -> Result<usize, NvmeStatus>;
    /// Delete `key`: `Ok(false)` = it was not there, `Ok(true)` = deleted (durable when it returns).
    async fn delete(&self, ssd: &Ssd, ns: KvNs, key: &[u8]) -> Result<bool, NvmeStatus>;
    /// Whether `ns` holds `key`.
    async fn exists(&self, ssd: &Ssd, ns: KvNs, key: &[u8]) -> Result<bool, NvmeStatus>;
    /// The keys of `ns` from `from` on (the key itself first, if it exists; all keys when it is empty) in ascending byte-string order,
    /// until `each` returns `false`.
    async fn list(&self, ssd: &Ssd, ns: KvNs, from: &[u8], each: &mut dyn FnMut(&[u8]) -> bool) -> Result<(), NvmeStatus>;

    /// Keys namespace `nsid` holds, and their bytes + their values' (NUSE).
    fn len(&self, nsid: u32) -> usize;
    fn bytes_used(&self, nsid: u32) -> u64;
    /// Has `mount` run?
    fn mounted(&self) -> bool;
    /// The namespace table or the media keys were replaced under the store (restored from NOR after start-up): mount again at the
    /// next use, and a mount running now does not count.
    fn remount(&self);
    /// A write failed and the store refuses writes until the next power cycle.
    fn failed(&self) -> bool {
        false
    }
}

// One backend per build: the first of stub, nand, redb-file that is on (none: the stub).
/// The backend this build uses.
#[cfg(any(feature = "kv-stub", not(any(feature = "kv-nand", feature = "kv-redb-file"))))]
pub type Backend = super::client::ClientKv<super::client::NullClient>;
#[cfg(all(feature = "kv-nand", not(feature = "kv-stub")))]
pub type Backend = super::nand::NandKv;
#[cfg(all(feature = "kv-redb-file", not(any(feature = "kv-stub", feature = "kv-nand"))))]
pub type Backend = super::client::ClientKv<super::redb::RedbFileClient>;

#[cfg(test)]
mod tests {
    use super::{tag_index, KvNs, StoreIf};
    use crate::kv::{SO_NO_COMPRESS, SO_ONLY_IF_EXISTS, SO_ONLY_IF_NEW};
    use crate::nvme::NvmeStatus;
    use crate::nvme::{pool_index, pool_nsid, NS_DYN_COUNT, NS_DYN_FIRST};

    /// Only pool NSIDs have an index; the others (NSID 0 and 1, the fixed namespaces, past the pool) get none instead of an overflow.
    #[test]
    fn pool_index_covers_exactly_the_pool() {
        for i in 0..NS_DYN_COUNT as usize {
            assert_eq!(pool_index(pool_nsid(i)), Some(i));
        }
        for nsid in [0, 1, NS_DYN_FIRST - 1, NS_DYN_FIRST + NS_DYN_COUNT, u32::MAX] {
            assert_eq!(pool_index(nsid), None, "nsid {nsid}");
        }
    }

    /// The option bits decode to one condition (other bits do not matter; both conditions at once is no condition at all), and each
    /// condition lets through exactly the Stores it names.
    #[test]
    fn store_options_decode_to_one_condition() {
        assert_eq!(StoreIf::from_cdw11(0), Some(StoreIf::Always));
        assert_eq!(StoreIf::from_cdw11(SO_ONLY_IF_EXISTS | SO_NO_COMPRESS | 0xFF), Some(StoreIf::Exists));
        assert_eq!(StoreIf::from_cdw11(SO_ONLY_IF_NEW), Some(StoreIf::New));
        assert_eq!(StoreIf::from_cdw11(SO_ONLY_IF_EXISTS | SO_ONLY_IF_NEW), None);
        for exists in [false, true] {
            assert_eq!(StoreIf::Always.check(exists), Ok(()));
        }
        assert_eq!(StoreIf::Exists.check(false), Err(NvmeStatus::KV_KEY_DOES_NOT_EXIST));
        assert_eq!(StoreIf::Exists.check(true), Ok(()));
        assert_eq!(StoreIf::New.check(true), Err(NvmeStatus::KV_KEY_EXISTS));
        assert_eq!(StoreIf::New.check(false), Ok(()));
    }

    /// A tag gives back its NSID's pool index, whatever the generation.
    #[test]
    fn a_tag_knows_its_pool_index() {
        for gen in [0, 1, 0x00FF_FFFF, u32::MAX] {
            let ns = KvNs { nsid: pool_nsid(3), gen, cap: 1 };
            assert_eq!(tag_index(ns.tag()), Some(3), "gen {gen}");
        }
    }
}
