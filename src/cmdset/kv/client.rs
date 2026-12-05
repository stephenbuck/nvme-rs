//! Key-value backends built on a [`KvClient`]: a synchronous connection to a store of keys and values.
//!
//! [`ClientKv`] does the NVMe-facing bookkeeping a store need not know about (the namespace's lifetime and generation, its capacity in
//! bytes, the key count, the store options) and hands the rest to the client: open / destroy, get / put / delete, an ordered scan, and one
//! configuration byte.  A client is **synchronous**: it suits a store in the same address space (an embedded database) or a link it can
//! poll to completion quickly; a store across a slow link should implement [`KvBackend`] itself, with `async` methods that yield.
//!
//! Clients: the two redb ones (`redb.rs`), and [`NullClient`], the stub (`kv-stub`): every call answers [`ClientError::Unavailable`], which
//! the namespace reports as Namespace Not Ready.  To connect another store, implement [`KvClient`] for its handle and select it in
//! `backend.rs`.

use core::cell::Cell;

use crate::nvme::{pool_index, pool_nsid, NvmeStatus, NS_DYN_COUNT};
use crate::system::Ssd;

use super::backend::{KvBackend, KvLimits, KvNs, Stage, StoreIf};
use super::KV_LIMITS;

/// Why a client call failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum ClientError {
    /// The store cannot be reached (yet): Namespace Not Ready, which a host may retry.
    Unavailable,
    /// The store is out of room of its own: Capacity Exceeded.
    Full,
    /// The store failed: Unrecovered Error.
    Io,
}

impl core::fmt::Display for ClientError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            ClientError::Unavailable => f.write_str("key value store not ready"),
            ClientError::Full => f.write_str("key value store full"),
            ClientError::Io => f.write_str("key value store failed"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for ClientError {}

impl From<ClientError> for NvmeStatus {
    fn from(e: ClientError) -> Self {
        match e {
            ClientError::Unavailable => NvmeStatus::NAMESPACE_NOT_READY,
            ClientError::Full => NvmeStatus::CAPACITY_EXCEEDED,
            ClientError::Io => NvmeStatus::KV_UNRECOVERED_ERROR,
        }
    }
}

/// Which key-value namespace a store belongs to: its NSID and its generation (each creation of the namespace is a new one, with a new,
/// empty store).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NsId {
    pub nsid: u32,
    pub gen: u32,
}

impl From<KvNs> for NsId {
    fn from(ns: KvNs) -> Self {
        NsId { nsid: ns.nsid, gen: ns.gen }
    }
}

/// A connection to a third-party key-value store.  Keys compare as byte strings; keys and values stay within the client's `LIMITS`.
pub trait KvClient {
    /// What it connects to (the shell's `kv`).
    const NAME: &'static str;
    /// What the store can hold.
    const LIMITS: KvLimits;
    /// Whether it keeps anything at all (`false`: the stub, which has nothing for Format / Sanitize to erase).
    const STORES: bool = true;
    /// What it hands to the next power cycle (a store in RAM: its contents).
    type Persist;

    fn new() -> Self;
    fn into_persist(self) -> Self::Persist;
    fn restore(&self, p: Self::Persist);

    /// Open the store of namespace `ns`, creating it empty if it is not there.  Each namespace has a store of its own.
    fn open(&self, ns: NsId) -> Result<(), ClientError>;
    /// The namespace is gone: delete its store (whether or not it is the open one).
    fn destroy(&self, ns: NsId) -> Result<(), ClientError>;
    /// Delete every key of the open store.
    fn clear(&self) -> Result<(), ClientError>;
    /// Copy at most `out.len()` bytes of `key`'s value into `out`; the value's full length, `None` if there is no such key.
    fn get(&self, key: &[u8], out: &mut [u8]) -> Result<Option<usize>, ClientError>;
    /// Length of `key`'s value, `None` if there is no such key.
    fn value_len(&self, key: &[u8]) -> Result<Option<usize>, ClientError>;
    /// Store `val` under `key` (durably, when it returns).
    fn put(&self, key: &[u8], val: &[u8]) -> Result<(), ClientError>;
    /// Delete `key`; whether it was there.
    fn delete(&self, key: &[u8]) -> Result<bool, ClientError>;
    /// Each key from `from` on (the key itself, if it exists, comes first; all keys when it is empty) in ascending order, with its value's length, until `each` returns `false`.
    fn scan(&self, from: &[u8], each: &mut dyn FnMut(&[u8], usize) -> bool) -> Result<(), ClientError>;
    /// The configuration byte kept with the store (bit 0: EDNEK); 0 for a new store.
    fn config(&self) -> Result<u8, ClientError>;
    fn set_config(&self, v: u8) -> Result<(), ClientError>;
}

/// What the backend knows of one key-value namespace's store.
#[derive(Clone, Copy, Debug, Default)]
struct PerNs {
    /// The generation whose store a mount reached and counted (`None`: not yet, or it did not answer: the next use tries again).
    gen: Option<u32>,
    /// Created while its store did not answer: it is emptied at the first mount that reaches it.
    fresh: bool,
    used: u64,
    n: usize,
}

/// The backend: NVMe bookkeeping over a [`KvClient`], one store per key-value namespace.
#[derive(Debug)]
pub struct ClientKv<C: KvClient> {
    c: C,
    /// Per pool NSID (`pool_index`).
    ns: [Cell<PerNs>; NS_DYN_COUNT as usize],
    /// A mount has run since power-up (or since `remount`).
    mounted: Cell<bool>,
}

impl<C: KvClient> ClientKv<C> {
    /// What is known of `nsid`'s store (nothing, for an NSID outside the pool, where no key-value namespace can be).
    fn per(&self, nsid: u32) -> PerNs {
        pool_index(nsid).map_or_else(PerNs::default, |i| self.ns[i].get())
    }
    fn set_per(&self, nsid: u32, p: PerNs) {
        if let Some(i) = pool_index(nsid) {
            self.ns[i].set(p);
        }
    }

    /// Reach `ns`'s store and count what it holds (emptying it first if it was created while the store was away).
    fn mount_one(&self, ssd: &Ssd, ns: KvNs) -> Result<(), ClientError> {
        self.c.open(ns.into())?;
        if self.per(ns.nsid).fresh {
            self.c.clear()?;
            self.c.set_config(0)?;
        }
        let (mut used, mut n) = (0u64, 0usize);
        self.c.scan(&[], &mut |k, vl| {
            used += (k.len() + vl) as u64;
            n += 1;
            true
        })?;
        ssd.nvme.kv.set_ednek(ns.nsid, self.c.config()? & 1 != 0);
        self.set_per(ns.nsid, PerNs { gen: Some(ns.gen), fresh: false, used, n });
        Ok(())
    }

    /// Make `ns`'s store the open one, mounting it if no mount has reached it yet: Not Ready while it does not answer.
    fn use_ns(&self, ssd: &Ssd, ns: KvNs) -> Result<(), NvmeStatus> {
        if self.per(ns.nsid).gen == Some(ns.gen) {
            self.c.open(ns.into()).map_err(|_| NvmeStatus::NAMESPACE_NOT_READY)
        } else {
            self.mount_one(ssd, ns).map_err(|_| NvmeStatus::NAMESPACE_NOT_READY)
        }
    }
}

impl<C: KvClient> KvBackend for ClientKv<C> {
    const NAME: &'static str = C::NAME;
    const LIMITS: KvLimits = C::LIMITS;
    type Persist = C::Persist;

    fn new() -> Self {
        ClientKv { c: C::new(), ns: core::array::from_fn(|_| Cell::new(PerNs::default())), mounted: Cell::new(false) }
    }
    fn into_persist(self) -> C::Persist {
        self.c.into_persist()
    }
    fn restore(&self, p: C::Persist) {
        self.c.restore(p);
    }

    async fn mount(&self, ssd: &Ssd) {
        // once: from then on start / stop keep the per-namespace state in step with the table (`remount` asks again)
        if self.mounted.get() {
            return;
        }
        // each pool NSID as the table has it now: a store counted for another generation (or none) is forgotten, and one not yet
        // counted is reached and counted (one that does not answer is tried again at its next use)
        for (i, cell) in self.ns.iter().enumerate() {
            let p = cell.get();
            match ssd.kv_ns_of(pool_nsid(i)) {
                Some(ns) if p.gen == Some(ns.gen) => {}
                Some(ns) => {
                    cell.set(PerNs { fresh: p.fresh, ..PerNs::default() });
                    ssd.nvme.kv.set_ednek(ns.nsid, false);
                    let _ = self.mount_one(ssd, ns);
                }
                None => cell.set(PerNs { fresh: p.fresh, ..PerNs::default() }),
            }
        }
        self.mounted.set(true);
    }

    async fn start(&self, ssd: &Ssd, ns: KvNs) -> Result<(), NvmeStatus> {
        // the namespace exists from now on, whether or not the store answers: it is emptied by the first mount that reaches it (now, if it
        // is there), and its commands answer Not Ready until then
        self.set_per(ns.nsid, PerNs { fresh: true, ..PerNs::default() });
        let _ = self.mount_one(ssd, ns);
        Ok(())
    }

    async fn stop(&self, _ssd: &Ssd, ns: KvNs) {
        let _ = self.c.destroy(ns.into());
        self.set_per(ns.nsid, PerNs::default());
    }

    async fn clear(&self, ssd: &Ssd, ns: KvNs) -> Result<(), NvmeStatus> {
        if !C::STORES {
            return Ok(()); // nothing stored to erase
        }
        self.use_ns(ssd, ns)?;
        self.c.clear()?;
        self.set_per(ns.nsid, PerNs { used: 0, n: 0, ..self.per(ns.nsid) });
        Ok(())
    }

    async fn save_config(&self, ssd: &Ssd, ns: KvNs, cfg: u8) -> Result<(), NvmeStatus> {
        self.use_ns(ssd, ns)?;
        Ok(self.c.set_config(cfg)?)
    }

    async fn put(&self, ssd: &Ssd, ns: KvNs, key: &[u8], val: Stage, cond: StoreIf) -> Result<(), NvmeStatus> {
        self.use_ns(ssd, ns)?;
        let old = self.c.value_len(key)?;
        cond.check(old.is_some())?;
        let mut p = self.per(ns.nsid);
        let old_bytes = old.map_or(0, |v| (key.len() + v) as u64);
        let nu = p.used - old_bytes + (key.len() + val.len) as u64;
        let too_many = old.is_none() && KV_LIMITS.max_keys.is_some_and(|m| p.n >= m.get());
        if nu > ns.cap || too_many {
            return Err(NvmeStatus::CAPACITY_EXCEEDED);
        }
        {
            let m = ssd.mem.borrow();
            self.c.put(key, &m.dev[val.off..val.off + val.len])?;
        }
        p.used = nu;
        if old.is_none() {
            p.n += 1;
        }
        self.set_per(ns.nsid, p);
        Ok(())
    }

    async fn get(&self, ssd: &Ssd, ns: KvNs, key: &[u8], dst: Stage) -> Result<usize, NvmeStatus> {
        self.use_ns(ssd, ns)?;
        let r = {
            let mut m = ssd.mem.borrow_mut();
            self.c.get(key, &mut m.dev[dst.off..dst.off + dst.len])?
        };
        r.ok_or(NvmeStatus::KV_KEY_DOES_NOT_EXIST)
    }

    async fn delete(&self, ssd: &Ssd, ns: KvNs, key: &[u8]) -> Result<bool, NvmeStatus> {
        self.use_ns(ssd, ns)?;
        let Some(vl) = self.c.value_len(key)? else { return Ok(false) };
        self.c.delete(key)?;
        let mut p = self.per(ns.nsid);
        p.used -= (key.len() + vl) as u64;
        p.n -= 1;
        self.set_per(ns.nsid, p);
        Ok(true)
    }

    async fn exists(&self, ssd: &Ssd, ns: KvNs, key: &[u8]) -> Result<bool, NvmeStatus> {
        self.use_ns(ssd, ns)?;
        Ok(self.c.value_len(key)?.is_some())
    }

    async fn list(&self, ssd: &Ssd, ns: KvNs, from: &[u8], each: &mut dyn FnMut(&[u8]) -> bool) -> Result<(), NvmeStatus> {
        self.use_ns(ssd, ns)?;
        Ok(self.c.scan(from, &mut |k, _| each(k))?)
    }

    fn len(&self, nsid: u32) -> usize {
        self.per(nsid).n
    }
    fn bytes_used(&self, nsid: u32) -> u64 {
        self.per(nsid).used
    }
    fn mounted(&self) -> bool {
        self.mounted.get()
    }
    fn remount(&self) {
        self.mounted.set(false);
    }
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// Clients
// ---------------------------------------------------------------------------------------------------------------------------------------

/// The stub: no store connected.  Replace it with a client for a real database.
#[derive(Debug)]
pub struct NullClient;

impl KvClient for NullClient {
    const NAME: &'static str = "stub (no store connected)";
    const STORES: bool = false;
    const LIMITS: KvLimits = KvLimits { max_key_len: crate::config::KV_MAX_KEY_LEN, max_value_len: crate::config::KV_MAX_VALUE, max_keys: None };
    type Persist = ();
    fn new() -> Self {
        NullClient
    }
    fn into_persist(self) {}
    fn restore(&self, _p: ()) {}
    fn open(&self, _ns: NsId) -> Result<(), ClientError> {
        Err(ClientError::Unavailable)
    }
    fn destroy(&self, _ns: NsId) -> Result<(), ClientError> {
        Err(ClientError::Unavailable)
    }
    fn clear(&self) -> Result<(), ClientError> {
        Err(ClientError::Unavailable)
    }
    fn get(&self, _key: &[u8], _out: &mut [u8]) -> Result<Option<usize>, ClientError> {
        Err(ClientError::Unavailable)
    }
    fn value_len(&self, _key: &[u8]) -> Result<Option<usize>, ClientError> {
        Err(ClientError::Unavailable)
    }
    fn put(&self, _key: &[u8], _val: &[u8]) -> Result<(), ClientError> {
        Err(ClientError::Unavailable)
    }
    fn delete(&self, _key: &[u8]) -> Result<bool, ClientError> {
        Err(ClientError::Unavailable)
    }
    fn scan(&self, _from: &[u8], _each: &mut dyn FnMut(&[u8], usize) -> bool) -> Result<(), ClientError> {
        Err(ClientError::Unavailable)
    }
    fn config(&self) -> Result<u8, ClientError> {
        Err(ClientError::Unavailable)
    }
    fn set_config(&self, _v: u8) -> Result<(), ClientError> {
        Err(ClientError::Unavailable)
    }
}
