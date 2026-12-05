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

use crate::nvme::NvmeStatus;
use crate::system::Ssd;

use super::backend::{KvBackend, KvLimits, Stage};
use super::KV_LIMITS;
use super::{SO_ONLY_IF_EXISTS, SO_ONLY_IF_NEW};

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

/// The backend: NVMe bookkeeping over a [`KvClient`].
#[derive(Debug)]
pub struct ClientKv<C: KvClient> {
    c: C,
    /// `mount` has run for `gen` (`None`: there is no namespace).
    /// The namespace mounted: `Some(None)` none, `Some(Some((nsid, generation)))` that one.
    mounted: Cell<Option<Option<(u32, u32)>>>,
    /// The store answered at the last mount.
    ready: Cell<bool>,
    used: Cell<u64>,
    n: Cell<usize>,
}

impl<C: KvClient> ClientKv<C> {
    fn ready(&self) -> Result<(), NvmeStatus> {
        if self.ready.get() { Ok(()) } else { Err(NvmeStatus::NAMESPACE_NOT_READY) }
    }
    fn forget(&self) {
        self.used.set(0);
        self.n.set(0);
    }
}

impl<C: KvClient> KvBackend for ClientKv<C> {
    const NAME: &'static str = C::NAME;
    const LIMITS: KvLimits = C::LIMITS;
    type Persist = C::Persist;

    fn new() -> Self {
        ClientKv { c: C::new(), mounted: Cell::new(None), ready: Cell::new(false), used: Cell::new(0), n: Cell::new(0) }
    }
    fn into_persist(self) -> C::Persist {
        self.c.into_persist()
    }
    fn restore(&self, p: C::Persist) {
        self.c.restore(p);
    }

    async fn mount(&self, ssd: &Ssd) {
        let gen = ssd.ns.kv().map(|k| (k.nsid, ssd.ns.gen_of(k.nsid)));
        if self.mounted.get() == Some(gen) {
            return;
        }
        self.forget();
        self.ready.set(false);
        ssd.nvme.kv.ednek.set(false);
        if let Some((nsid, g)) = gen {
            // the counts come from the store itself
            let (mut used, mut n) = (0u64, 0usize);
            let r = self.c.open(NsId { nsid, gen: g }).and_then(|()| {
                self.c.scan(&[], &mut |k, vl| {
                    used += (k.len() + vl) as u64;
                    n += 1;
                    true
                })
            });
            if r.is_ok() {
                self.used.set(used);
                self.n.set(n);
                ssd.nvme.kv.ednek.set(self.c.config().unwrap_or(0) & 1 != 0);
                self.ready.set(true);
            }
        }
        self.mounted.set(Some(gen));
    }

    async fn start(&self, ssd: &Ssd) -> Result<(), NvmeStatus> {
        self.mounted.set(None);
        self.mount(ssd).await;
        self.ready()?;
        self.c.clear()?;
        self.c.set_config(0)?;
        self.forget();
        Ok(())
    }

    async fn stop(&self, ssd: &Ssd) {
        if let Some(Some((nsid, g))) = self.mounted.get() {
            let _ = self.c.destroy(NsId { nsid, gen: g });
        }
        let _ = ssd;
        self.forget();
        self.ready.set(false);
        self.mounted.set(Some(None));
    }

    async fn clear(&self, _ssd: &Ssd) -> Result<(), NvmeStatus> {
        if self.mounted.get() == Some(None) || !C::STORES {
            return Ok(()); // no namespace, or nothing stored to erase
        }
        self.ready()?;
        self.c.clear()?;
        self.forget();
        Ok(())
    }

    async fn save_config(&self, ssd: &Ssd) -> Result<(), NvmeStatus> {
        self.ready()?;
        Ok(self.c.set_config(u8::from(ssd.nvme.kv.ednek.get()))?)
    }

    async fn put(&self, ssd: &Ssd, key: &[u8], val: Stage, so: u32, cap: u64) -> Result<(), NvmeStatus> {
        self.ready()?;
        let old = self.c.value_len(key)?;
        match old {
            None if so & SO_ONLY_IF_EXISTS != 0 => return Err(NvmeStatus::KV_KEY_DOES_NOT_EXIST),
            Some(_) if so & SO_ONLY_IF_NEW != 0 => return Err(NvmeStatus::KV_KEY_EXISTS),
            _ => {}
        }
        let old_bytes = old.map_or(0, |v| (key.len() + v) as u64);
        let nu = self.used.get() - old_bytes + (key.len() + val.len) as u64;
        let too_many = old.is_none() && KV_LIMITS.max_keys.is_some_and(|m| self.n.get() >= m.get());
        if nu > cap || too_many {
            return Err(NvmeStatus::CAPACITY_EXCEEDED);
        }
        {
            let m = ssd.mem.borrow();
            self.c.put(key, &m.dev[val.off..val.off + val.len])?;
        }
        self.used.set(nu);
        if old.is_none() {
            self.n.set(self.n.get() + 1);
        }
        Ok(())
    }

    async fn get(&self, ssd: &Ssd, key: &[u8], dst: Stage) -> Result<usize, NvmeStatus> {
        self.ready()?;
        let r = {
            let mut m = ssd.mem.borrow_mut();
            self.c.get(key, &mut m.dev[dst.off..dst.off + dst.len])?
        };
        match r {
            Some(vlen) => Ok(vlen),
            None => Err(NvmeStatus::KV_KEY_DOES_NOT_EXIST),
        }
    }

    async fn delete(&self, _ssd: &Ssd, key: &[u8]) -> Result<bool, NvmeStatus> {
        self.ready()?;
        let Some(vl) = self.c.value_len(key)? else { return Ok(false) };
        self.c.delete(key)?;
        self.used.set(self.used.get() - (key.len() + vl) as u64);
        self.n.set(self.n.get() - 1);
        Ok(true)
    }

    async fn exists(&self, _ssd: &Ssd, key: &[u8]) -> Result<bool, NvmeStatus> {
        self.ready()?;
        Ok(self.c.value_len(key)?.is_some())
    }

    async fn list(&self, _ssd: &Ssd, from: &[u8], each: &mut dyn FnMut(&[u8]) -> bool) -> Result<(), NvmeStatus> {
        self.ready()?;
        Ok(self.c.scan(from, &mut |k, _| each(k))?)
    }

    fn len(&self) -> usize {
        self.n.get()
    }
    fn bytes_used(&self) -> u64 {
        self.used.get()
    }
    fn mounted(&self) -> bool {
        self.mounted.get().is_some()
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
