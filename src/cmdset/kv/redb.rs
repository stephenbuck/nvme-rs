//! Key-value clients on [redb](https://www.redb.org), an embedded B-tree database.
//!
//! **One database per namespace.**  Each key-value namespace (NSID and generation: deleting the namespace and creating it again makes a
//! new generation) has a redb database of its own, named `ns<nsid>.g<gen>` (`ns4.g0` for the factory namespace).  In it are two tables:
//! the keys -> values (named like the database) and `cfg`, the namespace's configuration byte (bit 0: EDNEK).  Deleting a namespace
//! closes and removes its database; Format NVM / Sanitize empty its key table.  Every Store and Delete is one write transaction, committed
//! (durable for a file) before the command completes.
//!
//! * [`RedbFileClient`] (`kv-redb-file`, needs `std`): a namespace's database is the host file `<dir>/ns<nsid>.g<gen>.redb`; only the
//!   open namespace's file is held open.  `<dir>` is the drive directory's `kv/` for a drive on files ([`crate::file_drive`]), else
//!   `$SSD_KV_REDB_DIR` when set (both are kept), otherwise a fresh directory under the system temp directory that is removed with the drive.  The files survive a power cycle (the `Ssd` hands the directory to the next one).
//! * [`RedbMemClient`] (`kv-redb-mem`): each namespace's database is a redb `InMemoryBackend` of its own: RAM, gone at a power cycle.
//!   redb is built `no_std` for it on a board (it needs `alloc` and atomic compare-and-swap).

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;
use core::ops::Bound;

use redb::{Database, ReadableDatabase, ReadableTable, TableDefinition, TableHandle};

use super::backend::KvLimits;
use super::client::{ClientError, KvClient, NsId};

/// A namespace's configuration byte, in its own database.
const CFG: TableDefinition<&str, u8> = TableDefinition::new("cfg");
const CFG_KEY: &str = "config";
/// redb itself limits neither the key nor the value length (below a few GiB) nor the number of keys: the command set's ceilings apply.
const REDB_LIMITS: KvLimits = KvLimits { max_key_len: usize::MAX, max_value_len: usize::MAX, max_keys: None };
/// redb's page cache, per open database: the store is small and the board's RAM is not.
const CACHE_BYTES: usize = 256 * 1024;

fn io<E>(_: E) -> ClientError {
    ClientError::Io
}

/// The name of namespace `ns`'s database (and of its key table).
#[must_use]
pub fn db_name(ns: NsId) -> String {
    format!("ns{}.g{}", ns.nsid, ns.gen)
}

fn data(name: &str) -> TableDefinition<'_, &'static [u8], &'static [u8]> {
    TableDefinition::new(name)
}

/// A namespace's open database.
struct NsDb {
    ns: NsId,
    name: String,
    db: Database,
}

/// The open databases and the namespace commands go to.
struct Redb {
    dbs: Vec<NsDb>,
    open: Option<NsId>,
}

impl Redb {
    const fn new() -> Self {
        Redb { dbs: Vec::new(), open: None }
    }
    /// The open namespace's database and key table name.
    fn table(&self) -> Result<(&Database, &str), ClientError> {
        let ns = self.open.ok_or(ClientError::Unavailable)?;
        let d = self.dbs.iter().find(|d| d.ns == ns).ok_or(ClientError::Unavailable)?;
        Ok((&d.db, &d.name))
    }
    /// Make `ns` the open namespace: its database (opened or made with `make`, given its name) with both tables.  `keep_others`: the
    /// other namespaces' databases stay open (RAM: closing would lose them); otherwise they are closed.
    fn open(&mut self, ns: NsId, keep_others: bool, make: impl FnOnce(&str) -> Result<Database, ClientError>) -> Result<(), ClientError> {
        if self.open == Some(ns) {
            return Ok(());
        }
        self.open = None;
        if !keep_others {
            self.dbs.retain(|d| d.ns == ns);
        }
        if !self.dbs.iter().any(|d| d.ns == ns) {
            let name = db_name(ns);
            let db = make(&name)?;
            let w = db.begin_write().map_err(io)?;
            w.open_table(data(&name)).map_err(io)?;
            w.open_table(CFG).map_err(io)?;
            w.commit().map_err(io)?;
            self.dbs.push(NsDb { ns, name, db });
        }
        self.open = Some(ns);
        Ok(())
    }
    /// Close `ns`'s database (if open); the caller removes what it was stored in.
    fn close(&mut self, ns: NsId) {
        if self.open == Some(ns) {
            self.open = None;
        }
        self.dbs.retain(|d| d.ns != ns);
    }
    fn clear(&self) -> Result<(), ClientError> {
        let (db, name) = self.table()?;
        let w = db.begin_write().map_err(io)?;
        w.delete_table(data(name)).map_err(io)?;
        w.open_table(data(name)).map_err(io)?;
        w.commit().map_err(io)
    }
    fn get(&self, key: &[u8], out: &mut [u8]) -> Result<Option<usize>, ClientError> {
        let (db, name) = self.table()?;
        let r = db.begin_read().map_err(io)?;
        let t = r.open_table(data(name)).map_err(io)?;
        let r = t.get(key).map_err(io)?.map(|g| {
            let v = g.value();
            let n = v.len().min(out.len());
            out[..n].copy_from_slice(&v[..n]);
            v.len()
        });
        Ok(r)
    }
    fn value_len(&self, key: &[u8]) -> Result<Option<usize>, ClientError> {
        let (db, name) = self.table()?;
        let r = db.begin_read().map_err(io)?;
        let t = r.open_table(data(name)).map_err(io)?;
        let r = t.get(key).map_err(io)?.map(|g| g.value().len());
        Ok(r)
    }
    fn put(&self, key: &[u8], val: &[u8]) -> Result<(), ClientError> {
        let (db, name) = self.table()?;
        let w = db.begin_write().map_err(io)?;
        w.open_table(data(name)).map_err(io)?.insert(key, val).map_err(io)?;
        w.commit().map_err(io)
    }
    fn delete(&self, key: &[u8]) -> Result<bool, ClientError> {
        let (db, name) = self.table()?;
        let w = db.begin_write().map_err(io)?;
        let had = w.open_table(data(name)).map_err(io)?.remove(key).map_err(io)?.is_some();
        w.commit().map_err(io)?;
        Ok(had)
    }
    fn scan(&self, from: &[u8], each: &mut dyn FnMut(&[u8], usize) -> bool) -> Result<(), ClientError> {
        let (db, name) = self.table()?;
        let r = db.begin_read().map_err(io)?;
        let t = r.open_table(data(name)).map_err(io)?;
        // List starts at the key given (KV 1.0e 3.2.2): inclusive
        let lo: Bound<&[u8]> = if from.is_empty() { Bound::Unbounded } else { Bound::Included(from) };
        for e in t.range((lo, Bound::Unbounded)).map_err(io)? {
            let (k, v) = e.map_err(io)?;
            if !each(k.value(), v.value().len()) {
                break;
            }
        }
        Ok(())
    }
    fn config(&self) -> Result<u8, ClientError> {
        let (db, _) = self.table()?;
        let r = db.begin_read().map_err(io)?;
        let t = r.open_table(CFG).map_err(io)?;
        let r = t.get(CFG_KEY).map_err(io)?.map_or(0, |g| g.value());
        Ok(r)
    }
    fn set_config(&self, v: u8) -> Result<(), ClientError> {
        let (db, _) = self.table()?;
        let w = db.begin_write().map_err(io)?;
        w.open_table(CFG).map_err(io)?.insert(CFG_KEY, v).map_err(io)?;
        w.commit().map_err(io)
    }
    /// The tables in the open namespace's database, sorted (for tests and tools).
    fn tables(&self) -> Result<Vec<String>, ClientError> {
        let (db, _) = self.table()?;
        let r = db.begin_read().map_err(io)?;
        let mut v: Vec<String> = r.list_tables().map_err(io)?.map(|t| String::from(t.name())).collect();
        v.sort();
        Ok(v)
    }
}

/// The client methods that only forward to the open table.
macro_rules! forward_to_redb {
    () => {
        fn clear(&self) -> Result<(), ClientError> {
            self.r.borrow().clear()
        }
        fn get(&self, key: &[u8], out: &mut [u8]) -> Result<Option<usize>, ClientError> {
            self.r.borrow().get(key, out)
        }
        fn value_len(&self, key: &[u8]) -> Result<Option<usize>, ClientError> {
            self.r.borrow().value_len(key)
        }
        fn put(&self, key: &[u8], val: &[u8]) -> Result<(), ClientError> {
            self.r.borrow().put(key, val)
        }
        fn delete(&self, key: &[u8]) -> Result<bool, ClientError> {
            self.r.borrow().delete(key)
        }
        fn scan(&self, from: &[u8], each: &mut dyn FnMut(&[u8], usize) -> bool) -> Result<(), ClientError> {
            self.r.borrow().scan(from, each)
        }
        fn config(&self) -> Result<u8, ClientError> {
            self.r.borrow().config()
        }
        fn set_config(&self, v: u8) -> Result<(), ClientError> {
            self.r.borrow().set_config(v)
        }
    };
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// In memory
// ---------------------------------------------------------------------------------------------------------------------------------------

/// redb on `InMemoryBackend`: a database in RAM per namespace.
pub struct RedbMemClient {
    r: RefCell<Redb>,
}

impl core::fmt::Debug for RedbMemClient {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RedbMemClient").finish_non_exhaustive()
    }
}

impl RedbMemClient {
    /// The namespaces that have a database, sorted (`ns<nsid>.g<gen>`).
    pub fn databases(&self) -> Vec<String> {
        let mut v: Vec<String> = self.r.borrow().dbs.iter().map(|d| d.name.clone()).collect();
        v.sort();
        v
    }
    /// The tables in the open namespace's database.
    pub fn tables(&self) -> Result<Vec<String>, ClientError> {
        self.r.borrow().tables()
    }
}

impl KvClient for RedbMemClient {
    const NAME: &'static str = "redb in memory (volatile)";
    const LIMITS: KvLimits = REDB_LIMITS;
    type Persist = ();

    fn new() -> Self {
        RedbMemClient { r: RefCell::new(Redb::new()) }
    }
    fn into_persist(self) {} // RAM: nothing survives a power cycle
    fn restore(&self, _p: ()) {}

    fn open(&self, ns: NsId) -> Result<(), ClientError> {
        self.r.borrow_mut().open(ns, true, |_| {
            Database::builder().set_cache_size(CACHE_BYTES).create_with_backend(redb::backends::InMemoryBackend::new()).map_err(io)
        })
    }
    fn destroy(&self, ns: NsId) -> Result<(), ClientError> {
        self.r.borrow_mut().close(ns); // its RAM goes with it
        Ok(())
    }
    forward_to_redb!();
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// In a file
// ---------------------------------------------------------------------------------------------------------------------------------------

#[cfg(feature = "std")]
pub use file::{RedbDir, RedbFileClient};

#[cfg(feature = "std")]
mod file {
    use super::*;
    use std::path::PathBuf;

    /// The directory holding the databases, and whether it is ours to remove.
    pub struct RedbDir {
        path: PathBuf,
        temp: bool,
    }

impl core::fmt::Debug for RedbDir {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RedbDir").finish_non_exhaustive()
    }
}

    impl RedbDir {
        fn new() -> Self {
            if let Some(d) = std::env::var_os("SSD_KV_REDB_DIR") {
                // the user's: kept
                let path = PathBuf::from(d);
                let _ = std::fs::create_dir_all(&path);
                return RedbDir { path, temp: false };
            }
            use std::sync::atomic::{AtomicU32, Ordering};
            static N: AtomicU32 = AtomicU32::new(0);
            static SWEEP: std::sync::Once = std::sync::Once::new();
            SWEEP.call_once(sweep_stale);
            // made when a database is first opened in it: most drives never open one
            let path = std::env::temp_dir().join(std::format!("{TEMP_PREFIX}{}-{}", std::process::id(), N.fetch_add(1, Ordering::Relaxed)));
            RedbDir { path, temp: true }
        }
        /// `path`, the caller's directory: kept (a drive directory's `kv/`, [`crate::file_drive`]).
        pub fn at(path: impl Into<PathBuf>) -> Self {
            RedbDir { path: path.into(), temp: false }
        }
        /// A namespace's database file (the directory is made when it is first needed).
        fn file(&self, name: &str) -> PathBuf {
            let _ = std::fs::create_dir_all(&self.path);
            self.path.join(std::format!("{name}.redb"))
        }
    }

    const TEMP_PREFIX: &str = "ssdemu-kv-";

    /// Remove the temp directories of processes that have exited (a drive that is never dropped, as in a test, cannot remove its own).
    /// Linux only: a process is alive while `/proc/<pid>` exists.
    fn sweep_stale() {
        if !std::path::Path::new("/proc/self").exists() {
            return;
        }
        let Ok(rd) = std::fs::read_dir(std::env::temp_dir()) else { return };
        for e in rd.flatten() {
            let name = e.file_name();
            let Some(rest) = name.to_str().and_then(|n| n.strip_prefix(TEMP_PREFIX)) else { continue };
            let Some(pid) = rest.split('-').next().and_then(|p| p.parse::<u32>().ok()) else { continue };
            if pid != std::process::id() && !std::path::Path::new(&std::format!("/proc/{pid}")).exists() {
                let _ = std::fs::remove_dir_all(e.path());
            }
        }
    }

    impl Drop for RedbDir {
        fn drop(&mut self) {
            if self.temp {
                let _ = std::fs::remove_dir_all(&self.path);
            }
        }
    }

    /// redb in a host file per namespace.
    pub struct RedbFileClient {
        dir: RefCell<Option<RedbDir>>,
        r: RefCell<Redb>,
    }

impl core::fmt::Debug for RedbFileClient {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RedbFileClient").finish_non_exhaustive()
    }
}

    impl RedbFileClient {
        pub(super) fn path(&self, ns: NsId) -> Result<PathBuf, ClientError> {
            Ok(self.dir.borrow().as_ref().ok_or(ClientError::Unavailable)?.file(&db_name(ns)))
        }
        /// The namespaces that have a database file, sorted (`ns<nsid>.g<gen>`).
        pub fn databases(&self) -> Vec<String> {
            let d = self.dir.borrow();
            let Some(Ok(rd)) = d.as_ref().map(|d| std::fs::read_dir(&d.path)) else { return Vec::new() };
            let mut v: Vec<String> = rd.flatten().filter_map(|e| e.file_name().to_str()?.strip_suffix(".redb").map(String::from)).collect();
            v.sort();
            v
        }
        /// The tables in the open namespace's database.
        pub fn tables(&self) -> Result<Vec<String>, ClientError> {
            self.r.borrow().tables()
        }
    }

    impl KvClient for RedbFileClient {
        const NAME: &'static str = "redb in a host file per namespace";
        const LIMITS: KvLimits = REDB_LIMITS;
        /// The directory: the files in it are the drive's to keep.
        type Persist = Option<RedbDir>;

        fn new() -> Self {
            RedbFileClient { dir: RefCell::new(Some(RedbDir::new())), r: RefCell::new(Redb::new()) }
        }
        fn into_persist(self) -> Option<RedbDir> {
            drop(self.r.into_inner()); // close the databases before the next drive opens them
            self.dir.into_inner()
        }
        fn restore(&self, p: Option<RedbDir>) {
            *self.r.borrow_mut() = Redb::new();
            *self.dir.borrow_mut() = p; // the fresh directory `new` made goes (it is empty)
        }

        fn open(&self, ns: NsId) -> Result<(), ClientError> {
            let path = self.path(ns)?;
            // only the open namespace's file is held open
            self.r.borrow_mut().open(ns, false, |_| Database::builder().set_cache_size(CACHE_BYTES).create(&path).map_err(io))
        }
        fn destroy(&self, ns: NsId) -> Result<(), ClientError> {
            self.r.borrow_mut().close(ns);
            match std::fs::remove_file(self.path(ns)?) {
                Ok(()) => Ok(()),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
                Err(_) => Err(ClientError::Io),
            }
        }
        forward_to_redb!();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn ns(gen: u32) -> NsId {
        NsId { nsid: 4, gen }
    }

    #[test]
    fn each_namespace_has_its_own_database() {
        let c = RedbMemClient::new();
        c.open(ns(0)).unwrap();
        c.put(b"k", b"factory").unwrap();
        c.set_config(1).unwrap();
        assert_eq!(c.tables().unwrap(), ["cfg", "ns4.g0"]);
        // the namespace deleted and created again: a new generation, a new database, empty, with its own configuration
        c.open(ns(1)).unwrap();
        assert_eq!(c.tables().unwrap(), ["cfg", "ns4.g1"], "one key table per database");
        assert_eq!(c.value_len(b"k").unwrap(), None);
        assert_eq!(c.config().unwrap(), 0);
        c.put(b"k", b"second").unwrap();
        assert_eq!(c.databases(), ["ns4.g0", "ns4.g1"]);
        // the first database is untouched
        c.open(ns(0)).unwrap();
        let mut out = [0u8; 16];
        assert_eq!(c.get(b"k", &mut out).unwrap(), Some(7));
        assert_eq!(&out[..7], b"factory");
        assert_eq!(c.config().unwrap(), 1);
        // clearing one leaves the other
        c.clear().unwrap();
        assert_eq!(c.value_len(b"k").unwrap(), None);
        c.open(ns(1)).unwrap();
        assert_eq!(c.value_len(b"k").unwrap(), Some(6));
        // destroying drops the database; opening the namespace again starts empty
        c.destroy(ns(0)).unwrap();
        assert_eq!(c.databases(), ["ns4.g1"]);
        c.open(ns(0)).unwrap();
        assert_eq!((c.value_len(b"k").unwrap(), c.config().unwrap()), (None, 0));
    }

    #[cfg(feature = "std")]
    #[test]
    fn a_file_per_namespace_across_a_power_cycle() {
        let c = RedbFileClient::new();
        c.open(ns(0)).unwrap();
        c.put(b"a", b"0").unwrap();
        c.open(ns(1)).unwrap();
        c.put(b"b", b"1").unwrap();
        c.set_config(1).unwrap();
        assert_eq!(c.databases(), ["ns4.g0", "ns4.g1"]);
        assert_eq!(c.tables().unwrap(), ["cfg", "ns4.g1"]);
        // the next drive gets the directory and opens the same files
        let d = RedbFileClient::new();
        d.restore(c.into_persist());
        d.open(ns(1)).unwrap();
        assert_eq!((d.value_len(b"b").unwrap(), d.value_len(b"a").unwrap(), d.config().unwrap()), (Some(1), None, 1));
        d.open(ns(0)).unwrap();
        assert_eq!((d.value_len(b"a").unwrap(), d.config().unwrap()), (Some(1), 0));
        // deleting a namespace removes its file, the open one included
        d.destroy(ns(0)).unwrap();
        assert_eq!(d.databases(), ["ns4.g1"]);
        assert!(d.get(b"a", &mut []).is_err(), "no namespace open");
        // destroying one that never had a database is a no-op
        d.destroy(ns(7)).unwrap();
    }
}
