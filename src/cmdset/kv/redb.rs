//! Key-value clients on [redb](https://www.redb.org), an embedded B-tree database: one database per namespace generation, a table of
//! keys -> values and a table holding the configuration byte.  Every Store and Delete is one write transaction, committed (durable for a
//! file) before the command completes.
//!
//! * [`RedbFileClient`] (`kv-redb-file`, needs `std`): the database is a host file, `<dir>/kv-<generation>.redb`.  `<dir>` is
//!   `$SSD_KV_REDB_DIR` when set (and is kept), otherwise a fresh directory under the system temp directory that is removed with the
//!   drive.  The files survive a power cycle (the `Ssd` hands the directory to the next one); deleting the namespace removes its file.
//! * [`RedbMemClient`] (`kv-redb-mem`): the database is redb's `InMemoryBackend`: RAM, gone at a power cycle.  redb is built `no_std`
//!   for it on a board (it needs `alloc` and atomic compare-and-swap).

use core::cell::RefCell;
use core::ops::Bound;

use redb::{Database, ReadableDatabase, ReadableTable, TableDefinition};

use super::backend::KvLimits;
use super::client::{ClientError, KvClient};

const DATA: TableDefinition<&[u8], &[u8]> = TableDefinition::new("kv");
const CFG: TableDefinition<&str, u8> = TableDefinition::new("cfg");
const CFG_KEY: &str = "config";
/// redb itself limits neither the key nor the value length (below a few GiB) nor the number of keys: the command set's ceilings apply.
const REDB_LIMITS: KvLimits = KvLimits { max_key_len: usize::MAX, max_value_len: usize::MAX, max_keys: 0 };
/// redb's page cache: the store is small and the board's RAM is not.
const CACHE_BYTES: usize = 256 * 1024;

fn io<E>(_: E) -> ClientError {
    ClientError::Io
}

/// The operations on an open database, shared by both clients.
struct Db(Database);

impl Db {
    /// The tables exist in a database once it has been opened here.
    fn init(db: Database) -> Result<Self, ClientError> {
        let w = db.begin_write().map_err(io)?;
        w.open_table(DATA).map_err(io)?;
        w.open_table(CFG).map_err(io)?;
        w.commit().map_err(io)?;
        Ok(Db(db))
    }
    fn clear(&self) -> Result<(), ClientError> {
        let w = self.0.begin_write().map_err(io)?;
        w.delete_table(DATA).map_err(io)?;
        w.open_table(DATA).map_err(io)?;
        w.commit().map_err(io)
    }
    fn get(&self, key: &[u8], out: &mut [u8]) -> Result<Option<usize>, ClientError> {
        let r = self.0.begin_read().map_err(io)?;
        let t = r.open_table(DATA).map_err(io)?;
        let r = t.get(key).map_err(io)?.map(|g| {
            let v = g.value();
            let n = v.len().min(out.len());
            out[..n].copy_from_slice(&v[..n]);
            v.len()
        });
        Ok(r)
    }
    fn value_len(&self, key: &[u8]) -> Result<Option<usize>, ClientError> {
        let r = self.0.begin_read().map_err(io)?;
        let t = r.open_table(DATA).map_err(io)?;
        let r = t.get(key).map_err(io)?.map(|g| g.value().len());
        Ok(r)
    }
    fn put(&self, key: &[u8], val: &[u8]) -> Result<(), ClientError> {
        let w = self.0.begin_write().map_err(io)?;
        w.open_table(DATA).map_err(io)?.insert(key, val).map_err(io)?;
        w.commit().map_err(io)
    }
    fn delete(&self, key: &[u8]) -> Result<bool, ClientError> {
        let w = self.0.begin_write().map_err(io)?;
        let had = w.open_table(DATA).map_err(io)?.remove(key).map_err(io)?.is_some();
        w.commit().map_err(io)?;
        Ok(had)
    }
    fn scan(&self, after: &[u8], each: &mut dyn FnMut(&[u8], usize) -> bool) -> Result<(), ClientError> {
        let r = self.0.begin_read().map_err(io)?;
        let t = r.open_table(DATA).map_err(io)?;
        let lo: Bound<&[u8]> = if after.is_empty() { Bound::Unbounded } else { Bound::Excluded(after) };
        for e in t.range((lo, Bound::Unbounded)).map_err(io)? {
            let (k, v) = e.map_err(io)?;
            if !each(k.value(), v.value().len()) {
                break;
            }
        }
        Ok(())
    }
    fn config(&self) -> Result<u8, ClientError> {
        let r = self.0.begin_read().map_err(io)?;
        let t = r.open_table(CFG).map_err(io)?;
        let r = t.get(CFG_KEY).map_err(io)?.map_or(0, |g| g.value());
        Ok(r)
    }
    fn set_config(&self, v: u8) -> Result<(), ClientError> {
        let w = self.0.begin_write().map_err(io)?;
        w.open_table(CFG).map_err(io)?.insert(CFG_KEY, v).map_err(io)?;
        w.commit().map_err(io)
    }
}

/// The client methods that only forward to the open database.
macro_rules! forward_to_db {
    () => {
        fn clear(&self) -> Result<(), ClientError> {
            self.db(|d| d.clear())
        }
        fn get(&self, key: &[u8], out: &mut [u8]) -> Result<Option<usize>, ClientError> {
            self.db(|d| d.get(key, out))
        }
        fn value_len(&self, key: &[u8]) -> Result<Option<usize>, ClientError> {
            self.db(|d| d.value_len(key))
        }
        fn put(&self, key: &[u8], val: &[u8]) -> Result<(), ClientError> {
            self.db(|d| d.put(key, val))
        }
        fn delete(&self, key: &[u8]) -> Result<bool, ClientError> {
            self.db(|d| d.delete(key))
        }
        fn scan(&self, after: &[u8], each: &mut dyn FnMut(&[u8], usize) -> bool) -> Result<(), ClientError> {
            self.db(|d| d.scan(after, each))
        }
        fn config(&self) -> Result<u8, ClientError> {
            self.db(|d| d.config())
        }
        fn set_config(&self, v: u8) -> Result<(), ClientError> {
            self.db(|d| d.set_config(v))
        }
    };
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// In memory
// ---------------------------------------------------------------------------------------------------------------------------------------

/// redb on `InMemoryBackend`: the open namespace generation's database.
pub struct RedbMemClient {
    open: RefCell<Option<(u32, Db)>>,
}

impl RedbMemClient {
    fn db<R>(&self, f: impl FnOnce(&Db) -> Result<R, ClientError>) -> Result<R, ClientError> {
        let o = self.open.borrow();
        let (_, d) = o.as_ref().ok_or(ClientError::Unavailable)?;
        f(d)
    }
}

impl KvClient for RedbMemClient {
    const NAME: &'static str = "redb in memory (volatile)";
    const LIMITS: KvLimits = REDB_LIMITS;
    type Persist = ();

    fn new() -> Self {
        RedbMemClient { open: RefCell::new(None) }
    }
    fn into_persist(self) {} // RAM: nothing survives a power cycle
    fn restore(&self, _p: ()) {}

    fn open(&self, gen: u32) -> Result<(), ClientError> {
        if self.open.borrow().as_ref().is_some_and(|(g, _)| *g == gen) {
            return Ok(());
        }
        let db = Database::builder().set_cache_size(CACHE_BYTES).create_with_backend(redb::backends::InMemoryBackend::new()).map_err(io)?;
        *self.open.borrow_mut() = Some((gen, Db::init(db)?));
        Ok(())
    }
    fn destroy(&self, gen: u32) -> Result<(), ClientError> {
        let mut o = self.open.borrow_mut();
        if o.as_ref().is_some_and(|(g, _)| *g == gen) {
            *o = None;
        }
        Ok(())
    }
    forward_to_db!();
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
        fn file(&self, gen: u32) -> PathBuf {
            let _ = std::fs::create_dir_all(&self.path);
            self.path.join(std::format!("kv-{gen}.redb"))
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

    /// redb in a host file per namespace generation.
    pub struct RedbFileClient {
        dir: RefCell<Option<RedbDir>>,
        open: RefCell<Option<(u32, Db)>>,
    }

    impl RedbFileClient {
        fn db<R>(&self, f: impl FnOnce(&Db) -> Result<R, ClientError>) -> Result<R, ClientError> {
            let o = self.open.borrow();
            let (_, d) = o.as_ref().ok_or(ClientError::Unavailable)?;
            f(d)
        }
        fn path(&self, gen: u32) -> Result<PathBuf, ClientError> {
            Ok(self.dir.borrow().as_ref().ok_or(ClientError::Unavailable)?.file(gen))
        }
    }

    impl KvClient for RedbFileClient {
        const NAME: &'static str = "redb in a host file";
        const LIMITS: KvLimits = REDB_LIMITS;
        /// The directory: the files in it are the drive's to keep.
        type Persist = Option<RedbDir>;

        fn new() -> Self {
            RedbFileClient { dir: RefCell::new(Some(RedbDir::new())), open: RefCell::new(None) }
        }
        fn into_persist(self) -> Option<RedbDir> {
            drop(self.open.into_inner()); // close the database before the next drive opens it
            self.dir.into_inner()
        }
        fn restore(&self, p: Option<RedbDir>) {
            *self.open.borrow_mut() = None;
            *self.dir.borrow_mut() = p; // the fresh directory `new` made goes (it is empty)
        }

        fn open(&self, gen: u32) -> Result<(), ClientError> {
            if self.open.borrow().as_ref().is_some_and(|(g, _)| *g == gen) {
                return Ok(());
            }
            *self.open.borrow_mut() = None;
            let db = Database::builder().set_cache_size(CACHE_BYTES).create(self.path(gen)?).map_err(io)?;
            *self.open.borrow_mut() = Some((gen, Db::init(db)?));
            Ok(())
        }
        fn destroy(&self, gen: u32) -> Result<(), ClientError> {
            {
                let mut o = self.open.borrow_mut();
                if o.as_ref().is_some_and(|(g, _)| *g == gen) {
                    *o = None;
                }
            }
            match std::fs::remove_file(self.path(gen)?) {
                Ok(()) => Ok(()),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
                Err(_) => Err(ClientError::Io),
            }
        }
        forward_to_db!();
    }
}
