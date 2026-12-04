//! Self-encrypting drive (feature `encryption`): the inline cipher in front of the media and the bookkeeping that keeps its keys in step with
//! the namespaces and the Opal locking rows.  See `docs/ENCRYPTION.md`.
//!
//! * [`Crypt`] belongs to the subsystem.  It holds the cipher engine (pluggable, [`CipherEngine`]), the key store ([`KeyStore`]) and the
//!   *key map*: which key slot each media LBA belongs to.  [`SealedMedia`](crate::media::SealedMedia) calls it for every block read or
//!   written; nothing else touches plaintext on its way to the flash.
//! * [`Ssd::crypt_sync`] runs after anything that can change the map or the keys (a Security Send, namespace management, Format, Sanitize,
//!   boot): it makes the keys the slots need, replaces those an Opal method erased (GenKey, Revert, RevertSP, a deleted namespace), seals
//!   and unseals keys as ranges lock and unlock, moves data whose slot changed to its new key (an Opal range that was redefined), and
//!   closes the Locking SP key when the session ends.

use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use super::engine::{CipherBackend, CipherEngine, CipherError, CipherStats, Counted};
use super::keystore::{Kek, KeyStore, SlotView, DRIVE_SLOT};
use super::rng::SecretRng;
use crate::ftl::FtlError;
use crate::nvme::{NSID, NS_DYN_COUNT, NS_DYN_FIRST};
use crate::system::Ssd;
use crate::config::PAGE_SIZE;

/// One extent of the key map: media LBAs `start .. end` use key slot `slot`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Extent {
    pub start: u64,
    pub end: u64,
    pub slot: u8,
}

impl Extent {
    #[must_use]
    pub fn contains(&self, lba: u64) -> bool {
        self.start <= lba && lba < self.end
    }
}

/// The key slot of media LBA `lba` under key map `map`: the first extent that holds it, else [`DRIVE_SLOT`].
fn slot_in(map: &[Extent], lba: u64) -> usize {
    map.iter().find(|e| e.contains(lba)).map_or(DRIVE_SLOT, |e| usize::from(e.slot))
}

/// A key slot as the key map stores it.  Slots are below `KEY_SLOTS` (32); anything else is a bug, and gets the drive slot.
#[cfg(feature = "tcg")]
fn slot_u8(slot: usize) -> u8 {
    u8::try_from(slot).ok().filter(|&s| usize::from(s) < super::engine::KEY_SLOTS).unwrap_or(DRIVE_SLOT as u8)
}

/// The media error for an engine refusal: a missing key is a locked range (Access Denied), anything else a media failure.
fn cipher_error(e: CipherError) -> FtlError {
    match e {
        CipherError::NoKey => FtlError::Locked,
        CipherError::BadLength | CipherError::Engine => FtlError::Media,
    }
}

/// The subsystem's inline cipher.
pub struct Crypt {
    pub(crate) engine: RefCell<Counted>,
    pub(crate) keys: RefCell<KeyStore>,
    pub(crate) rng: SecretRng,
    /// Ranges first (they win), then namespaces; everything else is [`DRIVE_SLOT`].
    map: RefCell<Vec<Extent>>,
    /// The plan's buffers (key map, slots wanted), kept between [`Ssd::crypt_sync`] calls so a namespace or locking change allocates
    /// nothing.
    plan: RefCell<(Vec<Extent>, Vec<SlotWant>)>,
    /// Ciphertext buffers, one per write in flight (writes to several dies overlap); kept, so steady state allocates nothing.
    scratch: RefCell<Vec<Vec<u8>>>,
    /// Bumped whenever the durable record (`nor::KEY_KEYS`) may have changed.
    revision: Cell<u32>,
    /// The keys were made before the random generator had real entropy and nothing has been encrypted with them yet: a board's
    /// [`Ssd::seed_entropy`] replaces them.
    provisional: Cell<bool>,
}

impl core::fmt::Debug for Crypt {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Crypt").field("engine", &self.engine.borrow().engine.name()).finish_non_exhaustive()
    }
}

/// What the shell's `crypto` command shows.
#[derive(Clone, Debug)]
pub struct CryptView {
    pub engine: &'static str,
    pub stats: CipherStats,
    pub slots: Vec<SlotView>,
    pub map: Vec<Extent>,
    pub lsk_open: bool,
    pub lsk_authorities: usize,
    pub erases: u64,
}

impl Crypt {
    #[must_use]
    pub fn new() -> Self {
        let rng = SecretRng::new();
        let keys = KeyStore::new(&rng);
        let provisional = !rng.is_seeded();
        Crypt {
            engine: RefCell::new(Counted::new(CipherBackend::default())),
            keys: RefCell::new(keys),
            rng,
            map: RefCell::new(Vec::with_capacity(Self::PLAN_MAX)),
            plan: RefCell::new((Vec::with_capacity(Self::PLAN_MAX), Vec::with_capacity(Self::PLAN_MAX))),
            scratch: RefCell::new(Self::scratch_pool()),
            revision: Cell::new(0),
            provisional: Cell::new(provisional),
        }
    }

    /// The key slot of media LBA `lba`.
    pub fn slot_of(&self, lba: u64) -> usize {
        slot_in(&self.map.borrow(), lba)
    }

    /// More writes than this in flight at once allocate (and free) their extra buffers.
    const SCRATCH_MAX: usize = 16;

    /// The ciphertext pool at start: a page per command worker (each has at most one write in flight), so the first writes, and the
    /// re-encryption of a namespace change, take a buffer rather than allocate one.
    fn scratch_pool() -> Vec<Vec<u8>> {
        let mut pool = Vec::with_capacity(Self::SCRATCH_MAX);
        pool.extend((0..crate::config::SSD_NUM_CTX.min(Self::SCRATCH_MAX)).map(|_| alloc::vec![0u8; PAGE_SIZE]));
        pool
    }
    /// Extents and wanted slots a plan can hold without growing: one per key slot, twice over (a range row and its namespace's
    /// global row) with room to spare.
    const PLAN_MAX: usize = 2 * super::engine::KEY_SLOTS;

    /// `data` encrypted for `lba`, in a buffer to hand back with [`give_back`](Self::give_back).
    pub(crate) fn seal(&self, lba: u32, data: &[u8]) -> Result<Vec<u8>, FtlError> {
        let mut buf = self.scratch.borrow_mut().pop().unwrap_or_default();
        buf.clear();
        buf.extend_from_slice(data);
        let slot = self.slot_of(u64::from(lba));
        match self.engine.borrow_mut().encrypt(slot, u64::from(lba), &mut buf) {
            Ok(()) => {
                self.provisional.set(false);
                Ok(buf)
            }
            Err(e) => {
                crate::types::wipe(&mut buf); // not encrypted: it still holds plaintext
                self.give_back(buf);
                Err(cipher_error(e))
            }
        }
    }

    /// Return a buffer from [`seal`](Self::seal) to the pool.  It holds ciphertext only, so it is not wiped.
    pub(crate) fn give_back(&self, buf: Vec<u8>) {
        let mut pool = self.scratch.borrow_mut();
        if pool.len() < Self::SCRATCH_MAX {
            pool.push(buf);
        }
    }

    /// Decrypt `buf`, read from `lba`.
    pub(crate) fn open(&self, lba: u32, buf: &mut [u8]) -> Result<(), FtlError> {
        let slot = self.slot_of(u64::from(lba));
        self.engine.borrow_mut().decrypt(slot, u64::from(lba), buf).map_err(cipher_error)
    }

    pub(crate) fn changed(&self) {
        self.revision.set(self.revision.get().wrapping_add(1));
    }

    /// Changes to the durable record so far.
    pub(crate) fn revision(&self) -> u32 {
        self.revision.get()
    }

    /// Move the keys, the engine and the generator of `old` (the subsystem before a power cycle) into this one, then power on.
    pub(crate) fn take_over(&self, old: &Crypt) {
        core::mem::swap(&mut *self.keys.borrow_mut(), &mut *old.keys.borrow_mut());
        core::mem::swap(&mut *self.engine.borrow_mut(), &mut *old.engine.borrow_mut());
        (*self.map.borrow_mut()).clone_from(&old.map.borrow());
        self.provisional.set(false);
        self.keys.borrow_mut().power_on(&mut self.engine.borrow_mut());
    }

    pub fn view(&self) -> CryptView {
        let e = self.engine.borrow();
        let k = self.keys.borrow();
        CryptView { engine: e.engine.name(), stats: e.stats, slots: k.view(), map: self.map.borrow().clone(), lsk_open: k.lsk_open(), lsk_authorities: k.lsk_authorities(), erases: k.erases }
    }
}

impl Default for Crypt {
    fn default() -> Self {
        Self::new()
    }
}

/// What one key slot must look like (from the Opal locking rows, or the namespaces).
#[derive(Clone, Copy, Debug)]
pub(crate) struct SlotWant {
    pub slot: usize,
    pub kgen: u32,
    pub sealed: bool,
    /// Read-locked: its key leaves RAM when the session ends.
    #[cfg_attr(not(feature = "tcg"), allow(dead_code))] // only Opal locks ranges
    pub locked: bool,
}

impl Ssd {
    /// Does the compiled cipher backend really encrypt?  (Level 0 Discovery's `MediaEncryption` bit.)
    pub fn media_encrypted(&self) -> bool {
        self.crypt().engine.borrow().engine.encrypts()
    }

    /// The subsystem's inline cipher.
    pub fn crypt(&self) -> &Rc<Crypt> {
        &self.sub.crypt
    }

    /// Replace the cipher backend with another of this build's [`CipherBackend`] variants.  The unsealed keys are loaded into the new one
    /// (sealed ones wait for a password again); the old one is cleared.
    pub fn set_cipher_backend(&self, engine: CipherBackend) {
        let c = self.crypt();
        let mut eng = c.engine.borrow_mut();
        eng.engine.clear_all();
        *eng = Counted::new(engine);
        c.keys.borrow_mut().power_on(&mut eng);
    }

    /// The media extent of an NVM namespace: (base, size).
    fn crypt_ns_extent(&self, nsid: u32) -> Option<(u64, u64)> {
        if self.nvme.version < crate::nvme::NvmeVersion::V2_0 {
            return (nsid == NSID).then_some((0, crate::config::LOGICAL_BLOCKS as u64));
        }
        if nsid != NSID && !(NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT).contains(&nsid) {
            return None; // the other command sets' namespaces keep their pages in the drive's slot
        }
        self.ns.get(nsid).filter(|e| e.nsze > 0).map(|e| (e.base, e.nsze))
    }

    /// The key map (ranges first, then namespaces) and the slots it needs, into `map` and `want` (cleared first).
    fn crypt_plan_into(&self, map: &mut Vec<Extent>, want: &mut Vec<SlotWant>) {
        map.clear();
        want.clear();
        #[cfg(feature = "tcg")]
        {
            self.opal_each_key_row(|r| {
                want.push(SlotWant { slot: r.row, kgen: r.kgen, sealed: r.sealed, locked: r.locked });
                let Some((base, size)) = self.crypt_ns_extent(r.nsid) else { return };
                if !r.global && r.len > 0 {
                    let s = base + r.start.min(size);
                    map.push(Extent { start: s, end: base + (r.start + r.len).min(size), slot: slot_u8(r.row) });
                }
            });
            self.opal_each_key_row(|r| {
                if let Some((base, size)) = self.crypt_ns_extent(r.nsid).filter(|_| r.global) {
                    map.push(Extent { start: base, end: base + size, slot: slot_u8(r.row) });
                }
            });
        }
        #[cfg(not(feature = "tcg"))]
        for nsid in core::iter::once(NSID).chain(NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT) {
            if let Some((base, size)) = self.crypt_ns_extent(nsid) {
                map.push(Extent { start: base, end: base + size, slot: nsid as u8 });
                want.push(SlotWant { slot: nsid as usize, kgen: 0, sealed: false, locked: false });
            }
        }
        want.push(SlotWant { slot: DRIVE_SLOT, kgen: 0, sealed: false, locked: false });
    }

    /// Bring the keys and the key map in step with the namespaces and the locking state (see the module documentation).  Returns
    /// whether the durable key record changed (it then has to reach NOR before the command that caused it completes).
    pub(crate) async fn crypt_sync(&self) -> bool {
        let c = self.crypt().clone();
        let before = c.keys.borrow().generation();
        // the plan's buffers, taken for the call (a call that overlaps this one finds them empty and allocates its own)
        let (mut map, mut want) = core::mem::take(&mut *c.plan.borrow_mut());
        self.crypt_plan_into(&mut map, &mut want);
        #[cfg(feature = "tcg")]
        {
            let (epoch, auth_keks, pin_keks) = self.opal_take_keks();
            if epoch != c.keys.borrow().epoch {
                c.keys.borrow_mut().revert(epoch, &c.rng, &mut c.engine.borrow_mut());
            }
            for (a, k) in &auth_keks {
                c.keys.borrow_mut().authenticated(*a, k, &c.rng, &mut c.engine.borrow_mut());
            }
            for (a, k) in &pin_keks {
                c.keys.borrow_mut().wrap_for(*a, k);
            }
        }
        // slots that never had a key get one before data moves into them
        for w in &want {
            let fresh = !c.keys.borrow().has(w.slot);
            if fresh {
                c.keys.borrow_mut().ensure(w.slot, w.kgen, &c.rng, &mut c.engine.borrow_mut());
            }
        }
        if *c.map.borrow() != map {
            self.crypt_move(&c, &map).await;
        }
        for w in &want {
            c.keys.borrow_mut().ensure(w.slot, w.kgen, &c.rng, &mut c.engine.borrow_mut()); // a new generation: cryptographic erase
            c.keys.borrow_mut().set_sealed(w.slot, w.sealed, &mut c.engine.borrow_mut());
        }
        #[cfg(feature = "tcg")]
        if !self.opal_session_open() {
            c.keys.borrow_mut().close(|s| want.iter().any(|w| w.slot == s && w.locked), &mut c.engine.borrow_mut());
        }
        *c.plan.borrow_mut() = (map, want);
        let changed = c.keys.borrow().generation() != before;
        if changed {
            c.changed();
        }
        changed
    }


    /// The map changes to `map`: every written block whose slot changes is decrypted with its old key and encrypted with its new one
    /// (a block whose old key is not in RAM cannot be: it is deallocated, as a cryptographic erase would leave it).
    async fn crypt_move(&self, c: &Crypt, map: &[Extent]) {
        let mut buf = c.scratch.borrow_mut().pop().unwrap_or_default();
        buf.resize(PAGE_SIZE, 0);
        let mut m = self.ftl.lock().await;
        // The extents' boundaries split the media into intervals in which both the old and the new slot are constant: only the
        // intervals whose slot changes are walked (everything outside every extent is the drive's slot in both maps).  The old map
        // stays in place, read in short borrows (none across an await), until the move is done.  No allocation.
        let next_bound = |x: u64| c.map.borrow().iter().chain(map).flat_map(|e| [e.start, e.end]).filter(|&b| b > x).min();
        let mut lo = c.map.borrow().iter().chain(map).map(|e| e.start).min();
        while let Some(a) = lo {
            let Some(b) = next_bound(a) else { break };
            let (from, to) = (c.slot_of(a), slot_in(map, a));
            for lba in (a..b).take_while(|_| from != to) {
                let Ok(l) = u32::try_from(lba) else { break }; // the media's LBAs are 32-bit: nothing is mapped above
                if !m.is_mapped(l) {
                    continue;
                }
                let raw: &mut crate::media::AnyMedia = &mut m; // ciphertext in, ciphertext out
                let ok = raw.read(l, &mut buf).await.is_ok() && {
                    let mut e = c.engine.borrow_mut();
                    e.decrypt(from, lba, &mut buf).is_ok() && e.encrypt(to, lba, &mut buf).is_ok()
                };
                if !ok || raw.write(l, &buf).await.is_err() {
                    raw.trim(l);
                }
            }
            lo = Some(b);
        }
        crate::types::wipe(&mut buf); // it held plaintext
        c.give_back(buf);
        let mut cur = c.map.borrow_mut();
        cur.clear();
        cur.extend_from_slice(map);
    }

    /// The Opal session ended outside a Security Send (a controller reset, a stack reset): the Locking SP key and the keys of
    /// read-locked sealed ranges leave RAM.
    #[cfg(feature = "tcg")]
    pub(crate) fn crypt_session_closed(&self) {
        let c = self.crypt();
        let mut locked = [false; super::engine::KEY_SLOTS];
        self.opal_each_key_row(|r| {
            if let Some(l) = locked.get_mut(r.row) {
                *l |= r.locked;
            }
        });
        c.keys.borrow_mut().close(|s| locked.get(s).copied().unwrap_or(false), &mut c.engine.borrow_mut());
    }

    /// The key map and keys at build time (a blank drive: nothing to move).
    pub(crate) fn crypt_init(&self) {
        let c = self.crypt();
        let (mut map, mut want) = core::mem::take(&mut *c.plan.borrow_mut());
        self.crypt_plan_into(&mut map, &mut want);
        for w in &want {
            c.keys.borrow_mut().ensure(w.slot, w.kgen, &c.rng, &mut c.engine.borrow_mut());
        }
        c.map.borrow_mut().clone_from(&map);
        *c.plan.borrow_mut() = (map, want);
    }

    /// Cryptographic erase of the slots `f` picks: new keys (feature `crypto-erase`: Format NVM SES 2, Sanitize Crypto Erase).
    #[cfg(feature = "crypto-erase")]
    pub(crate) fn crypt_erase(&self, f: impl Fn(usize) -> bool) {
        let c = self.crypt();
        for slot in 0..super::engine::KEY_SLOTS {
            if c.keys.borrow().has(slot) && f(slot) {
                c.keys.borrow_mut().rekey(slot, &c.rng, &mut c.engine.borrow_mut());
            }
        }
        c.changed();
    }

    /// The slots holding blocks of namespace `nsid`.
    #[cfg(feature = "crypto-erase")]
    pub(crate) fn crypt_ns_slots(&self, nsid: u32) -> Vec<usize> {
        let Some((base, size)) = self.crypt_ns_extent(nsid) else { return Vec::new() };
        let mut v: Vec<usize> = self.crypt().map.borrow().iter().filter(|e| e.start < base + size && base < e.end).map(|e| e.slot as usize).collect();
        v.sort_unstable();
        v.dedup();
        v
    }

    /// A board seeded the generator: keys made before that (from the clock) are replaced, if nothing was encrypted with them yet.
    pub(crate) fn crypt_entropy_seeded(&self, entropy: &[u8]) {
        let c = self.crypt();
        c.rng.seed(entropy);
        if c.provisional.replace(false) {
            *c.keys.borrow_mut() = KeyStore::new(&c.rng);
            c.engine.borrow_mut().engine.clear_all();
            self.crypt_init();
            c.changed();
        }
    }

    /// For the shell.
    pub fn crypt_view(&self) -> CryptView {
        self.crypt().view()
    }

    /// The key that wraps the device secret in the NOR record: derived from the OTP fuses' UDS, which never leaves the chip.  `None`
    /// without fuses (no feature `otp`, or a UDS not programmed yet): the record then holds the device secret as it is.
    fn crypt_root(&self) -> Option<Kek> {
        #[cfg(feature = "otp")]
        {
            let uds = zeroize::Zeroizing::new(self.nvme.otp.uds());
            if uds.iter().any(|&b| b != 0) {
                return Some(zeroize::Zeroizing::new(crate::crypto::sha256::hmac_sha256(&uds[..], b"nvme-rs key store root")));
            }
        }
        None
    }

    /// Is there a root key (a programmed UDS)?  As [`crypt_root`](Self::crypt_root) without deriving it: asked at every NOR flush.
    fn crypt_has_root(&self) -> bool {
        #[cfg(feature = "otp")]
        {
            zeroize::Zeroizing::new(self.nvme.otp.uds()).iter().any(|&b| b != 0)
        }
        #[cfg(not(feature = "otp"))]
        false
    }

    /// What the NOR record depends on: the key store's revision, and whether a root key wraps it (programming the fuses rewrites it).
    pub(crate) fn crypt_record_state(&self) -> (u32, bool) {
        (self.crypt().revision(), self.crypt_has_root())
    }

    /// The record the NOR log keeps (`nor::KEY_KEYS`), appended to `v`.
    pub(crate) fn crypt_durable_into(&self, v: &mut Vec<u8>) {
        self.crypt().keys.borrow().durable_into(v, self.crypt_root().as_ref());
    }

    /// Take the key store from a record read at boot.  `false` if it cannot be read, or is wrapped under fuses this chip does not have
    /// (the factory keys stay).
    pub(crate) fn crypt_restore_durable(&self, b: &[u8]) -> bool {
        let Some(k) = KeyStore::from_durable(b, self.crypt_root().as_ref()) else { return false };
        let c = self.crypt();
        *c.keys.borrow_mut() = k;
        c.provisional.set(false);
        c.keys.borrow_mut().power_on(&mut c.engine.borrow_mut());
        // what the start-up tasks read from the media under the keys made at start is read again, under these
        self.zns_remount();
        self.kv_remount();
        true
    }
}
