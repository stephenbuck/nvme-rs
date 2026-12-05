//! Namespace Management (opcode 0Dh) and Namespace Attachment (15h), NVMe 2.0 and later.
//!
//! What can be managed: **NVM command set namespaces**.  Their logical blocks are carved out of the one
//! LBA space of the FTL (`LOGICAL_BLOCKS`), each as a contiguous extent `[base, base + nsze)`:
//!
//! ```text
//!   NSID 1        full-size NVM namespace at power-up, attached (it can be deleted and created again)
//!   NSID 2, 3     Compute and memory (SLM) namespaces: fixed, present while the build has them; Namespace Management
//!                 neither creates nor deletes them (CP 1.2 section 4.1.7, SLM 1.2 section 4.1.8)
//!   NSID 4 ..= 16 the pool (NS_DYN_COUNT of them): NVM namespaces, and the one key-value and one zoned namespace, each
//!                 created by the host and given the lowest free NSID.  The key-value and zoned namespaces are active at
//!                 once (Attach on them is rejected); [`NsTable`] records which NSID holds them.
//! ```
//!
//! Create allocates the lowest free NSID (the new NSID is returned in CQE DW0), first-fit in the LBA
//! space; capacity left in several holes cannot be used for one namespace (no defragmentation, no
//! non-contiguous namespaces).  Thin provisioning is not offered for created namespaces
//! (NCAP must equal NSZE).  Delete deallocates the whole extent (a later namespace never sees old data),
//! after quiescing host I/O.  Attach / Detach act on the one controller (CNTLID 0).
//!
//! With NOR attached the table is stored and a management command completes only when it is durable.
//! Without NOR it survives `power_cycle` like the other media state.
//!
//! Changes to the attached set raise the *Namespace Attribute Changed* notice (when enabled in the
//! Asynchronous Event Configuration, bit 8) and are listed in the Changed Namespace List log (04h).
//!
//! Structure layouts and status codes are from memory of the base specification (see `docs/NAMESPACES.md`).

use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;

/// One allocated NVM namespace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NsEntry {
    pub nsid: u32,
    /// First logical block in the FTL's LBA space.
    pub base: u64,
    /// Size and capacity in logical blocks.
    pub nsze: u64,
    pub ncap: u64,
    /// Attached to the primary controller (CNTLID 0).
    pub attached: bool,
    /// Attached to the further controllers: bit `ix - 1` for controller index `ix` (see `subsystem::CNTLIDS`).
    pub extra: u8,
    /// Created shareable (NMIC bit 0): may be attached to more than one controller.
    pub shared: bool,
    /// Incremented every time the NSID is created again; part of the NGUID.
    pub gen: u32,
}

impl NsEntry {
    /// Attached to the controller with index `ix` (0 = primary)?
    #[must_use]
    pub fn on(&self, ix: usize) -> bool {
        if ix == 0 { self.attached } else { self.extra >> (ix - 1) & 1 != 0 }
    }

    pub(crate) fn set_on(&mut self, ix: usize, on: bool) {
        if ix == 0 {
            self.attached = on;
        } else if on {
            self.extra |= 1 << (ix - 1);
        } else {
            self.extra &= !(1 << (ix - 1));
        }
    }

    /// Controllers it is attached to.
    #[must_use]
    pub fn attach_count(&self) -> u32 {
        u32::from(self.attached) + self.extra.count_ones()
    }
}

/// The key-value namespace.  Its keys and values are in the store the build chose (`cmdset/kv/backend.rs`), not in the LBA space, so
/// it takes no extent; it is active while allocated (no attachment).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KvExt {
    /// Its NSID (one of the pool's).
    pub nsid: u32,
    /// Bytes of keys + values it holds at most (its NSZE).
    pub cap: u64,
}

/// What an allocated NSID holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum NsKind {
    /// An NVM command set namespace: an extent of the LBA space (NSID 1 or the pool).
    Nvm,
    /// The key-value namespace (CSI 01h), at a pool NSID.
    Kv,
    /// The zoned namespace (CSI 02h), at a pool NSID.
    Zoned,
    /// The computational programs namespace (CSI 04h), NSID 2.
    Compute,
    /// The subsystem local memory namespace (CSI 03h), NSID 3.
    Memory,
}

impl NsKind {
    /// Is it addressed by LBAs (an extent of the LBA space)?  Only NVM namespaces are; the others hold their data elsewhere and lock,
    /// erase and route as a whole.
    #[must_use]
    pub const fn has_lbas(self) -> bool {
        matches!(self, NsKind::Nvm)
    }
    /// Its I/O command set.
    #[must_use]
    pub const fn csi(self) -> u8 {
        match self {
            NsKind::Nvm => CSI_NVM,
            NsKind::Kv => CSI_KV,
            NsKind::Zoned => CSI_ZNS,
            NsKind::Compute => CSI_COMPUTE,
            NsKind::Memory => CSI_SLM,
        }
    }
}

/// NGUID text of a namespace (stand-in for a real unique identifier): at most 28 bytes, on the stack.
#[derive(Clone, Copy, Debug)]
pub struct NsName {
    buf: [u8; 28],
    len: u8,
}

impl NsName {
    fn push(&mut self, b: &[u8]) {
        self.buf[self.len as usize..self.len as usize + b.len()].copy_from_slice(b);
        self.len += b.len() as u8;
    }

    fn push_dec(&mut self, mut v: u32) {
        let mut t = [0u8; 10];
        let mut i = t.len();
        loop {
            i -= 1;
            t[i] = b'0' + (v % 10) as u8;
            v /= 10;
            if v == 0 {
                break;
            }
        }
        self.push(&t[i..]);
    }

    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len as usize]
    }
}

impl core::ops::Deref for NsName {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        self.as_bytes()
    }
}

/// `SSDEMU-NS<n>` for the original namespaces, `SSDEMU-<nsid>.<gen>` otherwise (no heap).
#[must_use]
pub fn ns_name(nsid: u32, gen: u32) -> NsName {
    let mut n = NsName { buf: [0; 28], len: 0 };
    if gen == 0 && nsid <= 5 {
        n.push(b"SSDEMU-NS");
        n.push_dec(nsid);
    } else {
        n.push(b"SSDEMU-");
        n.push_dec(nsid);
        n.push(b".");
        n.push_dec(gen);
    }
    n
}

/// Is this NSID one Namespace Management gives out (NSID 1 and the pool)?
#[must_use]
pub fn ns_managed(nsid: u32) -> bool {
    nsid == NSID || (NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT).contains(&nsid)
}

/// Slots of the table: NSID 1, then the dynamic NSIDs, so slot order is NSID order.
pub const NS_SLOTS: usize = 1 + NS_DYN_COUNT as usize;
// the Changed Namespace List masks are 32 bits: one per slot, then the compute and memory namespaces
const _: () = assert!(NS_SLOTS + 2 <= 32, "too many namespace slots for the changed-namespace masks");

/// Slot of a managed NSID in per-namespace tables (`None` for the others).
pub(crate) fn ns_slot(nsid: u32) -> Option<usize> {
    if nsid == NSID { Some(0) } else { pool_index(nsid).map(|i| 1 + i) }
}

/// Bit of `nsid` in the changed-namespace masks: its slot, then `NS_SLOTS` for the compute and `NS_SLOTS + 1` for the memory namespace.
fn changed_bit(nsid: u32) -> Option<usize> {
    if ns_managed(nsid) {
        Some(gen_idx(nsid))
    } else if nsid == NSID_COMPUTE {
        Some(NS_SLOTS)
    } else if nsid == NSID_SLM {
        Some(NS_SLOTS + 1)
    } else {
        None
    }
}

fn gen_idx(nsid: u32) -> usize {
    if nsid == NSID { 0 } else { (nsid - NS_DYN_FIRST + 1) as usize }
}

/// What one slot of the table (NSID 1 or a pool NSID) holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Slot {
    /// An NVM namespace: an extent of the LBA space.
    Nvm(NsEntry),
    /// The key-value namespace: `cap` bytes of keys + values, in the store (no extent).
    Kv { cap: u64 },
    /// A zoned namespace: a run of the compiled-in zones (no extent).
    Zoned(ZoneRun),
}

/// The zones a zoned namespace holds: `count` zones of the zone area from zone `first`, its zone 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ZoneRun {
    pub first: u32,
    pub count: u32,
}

impl ZoneRun {
    /// Its zones' indices in the zone table.
    #[must_use]
    pub fn range(&self) -> core::ops::Range<usize> {
        self.first as usize..(self.first + self.count) as usize
    }
    /// Its size in logical blocks (NSZE).
    #[must_use]
    pub fn blocks(&self) -> u64 {
        u64::from(self.count) * crate::config::ZNS_ZONE_SIZE
    }
}

impl Slot {
    const fn kind(self) -> NsKind {
        match self {
            Slot::Nvm(_) => NsKind::Nvm,
            Slot::Kv { .. } => NsKind::Kv,
            Slot::Zoned(_) => NsKind::Zoned,
        }
    }
}

/// The namespaces of the pool and NSID 1, one slot per NSID in NSID order, each holding an NVM, the key-value or the zoned namespace.
/// The NVM accessors ([`get`](Self::get), [`iter`](Self::iter), [`len`](Self::len)) see the NVM namespaces only.  `Copy`: a snapshot
/// is a stack copy.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct NsTable {
    s: [Option<Slot>; NS_SLOTS],
}

/// The NSID of slot `i`.
const fn slot_nsid(i: usize) -> u32 {
    if i == 0 { NSID } else { NS_DYN_FIRST + i as u32 - 1 }
}

impl NsTable {
    #[must_use]
    pub const fn empty() -> Self {
        NsTable { s: [None; NS_SLOTS] }
    }
    /// A table of `es` (managed NSIDs only; a later entry replaces an earlier one with the same NSID).
    #[must_use]
    pub fn from_slice(es: &[NsEntry]) -> Self {
        let mut t = Self::empty();
        for e in es {
            t.put(*e);
        }
        t
    }
    /// The NVM namespaces in ascending NSID order.
    pub fn iter(&self) -> impl Iterator<Item = NsEntry> + '_ {
        self.s.iter().filter_map(|x| match x {
            Some(Slot::Nvm(e)) => Some(*e),
            _ => None,
        })
    }
    /// Number of NVM namespaces.
    #[must_use]
    pub fn len(&self) -> usize {
        self.iter().count()
    }
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    fn slot(&self, nsid: u32) -> Option<Slot> {
        if ns_managed(nsid) { self.s[gen_idx(nsid)] } else { None }
    }
    fn set(&mut self, nsid: u32, x: Option<Slot>) {
        if ns_managed(nsid) {
            self.s[gen_idx(nsid)] = x;
        }
    }
    /// The NVM namespace `nsid`.
    #[must_use]
    pub fn get(&self, nsid: u32) -> Option<NsEntry> {
        match self.slot(nsid) {
            Some(Slot::Nvm(e)) => Some(e),
            _ => None,
        }
    }
    fn put(&mut self, e: NsEntry) {
        self.set(e.nsid, Some(Slot::Nvm(e)));
    }
    /// Free `nsid`, whatever it holds.
    fn remove(&mut self, nsid: u32) {
        self.set(nsid, None);
    }
    /// What `nsid` holds, if it is one of the table's (the NVM, key-value and zoned namespaces).
    #[must_use]
    pub fn kind_of(&self, nsid: u32) -> Option<NsKind> {
        self.slot(nsid).map(Slot::kind)
    }
    /// The key-value namespace, when allocated.
    #[must_use]
    pub fn kv(&self) -> Option<KvExt> {
        self.s.iter().enumerate().find_map(|(i, x)| match x {
            Some(Slot::Kv { cap }) => Some(KvExt { nsid: slot_nsid(i), cap: *cap }),
            _ => None,
        })
    }
    /// NSID of the zoned namespace, when allocated.
    #[must_use]
    pub fn zns(&self) -> Option<u32> {
        self.zoned().next().map(|(n, _)| n)
    }
    /// The key-value namespaces, in NSID order.
    pub fn kvs(&self) -> impl Iterator<Item = KvExt> + '_ {
        self.s.iter().enumerate().filter_map(|(i, x)| match x {
            Some(Slot::Kv { cap }) => Some(KvExt { nsid: slot_nsid(i), cap: *cap }),
            _ => None,
        })
    }
    /// The key-value namespace `nsid`.
    #[must_use]
    pub fn kv_of(&self, nsid: u32) -> Option<KvExt> {
        match self.slot(nsid) {
            Some(Slot::Kv { cap }) => Some(KvExt { nsid, cap }),
            _ => None,
        }
    }
    /// The zoned namespaces and their zones, in NSID order.
    pub fn zoned(&self) -> impl Iterator<Item = (u32, ZoneRun)> + '_ {
        self.s.iter().enumerate().filter_map(|(i, x)| match x {
            Some(Slot::Zoned(r)) => Some((slot_nsid(i), *r)),
            _ => None,
        })
    }
    /// The zones of the zoned namespace `nsid`.
    #[must_use]
    pub fn zones_of(&self, nsid: u32) -> Option<ZoneRun> {
        match self.slot(nsid) {
            Some(Slot::Zoned(r)) => Some(r),
            _ => None,
        }
    }
    /// The lowest run of `count` zones (of `total`) no zoned namespace holds.
    #[must_use]
    pub fn free_zones(&self, count: u32, total: u32) -> Option<ZoneRun> {
        let taken = |z: u32| self.zoned().any(|(_, r)| z >= r.first && z < r.first + r.count);
        (0..=total.checked_sub(count)?).find(|&f| (f..f + count).all(|z| !taken(z))).map(|first| ZoneRun { first, count })
    }
    /// Put the key-value namespace at `nsid` (a pool NSID).
    pub fn set_kv(&mut self, nsid: u32, cap: u64) {
        self.set(nsid, Some(Slot::Kv { cap }));
    }
    /// Put the zoned namespace at `nsid` (a pool NSID).
    pub fn set_zns(&mut self, nsid: u32, zones: ZoneRun) {
        self.set(nsid, Some(Slot::Zoned(zones)));
    }
}

/// The namespace table.  Nothing here allocates.
#[derive(Debug)]
pub struct NsState {
    t: RefCell<NsTable>,
    /// Generation counters per managed NSID (they survive a delete).
    gens: RefCell<[u32; NS_SLOTS]>,
}

const END_MARK: NsEntry = NsEntry { nsid: 0, base: LOGICAL_BLOCKS as u64, nsze: 0, ncap: 0, attached: false, extra: 0, shared: false, gen: 0 };

impl Default for NsState {
    fn default() -> Self {
        Self::new()
    }
}

impl NsState {
    #[must_use]
    pub fn new() -> Self {
        let mut t = NsTable::empty();
        t.put(NsEntry { nsid: NSID, base: 0, nsze: LOGICAL_BLOCKS as u64, ncap: LOGICAL_BLOCKS as u64, attached: true, extra: 0, shared: false, gen: 0 });
        NsState { t: RefCell::new(t), gens: RefCell::new([0; NS_SLOTS]) }
    }
    pub fn get(&self, nsid: u32) -> Option<NsEntry> {
        self.t.borrow().get(nsid)
    }
    /// The key-value namespace's extent, when allocated.
    pub fn kv(&self) -> Option<KvExt> {
        self.t.borrow().kv()
    }
    /// NSID of the key-value namespace, when allocated.
    #[must_use]
    pub fn kv_nsid(&self) -> Option<u32> {
        self.kv().map(|k| k.nsid)
    }
    /// NSID of the zoned namespace, when allocated.
    #[must_use]
    pub fn zns_nsid(&self) -> Option<u32> {
        self.t.borrow().zns()
    }
    /// The key-value namespace `nsid`.
    #[must_use]
    pub fn kv_of(&self, nsid: u32) -> Option<KvExt> {
        self.t.borrow().kv_of(nsid)
    }
    /// The zones of the zoned namespace `nsid`.
    #[must_use]
    pub fn zones_of(&self, nsid: u32) -> Option<ZoneRun> {
        self.t.borrow().zones_of(nsid)
    }
    /// What `nsid` holds among the NVM, key-value and zoned namespaces.
    #[must_use]
    pub fn kind_of(&self, nsid: u32) -> Option<NsKind> {
        self.t.borrow().kind_of(nsid)
    }
    /// Generation counter of a pool NSID or NSID 1 (bumped by every create; part of the NGUID), 0 for the others.
    #[must_use]
    pub fn gen_of(&self, nsid: u32) -> u32 {
        if ns_managed(nsid) { self.gens.borrow()[gen_idx(nsid)] } else { 0 }
    }
    /// A copy of the table (on the stack).
    pub fn list(&self) -> NsTable {
        *self.t.borrow()
    }
    /// The attached namespace `nsid` (the only kind I/O may address).
    pub fn attached_to(&self, nsid: u32, ix: usize) -> Option<NsEntry> {
        self.get(nsid).filter(|e| e.on(ix))
    }
    /// Visit the gaps between namespaces in base order (`at`, length) until `f` returns true; the last gap
    /// runs to the end of the LBA space.  No copy, no sort: the namespaces are picked smallest base first.
    fn holes(&self, mut f: impl FnMut(u64, u64) -> bool) {
        let t = *self.t.borrow();
        let mut at = 0u64;
        let mut taken = 0u32;
        for _ in 0..=NS_SLOTS {
            let next = t.s.iter().enumerate().filter_map(|(i, x)| match x {
                Some(Slot::Nvm(e)) => Some((i, *e)),
                _ => None, // the key-value and zoned namespaces take no blocks
            }).filter(|(i, _)| taken >> i & 1 == 0).min_by_key(|(_, e)| e.base);
            let e = match next {
                Some((i, e)) => {
                    taken |= 1 << i;
                    e
                }
                None => END_MARK,
            };
            if f(at, e.base - at) {
                return;
            }
            if e.nsid == 0 {
                return;
            }
            at = e.base + e.nsze;
        }
    }
    /// Blocks not given to any namespace, and the largest contiguous hole.
    pub fn free(&self) -> (u64, u64) {
        let (mut total, mut best) = (0u64, 0u64);
        self.holes(|_, hole| {
            total += hole;
            best = best.max(hole);
            false
        });
        (total, best)
    }
    fn first_fit(&self, blocks: u64) -> Option<u64> {
        let mut found = None;
        self.holes(|at, hole| {
            if hole >= blocks {
                found = Some(at);
                true
            } else {
                false
            }
        });
        found
    }
    /// The first of `nsids` that holds nothing.
    fn first_free(&self, mut nsids: impl Iterator<Item = u32>) -> Option<u32> {
        let t = self.t.borrow();
        nsids.find(|&n| t.kind_of(n).is_none())
    }
    /// The lowest free NSID for an NVM namespace: 1, then the pool.
    fn free_nsid(&self) -> Option<u32> {
        self.first_free(core::iter::once(NSID).chain(NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT))
    }
    /// The lowest free pool NSID, for the key-value and zoned namespaces: NSID 1 stays an NVM namespace's.
    fn free_pool_nsid(&self) -> Option<u32> {
        self.first_free(NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT)
    }
    /// Changed Namespace List into `out` (zero filled, at least 4096 bytes), ascending; returns its length.
    /// (Slot order is NSID order; the "more than 1024 changed" form cannot happen with a handful of NSIDs.)
    fn changed_into(&self, c: u32, out: &mut [u8]) -> usize {
        let b = &mut out[..4096];
        let mut k = 0;
        for nsid in 1..NS_DYN_FIRST + NS_DYN_COUNT {
            if changed_bit(nsid).is_some_and(|b| c >> b & 1 != 0) {
                put_u32(b, k * 4, nsid);
                k += 1;
            }
        }
        4096
    }
    /// Table for `power_cycle` and for NOR.
    pub(crate) fn persist(&self) -> (NsTable, [u32; NS_SLOTS]) {
        (*self.t.borrow(), *self.gens.borrow())
    }
    pub fn restore(&self, p: (NsTable, [u32; NS_SLOTS])) {
        *self.t.borrow_mut() = p.0;
        *self.gens.borrow_mut() = p.1;
    }
    /// Size of the record for a full table.
    pub const IMAGE_MAX: usize = 2 + 4 * NS_SLOTS + NS_SLOTS * 34 + 1 + NS_DYN_COUNT as usize * EXT_LEN;
    /// The record format.  A record of another one is not read: the drive starts from the factory table.
    pub const RECORD_VERSION: u8 = 3;
    /// The record into `out`, returning its length: `version, count, gens.., (nsid, base, nsze, ncap, attached, gen).., kv nsid, kv capacity,
    /// zns nsid` (4 bytes per generation counter, 34 per entry; an NSID of 0 = not allocated).  No heap.
    pub fn write_bytes(&self, out: &mut [u8; Self::IMAGE_MAX]) -> usize {
        let (t, g) = self.persist();
        let mut o = 2;
        out[0] = Self::RECORD_VERSION;
        out[1] = t.len() as u8;
        for x in g {
            out[o..o + 4].copy_from_slice(&x.to_le_bytes());
            o += 4;
        }
        for e in t.iter() {
            out[o..o + 4].copy_from_slice(&e.nsid.to_le_bytes());
            out[o + 4..o + 12].copy_from_slice(&e.base.to_le_bytes());
            out[o + 12..o + 20].copy_from_slice(&e.nsze.to_le_bytes());
            out[o + 20..o + 28].copy_from_slice(&e.ncap.to_le_bytes());
            out[o + 28] = u8::from(e.attached) | u8::from(e.shared) << 1;
            out[o + 29] = e.extra;
            out[o + 30..o + 34].copy_from_slice(&e.gen.to_le_bytes());
            o += 34;
        }
        // the namespaces without an extent: NSID, kind, and the key-value capacity or the zoned run (first zone, count)
        let at = o;
        o += 1;
        let mut m = 0u8;
        let ext = t.kvs().map(|k| (k.nsid, EXT_KV, k.cap)).chain(t.zoned().map(|(n, r)| (n, EXT_ZONED, u64::from(r.first) | u64::from(r.count) << 32)));
        for (nsid, kind, v) in ext {
            out[o..o + 4].copy_from_slice(&nsid.to_le_bytes());
            out[o + 4] = kind;
            out[o + 5..o + 13].copy_from_slice(&v.to_le_bytes());
            o += EXT_LEN;
            m += 1;
        }
        out[at] = m;
        o
    }
    /// [`write_bytes`](Self::write_bytes) as a `Vec` (for the NOR record list).
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut a = [0u8; Self::IMAGE_MAX];
        let n = self.write_bytes(&mut a);
        a[..n].to_vec()
    }
    /// `None` = malformed or inconsistent (overlap, out of range, duplicate or unmanaged NSID, a command set the build lacks).
    #[must_use]
    pub fn from_bytes(b: &[u8]) -> Option<(NsTable, [u32; NS_SLOTS])> {
        let gl = 4 * NS_SLOTS;
        if *b.first()? != Self::RECORD_VERSION {
            return None; // another format: the factory table
        }
        let n = *b.get(1)? as usize;
        let ents = 2 + gl + n * 34;
        if n > NS_SLOTS {
            return None;
        }
        let m = *b.get(ents)? as usize;
        if m > NS_DYN_COUNT as usize || b.len() != ents + 1 + m * EXT_LEN {
            return None;
        }
        let ext = (0..m).map(|i| ents + 1 + i * EXT_LEN).map(|o| (get_u32(b, o), b[o + 4], get_u64(b, o + 5)));
        let u32_at = |o: usize| get_u32(b, o);
        let u64_at = |o: usize| get_u64(b, o);
        let mut g = [0u32; NS_SLOTS];
        for (i, x) in g.iter_mut().enumerate() {
            *x = u32_at(2 + i * 4);
        }
        let mut t = NsTable::empty();
        for i in 0..n {
            let o = 2 + gl + i * 34;
            let e = NsEntry { nsid: u32_at(o), base: u64_at(o + 4), nsze: u64_at(o + 12), ncap: u64_at(o + 20), attached: b[o + 28] & 1 != 0, extra: b[o + 29], shared: b[o + 28] & 2 != 0, gen: u32_at(o + 30) };
            let ok = ns_managed(e.nsid)
                && e.nsze > 0
                && e.ncap <= e.nsze
                && e.base.checked_add(e.nsze)? <= LOGICAL_BLOCKS as u64
                && !t.iter().any(|x| x.nsid == e.nsid || (e.base < x.base + x.nsze && x.base < e.base + e.nsze));
            if !ok {
                return None;
            }
            t.put(e);
        }
        // each at a pool NSID no other namespace holds, of a command set the build has; zoned runs inside the zone area, not shared
        for (nsid, kind, v) in ext {
            if !(NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT).contains(&nsid) || t.kind_of(nsid).is_some() {
                return None;
            }
            match kind {
                EXT_KV if cfg!(feature = "kv") && v != 0 && v <= KV_CAPACITY_MAX.max(KV_CAPACITY) => t.set_kv(nsid, v),
                EXT_ZONED if cfg!(feature = "zns") => {
                    let r = ZoneRun { first: v as u32, count: (v >> 32) as u32 };
                    let fits = r.count > 0 && r.first.checked_add(r.count).is_some_and(|e| e as usize <= ZNS_ZONES);
                    if !fits || t.zoned().any(|(_, x)| r.first < x.first + x.count && x.first < r.first + r.count) {
                        return None;
                    }
                    t.set_zns(nsid, r);
                }
                _ => return None,
            }
        }
        Some((t, g))
    }
}

/// A namespace without an extent in a version 3 record: NSID (4), kind (1), value (8).
const EXT_LEN: usize = 13;
const EXT_KV: u8 = 1;
const EXT_ZONED: u8 = 2;

/// Controller list (Identify CNS 12h / 13h, and the Attach data): count then ascending identifiers.
#[must_use]
pub fn build_ctrl_list(ids: &[u16]) -> Vec<u8> {
    let mut b = alloc::vec![0u8; 4096];
    write_ctrl_list(ids, &mut b);
    b
}
/// build_ctrl_list into the zeroed page `b`.
pub fn write_ctrl_list(ids: &[u16], b: &mut [u8]) {
    put_u16(b, 0, ids.len() as u16);
    for (i, id) in ids.iter().enumerate() {
        put_u16(b, 2 + i * 2, *id);
    }
}
#[must_use]
pub fn parse_ctrl_list(b: &[u8]) -> Vec<u16> {
    let n = (get_u16(b, 0) as usize).min((b.len() - 2) / 2);
    b[2..2 + n * 2].as_chunks::<2>().0.iter().map(|c| u16::from_le_bytes([c[0], c[1]])).collect()
}
/// The leading non-zero NSIDs of a 4096-byte Identify / log list (at most 1024).
fn nsid_list(b: &[u8]) -> Vec<u32> {
    b.as_chunks::<4>().0.iter().take(1024).map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]])).take_while(|&n| n != 0).collect()
}

/// Create data for a namespace that may be attached to several controllers (NMIC bit 0).
#[cfg(feature = "host")]
#[must_use]
pub fn build_ns_create_data_shared(nsze: u64, ncap: u64) -> Vec<u8> {
    let mut b = build_ns_create_data(nsze, ncap);
    b[30] = 1;
    b
}

/// Namespace Management Create data (4096 bytes): the fields the host specifies.
#[must_use]
pub fn build_ns_create_data(nsze: u64, ncap: u64) -> Vec<u8> {
    let mut b = alloc::vec![0u8; 4096];
    put_u64(&mut b, 0, nsze);
    put_u64(&mut b, 8, ncap);
    b
}

impl AdminCmd {
    /// Namespace Management, Create (SEL 0) with the data at `prp1`.
    #[must_use]
    pub fn ns_create(prp1: u64) -> AdminCmd {
        AdminCmd { opcode: OP_NS_MGMT, prp1, cdw10: 0, ..Default::default() }
    }
    /// Namespace Management, Delete (SEL 1); `NSID_ALL` deletes every managed namespace.
    #[must_use]
    pub fn ns_delete(nsid: u32) -> AdminCmd {
        AdminCmd { opcode: OP_NS_MGMT, nsid, cdw10: 1, ..Default::default() }
    }
    /// Namespace Attachment: SEL 0 attach, 1 detach; the controller list is at `prp1`.
    #[must_use]
    pub fn ns_attachment(nsid: u32, attach: bool, prp1: u64) -> AdminCmd {
        AdminCmd { opcode: OP_NS_ATTACH, nsid, prp1, cdw10: u32::from(!attach), ..Default::default() }
    }
}

impl Ssd {
    /// Namespace `nsid` as I/O sees it: an attached NVM namespace.
    pub(crate) fn ns_io(&self, nsid: u32) -> Option<NsEntry> {
        if self.nvme.version < NvmeVersion::V2_0 {
            return (nsid == NSID).then_some(NsEntry { nsid, base: 0, nsze: LOGICAL_BLOCKS as u64, ncap: LOGICAL_BLOCKS as u64, attached: true, extra: 0, shared: false, gen: 0 });
        }
        self.ns.attached_to(nsid, self.cix)
    }

    /// What the allocated namespace `nsid` holds, at this controller's revision (whether or not it is active here).
    #[must_use]
    pub fn ns_kind(&self, nsid: u32) -> Option<NsKind> {
        if self.nvme.version < NvmeVersion::V2_0 {
            return (nsid == NSID).then_some(NsKind::Nvm);
        }
        match nsid {
            NSID_COMPUTE if cfg!(feature = "cs") => Some(NsKind::Compute),
            NSID_SLM if cfg!(feature = "cs") => Some(NsKind::Memory),
            _ => self.ns.kind_of(nsid),
        }
    }

    /// Blocks that locking ranges on `nsid` may cover: an NVM namespace's size, and NSID 1's whole LBA space while it is deleted (its
    /// locking rows outlive it, and a namespace created at NSID 1 again may be as large); `None` for any other NSID that holds no
    /// NVM namespace.
    #[cfg(feature = "tcg")]
    pub(crate) fn ns_lock_blocks(&self, nsid: u32) -> Option<u64> {
        match self.ns.get(nsid) {
            Some(e) => Some(e.nsze),
            None => (nsid == NSID && self.ns_kind(nsid).is_none_or(NsKind::has_lbas)).then_some(LOGICAL_BLOCKS as u64),
        }
    }

    /// Is `nsid` a key-value namespace this build and revision serve?
    pub fn kv_active(&self, nsid: u32) -> bool {
        cfg!(feature = "kv") && self.nvme.version >= NvmeVersion::V2_0 && self.ns.kv_of(nsid).is_some()
    }
    /// Is `nsid` a zoned namespace this build and revision serve?
    pub fn zns_active(&self, nsid: u32) -> bool {
        cfg!(feature = "zns") && self.nvme.version >= NvmeVersion::V2_0 && self.ns.zones_of(nsid).is_some()
    }

    /// NSID of the lowest-numbered key-value namespace, when there is one (2.0+).
    pub fn kv_nsid(&self) -> Option<u32> {
        self.ns.kv_nsid().filter(|_| cfg!(feature = "kv") && self.nvme.version >= NvmeVersion::V2_0)
    }

    /// NSID of the zoned namespace, when allocated (2.0+).
    pub fn zns_nsid(&self) -> Option<u32> {
        self.ns.zns_nsid().filter(|_| cfg!(feature = "zns") && self.nvme.version >= NvmeVersion::V2_0)
    }

    /// Command set of an *active* namespace (fixed ones, or an attached managed one).
    pub(crate) fn ns_active_csi(&self, nsid: u32) -> Option<u8> {
        self.ns_active_csi_of(nsid, self.ns_kind(nsid))
    }

    /// [`ns_active_csi`](Self::ns_active_csi) of `nsid` whose kind the caller has looked up already (the I/O path).
    pub(crate) fn ns_active_csi_of(&self, nsid: u32, kind: Option<NsKind>) -> Option<u8> {
        // CC.CSS = 0 (NVM command set only): the other command sets' namespaces are not active
        let r = self.ns_active_csi_all(nsid, kind);
        if self.nvme.version >= NvmeVersion::V2_0 && self.regs.css() == 0 && r.is_some_and(|c| c != CSI_NVM) {
            return None;
        }
        // the I/O command set combination chosen with FID 19h leaves some command sets out
        if self.nvme.version >= NvmeVersion::V2_0 && r.is_some_and(|c| !self.iocs_enabled(c)) {
            return None;
        }
        r
    }

    fn ns_active_csi_all(&self, nsid: u32, kind: Option<NsKind>) -> Option<u8> {
        match kind? {
            // 1.4: NSID 1 is always there; from 2.0 an NVM namespace is active where it is attached
            NsKind::Nvm if self.nvme.version >= NvmeVersion::V2_0 => self.ns.attached_to(nsid, self.cix).map(|_| CSI_NVM),
            // the others are active while allocated (no attachment)
            k => Some(k.csi()),
        }
    }

    /// NSID within 1..=NN (it may still be inactive).
    pub(crate) fn nsid_in_range(&self, nsid: u32) -> bool {
        nsid >= 1 && nsid <= num_namespaces(self.nvme.version)
    }

    /// Active NSIDs above `after` (CNS 02h) or, with `csi`, those of one command set (CNS 07h).
    pub(crate) fn ns_active_list(&self, after: u32, csi: Option<u8>, b: &mut [u8]) {
        let mut k = 0;
        for nsid in (after.saturating_add(1))..=num_namespaces(self.nvme.version) {
            if let Some(c) = self.ns_active_csi(nsid) {
                if csi.is_none_or(|x| x == c) {
                    put_u32(b, k * 4, nsid);
                    k += 1;
                }
            }
        }
    }

    /// Command set of an allocated namespace (an NVM one need not be attached; the others are as active).
    pub(crate) fn ns_alloc_csi(&self, nsid: u32) -> Option<u8> {
        match self.ns_kind(nsid) {
            Some(NsKind::Nvm) => Some(CSI_NVM),
            Some(_) => self.ns_active_csi(nsid),
            None => None,
        }
    }

    /// Allocated NSIDs above `after` (CNS 10h), or with `csi` those of one command set (CNS 1Ah).
    pub(crate) fn ns_alloc_list(&self, after: u32, csi: Option<u8>, b: &mut [u8]) {
        let mut k = 0;
        for nsid in (after.saturating_add(1))..=num_namespaces(self.nvme.version) {
            if self.ns_alloc_csi(nsid).is_some_and(|c| csi.is_none_or(|x| x == c)) {
                put_u32(b, k * 4, nsid);
                k += 1;
            }
        }
    }

    /// Identify Namespace structure of an NVM namespace, written into the zeroed page `b`.
    pub(crate) fn ns_identify_nvm(&self, e: &NsEntry, b: &mut [u8]) {
        let used = {
            let ftl = self.ftl.get();
            (e.base..e.base + e.nsze).filter(|&l| ftl.is_mapped(l as u32)).count() as u64
        };
        write_identify_ns(self.nvme.version, e.nsze, e.ncap, used, &ns_name(e.nsid, e.gen), e.nsid == NSID && e.gen == 0, b);
        self.pi_patch_identify(e.nsid, b);
        if e.shared {
            b[30] |= 1; // NMIC: the namespace may be attached to several controllers
        }
        put_u32(b, 92, self.sub.ana.group_of(e.nsid)); // ANAGRPID
    }

    /// TNVMCAP / UNVMCAP of Identify Controller (bytes; low 8 bytes of the 128-bit fields).
    pub(crate) fn ns_patch_identify_controller(&self, b: &mut [u8]) {
        put_u16(b, 78, self.cntlid); // CNTLID
        self.ana_patch_identify_controller(b);
        if self.sub.controller_count() > 1 {
            b[76] |= 1 << 1; // CMIC: more than one controller in the subsystem
        }
        if self.nvme.version < NvmeVersion::V2_0 {
            return;
        }
        put_u64(b, 280, LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64);
        put_u64(b, 296, self.ns.free().0 * PAGE_SIZE as u64);
    }

    /// Identify CNS 10h-13h into the zeroed page `b`.  `None` = not one of those.
    pub(crate) fn ns_identify(&self, cns: u8, cmd: &AdminCmd, b: &mut [u8]) -> Option<Result<(), NvmeStatus>> {
        if self.nvme.version < NvmeVersion::V2_0 {
            return None;
        }
        Some(match cns {
            CNS_ALLOC_NS_LIST => {
                self.ns_alloc_list(cmd.nsid, None, b);
                Ok(())
            }
            CNS_ALLOC_NS => {
                if !self.nsid_in_range(cmd.nsid) {
                    return Some(Err(NvmeStatus::INVALID_NAMESPACE));
                }
                match (self.ns.get(cmd.nsid), self.ns_kind(cmd.nsid)) {
                    (Some(e), _) => {
                        self.ns_identify_nvm(&e, b);
                        Ok(())
                    }
                    (None, Some(k)) => self.other_ns_identify(cmd.nsid, k, b),
                    (None, None) if ns_managed(cmd.nsid) => Ok(()), // not allocated: zero filled
                    (None, None) => Err(NvmeStatus::INVALID_NAMESPACE),
                }
            }
            CNS_NS_CTRL_LIST => {
                if !self.nsid_in_range(cmd.nsid) {
                    return Some(Err(NvmeStatus::INVALID_NAMESPACE));
                }
                // the controllers the namespace is attached to, increasing.  A secondary stays listed while offline.
                let entry = self.ns.get(cmd.nsid);
                // the namespaces of the other command sets are on every controller while active
                let fixed = entry.is_none() && self.ns_active_csi(cmd.nsid).is_some();
                let mut ids = crate::subsystem::CtrlIds::new();
                for ix in 0..crate::subsystem::MAX_CONTROLLERS {
                    let id = crate::subsystem::CNTLIDS[ix];
                    let there = self.sub.present(ix);
                    let secondary = ix >= crate::subsystem::DYNAMIC_SLOTS;
                    if entry.is_some_and(|e| e.on(ix) && (there || secondary)) || (fixed && there) {
                        ids.push(id);
                    }
                }
                ids.sort();
                write_ctrl_list(ids.as_slice(), b);
                Ok(())
            }
            CNS_CTRL_LIST => {
                let start = (cmd.cdw10 >> 16) as u16;
                let mut ids = crate::subsystem::CtrlIds::new();
                for ix in (0..crate::subsystem::MAX_CONTROLLERS).filter(|&i| self.sub.present(i)) {
                    if crate::subsystem::CNTLIDS[ix] >= start {
                        ids.push(crate::subsystem::CNTLIDS[ix]);
                    }
                }
                ids.sort();
                write_ctrl_list(ids.as_slice(), b);
                Ok(())
            }
            _ => return None,
        })
    }

    /// Identify (CNS 11h) of an allocated namespace that is not NVM.
    fn other_ns_identify(&self, nsid: u32, k: NsKind, b: &mut [u8]) -> Result<(), NvmeStatus> {
        if k == NsKind::Zoned {
            self.zns_identify_ns(nsid, b);
        }
        Ok(()) // the others have no NVM structure to show
    }

    pub(crate) fn ns_changed_into(&self, out: &mut [u8]) -> usize {
        self.ns.changed_into(self.sub.changed(self.cix), out)
    }

    /// Changed Allocated Namespace List (1Ch, Base 2.3 section 5.2.12.1.27): like 04h, the namespaces changed, attached, detached,
    /// created or deleted since this controller last read it (an allocated namespace need not be attached to be listed).
    pub(crate) fn ns_alloc_changed_into(&self, out: &mut [u8]) -> usize {
        self.ns.changed_into(self.sub.alloc_changed(self.cix), out)
    }

    fn ns_note(&self, nsid: u32) {
        if let Some(b) = changed_bit(nsid) {
            self.sub.post_changed(b as u32, self.cix); // every controller lists it; the others raise their own event
        }
        self.trace_fmt(format_args!("namespace {nsid} changed"));
        if self.nvme.features.borrow().async_event_config & AEC_NS_ATTR_NOTICE != 0 {
            self.raise_event(AET_NOTICE, AEI_NOTICE_NS_CHANGED, LID_CHANGED_NS);
        }
    }

    /// Make the table durable (no-op without NOR).  `Err` = the flash failed.
    async fn ns_persist(&self) -> Result<(), NvmeStatus> {
        self.nor_sync().await.map_err(|()| NvmeStatus::INTERNAL_ERROR)
    }

    pub(crate) async fn admin_ns_mgmt(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let r = match cmd.cdw10 & 0xF {
            0 => self.ns_create_cmd(cmd).await,
            1 => self.ns_delete_cmd(cmd).await,
            _ => (NvmeStatus::INVALID_FIELD, 0),
        };
        #[cfg(feature = "encryption")]
        if r.0 == NvmeStatus::SUCCESS {
            #[cfg(not(feature = "tcg"))]
            if cmd.cdw10 & 0xF == 1 {
                // without Opal rows a deleted namespace's key is its own slot: it is replaced (with Opal, the rows' key generations move)
                let c = self.crypt();
                let ids = if cmd.nsid == NSID_ALL { NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT } else { cmd.nsid..cmd.nsid.saturating_add(1) };
                for id in ids.filter(|&i| (i as usize) < crate::crypto::engine::KEY_SLOTS && self.ns.get(i).is_none()) {
                    if c.keys.borrow().has(id as usize) {
                        c.keys.borrow_mut().rekey(id as usize, &c.rng, &mut c.engine.borrow_mut());
                        c.changed();
                    }
                }
            }
            self.crypt_sync().await; // the key map follows the namespaces
            let _ = self.nor_sync().await;
        }
        r
    }

    async fn ns_create_cmd(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.nsid != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let csi = (cmd.cdw11 >> 24) as u8;
        if csi == CSI_SLM || csi == CSI_COMPUTE {
            // SLM 1.2 section 4.1.8, CP 1.2 section 4.1.7: Namespace Management does not make memory or compute namespaces
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if csi == CSI_KV && cfg!(feature = "kv") && self.regs.css() != 0 && self.iocs_enabled(CSI_KV) {
            return self.ns_create_kv_cmd(cmd).await;
        }
        if csi == CSI_ZNS && cfg!(feature = "zns") && self.nvme.version >= NvmeVersion::V2_0 && self.regs.css() != 0 && self.iocs_enabled(CSI_ZNS) {
            return self.ns_create_zns_cmd(cmd).await;
        }
        if csi != CSI_NVM {
            return (NvmeStatus::INVALID_IO_COMMAND_SET, 0); // NVM, and one each of the key-value and zoned namespaces
        }
        // the fields are read out of the pool page; nothing is kept
        let f = match self
            .admin_data_in_with(cmd.prp1, cmd.prp2, 4096, |d| {
                #[cfg(feature = "fdp")]
                let h = self.fdp_parse_handles(d);
                #[cfg(not(feature = "fdp"))]
                let h: Result<(u8, [u8; 4]), NvmeStatus> = Ok((0, [0; 4]));
                (get_u64(d, 0), get_u64(d, 8), d[26], d[29], d[30], get_u32(d, 92), get_u16(d, 100), get_u16(d, 102), h, get_u64(d, 384))
            })
            .await
        {
            Ok(f) => f,
            Err(s) => return (s, 0),
        };
        let (nsze, ncap, flbas, dps, nmic, w23, w25, w25b, handles, lbstm) = f;
        let handles = match handles {
            Ok(h) => h,
            Err(s) => return (s, 0),
        };
        // FLBAS and DPS choose the LBA format and protection, checked as Format NVM checks its CDW10 (the same fields: LBAF 3:0,
        // MSET 4, PI type 7:5, PI location 8); FLBAS 6:5 (format index bits 5:4) must be 0, there are fewer than 16 formats
        if flbas & 0x60 != 0 || dps & 0xF0 != 0 {
            return (NvmeStatus::INVALID_FORMAT, 0);
        }
        let fmt = match self.pi_format_check(u32::from(flbas & 0x1F) | u32::from(dps & 7) << 5 | u32::from(dps >> 3 & 1) << 8) {
            Ok(f) => f,
            Err(s) => return (s, 0),
        };
        // NVM set and endurance group are not supported (but the FDP group); NMIC 1 makes the namespace shareable
        // LBSTM (391:384): the storage tag mask is the whole Storage Tag Size or none (PIC STMLA = 0: no masking level)
        if !matches!(lbstm, 0 | u64::MAX) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if nmic > 1 || w25 != 0 || (w25b != 0 && !(cfg!(feature = "fdp") && w25b == crate::idlists::ENDURANCE_GROUP_ID)) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if nsze == 0 || ncap == 0 || ncap > nsze {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if ncap < nsze {
            return (NvmeStatus::THIN_PROVISIONING_NOT_SUPPORTED, 0);
        }
        if w23 > crate::ana::ANA_GROUPS as u32 {
            return (NvmeStatus::ANA_GROUP_ID_INVALID, 0);
        }
        let Some(nsid) = self.ns.free_nsid() else {
            return (NvmeStatus::NS_ID_UNAVAILABLE, 0);
        };
        let Some(base) = self.ns.first_fit(nsze) else {
            return (NvmeStatus::NS_INSUFFICIENT_CAPACITY, 0);
        };
        let gen = {
            let mut g = self.ns.gens.borrow_mut();
            let i = gen_idx(nsid);
            g[i] += 1;
            g[i]
        };
        // a created namespace starts detached, like the spec says; the extent is already unmapped
        // (deleting a namespace and formatting deallocate), but make sure of it
        let mut e = NsEntry { nsid, base, nsze, ncap, attached: false, extra: 0, shared: nmic == 1, gen };
        self.fw.unpoison(base, nsze);
        {
            let mut ftl = self.ftl.lock().await;
            for l in base..base + nsze {
                ftl.trim(l as u32);
            }
        }
        e.attached = false;
        {
            self.ns.t.borrow_mut().put(e); // slots are in NSID order
        }
        self.pi_set_format(&[nsid], fmt).await; // not what an earlier namespace of this NSID was formatted to
        self.sub.ana.set_group(nsid, if w23 == 0 { 1 } else { w23 });
        self.ana_membership_changed(nsid);
        if let Some(b) = changed_bit(nsid) {
            self.sub.post_alloc_changed(b as u32); // created: in the Changed Allocated Namespace List (1Ch), not in 04h
        }
        #[cfg(feature = "fdp")]
        self.fdp_set_handles(nsid, handles.0, handles.1);
        #[cfg(not(feature = "fdp"))]
        let _ = handles;
        if let Err(s) = self.ns_persist().await {
            return (s, 0);
        }
        (NvmeStatus::SUCCESS, nsid)
    }

    /// The create data of a key-value or zoned namespace: its NSZE, once the fields they share are checked (one format, NCAP 0 or NSZE,
    /// no protection, not shareable) and `exists` (there is one already) is refused.
    async fn pool_create_nsze(&self, cmd: &AdminCmd, exists: bool) -> Result<u64, NvmeStatus> {
        let (nsze, ncap, flbas, dps, nmic) = self.admin_data_in_with(cmd.prp1, cmd.prp2, 4096, |d| (get_u64(d, 0), get_u64(d, 8), d[26], d[29], d[30])).await?;
        if flbas != 0 {
            return Err(NvmeStatus::INVALID_FORMAT); // one format, no metadata
        }
        if nsze == 0 || (ncap != 0 && ncap != nsze) || dps != 0 || nmic != 0 {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        if exists {
            return Err(NvmeStatus::NS_ID_UNAVAILABLE);
        }
        Ok(nsze)
    }

    /// The end of a key-value or zoned create: the new NSID in the Changed Namespace List and the table durable.
    async fn pool_create_done(&self, nsid: u32) -> (NvmeStatus, u32) {
        self.ns_note(nsid);
        match self.ns_persist().await {
            Ok(()) => (NvmeStatus::SUCCESS, nsid),
            Err(s) => (s, 0),
        }
    }

    /// Create the key-value namespace (there is one) at the lowest free pool NSID: NSZE of the create data is its capacity in bytes of keys
    /// + values, at most `KV_CAPACITY_MAX`.  It takes no LBAs (the store is the build's backend) and is active at once (no attachment).
    async fn ns_create_kv_cmd(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let nsze = match self.pool_create_nsze(cmd, false).await {
            Ok(n) => n,
            Err(s) => return (s, 0),
        };
        // one namespace's most, and for a store the namespaces share (the NAND log) what is left of it
        if nsze > KV_CAPACITY_MAX || !self.kv_fits(nsze) {
            return (NvmeStatus::NS_INSUFFICIENT_CAPACITY, 0);
        }
        let Some(nsid) = self.ns.free_pool_nsid() else {
            return (NvmeStatus::NS_ID_UNAVAILABLE, 0);
        };
        self.ns.gens.borrow_mut()[gen_idx(nsid)] += 1;
        self.ns.t.borrow_mut().set_kv(nsid, nsze);
        // an empty store (a store that is not reachable yet is emptied when it is: the backend reports readiness per command)
        if let Err(s) = self.kv_start(nsid).await {
            self.ns.t.borrow_mut().remove(nsid);
            return (s, 0);
        }
        self.pool_create_done(nsid).await
    }

    /// Create a zoned namespace at the lowest free pool NSID, empty, active at once (no attachment).  NSZE is a whole number of zones,
    /// taken as one contiguous run from the zones no other zoned namespace holds.
    async fn ns_create_zns_cmd(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let nsze = match self.pool_create_nsze(cmd, false).await {
            Ok(n) => n,
            Err(s) => return (s, 0),
        };
        if nsze > crate::zns::NSZE_BLOCKS {
            return (NvmeStatus::NS_INSUFFICIENT_CAPACITY, 0);
        }
        if !nsze.is_multiple_of(ZNS_ZONE_SIZE) {
            return (NvmeStatus::INVALID_FIELD, 0); // whole zones only
        }
        let Some(run) = self.ns.t.borrow().free_zones((nsze / ZNS_ZONE_SIZE) as u32, ZNS_ZONES as u32) else {
            return (NvmeStatus::NS_INSUFFICIENT_CAPACITY, 0); // no free run that long
        };
        let Some(nsid) = self.ns.free_pool_nsid() else {
            return (NvmeStatus::NS_ID_UNAVAILABLE, 0);
        };
        // it starts empty (deleting the namespace that held these zones emptied them already; a power cut in between may not have)
        if let Err(s) = self.zns_clear_zones(run.range()).await {
            return (s, 0);
        }
        self.ns.gens.borrow_mut()[gen_idx(nsid)] += 1;
        self.ns.t.borrow_mut().set_zns(nsid, run);
        self.pool_create_done(nsid).await
    }

    async fn ns_delete_cmd(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        // memory and compute namespaces are not made or deleted by Namespace Management (SLM 1.2 section 4.1.8, CP 1.2 section 4.1.7):
        // "all" leaves them
        if matches!(self.ns_kind(cmd.nsid), Some(NsKind::Compute | NsKind::Memory)) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        // the key-value and zoned namespaces go with "all", or on their own
        let all = cmd.nsid == NSID_ALL;
        let snap = self.ns.list();
        // (the ones this build serves: a namespace of a compiled-out command set is not active, as for I/O)
        // ("all" removes every one from the table, so each store is told, served or not)
        let kv: Vec<u32> = snap.kvs().map(|k| k.nsid).filter(|&n| all || (n == cmd.nsid && self.kv_active(n))).collect();
        let zns: Vec<(u32, ZoneRun)> = snap.zoned().filter(|&(n, _)| (all || n == cmd.nsid) && self.zns_active(n)).collect();
        let others = || kv.iter().copied().chain(zns.iter().map(|z| z.0));
        let targets: NsTable = if all {
            snap
        } else if !kv.is_empty() || !zns.is_empty() {
            NsTable::empty()
        } else if !self.nsid_in_range(cmd.nsid) {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        } else if !ns_managed(cmd.nsid) {
            return (NvmeStatus::INVALID_FIELD, 0); // fixed namespaces cannot be deleted
        } else {
            match self.ns.get(cmd.nsid) {
                Some(e) => NsTable::from_slice(&[e]),
                None => return (NvmeStatus::INVALID_NAMESPACE, 0),
            }
        };
        if self.nvme.sanitize_active() {
            return (NvmeStatus::SANITIZE_IN_PROGRESS, 0);
        }
        #[cfg(feature = "nswp")]
        if targets.iter().any(|e| self.nswp_blocks_admin(e.nsid)) || others().any(|n| self.nswp_blocks_admin(n)) {
            return (NvmeStatus::NAMESPACE_WRITE_PROTECTED, 0);
        }
        // the extents removed, as (base, blocks)
        let removed = || targets.iter().map(|e| (e.base, e.nsze));
        for e in targets.iter() {
            #[cfg(feature = "nswp")]
            self.nvme.nswp.forget(e.nsid);
            self.selftest_ns_removed(e.nsid);
            #[cfg(feature = "rsv")]
            self.rsv_forget_ns(e.nsid);
        }
        // hold host I/O off and let running commands finish, then deallocate the extents
        self.drain_for_erase().await;
        for n in others() {
            #[cfg(feature = "nswp")]
            self.nvme.nswp.forget(n);
            self.selftest_ns_removed(n);
            #[cfg(feature = "rsv")]
            self.rsv_forget_ns(n);
        }
        for &n in &kv {
            self.kv_stop(n).await; // its store forgets every key
        }
        let mut ext_status = NvmeStatus::SUCCESS;
        for &(_, r) in &zns {
            // its zones, by index: the namespace is no longer in the table
            if let Err(s) = self.zns_clear_zones(r.range()).await {
                ext_status = s; // still deleted: its zones are emptied again when a namespace takes them
            }
        }
        for (base, n) in removed() {
            self.fw.unpoison(base, n);
        }
        {
            let mut ftl = self.ftl.lock().await;
            for (base, n) in removed() {
                for l in base..base + n {
                    ftl.trim(l as u32);
                }
            }
        }
        {
            let mut tb = self.ns.t.borrow_mut();
            for d in targets.iter() {
                tb.remove(d.nsid);
                self.opal_ns_removed(d.nsid); // its locking rows go with it
                self.nvme.dir.forget_ns(d.nsid);
                self.ana_membership_changed(d.nsid); // counted against the group it leaves
                self.sub.ana.set_group(d.nsid, 1);
                self.nvme.err.forget_ns(d.nsid);
                self.nvme.ns_labels.forget_ns(d.nsid);
                #[cfg(feature = "fdp")]
                self.nvme.fdp.forget_ns(d.nsid);
            }
            for n in others() {
                tb.remove(n);
                self.opal_ns_removed(n);
                self.nvme.dir.forget_ns(n);
                self.nvme.err.forget_ns(n);
            }
        }
        self.nvme.format_busy_clear();
        for e in targets.iter() {
            if e.attach_count() > 0 {
                self.ns_note(e.nsid); // the attached set changed
            } else if let Some(b) = changed_bit(e.nsid) {
                self.sub.post_alloc_changed(b as u32); // deleted while detached: only 1Ch lists it
            }
        }
        for n in others() {
            self.ns_note(n); // it was active
        }
        match self.ns_persist().await {
            Ok(()) => (ext_status, 0),
            Err(s) => (s, 0),
        }
    }

    pub(crate) async fn admin_ns_attach(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let attach = match cmd.cdw10 & 0xF {
            0 => true,
            1 => false,
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        if !self.nsid_in_range(cmd.nsid) {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        // NSID 1 and the pool only, and of those the NVM namespaces (the others are active without attachment)
        if !ns_managed(cmd.nsid) || matches!(self.ns.kind_of(cmd.nsid), Some(NsKind::Kv | NsKind::Zoned)) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        // the list is read into a stack array; None when it cannot be a valid list
        let parsed = self
            .admin_data_in_with(cmd.prp1, cmd.prp2, 4096, |d| {
                let n = (get_u16(d, 0) as usize).min((d.len() - 2) / 2);
                let mut ids = crate::subsystem::CtrlIds::new();
                // identifiers must be ascending; they name the primary, a controller that exists, or an SR-IOV secondary (online or not)
                if n == 0 || n > crate::subsystem::MAX_CONTROLLERS {
                    return None;
                }
                for i in 0..n {
                    let id = get_u16(d, 2 + i * 2);
                    let ok = crate::subsystem::cntlid_index(id).is_some_and(|ix| self.sub.present(ix) || ix >= crate::subsystem::DYNAMIC_SLOTS);
                    if !ok || (i > 0 && get_u16(d, i * 2) >= id) {
                        return None;
                    }
                    ids.push(id);
                }
                Some(ids)
            })
            .await;
        let ids = match parsed {
            Ok(Some(ids)) => ids,
            Ok(None) => return (NvmeStatus::CONTROLLER_LIST_INVALID, 0),
            Err(s) => return (s, 0),
        };
        let ids = ids.as_slice();
        let Some(e) = self.ns.get(cmd.nsid) else {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        };
        // every listed controller must be in the opposite state, or nothing changes
        let real_ix = |id: u16| crate::subsystem::cntlid_index(id);
        for &id in ids {
            let now_on = real_ix(id).is_some_and(|ix| e.on(ix));
            if attach == now_on {
                return (if attach { NvmeStatus::NS_ALREADY_ATTACHED } else { NvmeStatus::NS_NOT_ATTACHED }, 0);
            }
        }
        // a namespace created private (NMIC = 0) belongs to one controller
        let mut after = e;
        for &id in ids {
            if let Some(ix) = real_ix(id) {
                after.set_on(ix, attach);
            }
        }
        if attach && !after.shared && after.attach_count() > 1 {
            return (NvmeStatus::NS_IS_PRIVATE, 0);
        }
        self.ns.t.borrow_mut().put(after);
        self.ns_note(cmd.nsid);
        match self.ns_persist().await {
            Ok(()) => (NvmeStatus::SUCCESS, 0),
            Err(s) => (s, 0),
        }
    }

    // ---- host side -----------------------------------------------------------------------------

    /// Create an NVM namespace of `blocks` logical blocks (detached).  Returns its NSID.
    pub async fn ns_create(&self, blocks: u64) -> Result<u32, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_copy_in(buf, &build_ns_create_data(blocks, blocks));
        let c = self.admin(AdminCmd::ns_create(buf)).await;
        if c.status.is_success() { Ok(c.dw0) } else { Err(c.status) }
    }

    #[cfg(feature = "host")]
    /// Create a shareable NVM namespace (NMIC = 1) of `blocks` logical blocks (detached).  Returns its NSID.
    pub async fn ns_create_shared(&self, blocks: u64) -> Result<u32, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_copy_in(buf, &build_ns_create_data_shared(blocks, blocks));
        let c = self.admin(AdminCmd::ns_create(buf)).await;
        if c.status.is_success() { Ok(c.dw0) } else { Err(c.status) }
    }

    /// Create with every field the host can set (tests, error paths, the shell).
    pub async fn ns_create_raw(&self, data: &[u8], csi: u8) -> Result<u32, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_copy_in(buf, data);
        let mut cmd = AdminCmd::ns_create(buf);
        cmd.cdw11 = u32::from(csi) << 24;
        let c = self.admin(cmd).await;
        if c.status.is_success() { Ok(c.dw0) } else { Err(c.status) }
    }

    #[cfg(feature = "host")]
    /// Create an NVM namespace of `blocks` blocks in LBA format `lbaf` with protection type `pit` (0 = none; PI in the last metadata
    /// bytes if `pi_last`): FLBAS and DPS of the create data.
    pub async fn ns_create_fmt(&self, blocks: u64, lbaf: u8, pit: u8, pi_last: bool) -> Result<u32, NvmeStatus> {
        let mut d = build_ns_create_data(blocks, blocks);
        d[26] = lbaf;
        d[29] = pit | u8::from(pi_last) << 3;
        self.ns_create_raw(&d, CSI_NVM).await
    }

    /// Create the zoned namespace (the whole zoned area).  Returns its NSID.
    ///
    /// # Errors
    ///
    /// The command's status: Namespace Identifier Unavailable when there is one already or no NSID is free, Invalid I/O Command Set
    /// when the zoned command set is not built in or not enabled.
    pub async fn ns_create_zns(&self) -> Result<u32, NvmeStatus> {
        self.ns_create_zns_blocks(crate::zns::NSZE_BLOCKS).await
    }

    /// Create a zoned namespace of `blocks` blocks (whole zones, from the zones no other zoned namespace holds).  Returns its NSID.
    ///
    /// # Errors
    ///
    /// The command's status: Invalid Field when `blocks` is not whole zones, Namespace Insufficient Capacity when no free run of zones
    /// is that long, Namespace Identifier Unavailable when no NSID is free.
    pub async fn ns_create_zns_blocks(&self, blocks: u64) -> Result<u32, NvmeStatus> {
        self.ns_create_raw(&build_ns_create_data(blocks, blocks), CSI_ZNS).await
    }

    /// Create the key-value namespace with a capacity of `bytes` bytes of keys + values (its NSZE).  Returns its NSID.
    ///
    /// # Errors
    ///
    /// The command's status: Namespace Identifier Unavailable when there is one already or no NSID is free, Namespace Insufficient
    /// Capacity above `KV_CAPACITY_MAX`, Invalid Field for a capacity of 0, Invalid I/O Command Set when the KV command set is not
    /// built in or not enabled.
    pub async fn ns_create_kv(&self, bytes: u64) -> Result<u32, NvmeStatus> {
        self.ns_create_raw(&build_ns_create_data(bytes, bytes), CSI_KV).await
    }

    pub async fn ns_delete(&self, nsid: u32) -> Result<(), NvmeStatus> {
        let c = self.admin(AdminCmd::ns_delete(nsid)).await;
        if c.status.is_success() { Ok(()) } else { Err(c.status) }
    }

    /// Attach (`attach`) or detach `nsid` to the controllers in `ids`.
    pub async fn ns_attach_ids(&self, nsid: u32, attach: bool, ids: &[u16]) -> Result<(), NvmeStatus> {
        let buf = self.admin_buf();
        self.host_copy_in(buf, &build_ctrl_list(ids));
        let c = self.admin(AdminCmd::ns_attachment(nsid, attach, buf)).await;
        if c.status.is_success() { Ok(()) } else { Err(c.status) }
    }
    pub async fn ns_attach(&self, nsid: u32) -> Result<(), NvmeStatus> {
        self.ns_attach_ids(nsid, true, &[0]).await
    }
    pub async fn ns_detach(&self, nsid: u32) -> Result<(), NvmeStatus> {
        self.ns_attach_ids(nsid, false, &[0]).await
    }

    /// Identify `cns` and run `f` over the 4096 data bytes in host memory (no copy out).
    async fn identify_with<R>(&self, cns: u8, nsid: u32, f: impl FnOnce(&[u8]) -> R) -> Result<R, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::identify(cns, nsid, buf)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(self.host_with(buf, 4096, |b| f(b)))
    }

    /// Allocated NSIDs above `after` (CNS 10h).
    pub async fn identify_allocated_ns_list(&self, after: u32) -> Result<Vec<u32>, NvmeStatus> {
        self.identify_with(CNS_ALLOC_NS_LIST, after, nsid_list).await
    }
    #[cfg(feature = "host")]
    /// Identify Namespace data of an allocated namespace (CNS 11h); all zero if it is not allocated.
    pub async fn identify_allocated_ns(&self, nsid: u32) -> Result<IdNs, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::identify(CNS_ALLOC_NS, nsid, buf)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(self.host_with(buf, 4096, |b| parse_identify_namespace(b)))
    }
    /// Controllers `nsid` is attached to (CNS 12h).
    pub async fn identify_ns_controllers(&self, nsid: u32) -> Result<Vec<u16>, NvmeStatus> {
        self.identify_with(CNS_NS_CTRL_LIST, nsid, parse_ctrl_list).await
    }
    #[cfg(feature = "host")]
    /// Controllers in the subsystem with identifier >= `start` (CNS 13h).
    pub async fn identify_controller_list(&self, start: u16) -> Result<Vec<u16>, NvmeStatus> {
        let buf = self.admin_buf();
        let mut cmd = AdminCmd::identify(CNS_CTRL_LIST, 0, buf);
        cmd.cdw10 |= u32::from(start) << 16;
        let c = self.admin(cmd).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(self.host_with(buf, 4096, |b| parse_ctrl_list(b)))
    }
    #[cfg(feature = "host")]
    /// Changed Namespace List log (04h).  Reading it without `rae` clears it and re-arms the event.
    pub async fn changed_ns_list(&self, rae: bool) -> Result<Vec<u32>, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::get_log_page(LID_CHANGED_NS, NSID_ALL, buf, 4096, rae, 0)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(self.host_with(buf, 4096, |b| nsid_list(b)))
    }
    /// TNVMCAP and UNVMCAP in bytes (low 64 bits).
    pub async fn nvm_capacity(&self) -> Result<(u64, u64), NvmeStatus> {
        self.identify_with(CNS_CONTROLLER, 0, |b| (get_u64(b, 280), get_u64(b, 296))).await
    }

    #[cfg(feature = "host")]
    /// Raw Identify with a command set identifier: the 4096-byte structure.
    pub async fn identify_csi(&self, cns: u8, nsid: u32, csi: u8) -> Result<Vec<u8>, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::identify_csi(cns, nsid, buf, csi)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(self.host_copy_out(buf, 4096))
    }

    #[cfg(feature = "host")]
    /// Active NSIDs above `after` that use command set `csi` (CNS 07h).
    pub async fn identify_active_list_csi(&self, after: u32, csi: u8) -> Result<Vec<u32>, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::identify_csi(CNS_IO_ACTIVE_NS_LIST, after, buf, csi)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(self.host_with(buf, 4096, |b| nsid_list(b)))
    }

    /// The host buffer admin commands use (for building raw commands).
    pub fn admin_host_buf(&self) -> u64 {
        self.admin_buf()
    }

    /// One line per allocated namespace, for the shell (no heap).
    pub fn ns_summary_to(&self, w: &mut impl core::fmt::Write) {
        for e in self.ns.list().iter() {
            let _ = writeln!(
                w,
                "nsid {}  base {}  size {} blocks  {}  gen {}",
                e.nsid,
                e.base,
                e.nsze,
                if e.on(self.cix) { "attached" } else { "detached" },
                e.gen
            );
        }
        if let Some(k) = self.ns.kv() {
            let _ = writeln!(w, "nsid {}  key-value, {} bytes ({})  gen {}", k.nsid, k.cap, crate::kv::KV_BACKEND, self.ns.gen_of(k.nsid));
        }
        for (z, r) in self.ns.t.borrow().zoned() {
            let _ = writeln!(w, "nsid {z}  zoned  gen {}  zones {}..{}", self.ns.gen_of(z), r.first, r.first + r.count);
        }
        let (free, hole) = self.ns.free();
        let _ = writeln!(w, "free {free} blocks, largest hole {hole}");
    }

    /// [`ns_summary_to`](Self::ns_summary_to) as a `String`.
    pub fn ns_summary(&self) -> String {
        let mut s = String::new();
        self.ns_summary_to(&mut s);
        s
    }
}
