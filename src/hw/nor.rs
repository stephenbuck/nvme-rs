//! Persistence in NOR flash.
//!
//! What lives here (everything else is RAM, or on the emulated NAND):
//!
//! | what | where | when written |
//! |---|---|---|
//! | SMART counters (incl. temperature time) | log record | every 60 s while dirty, and on clean shutdown |
//! | error log (last 32 entries) | log records | 100 ms after an error |
//! | saved features (Set Features with SV) | log record | immediately (the command waits) |
//! | firmware slot table, active / next slot | log records | immediately on commit (the command waits) |
//! | firmware images | image slots, [`FW_IMAGE_MAX`] each | on commit, before the table says "present" |
//! | clean-shutdown marker | log record | cleared at boot, set by [`Ssd::nor_clean_shutdown`] |
//! | ANA groups, states, change counts | log record | 100 ms after a state change, with the namespace table, at clean shutdown |
//!
//! ## Record log (power-fail safe)
//!
//! A small ring of [`NOR_LOG_SECTORS`] erase sectors holds append-only records
//! `magic | key | len | seq | crc32 | payload`.  A key's newest valid record wins.  When the current sector
//! is full the live values are written as a snapshot into an erased sector, and only then is the oldest sector
//! erased, so one sector is always blank and the data is never in a single place that is about to be erased.
//! A torn write (power cut) fails its CRC and is ignored; a torn erase leaves a sector that is neither blank nor
//! has a valid header, which mount erases.  Mount rebuilds everything by scanning the ring.
//!
//! Wear: SMART is rewritten at most once a minute and only when it changed; the whole live set (a few KiB)
//! is rewritten once per sector, i.e. each sector is erased roughly once per `sector size / record size` updates.
//!
//! ## Using it
//!
//! ```ignore
//! // any `NorFlash` (this crate's trait; adapter for embedded-storage-async below)
//! ssd.drive_with_nor(flash, async { ... }).await?;        // mounts, restores state, runs the flush service
//! ssd.nor_clean_shutdown().await;                          // before removing power
//! ```
//!
//! [`SimNor`] is a simulated chip with timing and power-cut injection.  The trait has the shape of
//! `embedded_storage_async::nor_flash::NorFlash` (which Embassy HAL flash drivers implement); with the
//! `embedded-storage` feature, [`EmbeddedNor`] wraps one.  That adapter is written from memory of the
//! crate's API and compiled only against a stand-in.

#[cfg(feature = "host")]
use alloc::rc::Rc;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::convert::Infallible;
#[cfg(feature = "host")]
use core::future::Future;

use embassy_futures::select::select;
#[cfg(feature = "host")]
use embassy_futures::select::Either;
use embassy_sync::signal::Signal;

use crate::admin::{FeatState, Smart};
use crate::config::*;
use crate::fw::Rm;
use crate::fwupdate::{crc32, parse_fw_image, FwPersist, SlotImage};
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns};

// ---- flash trait --------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum NorError {
    /// The device reported a failure (or lost power).
    Failed,
    Unaligned,
    OutOfBounds,
}

impl core::fmt::Display for NorError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            NorError::Failed => f.write_str("NOR flash operation failed"),
            NorError::Unaligned => f.write_str("NOR flash access not aligned"),
            NorError::OutOfBounds => f.write_str("NOR flash access out of bounds"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for NorError {}

/// A NOR flash: erase sets bits to 1 in `ERASE_SIZE` sectors, write can only clear bits, in multiples of
/// `WRITE_SIZE`.  Same shape as `embedded_storage_async::nor_flash::NorFlash` (offsets are `u32`).
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait NorFlash {
    const WRITE_SIZE: usize;
    const ERASE_SIZE: usize;
    fn capacity(&self) -> usize;
    /// Short name of the backend (the shell's `nor`).
    fn name(&self) -> &'static str {
        "NOR flash"
    }
    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), NorError>;
    /// Erase `[from, to)`, both sector aligned.
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), NorError>;
    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NorError>;
}

/// Adapter for `embedded_storage_async::nor_flash::NorFlash` (Embassy HAL flash).
#[cfg(feature = "embedded-storage")]
#[derive(Debug)]
pub struct EmbeddedNor<T>(pub T);

#[cfg(feature = "embedded-storage")]
impl<T: embedded_storage_async::nor_flash::NorFlash> NorFlash for EmbeddedNor<T> {
    const WRITE_SIZE: usize = T::WRITE_SIZE;
    const ERASE_SIZE: usize = T::ERASE_SIZE;
    fn capacity(&self) -> usize {
        embedded_storage_async::nor_flash::ReadNorFlash::capacity(&self.0)
    }
    fn name(&self) -> &'static str {
        "embedded-storage NOR flash (HAL driver)"
    }
    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), NorError> {
        embedded_storage_async::nor_flash::ReadNorFlash::read(&mut self.0, offset, bytes).await.map_err(|_| NorError::Failed)
    }
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), NorError> {
        self.0.erase(from, to).await.map_err(|_| NorError::Failed)
    }
    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NorError> {
        self.0.write(offset, bytes).await.map_err(|_| NorError::Failed)
    }
}

// ---- record store --------------------------------------------------------------------------------------

pub const KEY_SMART: u16 = 0x0001;
pub const KEY_FEATURES: u16 = 0x0002;
pub const KEY_CLEAN: u16 = 0x0003;
pub const KEY_ERRCOUNT: u16 = 0x0004;
pub const KEY_FWSTATE: u16 = 0x0010;
pub const KEY_FWSLOT: u16 = 0x0011; // + slot index
pub const KEY_BOOT: u16 = 0x0020;
/// Namespace table (see `ns.rs`).
pub const KEY_NS: u16 = 0x0030;
pub const KEY_ANA: u16 = 0x0031; // ANA groups, states and change counts
/// The LBA format of each namespace slot (metadata size, PI type and location, extended LBAs): two bytes per slot (`pi::NsFmt::to_bytes`).
pub const KEY_LBAF: u16 = 0x0032;
/// The TCG Opal TPer's durable state: passwords (hashed), users, locking ranges and their locks, ACEs, activation (`cmdset/tcg/opal.rs`).
pub const KEY_OPAL: u16 = 0x0040;
/// The media key store (feature `encryption`): wrapped keys only.
pub const KEY_KEYS: u16 = 0x0041;
pub const KEY_ERR: u16 = 0x0100; // + error_count % NOR_ERRLOG_ENTRIES

const SEC_MAGIC: u32 = 0x3152_4F4E; // "NOR1"
const REC_MAGIC: u16 = 0xA55A;
const REC_HDR: usize = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum StoreError {
    Flash(NorError),
    /// The live data does not fit one erase sector (or a record does).
    TooLarge,
    /// Flash too small / misaligned for the layout.
    Layout,
    /// No erased sector to rotate into (cannot happen unless the flash misbehaves).
    NoBlank,
}

impl core::fmt::Display for StoreError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            StoreError::Flash(e) => write!(f, "NOR store: {e}"),
            StoreError::TooLarge => f.write_str("NOR store data does not fit one erase sector"),
            StoreError::Layout => f.write_str("flash too small or misaligned for the NOR store"),
            StoreError::NoBlank => f.write_str("no erased sector to rotate into"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for StoreError {}

impl From<NorError> for StoreError {
    fn from(e: NorError) -> Self {
        StoreError::Flash(e)
    }
}

/// Where things are in the flash: the log ring first, then the firmware image slots.
#[derive(Clone, Copy, Debug)]
pub struct NorLayout {
    pub base: u32,
    pub log_sectors: usize,
    pub slots: usize,
    pub slot_bytes: usize,
    /// Sectors of the key log, after the image slots: 0 (no key log: its keys stay in the record log) or 2 or more.
    pub key_sectors: usize,
}

impl NorLayout {
    #[must_use]
    pub fn new<F: NorFlash>() -> Self {
        let es = F::ERASE_SIZE;
        NorLayout { base: 0, log_sectors: NOR_LOG_SECTORS, slots: FW_SLOTS, slot_bytes: FW_IMAGE_MAX.div_ceil(es) * es, key_sectors: NOR_KEY_SECTORS }
    }

    /// [`new`](Self::new), with the firmware slots made smaller when the default does not fit `capacity` bytes (a region of a board's
    /// flash): each slot gets an equal share of what the log leaves, less one sector kept for the panic record.  An image larger than
    /// its slot is then refused by Firmware Commit.  `None` if not even one sector per slot is left.
    #[must_use]
    pub fn fit<F: NorFlash>(capacity: usize) -> Option<Self> {
        let mut l = Self::new::<F>();
        if l.total::<F>() <= capacity {
            return Some(l);
        }
        let es = F::ERASE_SIZE;
        let room = capacity.checked_sub((l.log_sectors + l.key_sectors) * es + es)?;
        l.slot_bytes = room / l.slots / es * es;
        (l.slot_bytes > 0).then_some(l)
    }

    /// Bytes used from `base`.
    #[must_use]
    pub fn total<F: NorFlash>(&self) -> usize {
        (self.log_sectors + self.key_sectors) * F::ERASE_SIZE + self.slots * self.slot_bytes
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StoreStats {
    pub records: u64,
    pub bytes: u64,
    pub erases: u64,
    pub rotations: u64,
    /// Dirty (torn) sectors erased and torn tails recovered at mount.
    pub mount_repairs: u64,
    pub torn_tails: u64,
    pub image_writes: u64,
}

#[derive(Clone, Copy)]
struct Sec {
    seq: u32,
    data: bool,
    end: usize,
    clean: bool,
}

/// One live key: where its value sits in the arena.
#[derive(Clone, Copy)]
struct Ent {
    key: u16,
    len: u16,
    off: u32,
    /// Sequence number of the record the value came from (mount keeps the newest).
    seq: u32,
}

/// The record store.  Everything it needs at run time is reserved when it is mounted: the live values live packed, in key
/// order, in one arena of one sector's size (the live set has to fit a sector anyway, see [`StoreError::TooLarge`]), the
/// index has room for every key a sector can hold, and one sector-sized work buffer builds every record and image chunk.
/// After `mount`, `put`, `get`, rotation and `write_image` make no heap allocation.
pub struct NorStore<F: NorFlash> {
    flash: F,
    lay: NorLayout,
    es: usize,
    ws: usize,
    hdr: usize,
    /// [`RECORD_RING`], then [`KEY_RING`] (absent when the layout gives the key log no sectors).
    rings: Vec<Ring>,
    work: Vec<u8>,
    pub stats: StoreStats,
}

/// One log ring: its sectors, where it writes, and its live set.
struct Ring {
    /// Its first sector, counted from the layout's base.
    first: usize,
    sec: Vec<Sec>,
    cur: usize,
    wp: usize,
    next_sec: u32,
    next_rec: u32,
    /// Live keys in key order.
    idx: Vec<Ent>,
    /// Their values, packed in the same order.
    arena: Vec<u8>,
    bad_tail: bool,
}

/// The record log's index in `NorStore::rings`.
const RECORD_RING: usize = 0;
/// The key log's index in `NorStore::rings`, when the layout has one.
const KEY_RING: usize = 1;

/// Keys kept in their own ring (when the layout has one): the media key record is large, and must not compete with the error log and the
/// Opal record for the one sector the record log's live set has to fit in.
pub const KEY_LOG_KEYS: &[u16] = &[KEY_KEYS];

impl<F: NorFlash> core::fmt::Debug for NorStore<F> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("NorStore").field("rings", &self.rings.len()).field("stats", &self.stats).finish_non_exhaustive()
    }
}

use crate::util::bytes::{get_u16 as le16, get_u32 as le32};
use crate::util::crc::crc32_parts;

fn rec_crc(key: u16, len: u16, seq: u32, payload: &[u8]) -> u32 {
    crc32_parts(&[&key.to_le_bytes(), &len.to_le_bytes(), &seq.to_le_bytes(), payload])
}

/// Build one record in `work` and program it at `off`; returns the bytes it took (padded to the write size).
async fn write_rec<F: NorFlash>(flash: &mut F, work: &mut [u8], ws: usize, off: u32, key: u16, seq: u32, val: &[u8]) -> Result<usize, NorError> {
    let total = (REC_HDR + val.len()).div_ceil(ws) * ws;
    let b = &mut work[..total];
    b.fill(0xFF);
    b[0..2].copy_from_slice(&REC_MAGIC.to_le_bytes());
    b[2..4].copy_from_slice(&key.to_le_bytes());
    b[4..6].copy_from_slice(&(val.len() as u16).to_le_bytes());
    b[6..8].copy_from_slice(&0u16.to_le_bytes());
    b[8..12].copy_from_slice(&seq.to_le_bytes());
    let crc = rec_crc(key, val.len() as u16, seq, val);
    b[12..16].copy_from_slice(&crc.to_le_bytes());
    b[REC_HDR..REC_HDR + val.len()].copy_from_slice(val);
    flash.write(off, b).await?;
    Ok(total)
}

impl Ring {
    /// Position of `key` in the index.
    fn find(&self, key: u16) -> Result<usize, usize> {
        self.idx.binary_search_by_key(&key, |e| e.key)
    }

    /// Set the live value of `key` (inserting it in key order).  Memory is reserved, so this never allocates; it fails
    /// only when the key or its value does not fit.
    fn live_set(&mut self, key: u16, val: &[u8], seq: u32, es: usize) -> Result<(), StoreError> {
        let new = val.len();
        match self.find(key) {
            Ok(i) => {
                let (off, old) = (self.idx[i].off as usize, self.idx[i].len as usize);
                if self.arena.len() - old + new > es {
                    return Err(StoreError::TooLarge);
                }
                let end = self.arena.len();
                if new > old {
                    self.arena.resize(end + new - old, 0);
                    self.arena.copy_within(off + old..end, off + new);
                } else if new < old {
                    self.arena.copy_within(off + old..end, off + new);
                    self.arena.truncate(end - (old - new));
                }
                self.arena[off..off + new].copy_from_slice(val);
                for e in &mut self.idx[i + 1..] {
                    e.off = (e.off as usize + new - old) as u32; // wraps down correctly when the value shrank
                }
                self.idx[i].len = new as u16;
                self.idx[i].seq = seq;
            }
            Err(i) => {
                if self.idx.len() == self.idx.capacity() || self.arena.len() + new > es {
                    return Err(StoreError::TooLarge);
                }
                let off = self.idx.get(i).map_or(self.arena.len(), |e| e.off as usize);
                let end = self.arena.len();
                self.arena.resize(end + new, 0);
                self.arena.copy_within(off..end, off + new);
                self.arena[off..off + new].copy_from_slice(val);
                for e in &mut self.idx[i..] {
                    e.off += new as u32;
                }
                self.idx.insert(i, Ent { key, len: new as u16, off: off as u32, seq });
            }
        }
        Ok(())
    }

    /// An erased sector other than the current one.
    fn blank_other(&self) -> Option<usize> {
        let n = self.sec.len();
        (1..n).map(|k| (self.cur + k) % n).find(|&i| !self.sec[i].data)
    }

    /// Bytes of a snapshot of the live set with `key` holding `len` bytes.
    fn snapshot_len_with(&self, key: u16, len: usize, ws: usize) -> usize {
        let others: usize = self.idx.iter().filter(|e| e.key != key).map(|e| (REC_HDR + e.len as usize).div_ceil(ws) * ws).sum();
        others + (REC_HDR + len).div_ceil(ws) * ws
    }
}

impl<F: NorFlash> NorStore<F> {
    fn up(&self, x: usize) -> usize {
        x.div_ceil(self.ws) * self.ws
    }

    fn sec_off(&self, r: usize, i: usize) -> u32 {
        self.lay.base + ((self.rings[r].first + i) * self.es) as u32
    }

    /// The ring that keeps `key`.
    fn ring_of(&self, key: u16) -> usize {
        if self.rings.len() > KEY_RING && KEY_LOG_KEYS.contains(&key) { KEY_RING } else { RECORD_RING }
    }

    /// Bytes of the flash the layout uses (from offset 0); the panic record may use the last sector above them.
    pub fn layout_bytes(&self) -> usize {
        self.lay.base as usize + self.lay.total::<F>()
    }

    pub fn capacity(&self) -> usize {
        self.flash.capacity()
    }

    /// The flash itself, for the panic record.
    pub(crate) fn flash_mut(&mut self) -> &mut F {
        &mut self.flash
    }

    /// Mount: scan each ring, repair torn sectors, restore the invariants (a current sector with a clean tail and at least one other
    /// erased sector).  This is where the store's memory is reserved.
    pub async fn mount(flash: F, lay: NorLayout) -> Result<Self, StoreError> {
        let (es, ws) = (F::ERASE_SIZE, F::WRITE_SIZE.max(4));
        if lay.log_sectors < 3
            || lay.key_sectors == 1
            || lay.slots == 0
            || !(lay.base as usize).is_multiple_of(es)
            || !lay.slot_bytes.is_multiple_of(es)
            || lay.base as usize + lay.total::<F>() > flash.capacity()
        {
            return Err(StoreError::Layout);
        }
        let hdr = 16usize.div_ceil(ws) * ws;
        let max_keys = (es - hdr) / (REC_HDR.div_ceil(ws) * ws);
        let ring = |first: usize, n: usize, keys: usize| Ring {
            first,
            sec: vec![Sec { seq: 0, data: false, end: 0, clean: true }; n],
            cur: 0,
            wp: hdr,
            next_sec: 1,
            next_rec: 1,
            idx: Vec::with_capacity(keys),
            arena: Vec::with_capacity(es),
            bad_tail: false,
        };
        let mut rings = vec![ring(0, lay.log_sectors, max_keys)];
        if lay.key_sectors > 0 {
            // after the image slots: a layout without it has everything else where it was
            rings.push(ring(lay.log_sectors + lay.slots * lay.slot_bytes / es, lay.key_sectors, KEY_LOG_KEYS.len()));
        }
        let mut s = NorStore { flash, lay, es, ws, hdr, rings, work: vec![0xFF; es], stats: StoreStats::default() };
        for r in 0..s.rings.len() {
            s.mount_ring(r).await?;
        }
        Ok(s)
    }

    /// Scan ring `r`, repair torn sectors, and restore its invariants.
    async fn mount_ring(&mut self, r: usize) -> Result<(), StoreError> {
        // The work buffer doubles as the sector image while mounting (every later use overwrites what it needs first), so mounting needs
        // no second sector of RAM.
        let mut buf = core::mem::take(&mut self.work);
        let n = self.rings[r].sec.len();
        for i in 0..n {
            self.flash.read(self.sec_off(r, i), &mut buf).await?;
            if buf.iter().all(|&b| b == 0xFF) {
                continue;
            }
            let ok = le32(&buf, 0) == SEC_MAGIC && crc32(&buf[0..8]) == le32(&buf, 8);
            if !ok {
                self.erase_sector(r, i).await?; // torn erase or torn header: nothing live was ever here
                self.stats.mount_repairs += 1;
                continue;
            }
            let (end, clean) = self.scan(r, &buf);
            self.rings[r].sec[i] = Sec { seq: le32(&buf, 4), data: true, end, clean };
        }
        buf.fill(0xFF);
        self.work = buf;
        let g = &mut self.rings[r];
        g.next_sec = g.sec.iter().filter(|x| x.data).map(|x| x.seq).max().unwrap_or(0) + 1;
        match (0..n).filter(|&i| self.rings[r].sec[i].data).max_by_key(|&i| self.rings[r].sec[i].seq) {
            None => self.start_sector(r, 0).await?, // fresh flash
            Some(c) => {
                let g = &mut self.rings[r];
                g.cur = c;
                g.wp = g.sec[c].end;
                if !g.sec[c].clean {
                    self.stats.torn_tails += 1;
                    self.recover_tail(r).await?;
                }
            }
        }
        self.ensure_blank(r).await
    }

    /// Parse the records of a sector image into the live set; returns (end offset, clean tail).
    fn scan(&mut self, r: usize, buf: &[u8]) -> (usize, bool) {
        let mut o = self.hdr;
        loop {
            if o + REC_HDR > self.es {
                return (o, true);
            }
            let h = &buf[o..o + REC_HDR];
            if h.iter().all(|&b| b == 0xFF) {
                return (o, true);
            }
            let (magic, key, len, seq, crc) = (le16(h, 0), le16(h, 2), le16(h, 4) as usize, le32(h, 8), le32(h, 12));
            if magic != REC_MAGIC || o + REC_HDR + len > self.es || rec_crc(key, len as u16, seq, &buf[o + REC_HDR..o + REC_HDR + len]) != crc {
                return (o, false);
            }
            let newer = self.rings[r].find(key).map_or(true, |i| seq >= self.rings[r].idx[i].seq);
            if newer {
                let _ = self.rings[r].live_set(key, &buf[o + REC_HDR..o + REC_HDR + len], seq, self.es); // (a corrupt log with more keys than fit is cut off)
            }
            self.rings[r].next_rec = self.rings[r].next_rec.max(seq + 1);
            o += self.up(REC_HDR + len);
        }
    }

    async fn erase_sector(&mut self, r: usize, i: usize) -> Result<(), StoreError> {
        let o = self.sec_off(r, i);
        self.flash.erase(o, o + self.es as u32).await?;
        self.stats.erases += 1;
        self.rings[r].sec[i] = Sec { seq: 0, data: false, end: 0, clean: true };
        Ok(())
    }

    async fn start_sector(&mut self, r: usize, i: usize) -> Result<(), StoreError> {
        let seq = self.rings[r].next_sec;
        let h = &mut self.work[..self.hdr];
        h.fill(0xFF);
        h[0..4].copy_from_slice(&SEC_MAGIC.to_le_bytes());
        h[4..8].copy_from_slice(&seq.to_le_bytes());
        let crc = crc32(&h[0..8]);
        h[8..12].copy_from_slice(&crc.to_le_bytes());
        h[12..16].copy_from_slice(&0u32.to_le_bytes());
        let off = self.sec_off(r, i);
        self.flash.write(off, &self.work[..self.hdr]).await?;
        self.rings[r].next_sec += 1;
        self.rings[r].sec[i] = Sec { seq, data: true, end: self.hdr, clean: true };
        self.rings[r].cur = i;
        self.rings[r].wp = self.hdr;
        Ok(())
    }

    /// The current sector ends in a torn record: continue in a fresh sector (or, with no erased sector left,
    /// rebuild this one in place: that only happens after a crash during a snapshot, whose contents are copies).
    async fn recover_tail(&mut self, r: usize) -> Result<(), StoreError> {
        match self.rings[r].blank_other() {
            Some(_) => self.rotate(r, None).await,
            None => {
                let c = self.rings[r].cur;
                self.erase_sector(r, c).await?;
                self.start_sector(r, c).await?;
                self.write_snapshot(r, None).await?;
                self.stats.mount_repairs += 1;
                Ok(())
            }
        }
    }

    /// Keep one erased sector besides the current one.
    async fn ensure_blank(&mut self, r: usize) -> Result<(), StoreError> {
        if self.rings[r].blank_other().is_some() {
            return Ok(());
        }
        let cur = self.rings[r].cur;
        let oldest = (0..self.rings[r].sec.len()).filter(|&i| i != cur && self.rings[r].sec[i].data).min_by_key(|&i| self.rings[r].sec[i].seq);
        if let Some(o) = oldest {
            self.erase_sector(r, o).await?;
        }
        Ok(())
    }

    /// Start a fresh sector holding the live set (with `with` in place of its key's value, or added).
    async fn rotate(&mut self, r: usize, with: Option<(u16, &[u8])>) -> Result<(), StoreError> {
        let b = self.rings[r].blank_other().ok_or(StoreError::NoBlank)?;
        self.start_sector(r, b).await?;
        self.write_snapshot(r, with).await?;
        self.stats.rotations += 1;
        self.rings[r].bad_tail = false;
        self.ensure_blank(r).await
    }

    /// Account for a record of `total` bytes just programmed.
    fn rec_done(&mut self, r: usize, total: usize) {
        self.rings[r].next_rec += 1;
        self.rings[r].wp += total;
        let c = self.rings[r].cur;
        self.rings[r].sec[c].end = self.rings[r].wp;
        self.stats.records += 1;
        self.stats.bytes += total as u64;
    }

    async fn write_snapshot(&mut self, r: usize, with: Option<(u16, &[u8])>) -> Result<(), StoreError> {
        let (ws, base) = (self.ws, self.sec_off(r, self.rings[r].cur));
        for i in 0..self.rings[r].idx.len() {
            let e = self.rings[r].idx[i];
            if with.is_some_and(|(k, _)| k == e.key) {
                continue; // written below with its new value
            }
            let val = &self.rings[r].arena[e.off as usize..e.off as usize + e.len as usize];
            match write_rec(&mut self.flash, &mut self.work, ws, base + self.rings[r].wp as u32, e.key, self.rings[r].next_rec, val).await {
                Ok(t) => self.rec_done(r, t),
                Err(e) => {
                    self.rings[r].bad_tail = true;
                    return Err(e.into());
                }
            }
        }
        if let Some((k, v)) = with {
            self.append(r, k, v).await?;
        }
        Ok(())
    }

    async fn append(&mut self, r: usize, key: u16, val: &[u8]) -> Result<(), StoreError> {
        let off = self.sec_off(r, self.rings[r].cur) + self.rings[r].wp as u32;
        match write_rec(&mut self.flash, &mut self.work, self.ws, off, key, self.rings[r].next_rec, val).await {
            Ok(t) => {
                self.rec_done(r, t);
                Ok(())
            }
            Err(e) => {
                self.rings[r].bad_tail = true; // the tail is in an unknown state: never append behind it
                Err(e.into())
            }
        }
    }

    /// The current value of `key`.
    pub fn get(&self, key: u16) -> Option<&[u8]> {
        let r = self.ring_of(key);
        let e = self.rings[r].idx[self.rings[r].find(key).ok()?];
        Some(&self.rings[r].arena[e.off as usize..e.off as usize + e.len as usize])
    }

    /// Store `val` under `key` (no write when unchanged).  Returns whether anything was written.
    pub async fn put(&mut self, key: u16, val: &[u8]) -> Result<bool, StoreError> {
        let r = self.ring_of(key);
        if self.get(key) == Some(val) {
            return Ok(false);
        }
        if REC_HDR + val.len() > self.es - self.hdr || val.len() > u16::MAX as usize {
            return Err(StoreError::TooLarge);
        }
        if self.rings[r].snapshot_len_with(key, val.len(), self.ws) > self.es - self.hdr || (self.rings[r].find(key).is_err() && self.rings[r].idx.len() == self.rings[r].idx.capacity()) {
            return Err(StoreError::TooLarge);
        }
        let need = self.up(REC_HDR + val.len());
        let w = if self.rings[r].bad_tail || self.rings[r].wp + need > self.es { self.rotate(r, Some((key, val))).await } else { self.append(r, key, val).await };
        w?;
        // the value is in the log: now it is the live one (sized above, so this cannot fail)
        let (es, g) = (self.es, &mut self.rings[r]);
        g.live_set(key, val, g.next_rec - 1, es).map(|()| true)
    }

    // ---- firmware image slots -------------------------------------------------------------------------

    fn img_off(&self, slot: usize) -> u32 {
        self.lay.base + (self.lay.log_sectors * self.es + slot * self.lay.slot_bytes) as u32
    }

    /// Erase image slot `slot` (0-based) as far as `data` needs and program it; returns the CRC-32 of `data`.
    pub async fn write_image(&mut self, slot: usize, data: &[u8]) -> Result<u32, StoreError> {
        if slot >= self.lay.slots || data.len() > self.lay.slot_bytes {
            return Err(StoreError::TooLarge);
        }
        let off = self.img_off(slot);
        for s in 0..data.len().div_ceil(self.es) {
            let o = off + (s * self.es) as u32;
            self.flash.erase(o, o + self.es as u32).await?;
            self.stats.erases += 1;
        }
        let chunk = 4096.min(self.es);
        let mut pos = 0;
        while pos < data.len() {
            let n = chunk.min(data.len() - pos);
            let m = self.up(n);
            self.work[..n].copy_from_slice(&data[pos..pos + n]);
            self.work[n..m].fill(0xFF);
            self.flash.write(off + pos as u32, &self.work[..m]).await?;
            pos += n;
        }
        self.stats.image_writes += 1;
        Ok(crc32(data))
    }

    /// Read an image back (mount time only: allocates).
    pub async fn read_image(&mut self, slot: usize, len: usize) -> Result<Vec<u8>, StoreError> {
        if slot >= self.lay.slots || len > self.lay.slot_bytes {
            return Err(StoreError::TooLarge);
        }
        let mut v = vec![0u8; len];
        let off = self.img_off(slot);
        self.flash.read(off, &mut v).await?;
        Ok(v)
    }

    /// Give the flash back (power off).
    pub fn into_flash(self) -> F {
        self.flash
    }
}

// ---- firmware / SMART / feature serialisation -------------------------------------------------------------------

/// Length of a SMART record.
const SMART_LEN: usize = 78;

fn smart_into(s: &Smart, v: &mut [u8; SMART_LEN]) {
    v[0] = 1;
    for (i, x) in [s.host_reads, s.host_writes, s.bytes_read, s.bytes_written, s.media_errors, s.power_cycles, s.unsafe_shutdowns, s.warn_temp_ns, s.crit_temp_ns].iter().enumerate() {
        v[1 + i * 8..9 + i * 8].copy_from_slice(&x.to_le_bytes());
    }
    v[73..77].copy_from_slice(&s.san_cdw10.to_le_bytes());
    v[77] = u8::from(s.san_ran) | u8::from(s.gde) << 1;
}

fn smart_from_bytes(b: &[u8]) -> Option<Smart> {
    if b.len() != 78 || b[0] != 1 {
        return None;
    }
    let q = |i: usize| get_u64(b, 1 + i * 8);
    Some(Smart {
        host_reads: q(0),
        host_writes: q(1),
        bytes_read: q(2),
        bytes_written: q(3),
        media_errors: q(4),
        power_cycles: q(5),
        unsafe_shutdowns: q(6),
        warn_temp_ns: q(7),
        crit_temp_ns: q(8),
        san_cdw10: le32(b, 73),
        san_ran: b[77] & 1 != 0,
        gde: b[77] & 2 != 0,
    })
}

/// Length of the saved features record.
const FEATURES_LEN: usize = 27;

fn features_into(f: &FeatState, v: &mut [u8; FEATURES_LEN]) {
    v[0] = 1;
    v[1..5].copy_from_slice(&f.arbitration.to_le_bytes());
    v[5..9].copy_from_slice(&f.power_state.to_le_bytes());
    for (i, x) in f.temp_over.iter().chain(f.temp_under.iter()).enumerate() {
        v[9 + i * 2..11 + i * 2].copy_from_slice(&x.to_le_bytes());
    }
    v[17] = u8::from(f.vwc);
    v[18..22].copy_from_slice(&f.irq_coalescing.to_le_bytes());
    v[22..26].copy_from_slice(&f.async_event_config.to_le_bytes());
    v[26] = f.spm;
}

fn features_from_bytes(b: &[u8]) -> Option<FeatState> {
    if (b.len() != 26 && b.len() != 27) || b[0] != 1 {
        return None;
    }
    Some(FeatState {
        arbitration: le32(b, 1),
        power_state: le32(b, 5),
        temp_over: [le16(b, 9), le16(b, 11)],
        temp_under: [le16(b, 13), le16(b, 15)],
        vwc: b[17] != 0,
        irq_coalescing: le32(b, 18),
        async_event_config: le32(b, 22),
        spm: if b.len() == 27 { b[26] } else { 0 }, // images from before the marker have none
        ..Default::default()
    })
}

/// Features that Set Features may save (Number of Queues is per controller session).
pub(crate) fn feature_saveable(fid: u8) -> bool {
    matches!(fid, FID_ARBITRATION | FID_POWER_MGMT | FID_TEMP_THRESHOLD | FID_VOLATILE_WC | FID_IRQ_COALESCING | FID_ASYNC_EVENT_CFG | FID_SOFTWARE_PROGRESS)
}

/// Overwrite the saveable fields of `cur` with those of `saved`.
pub(crate) fn apply_saved(cur: &mut FeatState, saved: &FeatState) {
    cur.arbitration = saved.arbitration;
    cur.power_state = saved.power_state;
    cur.temp_over = saved.temp_over;
    cur.temp_under = saved.temp_under;
    cur.vwc = saved.vwc;
    cur.irq_coalescing = saved.irq_coalescing;
    cur.async_event_config = saved.async_event_config;
    cur.spm = saved.spm;
}

/// Length of a firmware slot record.
/// Slot record: valid, requires reset, revision, image size, CRC-32 of the stored bytes, and (from the root of trust) the length of the signature trailer
/// stored after the image.  Records of 18 bytes, from before the trailer was kept, have none.
const SLOT_REC_LEN: usize = 20;

fn slot_record(s: &Option<SlotImage>, crc: u32, tlen: u16, v: &mut [u8; SLOT_REC_LEN]) {
    v.fill(0);
    if let Some(s) = s {
        v[0] = 1;
        v[1] = s.activation as u8;
        v[2..10].copy_from_slice(&s.rev);
        v[10..14].copy_from_slice(&s.size.to_le_bytes());
        v[14..18].copy_from_slice(&crc.to_le_bytes());
        v[18..20].copy_from_slice(&tlen.to_le_bytes());
    }
}

/// Longest value any record holds: the largest of the records stored as one value (the namespace table is the biggest).
const VAL_MAX: usize = max3(crate::ns::NsState::IMAGE_MAX, SMART_LEN, crate::ana::AnaPersist::LEN);
const fn max3(a: usize, b: usize, c: usize) -> usize {
    let ab = if a > b { a } else { b };
    if ab > c { ab } else { c }
}

// ---- Ssd side ---------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NorStats {
    pub store: StoreStats,
    pub flushes: u64,
    pub failed_flushes: u64,
    /// Firmware slots dropped at boot because their image failed verification.
    pub bad_images: u64,
}

/// Concurrent [`Ssd::nor_sync`] callers; more wait for a free slot.
const SYNC_SLOTS: usize = 16;

/// One waiter of a flush.  `gen` 0 = free.
struct SyncSlot {
    gen: Cell<u64>,
    done: Cell<bool>,
    sig: Signal<Rm, bool>,
}

impl SyncSlot {
    fn new() -> Self {
        SyncSlot { gen: Cell::new(0), done: Cell::new(false), sig: Signal::new() }
    }
}

/// Frees the sync slot when the waiter is done (or dropped).
struct SlotGuard<'a>(&'a SyncSlot);

impl Drop for SlotGuard<'_> {
    fn drop(&mut self) {
        self.0.sig.reset();
        self.0.done.set(false);
        self.0.gen.set(0);
    }
}

/// Firmware side state of the NOR persistence.
pub struct NorState {
    attached: Cell<bool>,
    /// The flash's backend name (`NorFlash::name`), once attached.
    backend: Cell<&'static str>,
    deadline: Cell<Option<u64>>,
    wake: Signal<Rm, ()>,
    req_gen: Cell<u64>,
    /// Callers of [`Ssd::nor_sync`] waiting for their flush: no allocation per call.
    waiters: [SyncSlot; SYNC_SLOTS],
    /// Firmware images waiting to be written (room for one per slot is reserved).
    images: RefCell<Vec<(u8, Vec<u8>)>>,
    img_crc: Cell<[u32; FW_SLOTS]>,
    /// Length of the signature trailer stored after each image.
    img_tlen: Cell<[u16; FW_SLOTS]>,
    saved: RefCell<FeatState>,
    clean: Cell<bool>,
    /// Power is gone ([`Ssd::nor_power_lost`]): a stop writes nothing more, so the next boot counts an unsafe shutdown.
    power_lost: Cell<bool>,
    stats: Cell<NorStats>,
    /// The last flush could not fit the Opal record into the log (the rest was written).
    opal_unsaved: Cell<bool>,
    /// The same for the media key record (`KEY_KEYS`).
    #[cfg(feature = "encryption")]
    keys_unsaved: Cell<bool>,
    #[cfg(feature = "tcg")]
    /// The Opal change count (`OpalState::gen`) the log's record was last written at: an unchanged TPer is not encoded again.
    opal_saved: Cell<Option<u32>>,
    /// The key store state last written (`KEY_KEYS`): its revision, and whether the fuses' root key wrapped it.
    #[cfg(feature = "encryption")]
    keys_saved: Cell<Option<(u32, bool)>>,
    /// Where the key record is encoded for the log, reserved at boot to its largest size so that a flush does not allocate.
    #[cfg(feature = "encryption")]
    keys_buf: RefCell<Vec<u8>>,
    /// Where the Opal record is encoded for the log, reserved at mount to its largest size so that a flush does not allocate.
    #[cfg(feature = "tcg")]
    opal_buf: RefCell<Vec<u8>>,
    /// The panic record (`features/panicrec.rs`).
    pub(crate) panic: crate::panicrec::PanicState,
}

impl core::fmt::Debug for NorState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("NorState").finish_non_exhaustive()
    }
}

impl Default for NorState {
    fn default() -> Self {
        Self::new()
    }
}

impl NorState {
    #[must_use]
    pub fn new() -> Self {
        NorState {
            attached: Cell::new(false),
            backend: Cell::new("none"),
            deadline: Cell::new(None),
            wake: Signal::new(),
            req_gen: Cell::new(0),
            waiters: core::array::from_fn(|_| SyncSlot::new()),
            images: RefCell::new(Vec::with_capacity(FW_SLOTS)),
            img_crc: Cell::new([0; FW_SLOTS]),
            img_tlen: Cell::new([0; FW_SLOTS]),
            saved: RefCell::new(FeatState::default()),
            clean: Cell::new(false),
            power_lost: Cell::new(false),
            stats: Cell::new(NorStats::default()),
            opal_unsaved: Cell::new(false),
            #[cfg(feature = "encryption")]
            keys_unsaved: Cell::new(false),
            #[cfg(feature = "tcg")]
            opal_saved: Cell::new(None),
            #[cfg(feature = "encryption")]
            keys_saved: Cell::new(None),
            #[cfg(feature = "encryption")]
            keys_buf: RefCell::new(Vec::new()),
            #[cfg(feature = "tcg")]
            opal_buf: RefCell::new(Vec::new()),
            panic: crate::panicrec::PanicState::default(),
        }
    }

    pub(crate) fn attached(&self) -> bool {
        self.attached.get()
    }

    #[allow(dead_code)] // called by the supervisor
    pub(crate) fn detach(&self) {
        self.attached.set(false);
        // nobody will serve waiting syncs any more
        for w in &self.waiters {
            if w.gen.get() != 0 && !w.done.get() {
                w.done.set(true);
                w.sig.signal(false);
            }
        }
    }

    #[allow(dead_code)] // called by the supervisor
    pub(crate) fn set_clean(&self, c: bool) {
        self.clean.set(c);
    }

    pub(crate) fn power_lost(&self) -> bool {
        self.power_lost.get()
    }

    /// Queue the image for `slot` (an older one for the slot is dropped).  The room for it is reserved: no allocation.
    pub(crate) fn queue_image(&self, slot: u8, bytes: Vec<u8>, tlen: u16) {
        let mut t = self.img_tlen.get();
        t[slot as usize - 1] = tlen;
        self.img_tlen.set(t);
        let mut q = self.images.borrow_mut();
        q.retain(|(s, _)| *s != slot);
        q.push((slot, bytes));
    }

    fn next_image(&self) -> Option<(u8, Vec<u8>)> {
        let mut q = self.images.borrow_mut();
        if q.is_empty() {
            None
        } else {
            Some(q.remove(0))
        }
    }

    pub(crate) fn set_saved(&self, f: FeatState) {
        *self.saved.borrow_mut() = f;
    }

    pub(crate) fn saved(&self) -> FeatState {
        *self.saved.borrow()
    }

    /// Copy the current value of `fid` (for temperature thresholds only the addressed one, from `cdw11`)
    /// into the saved set.
    pub(crate) fn save_feature(&self, fid: u8, cur: &FeatState, cdw11: u32) {
        let mut s = self.saved.borrow_mut();
        match fid {
            FID_ARBITRATION => s.arbitration = cur.arbitration,
            FID_POWER_MGMT => s.power_state = cur.power_state,
            FID_TEMP_THRESHOLD => {
                let (sel, th) = (((cdw11 >> 16) & 0xF) as usize, (cdw11 >> 20) & 3);
                if sel < 2 {
                    if th == 0 {
                        s.temp_over[sel] = cur.temp_over[sel];
                    } else {
                        s.temp_under[sel] = cur.temp_under[sel];
                    }
                }
            }
            FID_VOLATILE_WC => s.vwc = cur.vwc,
            FID_IRQ_COALESCING => s.irq_coalescing = cur.irq_coalescing,
            FID_ASYNC_EVENT_CFG => s.async_event_config = cur.async_event_config,
            FID_SOFTWARE_PROGRESS => s.spm = cur.spm,
            _ => {}
        }
    }
}

/// Store a record that holds secrets: encoded by `encode` into `buf` (kept between flushes at its largest size, so this does not
/// allocate), written under `key`, then wiped.  `Some(false)`: it does not fit the log (nothing changed); `None`: the flash failed.
#[cfg(any(feature = "tcg", feature = "encryption"))]
async fn put_secret<F: NorFlash>(st: &mut NorStore<F>, key: u16, buf: &RefCell<Vec<u8>>, encode: impl FnOnce(&mut Vec<u8>)) -> Option<bool> {
    let mut v = core::mem::take(&mut *buf.borrow_mut());
    v.clear();
    encode(&mut v);
    let r = st.put(key, &v).await;
    crate::types::wipe(&mut v);
    *buf.borrow_mut() = v;
    match r {
        Ok(_) => Some(true),
        Err(StoreError::TooLarge) => Some(false),
        Err(_) => None,
    }
}

impl Ssd {
    /// Ask for a flush `delay_ns` from now (an earlier request wins).  Cheap; a no-op without NOR.
    pub(crate) fn nor_touch(&self, delay_ns: u64) {
        let n = &self.nor;
        if !n.attached.get() {
            return;
        }
        let d = now_ns() + delay_ns;
        if n.deadline.get().is_none_or(|x| d < x) {
            n.deadline.set(Some(d));
            n.wake.signal(());
        }
    }

    /// Flush now and wait until it is durable.  `Err` when the flash failed.
    pub(crate) async fn nor_sync(&self) -> Result<(), ()> {
        let n = &self.nor;
        if !n.attached.get() {
            return Ok(());
        }
        let g = n.req_gen.get() + 1;
        n.req_gen.set(g);
        // a free waiter slot (the table is sized well above the number of commands that can be in flight)
        let slot = loop {
            if let Some(w) = n.waiters.iter().find(|w| w.gen.get() == 0) {
                w.gen.set(g);
                break w;
            }
            sleep_ns(1000).await;
        };
        let _free = SlotGuard(slot);
        n.deadline.set(Some(now_ns()));
        n.wake.signal(());
        if slot.sig.wait().await {
            Ok(())
        } else {
            Err(())
        }
    }

    /// Write everything the log holds that changed (each value is built on the stack, nothing is collected first).
    pub(crate) async fn nor_flush_pass<F: NorFlash>(&self, st: &mut NorStore<F>) -> bool {
        if !self.panic_flush(st).await {
            return false;
        }
        while let Some((slot, bytes)) = self.nor.next_image() {
            let r = st.write_image(slot as usize - 1, &bytes).await;
            let mut c = self.nor.img_crc.get();
            let ok = match r {
                Ok(crc) => {
                    c[slot as usize - 1] = crc;
                    true
                }
                Err(_) => {
                    c[slot as usize - 1] = !0; // never matches: the slot fails verification at boot
                    false
                }
            };
            self.nor.img_crc.set(c);
            self.nvme.fwu.recycle_image(bytes); // the buffer goes back to the download area
            if !ok {
                return false;
            }
        }
        let mut b = [0u8; VAL_MAX];
        macro_rules! put {
            ($key:expr, $n:expr) => {
                if st.put($key, &b[..$n]).await.is_err() {
                    return false;
                }
            };
        }
        {
            let mut v = [0u8; SMART_LEN];
            smart_into(&self.nvme.smart.borrow(), &mut v);
            b[..SMART_LEN].copy_from_slice(&v);
        }
        put!(KEY_SMART, SMART_LEN);
        {
            let mut v = [0u8; FEATURES_LEN];
            features_into(&self.nor.saved.borrow(), &mut v);
            b[..FEATURES_LEN].copy_from_slice(&v);
        }
        put!(KEY_FEATURES, FEATURES_LEN);
        b[0] = u8::from(self.nor.clean.get());
        put!(KEY_CLEAN, 1);
        b[..8].copy_from_slice(&self.nvme_err_export_count().to_le_bytes());
        put!(KEY_ERRCOUNT, 8);
        for i in 0..NOR_ERRLOG_ENTRIES {
            // newest first; the borrow ends before the write
            let Some(e) = self.nvme_err_nth_newest(i) else { break };
            b[..64].fill(0);
            write_error_entry(&e, &mut b[..64]);
            let key = KEY_ERR + (e.error_count % NOR_ERRLOG_ENTRIES as u64) as u16;
            put!(key, 64);
        }
        let (slots, active, next) = self.nvme.fwu.snapshot();
        b[0] = active;
        b[1] = next;
        put!(KEY_FWSTATE, 2);
        let crcs = self.nor.img_crc.get();
        let tlens = self.nor.img_tlen.get();
        for (i, s) in slots.iter().enumerate() {
            let mut v = [0u8; SLOT_REC_LEN];
            slot_record(s, crcs[i], tlens[i], &mut v);
            b[..SLOT_REC_LEN].copy_from_slice(&v);
            put!(KEY_FWSLOT + i as u16, SLOT_REC_LEN);
        }
        let n = self.boot_info_bytes(&mut b);
        put!(KEY_BOOT, n);
        if self.nvme.version >= NvmeVersion::V2_0 {
            let mut v = [0u8; crate::ns::NsState::IMAGE_MAX];
            let n = self.ns.write_bytes(&mut v);
            b[..n].copy_from_slice(&v[..n]);
            put!(KEY_NS, n);
        }
        let n = self.sub.ana.persist().write_to(&mut b);
        put!(KEY_ANA, n);
        let n = self.lbaf_record(&mut b);
        put!(KEY_LBAF, n);
        #[cfg(feature = "tcg")]
        {
            // last, and on its own: a record too large for the log leaves everything else saved and is reported, not retried forever
            let gen = self.opal.gen();
            if self.nor.opal_saved.get() != Some(gen) {
                let Some(fits) = put_secret(st, KEY_OPAL, &self.nor.opal_buf, |v| self.opal.durable_into(v)).await else { return false };
                self.nor.opal_unsaved.set(!fits);
                self.nor.opal_saved.set(Some(gen));
            }
        }
        #[cfg(feature = "encryption")]
        {
            let rev = self.crypt_record_state();
            if self.nor.keys_saved.get() != Some(rev) {
                let Some(fits) = put_secret(st, KEY_KEYS, &self.nor.keys_buf, |v| self.crypt_durable_into(v)).await else { return false };
                self.nor.keys_unsaved.set(!fits);
                self.nor.keys_saved.set(Some(rev));
            }
        }
        true
    }

    /// A record that holds secrets (the Opal state, the media keys) changed but could not be written to the NOR log (it does not fit
    /// the space left): it is lost at the next restart.
    pub fn nor_record_unsaved(&self) -> bool {
        #[cfg(feature = "encryption")]
        if self.nor.keys_unsaved.get() {
            return true;
        }
        self.nor.opal_unsaved.get()
    }

    /// Mount `flash`, restore SMART, saved features, the error log and the firmware slots from it, and
    /// attach the persistence.  Run [`nor_service`](Self::nor_service) afterwards.
    pub async fn nor_boot<F: NorFlash>(&self, flash: F) -> Result<NorStore<F>, StoreError> {
        self.nor.backend.set(flash.name());
        self.nor.power_lost.set(false);
        let lay = NorLayout::fit::<F>(flash.capacity()).ok_or(StoreError::Layout)?;
        let mut st = NorStore::mount(flash, lay).await?;
        if let Some(mut s) = st.get(KEY_SMART).and_then(smart_from_bytes) {
            let clean = st.get(KEY_CLEAN) == Some(&[1u8][..]);
            s.power_cycles += 1;
            if !clean {
                s.unsafe_shutdowns += 1;
            }
            *self.nvme.smart.borrow_mut() = s;
        }
        if let Some(f) = st.get(KEY_FEATURES).and_then(features_from_bytes) {
            *self.nor.saved.borrow_mut() = f;
            apply_saved(&mut self.nvme.features.borrow_mut(), &f);
        }
        let mut entries = Vec::new();
        for i in 0..NOR_ERRLOG_ENTRIES as u16 {
            if let Some(b) = st.get(KEY_ERR + i) {
                parse_error_log_each(b, |e| entries.push(e));
            }
        }
        entries.sort_by_key(|e| e.error_count);
        let count = st.get(KEY_ERRCOUNT).map_or(0, |b| u64::from_le_bytes(b.try_into().unwrap_or([0; 8])));
        self.nvme_err_import(count.max(entries.last().map_or(0, |e| e.error_count)), entries);
        if let Some(t) = st.get(KEY_NS).and_then(crate::ns::NsState::from_bytes) {
            self.ns.restore(t);
            self.kv_remount(); // the key-value stores follow the table they had not seen
        }
        if let Some(p) = st.get(KEY_ANA).and_then(crate::ana::AnaPersist::from_bytes) {
            self.sub.ana.restore(p);
        }
        if let Some(v) = st.get(KEY_LBAF) {
            self.lbaf_restore(v);
        }
        let ms = self.md_size_needed();
        self.ftl.lock().await.set_md_size(ms); // the media keeps the metadata the formats need (stored with each page; it was there all along)
        #[cfg(feature = "tcg")]
        {
            // the record is the TPer's state: passwords, ranges and locks as they were (LockOnReset ranges lock again); the log holds
            // what the TPer now is (or nothing, for a factory TPer), unless the record could not be read
            self.nor.opal_buf.borrow_mut().reserve(crate::opal::DURABLE_MAX);
            let restored = st.get(KEY_OPAL).is_none_or(|b| self.opal.restore_durable(b));
            self.nor.opal_saved.set(restored.then(|| self.opal.gen()));
        }
        #[cfg(feature = "encryption")]
        {
            self.nor.keys_buf.borrow_mut().reserve(crate::crypto::keystore::KeyStore::DURABLE_MAX);
            // the media keys as they were (sealed ones stay wrapped until a password opens them).  No record (a new drive), or one that
            // cannot be read: the keys made at start are new, and are written by the flush below, before anything is encrypted with them
            let restored = st.get(KEY_KEYS).is_some_and(|b| self.crypt_restore_durable(b));
            self.nor.keys_saved.set(restored.then(|| self.crypt_record_state()));
            self.crypt_sync().await;
        }
        self.nor_restore_fw(&mut st).await;
        self.panic_boot(&mut st).await;
        self.nor.clean.set(false);
        // The boot decision (trial / revert), the new power cycle count and "running, not shut down cleanly"
        // are made durable before the controller serves anything, as a bootloader does before it jumps.
        if !self.nor_flush_pass(&mut st).await {
            self.nor.deadline.set(Some(now_ns() + NOR_SOON_NS)); // retried by the service
        }
        self.nor.attached.set(true);
        Ok(st)
    }

    async fn nor_restore_fw<F: NorFlash>(&self, st: &mut NorStore<F>) {
        let mut slots: [Option<SlotImage>; FW_SLOTS] = [None; FW_SLOTS];
        let mut crcs = [0u32; FW_SLOTS];
        let mut tlens = [0u16; FW_SLOTS];
        let mut bad = 0;
        let have_table = st.get(KEY_FWSLOT).is_some();
        if !have_table {
            return; // first boot: keep the factory state
        }
        for i in 0..FW_SLOTS {
            // Copied into a fixed record: `st` is borrowed again by `read_image` below.
            let mut rec = [0u8; SLOT_REC_LEN];
            let rl = match st.get(KEY_FWSLOT + i as u16) {
                Some(r) if (r.len() == 18 || r.len() == SLOT_REC_LEN) && r[0] == 1 => {
                    rec[..r.len()].copy_from_slice(r);
                    r.len()
                }
                _ => continue,
            };
            let r = &rec[..rl];
            let mut rev = [0u8; 8];
            rev.copy_from_slice(&r[2..10]);
            let img = SlotImage { rev, activation: crate::fwupdate::Activation::from_code(r[1]), size: le32(r, 10) };
            crcs[i] = le32(r, 14);
            tlens[i] = if rl >= 20 { le16(r, 18) } else { 0 };
            if img.size == 0 {
                slots[i] = Some(img); // the factory image has no copy in NOR
                continue;
            }
            let ok = match st.read_image(i, img.size as usize + tlens[i] as usize).await {
                Ok(b) => {
                    let good = crc32(&b) == crcs[i] && parse_fw_image(&b).is_some_and(|p| p == img);
                    #[cfg(feature = "rot")]
                    if good {
                        self.rot_restore_image(i as u8 + 1, b); // what secure boot verifies: the image as committed, signature included
                    }
                    good
                }
                Err(_) => false,
            };
            if ok {
                slots[i] = Some(img);
            } else {
                bad += 1;
            }
        }
        self.nor.img_crc.set(crcs);
        self.nor.img_tlen.set(tlens);
        let (active, next) = match st.get(KEY_FWSTATE) {
            Some(&[a, n]) => (a, n),
            _ => (1, 0),
        };
        let mut s = self.nor.stats.get();
        s.bad_images += bad;
        self.nor.stats.set(s);
        self.boot_select(FwPersist::new(slots, active, next), st.get(KEY_BOOT));
    }

    /// The flush service: writes changed state to flash when it is due.  Never returns.
    pub async fn nor_service<F: NorFlash>(&self, st: &mut NorStore<F>) -> Infallible {
        loop {
            let due = matches!(self.nor.deadline.get(), Some(d) if d <= now_ns());
            if !due {
                match self.nor.deadline.get() {
                    None => self.nor.wake.wait().await,
                    Some(d) => {
                        select(sleep_ns(d - now_ns()), self.nor.wake.wait()).await;
                    }
                }
                continue;
            }
            self.nor.deadline.set(None);
            let g = self.nor.req_gen.get();
            let ok = self.nor_flush_pass(st).await;
            let mut s = self.nor.stats.get();
            s.flushes += 1;
            s.failed_flushes += u64::from(!ok);
            if !ok {
                error!("NOR flush failed ({} failed so far)", s.failed_flushes);
            }
            s.store = st.stats;
            self.nor.stats.set(s);
            for w in &self.nor.waiters {
                let t = w.gen.get();
                if t != 0 && t <= g && !w.done.get() {
                    w.done.set(true);
                    w.sig.signal(ok);
                }
            }
            if !ok {
                // retry later instead of spinning on a dead chip
                self.nor_touch(NOR_SOON_NS);
            }
        }
    }

    #[cfg(feature = "host")]
    /// [`drive`](Ssd::drive) with the flash mounted, state restored and the flush service running.
    pub async fn drive_with_nor<F: NorFlash, B: Future>(&self, flash: F, body: B) -> Result<B::Output, StoreError> {
        self.drive(async {
            let mut st = self.nor_boot(flash).await?;
            match select(self.nor_service(&mut st), body).await {
                Either::First(never) => match never {},
                Either::Second(v) => Ok(v),
            }
        })
        .await
    }

    /// Orderly shutdown: flush everything and mark the shutdown clean (so the next boot does not count an
    /// unsafe shutdown).  `Err` when the flash failed.
    #[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
    pub async fn nor_clean_shutdown(&self) -> Result<(), ()> {
        self.nor.clean.set(true);
        self.nor_sync().await
    }

    /// Flush everything now.
    #[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
    pub async fn nor_flush(&self) -> Result<(), ()> {
        self.nor_sync().await
    }

    pub fn nor_attached(&self) -> bool {
        self.nor.attached.get()
    }

    /// Power is gone (a power cut): the NOR worker's stop then writes neither the final flush nor the clean-shutdown marker, as a
    /// real power loss would not, so the next boot counts an unsafe shutdown.  Cleared when the flash is mounted again.
    pub fn nor_power_lost(&self) {
        self.nor.power_lost.set(true);
    }

    /// Name of the NOR flash backend ("none" before one is attached).
    pub fn nor_backend(&self) -> &'static str {
        self.nor.backend.get()
    }

    pub fn nor_stats(&self) -> NorStats {
        self.nor.stats.get()
    }
}

// ---- simulated flash ---------------------------------------------------------------------------------------

#[cfg(feature = "host")]
struct SimInner {
    data: Vec<u8>,
    erases: Vec<u32>,
    ops: u64,
    cut_at: Option<u64>,
    dead: bool,
    violations: u64,
    reads: u64,
    writes: u64,
    erase_ops: u64,
}

#[cfg(feature = "host")]
impl core::fmt::Debug for SimInner {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SimInner").finish_non_exhaustive()
    }
}

#[cfg(feature = "host")]
/// A NOR chip with `ERASE_SIZE` 4096 and write granularity `W`.  Programming ANDs the bits (a 0 to 1
/// attempt is counted in [`violations`](SimNor::violations)).  Cloning shares the chip, so a test keeps
/// a handle across "power cycles".
#[derive(Clone, Debug)]
pub struct SimNor<const W: usize = 4>(Rc<RefCell<SimInner>>);

#[cfg(feature = "host")]
impl<const W: usize> SimNor<W> {
    #[must_use]
    pub fn new(size: usize) -> Self {
        assert!(size.is_multiple_of(4096));
        SimNor(Rc::new(RefCell::new(SimInner {
            data: vec![0xFF; size],
            erases: vec![0; size / 4096],
            ops: 0,
            cut_at: None,
            dead: false,
            violations: 0,
            reads: 0,
            writes: 0,
            erase_ops: 0,
        })))
    }

    /// Cut power during the `n`-th program / erase operation from now (1 = the next one): that operation is
    /// torn (half of a write lands, half of a sector is erased) and everything after fails until
    /// [`restore_power`](Self::restore_power).
    pub fn cut_power_after(&self, n: u64) {
        let mut s = self.0.borrow_mut();
        s.cut_at = Some(s.ops + n);
    }

    pub fn restore_power(&self) {
        let mut s = self.0.borrow_mut();
        s.dead = false;
        s.cut_at = None;
    }

    #[must_use]
    pub fn is_dead(&self) -> bool {
        self.0.borrow().dead
    }

    /// Program / erase operations so far.
    #[must_use]
    pub fn ops(&self) -> u64 {
        self.0.borrow().ops
    }

    #[must_use]
    pub fn violations(&self) -> u64 {
        self.0.borrow().violations
    }

    #[must_use]
    pub fn erase_count(&self, sector: usize) -> u32 {
        self.0.borrow().erases[sector]
    }

    #[must_use]
    pub fn max_erase_count(&self) -> u32 {
        self.0.borrow().erases.iter().copied().max().unwrap_or(0)
    }

    /// Flip bits at `offset` (media corruption).
    pub fn corrupt(&self, offset: usize, xor: u8) {
        self.0.borrow_mut().data[offset] ^= xor;
    }

    #[must_use]
    pub fn raw(&self, offset: usize, len: usize) -> Vec<u8> {
        self.0.borrow().data[offset..offset + len].to_vec()
    }
}

#[cfg(feature = "host")]
impl<const W: usize> NorFlash for SimNor<W> {
    const WRITE_SIZE: usize = W;
    const ERASE_SIZE: usize = 4096;

    fn name(&self) -> &'static str {
        "simulated NOR flash (RAM)"
    }

    fn capacity(&self) -> usize {
        self.0.borrow().data.len()
    }

    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), NorError> {
        let mut s = self.0.borrow_mut();
        let o = offset as usize;
        if o + bytes.len() > s.data.len() {
            return Err(NorError::OutOfBounds);
        }
        s.reads += 1;
        bytes.copy_from_slice(&s.data[o..o + bytes.len()]);
        Ok(())
    }

    async fn erase(&mut self, from: u32, to: u32) -> Result<(), NorError> {
        let (f, t) = (from as usize, to as usize);
        if f % 4096 != 0 || t % 4096 != 0 || f > t {
            return Err(NorError::Unaligned);
        }
        let mut s = self.0.borrow_mut();
        if t > s.data.len() {
            return Err(NorError::OutOfBounds);
        }
        for sec in f / 4096..t / 4096 {
            s.ops += 1;
            if s.dead {
                return Err(NorError::Failed);
            }
            if s.cut_at == Some(s.ops) {
                s.data[sec * 4096..sec * 4096 + 2048].fill(0xFF); // half erased
                s.dead = true;
                return Err(NorError::Failed);
            }
            s.data[sec * 4096..(sec + 1) * 4096].fill(0xFF);
            s.erases[sec] += 1;
            s.erase_ops += 1;
        }
        Ok(())
    }

    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NorError> {
        let o = offset as usize;
        if !o.is_multiple_of(W) || !bytes.len().is_multiple_of(W) {
            return Err(NorError::Unaligned);
        }
        {
            let mut s = self.0.borrow_mut();
            if o + bytes.len() > s.data.len() {
                return Err(NorError::OutOfBounds);
            }
            s.ops += 1;
            if s.dead {
                return Err(NorError::Failed);
            }
            let torn = s.cut_at == Some(s.ops);
            let n = if torn { bytes.len() / 2 / W * W } else { bytes.len() };
            for (i, &new) in bytes.iter().enumerate().take(n) {
                let old = s.data[o + i];
                if new & !old != 0 {
                    s.violations += 1;
                }
                s.data[o + i] = old & new;
            }
            if torn {
                s.dead = true;
                return Err(NorError::Failed);
            }
            s.writes += 1;
        }
        Ok(())
    }
}
