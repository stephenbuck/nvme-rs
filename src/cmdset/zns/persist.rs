//! The zoned namespace on the flash.
//!
//! Zone data lives in hidden FTL LBAs: zone `z`, block `p` is LBA `ZNS_LBA_BASE + z * ZNS_ZONE_CAP + p` (the blocks between the zone capacity and the zone
//! size do not exist).  Nothing but the zone table is kept apart from the data, and the table holds only what the data cannot say:
//!
//! * **write pointer = the number of blocks mapped from the zone start on.**  Zones are written sequentially and Reset trims the zone, so the FTL's own
//!   mapping (rebuilt from the flash at mount) is the write pointer.  A zone with nothing written is Empty, one with `ZNS_ZONE_CAP` blocks is Full, and
//!   anything between is Closed (open zones come back Closed at power-up, as the specification says).
//! * **sticky states** the data cannot show are in the zone table: a zone that was *finished* early (Full with fewer blocks written), Read Only (the
//!   write pointer at that time) and Offline.  The table is one page, written in turn to two LBAs with a sequence number and a CRC-32C (the newer valid
//!   one wins), and only when a sticky state changes.
//!
//! Mount trims blocks mapped beyond the write pointer (left by a power cut in the middle of a Write, which is not atomic, or of a Reset): otherwise they
//! would be counted as written once the zone filled up to them.
//!
//! A Write or Zone Append completes when its blocks are programmed (write-through, the pages are issued together and go to different dies).  Reset
//! trims the zone and makes the trims durable (`flush_meta`) before it completes.  A program failure turns the zone Read Only.

// The bounce page (and, briefly, the zone table) are RefCells held across flash awaits in the functions marked below, on purpose: every command
// that touches the flash holds `Store::lock`, so no other task borrows them meanwhile.  The allow is per function so a new borrow elsewhere is caught.

use alloc::boxed::Box;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::ftl::FtlError;
use crate::nvme::*;
use crate::system::Ssd;
use crate::util::crc::crc32c;

use super::{Zone, ZoneState};

const MAGIC: u32 = 0x5A4E_5354; // "ZNST"
const K_NONE: u32 = 0;
const K_FINISHED: u32 = 1;
const K_READ_ONLY: u32 = 2;
const K_OFFLINE: u32 = 3;

/// Table pages: after the zones' data.
fn meta_lba(slot: usize) -> u32 {
    (ZNS_LBA_BASE + ZNS_ZONES * ZNS_ZONE_CAP as usize + slot) as u32
}

pub(super) fn data_lba(z: usize, p: u64) -> u32 {
    (ZNS_LBA_BASE + z * ZNS_ZONE_CAP as usize) as u32 + p as u32
}

/// The sticky word of a zone: kind in the top half, write pointer in the bottom.
fn sticky(z: &Zone) -> u32 {
    match z.state {
        ZoneState::Offline => K_OFFLINE << 16,
        ZoneState::ReadOnly => K_READ_ONLY << 16 | z.wp as u32,
        ZoneState::Full if z.written < ZNS_ZONE_CAP => K_FINISHED << 16,
        _ => K_NONE,
    }
}

/// What lives next to the zones in `ZnsState`.
pub(super) struct Store {
    pub lock: crate::sync::FifoLock,
    pub mounted: Cell<bool>,
    /// One page, for the data in flight (commands that touch the flash hold `lock`).
    pub bounce: RefCell<Box<[u8]>>,
    /// The sticky words as they are on the flash, and the sequence / slot of the table page that holds them.
    pub on_flash: RefCell<[u32; ZNS_ZONES]>,
    pub seq: Cell<u64>,
}

impl Store {
    pub fn new() -> Self {
        Store {
            lock: crate::sync::FifoLock::new(),
            mounted: Cell::new(false),
            bounce: RefCell::new(alloc::vec![0u8; if cfg!(feature = "zns") { PAGE_SIZE } else { 0 }].into_boxed_slice()),
            on_flash: RefCell::new([0; ZNS_ZONES]),
            seq: Cell::new(0),
        }
    }
}

impl Ssd {
    /// Recover the zones from the flash (once).  Idempotent; concurrent callers wait for the first.
    #[allow(clippy::await_holding_refcell_ref)] // bounce page / zone table borrowed across flash awaits: the caller or this function holds `Store::lock`
    pub(crate) async fn zns_mount(&self) {
        let zns = &self.nvme.zns;
        if zns.store.mounted.get() {
            return;
        }
        let _g = zns.store.lock.lock().await;
        if zns.store.mounted.get() {
            return;
        }
        let mut m = self.ftl.lock().await;
        // the zone table: the newer valid page of the two
        let mut best: Option<(u64, [u32; ZNS_ZONES])> = None;
        {
            let mut b = zns.store.bounce.borrow_mut();
            for slot in 0..2 {
                let r = m.read(meta_lba(slot), &mut b).await;
                let magic_ok = get_u32(&b, 0) == MAGIC;
                if r.is_ok() && magic_ok && get_u32(&b, 4) == crc32c(&b[8..PAGE_SIZE]) {
                    let seq = get_u64(&b, 8);
                    if best.as_ref().is_none_or(|x| seq > x.0) {
                        let mut w = [0u32; ZNS_ZONES];
                        for (i, x) in w.iter_mut().enumerate() {
                            *x = get_u32(&b, 16 + 4 * i);
                        }
                        best = Some((seq, w));
                    }
                }
            }
        }
        let (seq, words) = best.unwrap_or((0, [0; ZNS_ZONES]));
        let mut trimmed = false;
        {
            let mut zs = zns.zones.borrow_mut();
            for (z, zone) in zs.iter_mut().enumerate() {
                let mut lead = 0u64;
                while lead < ZNS_ZONE_CAP && m.is_mapped(data_lba(z, lead)) {
                    lead += 1;
                }
                for p in lead..ZNS_ZONE_CAP {
                    if m.is_mapped(data_lba(z, p)) {
                        m.trim(data_lba(z, p)); // left behind by an interrupted Write or Reset
                        trimmed = true;
                    }
                }
                let (kind, wp) = (words[z] >> 16, u64::from(words[z] & 0xFFFF));
                *zone = match kind {
                    K_OFFLINE => Zone { state: ZoneState::Offline, wp: 0, written: lead },
                    K_READ_ONLY => Zone { state: ZoneState::ReadOnly, wp: wp.min(ZNS_ZONE_CAP), written: lead },
                    K_FINISHED => Zone { state: ZoneState::Full, wp: ZNS_ZONE_CAP, written: lead },
                    _ if lead == 0 => Zone { state: ZoneState::Empty, wp: 0, written: 0 },
                    _ if lead >= ZNS_ZONE_CAP => Zone { state: ZoneState::Full, wp: ZNS_ZONE_CAP, written: lead },
                    _ => Zone { state: ZoneState::Closed, wp: lead, written: lead },
                };
            }
        }
        if trimmed {
            let _ = m.flush_meta().await;
        }
        *zns.store.on_flash.borrow_mut() = words;
        zns.store.seq.set(seq);
        drop(m);
        zns.store.mounted.set(true);
    }

    /// Write the zone table if a sticky state differs from what is on the flash.  Returns when it is durable.
    #[allow(clippy::await_holding_refcell_ref)] // bounce page / zone table borrowed across flash awaits: the caller or this function holds `Store::lock`
    pub(super) async fn zns_sync_table(&self, m: &mut crate::media::SealedMedia) -> Result<(), FtlError> {
        let zns = &self.nvme.zns;
        let now: [u32; ZNS_ZONES] = {
            let zs = zns.zones.borrow();
            core::array::from_fn(|i| sticky(&zs[i]))
        };
        if now == *zns.store.on_flash.borrow() {
            return Ok(());
        }
        let seq = zns.store.seq.get() + 1;
        {
            let mut b = zns.store.bounce.borrow_mut();
            b.fill(0);
            b[0..4].copy_from_slice(&MAGIC.to_le_bytes());
            b[8..16].copy_from_slice(&seq.to_le_bytes());
            for (i, w) in now.iter().enumerate() {
                b[16 + 4 * i..20 + 4 * i].copy_from_slice(&w.to_le_bytes());
            }
            let c = crc32c(&b[8..PAGE_SIZE]);
            b[4..8].copy_from_slice(&c.to_le_bytes());
            m.write(meta_lba((seq % 2) as usize), &b).await?;
        }
        zns.store.seq.set(seq);
        *zns.store.on_flash.borrow_mut() = now;
        Ok(())
    }

    /// Trim every block of zone `z` (Reset, Format).
    pub(super) fn zns_trim_zone(&self, m: &mut crate::media::SealedMedia, z: usize) {
        for p in 0..ZNS_ZONE_CAP {
            if m.is_mapped(data_lba(z, p)) {
                m.trim(data_lba(z, p));
            }
        }
    }

    /// Format NVM of zoned namespace `nsid` (FFFFFFFFh: every zone, Sanitize): each of its zones that is not Offline becomes Empty
    /// and its data is trimmed.  An NSID with no zones has nothing to clear.
    pub(crate) async fn zns_clear(&self, nsid: u32) -> Result<(), NvmeStatus> {
        let zones = if nsid == NSID_ALL {
            0..ZNS_ZONES
        } else {
            match self.ns.zones_of(nsid) {
                Some(r) => r.range(),
                None => return Ok(()),
            }
        };
        self.zns_clear_zones(zones).await
    }

    /// [`zns_clear`](Self::zns_clear) of the zone-table indices `zones` (a namespace being deleted is no longer in the table).
    pub(crate) async fn zns_clear_zones(&self, zones: core::ops::Range<usize>) -> Result<(), NvmeStatus> {
        self.zns_mount().await;
        let zns = &self.nvme.zns;
        let _g = zns.store.lock.lock().await;
        let mut m = self.ftl.lock().await;
        for z in zones {
            let st = zns.zones.borrow()[z].state;
            if st != ZoneState::Offline {
                self.zns_trim_zone(&mut m, z);
                zns.zones.borrow_mut()[z] = Zone { state: ZoneState::Empty, wp: 0, written: 0 };
                zns.zrwa.borrow_mut()[z] = None;
            }
        }
        let r = async {
            m.flush_meta().await?;
            self.zns_sync_table(&mut m).await
        }
        .await;
        drop(m);
        r.map_err(|_| NvmeStatus::INTERNAL_ERROR)
    }

    /// The media keys were restored (NOR boot) after the zone table may have been read with the start-up keys: read it again at the next
    /// use.  Nothing has changed the zones in between (the host is let in after the NOR boot).
    #[cfg_attr(not(feature = "encryption"), allow(dead_code))] // called only when the media keys are restored from NOR (feature `encryption`)
    pub(crate) fn zns_remount(&self) {
        self.nvme.zns.store.mounted.set(false);
    }

    /// Firmware task: recover the zones when the controller starts.
    pub(crate) async fn zns_mount_task(&self) -> core::convert::Infallible {
        self.zns_mount().await;
        core::future::pending().await
    }
}
