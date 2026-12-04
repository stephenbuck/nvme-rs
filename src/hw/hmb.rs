//! Host Memory Buffer (feature `hmb`): the host lends the controller a chunk of its own RAM (FID 0Dh).
//!
//! **Identify Controller**: HMPRE (bytes 272-275) = preferred size, HMMIN (276-279) = minimum size, both in 4 KiB units
//! (this model: [`HMPRE`] = 16 -> 64 KiB, [`HMMIN`] = 4 -> 16 KiB).
//!
//! **Set Features FID 0Dh** (no data buffer):
//!
//! | dword | meaning |
//! |-------|---------|
//! | CDW11 | bit 0 EHM (enable), bit 1 MR (memory return: the host hands back the *same* memory it had before) |
//! | CDW12 | HSIZE: total size in 4 KiB pages |
//! | CDW13 | HMDLLA: bits 31:4 = descriptor list address 31:4 (16 byte aligned) |
//! | CDW14 | HMDLUA: descriptor list address 63:32 |
//! | CDW15 | HMDLEC: number of descriptors in the list (1..=[`MAX_DESCRIPTORS`]) |
//!
//! A descriptor is 16 bytes: BADD (u64, page aligned buffer address), BSIZE (u32, buffer size in pages), 4 reserved
//! bytes.  The BSIZEs must add up to HSIZE.  Errors: HSIZE below HMMIN, zero or too many descriptors, unaligned
//! address, a buffer outside host memory, or sizes that do not add up are Invalid Field; enabling while already
//! enabled with a *different* configuration is Command Sequence Error (the same configuration again is a no-op).
//! **Get Features** returns EHM in dword 0 and, with a data pointer, the 16 byte HSIZE / HMDLLA / HMDLUA / HMDLEC
//! structure.  Select 1 (default) reads as "disabled".
//!
//! A controller reset (CC.EN 1 -> 0, NSSR, FLR) takes the buffer away: the host must set it up again.
//!
//! **What the controller does with it**: it keeps a direct-mapped *map cache* in the buffer: 8 byte slots, slot index =
//! LBA modulo slot count, slot = (LBA + 1 : u32, update generation : u32).  Writes update their slots; reads look
//! them up (hit = tag matches, miss = fill).  The bytes really are stored in host memory, so a test or a host driver can
//! look at them.  On a fresh enable the controller zeroes the buffer; with MR set and the same layout as the last
//! time the contents (and with them the cache) are kept.  Accesses need bus mastering (feature `pcie`): without it
//! the cache is skipped and counted in `errors`.  This model's FTL already holds the whole map in controller DRAM,
//! so the HMB cache **shadows** it: it never changes command latency.
//!
//! Host API: [`Ssd::hmb_enable`], [`Ssd::hmb_disable`], [`Ssd::hmb_get`], [`Ssd::hmb_info`], [`Ssd::hmb_stats`],
//! [`Ssd::hmb_slot`].

use core::cell::{Cell, RefCell};

use alloc::vec::Vec;

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;

pub const FID_HMB: u8 = 0x0D;
/// Preferred / minimum host memory buffer size (4 KiB units).
pub const HMPRE: u32 = 16;
pub const HMMIN: u32 = 4;
pub const MAX_DESCRIPTORS: u32 = 4096;
const SLOT_BYTES: u64 = 8;

/// Layout the host gave the controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct HmbConfig {
    /// Total size in 4 KiB pages.
    pub hsize: u32,
    /// Descriptor list address.
    pub list: u64,
    pub entries: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HmbStats {
    pub hits: u64,
    pub misses: u64,
    pub updates: u64,
    /// Bytes the controller wrote to / read from the host buffer.
    pub bytes_written: u64,
    pub bytes_read: u64,
    /// Accesses skipped because the host buffer could not be reached (bus mastering off).
    pub errors: u64,
    pub enables: u64,
    /// Enables that kept the old contents (MR).
    pub retained: u64,
}

#[derive(Default)]
struct Inner {
    enabled: bool,
    cfg: HmbConfig,
    ranges: Vec<(u64, u64)>, // (address, bytes)
    slots: u64,
    /// Layout of the last enable with its list contents, to honour MR.
    last: Option<(HmbConfig, Vec<(u64, u64)>)>,
    generation: u32,
}

pub struct HmbState {
    inner: RefCell<Inner>,
    stats: Cell<HmbStats>,
}

impl core::fmt::Debug for HmbState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("HmbState").finish_non_exhaustive()
    }
}

impl HmbState {
    #[must_use]
    pub fn new() -> Self {
        HmbState { inner: RefCell::new(Inner::default()), stats: Cell::new(HmbStats::default()) }
    }

    /// Controller reset: the buffer is taken away.
    pub(crate) fn reset(&self) {
        let mut i = self.inner.borrow_mut();
        i.enabled = false;
        i.cfg = HmbConfig::default();
        i.ranges.clear();
        i.slots = 0;
        i.last = None;
    }

    fn bump(&self, f: impl FnOnce(&mut HmbStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }
}

impl Default for HmbState {
    fn default() -> Self {
        Self::new()
    }
}

fn in_host(addr: u64, len: u64) -> bool {
    addr >= HOST_MEM_BASE && len <= HOST_MEM_SIZE as u64 && addr - HOST_MEM_BASE <= HOST_MEM_SIZE as u64 - len
}

fn slot_address(ranges: &[(u64, u64)], slot: u64) -> u64 {
    let mut off = slot * SLOT_BYTES;
    for &(a, n) in ranges {
        if off < n {
            return a + off;
        }
        off -= n;
    }
    unreachable!("slot index within the buffer")
}

impl Ssd {
    fn hmb_reachable(&self) -> bool {
        #[cfg(feature = "pcie")]
        {
            self.dma.hw.borrow().bus_master
        }
        #[cfg(not(feature = "pcie"))]
        {
            true
        }
    }

    pub(crate) fn admin_set_hmb(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let h = &self.nvme.hmb;
        let ehm = cmd.cdw11 & 1 != 0;
        let mr = cmd.cdw11 & 2 != 0;
        if !ehm {
            let mut i = h.inner.borrow_mut();
            if i.enabled {
                let keep = (i.cfg, i.ranges.clone());
                i.last = Some(keep);
            }
            i.enabled = false;
            return (NvmeStatus::SUCCESS, 0);
        }
        let cfg = HmbConfig { hsize: cmd.cdw12, list: u64::from(cmd.cdw13 & !0xF) | u64::from(cmd.cdw14) << 32, entries: cmd.cdw15 };
        if cmd.cdw13 & 0xF != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        {
            let i = h.inner.borrow();
            if i.enabled {
                return if i.cfg == cfg { (NvmeStatus::SUCCESS, 0) } else { (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0) };
            }
        }
        if cfg.hsize < HMMIN || cfg.entries == 0 || cfg.entries > MAX_DESCRIPTORS || !in_host(cfg.list, u64::from(cfg.entries) * 16) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if !self.hmb_reachable() {
            return (NvmeStatus::DATA_TRANSFER_ERROR, 0);
        }
        let raw = self.host_copy_out(cfg.list, cfg.entries as usize * 16);
        let mut ranges = Vec::new();
        let mut pages = 0u64;
        for d in raw.chunks(16) {
            let badd = get_u64(d, 0);
            let bsize = u64::from(get_u32(d, 8));
            let bytes = bsize * PAGE_SIZE as u64;
            if bsize == 0 || !badd.is_multiple_of(PAGE_SIZE as u64) || !in_host(badd, bytes) {
                return (NvmeStatus::INVALID_FIELD, 0);
            }
            pages += bsize;
            ranges.push((badd, bytes));
        }
        if pages != u64::from(cfg.hsize) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let mut i = h.inner.borrow_mut();
        let same = i.last.as_ref().is_some_and(|(c, r)| c.hsize == cfg.hsize && *r == ranges);
        let retain = mr && same;
        if !retain {
            for &(a, n) in &ranges {
                self.host_fill(a, n as usize, 0); // fresh buffer: the controller initialises it
            }
        }
        i.slots = ranges.iter().map(|r| r.1).sum::<u64>() / SLOT_BYTES;
        i.cfg = cfg;
        i.ranges = ranges;
        i.enabled = true;
        drop(i);
        h.bump(|s| {
            s.enables += 1;
            s.retained += u64::from(retain);
        });
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) async fn admin_get_hmb(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let sel = (cmd.cdw10 >> 8) & 7;
        let (en, cfg) = match sel {
            0 => {
                let i = self.nvme.hmb.inner.borrow();
                (i.enabled, i.cfg)
            }
            1 => (false, HmbConfig::default()),
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        if cmd.prp1 != 0 {
            let mut d = [0u8; 16];
            d[0..4].copy_from_slice(&cfg.hsize.to_le_bytes());
            d[4..8].copy_from_slice(&(cfg.list as u32).to_le_bytes());
            d[8..12].copy_from_slice(&((cfg.list >> 32) as u32).to_le_bytes());
            d[12..16].copy_from_slice(&cfg.entries.to_le_bytes());
            if let Err(s) = self.admin_data_out(cmd.prp1, cmd.prp2, &d).await {
                return (s, 0);
            }
        }
        (NvmeStatus::SUCCESS, u32::from(en))
    }

    /// Account one NVM read / write against the map cache (called by the I/O path after success).
    pub(crate) fn hmb_io(&self, write: bool, lba: u64, nblocks: u64) {
        let h = &self.nvme.hmb;
        let (ranges, slots, gen) = {
            let mut i = h.inner.borrow_mut();
            if !i.enabled {
                return;
            }
            if write {
                i.generation = i.generation.wrapping_add(1);
            }
            (i.ranges.clone(), i.slots, i.generation)
        };
        if !self.hmb_reachable() {
            h.bump(|s| s.errors += 1);
            return;
        }
        for l in lba..lba + nblocks {
            let a = slot_address(&ranges, l % slots);
            let tag = (l as u32).wrapping_add(1);
            let cur = self.host_copy_out(a, 8);
            let cur_tag = get_u32(&cur, 0);
            h.bump(|s| s.bytes_read += 8);
            if write || cur_tag != tag {
                let mut d = [0u8; 8];
                d[0..4].copy_from_slice(&tag.to_le_bytes());
                d[4..8].copy_from_slice(&gen.to_le_bytes());
                self.host_copy_in(a, &d);
                h.bump(|s| {
                    s.bytes_written += 8;
                    if write {
                        s.updates += 1;
                    } else {
                        s.misses += 1;
                    }
                });
            } else {
                h.bump(|s| s.hits += 1);
            }
        }
    }

    // ---- host API -----------------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    /// Lend the controller `buffers` = (bus address, pages) and enable the HMB (`mr`: same memory as last time).
    pub async fn hmb_enable(&self, buffers: &[(u64, u32)], mr: bool) -> NvmeStatus {
        let list = self.host_alloc(buffers.len().max(1) * 16);
        let mut raw = Vec::new();
        for &(a, p) in buffers {
            raw.extend_from_slice(&a.to_le_bytes());
            raw.extend_from_slice(&p.to_le_bytes());
            raw.extend_from_slice(&[0; 4]);
        }
        self.host_copy_in(list, &raw);
        let pages: u32 = buffers.iter().map(|b| b.1).sum();
        self.hmb_enable_raw(pages, list, buffers.len() as u32, mr).await
    }

    #[cfg(feature = "host")]
    /// Set Features with an arbitrary (possibly broken) descriptor list.
    pub async fn hmb_enable_raw(&self, hsize: u32, list: u64, entries: u32, mr: bool) -> NvmeStatus {
        let cmd = AdminCmd {
            opcode: OP_SET_FEATURES,
            cdw10: u32::from(FID_HMB),
            cdw11: 1 | u32::from(mr) << 1,
            cdw12: hsize,
            cdw13: list as u32,
            cdw14: (list >> 32) as u32,
            cdw15: entries,
            ..Default::default()
        };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    /// Give the buffer back (`mr`: the host intends to return the same memory later).
    pub async fn hmb_disable(&self, mr: bool) -> NvmeStatus {
        let cmd = AdminCmd { opcode: OP_SET_FEATURES, cdw10: u32::from(FID_HMB), cdw11: u32::from(mr) << 1, ..Default::default() };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    /// Get Features: (enabled, configuration).
    pub async fn hmb_get(&self) -> Result<(bool, HmbConfig), NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, 16, 0);
        let c = self.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_HMB, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let d = self.host_copy_out(buf, 16);
        let w = |o: usize| get_u32(&d, o);
        Ok((c.dw0 & 1 != 0, HmbConfig { hsize: w(0), list: u64::from(w(4)) | u64::from(w(8)) << 32, entries: w(12) }))
    }

    /// The controller's own view: (enabled, configuration, number of 8 byte cache slots).
    pub fn hmb_info(&self) -> (bool, HmbConfig, u64) {
        let i = self.nvme.hmb.inner.borrow();
        (i.enabled, i.cfg, i.slots)
    }

    pub fn hmb_stats(&self) -> HmbStats {
        self.nvme.hmb.stats.get()
    }

    /// Cache slot `n` as stored in host memory: (LBA + 1 tag, generation).  `None` = HMB off / out of range.
    pub fn hmb_slot(&self, n: u64) -> Option<(u32, u32)> {
        let i = self.nvme.hmb.inner.borrow();
        if !i.enabled || n >= i.slots {
            return None;
        }
        let d = self.host_copy_out(slot_address(&i.ranges, n), 8);
        Some((get_u32(&d, 0), get_u32(&d, 4)))
    }
}
