//! Bootloader policy in the style of `embassy-boot`: trial boot of a new image, revert when the application
//! does not confirm it.
//!
//! **What this is, and is not.**  The real `embassy-boot` swaps flash partitions (ACTIVE / DFU / STATE) page by
//! page in a bootloader binary.  This firmware keeps images in separate NOR slots ([`crate::nor`]), so there is
//! nothing to copy: the same state machine is applied to *slot selection*.  The names follow `embassy_boot`
//! (`State::{Boot, Swap, Revert, DfuDetach}`, `FirmwareUpdater::{write_firmware, mark_updated, mark_booted,
//! get_state}`) but this crate does not depend on it and does not interoperate with its STATE partition
//! format; the semantics are reimplemented from its documentation.
//!
//! ```text
//!   host: Firmware Download + Commit (replace + activate at reset)        == write_firmware + mark_updated
//!   reset ──► boot_select():
//!        next slot valid          -> active = next, state = Swap     (trial boot, previous slot remembered)
//!        state was Swap, no new   -> active = previous, state = Revert (the trial image never confirmed itself)
//!        active image corrupt     -> fall back to previous / any valid slot
//!   application: boot_mark_booted()  -> state = Boot                  == mark_booted
//! ```
//!
//! The boot record is one record in the NOR log, rewritten whenever the decision changes.  Without a NOR
//! flash attached nothing is decided at boot (the old behaviour: a pending slot just becomes active).

use core::cell::Cell;

use crate::config::*;
use crate::fwupdate::FwPersist;
use crate::nvme::NvmeStatus;
use crate::system::Ssd;

/// Same variants as `embassy_boot::State`.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootState {
    /// Running a confirmed image.
    Boot,
    /// Running a new image on trial: it must call `boot_mark_booted` or the next reset reverts.
    Swap,
    /// The last trial was reverted.
    Revert,
    /// Reserved (embassy-boot: DFU detach requested); never produced here.
    DfuDetach,
}

impl BootState {
    fn to_u8(self) -> u8 {
        match self {
            BootState::Boot => 0,
            BootState::Swap => 1,
            BootState::Revert => 2,
            BootState::DfuDetach => 3,
        }
    }
    fn from_u8(b: u8) -> BootState {
        match b {
            1 => BootState::Swap,
            2 => BootState::Revert,
            3 => BootState::DfuDetach,
            _ => BootState::Boot,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootInfo {
    pub state: BootState,
    /// Slot being tried (1-based, 0 = none) and the slot to go back to.
    pub trial: u8,
    pub prev: u8,
    /// Trial boots started, reverts done, boots that had to fall back from a corrupt image.
    pub swaps: u32,
    pub reverts: u32,
    pub fallbacks: u32,
}

impl BootInfo {
    fn new() -> Self {
        BootInfo { state: BootState::Boot, trial: 0, prev: 0, swaps: 0, reverts: 0, fallbacks: 0 }
    }

    fn write_bytes(self, v: &mut [u8]) -> usize {
        v[..4].copy_from_slice(&[1u8, self.state.to_u8(), self.trial, self.prev]);
        for (i, x) in [self.swaps, self.reverts, self.fallbacks].iter().enumerate() {
            v[4 + i * 4..8 + i * 4].copy_from_slice(&x.to_le_bytes());
        }
        16
    }

    fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() != 16 || b[0] != 1 {
            return None;
        }
        let q = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        Some(BootInfo { state: BootState::from_u8(b[1]), trial: b[2], prev: b[3], swaps: q(4), reverts: q(8), fallbacks: q(12) })
    }
}

#[derive(Debug)]
pub struct BootCtl {
    info: Cell<BootInfo>,
}

impl Default for BootCtl {
    fn default() -> Self {
        Self::new()
    }
}

impl BootCtl {
    #[must_use]
    pub fn new() -> Self {
        BootCtl { info: Cell::new(BootInfo::new()) }
    }
}

impl Ssd {
    /// The bootloader's decision at reset (see the module docs).  `rec` is the stored boot record.
    pub(crate) fn boot_select(&self, p: FwPersist, rec: Option<&[u8]>) {
        let mut info = rec.and_then(BootInfo::from_bytes).unwrap_or_else(BootInfo::new);
        let (slots, mut active, mut next) = p.into_parts();
        let valid = |s: u8, slots: &[Option<crate::fwupdate::SlotImage>; FW_SLOTS]| s >= 1 && s as usize <= FW_SLOTS && slots[s as usize - 1].is_some();
        if next != 0 && (!valid(next, &slots) || next == active) {
            next = 0; // the image that was pending is gone (corrupt) or already running
        }
        if next != 0 {
            // start a trial of the new image
            info.prev = active;
            info.trial = next;
            info.state = BootState::Swap;
            info.swaps += 1;
            active = next;
        } else if info.state == BootState::Swap {
            // a trial image that never called mark_booted: go back
            if valid(info.prev, &slots) {
                active = info.prev;
            }
            info.state = BootState::Revert;
            info.trial = 0;
            info.reverts += 1;
            warn!("trial image never confirmed: reverted to slot {}", active);
        }
        if !valid(active, &slots) {
            // the image to boot failed verification: previous, else anything that is valid
            let alt = if valid(info.prev, &slots) { Some(info.prev) } else { (1..=FW_SLOTS as u8).find(|&s| valid(s, &slots)) };
            if let Some(a) = alt {
                active = a;
                info.fallbacks += 1;
                error!("image failed verification: falling back to slot {}", a);
                if info.state == BootState::Swap {
                    info.state = BootState::Revert;
                    info.trial = 0;
                    info.reverts += 1;
                }
            }
        }
        self.nvme.fwu.restore(FwPersist::new(slots, active, 0));
        self.boot.info.set(info);
        self.nor_touch(0);
    }

    /// The boot record into `b`; returns its length.
    pub(crate) fn boot_info_bytes(&self, b: &mut [u8]) -> usize {
        self.boot.info.get().write_bytes(b)
    }

    pub fn boot_info(&self) -> BootInfo {
        self.boot.info.get()
    }

    pub fn boot_state(&self) -> BootState {
        self.boot.info.get().state
    }

    /// The running image is good: end the trial (or clear a past revert).  `Err` when the flash failed.
    #[allow(clippy::result_unit_err)] // the caller only needs "it failed": no detail to report (a typed error is a later API change)
    pub async fn boot_mark_booted(&self) -> Result<(), ()> {
        let mut i = self.boot.info.get();
        if i.state != BootState::Boot {
            i.state = BootState::Boot;
            i.trial = 0;
            self.boot.info.set(i);
            self.nor_sync().await?;
        }
        Ok(())
    }

    /// An `embassy_boot::FirmwareUpdater`-shaped handle.
    pub fn boot_updater(&self) -> BootUpdater<'_> {
        BootUpdater { ssd: self }
    }
}

/// `write_firmware` / `mark_updated` / `mark_booted` / `get_state`, as in `embassy_boot::FirmwareUpdater`,
/// implemented with Firmware Image Download / Commit.  Offsets of `write_firmware` must be multiples of 4096.
#[derive(Debug)]
pub struct BootUpdater<'a> {
    ssd: &'a Ssd,
}

impl BootUpdater<'_> {
    /// Download `data` at byte `offset` of the image (the controller then holds it until `mark_updated`).
    pub async fn write_firmware(&mut self, offset: usize, data: &[u8]) -> Result<(), NvmeStatus> {
        if !offset.is_multiple_of(4096) || !data.len().is_multiple_of(4) {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        for (i, c) in data.chunks(4096).enumerate() {
            self.ssd.fw_download_chunk(offset + i * 4096, c).await?;
        }
        Ok(())
    }

    /// Commit the downloaded image to a free slot and activate it at the next reset, as a trial.
    pub async fn mark_updated(&mut self) -> Result<(), NvmeStatus> {
        let s = self.ssd.fw_commit(0, 1).await;
        if s == NvmeStatus::SUCCESS {
            Ok(())
        } else {
            Err(s)
        }
    }

    pub async fn mark_booted(&mut self) -> Result<(), NvmeStatus> {
        self.ssd.boot_mark_booted().await.map_err(|()| NvmeStatus::INTERNAL_ERROR)
    }

    #[must_use]
    pub fn get_state(&self) -> BootState {
        self.ssd.boot_state()
    }
}
