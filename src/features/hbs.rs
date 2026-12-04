//! Host Behavior Support (feature `hbs`): FID 16h, a 512-byte structure with which the host tells the controller
//! which optional behaviours it understands.
//!
//! | Byte | Field | Valid |
//! |------|-------|-------|
//! | 0 | ACRE, advanced command retry enable | 0, 1 |
//! | 1 | ETDAS, extended telemetry data area 4 supported | 0, 1 |
//! | 2 | LBAFEE, LBA format extension enable | 0, 1 |
//! | 4-5 | HDISNS, host disable of namespace sharing | 0, 1 (u16) |
//! | all others | reserved | not checked on Set, zero on Get |
//!
//! **Set Features** (a 512-byte data buffer is required; no data pointer or any value outside the table is Invalid Field;
//! the Save bit is Feature Not Saveable).  **Get Features** returns the structure with the data pointer (SEL 0 current,
//! SEL 1 default = all zero; SEL 3 capabilities: changeable; SEL 2 is Invalid Field because it cannot be saved); dword 0 is 0.
//! A controller reset (CC.EN 1 -> 0, NSSR, FLR) returns every field to 0: the host must say again what it understands.
//!
//! **What it changes.**  The values are validated, stored, reported and counted ([`Ssd::hbs_get`], [`Ssd::hbs_sets`]).  They
//! change nothing else: ACRE would add Command Retry Delay to failed completions, LBAFEE would let namespaces report more
//! LBA formats, ETDAS would allow a fourth telemetry data area, and none of that exists in this model.  Say so to anyone
//! who expects those effects.
//!
//! Field positions are from memory of the NVMe specification and are unverified.

use core::cell::{Cell, RefCell};

use crate::nvme::*;
use crate::system::Ssd;

pub const FID_HOST_BEHAVIOR: u8 = 0x16;
pub const HBS_LEN: usize = 512;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HostBehavior {
    pub acre: u8,
    pub etdas: u8,
    pub lbafee: u8,
    /// Host Dispersed Namespace Support (byte 3).
    pub hdisns: u8,
    /// Copy Descriptor Formats Enable (bytes 5:4): bit n enables Copy Descriptor Format n (n = 2, 3, 4); bits 1:0 unused, 15:5 reserved.
    pub cdfe: u16,
}

/// CDFE bits that may be set (formats 0 to 4; 0 and 1 are always enabled when supported, their bits are unused).
pub const CDFE_VALID: u16 = 0x1F;

impl HostBehavior {
    #[must_use]
    pub fn to_bytes(&self) -> [u8; HBS_LEN] {
        let mut b = [0u8; HBS_LEN];
        b[0] = self.acre;
        b[1] = self.etdas;
        b[2] = self.lbafee;
        b[3] = self.hdisns;
        b[4..6].copy_from_slice(&self.cdfe.to_le_bytes());
        b
    }
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<HostBehavior> {
        let h = HostBehavior { acre: b[0], etdas: b[1], lbafee: b[2], hdisns: b[3], cdfe: u16::from_le_bytes([b[4], b[5]]) };
        (h.acre <= 1 && h.etdas <= 1 && h.lbafee <= 1 && h.hdisns <= 1 && h.cdfe & !CDFE_VALID == 0).then_some(h)
    }
}

#[derive(Default, Debug)]
pub struct HbsState {
    cur: RefCell<HostBehavior>,
    sets: Cell<u32>,
}

impl HbsState {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    pub(crate) fn reset(&self) {
        *self.cur.borrow_mut() = HostBehavior::default();
    }
}

impl Ssd {
    pub(crate) async fn admin_set_hbs(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        if cmd.prp1 == 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let parsed = match self.admin_data_in_with(cmd.prp1, cmd.prp2, HBS_LEN, HostBehavior::parse).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        match parsed {
            Some(h) => {
                *self.nvme.hbs.cur.borrow_mut() = h;
                self.nvme.hbs.sets.set(self.nvme.hbs.sets.get() + 1);
                (NvmeStatus::SUCCESS, 0)
            }
            None => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    pub(crate) async fn admin_get_hbs(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let h = match (cmd.cdw10 >> 8) & 7 {
            0 => *self.nvme.hbs.cur.borrow(),
            1 => HostBehavior::default(),
            3 => return (NvmeStatus::SUCCESS, 0b100),
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        if cmd.prp1 == 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        match self.admin_data_out(cmd.prp1, cmd.prp2, &h.to_bytes()).await {
            Ok(()) => (NvmeStatus::SUCCESS, 0),
            Err(s) => (s, 0),
        }
    }

    /// The behaviours the host enabled.
    pub fn hbs_get(&self) -> HostBehavior {
        *self.nvme.hbs.cur.borrow()
    }

    /// Successful Set Features commands since power-on.
    pub fn hbs_sets(&self) -> u32 {
        self.nvme.hbs.sets.get()
    }

    #[cfg(feature = "host")]
    /// Host API: Set Features FID 16h.
    pub async fn hbs_set(&self, h: &HostBehavior) -> NvmeStatus {
        self.hbs_set_raw(&h.to_bytes()).await
    }

    #[cfg(feature = "host")]
    /// Host API: Set Features FID 16h with raw bytes (at most 512; the rest is zero).
    pub async fn hbs_set_raw(&self, bytes: &[u8]) -> NvmeStatus {
        let buf = self.host_alloc(HBS_LEN);
        let mut d = [0u8; HBS_LEN];
        d[..bytes.len().min(HBS_LEN)].copy_from_slice(&bytes[..bytes.len().min(HBS_LEN)]);
        self.host_copy_in(buf, &d);
        let c = AdminCmd { prp1: buf, ..AdminCmd::set_features(FID_HOST_BEHAVIOR, 0, false) };
        self.admin(c).await.status
    }

    #[cfg(feature = "host")]
    /// Host API: Get Features FID 16h.
    pub async fn hbs_read(&self) -> Result<HostBehavior, NvmeStatus> {
        let buf = self.host_alloc(HBS_LEN);
        let c = AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_HOST_BEHAVIOR, 0) };
        let r = self.admin(c).await;
        if !r.status.is_success() {
            return Err(r.status);
        }
        let b = self.host_copy_out(buf, HBS_LEN);
        HostBehavior::parse(&b).ok_or(NvmeStatus::INVALID_FIELD)
    }

    /// Enable Copy Descriptor Formats 2h, 3h and 4h (CDFE) in Host Behavior Support, keeping the other fields.
    ///
    /// # Errors
    /// The Set Features status.
    pub async fn hbs_enable_copy_formats(&self) -> Result<(), NvmeStatus> {
        let h = HostBehavior { cdfe: self.hbs_get().cdfe | 0x1C, ..self.hbs_get() };
        match self.hbs_set(&h).await {
            NvmeStatus::SUCCESS => Ok(()),
            e => Err(e),
        }
    }

    /// Is Copy Descriptor Format `f` enabled by the host (CDFE)?  Formats 0 and 1 need no enabling.
    #[must_use]
    pub fn hbs_copy_format_enabled(&self, f: u32) -> bool {
        f < 2 || f < 16 && self.nvme.hbs.cur.borrow().cdfe & (1 << f) != 0
    }
}
