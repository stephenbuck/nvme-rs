//! Persistent features: Set Features with the Save bit (CDW10 bit 31), Get Features SEL = saved (2) and
//! SEL = supported capabilities (3).
//!
//! A saved value outlives controller resets and power cycles: it becomes the value the feature has after
//! every reset (the default is what a feature has when nothing was saved).  With a NOR flash attached the
//! saved set also goes to flash (see [`crate::nor`]); without one it is kept in controller state that
//! [`Ssd::power_cycle`] carries over, as if the drive had some other non-volatile store.
//!
//! Two mechanisms:
//! * **Structured features** (Arbitration, Power Management, Temperature Threshold, Volatile Write Cache,
//!   Interrupt Coalescing, Async Event Configuration, Software Progress Marker): the saved set is a [`FeatState`]
//!   value, see [`crate::nor::feature_saveable`].
//! * **Replayable features**: Keep Alive Timer (0Fh), Host Controlled Thermal Management (10h), Interrupt Vector
//!   Configuration (09h, one entry per vector), Write Atomicity Normal (0Ah) and the vendor features (C0h-FFh).  The
//!   Set Features command (its dwords 11 to 15) is stored after it succeeded and executed again, without the Save
//!   bit, after every reset.  A vendor feature that is no longer registered after a power cycle is skipped.
//!
//! Not saveable, as before (they need a host buffer, which does not exist at reset): Timestamp, Autonomous Power
//! State Transition, Rate Limit, Host Memory Buffer, Number of Queues, the reservation features (which have their
//! own persistence).  Saving them is answered Feature Not Saveable.
//!
//! Get Features SEL = 3 returns the capabilities in DW0: bit 0 saveable, bit 1 namespace specific (never),
//! bit 2 changeable.

use alloc::vec::Vec;
use core::cell::RefCell;

use crate::admin::*;
use crate::nvme::*;
use crate::system::Ssd;

/// FIDs whose Set Features command is stored and replayed.
pub(crate) fn replayable(fid: u8) -> bool {
    matches!(fid, crate::keepalive::FID_KATO | crate::thermal::FID_HCTM | FID_IRQ_VECTOR_CONFIG | FID_WRITE_ATOMICITY) || (fid >= crate::vendor::VENDOR_FEATURE_MIN && fid != crate::ratelimit::FID_RATE_LIMIT)
}

/// Can `fid` be saved at all?
pub(crate) fn saveable(fid: u8) -> bool {
    crate::nor::feature_saveable(fid) || replayable(fid)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct SavedCmd {
    fid: u8,
    /// What distinguishes entries of one feature (the vector of Interrupt Vector Configuration).
    key: u32,
    cdw11: u32,
    cdw12: u32,
    cdw13: u32,
    cdw14: u32,
    cdw15: u32,
}

#[derive(Debug)]
pub struct SaveState {
    cmds: RefCell<Vec<SavedCmd>>,
}

/// What survives a power cycle.
#[derive(Debug)]
pub struct SavePersist {
    cmds: Vec<SavedCmd>,
    feat: FeatState,
}

impl SaveState {
    #[must_use]
    pub fn new() -> Self {
        // reserved: the saved entries are bounded by the saveable features times the interrupt vectors, well under 64
        SaveState { cmds: RefCell::new(Vec::with_capacity(64)) }
    }
    fn key(cmd: &AdminCmd) -> u32 {
        if (cmd.cdw10 & 0xFF) as u8 == FID_IRQ_VECTOR_CONFIG {
            cmd.cdw11 & 0xFFFF
        } else {
            0
        }
    }
    fn put(&self, cmd: &AdminCmd, cdw11: u32) {
        let (fid, key) = ((cmd.cdw10 & 0xFF) as u8, Self::key(cmd));
        let e = SavedCmd { fid, key, cdw11, cdw12: cmd.cdw12, cdw13: cmd.cdw13, cdw14: cmd.cdw14, cdw15: cmd.cdw15 };
        let mut v = self.cmds.borrow_mut();
        match v.iter_mut().find(|x| x.fid == fid && x.key == key) {
            Some(x) => *x = e,
            None => v.push(e),
        }
    }
    /// The saved CDW11 of `fid` (and `key`), if any.
    pub(crate) fn value(&self, fid: u8, key: u32) -> Option<u32> {
        self.cmds.borrow().iter().find(|x| x.fid == fid && x.key == key).map(|x| x.cdw11)
    }
    pub fn len(&self) -> usize {
        self.cmds.borrow().len()
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl Default for SaveState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// Run the Set Features handler of a replayable feature (no host buffer needed).
    fn set_replayable(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let fid = (cmd.cdw10 & 0xFF) as u8;
        match fid {
            crate::keepalive::FID_KATO => self.admin_set_kato(cmd),
            crate::thermal::FID_HCTM => self.admin_set_hctm(cmd),
            FID_IRQ_VECTOR_CONFIG => self.admin_set_ivc(cmd),
            f if f >= crate::vendor::VENDOR_FEATURE_MIN => self.vendor_set_feature(cmd),
            _ => self.set_feature_value(cmd),
        }
    }

    /// Set Features with the Save bit for a replayable feature: apply, then remember.
    pub(crate) fn admin_set_saved(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let mut c = *cmd;
        c.cdw10 &= 0x7FFF_FFFF;
        let r = self.set_replayable(&c);
        if r.0.is_success() {
            let mut v = c.cdw11;
            if (c.cdw10 & 0xFF) as u8 == crate::keepalive::FID_KATO {
                v = self.nvme.ka.kato_ms(); // the value after rounding
            }
            self.nvme.sf.put(&c, v);
        }
        r
    }

    /// After a reset: saved structured features are the current ones, saved commands run again.
    pub(crate) fn replay_saved_features(&self) {
        let cmds: Vec<SavedCmd> = self.nvme.sf.cmds.borrow().clone();
        for s in cmds {
            let c = AdminCmd { opcode: OP_SET_FEATURES, cdw10: u32::from(s.fid), cdw11: s.cdw11, cdw12: s.cdw12, cdw13: s.cdw13, cdw14: s.cdw14, cdw15: s.cdw15, ..Default::default() };
            let _ = self.set_replayable(&c); // a vendor feature that is gone is skipped
        }
    }

    pub(crate) fn save_into_persist(&self) -> SavePersist {
        SavePersist { cmds: self.nvme.sf.cmds.borrow().clone(), feat: self.nor.saved() }
    }

    pub(crate) fn save_restore(&self, p: SavePersist) {
        *self.nvme.sf.cmds.borrow_mut() = p.cmds;
        self.nor.set_saved(p.feat);
        crate::nor::apply_saved(&mut self.nvme.features.borrow_mut(), &p.feat);
        self.replay_saved_features();
    }

    /// Number of replayable features with a saved value.
    pub fn saved_feature_count(&self) -> usize {
        self.nvme.sf.len()
    }
}
