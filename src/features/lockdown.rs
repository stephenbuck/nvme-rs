//! Lockdown (admin opcode 24h): the host prohibits or re-allows individual admin commands, Set Features
//! feature ids, Get Log Page log ids, and Management Interface commands, per interface.
//!
//! CDW10 (from memory of the spec, unverified): SCP bits 3:0 (0 admin command, 1 Set Features FID,
//! 2 MI command, 3 Get Log Page LID), PRHBT bit 4 (1 prohibit, 0 allow), IFC bits 6:5 (0 in-band admin
//! queue, 1 out-of-band MI, 2 both), OFI bits 15:8 (the opcode / FID / LID).
//!
//! Model: the Lockdown command itself can never be prohibited.  A prohibited command completes with
//! [`NvmeStatus::LOCKDOWN_PROHIBITED`] (MI: [`MIS_PROHIBITED`]) and has no effect.  The table survives a
//! controller reset and is cleared by a power cycle.

use alloc::collections::BTreeMap;
use core::cell::RefCell;

use crate::nvme::*;
use crate::system::Ssd;

pub const OP_LOCKDOWN: u8 = 0x24;
pub const SCP_ADMIN: u8 = 0;
pub const SCP_SET_FEATURES: u8 = 1;
pub const SCP_MI: u8 = 2;
pub const SCP_GET_LOG: u8 = 3;
pub const IFC_INBAND: u8 = 1;
pub const IFC_OOB: u8 = 2;
/// MI status for a prohibited MI command.
pub const MIS_PROHIBITED: u8 = 0x0F;

#[derive(Default, Debug)]
pub struct LockdownState {
    /// (scope, object) -> interface bitmask (bit0 in-band, bit1 out-of-band).
    t: RefCell<BTreeMap<(u8, u8), u8>>,
}

impl LockdownState {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    fn blocked(&self, scp: u8, ofi: u8, iface: u8) -> bool {
        self.t.borrow().get(&(scp, ofi)).is_some_and(|m| m & iface != 0)
    }
    pub fn count(&self) -> usize {
        self.t.borrow().len()
    }
    /// Entries `(scope, object, interface mask)` in order, to `f` (no copy of the table).
    pub(crate) fn for_each(&self, f: &mut dyn FnMut(u8, u8, u8)) {
        for (&(scp, ofi), &m) in self.t.borrow().iter() {
            f(scp, ofi, m);
        }
    }
}

impl Ssd {
    /// In-band check for an admin command; `Some` = prohibited.
    pub(crate) fn lockdown_admin_blocked(&self, cmd: &AdminCmd) -> bool {
        let l = &self.nvme.lockdown;
        if l.count() == 0 || cmd.opcode == OP_LOCKDOWN {
            return false;
        }
        let fid = (cmd.cdw10 & 0xFF) as u8;
        l.blocked(SCP_ADMIN, cmd.opcode, IFC_INBAND)
            || (cmd.opcode == OP_SET_FEATURES && l.blocked(SCP_SET_FEATURES, fid, IFC_INBAND))
            || (cmd.opcode == OP_GET_LOG_PAGE && l.blocked(SCP_GET_LOG, fid, IFC_INBAND))
    }

    /// Out-of-band check for an MI command opcode.
    #[cfg(feature = "mctp")]
    pub(crate) fn lockdown_mi_blocked(&self, op: u8) -> bool {
        self.nvme.lockdown.blocked(SCP_MI, op, IFC_OOB)
    }

    pub(crate) fn admin_lockdown(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let scp = (cmd.cdw10 & 0xF) as u8;
        let prhbt = cmd.cdw10 >> 4 & 1 != 0;
        let ifc = (cmd.cdw10 >> 5 & 3) as u8;
        let ofi = (cmd.cdw10 >> 8) as u8;
        if scp > SCP_GET_LOG || ifc > 2 || cmd.cdw10 >> 16 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        // in-band interface 0, OOB 1, both 2 -> mask
        let mask = match ifc {
            0 => IFC_INBAND,
            1 => IFC_OOB,
            _ => IFC_INBAND | IFC_OOB,
        };
        let mask = match scp {
            SCP_MI => mask & IFC_OOB,
            _ => mask & IFC_INBAND,
        };
        if mask == 0 {
            return (NvmeStatus::INVALID_FIELD, 0); // MI scope needs the OOB interface; the others the in-band one
        }
        if scp == SCP_ADMIN && ofi == OP_LOCKDOWN {
            return (NvmeStatus::INVALID_FIELD, 0); // cannot lock out the way back
        }
        let mut t = self.nvme.lockdown.t.borrow_mut();
        let e = t.entry((scp, ofi)).or_insert(0);
        if prhbt {
            *e |= mask;
        } else {
            *e &= !mask;
        }
        if *e == 0 {
            t.remove(&(scp, ofi));
        }
        (NvmeStatus::SUCCESS, 0)
    }

    #[cfg(feature = "host")]
    /// Host helper: issue Lockdown.  `ifc` 0 in-band, 1 out-of-band, 2 both.
    pub async fn lockdown(&self, scp: u8, prohibit: bool, ifc: u8, ofi: u8) -> AdminCqe {
        let cdw10 = u32::from(scp) | u32::from(prohibit) << 4 | u32::from(ifc) << 5 | u32::from(ofi) << 8;
        self.admin(AdminCmd { opcode: OP_LOCKDOWN, cdw10, ..Default::default() }).await
    }

    /// Number of (scope, object) entries currently prohibited on any interface.
    pub fn lockdown_entries(&self) -> usize {
        self.nvme.lockdown.count()
    }
}
