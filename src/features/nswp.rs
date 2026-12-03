//! Namespace Write Protection (feature `nswp`): FID 84h, a per-namespace write protect state.
//!
//! **Set Features FID 84h** (NSID of an existing namespace, CDW11 bits 2:0 = write protection state, WPS):
//!
//! | WPS | state | survives |
//! |-----|-------|----------|
//! | 0 | No Write Protect | - |
//! | 1 | Write Protect | controller reset, power cycle |
//! | 2 | Write Protect Until Power Cycle | controller reset; a power cycle returns to 0 |
//! | 3 | Permanent Write Protect | everything; it can never be changed again |
//!
//! Other WPS values and NSID FFFFFFFFh / a missing namespace are refused (Invalid Field / Invalid Namespace).  Changing a
//! namespace that is in Permanent Write Protect to any other state fails with Namespace Write Protected (generic status
//! 20h); setting it to 3 again succeeds.  Get Features returns the state in dword 0 (SEL 0 current, SEL 1 default 0,
//! SEL 2 the same as current, because the state is non-volatile by nature; SEL 3 capabilities: namespace specific,
//! changeable).  The Save bit is accepted and changes nothing.
//!
//! **Effect.**  Write, Write Zeroes, Write Uncorrectable, Dataset Management, Copy, Zone Append, Zone Management Send and
//! the Key Value Store / Delete commands to a protected namespace complete with Namespace Write Protected, before any
//! media is touched; reads, Flush, Compare and Verify are unaffected.  Format NVM and Namespace Management delete of a
//! protected namespace are refused the same way.  Identify Namespace reports NSATTR bit 0 (write protected) and
//! Identify Controller reports NWPC = 7 (all three states supported).
//!
//! Field positions, the status code and the Permanent rule are from memory of the NVMe specification and are unverified.

use alloc::collections::BTreeMap;
use core::cell::{Cell, RefCell};

use crate::nvme::*;
use crate::system::Ssd;
use crate::types::*;

pub const FID_NS_WRITE_PROTECT: u8 = 0x84;
pub const WP_NONE: u8 = 0;
pub const WP_PROTECT: u8 = 1;
pub const WP_UNTIL_POWER_CYCLE: u8 = 2;
pub const WP_PERMANENT: u8 = 3;
/// Identify Controller NWPC: all three protected states are supported.
pub const NWPC_VALUE: u8 = 0b111;

#[derive(Default, Debug)]
pub struct NswpState {
    ns: RefCell<BTreeMap<u32, u8>>,
    denied: Cell<u64>,
}

/// What a power cycle keeps: Write Protect and Permanent Write Protect.
#[derive(Debug)]
pub struct NswpPersist(BTreeMap<u32, u8>);

impl NswpState {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    pub(crate) fn get(&self, nsid: u32) -> u8 {
        self.ns.borrow().get(&nsid).copied().unwrap_or(0)
    }
    fn set(&self, nsid: u32, wps: u8) {
        if wps == 0 {
            self.ns.borrow_mut().remove(&nsid);
        } else {
            self.ns.borrow_mut().insert(nsid, wps);
        }
    }
    pub(crate) fn forget(&self, nsid: u32) {
        self.ns.borrow_mut().remove(&nsid);
    }
    pub(crate) fn persist(&self) -> NswpPersist {
        NswpPersist(self.ns.borrow().iter().filter(|(_, &w)| w != WP_UNTIL_POWER_CYCLE).map(|(&n, &w)| (n, w)).collect())
    }
    pub(crate) fn restore(&self, p: NswpPersist) {
        *self.ns.borrow_mut() = p.0;
    }
}

impl Ssd {
    /// Is a write-type command to this namespace refused?  (Called by the I/O path.)
    pub(crate) fn nswp_denies(&self, sqe: &Sqe) -> bool {
        let write = matches!(sqe.op, Op::Write | Op::Trim | Op::Dsm | Op::WriteZeroes | Op::WriteUncorrectable | Op::Copy | Op::ZoneAppend | Op::ZoneSend | Op::KvStore | Op::KvDelete);
        let hit = write && self.nvme.nswp.get(sqe.nsid) != 0;
        if hit {
            self.nvme.nswp.denied.set(self.nvme.nswp.denied.get() + 1);
        }
        hit
    }

    /// Is this namespace (or, for FFFFFFFFh, any namespace) write protected?  Used by Format NVM and namespace delete.
    pub(crate) fn nswp_blocks_admin(&self, nsid: u32) -> bool {
        if nsid == NSID_ALL {
            self.nvme.nswp.ns.borrow().values().any(|&w| w != 0)
        } else {
            self.nvme.nswp.get(nsid) != 0
        }
    }

    pub(crate) fn admin_set_nswp(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.nsid == NSID_ALL || cmd.nsid == 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if self.ns_active_csi(cmd.nsid).is_none() {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        let wps = (cmd.cdw11 & 7) as u8;
        if wps > WP_PERMANENT {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let cur = self.nvme.nswp.get(cmd.nsid);
        if cur == WP_PERMANENT && wps != WP_PERMANENT {
            return (NvmeStatus::NAMESPACE_WRITE_PROTECTED, 0);
        }
        self.nvme.nswp.set(cmd.nsid, wps);
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) fn admin_get_nswp(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.nsid == NSID_ALL || cmd.nsid == 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if self.ns_active_csi(cmd.nsid).is_none() {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        match (cmd.cdw10 >> 8) & 7 {
            0 | 2 => (NvmeStatus::SUCCESS, u32::from(self.nvme.nswp.get(cmd.nsid))),
            1 => (NvmeStatus::SUCCESS, 0),
            3 => (NvmeStatus::SUCCESS, 0b110), // namespace specific, changeable
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    #[cfg(feature = "host")]
    /// Host API: set the write protection state of `nsid`.
    pub async fn ns_set_write_protect(&self, nsid: u32, wps: u8) -> NvmeStatus {
        let mut c = AdminCmd::set_features(FID_NS_WRITE_PROTECT, u32::from(wps), false);
        c.nsid = nsid;
        self.admin(c).await.status
    }

    #[cfg(feature = "host")]
    /// Host API: the write protection state of `nsid` (Get Features).
    pub async fn ns_get_write_protect(&self, nsid: u32) -> Result<u8, NvmeStatus> {
        let mut c = AdminCmd::get_features(FID_NS_WRITE_PROTECT, 0);
        c.nsid = nsid;
        let r = self.admin(c).await;
        if r.status.is_success() {
            Ok(r.dw0 as u8)
        } else {
            Err(r.status)
        }
    }

    /// Commands refused because the namespace was write protected.
    pub fn nswp_denied(&self) -> u64 {
        self.nvme.nswp.denied.get()
    }
}
