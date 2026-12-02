//! Error handling features: **03h LBA Range Type**, **05h Error Recovery** (TLER, DULBE) and **12h Read Recovery Level**.
//!
//! Layouts, bit positions and status codes are from memory of the NVMe specification and are unverified.
//!
//! ## 05h Error Recovery (namespace specific)
//! CDW11 bits 15:0 = TLER (time limited error recovery, 100 ms units, 0 = no limit), bit 16 = DULBE (Deallocated or
//! Unwritten Logical Block Error Enable), the rest reserved (Invalid Field).  NSID = an attached NVM namespace, or
//! FFFFFFFFh on Set (every namespace, also ones created later keep the default).  Get returns the value in dword 0 (SEL 0
//! current, 1 and 2 default = 0, 3 capabilities: namespace specific + changeable; the feature is not saveable).
//! * **DULBE = 1**: a Read that touches an LBA that is deallocated or was never written completes with *Deallocated or
//!   Unwritten Logical Block* (media error 87h); no data is sent for those blocks.  Identify Namespace NSFEAT bit 2 says so.
//!   With DULBE = 0 such blocks read as zeros (DLFEAT).
//! * **TLER**: a Read whose block cannot be recovered (uncorrectable ECC) spends the recovery time before it fails: at most
//!   `RRL * RECOVERY_STEP_NS`, and at most `TLER * 100 ms` when TLER is not 0.  Write Uncorrectable blocks fail at once.
//!
//! ## 12h Read Recovery Level (NVM Set specific; this controller has one implicit set, so 0 and 1 are accepted)
//! CDW11 bits 15:0 = NVM Set Identifier, CDW12 bits 3:0 = RRL (0 = fastest, give up at once; 15 = most recovery, the
//! default).  Get returns the level in dword 0 (CDW11 = the set).  Identify Controller CTRATT bit 3 advertises it.  The level
//! sets how long a read spends recovering an uncorrectable block (see TLER) and nothing else.
//!
//! ## 03h LBA Range Type (namespace specific)
//! Set: CDW11 bits 5:0 = NUM (ranges - 1), a 4 KiB data page of 64-byte entries: type (1 filesystem, 2 RAID, 3 cache, 4 page
//! / swap), attributes (bit 0 overwriteable, bit 1 hidden, the rest must be 0), 14 reserved, `u64` SLBA, `u64` NLB, 16-byte
//! GUID, 16 reserved.  Ranges must be inside the namespace and must not overlap.  Get returns NUM in dword 0 and the entries;
//! with nothing set it is one range: the whole namespace, type 1, overwriteable.  The ranges are advisory (nothing enforces
//! them) and go away with the namespace and at a controller reset.

use core::cell::{Cell, RefCell};

use crate::ns::NS_SLOTS;
use crate::nvme::*;
use crate::system::Ssd;

pub const FID_LBA_RANGE_TYPE: u8 = 0x03;
pub const FID_ERROR_RECOVERY: u8 = 0x05;
pub const FID_READ_RECOVERY_LEVEL: u8 = 0x12;
pub const RRL_MAX: u8 = 15;
/// Recovery time one Read Recovery Level step adds to a read that cannot be recovered.
pub const RECOVERY_STEP_NS: u64 = crate::config::model(100_000_000);
pub const MAX_RANGE_ENTRIES: usize = 64;
const TLER_UNIT_NS: u64 = 100_000_000;
const ENTRY_LEN: usize = 64;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LbaRangeEntry {
    pub typ: u8,
    pub attr: u8,
    pub slba: u64,
    pub nlb: u64,
    pub guid: [u8; 16],
}

#[derive(Clone, Copy)]
struct RangeSet {
    n: u8,
    e: [LbaRangeEntry; MAX_RANGE_ENTRIES],
}

impl Default for RangeSet {
    fn default() -> Self {
        RangeSet { n: 0, e: [LbaRangeEntry::default(); MAX_RANGE_ENTRIES] }
    }
}

pub struct ErrRecState {
    tler: Cell<[u16; NS_SLOTS]>,
    dulbe: Cell<u8>,
    rrl: Cell<u8>,
    ranges: RefCell<[RangeSet; NS_SLOTS]>,
}

impl ErrRecState {
    pub fn new() -> Self {
        ErrRecState { tler: Cell::new([0; NS_SLOTS]), dulbe: Cell::new(0), rrl: Cell::new(RRL_MAX), ranges: RefCell::new([RangeSet::default(); NS_SLOTS]) }
    }
    /// Controller reset: every value returns to its default.
    pub(crate) fn reset(&self) {
        self.tler.set([0; NS_SLOTS]);
        self.dulbe.set(0);
        self.rrl.set(RRL_MAX);
        *self.ranges.borrow_mut() = [RangeSet::default(); NS_SLOTS];
    }
    /// The namespace is gone.
    pub(crate) fn forget_ns(&self, nsid: u32) {
        if let Some(k) = crate::ns::ns_slot(nsid) {
            let mut t = self.tler.get();
            t[k] = 0;
            self.tler.set(t);
            self.dulbe.set(self.dulbe.get() & !(1 << k));
            self.ranges.borrow_mut()[k].n = 0;
        }
    }
    pub(crate) fn dulbe(&self, nsid: u32) -> bool {
        crate::ns::ns_slot(nsid).is_some_and(|k| self.dulbe.get() & (1 << k) != 0)
    }
    pub(crate) fn tler(&self, nsid: u32) -> u16 {
        crate::ns::ns_slot(nsid).map_or(0, |k| self.tler.get()[k])
    }
    /// Time a read of namespace `nsid` spends trying to recover a block before it gives up.
    pub(crate) fn recovery_ns(&self, nsid: u32) -> u64 {
        let t = self.rrl.get() as u64 * RECOVERY_STEP_NS;
        match self.tler(nsid) {
            0 => t,
            l => t.min(l as u64 * TLER_UNIT_NS),
        }
    }
    pub fn rrl(&self) -> u8 {
        self.rrl.get()
    }
}

impl Default for ErrRecState {
    fn default() -> Self {
        Self::new()
    }
}

fn caps(sel: u32) -> Option<(bool, u32)> {
    // (is capabilities query, dword 0)
    match sel {
        0..=2 => Some((false, 0)),
        3 => Some((true, 0b110)), // namespace specific, changeable; not saveable
        _ => None,
    }
}

impl Ssd {
    fn errrec_ns(&self, nsid: u32) -> Result<usize, NvmeStatus> {
        if nsid == 0 || nsid == NSID_ALL {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let k = crate::ns::ns_slot(nsid).ok_or(NvmeStatus::INVALID_NAMESPACE)?;
        self.ns_io(nsid).ok_or(NvmeStatus::INVALID_NAMESPACE)?;
        Ok(k)
    }

    // ---- 05h --------------------------------------------------------------------------------------------------

    pub(crate) fn admin_set_error_recovery(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let v = cmd.cdw11;
        if v >> 17 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let (tler, dulbe) = ((v & 0xFFFF) as u16, v >> 16 & 1 != 0);
        let e = &self.nvme.err;
        let mut apply = |k: usize| {
            let mut t = e.tler.get();
            t[k] = tler;
            e.tler.set(t);
            let m = e.dulbe.get() & !(1 << k);
            e.dulbe.set(m | (dulbe as u8) << k);
        };
        if cmd.nsid == NSID_ALL {
            (0..NS_SLOTS).for_each(&mut apply);
        } else {
            match self.errrec_ns(cmd.nsid) {
                Ok(k) => apply(k),
                Err(s) => return (s, 0),
            }
        }
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) fn admin_get_error_recovery(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let Some((is_caps, dw0)) = caps((cmd.cdw10 >> 8) & 7) else { return (NvmeStatus::INVALID_FIELD, 0) };
        let sel = (cmd.cdw10 >> 8) & 7;
        let k = match self.errrec_ns(cmd.nsid) {
            Ok(k) => k,
            Err(s) => return (s, 0),
        };
        if is_caps {
            return (NvmeStatus::SUCCESS, dw0);
        }
        if sel != 0 {
            return (NvmeStatus::SUCCESS, 0);
        }
        let e = &self.nvme.err;
        (NvmeStatus::SUCCESS, e.tler.get()[k] as u32 | ((e.dulbe.get() >> k & 1) as u32) << 16)
    }

    // ---- 12h --------------------------------------------------------------------------------------------------

    pub(crate) fn admin_set_read_recovery(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        if cmd.cdw11 >> 16 != 0 || cmd.cdw11 > 1 || cmd.cdw12 >> 4 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0); // NVM set 0 / 1 only, level 0..=15, reserved bits clear
        }
        self.nvme.err.rrl.set(cmd.cdw12 as u8);
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) fn admin_get_read_recovery(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let Some((is_caps, dw0)) = caps((cmd.cdw10 >> 8) & 7) else { return (NvmeStatus::INVALID_FIELD, 0) };
        if cmd.cdw11 > 1 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let sel = (cmd.cdw10 >> 8) & 7;
        let level = |s: u32| if s == 0 { self.nvme.err.rrl.get() } else { RRL_MAX };
        if is_caps {
            return (NvmeStatus::SUCCESS, dw0 & !0b10); // changeable, not namespace specific
        }
        (NvmeStatus::SUCCESS, level(sel) as u32)
    }

    // ---- 03h --------------------------------------------------------------------------------------------------

    pub(crate) async fn admin_set_lba_range_type(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let k = match self.errrec_ns(cmd.nsid) {
            Ok(k) => k,
            Err(s) => return (s, 0),
        };
        if cmd.cdw11 >> 6 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let n = (cmd.cdw11 & 0x3F) as usize + 1;
        let nsze = self.ns_io(cmd.nsid).map_or(0, |e| e.nsze);
        let parsed = self
            .admin_data_in_with(cmd.prp1, cmd.prp2, n * ENTRY_LEN, |d| {
                let mut set = RangeSet::default();
                for i in 0..n {
                    let b = &d[i * ENTRY_LEN..(i + 1) * ENTRY_LEN];
                    let e = LbaRangeEntry { typ: b[0], attr: b[1], slba: get_u64(b, 16), nlb: get_u64(b, 24), guid: crate::util::bytes::get_array(b, 32) };
                    let end = e.slba.checked_add(e.nlb)?;
                    if !(1..=4).contains(&e.typ) || e.attr & !3 != 0 || e.nlb == 0 || end > nsze {
                        return None;
                    }
                    if set.e[..i].iter().any(|o| e.slba < o.slba + o.nlb && o.slba < end) {
                        return None; // ranges overlap
                    }
                    set.e[i] = e;
                }
                set.n = n as u8;
                Some(set)
            })
            .await;
        match parsed {
            Ok(Some(set)) => {
                self.nvme.err.ranges.borrow_mut()[k] = set;
                (NvmeStatus::SUCCESS, 0)
            }
            Ok(None) => (NvmeStatus::INVALID_FIELD, 0),
            Err(s) => (s, 0),
        }
    }

    pub(crate) async fn admin_get_lba_range_type(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let sel = (cmd.cdw10 >> 8) & 7;
        let Some((is_caps, dw0)) = caps(sel) else { return (NvmeStatus::INVALID_FIELD, 0) };
        let k = match self.errrec_ns(cmd.nsid) {
            Ok(k) => k,
            Err(s) => return (s, 0),
        };
        if is_caps {
            return (NvmeStatus::SUCCESS, dw0);
        }
        let nsze = self.ns_io(cmd.nsid).map_or(0, |e| e.nsze);
        let set = if sel == 0 { self.nvme.err.ranges.borrow()[k] } else { RangeSet::default() };
        let mut dflt = None;
        let (n, entries): (usize, &[LbaRangeEntry]) = if set.n == 0 {
            // the default: one filesystem range over the whole namespace
            static_default(nsze, &mut dflt)
        } else {
            (set.n as usize, &set.e[..set.n as usize])
        };
        let r = self
            .admin_page_out(cmd.prp1, cmd.prp2, |w| {
                for e in entries {
                    let mut b = [0u8; ENTRY_LEN];
                    b[0] = e.typ;
                    b[1] = e.attr;
                    b[16..24].copy_from_slice(&e.slba.to_le_bytes());
                    b[24..32].copy_from_slice(&e.nlb.to_le_bytes());
                    b[32..48].copy_from_slice(&e.guid);
                    w.bytes(&b);
                }
                Ok(())
            })
            .await;
        match r {
            Ok(()) => (NvmeStatus::SUCCESS, n as u32 - 1),
            Err(s) => (s, 0),
        }
    }

    // ---- host side ----------------------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    pub async fn set_error_recovery(&self, nsid: u32, tler: u16, dulbe: bool) -> NvmeStatus {
        let cmd = AdminCmd { nsid, ..AdminCmd::set_features(FID_ERROR_RECOVERY, tler as u32 | (dulbe as u32) << 16, false) };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    /// (TLER, DULBE) of a namespace.
    pub async fn get_error_recovery(&self, nsid: u32) -> Result<(u16, bool), NvmeStatus> {
        let c = self.admin(AdminCmd { nsid, ..AdminCmd::get_features(FID_ERROR_RECOVERY, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok((c.dw0 as u16, c.dw0 >> 16 & 1 != 0))
    }

    #[cfg(feature = "host")]
    pub async fn set_read_recovery_level(&self, nvm_set: u16, level: u8) -> NvmeStatus {
        let cmd = AdminCmd { cdw12: level as u32, ..AdminCmd::set_features(FID_READ_RECOVERY_LEVEL, nvm_set as u32, false) };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_read_recovery_level(&self, nvm_set: u16) -> Result<u8, NvmeStatus> {
        let c = self.admin(AdminCmd { cdw11: nvm_set as u32, ..AdminCmd::get_features(FID_READ_RECOVERY_LEVEL, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(c.dw0 as u8)
    }

    #[cfg(feature = "host")]
    pub async fn set_lba_range_type(&self, nsid: u32, ranges: &[LbaRangeEntry]) -> NvmeStatus {
        let buf = self.admin_buf();
        let mut d = alloc::vec![0u8; ranges.len().max(1) * ENTRY_LEN];
        for (i, e) in ranges.iter().enumerate() {
            let b = &mut d[i * ENTRY_LEN..(i + 1) * ENTRY_LEN];
            b[0] = e.typ;
            b[1] = e.attr;
            b[16..24].copy_from_slice(&e.slba.to_le_bytes());
            b[24..32].copy_from_slice(&e.nlb.to_le_bytes());
            b[32..48].copy_from_slice(&e.guid);
        }
        self.host_copy_in(buf, &d);
        let cmd = AdminCmd { nsid, prp1: buf, ..AdminCmd::set_features(FID_LBA_RANGE_TYPE, ranges.len().saturating_sub(1) as u32, false) };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_lba_range_type(&self, nsid: u32) -> Result<Vec<LbaRangeEntry>, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, 4096, 0);
        let c = self.admin(AdminCmd { nsid, prp1: buf, ..AdminCmd::get_features(FID_LBA_RANGE_TYPE, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let d = self.host_copy_out(buf, 4096);
        Ok((0..=(c.dw0 as usize & 0x3F))
            .map(|i| {
                let b = &d[i * ENTRY_LEN..(i + 1) * ENTRY_LEN];
                LbaRangeEntry { typ: b[0], attr: b[1], slba: get_u64(b, 16), nlb: get_u64(b, 24), guid: crate::util::bytes::get_array(b, 32) }
            })
            .collect())
    }
}

/// The range reported when none was set: the whole namespace.  (`slot` keeps the entry alive for the caller.)
fn static_default(nsze: u64, slot: &mut Option<[LbaRangeEntry; 1]>) -> (usize, &[LbaRangeEntry]) {
    let s = slot.insert([LbaRangeEntry { typ: 1, attr: 1, slba: 0, nlb: nsze, guid: [0; 16] }]);
    (1, &s[..])
}

#[cfg_attr(not(feature = "host"), allow(unused_imports))]
use alloc::vec::Vec;
