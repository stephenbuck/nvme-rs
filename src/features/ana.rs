//! Asymmetric Namespace Access (ANA): which controller is the best path to a shared namespace.
//!
//! **Model.**  The subsystem has `ANA_GROUPS` (4) ANA groups, ids 1 to 4.  Every namespace belongs to one group, chosen when it is created
//! (Namespace Management, ANAGRPID at bytes 95:92 of the create data; 0 means group 1) and fixed afterwards; the fixed namespaces (compute,
//! local memory, key-value, zoned) are in group 1.  Every controller has its own **state** for every group: optimized (1), non-optimized (2),
//! inaccessible (3), persistent loss (4) or change (0Fh).  States start at optimized and are set by [`Ssd::ana_set_state`] (any controller's
//! state can be set from any handle: it stands for the target's own decision, and for a management controller) and by the shell command `ana`.
//!
//! **I/O gating.**  A command to a namespace whose group is inaccessible / persistent loss / change on the receiving controller fails with a path
//! status (SCT 3: 02h, 01h, 03h), without a retry bar (DNR = 0), so a multipath host tries another controller.  Optimized and non-optimized
//! both serve I/O.  Admin commands are not gated.
//!
//! **Log page 0Ch** lists, for the asking controller, the groups that have namespaces it can see: group id, namespace count, the group's change
//! count, its state, and the NSIDs (not with RGO, Retrieve Group Only).  The header has the subsystem's change count.  Any state change or change
//! of a group's membership bumps the counts and raises the **ANA Change** event (type 3 notice, log 0Ch) on the controller concerned, when the
//! host enabled it (Async Event Configuration bit 11).  Reading the log re-arms the event.
//!
//! **Reachability logs (1Ah, 1Bh; 2.1+).**  A *reachability group* is a set of namespaces that are reachable together; here a group is an ANA group
//! (same ids, same members, same change counts), so the **Reachability Group log** lists the non-empty groups with their NSIDs.  The
//! **Reachability Association log** lists the associations: sets of groups reachable through one path.  This controller reaches every group,
//! so it has one association (id 1) holding all the groups it lists, whose state byte is 1 while at least one group is optimized or
//! non-optimized here and 2 when none is.  Both start with the subsystem's change count (the ANA count: a membership or state change moves it).
//! Descriptor layouts are my reading of the specification, from memory, and unverified.  Not modelled: reachability that is decided by
//! fabrics discovery, and the reachability events.
//!
//! **Identify**: CMIC bit 3, OAES bit 11, ANACAP (byte 343), ANAGRPMAX (347:344), NANAGRPID (351:348) of the controller; ANAGRPID of a namespace.
//!
//! **Persistence**: the group of each namespace, every controller's state of every group and the change counts survive `power_cycle` (in memory)
//! and, with NOR attached, a restart on the same flash: they are one record (`KEY_ANA`), flushed with the namespace table, soon after a state
//! change and at a clean shutdown (a state set through a controller that has no NOR waits for the NOR controller's next flush).  A state that was
//! set by hand therefore stays set.  **Not modelled**: automatic state changes (a controller that goes away does not turn
//! anyone's paths inaccessible), dispersed namespaces, group ids that change, Transition timing.  **All layouts and constants are from memory
//! of the NVMe specification and are unverified** (libnvme confirms the log page id, the state values and CMIC bit 3 / OAES bit 11).

use alloc::vec::Vec;
use core::cell::Cell;

use crate::nvme::*;
use crate::subsystem::MAX_CONTROLLERS;
use crate::system::Ssd;
use crate::types::Sqe;

pub const ANA_GROUPS: usize = 4;
pub const ANA_OPTIMIZED: u8 = 1;
pub const ANA_NON_OPTIMIZED: u8 = 2;
pub const ANA_INACCESSIBLE: u8 = 3;
pub const ANA_PERSISTENT_LOSS: u8 = 4;
pub const ANA_CHANGE: u8 = 0x0F;
pub const LID_ANA: u8 = 0x0C;
/// Reachability Group and Reachability Association logs (2.1+).
pub const LID_REACH_GROUP: u8 = 0x1A;
pub const LID_REACH_ASSOC: u8 = 0x1B;
/// Async Event Configuration bit 11, and the notice information value.
pub const AEC_ANA_NOTICE: u32 = 1 << 11;
pub const AEI_NOTICE_ANA_CHANGE: u8 = 3;
/// NSIDs the group table covers (the ones above are in group 1).
const NSIDS: usize = 32;

pub struct AnaState {
    state: [[Cell<u8>; ANA_GROUPS]; MAX_CONTROLLERS],
    gchange: [Cell<u64>; ANA_GROUPS],
    change: Cell<u64>,
    grp: [Cell<u8>; NSIDS],
    /// A change another controller made is waiting to be raised here (`sub_task`).
    pub(crate) due: [Cell<bool>; MAX_CONTROLLERS],
}

impl AnaState {
    pub fn new() -> Self {
        AnaState {
            state: core::array::from_fn(|_| core::array::from_fn(|_| Cell::new(ANA_OPTIMIZED))),
            gchange: core::array::from_fn(|_| Cell::new(0)),
            change: Cell::new(0),
            grp: core::array::from_fn(|_| Cell::new(1)),
            due: core::array::from_fn(|_| Cell::new(false)),
        }
    }

    /// Group of `nsid` (1 for the ones outside the table).
    pub fn group_of(&self, nsid: u32) -> u32 {
        self.grp.get(nsid as usize).map_or(1, |c| c.get() as u32)
    }

    pub(crate) fn set_group(&self, nsid: u32, g: u32) {
        if let Some(c) = self.grp.get(nsid as usize) {
            c.set(g as u8);
        }
    }

    /// State of group `g` (1-based) on controller slot `ix`.
    pub fn state(&self, ix: usize, g: u32) -> u8 {
        self.state[ix][g as usize - 1].get()
    }

    fn bump(&self, g: u32) {
        self.gchange[g as usize - 1].set(self.gchange[g as usize - 1].get() + 1);
        self.change.set(self.change.get() + 1);
    }

    /// What survives a power cycle (and goes to the NOR): the group of every namespace, every controller's state of every group, and the change counts.
    pub(crate) fn persist(&self) -> AnaPersist {
        AnaPersist {
            grp: core::array::from_fn(|i| self.grp[i].get()),
            state: core::array::from_fn(|c| core::array::from_fn(|g| self.state[c][g].get())),
            gchange: core::array::from_fn(|i| self.gchange[i].get()),
            change: self.change.get(),
        }
    }

    pub(crate) fn restore(&self, p: AnaPersist) {
        for (c, v) in self.grp.iter().zip(p.grp) {
            c.set(v);
        }
        for (row, vals) in self.state.iter().zip(p.state) {
            for (c, v) in row.iter().zip(vals) {
                c.set(v);
            }
        }
        for (c, v) in self.gchange.iter().zip(p.gchange) {
            c.set(v);
        }
        self.change.set(p.change);
    }
}

/// The durable part of [`AnaState`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct AnaPersist {
    grp: [u8; NSIDS],
    state: [[u8; ANA_GROUPS]; MAX_CONTROLLERS],
    gchange: [u64; ANA_GROUPS],
    change: u64,
}

impl AnaPersist {
    /// Bytes of the NOR record: format 1, the groups, the states, the group change counts, the total change count.
    pub(crate) const LEN: usize = 1 + NSIDS + MAX_CONTROLLERS * ANA_GROUPS + 8 * ANA_GROUPS + 8;

    pub(crate) fn write_to(&self, out: &mut [u8]) -> usize {
        out[0] = 1;
        let mut o = 1;
        out[o..o + NSIDS].copy_from_slice(&self.grp);
        o += NSIDS;
        for row in &self.state {
            out[o..o + ANA_GROUPS].copy_from_slice(row);
            o += ANA_GROUPS;
        }
        for g in &self.gchange {
            out[o..o + 8].copy_from_slice(&g.to_le_bytes());
            o += 8;
        }
        out[o..o + 8].copy_from_slice(&self.change.to_le_bytes());
        Self::LEN
    }

    /// `None` for a record of another length or format, or one with a group or a state no controller could have set.
    pub(crate) fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() != Self::LEN || b[0] != 1 {
            return None;
        }
        let mut o = 1;
        let grp: [u8; NSIDS] = b[o..o + NSIDS].try_into().ok()?;
        o += NSIDS;
        let mut state = [[0u8; ANA_GROUPS]; MAX_CONTROLLERS];
        for row in state.iter_mut() {
            row.copy_from_slice(&b[o..o + ANA_GROUPS]);
            o += ANA_GROUPS;
        }
        let mut gchange = [0u64; ANA_GROUPS];
        for g in gchange.iter_mut() {
            *g = u64::from_le_bytes(b[o..o + 8].try_into().ok()?);
            o += 8;
        }
        let change = u64::from_le_bytes(b[o..o + 8].try_into().ok()?);
        let ok_state = |s: u8| matches!(s, ANA_OPTIMIZED | ANA_NON_OPTIMIZED | ANA_INACCESSIBLE | ANA_PERSISTENT_LOSS | ANA_CHANGE);
        if !grp.iter().all(|&g| (1..=ANA_GROUPS as u8).contains(&g)) || !state.iter().flatten().all(|&s| ok_state(s)) {
            return None;
        }
        Some(AnaPersist { grp, state, gchange, change })
    }
}

impl Default for AnaState {
    fn default() -> Self {
        Self::new()
    }
}

/// One group of the ANA log.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AnaGroup {
    pub id: u32,
    pub state: u8,
    pub change_count: u64,
    /// Empty when the log was read with RGO.
    pub nsids: Vec<u32>,
    pub nnsids: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AnaLog {
    pub change_count: u64,
    pub groups: Vec<AnaGroup>,
}

impl Ssd {
    /// The path status the ANA state of this controller gives a command, if it bars it.
    pub(crate) fn ana_denies(&self, sqe: &Sqe) -> Option<NvmeStatus> {
        if sqe.nsid == 0 || sqe.nsid == NSID_ALL {
            return None;
        }
        let a = &self.sub.ana;
        match a.state(self.cix, a.group_of(sqe.nsid)) {
            ANA_INACCESSIBLE => Some(NvmeStatus::ANA_INACCESSIBLE),
            ANA_PERSISTENT_LOSS => Some(NvmeStatus::ANA_PERSISTENT_LOSS),
            ANA_CHANGE => Some(NvmeStatus::ANA_TRANSITION),
            _ => None,
        }
    }

    /// Group of namespace `nsid`.
    pub fn ana_group_of(&self, nsid: u32) -> u32 {
        self.sub.ana.group_of(nsid)
    }

    /// State of ANA group `group` on the controller `cntlid` (`None` if there is no such controller or group).
    pub fn ana_state(&self, cntlid: u16, group: u32) -> Option<u8> {
        let ix = crate::subsystem::cntlid_index(cntlid).filter(|&i| self.sub.present(i))?;
        (1..=ANA_GROUPS as u32).contains(&group).then(|| self.sub.ana.state(ix, group))
    }

    /// Set the state of group `group` on controller `cntlid`.  A change bumps the counts and raises the ANA Change event on that controller.
    pub fn ana_set_state(&self, cntlid: u16, group: u32, state: u8) -> Result<(), NvmeStatus> {
        let ix = crate::subsystem::cntlid_index(cntlid).filter(|&i| self.sub.present(i)).ok_or(NvmeStatus::INVALID_CONTROLLER_ID)?;
        if !(1..=ANA_GROUPS as u32).contains(&group) || !matches!(state, ANA_OPTIMIZED | ANA_NON_OPTIMIZED | ANA_INACCESSIBLE | ANA_PERSISTENT_LOSS | ANA_CHANGE) {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let a = &self.sub.ana;
        if a.state[ix][group as usize - 1].replace(state) != state {
            a.bump(group);
            self.ana_notify(ix);
            self.nor_touch(crate::config::NOR_SOON_NS);
        }
        Ok(())
    }

    /// Namespace `nsid` joined or left its group: the group's change count moves and every controller is told.
    pub(crate) fn ana_membership_changed(&self, nsid: u32) {
        self.sub.ana.bump(self.sub.ana.group_of(nsid));
        self.nor_touch(crate::config::NOR_SOON_NS);
        for ix in (0..MAX_CONTROLLERS).filter(|&i| self.sub.present(i)) {
            self.ana_notify(ix);
        }
    }

    /// Raise the ANA Change event on controller slot `ix` (here at once, elsewhere by its `sub_task`).
    fn ana_notify(&self, ix: usize) {
        if ix == self.cix {
            self.ana_raise();
        } else {
            self.sub.ana.due[ix].set(true);
            self.sub.kick[ix].signal(());
        }
    }

    pub(crate) fn ana_raise(&self) {
        if self.nvme.features.borrow().async_event_config & AEC_ANA_NOTICE != 0 {
            self.raise_event(AET_NOTICE, AEI_NOTICE_ANA_CHANGE, LID_ANA);
        }
    }

    /// Identify Controller fields.
    pub(crate) fn ana_patch_identify_controller(&self, b: &mut [u8]) {
        b[76] |= 1 << 3; // CMIC: ANA reporting
        b[93] |= 1 << 3; // OAES bit 11: ANA change notices
        b[343] = 0x1F | 1 << 6; // ANACAP: the five states, and a namespace's group id never changes
        put_u32(b, 344, ANA_GROUPS as u32); // ANAGRPMAX
        put_u32(b, 348, ANA_GROUPS as u32); // NANAGRPID
    }

    /// Log page 0Ch for this controller into the zeroed page `o`; returns its length.
    pub(crate) fn ana_log_into(&self, rgo: bool, o: &mut [u8]) -> usize {
        let a = &self.sub.ana;
        put_u64(o, 0, a.change.get());
        let (mut ngroups, mut pos) = (0u16, 16usize);
        for g in 1..=ANA_GROUPS as u32 {
            let (start, mut p, mut n) = (pos, pos + 32, 0u32);
            for nsid in 1..=num_namespaces(self.nvme.version) {
                if a.group_of(nsid) == g && self.ns_active_csi(nsid).is_some() {
                    if !rgo {
                        put_u32(o, p, nsid);
                        p += 4;
                    }
                    n += 1;
                }
            }
            if n == 0 {
                continue;
            }
            put_u32(o, start, g);
            put_u32(o, start + 4, n);
            put_u64(o, start + 8, a.gchange[g as usize - 1].get());
            o[start + 16] = a.state(self.cix, g);
            pos = if rgo { start + 32 } else { p };
            ngroups += 1;
        }
        put_u16(o, 8, ngroups);
        pos
    }

    /// Reachability Group log (1Ah): bytes 7:0 change count, 9:8 number of descriptors, then per group (from byte 16): `u32` RGID, `u32` number of
    /// NSIDs, `u64` change count, 16 bytes reserved, then the NSIDs.
    pub(crate) fn reach_group_log_into(&self, o: &mut [u8]) -> usize {
        let a = &self.sub.ana;
        put_u64(o, 0, a.change.get());
        let (mut n, mut pos) = (0u16, 16usize);
        for g in 1..=ANA_GROUPS as u32 {
            let (start, mut p, mut k) = (pos, pos + 32, 0u32);
            for nsid in 1..=num_namespaces(self.nvme.version) {
                if a.group_of(nsid) == g && self.ns_active_csi(nsid).is_some() {
                    put_u32(o, p, nsid);
                    p += 4;
                    k += 1;
                }
            }
            if k == 0 {
                continue;
            }
            put_u32(o, start, g);
            put_u32(o, start + 4, k);
            put_u64(o, start + 8, a.gchange[g as usize - 1].get());
            pos = p;
            n += 1;
        }
        put_u16(o, 8, n);
        pos
    }

    /// Reachability Association log (1Bh): bytes 7:0 change count, 9:8 number of descriptors, then per association (from byte 16): `u32` RAID, `u32` number of
    /// group ids, `u64` change count, byte 16 the state (1 reachable, 2 none reachable), 15 bytes reserved, then the RGIDs.
    pub(crate) fn reach_assoc_log_into(&self, o: &mut [u8]) -> usize {
        let a = &self.sub.ana;
        put_u64(o, 0, a.change.get());
        let mut p = 48usize;
        let (mut k, mut reachable) = (0u32, false);
        for g in 1..=ANA_GROUPS as u32 {
            let has = (1..=num_namespaces(self.nvme.version)).any(|ns| a.group_of(ns) == g && self.ns_active_csi(ns).is_some());
            if has {
                put_u32(o, p, g);
                p += 4;
                k += 1;
                reachable |= matches!(a.state(self.cix, g), ANA_OPTIMIZED | ANA_NON_OPTIMIZED);
            }
        }
        if k == 0 {
            return 16;
        }
        put_u16(o, 8, 1);
        put_u32(o, 16, 1);
        put_u32(o, 20, k);
        put_u64(o, 24, a.change.get());
        o[32] = if reachable { 1 } else { 2 };
        p
    }

    /// Read log page 0Ch through the admin queue.
    #[cfg(feature = "host")]
    pub async fn ana_log(&self, rgo: bool, rae: bool) -> Result<AnaLog, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, 4096, 0);
        let mut c = AdminCmd::get_log_page(LID_ANA, NSID_ALL, buf, 4096, rae, 0);
        c.cdw10 |= (rgo as u32) << 8;
        let r = self.admin(c).await;
        if !r.status.is_success() {
            return Err(r.status);
        }
        let b = self.host_copy_out(buf, 4096);
        let ng = u16::from_le_bytes([b[8], b[9]]) as usize;
        let rd32 = |o: usize| crate::util::bytes::get_u32(&b, o);
        let rd64 = |o: usize| crate::util::bytes::get_u64(&b, o);
        let mut groups = Vec::new();
        let mut pos = 16;
        for _ in 0..ng {
            let n = rd32(pos + 4);
            let nsids = if rgo { Vec::new() } else { (0..n as usize).map(|i| rd32(pos + 32 + 4 * i)).collect() };
            groups.push(AnaGroup { id: rd32(pos), state: b[pos + 16], change_count: rd64(pos + 8), nsids, nnsids: n });
            pos += 32 + if rgo { 0 } else { 4 * n as usize };
        }
        Ok(AnaLog { change_count: rd64(0), groups })
    }
}

/// Reachability Group log as the host reads it: (RGID, change count, NSIDs) per group, and the log's change count.
#[cfg(feature = "host")]
pub type ReachGroups = (u64, Vec<(u32, u64, Vec<u32>)>);
/// Reachability Association log as the host reads it: (RAID, state, RGIDs) per association, and the log's change count.
#[cfg(feature = "host")]
pub type ReachAssocs = (u64, Vec<(u32, u8, Vec<u32>)>);

#[cfg(feature = "host")]
impl Ssd {
    async fn reach_page(&self, lid: u8) -> Result<Vec<u8>, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, 4096, 0);
        let r = self.admin(AdminCmd::get_log_page(lid, NSID_ALL, buf, 4096, false, 0)).await;
        if !r.status.is_success() {
            return Err(r.status);
        }
        Ok(self.host_copy_out(buf, 4096))
    }

    /// Read the Reachability Group log (1Ah).
    pub async fn reach_groups(&self) -> Result<ReachGroups, NvmeStatus> {
        let b = self.reach_page(LID_REACH_GROUP).await?;
        let rd32 = |o: usize| crate::util::bytes::get_u32(&b, o);
        let rd64 = |o: usize| crate::util::bytes::get_u64(&b, o);
        let (mut pos, mut v) = (16, Vec::new());
        for _ in 0..u16::from_le_bytes([b[8], b[9]]) {
            let n = rd32(pos + 4) as usize;
            v.push((rd32(pos), rd64(pos + 8), (0..n).map(|i| rd32(pos + 32 + 4 * i)).collect()));
            pos += 32 + 4 * n;
        }
        Ok((rd64(0), v))
    }

    /// Read the Reachability Association log (1Bh).
    pub async fn reach_assocs(&self) -> Result<ReachAssocs, NvmeStatus> {
        let b = self.reach_page(LID_REACH_ASSOC).await?;
        let rd32 = |o: usize| crate::util::bytes::get_u32(&b, o);
        let rd64 = |o: usize| crate::util::bytes::get_u64(&b, o);
        let (mut pos, mut v) = (16, Vec::new());
        for _ in 0..u16::from_le_bytes([b[8], b[9]]) {
            let n = rd32(pos + 4) as usize;
            v.push((rd32(pos), b[pos + 16], (0..n).map(|i| rd32(pos + 32 + 4 * i)).collect()));
            pos += 32 + 4 * n;
        }
        Ok((rd64(0), v))
    }
}
