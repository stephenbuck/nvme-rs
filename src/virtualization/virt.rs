//! NVMe virtualization enhancements: a primary controller that manages secondary controllers and their resources.
//!
//! **Model.**  The controller (CNTLID 0) is the *primary*.  The subsystem also has [`NSEC`] *secondary controllers*
//! (CNTLID 1..=NSEC, virtual functions).  Two kinds of resources are shared out:
//!
//! | | total flexible | max per secondary | granularity | primary's private |
//! |---|---|---|---|---|
//! | VQ (queue) | 16 | 8 | 2 | 4 |
//! | VI (interrupt) | 8 | 4 | 1 | 5 |
//!
//! What exists: Identify **Primary Controller Capabilities** (CNS 14h), Identify **Secondary Controller List**
//! (CNS 15h), the **Virtualization Management** command (admin 1Ch), the Controller List (CNS 13h) and Namespace
//! Controller List (CNS 12h) naming the secondaries, and **Namespace Attachment** to secondary controllers.
//!
//! **Virtualization Management** (CDW10: ACT 3:0, RT 10:8 (0 = VQ, 1 = VI), CNTLID 31:16; CDW11: NR 15:0):
//!
//! * ACT 1 *Primary Controller Flexible Allocation*: the primary takes NR flexible resources (replacing what it had).
//! * ACT 8 *Secondary Controller Assign*: the offline secondary `CNTLID` gets NR resources (replacing what it had; 0
//!   releases them).  NR must be a multiple of the granularity and at most the per-secondary maximum, and fit what is
//!   free.  DW0 returns the number assigned.
//! * ACT 9 *Secondary Controller Online*: needs at least 2 VQ (the admin queue pair and one I/O queue pair) and 1 VI
//!   assigned, else *Invalid Secondary Controller State*.
//! * ACT 7 *Secondary Controller Offline*.  Assigned resources stay assigned while offline.
//!
//! **Gaps (large).**  A secondary controller here is a **record**, not a controller: it has no registers, no queues and
//! executes no commands, so no host can actually use one.  The primary's own queue and vector limits are not derived
//! from what it was allocated.  Namespaces attached to a secondary only show up in the Identify lists.  A controller
//! reset of the primary does not touch the secondaries; a power cycle returns everything to the defaults (all offline,
//! nothing assigned).  Layouts and status codes (1Fh..22h) are from memory.

use alloc::boxed::Box;
use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::convert::Infallible;
use core::future::{poll_fn, Future};
use core::pin::Pin;
use core::task::Poll;

use core::task::Waker;

use crate::config::MAX_IO_QUEUES;
use crate::nvme::*;
use crate::system::Ssd;

/// (CNTLID, online, VQ, VI, cross-controller resets)
pub type VirtRow = (u16, bool, u16, u16, u32);

/// Secondary controllers in the subsystem (CNTLID 1..=NSEC).
pub const NSEC: u16 = 4;
pub const VQFRT: u32 = 16;
pub const VQFRSM: u16 = 8;
pub const VQGRAN: u16 = 2;
pub const VQPRT: u16 = MAX_IO_QUEUES as u16;
pub const VIFRT: u32 = 8;
pub const VIFRSM: u16 = 4;
pub const VIGRAN: u16 = 1;
pub const VIPRT: u16 = MAX_IO_QUEUES as u16 + 1;

pub const ACT_PRIMARY_ALLOC: u8 = 1;
pub const ACT_SECONDARY_OFFLINE: u8 = 7;
pub const ACT_SECONDARY_ASSIGN: u8 = 8;
pub const ACT_SECONDARY_ONLINE: u8 = 9;
pub const RT_VQ: u8 = 0;
pub const RT_VI: u8 = 1;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Secondary {
    pub online: bool,
    pub vq: u16,
    pub vi: u16,
}


/// A secondary's firmware, polled by the primary's `vf_task`: (slot, future).
type VfTask = (usize, Pin<Box<dyn Future<Output = ()>>>);

pub struct VirtState {
    pri_vq: Cell<u16>,
    pri_vi: Cell<u16>,
    sec: RefCell<[Secondary; NSEC as usize]>,
    /// Cross-Controller Resets received per secondary (CNTLID 1..=NSEC).
    xresets: RefCell<[u32; NSEC as usize]>,
    /// The controllers behind the online secondaries (index = CNTLID - 1).
    ctrls: RefCell<[Option<Rc<Ssd>>; NSEC as usize]>,
    /// Their firmware, polled by the primary's `vf_task`.
    tasks: RefCell<Vec<VfTask>>,
    waker: RefCell<Option<Waker>>,
}

impl core::fmt::Debug for VirtState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("VirtState").finish_non_exhaustive()
    }
}

impl VirtState {
    #[must_use]
    pub fn new() -> Self {
        VirtState { pri_vq: Cell::new(0), pri_vi: Cell::new(0), sec: RefCell::new([Secondary::default(); NSEC as usize]), xresets: RefCell::new([0; NSEC as usize]), ctrls: RefCell::new([None, None, None, None]), tasks: RefCell::new(Vec::new()), waker: RefCell::new(None) }
    }

    fn assigned(&self, rt: u8) -> u32 {
        let s = self.sec.borrow();
        s.iter().map(|x| u32::from(if rt == RT_VQ { x.vq } else { x.vi })).sum()
    }

    fn primary(&self, rt: u8) -> u16 {
        if rt == RT_VQ {
            self.pri_vq.get()
        } else {
            self.pri_vi.get()
        }
    }

    /// Flexible resources of kind `rt` nobody holds.
    fn available(&self, rt: u8) -> u32 {
        let total = if rt == RT_VQ { VQFRT } else { VIFRT };
        total - self.assigned(rt) - u32::from(self.primary(rt))
    }

    pub(crate) fn xresets(&self, i: usize) -> u32 {
        self.xresets.borrow()[i]
    }
}

impl Default for VirtState {
    fn default() -> Self {
        Self::new()
    }
}

/// Identify Primary Controller Capabilities (CNS 14h).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PrimaryCaps {
    pub cntlid: u16,
    pub portid: u16,
    /// Controller resource types: bit 0 VQ, bit 1 VI.
    pub crt: u8,
    pub vqfrt: u32,
    pub vqrfa: u32,
    pub vqrfap: u16,
    pub vqprt: u16,
    pub vqfrsm: u16,
    pub vqgran: u16,
    pub vifrt: u32,
    pub virfa: u32,
    pub virfap: u16,
    pub viprt: u16,
    pub vifrsm: u16,
    pub vigran: u16,
}

/// One entry of the Secondary Controller List (CNS 15h).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SecondaryEntry {
    pub scid: u16,
    pub pcid: u16,
    pub online: bool,
    pub vfn: u16,
    pub nvq: u16,
    pub nvi: u16,
}

use crate::util::bytes::{get_u16 as get16, get_u32 as get32, put_u16 as put16, put_u32 as put32};

#[must_use]
pub fn parse_primary_caps(b: &[u8]) -> PrimaryCaps {
    PrimaryCaps {
        cntlid: get16(b, 0),
        portid: get16(b, 2),
        crt: b[4],
        vqfrt: get32(b, 32),
        vqrfa: get32(b, 36),
        vqrfap: get16(b, 40),
        vqprt: get16(b, 42),
        vqfrsm: get16(b, 44),
        vqgran: get16(b, 46),
        vifrt: get32(b, 64),
        virfa: get32(b, 68),
        virfap: get16(b, 72),
        viprt: get16(b, 74),
        vifrsm: get16(b, 76),
        vigran: get16(b, 78),
    }
}

#[must_use]
pub fn parse_secondary_list(b: &[u8]) -> Vec<SecondaryEntry> {
    (0..b[0] as usize)
        .map(|i| {
            let e = &b[32 + 32 * i..64 + 32 * i];
            SecondaryEntry { scid: get16(e, 0), pcid: get16(e, 2), online: e[4] & 1 != 0, vfn: get16(e, 8), nvq: get16(e, 10), nvi: get16(e, 12) }
        })
        .collect()
}

impl Ssd {
    pub(crate) fn virt_primary_caps_page(&self, b: &mut [u8]) {
        let v = &self.nvme.virt;
        put16(b, 0, 0); // CNTLID
        put16(b, 2, 0); // PORTID
        b[4] = 3; // CRT: VQ and VI resources
        put32(b, 32, VQFRT);
        put32(b, 36, v.available(RT_VQ));
        put16(b, 40, v.pri_vq.get());
        put16(b, 42, VQPRT);
        put16(b, 44, VQFRSM);
        put16(b, 46, VQGRAN);
        put32(b, 64, VIFRT);
        put32(b, 68, v.available(RT_VI));
        put16(b, 72, v.pri_vi.get());
        put16(b, 74, VIPRT);
        put16(b, 76, VIFRSM);
        put16(b, 78, VIGRAN);
    }

    /// CNS 15h: the secondaries with an identifier >= `start`.
    pub(crate) fn virt_secondary_list_page(&self, start: u16, b: &mut [u8]) {
        let s = self.nvme.virt.sec.borrow();
        let mut n = 0usize;
        for (i, x) in s.iter().enumerate() {
            let id = i as u16 + 1;
            if id < start {
                continue;
            }
            let e = &mut b[32 + 32 * n..64 + 32 * n];
            put16(e, 0, id);
            put16(e, 2, 0); // PCID: the primary
            e[4] = u8::from(x.online);
            put16(e, 8, id); // VFN
            put16(e, 10, x.vq);
            put16(e, 12, x.vi);
            n += 1;
        }
        b[0] = n as u8;
    }

    pub(crate) fn admin_virt_mgmt(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let v = &self.nvme.virt;
        let act = (cmd.cdw10 & 0xF) as u8;
        let rt = ((cmd.cdw10 >> 8) & 7) as u8;
        let cntlid = (cmd.cdw10 >> 16) as u16;
        let nr = (cmd.cdw11 & 0xFFFF) as u16;
        let sec_ix = |id: u16| if (1..=NSEC).contains(&id) { Some(id as usize - 1) } else { None };
        match act {
            ACT_PRIMARY_ALLOC | ACT_SECONDARY_ASSIGN => {
                if rt > RT_VI {
                    return (NvmeStatus::INVALID_RESOURCE_ID, 0);
                }
                let (gran, max_sec) = if rt == RT_VQ { (VQGRAN, VQFRSM) } else { (VIGRAN, VIFRSM) };
                if act == ACT_PRIMARY_ALLOC {
                    if cntlid != 0 {
                        return (NvmeStatus::INVALID_CONTROLLER_ID, 0);
                    }
                    if !nr.is_multiple_of(gran) || u32::from(nr) > v.available(rt) + u32::from(v.primary(rt)) {
                        return (NvmeStatus::INVALID_NUM_RESOURCES, 0);
                    }
                    if rt == RT_VQ {
                        v.pri_vq.set(nr);
                    } else {
                        v.pri_vi.set(nr);
                    }
                    return (NvmeStatus::SUCCESS, u32::from(nr));
                }
                let Some(i) = sec_ix(cntlid) else { return (NvmeStatus::INVALID_CONTROLLER_ID, 0) };
                let cur = v.sec.borrow()[i];
                if cur.online {
                    return (NvmeStatus::INVALID_SECONDARY_STATE, 0);
                }
                let have = if rt == RT_VQ { cur.vq } else { cur.vi };
                if !nr.is_multiple_of(gran) || nr > max_sec || u32::from(nr) > v.available(rt) + u32::from(have) {
                    return (NvmeStatus::INVALID_NUM_RESOURCES, 0);
                }
                let mut s = v.sec.borrow_mut();
                if rt == RT_VQ {
                    s[i].vq = nr;
                } else {
                    s[i].vi = nr;
                }
                (NvmeStatus::SUCCESS, u32::from(nr))
            }
            ACT_SECONDARY_ONLINE | ACT_SECONDARY_OFFLINE => {
                let Some(i) = sec_ix(cntlid) else { return (NvmeStatus::INVALID_CONTROLLER_ID, 0) };
                let mut s = v.sec.borrow_mut();
                let online = act == ACT_SECONDARY_ONLINE;
                if s[i].online == online || (online && (s[i].vq < 2 || s[i].vi < 1 || !self.nvme.sriov.vf_present(cntlid))) {
                    return (NvmeStatus::INVALID_SECONDARY_STATE, 0);
                }
                s[i].online = online;
                let (vq, vi) = (s[i].vq, s[i].vi);
                drop(s);
                if online {
                    self.vf_create(i, vq, vi);
                } else {
                    self.vf_destroy(i);
                }
                (NvmeStatus::SUCCESS, 0)
            }
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    /// Cross-Controller Reset (admin 38h): CDW10 bits 31:16 name the controller to reset.  A controller
    /// cannot reset itself (CNTLID 0), the target must be an existing secondary and online.  The reset
    /// returns the secondary to its just-onlined state: its namespace attachments are kept (they are
    /// subsystem state); the emulator only counts it.
    pub(crate) fn admin_cross_reset(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let cntlid = (cmd.cdw10 >> 16) as u16;
        if cmd.cdw10 & 0xFFFF != 0 || cmd.cdw11 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if cntlid == 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if !(1..=NSEC).contains(&cntlid) {
            return (NvmeStatus::INVALID_CONTROLLER_ID, 0);
        }
        let v = &self.nvme.virt;
        if !v.sec.borrow()[cntlid as usize - 1].online {
            return (NvmeStatus::INVALID_SECONDARY_STATE, 0);
        }
        v.xresets.borrow_mut()[cntlid as usize - 1] += 1;
        if let Some(c) = self.secondary(cntlid) {
            c.controller_reset(); // a real reset of the function
        }
        (NvmeStatus::SUCCESS, 0)
    }

    #[cfg(feature = "host")]
    /// Reset the controller `cntlid` (a secondary) from the primary.
    pub async fn cross_controller_reset(&self, cntlid: u16) -> AdminCqe {
        self.admin(AdminCmd { opcode: OP_CROSS_CONTROLLER_RESET, cdw10: u32::from(cntlid) << 16, ..Default::default() }).await
    }

    /// Cross-Controller Resets the secondary has received.
    /// For the shell: (primary VQ, primary VI, per secondary (CNTLID, online, VQ, VI, cross resets)).
    pub fn virt_view(&self) -> (u16, u16, Vec<VirtRow>) {
        let v = &self.nvme.virt;
        let sec = v.sec.borrow();
        (v.pri_vq.get(), v.pri_vi.get(), sec.iter().enumerate().map(|(i, s)| (i as u16 + 1, s.online, s.vq, s.vi, v.xresets(i))).collect())
    }

    pub fn cross_resets_received(&self, cntlid: u16) -> u32 {
        if (1..=NSEC).contains(&cntlid) { self.nvme.virt.xresets(cntlid as usize - 1) } else { 0 }
    }

    // ---- secondary controllers ----------------------------------------------------------------------

    /// The controller behind online secondary `cntlid` (1..=NSEC): registers, queues, features, logs and firmware of its own over the subsystem's media
    /// and namespaces.  Its own host memory (see `docs/MULTICTRL.md`).  `None` while the secondary is offline.
    pub fn secondary(&self, cntlid: u16) -> Option<Rc<Ssd>> {
        if (1..=NSEC).contains(&cntlid) { self.nvme.virt.ctrls.borrow()[cntlid as usize - 1].clone() } else { None }
    }

    /// A secondary went online: build its controller, give it the queues it was assigned and start its firmware.
    fn vf_create(&self, i: usize, vq: u16, _vi: u16) {
        let cntlid = i as u16 + 1;
        let Some(ix) = self.sub.add_secondary(cntlid) else { return };
        let ssd = Rc::new(Ssd::build_slot(self.sub.clone(), crate::admin::Smart::first_boot(), self.nvme.version, cntlid, ix));
        // VQ resources: one for the admin queue pair, the rest are I/O queue pairs
        ssd.nvme.qmax.set((vq - 1).min(MAX_IO_QUEUES as u16));
        {
            let mut f = ssd.nvme.features.borrow_mut();
            f.nsq = f.nsq.min(ssd.nvme.qmax.get());
            f.ncq = f.ncq.min(ssd.nvme.qmax.get());
        }
        #[cfg(feature = "pcie")]
        self.vf_map(&ssd, cntlid);
        let t = ssd.clone();
        let v = &self.nvme.virt;
        v.tasks.borrow_mut().push((
            i,
            Box::pin(async move {
                match t.firmware().await {}
            }),
        ));
        v.ctrls.borrow_mut()[i] = Some(ssd);
        if let Some(w) = v.waker.borrow_mut().take() {
            w.wake();
        }
    }

    /// The secondary went offline (or its virtual function disappeared): its controller ends.  Assigned resources and namespace attachments stay.
    fn vf_destroy(&self, i: usize) {
        let v = &self.nvme.virt;
        v.tasks.borrow_mut().retain(|(k, _)| *k != i);
        if v.ctrls.borrow_mut()[i].take().is_some() {
            self.sub.remove_controller(crate::subsystem::DYNAMIC_SLOTS + i);
        }
    }

    /// Every secondary goes offline (the virtual functions disappeared).
    pub(crate) fn virt_all_offline(&self) {
        for s in self.nvme.virt.sec.borrow_mut().iter_mut() {
            s.online = false;
        }
        for i in 0..NSEC as usize {
            self.vf_destroy(i);
        }
    }

    /// The firmware of the secondary controllers (polled inside the primary's firmware).
    pub(crate) async fn vf_task(&self) -> Infallible {
        let v = &self.nvme.virt;
        poll_fn(|cx| {
            *v.waker.borrow_mut() = Some(cx.waker().clone());
            let mut ts = v.tasks.borrow_mut();
            for (_, t) in ts.iter_mut() {
                let _ = t.as_mut().poll(cx);
            }
            Poll::Pending
        })
        .await
    }

    /// Program the secondary's own BAR0 where the primary's SR-IOV capability put its VF BAR, and turn its memory space and bus mastering on.
    #[cfg(feature = "pcie")]
    fn vf_map(&self, ssd: &Ssd, cntlid: u16) {
        if let Some(a) = self.sriov_vf_bar_address(cntlid) {
            ssd.pcie_cfg_write(0x10, a as u32);
            ssd.pcie_cfg_write(0x14, (a >> 32) as u32);
            ssd.pcie_cfg_write(0x04, 0x0006);
        }
    }

    /// Memory read in the VF BAR window of an online secondary (`None`: no VF there, or the access is refused).
    #[cfg(feature = "pcie")]
    pub fn sriov_mem_read(&self, addr: u64, len: usize) -> Option<u64> {
        let (c, a) = self.vf_at(addr)?;
        c.pcie_mem_read(a, len)
    }

    #[cfg(feature = "pcie")]
    pub fn sriov_mem_write(&self, addr: u64, len: usize, val: u64) -> bool {
        match self.vf_at(addr) {
            Some((c, a)) => c.pcie_mem_write(a, len, val),
            None => false,
        }
    }

    /// The online secondary whose VF BAR contains `addr`, and the address in its own BAR0.
    #[cfg(feature = "pcie")]
    fn vf_at(&self, addr: u64) -> Option<(Rc<Ssd>, u64)> {
        for n in 1..=NSEC {
            let Some(base) = self.sriov_vf_bar_address(n) else { continue };
            if addr >= base && addr < base + crate::sriov::VF_BAR_SIZE {
                let c = self.secondary(n)?;
                if c.pcie_bar0() != base {
                    self.vf_map(&c, n); // the host moved the VF BAR
                }
                return Some((c.clone(), c.pcie_bar0() + (addr - base)));
            }
        }
        None
    }

    // ---- host API ---------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    pub async fn virt_primary_caps(&self) -> Result<PrimaryCaps, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::identify(CNS_PRIMARY_CAPS, 0, buf)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(parse_primary_caps(&self.host_copy_out(buf, 4096)))
    }

    #[cfg(feature = "host")]
    /// Secondary controllers with identifier >= `start`.
    pub async fn virt_secondary_list(&self, start: u16) -> Result<Vec<SecondaryEntry>, NvmeStatus> {
        let buf = self.admin_buf();
        let mut cmd = AdminCmd::identify(CNS_SECONDARY_LIST, 0, buf);
        cmd.cdw10 |= u32::from(start) << 16;
        let c = self.admin(cmd).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(parse_secondary_list(&self.host_copy_out(buf, 4096)))
    }

    #[cfg(feature = "host")]
    pub async fn virt_mgmt(&self, act: u8, rt: u8, cntlid: u16, nr: u16) -> AdminCqe {
        let cmd = AdminCmd { opcode: OP_VIRT_MGMT, cdw10: u32::from(act) | u32::from(rt) << 8 | u32::from(cntlid) << 16, cdw11: u32::from(nr), ..Default::default() };
        self.admin(cmd).await
    }

    #[cfg(feature = "host")]
    pub async fn virt_primary_alloc(&self, rt: u8, nr: u16) -> NvmeStatus {
        self.virt_mgmt(ACT_PRIMARY_ALLOC, rt, 0, nr).await.status
    }
    #[cfg(feature = "host")]
    pub async fn virt_assign(&self, cntlid: u16, rt: u8, nr: u16) -> NvmeStatus {
        self.virt_mgmt(ACT_SECONDARY_ASSIGN, rt, cntlid, nr).await.status
    }
    #[cfg(feature = "host")]
    pub async fn virt_online(&self, cntlid: u16) -> NvmeStatus {
        self.virt_mgmt(ACT_SECONDARY_ONLINE, 0, cntlid, 0).await.status
    }
    #[cfg(feature = "host")]
    pub async fn virt_offline(&self, cntlid: u16) -> NvmeStatus {
        self.virt_mgmt(ACT_SECONDARY_OFFLINE, 0, cntlid, 0).await.status
    }
}
