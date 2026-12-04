//! PCIe SR-IOV: the Single Root I/O Virtualization extended capability, tied to the secondary controllers.
//!
//! The capability sits at config space offset 100h (extended capability ID 0010h, version 1, last in the list) and has
//! the standard layout (offsets from the capability start):
//!
//! | off | register | here |
//! |---|---|---|
//! | 00h | header | ID 0010h, version 1, next 0 |
//! | 04h | SR-IOV Capabilities | 0 (no VF migration, no ARI preservation) |
//! | 08h | Control (16) / Status (16) | VF Enable (bit 0), VF MSE (bit 3), ARI Capable Hierarchy (bit 4) are writable |
//! | 0Ch | InitialVFs / TotalVFs | both [`NSEC`] |
//! | 10h | NumVFs (16) / Function Dependency Link (8) | NumVFs writable while VF Enable is 0 |
//! | 14h | First VF Offset / VF Stride | 1 / 1 |
//! | 18h | VF Device ID | 0x5F0A |
//! | 1Ch | Supported Page Sizes | 1 (4 KiB) |
//! | 20h | System Page Size | writable, must be 1 to enable VFs |
//! | 24h.. | VF BAR0..5 | BAR0/1 are one 64-bit memory BAR of [`VF_BAR_SIZE`] bytes; the others read 0 |
//!
//! * **NumVFs** can be written only while VF Enable = 0 and only up to TotalVFs; other writes are ignored (the spec calls
//!   them undefined).
//! * **VF Enable** is accepted only with NumVFs >= 1 and System Page Size = 1.  Setting it makes virtual functions 1..=NumVFs
//!   exist: they are the secondary controllers with those identifiers, at routing ID `PF + FirstVFOffset + Stride * (n-1)`.
//! * An NVMe secondary controller can be brought **online** (Virtualization Management) only while its VF exists, and
//!   clearing VF Enable forces every secondary offline (their resource assignments and namespace attachments remain).
//!   A **controller reset** (CC.EN) does not touch SR-IOV; a power cycle clears it (function-level reset is not modelled).
//! * **VF BAR sizing** follows the usual protocol: writing all ones and reading back gives the size mask with the type
//!   bits; after programming the base address, VF `n`'s BAR0 lies at `base + (n - 1) * VF_BAR_SIZE`
//!   ([`Ssd::sriov_vf_bar_address`]), and is only decoded when VF MSE is set.
//!
//! Config space is modelled through [`Ssd::pci_ext_read`] / [`Ssd::pci_ext_write`] on dword aligned offsets (the byte
//! enables are not modelled: a 16-bit register shares its dword, and the write handler merges).  The capability
//! layout and the device ID are from memory of the PCIe base specification and are unverified.

use core::cell::Cell;

use crate::system::Ssd;
use crate::virt::NSEC;

pub const SRIOV_CAP_OFFSET: u16 = 0x100;
pub const SRIOV_CAP_ID: u16 = 0x0010;
pub const VF_DEVICE_ID: u16 = 0x5F0A;
pub const FIRST_VF_OFFSET: u16 = 1;
pub const VF_STRIDE: u16 = 1;
pub const VF_BAR_SIZE: u64 = 16 * 1024;
pub const CTRL_VF_ENABLE: u16 = 1 << 0;
pub const CTRL_VF_MSE: u16 = 1 << 3;
pub const CTRL_ARI: u16 = 1 << 4;

/// Next pointer of the SR-IOV capability: the AER capability when the PCIe function model is built, else the end.
#[cfg(feature = "pcie")]
const NEXT_EXT_CAP: u32 = crate::pcie::AER_OFFSET as u32;
#[cfg(not(feature = "pcie"))]
const NEXT_EXT_CAP: u32 = 0;
const END: u16 = SRIOV_CAP_OFFSET + 0x3C;

#[derive(Debug)]
pub struct SrIovState {
    ctrl: Cell<u16>,
    num_vfs: Cell<u16>,
    sys_page: Cell<u32>,
    bar_lo: Cell<u32>,
    bar_hi: Cell<u32>,
    /// Both BAR dwords were written all ones: the next read returns the size mask.
    sizing: Cell<(bool, bool)>,
}

impl SrIovState {
    #[must_use]
    pub fn new() -> Self {
        SrIovState { ctrl: Cell::new(0), num_vfs: Cell::new(0), sys_page: Cell::new(0), bar_lo: Cell::new(0), bar_hi: Cell::new(0), sizing: Cell::new((false, false)) }
    }
    pub fn enabled(&self) -> bool {
        self.ctrl.get() & CTRL_VF_ENABLE != 0
    }
    /// Does virtual function / secondary controller `id` exist?
    pub fn vf_present(&self, id: u16) -> bool {
        self.enabled() && (1..=self.num_vfs.get()).contains(&id)
    }
}

impl Default for SrIovState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// Read a dword of extended config space.  Offsets outside the SR-IOV capability read 0.
    pub fn pci_ext_read(&self, off: u16) -> u32 {
        let s = &self.nvme.sriov;
        if !(SRIOV_CAP_OFFSET..END).contains(&off) || !off.is_multiple_of(4) {
            return 0;
        }
        match off - SRIOV_CAP_OFFSET {
            0x00 => u32::from(SRIOV_CAP_ID) | 1 << 16 | NEXT_EXT_CAP << 20,
            0x04 => 0,
            0x08 => u32::from(s.ctrl.get()), // status 0
            0x0C => u32::from(NSEC) | u32::from(NSEC) << 16,
            0x10 => u32::from(s.num_vfs.get()), // function dependency link 0
            0x14 => u32::from(FIRST_VF_OFFSET) | u32::from(VF_STRIDE) << 16,
            0x18 => u32::from(VF_DEVICE_ID) << 16,
            0x1C => 1,
            0x20 => s.sys_page.get(),
            0x24 => {
                let (lo, _) = s.sizing.get();
                if lo {
                    (!(VF_BAR_SIZE - 1) as u32 & !0xF) | 0x4 // 64-bit memory BAR, non prefetchable
                } else {
                    s.bar_lo.get() | 0x4
                }
            }
            0x28 => {
                let (_, hi) = s.sizing.get();
                if hi {
                    (!(VF_BAR_SIZE - 1) >> 32) as u32
                } else {
                    s.bar_hi.get()
                }
            }
            _ => 0,
        }
    }

    /// Write a dword of extended config space (read-only registers ignore it).
    pub fn pci_ext_write(&self, off: u16, v: u32) {
        let s = &self.nvme.sriov;
        if !(SRIOV_CAP_OFFSET..END).contains(&off) || !off.is_multiple_of(4) {
            return;
        }
        match off - SRIOV_CAP_OFFSET {
            0x08 => {
                let want = (v as u16) & (CTRL_VF_ENABLE | CTRL_VF_MSE | CTRL_ARI);
                let was = s.enabled();
                let mut ctrl = want;
                if want & CTRL_VF_ENABLE != 0 && !was && (s.num_vfs.get() == 0 || s.sys_page.get() != 1) {
                    ctrl &= !CTRL_VF_ENABLE; // refused: nothing to enable, or no page size
                }
                s.ctrl.set(ctrl);
                if was && ctrl & CTRL_VF_ENABLE == 0 {
                    self.virt_all_offline();
                }
            }
            0x10 => {
                let n = (v & 0xFFFF) as u16;
                if !s.enabled() && n <= NSEC {
                    s.num_vfs.set(n);
                }
            }
            0x20 => s.sys_page.set(v),
            0x24 => {
                if s.enabled() {
                    return; // the BARs are fixed while VFs are enabled
                }
                if v == 0xFFFF_FFFF {
                    s.sizing.set((true, s.sizing.get().1));
                } else {
                    s.sizing.set((false, s.sizing.get().1));
                    s.bar_lo.set(v & !(VF_BAR_SIZE as u32 - 1) & !0xF);
                }
            }
            0x28 => {
                if s.enabled() {
                    return;
                }
                if v == 0xFFFF_FFFF {
                    s.sizing.set((s.sizing.get().0, true));
                } else {
                    s.sizing.set((s.sizing.get().0, false));
                    s.bar_hi.set(v);
                }
            }
            _ => {}
        }
    }

    /// Where VF `n`'s BAR0 is decoded (`None`: the VF does not exist, VF MSE is off, or no address was programmed).
    pub fn sriov_vf_bar_address(&self, n: u16) -> Option<u64> {
        let s = &self.nvme.sriov;
        let base = u64::from(s.bar_hi.get()) << 32 | u64::from(s.bar_lo.get());
        (s.vf_present(n) && s.ctrl.get() & CTRL_VF_MSE != 0 && base != 0).then(|| base + (u64::from(n) - 1) * VF_BAR_SIZE)
    }

    /// PCIe routing ID of VF `n` for a physical function at `pf_rid` (`None` if the VF does not exist).
    pub fn sriov_vf_routing_id(&self, pf_rid: u16, n: u16) -> Option<u16> {
        self.nvme.sriov.vf_present(n).then(|| pf_rid.wrapping_add(FIRST_VF_OFFSET).wrapping_add(VF_STRIDE.wrapping_mul(n - 1)))
    }

    /// Convenience for hosts and tests: set NumVFs, the system page size and VF Enable + VF MSE; returns whether VFs exist.
    pub fn sriov_enable(&self, num_vfs: u16) -> bool {
        self.pci_ext_write(SRIOV_CAP_OFFSET + 0x10, u32::from(num_vfs));
        self.pci_ext_write(SRIOV_CAP_OFFSET + 0x20, 1);
        self.pci_ext_write(SRIOV_CAP_OFFSET + 0x08, u32::from(CTRL_VF_ENABLE | CTRL_VF_MSE));
        self.nvme.sriov.enabled()
    }

    pub fn sriov_disable(&self) {
        self.pci_ext_write(SRIOV_CAP_OFFSET + 0x08, 0);
    }

    /// Number of VFs that exist now.
    pub fn sriov_active_vfs(&self) -> u16 {
        if self.nvme.sriov.enabled() { self.nvme.sriov.num_vfs.get() } else { 0 }
    }
}
