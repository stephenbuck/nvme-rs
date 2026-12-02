//! Feature identifiers 11h NOP Power State Config, 13h / 14h Predictable Latency Mode config and window, 15h LBA Status Information
//! Attributes, 17h Sanitize Config, 18h Endurance Group Event Config, 19h I/O Command Set Profile, 1Ah Spinup Control, 1Dh Flexible Data
//! Placement, 1Eh Power Loss Signaling Config, 1Fh Namespace Admin Label and 21h Performance Characteristics.
//! (03h, 05h and 12h are in `errrec.rs`.)
//!
//! **FIDs, dword layouts and values are from memory of the NVMe specification and unverified.**  Of these, 1Dh (FDP) and 1Eh (taken here as
//! Power Loss Signaling, as asked) overlap with what `docs/FDP.md` remembers (1Dh FDP, 1Eh FDP Events), and 1Fh / 21h are the least
//! certain numbers.  None of these features is saveable (Set Features with the Save bit completes Feature Not Saveable) and all of them
//! return to their defaults at a controller reset, except the namespace labels (they belong to the namespace) and the FDP configuration.
//!
//! What each one does here:
//! * **11h** (CDW11 bit 0 NOPPME): background work (wear levelling, refresh, non-urgent GC) does not run while the controller is in a
//!   power state with the NOPS bit (power states 2 and 3), unless the permissive mode is on.  GC that the free-block pool needs still runs.
//! * **13h** (CDW11 bits 15:0 = NVM set, only 1; CDW12 bit 0 PLE) enables Predictable Latency Mode; the controller then starts in the
//!   non-deterministic window.  **14h** (CDW11 = set, CDW12 bits 2:0 window select: 1 deterministic, 2 non-deterministic) moves between the
//!   windows; **in the deterministic window non-urgent background work is held** as above.  Log 0Ah reports the window.
//! * **15h** (CDW11 bits 15:0 LSIRI, 31:16 LSIPI, 100 ms units): the LBA Status Information alert (log 0Eh) is raised at most once per LSIRI
//!   (a change inside the interval still bumps the log's generation counter but raises nothing).  LSIPI is stored.
//! * **17h** (CDW11 bit 0 NDAS): a Sanitize (also with the command's own NDAS bit) erases the media but does not deallocate: the blocks stay
//!   allocated (they read as zeros, DULBE and Get LBA Status still see them as written) until written, trimmed or formatted.  SANICAP
//!   NODMMAS says the media is modified.
//! * **18h** (CDW11 bits 15:0 endurance group, 23:16 critical warnings that raise an event, bit positions as SMART's): when an enabled warning
//!   newly asserts, group 1 is listed in log 0Fh and a Notice (info 6, AEC bit 14) is raised; reading the log without RAE clears the list.
//! * **19h** (CDW11 bits 8:0 combination index): only combination 0 (every command set at once); other values are Invalid Field.
//! * **1Ah** (CDW11 bit 0 SUC): stored and shown in the Rotational Media Information log (byte 4); flash has no spindle to control.
//! * **1Dh** (CDW11 bit 0 FDPE, bits 15:8 configuration index (0 only), bits 31:16 endurance group (1 only)): the configuration can only be
//!   changed while no namespace exists (else Command Sequence Error).  **It is only recorded**: writes are not placed by reclaim unit.
//! * **1Eh** (CDW11 bits 3:0 mode: 0 off, 1 on): with the mode on, `Ssd::signal_power_loss()` (the host side of the early warning) drains the
//!   write cache at once and counts it; with the mode off the signal is ignored.
//! * **1Fh** (namespace specific, 64 byte UTF-8 label in a data buffer; NUL padded): kept with the namespace, deleted with it.
//! * **21h** (read only, CDW11 bits 7:0 attribute type 0): 64 bytes derived from this drive's timing constants (see [`write_performance`]).

use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::ns::NS_SLOTS;
use crate::nvme::*;
use crate::system::Ssd;

pub const FID_NOP_POWER_STATE: u8 = 0x11;
pub const FID_PLM_CONFIG: u8 = 0x13;
pub const FID_PLM_WINDOW: u8 = 0x14;
pub const FID_LBA_STATUS_ATTRS: u8 = 0x15;
pub const FID_SANITIZE_CONFIG: u8 = 0x17;
pub const FID_EG_EVENT_CONFIG: u8 = 0x18;
pub const FID_IOCS_PROFILE: u8 = 0x19;
pub const FID_SPINUP_CONTROL: u8 = 0x1A;
pub const FID_POWER_LOSS_SIGNALING: u8 = 0x1B;
pub const FID_NS_ADMIN_LABEL: u8 = 0x1F;
pub const FID_PERFORMANCE: u8 = 0x1C;

/// Predictable Latency Mode windows.
pub const WINDOW_NONE: u8 = 0;
pub const WINDOW_DETERMINISTIC: u8 = 1;
pub const WINDOW_NON_DETERMINISTIC: u8 = 2;

/// Namespace Admin Label size.
pub const LABEL_LEN: usize = 64;
/// The Endurance Group Event Notice: AEC bit and async event info.
pub const AEC_EG_EVENT_NOTICE: u32 = 1 << 14;
pub const AEI_NOTICE_EG_EVENT: u8 = 6;
/// Power Loss Signaling modes.
pub const PLS_OFF: u8 = 0;
pub const PLS_ON: u8 = 1;
/// SANICAP NODMMAS (bits 31:30): 2 = the media is modified when sanitize does not deallocate.
pub const SANICAP_NODMMAS_MODIFIED: u32 = 2 << 30;
/// Polling time while background work is held.
const HOLD_POLL_NS: u64 = 1_000_000;

pub const fn is_misc_fid(fid: u8) -> bool {
    matches!(
        fid,
        FID_NOP_POWER_STATE | FID_PLM_CONFIG | FID_PLM_WINDOW | FID_LBA_STATUS_ATTRS | FID_SANITIZE_CONFIG | FID_EG_EVENT_CONFIG | FID_IOCS_PROFILE | FID_SPINUP_CONTROL | FID_POWER_LOSS_SIGNALING | FID_NS_ADMIN_LABEL | FID_PERFORMANCE
    )
}

pub const MISC_FIDS: [u8; 11] = [FID_NOP_POWER_STATE, FID_PLM_CONFIG, FID_PLM_WINDOW, FID_LBA_STATUS_ATTRS, FID_SANITIZE_CONFIG, FID_EG_EVENT_CONFIG, FID_IOCS_PROFILE, FID_SPINUP_CONTROL, FID_POWER_LOSS_SIGNALING, FID_NS_ADMIN_LABEL, FID_PERFORMANCE];

pub struct MiscFeatState {
    noppme: Cell<bool>,
    plm_enabled: Cell<bool>,
    plm_window: Cell<u8>,
    lsiri: Cell<u16>,
    lsipi: Cell<u16>,
    lsi_last_alert: Cell<Option<u64>>,
    ndas: Cell<bool>,
    eg_warn_enable: Cell<u8>,
    eg_event_pending: Cell<bool>,
    iocs_index: Cell<u16>,
    spinup: Cell<bool>,
    pls_mode: Cell<u8>,
    pls_signals: Cell<u32>,
    labels: RefCell<[[u8; LABEL_LEN]; NS_SLOTS]>,
}

impl MiscFeatState {
    pub fn new() -> Self {
        MiscFeatState {
            noppme: Cell::new(false),
            plm_enabled: Cell::new(false),
            plm_window: Cell::new(WINDOW_NONE),
            lsiri: Cell::new(0),
            lsipi: Cell::new(0),
            lsi_last_alert: Cell::new(None),
            ndas: Cell::new(false),
            eg_warn_enable: Cell::new(0),
            eg_event_pending: Cell::new(false),
            iocs_index: Cell::new(0),
            spinup: Cell::new(false),
            pls_mode: Cell::new(PLS_OFF),
            pls_signals: Cell::new(0),
            labels: RefCell::new([[0; LABEL_LEN]; NS_SLOTS]),
        }
    }
    /// Controller reset: every value returns to its default, except the FDP configuration and the labels.
    pub(crate) fn reset(&self) {
        self.noppme.set(false);
        self.plm_enabled.set(false);
        self.plm_window.set(WINDOW_NONE);
        self.lsiri.set(0);
        self.lsipi.set(0);
        self.lsi_last_alert.set(None);
        self.ndas.set(false);
        self.eg_warn_enable.set(0);
        self.eg_event_pending.set(false);
        self.iocs_index.set(0);
        self.spinup.set(false);
        self.pls_mode.set(PLS_OFF);
    }
    pub(crate) fn forget_ns(&self, nsid: u32) {
        if let Some(k) = crate::ns::ns_slot(nsid) {
            self.labels.borrow_mut()[k] = [0; LABEL_LEN];
        }
    }
    pub fn plm_window(&self) -> u8 {
        if self.plm_enabled.get() { self.plm_window.get() } else { WINDOW_NONE }
    }
    pub fn spinup_control(&self) -> bool {
        self.spinup.get()
    }
    pub fn power_loss_signals(&self) -> u32 {
        self.pls_signals.get()
    }
    #[allow(dead_code)] // endurance-group event / sanitize-config / LSI alert hooks that nothing calls yet (docs/CLIPPY.md)
    pub(crate) fn eg_event_pending(&self) -> bool {
        self.eg_event_pending.get()
    }
    #[allow(dead_code)] // endurance-group event / sanitize-config / LSI alert hooks that nothing calls yet (docs/CLIPPY.md)
    pub(crate) fn clear_eg_event(&self) {
        self.eg_event_pending.set(false);
    }
    #[allow(dead_code)] // endurance-group event / sanitize-config / LSI alert hooks that nothing calls yet (docs/CLIPPY.md)
    pub(crate) fn ndas(&self) -> bool {
        self.ndas.get()
    }
    #[allow(dead_code)] // endurance-group event / sanitize-config / LSI alert hooks that nothing calls yet (docs/CLIPPY.md)
    pub(crate) fn lsi_interval_ns(&self) -> u64 {
        self.lsiri.get() as u64 * 100_000_000
    }
}

impl Default for MiscFeatState {
    fn default() -> Self {
        Self::new()
    }
}

/// The 64 bytes of Performance Characteristics, attribute type 0, from this drive's timing constants: read / program / erase time
/// (microseconds), the bandwidth the NAND channels and the host link allow (MB/s), the page size, dies and channels.
pub fn write_performance(o: &mut [u8]) {
    let read_us = (T_READ_NS + ECC_DECODE_NS) / 1000;
    let chan_mbps = (NUM_CHANNELS as u64 * CHANNEL_MBPS as u64).min(HOST_LINK_MBPS as u64);
    // programs run on every die in parallel; the channel moves one page per PAGE_SIZE / CHANNEL_MBPS
    let prog_mbps = (NUM_DIES as u64 * PAGE_SIZE as u64 * 1000 / T_PROG_NS).min(chan_mbps); // bytes per ns * 1000 = MB/s
    let read_mbps = (NUM_DIES as u64 * PAGE_SIZE as u64 * 1000 / (T_READ_NS + ECC_DECODE_NS)).min(chan_mbps);
    put_u32(o, 0, 1); // structure version
    put_u32(o, 4, read_us as u32);
    put_u32(o, 8, (T_PROG_NS / 1000) as u32);
    put_u32(o, 12, (T_ERASE_NS / 1000) as u32);
    put_u32(o, 16, read_mbps as u32);
    put_u32(o, 20, prog_mbps as u32);
    put_u32(o, 24, PAGE_SIZE as u32);
    put_u32(o, 28, NUM_DIES as u32);
    put_u32(o, 32, NUM_CHANNELS as u32);
    put_u32(o, 36, HOST_LINK_MBPS);
}
pub const PERFORMANCE_LEN: usize = 64;

fn caps_dw0(sel: u32, fid: u8) -> Option<u32> {
    // (selects 0..=2 are values; 3 = capabilities: bit 1 namespace specific, bit 2 changeable)
    match sel {
        3 => Some(match fid {
            FID_NS_ADMIN_LABEL => 0b110,
            FID_PERFORMANCE => 0,
            _ => 0b100,
        }),
        _ => None,
    }
}

impl Ssd {
    fn misc_label_slot(&self, nsid: u32) -> Result<usize, NvmeStatus> {
        if nsid == 0 || nsid == NSID_ALL {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let k = crate::ns::ns_slot(nsid).ok_or(NvmeStatus::INVALID_NAMESPACE)?;
        self.ns_io(nsid).ok_or(NvmeStatus::INVALID_NAMESPACE)?;
        Ok(k)
    }

    fn plm_set_ok(cmd: &AdminCmd) -> bool {
        cmd.cdw11 == crate::logpages::NVM_SET_ID as u32
    }

    pub(crate) async fn admin_set_misc(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let fid = (cmd.cdw10 & 0xFF) as u8;
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let (v, m) = (cmd.cdw11, &self.nvme.misc);
        let bad = (NvmeStatus::INVALID_FIELD, 0);
        let ok = (NvmeStatus::SUCCESS, 0);
        match fid {
            FID_NOP_POWER_STATE => {
                if v >> 1 != 0 {
                    return bad;
                }
                m.noppme.set(v & 1 != 0);
                self.fw.bg.signal(());
            }
            FID_PLM_CONFIG => {
                if !Self::plm_set_ok(cmd) || cmd.cdw12 >> 1 != 0 {
                    return bad;
                }
                let on = cmd.cdw12 & 1 != 0;
                if on && !m.plm_enabled.get() {
                    m.plm_window.set(WINDOW_NON_DETERMINISTIC);
                }
                m.plm_enabled.set(on);
                self.fw.bg.signal(());
            }
            FID_PLM_WINDOW => {
                let ws = (cmd.cdw12 & 7) as u8;
                if v != crate::logpages::NVM_SET_ID as u32 || cmd.cdw12 >> 3 != 0 || !matches!(ws, WINDOW_DETERMINISTIC | WINDOW_NON_DETERMINISTIC) || !m.plm_enabled.get() {
                    return bad;
                }
                m.plm_window.set(ws);
                self.fw.bg.signal(());
            }
            FID_LBA_STATUS_ATTRS => {
                m.lsiri.set(v as u16);
                m.lsipi.set((v >> 16) as u16);
            }
            FID_SANITIZE_CONFIG => {
                if v >> 1 != 0 {
                    return bad;
                }
                m.ndas.set(v & 1 != 0);
            }
            FID_EG_EVENT_CONFIG => {
                if v & 0xFFFF != crate::idlists::ENDURANCE_GROUP_ID as u32 || v >> 24 != 0 || (v >> 16) as u8 & !(CW_SPARE | CW_RELIABILITY | CW_READ_ONLY) != 0 {
                    return bad;
                }
                m.eg_warn_enable.set((v >> 16) as u8);
            }
            FID_IOCS_PROFILE => {
                if v >> 9 != 0 || v as usize >= crate::idlists::combinations().1 {
                    return bad; // a combination index this build has
                }
                m.iocs_index.set(v as u16);
            }
            FID_SPINUP_CONTROL => {
                if v >> 1 != 0 {
                    return bad;
                }
                m.spinup.set(v & 1 != 0);
            }
            FID_POWER_LOSS_SIGNALING => {
                if v >> 4 != 0 || !matches!(v as u8, PLS_OFF | PLS_ON) {
                    return bad;
                }
                m.pls_mode.set(v as u8);
            }
            FID_NS_ADMIN_LABEL => {
                let k = match self.misc_label_slot(cmd.nsid) {
                    Ok(k) => k,
                    Err(s) => return (s, 0),
                };
                let r = self
                    .admin_data_in_with(cmd.prp1, cmd.prp2, LABEL_LEN, |d| {
                        let end = d.iter().position(|&b| b == 0).unwrap_or(LABEL_LEN);
                        if core::str::from_utf8(&d[..end]).is_err() || d[end..].iter().any(|&b| b != 0) {
                            return None; // UTF-8, NUL padded
                        }
                        let mut l = [0u8; LABEL_LEN];
                        l[..end].copy_from_slice(&d[..end]);
                        Some(l)
                    })
                    .await;
                match r {
                    Ok(Some(l)) => self.nvme.misc.labels.borrow_mut()[k] = l,
                    Ok(None) => return bad,
                    Err(s) => return (s, 0),
                }
            }
            _ => return bad, // FID_PERFORMANCE: read only
        }
        ok
    }

    pub(crate) async fn admin_get_misc(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let fid = (cmd.cdw10 & 0xFF) as u8;
        let sel = (cmd.cdw10 >> 8) & 7;
        if sel > 3 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let (v, m) = (cmd.cdw11, &self.nvme.misc);
        let cur = sel == 0;
        if let Some(c) = caps_dw0(sel, fid) {
            return (NvmeStatus::SUCCESS, c);
        }
        let dw0 = match fid {
            FID_NOP_POWER_STATE => (cur && m.noppme.get()) as u32,
            FID_PLM_CONFIG => {
                if !Self::plm_set_ok(cmd) {
                    return (NvmeStatus::INVALID_FIELD, 0);
                }
                (cur && m.plm_enabled.get()) as u32
            }
            FID_PLM_WINDOW => {
                if v != crate::logpages::NVM_SET_ID as u32 {
                    return (NvmeStatus::INVALID_FIELD, 0);
                }
                if cur { m.plm_window() as u32 } else { 0 }
            }
            FID_LBA_STATUS_ATTRS => {
                if cur { m.lsiri.get() as u32 | (m.lsipi.get() as u32) << 16 } else { 0 }
            }
            FID_SANITIZE_CONFIG => (cur && m.ndas.get()) as u32,
            FID_EG_EVENT_CONFIG => {
                if v & 0xFFFF != crate::idlists::ENDURANCE_GROUP_ID as u32 {
                    return (NvmeStatus::INVALID_FIELD, 0);
                }
                if cur { (m.eg_warn_enable.get() as u32) << 16 } else { 0 }
            }
            FID_IOCS_PROFILE => m.iocs_index.get() as u32,
            FID_SPINUP_CONTROL => (cur && m.spinup.get()) as u32,
            FID_POWER_LOSS_SIGNALING => {
                if cur { m.pls_mode.get() as u32 } else { 0 }
            }
            FID_NS_ADMIN_LABEL => {
                let k = match self.misc_label_slot(cmd.nsid) {
                    Ok(k) => k,
                    Err(s) => return (s, 0),
                };
                let l = if cur { self.nvme.misc.labels.borrow()[k] } else { [0; LABEL_LEN] };
                return match self.admin_data_out(cmd.prp1, cmd.prp2, &l).await {
                    Ok(()) => (NvmeStatus::SUCCESS, 0),
                    Err(s) => (s, 0),
                };
            }
            FID_PERFORMANCE => {
                if v & 0xFF != 0 {
                    return (NvmeStatus::INVALID_FIELD, 0); // attribute type 0 only
                }
                let mut p = [0u8; PERFORMANCE_LEN];
                write_performance(&mut p);
                return match self.admin_data_out(cmd.prp1, cmd.prp2, &p).await {
                    Ok(()) => (NvmeStatus::SUCCESS, 0),
                    Err(s) => (s, 0),
                };
            }
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        (NvmeStatus::SUCCESS, dw0)
    }

    // ---- effects ------------------------------------------------------------------------------------------

    /// Is non-urgent background work held right now (deterministic window, or a NOPS power state without the permissive mode)?
    pub(crate) fn bg_deferred(&self) -> bool {
        let m = &self.nvme.misc;
        if m.plm_window() == WINDOW_DETERMINISTIC {
            return true;
        }
        let ps = self.power_state_now() as usize;
        !m.noppme.get() && crate::power::POWER_STATES.get(ps).is_some_and(|d| d.nops)
    }

    /// Time the background task waits before it looks again while its work is held.
    pub(crate) const fn bg_hold_poll_ns() -> u64 {
        HOLD_POLL_NS
    }

    /// Should the LBA Status Information alert be raised now?  (Records the time when it is.)
    #[allow(dead_code)] // not wired to its feature yet (docs/CLIPPY.md)
    pub(crate) fn lsi_alert_due(&self) -> bool {
        let m = &self.nvme.misc;
        let now = crate::time::now_ns();
        let iv = m.lsi_interval_ns();
        if iv != 0 && m.lsi_last_alert.get().is_some_and(|t| now < t + iv) {
            return false;
        }
        m.lsi_last_alert.set(Some(now));
        true
    }

    /// A critical warning newly asserted: list the endurance group in log 0Fh and raise the notice, when the group's event config asks for it.
    #[allow(dead_code)] // not wired to its feature yet (docs/CLIPPY.md)
    pub(crate) fn eg_critical_warning(&self, rising: u8) {
        let m = &self.nvme.misc;
        if rising & m.eg_warn_enable.get() == 0 {
            return;
        }
        m.eg_event_pending.set(true);
        if self.nvme.features.borrow().async_event_config & AEC_EG_EVENT_NOTICE != 0 {
            self.raise_event(AET_NOTICE, AEI_NOTICE_EG_EVENT, crate::logpages::LID_ENDURANCE_GROUP_EVENTS);
        }
    }

    /// Sanitize with no deallocation: the Sanitize Config feature, or the command's NDAS bit (CDW10 bit 9).
    #[allow(dead_code)] // not wired to its feature yet (docs/CLIPPY.md)
    pub(crate) fn sanitize_no_dealloc(&self, cmd: &AdminCmd) -> bool {
        self.nvme.misc.ndas() || cmd.cdw10 >> 9 & 1 != 0
    }

    #[allow(dead_code)] // used with the `fdp` feature only
    pub(crate) fn ns_any_allocated(&self) -> bool {
        (1..=num_namespaces(self.nvme.version)).any(|n| self.ns_alloc_csi(n).is_some() && crate::ns::ns_managed(n))
    }

    /// The host side of the early power loss warning (a pin, in hardware): with Power Loss Signaling on, drain the write cache now.
    /// Returns whether the signal was acted on.
    pub async fn signal_power_loss(&self) -> bool {
        let m = &self.nvme.misc;
        if m.pls_mode.get() != PLS_ON {
            return false;
        }
        while self.fw.writes_in_flight.get() > 0 {
            crate::time::sleep_ns(1000).await;
        }
        crate::time::sleep_until_ns(self.fw.wbuf_drain_time()).await;
        m.pls_signals.set(m.pls_signals.get() + 1);
        true
    }

    // ---- host side ----------------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    pub async fn set_misc_feature(&self, fid: u8, cdw11: u32, cdw12: u32) -> NvmeStatus {
        self.admin(AdminCmd { cdw12, ..AdminCmd::set_features(fid, cdw11, false) }).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_misc_feature(&self, fid: u8, cdw11: u32) -> Result<u32, NvmeStatus> {
        let c = self.admin(AdminCmd { cdw11, ..AdminCmd::get_features(fid, 0) }).await;
        if c.status.is_success() { Ok(c.dw0) } else { Err(c.status) }
    }

    #[cfg(feature = "host")]
    pub async fn set_namespace_label(&self, nsid: u32, label: &str) -> NvmeStatus {
        let buf = self.admin_buf();
        let mut d = [0u8; LABEL_LEN];
        let n = label.len().min(LABEL_LEN);
        d[..n].copy_from_slice(&label.as_bytes()[..n]);
        self.host_copy_in(buf, &d);
        self.admin(AdminCmd { nsid, prp1: buf, ..AdminCmd::set_features(FID_NS_ADMIN_LABEL, 0, false) }).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_namespace_label(&self, nsid: u32) -> Result<alloc::string::String, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, LABEL_LEN, 0xEE);
        let c = self.admin(AdminCmd { nsid, prp1: buf, ..AdminCmd::get_features(FID_NS_ADMIN_LABEL, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let d = self.host_copy_out(buf, LABEL_LEN);
        let end = d.iter().position(|&b| b == 0).unwrap_or(LABEL_LEN);
        Ok(alloc::string::String::from_utf8_lossy(&d[..end]).into_owned())
    }

    #[cfg(feature = "host")]
    pub async fn get_performance_characteristics(&self) -> Result<[u8; PERFORMANCE_LEN], NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_PERFORMANCE, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(crate::util::bytes::get_array(&self.host_copy_out(buf, PERFORMANCE_LEN), 0))
    }
}

impl Ssd {
    /// Is command set `csi` part of the I/O command set combination chosen with FID 19h?
    pub(crate) fn iocs_enabled(&self, csi: u8) -> bool {
        let (v, n) = crate::idlists::combinations();
        let k = (self.nvme.misc.iocs_index.get() as usize).min(n - 1);
        v[k] >> csi & 1 != 0
    }
}
