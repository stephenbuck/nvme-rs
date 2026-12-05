//! `NVMe` admin queue processing, controller state and the host-side admin API.
//!
//! `NVMe` admin command set for Base Specification revisions 1.4 to 2.4 (see
//! `NvmeVersion`; revision-dependent behaviour is marked `version >=`).
//! Implemented: Identify (controller / namespace / active NS list /
//! namespace descriptors / 2.0+ command-set structures), Get Log Page (supported log
//! pages, error, SMART/health, firmware slot, commands supported & effects,
//! sanitize status), Set/Get Features (arbitration, power management,
//! temperature threshold, volatile write cache, number of queues, interrupt
//! coalescing, async event config), Create/Delete I/O CQ/SQ, Abort,
//! Asynchronous Event Request, Format NVM, Sanitize (block erase).
//! Anything else completes with *Invalid Command Opcode*.
//!
//! Task structure: one `admin_task` takes commands from the admin SQ channel
//! and runs them one at a time (like the I/O workers it shares the firmware
//! core timeline).  Async Event Requests are *parked* and completed later by
//! `raise_event`, from wherever the event is detected.  `irq_coalescer`
//! implements I/O completion interrupt coalescing.
//!
//! No `RefCell` borrow is held across an `.await`.
//!
//! Host-side calls that return `Result<_, NvmeStatus>` fail with the status the controller completed the command with; those returning
//! `Result<_, HostError>` fail at submission (queue full, controller not enabled).  That is the same for every one of them, so it is stated here
//! once and the individual functions do not repeat an `# Errors` section.

// The firmware constants, `NVMe` definitions and shared types are used all over this module (and which of them a given feature set needs differs), so the
// glob imports stay.  The narrowing casts take fields out of bounded NVMe dwords (opcodes, queue ids and sizes, page counts), which fit their targets.
#![allow(clippy::wildcard_imports, clippy::cast_possible_truncation, clippy::missing_errors_doc)]

use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::convert::Infallible;

use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

use crate::config::*;
#[cfg(feature = "cs")]
use crate::compute::CsState;
use crate::kv::KvState;
use crate::zns::ZnsState;
use crate::dma_drv::{DMA_CH_D2H, DMA_CH_H2D};
use crate::fw::Rm;
use crate::nvme::*;
use crate::ns::ns_managed;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns};
#[cfg(feature = "coalescing")]
use crate::time::sleep_until_ns;
use crate::types::*;
use crate::eg_event::FID_EG_EVENT_CONFIG;
use crate::iocs_profile::FID_IOCS_PROFILE;
use crate::lba_status_attrs::FID_LBA_STATUS_ATTRS;
use crate::nops::FID_NOP_POWER_STATE;
use crate::ns_label::FID_NS_ADMIN_LABEL;
use crate::performance::FID_PERFORMANCE;
use crate::plm::{FID_PLM_CONFIG, FID_PLM_WINDOW};
use crate::power_loss::FID_POWER_LOSS_SIGNALING;
use crate::sanitize_config::FID_SANITIZE_CONFIG;
use crate::spinup::FID_SPINUP_CONTROL;
use crate::{eg_event, iocs_profile, lba_status_attrs, nops, plm, power_loss, sanitize_config, spinup};

// ---------------------------------------------------------------------------
// Controller state
// ---------------------------------------------------------------------------

/// I/O submission queue as created by the host.
#[derive(Clone, Copy, Default, Debug)]
pub struct SqInfo {
    pub exists: bool,
    pub size: u16, // entries
    pub cqid: u16,
    pub prio: u8,
    pub outstanding: u16, // submitted, not yet completed by the firmware
}

/// I/O completion queue as created by the host.
#[derive(Clone, Copy, Default, Debug)]
pub struct CqInfo {
    pub exists: bool,
    pub size: u16,
    pub ien: bool,
    pub iv: u16,
    pub sq_count: u16, // SQs attached to this CQ
}

/// Current feature values: every dword feature that Set Features changes and a controller reset returns to its default (or its saved
/// value).  The miscellaneous ones (see "miscellaneous feature identifiers" below) follow the general ones.
#[derive(Clone, Copy, Debug)]
pub struct FeatState {
    pub arbitration: u32,
    pub power_state: u32,
    pub temp_over: [u16; 2],  // kelvin, over-temperature threshold: [composite, sensor 1]
    pub temp_under: [u16; 2], // kelvin, under-temperature threshold (0 = none)
    pub vwc: bool,           // volatile write cache enable
    pub nsq: u16,            // allocated I/O SQs
    pub ncq: u16,            // allocated I/O CQs
    pub irq_coalescing: u32, // THR (7:0, 0's based) | TIME (15:8, 100 us units)
    pub async_event_config: u32, // bits 4:0 = critical warnings that raise events
    pub write_atomicity_dn: bool, // Write Atomicity Normal: DN = writes may be stored block by block
    pub spm: u8,             // Software Progress Marker: pre-boot software load count
    pub hctm: u32,           // Host Controlled Thermal Management: TMT1 << 16 | TMT2 (kelvin)
    pub noppme: bool,        // 11h NOP Power State Config: permissive mode
    pub plm_enabled: bool,   // 13h Predictable Latency Mode enabled
    pub plm_window: u8,      // 14h Predictable Latency Mode window (WINDOW_*)
    pub lsiri: u16,          // 15h LBA Status Information report interval (100 ms)
    pub lsipi: u16,          // 15h LBA Status Information poll interval (100 ms)
    pub ndas: bool,          // 17h Sanitize Config: no deallocate after sanitize
    pub eg_warn_enable: u8,  // 18h critical warnings that raise an endurance group event
    pub iocs_index: u16,     // 19h I/O command set combination index
    pub spinup: bool,        // 1Ah Spinup Control
    pub pls_mode: u8,        // 1Bh Power Loss Signaling mode (PLS_*)
}

impl Default for FeatState {
    fn default() -> Self {
        FeatState {
            arbitration: 0,
            power_state: 0,
            temp_over: [TEMP_WARN_K; 2],
            temp_under: [0; 2],
            vwc: true,
            nsq: MAX_IO_QUEUES as u16,
            ncq: MAX_IO_QUEUES as u16,
            irq_coalescing: 0,
            async_event_config: 0,
            write_atomicity_dn: false,
            spm: 0,
            hctm: 0,
            noppme: false,
            plm_enabled: false,
            plm_window: plm::WINDOW_NONE,
            lsiri: 0,
            lsipi: 0,
            ndas: false,
            eg_warn_enable: 0,
            iocs_index: 0,
            spinup: false,
            pls_mode: power_loss::PLS_OFF,
        }
    }
}

impl FeatState {
    /// Feature value as reported by Get Features (`None` = unknown feature).
    fn get(&self, fid: u8) -> Option<u32> {
        Some(match fid {
            FID_ARBITRATION => self.arbitration,
            FID_POWER_MGMT => self.power_state,
            FID_TEMP_THRESHOLD => u32::from(self.temp_over[0]),
            FID_VOLATILE_WC => u32::from(self.vwc),
            FID_NUM_QUEUES => (u32::from(self.nsq) - 1) | ((u32::from(self.ncq) - 1) << 16),
            FID_IRQ_COALESCING => self.irq_coalescing,
            FID_ASYNC_EVENT_CFG => self.async_event_config,
            FID_SOFTWARE_PROGRESS => u32::from(self.spm),
            crate::thermal::FID_HCTM => self.hctm,
            FID_WRITE_ATOMICITY => u32::from(self.write_atomicity_dn),
            _ => return misc_get(self, fid),
        })
    }
}

// ---- miscellaneous feature identifiers -------------------------------------------------------------------
// One module each in src/features/, which owns the feature's dword layout and its get / set:
//
// | FID | Module | Feature |
// |---|---|---|
// | 11h | `nops` | NOP Power State Config |
// | 13h, 14h | `plm` | Predictable Latency Mode config and window |
// | 15h | `lba_status_attrs` | LBA Status Information Attributes |
// | 17h | `sanitize_config` | Sanitize Config |
// | 18h | `eg_event` | Endurance Group Event Config |
// | 19h | `iocs_profile` | I/O Command Set Profile |
// | 1Ah | `spinup` | Spinup Control |
// | 1Bh | `power_loss` | Power Loss Signaling Config |
// | 1Ch | `performance` | Performance Characteristics (read only) |
// | 1Fh | `ns_label` | Namespace Admin Label |
//
// (03h, 05h and 12h are in `errrec.rs`; 1Dh Flexible Data Placement is in `fdp.rs`.)
//
// FIDs, dword layouts and values are from memory of the NVMe specification and unverified; 1Bh, 1Ch and 1Fh are the least certain
// numbers.  The dword values are fields of `FeatState`, so they return to their defaults at a controller reset; the namespace labels belong
// to the namespace and are kept.  None of them is saveable (Set Features with the Save bit completes Feature Not Saveable).

/// One of the miscellaneous feature identifiers (always built).
#[must_use]
pub const fn is_misc_fid(fid: u8) -> bool {
    matches!(
        fid,
        FID_NOP_POWER_STATE | FID_PLM_CONFIG | FID_PLM_WINDOW | FID_LBA_STATUS_ATTRS | FID_SANITIZE_CONFIG | FID_EG_EVENT_CONFIG | FID_IOCS_PROFILE | FID_SPINUP_CONTROL | FID_POWER_LOSS_SIGNALING | FID_NS_ADMIN_LABEL | FID_PERFORMANCE
    )
}

/// The miscellaneous feature identifiers.
pub const MISC_FIDS: [u8; 11] = [FID_NOP_POWER_STATE, FID_PLM_CONFIG, FID_PLM_WINDOW, FID_LBA_STATUS_ATTRS, FID_SANITIZE_CONFIG, FID_EG_EVENT_CONFIG, FID_IOCS_PROFILE, FID_SPINUP_CONTROL, FID_POWER_LOSS_SIGNALING, FID_NS_ADMIN_LABEL, FID_PERFORMANCE];

/// Get Features select 3 for the features whose capabilities differ from "changeable" (bit 1 namespace specific, bit 2 changeable).
pub(crate) const fn misc_capabilities(fid: u8) -> Option<u32> {
    match fid {
        FID_NS_ADMIN_LABEL => Some(0b110),
        FID_PERFORMANCE => Some(0),
        _ => None,
    }
}

/// The current dword value of a miscellaneous value feature (`None`: not one of them).
pub(crate) fn misc_get(f: &FeatState, fid: u8) -> Option<u32> {
    Some(match fid {
        FID_NOP_POWER_STATE => nops::get(f),
        FID_PLM_CONFIG => plm::get_config(f),
        FID_PLM_WINDOW => plm::get_window(f),
        FID_LBA_STATUS_ATTRS => lba_status_attrs::get(f),
        FID_SANITIZE_CONFIG => sanitize_config::get(f),
        FID_EG_EVENT_CONFIG => eg_event::get(f),
        FID_IOCS_PROFILE => iocs_profile::get(f),
        FID_SPINUP_CONTROL => spinup::get(f),
        FID_POWER_LOSS_SIGNALING => power_loss::get(f),
        FID_NS_ADMIN_LABEL | FID_PERFORMANCE => 0, // the value is in a data buffer
        _ => return None,
    })
}

/// Are Get Features' CDW11 selectors valid for `fid` (the NVM set, the endurance group)?
pub(crate) fn misc_get_ok(fid: u8, cmd: &AdminCmd) -> bool {
    match fid {
        FID_PLM_CONFIG | FID_PLM_WINDOW => plm::get_ok(cmd),
        FID_EG_EVENT_CONFIG => eg_event::get_ok(cmd),
        _ => true,
    }
}

/// Set Features of a miscellaneous value feature: `false` is Invalid Field (also for the read-only and buffer features).
pub(crate) fn misc_set(f: &mut FeatState, fid: u8, cmd: &AdminCmd) -> bool {
    match fid {
        FID_NOP_POWER_STATE => nops::set(f, cmd),
        FID_PLM_CONFIG => plm::set_config(f, cmd),
        FID_PLM_WINDOW => plm::set_window(f, cmd),
        FID_LBA_STATUS_ATTRS => lba_status_attrs::set(f, cmd),
        FID_SANITIZE_CONFIG => sanitize_config::set(f, cmd),
        FID_EG_EVENT_CONFIG => eg_event::set(f, cmd),
        FID_IOCS_PROFILE => iocs_profile::set(f, cmd),
        FID_SPINUP_CONTROL => spinup::set(f, cmd),
        FID_POWER_LOSS_SIGNALING => power_loss::set(f, cmd),
        _ => false,
    }
}

#[cfg(feature = "host")]
impl Ssd {
    pub async fn set_misc_feature(&self, fid: u8, cdw11: u32, cdw12: u32) -> NvmeStatus {
        self.admin(AdminCmd { cdw12, ..AdminCmd::set_features(fid, cdw11, false) }).await.status
    }

    pub async fn get_misc_feature(&self, fid: u8, cdw11: u32) -> Result<u32, NvmeStatus> {
        let c = self.admin(AdminCmd { cdw11, ..AdminCmd::get_features(fid, 0) }).await;
        if c.status.is_success() { Ok(c.dw0) } else { Err(c.status) }
    }
}

/// SMART counters.  Persist across power cycles (a real drive keeps them in NAND).
#[derive(Clone, Copy, Debug, Default)]
pub struct Smart {
    pub host_reads: u64,
    pub host_writes: u64,
    pub bytes_read: u64,
    pub bytes_written: u64,
    pub media_errors: u64,
    pub power_cycles: u64,
    pub unsafe_shutdowns: u64,
    /// A Sanitize has completed at least once.
    pub san_ran: bool,
    /// CDW10 of the most recent Sanitize command (Sanitize Status log SCDW10).
    pub san_cdw10: u32,
    /// Global Data Erased: no host data written since fabrication / the last sanitize.
    pub gde: bool,
    /// Time with WCTEMP <= composite temperature < CCTEMP, and with it >= CCTEMP (nanoseconds).
    pub warn_temp_ns: u64,
    pub crit_temp_ns: u64,
}

impl Smart {
    #[must_use]
    pub fn first_boot() -> Self {
        Smart { power_cycles: 1, gde: true, ..Default::default() }
    }
}

/// Sequential writer over a PRP pool page: the output of an admin command is assembled in place.  Bytes beyond the end of the
/// page are dropped and make `overflowed()` true.
pub(crate) struct PageW<'a> {
    b: &'a mut [u8],
    n: usize,
    over: bool,
}

#[allow(dead_code)] // which writers a build needs depends on its features
impl<'a> PageW<'a> {
    pub(crate) fn new(b: &'a mut [u8]) -> Self {
        PageW { b, n: 0, over: false }
    }
    /// Bytes written so far.
    pub(crate) fn len(&self) -> usize {
        self.n
    }
    pub(crate) fn overflowed(&self) -> bool {
        self.over
    }
    pub(crate) fn bytes(&mut self, d: &[u8]) {
        if self.n + d.len() > self.b.len() {
            self.over = true;
            return;
        }
        self.b[self.n..self.n + d.len()].copy_from_slice(d);
        self.n += d.len();
    }
    pub(crate) fn u8(&mut self, v: u8) {
        self.bytes(&[v]);
    }
    pub(crate) fn u16(&mut self, v: u16) {
        self.bytes(&v.to_le_bytes());
    }
    pub(crate) fn u32(&mut self, v: u32) {
        self.bytes(&v.to_le_bytes());
    }
    pub(crate) fn u64(&mut self, v: u64) {
        self.bytes(&v.to_le_bytes());
    }
    /// Skip `n` (zero) bytes.
    pub(crate) fn skip(&mut self, n: usize) {
        if self.n + n > self.b.len() {
            self.over = true;
        } else {
            self.n += n;
        }
    }
    /// The bytes written so far, for patching.
    pub(crate) fn written(&mut self) -> &mut [u8] {
        &mut self.b[..self.n]
    }
    /// The whole page (for in-place builders that write at fixed offsets).
    pub(crate) fn raw(&mut self) -> &mut [u8] {
        &mut *self.b
    }
}

pub struct NvmeCtl {
    pub(crate) admin_sq: Channel<Rm, AdminCmd, ADMIN_QUEUE_DEPTH>,
    pub(crate) admin_cpl: [Signal<Rm, AdminCqe>; ADMIN_QUEUE_DEPTH],
    pub(crate) admin_cid_used: RefCell<[bool; ADMIN_QUEUE_DEPTH]>,
    pub(crate) admin_outstanding: Cell<usize>,
    /// The admin task is running a command (controller reset waits for it).
    pub(crate) admin_busy: Cell<bool>,
    pub(crate) host_buf: Cell<Option<u64>>, // host data buffer for the convenience API

    pub(crate) sqs: RefCell<[SqInfo; MAX_IO_QUEUES + 1]>, // index = QID (0 unused)
    pub(crate) cqs: RefCell<[CqInfo; MAX_IO_QUEUES + 1]>,
    pub features: RefCell<FeatState>,
    pub smart: RefCell<Smart>,

    pub(crate) critical_warning: Cell<u8>,
    err_log: RefCell<Vec<ErrorLogEntry>>, // oldest first, at most 64
    err_count: Cell<u64>,
    temp_override: Cell<Option<u16>>,

    pub(crate) aer_waiting: RefCell<Vec<(u16, u64)>>, // parked AER commands: (cid, submit_ns)
    pub(crate) aer_events: RefCell<Vec<u32>>,         // events waiting for an AER command
    aer_masked: Cell<u8>,                  // event types masked until their log is read

    #[cfg(feature = "coalescing")]
    irq_pending: RefCell<Vec<(Cqe, u64, u16)>>, // completions held by interrupt coalescing
    #[cfg(feature = "coalescing")]
    irq_deadline: Cell<u64>,
    #[cfg(feature = "coalescing")]
    irq_kick: Signal<Rm, ()>,
    format_busy: Cell<bool>,
    /// Formats running on any controller of the subsystem (`Subsystem::fmt_active`).
    fmt_shared: Rc<Cell<u32>>,
    #[cfg(feature = "sanitize")]
    san_start: Cell<u64>, // running sanitize: [start, end) in ns (empty = none)
    /// The last namespace sanitize: (NSID, its CDW10, no user data written to the namespace since).  NSID 0 = none.
    pub(crate) san_ns: Cell<(u32, u32, bool)>,
    /// GENCTR of the Sanitize Namespace Status List (7Fh): counts changes of its completed list.
    pub(crate) san_ns_gen: Cell<u64>,
    pub(crate) san_end: Cell<u64>,
    /// `NVMe` revision this controller claims (fixed for its lifetime).
    pub version: NvmeVersion,
    /// Computational Programs / Subsystem Local Memory command set state.
    #[cfg(feature = "cs")]
    pub(crate) cs: Rc<CsState>,
    /// Key Value command set state (persistent across power cycles).
    pub(crate) kv: Rc<KvState>,
    /// Zoned Namespace command set state (persistent across power cycles).
    pub(crate) zns: Rc<ZnsState>,
    /// Firmware slots and update state (slots persist across power cycles).
    pub(crate) fwu: crate::fwupdate::FwUpdState,
    /// Vendor specific command handlers (RAM; built-ins come back after a power cycle).
    #[cfg(feature = "vendor")]
    pub(crate) vendor: crate::vendor::VendorState,
    /// Timestamp feature (see `timestamp.rs`).
    pub(crate) ts: crate::timestamp::TsState,
    /// Keep Alive (see `keepalive.rs`).
    pub(crate) ka: crate::keepalive::KaState,
    /// Power states and APST (see `power.rs`).
    pub(crate) ps: crate::power::PowerState,
    /// Live migration (see `migrate.rs`).
    pub(crate) mig: crate::migrate::MigState,
    /// I/O queue pairs the controller offers (a secondary controller has what it was assigned).
    pub(crate) qmax: Cell<u16>,
    /// Virtualization management (see `virt.rs`).
    pub(crate) virt: crate::virt::VirtState,
    /// MSI-X capability (see `msix.rs`).
    pub(crate) msix: crate::msix::MsixState,
    /// I/O rate limits (see `ratelimit.rs`).
    #[cfg(feature = "ratelimit")]
    pub(crate) rate: crate::ratelimit::RateState,
    pub(crate) dbbuf: crate::dbbuf::DbBuf,
    pub(crate) arb: crate::arb::Arb,
    #[cfg(feature = "virt")]
    pub(crate) sriov: crate::sriov::SrIovState,
    pub(crate) dir: crate::directive::DirState,
    pub(crate) thermal: crate::thermal::ThermalState,
    #[cfg(feature = "lockdown")]
    pub(crate) lockdown: crate::lockdown::LockdownState,
    #[cfg(feature = "rsv")]
    pub(crate) rsv: Rc<crate::rsv::RsvState>,
    #[cfg(feature = "cmb")]
    pub(crate) cmb: crate::cmb::CmbState,
    #[cfg(feature = "pmr")]
    pub(crate) pmr: crate::pmr::PmrState,
    #[cfg(feature = "hmb")]
    pub(crate) hmb: crate::hmb::HmbState,
    #[cfg(feature = "sgl")]
    pub(crate) sgl: crate::sgl::SglState,
    #[cfg(feature = "tcp")]
    pub(crate) tcp: crate::nvmetcp::TcpState,
    #[cfg(feature = "rdma")]
    pub(crate) rdma: crate::nvmerdma::RdmaState,
    pub(crate) sf: crate::savefeat::SaveState,
    pub(crate) err: crate::errrec::ErrRecState,
    /// 1Fh Namespace Admin Label of every namespace (kept through a controller reset).
    pub(crate) ns_labels: crate::ns_label::NsLabels,
    /// When the LBA Status Information alert (FID 15h) was last raised.
    pub(crate) lsi_last_alert: Cell<Option<u64>>,
    /// Endurance group 1 is listed in log 0Fh (FID 18h).
    pub(crate) eg_event_pending: Cell<bool>,
    /// Power loss signals acted on (FID 1Bh).
    pub(crate) pls_signals: Cell<u32>,
    #[cfg(feature = "fdp")]
    pub(crate) fdp: Rc<crate::fdp::FdpState>,
    #[cfg(feature = "nswp")]
    pub(crate) nswp: Rc<crate::nswp::NswpState>,
    #[cfg(feature = "hbs")]
    pub(crate) hbs: crate::hbs::HbsState,
    #[cfg(feature = "bootpart")]
    pub(crate) bp: crate::bootpart::BootPart,
    #[cfg(feature = "pel")]
    pub(crate) pel: crate::pel::PelState,
    #[cfg(feature = "otp")]
    pub(crate) otp: crate::otp::OtpState,
    #[cfg(feature = "rot")]
    pub(crate) rot: crate::rot::RotState,
    #[cfg(feature = "pcie")]
    pub(crate) pcie: crate::pcie::PcieState,
    /// Interrupt Vector Configuration: bit `v` set = interrupt coalescing disabled for vector `v`.
    pub(crate) ivcd: Cell<u32>,
}

impl core::fmt::Debug for NvmeCtl {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("NvmeCtl").finish_non_exhaustive()
    }
}

impl NvmeCtl {
    /// Controller reset: forget queued and masked asynchronous events.
    pub(crate) fn reset_events(&self) {
        self.aer_events.borrow_mut().clear();
        self.aer_masked.set(0);
    }

    pub fn new(smart: Smart, version: NvmeVersion, sub: &crate::subsystem::Subsystem) -> Self {
        let mut sqs = [SqInfo::default(); MAX_IO_QUEUES + 1];
        let mut cqs = [CqInfo::default(); MAX_IO_QUEUES + 1];
        // Queue pair 1 exists at boot, as if a driver had already set it up
        // (so plain `Ssd::read/write` work); admin commands can delete/recreate it.
        sqs[1] = SqInfo { exists: true, size: QUEUE_DEPTH as u16, cqid: 1, prio: 0, outstanding: 0 };
        cqs[1] = CqInfo { exists: true, size: QUEUE_DEPTH as u16, ien: true, iv: 1, sq_count: 1 };
        NvmeCtl {
            admin_sq: Channel::new(),
            admin_cpl: core::array::from_fn(|_| Signal::new()),
            admin_cid_used: RefCell::new([false; ADMIN_QUEUE_DEPTH]),
            admin_outstanding: Cell::new(0),
            admin_busy: Cell::new(false),
            host_buf: Cell::new(None),
            sqs: RefCell::new(sqs),
            cqs: RefCell::new(cqs),
            features: RefCell::new(FeatState::default()),
            smart: RefCell::new(smart),
            critical_warning: Cell::new(0),
            err_log: RefCell::new(Vec::with_capacity(64)), // never grows past 64 (the oldest entry is dropped first)
            err_count: Cell::new(0),
            temp_override: Cell::new(None),
            aer_waiting: RefCell::new(Vec::new()),
            aer_events: RefCell::new(Vec::with_capacity(16)),
            aer_masked: Cell::new(0),
            #[cfg(feature = "coalescing")]
            irq_pending: RefCell::new(Vec::new()),
            #[cfg(feature = "coalescing")]
            irq_deadline: Cell::new(0),
            #[cfg(feature = "coalescing")]
            irq_kick: Signal::new(),
            format_busy: Cell::new(false),
            fmt_shared: sub.fmt_active.clone(),
            #[cfg(feature = "sanitize")]
            san_start: Cell::new(0),
            san_ns: Cell::new((0, 0, false)),
            san_ns_gen: Cell::new(0),
            san_end: Cell::new(0),
            version,
            ts: crate::timestamp::TsState::new(),
            ka: crate::keepalive::KaState::new(),
            ps: crate::power::PowerState::new(),
            mig: crate::migrate::MigState::new(),
            qmax: Cell::new(MAX_IO_QUEUES as u16),
            virt: crate::virt::VirtState::new(),
            msix: crate::msix::MsixState::new(),
            #[cfg(feature = "ratelimit")]
            rate: crate::ratelimit::RateState::new(),
            dbbuf: crate::dbbuf::DbBuf::new(),
            arb: crate::arb::Arb::new(),
            #[cfg(feature = "virt")]
            sriov: crate::sriov::SrIovState::new(),
            dir: crate::directive::DirState::new(sub.dir.clone()),
            thermal: crate::thermal::ThermalState::new(),
            #[cfg(feature = "lockdown")]
            lockdown: crate::lockdown::LockdownState::new(),
            #[cfg(feature = "rsv")]
            rsv: sub.rsv.clone(),
            #[cfg(feature = "cmb")]
            cmb: crate::cmb::CmbState::new(),
            #[cfg(feature = "pmr")]
            pmr: crate::pmr::PmrState::new(),
            #[cfg(feature = "hmb")]
            hmb: crate::hmb::HmbState::new(),
            #[cfg(feature = "sgl")]
            sgl: crate::sgl::SglState::new(),
            #[cfg(feature = "tcp")]
            tcp: crate::nvmetcp::TcpState::new(),
            #[cfg(feature = "rdma")]
            rdma: crate::nvmerdma::RdmaState::new(),
            sf: crate::savefeat::SaveState::new(),
            err: crate::errrec::ErrRecState::new(),
            ns_labels: crate::ns_label::NsLabels::new(),
            lsi_last_alert: Cell::new(None),
            eg_event_pending: Cell::new(false),
            pls_signals: Cell::new(0),
            #[cfg(feature = "fdp")]
            fdp: sub.fdp.clone(),
            #[cfg(feature = "nswp")]
            nswp: sub.nswp.clone(),
            #[cfg(feature = "hbs")]
            hbs: crate::hbs::HbsState::new(),
            #[cfg(feature = "bootpart")]
            bp: crate::bootpart::BootPart::new(),
            #[cfg(feature = "pel")]
            pel: crate::pel::PelState::new(),
            #[cfg(feature = "otp")]
            otp: crate::otp::OtpState::new(),
            #[cfg(feature = "rot")]
            rot: crate::rot::RotState::new(),
            #[cfg(feature = "pcie")]
            pcie: crate::pcie::PcieState::new(),
            ivcd: Cell::new(0),
            #[cfg(feature = "cs")]
            cs: sub.cs.clone(),
            kv: sub.kv.clone(),
            zns: sub.zns.clone(),
            fwu: crate::fwupdate::FwUpdState::new(),
            #[cfg(feature = "vendor")]
            vendor: crate::vendor::VendorState::new(),
        }
    }

    /// Does a running sanitize reject this I/O command?  Everything except,
    /// from 2.0 (ECN007), a Flush while the volatile write cache is disabled.
    pub(crate) fn sanitize_blocks(&self, op: Op) -> bool {
        if !self.sanitize_active() {
            return false;
        }
        let flush_ok = op == Op::Flush
            && self.version >= NvmeVersion::V2_0
            && !self.features.borrow().vwc;
        !flush_ok
    }

    /// A Sanitize operation is running right now.
    pub(crate) fn sanitize_active(&self) -> bool {
        now_ns() < self.san_end.get()
    }

    pub(crate) fn format_busy_begin(&self) {
        if !self.format_busy.replace(true) {
            self.fmt_shared.set(self.fmt_shared.get() + 1);
        }
    }
    pub(crate) fn format_busy_clear(&self) {
        if self.format_busy.replace(false) {
            self.fmt_shared.set(self.fmt_shared.get() - 1);
        }
    }
    pub(crate) fn format_busy(&self) -> bool {
        self.format_busy.get() || self.fmt_shared.get() > 0
    }

    /// Record a failed I/O command in the Error Information log.
    fn log_error(&self, sqe: &Sqe, status: Status) {
        self.push_error(sqe.qid, sqe.cid, status.to_nvme(), sqe.lba, sqe.nsid);
    }

    /// Record a failed admin command (SQ 0; no LBA).
    fn log_admin_error(&self, cmd: &AdminCmd, status: NvmeStatus) {
        self.push_error(0, cmd.cid, status, 0, cmd.nsid);
    }

    /// Append an entry to the Error Information log (the oldest of 64 is dropped) and count it.
    fn push_error(&self, sqid: u16, cid: u16, status: NvmeStatus, lba: u64, nsid: u32) {
        let n = self.err_count.get() + 1;
        self.err_count.set(n);
        let mut l = self.err_log.borrow_mut();
        if l.len() >= 64 {
            l.remove(0);
        }
        l.push(ErrorLogEntry { error_count: n, sqid, cid, status_field: status.field(), lba, nsid });
    }
}

// ---------------------------------------------------------------------------
// Firmware side
// ---------------------------------------------------------------------------

impl Ssd {
    /// The admin queue task: runs admin commands one at a time.
    pub async fn admin_task(&self) -> Infallible {
        loop {
            // with reservations another controller can wake this one to raise a Reservation Log Page Available event
            #[cfg(feature = "rsv")]
            let cmd = match embassy_futures::select::select(self.nvme.admin_sq.receive(), self.rsv_wait_wake()).await {
                embassy_futures::select::Either::First(c) => c,
                embassy_futures::select::Either::Second(()) => {
                    self.rsv_flush_aen();
                    continue;
                }
            };
            #[cfg(not(feature = "rsv"))]
            let cmd = self.nvme.admin_sq.receive().await;
            self.dbbuf_sq_fetch(0);
            self.nvme.admin_busy.set(true);
            {
                let _wd = self.watchdog_busy(crate::watchdog::WD_ADMIN);
                self.admin_process(cmd).await;
            }
            self.nvme.admin_busy.set(false);
        }
    }

    #[allow(clippy::too_many_lines)] // one flat dispatch on the opcode
    async fn admin_process(&self, cmd: AdminCmd) {
        self.ps_wait_awake().await;
        self.led.kick();

        #[cfg(feature = "pel")]
        self.pel_admin_before(&cmd);
        let (status, dw0) = match cmd.opcode {
            _ if self.lockdown_admin_blocked(&cmd) => (NvmeStatus::LOCKDOWN_PROHIBITED, 0),
            _ if !crate::optional::admin_opcode_enabled(cmd.opcode) => (NvmeStatus::INVALID_OPCODE, 0),
            OP_SET_FEATURES | OP_GET_FEATURES if !crate::optional::fid_enabled((cmd.cdw10 & 0xFF) as u8) => (NvmeStatus::INVALID_FIELD, 0),
            #[cfg(feature = "fdp")]
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::fdp::FID_FDP => self.admin_set_fdp(&cmd),
            #[cfg(feature = "fdp")]
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::fdp::FID_FDP => self.admin_get_fdp(&cmd),
            #[cfg(feature = "fdp")]
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::fdp::FID_FDP_EVENTS => self.admin_set_fdp_events(&cmd).await,
            #[cfg(feature = "fdp")]
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::fdp::FID_FDP_EVENTS => self.admin_get_fdp_events(&cmd).await,
            crate::lockdown::OP_LOCKDOWN => self.admin_lockdown(&cmd),
            OP_IDENTIFY => self.admin_identify(&cmd).await,
            OP_GET_LOG_PAGE => self.admin_get_log_page(&cmd).await,
            OP_SET_FEATURES if cmd.cdw10 >> 31 != 0 && crate::savefeat::replayable((cmd.cdw10 & 0xFF) as u8) => self.admin_set_saved(&cmd),
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::keepalive::FID_KATO => self.admin_set_kato(&cmd),
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::keepalive::FID_KATO => self.admin_get_kato(&cmd),
            OP_KEEP_ALIVE => self.admin_keep_alive(&cmd),
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::thermal::FID_HCTM => self.admin_set_hctm(&cmd),
            crate::mctp::OP_NVME_MI_SEND if cfg!(feature = "mctp") => self.admin_mi_send(&cmd).await,
            crate::mctp::OP_NVME_MI_RECEIVE if cfg!(feature = "mctp") => self.admin_mi_receive(&cmd).await,
            crate::directive::OP_DIRECTIVE_SEND => self.admin_directive_send(&cmd).await,
            crate::directive::OP_DIRECTIVE_RECEIVE => self.admin_directive_receive(&cmd).await,
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == FID_IRQ_VECTOR_CONFIG => self.admin_set_ivc(&cmd),
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == FID_IRQ_VECTOR_CONFIG => self.admin_get_ivc(&cmd),
            crate::dbbuf::OP_DBBUF_CONFIG => self.admin_dbbuf_config(&cmd),
            crate::lbastatus::OP_GET_LBA_STATUS => self.admin_get_lba_status(&cmd).await,
            #[cfg(feature = "ratelimit")]
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::ratelimit::FID_RATE_LIMIT => self.admin_set_rate_limit(&cmd).await,
            #[cfg(feature = "ratelimit")]
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::ratelimit::FID_RATE_LIMIT => self.admin_get_rate_limit(&cmd).await,
            OP_CROSS_CONTROLLER_RESET => self.admin_cross_reset(&cmd),
            OP_VIRT_MGMT => self.admin_virt_mgmt(&cmd),
            OP_MIGRATION_SEND => self.admin_migration_send(&cmd).await,
            OP_MIGRATION_RECEIVE => self.admin_migration_receive(&cmd).await,
            OP_TRACK_SEND => self.admin_track_send(&cmd),
            OP_TRACK_RECEIVE => self.admin_track_receive(&cmd).await,
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::errrec::FID_ERROR_RECOVERY => self.admin_set_error_recovery(&cmd),
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::errrec::FID_ERROR_RECOVERY => self.admin_get_error_recovery(&cmd),
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::errrec::FID_READ_RECOVERY_LEVEL => self.admin_set_read_recovery(&cmd),
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::errrec::FID_READ_RECOVERY_LEVEL => self.admin_get_read_recovery(&cmd),
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::errrec::FID_LBA_RANGE_TYPE => self.admin_set_lba_range_type(&cmd).await,
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::errrec::FID_LBA_RANGE_TYPE => self.admin_get_lba_range_type(&cmd).await,
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::power::FID_APST => self.admin_set_apst_cmd(&cmd).await,
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::power::FID_APST => self.admin_get_apst_cmd(&cmd).await,
            #[cfg(feature = "rsv")]
            OP_SET_FEATURES if matches!((cmd.cdw10 & 0xFF) as u8, crate::rsv::FID_HOST_ID | crate::rsv::FID_RSV_NOTIFY_MASK | crate::rsv::FID_RSV_PERSIST) => self.admin_set_rsv_feature(&cmd).await,
            #[cfg(feature = "rsv")]
            OP_GET_FEATURES if matches!((cmd.cdw10 & 0xFF) as u8, crate::rsv::FID_HOST_ID | crate::rsv::FID_RSV_NOTIFY_MASK | crate::rsv::FID_RSV_PERSIST) => self.admin_get_rsv_feature(&cmd).await,
            #[cfg(feature = "nswp")]
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::nswp::FID_NS_WRITE_PROTECT => self.admin_set_nswp(&cmd),
            #[cfg(feature = "nswp")]
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::nswp::FID_NS_WRITE_PROTECT => self.admin_get_nswp(&cmd),
            #[cfg(feature = "hbs")]
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::hbs::FID_HOST_BEHAVIOR => self.admin_set_hbs(&cmd).await,
            #[cfg(feature = "hbs")]
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::hbs::FID_HOST_BEHAVIOR => self.admin_get_hbs(&cmd).await,
            #[cfg(feature = "hmb")]
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::hmb::FID_HMB => self.admin_set_hmb(&cmd),
            #[cfg(feature = "hmb")]
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::hmb::FID_HMB => self.admin_get_hmb(&cmd).await,
            OP_SET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::timestamp::FID_TIMESTAMP => self.admin_set_timestamp(&cmd).await,
            OP_GET_FEATURES if (cmd.cdw10 & 0xFF) as u8 == crate::timestamp::FID_TIMESTAMP => self.admin_get_timestamp(&cmd).await,
            OP_SET_FEATURES => {
                let mut r = self.admin_set_features(&cmd).await;
                if (cmd.cdw10 & 0xFF) as u8 == FID_KV_CONFIG && r.0 == NvmeStatus::SUCCESS {
                    if let Err(e) = self.kv_persist_cfg(cmd.nsid).await {
                        r = (e, 0); // the setting is in RAM but not on the flash
                    }
                }
                // a saved feature completes only when it is in NOR
                if (cmd.cdw10 >> 31) != 0 && r.0 == NvmeStatus::SUCCESS && self.nor_sync().await.is_err() {
                    (NvmeStatus::INTERNAL_ERROR, 0)
                } else {
                    r
                }
            }
            OP_GET_FEATURES => self.admin_get_features(&cmd).await,
            OP_CREATE_IOCQ => self.admin_create_cq(&cmd),
            OP_CREATE_IOSQ => self.admin_create_sq(&cmd),
            OP_DELETE_IOSQ => self.admin_delete_sq(&cmd).await,
            OP_DELETE_IOCQ => self.admin_delete_cq(&cmd),
            OP_ABORT => self.admin_abort(&cmd),
            OP_FW_DOWNLOAD => self.admin_fw_download(&cmd).await,
            OP_FW_COMMIT => self.admin_fw_commit(&cmd).await,
            OP_FORMAT_NVM => self.admin_format(&cmd).await,
            OP_NS_MGMT if self.nvme.version >= NvmeVersion::V2_0 => self.admin_ns_mgmt(&cmd).await,
            OP_NS_ATTACH if self.nvme.version >= NvmeVersion::V2_0 => self.admin_ns_attach(&cmd).await,
            #[cfg(feature = "sanitize")]
            OP_SANITIZE => self.admin_sanitize(&cmd).await,
            #[cfg(all(feature = "sanitize", feature = "crypto-erase"))]
            OP_SANITIZE_NS if self.nvme.version >= NvmeVersion::V2_3 => self.admin_sanitize_ns(&cmd).await,
            OP_DEVICE_SELF_TEST => self.admin_selftest(&cmd),
            OP_SECURITY_SEND if cfg!(feature = "tcg") => self.admin_security_send(&cmd).await,
            OP_SECURITY_RECEIVE if cfg!(feature = "tcg") => self.admin_security_receive(&cmd).await,
            OP_LOAD_PROGRAM if cfg!(feature = "cs") && self.nvme.version >= NvmeVersion::V2_0 => self.cp_admin_load(&cmd).await,
            OP_PROGRAM_ACTIVATION if cfg!(feature = "cs") && self.nvme.version >= NvmeVersion::V2_0 => self.cp_admin_activation(&cmd),
            OP_MEMORY_RANGE_SET_MGMT if cfg!(feature = "cs") && self.nvme.version >= NvmeVersion::V2_0 => self.cp_admin_mrs(&cmd).await,
            OP_ASYNC_EVENT_REQUEST => {
                if let Some(r) = self.admin_aer(&cmd) {
                    r
                } else {
                    self.ps_check_idle(); // a parked request is not activity
                    return; // parked: completes when an event occurs
                }
            }
            op if op >= crate::vendor::VENDOR_ADMIN_MIN => self.vendor_admin(&cmd).await,
            _ => (NvmeStatus::INVALID_OPCODE, 0),
        };
        if status.is_success() {
            debug!("admin opcode {} ok", cmd.opcode);
        } else {
            warn!("admin opcode {} failed: sct {} sc {} dnr {}", cmd.opcode, status.sct, status.sc, status.dnr);
            // as for I/O, a command turned away because a sanitize is running is not an error of its own
            if status != NvmeStatus::SANITIZE_IN_PROGRESS {
                self.nvme.log_admin_error(&cmd, status);
            }
        }
        #[cfg(feature = "pel")]
        if status.is_success() {
            self.pel_admin_after(&cmd, dw0);
        }
        if status.is_success() && matches!(cmd.opcode, OP_FORMAT_NVM | OP_SANITIZE | OP_SANITIZE_NS | OP_NS_MGMT) {
            self.migrate_mark_full();
        }
        self.ext_admin_done(&cmd, status);
        self.admin_post(cmd.cid, status, dw0, cmd.submit_ns);
    }

    /// Post an admin completion (the admin "interrupt"; never coalesced).
    pub(crate) fn admin_post(&self, cid: u16, status: NvmeStatus, dw0: u32, submit_ns: u64) {
        self.led.kick();
        let cqe = AdminCqe { cid, dw0, status, latency_ns: now_ns() - submit_ns };
        self.dbbuf_cq_post(cid, true);
        self.nvme.admin_cpl[cid as usize].signal(cqe);
        #[cfg(feature = "tcp")]
        self.tcp_admin_posted();
        self.msix_fire(0);
    }

    /// Take a zeroed PRP pool page to assemble an admin command's output in (no heap buffer).  Hand it to
    /// [`admin_page_send`](Self::admin_page_send) with the number of bytes written; the page returns to the pool when dropped.
    pub(crate) async fn admin_page_begin(&self) -> crate::prp::PoolPage<'_> {
        self.admin_pages_begin(PAGE_SIZE).await
    }

    /// [`admin_page_begin`](Self::admin_page_begin) for output of up to `len` bytes: a zeroed run of adjacent pool pages
    /// (at most [`ADMIN_XFER_MAX`]).
    pub(crate) async fn admin_pages_begin(&self, len: usize) -> crate::prp::PoolPage<'_> {
        assert!(len <= ADMIN_XFER_MAX);
        let page = self.prp.acquire_bytes(len).await;
        let o = page.dev_off();
        self.mem.borrow_mut().dev[o..o + page.len()].fill(0);
        page
    }

    /// The bytes of a pool page or run (for building output in place; do not call other code that borrows `mem` meanwhile).
    pub(crate) fn admin_page_with<R>(&self, page: &crate::prp::PoolPage<'_>, f: impl FnOnce(&mut PageW<'_>) -> R) -> R {
        let o = page.dev_off();
        let mut m = self.mem.borrow_mut();
        let mut w = PageW::new(&mut m.dev[o..o + page.len()]);
        f(&mut w)
    }

    /// DMA the first `n` bytes of `page` to the host buffer given by `prp1` / `prp2`.
    pub(crate) async fn admin_page_send(&self, page: &crate::prp::PoolPage<'_>, prp1: u64, prp2: u64, n: usize) -> Result<(), NvmeStatus> {
        if n == 0 {
            return Ok(());
        }
        // (the pool page is held while the PRP list, which may need a pool page of its own, is fetched)
        let pl = self.prp_resolve(prp1, prp2, n).await?;
        self.dma.transfer(DMA_CH_D2H, &pl.descs_out(0, n, page.dev_addr())).await.map_err(|_| NvmeStatus::DATA_TRANSFER_ERROR)
    }

    /// Assemble an admin command's output with `build` in a PRP pool page and DMA it to the host buffer: no heap.
    /// `build` returns the error to report, or `Ok(())`; the bytes written (at most one page) are transferred.
    pub(crate) async fn admin_page_out(
        &self,
        prp1: u64,
        prp2: u64,
        build: impl FnOnce(&mut PageW<'_>) -> Result<(), NvmeStatus>,
    ) -> Result<(), NvmeStatus> {
        let page = self.admin_page_begin().await;
        let n = self.admin_page_with(&page, |w| build(w).map(|()| w.len()))?;
        self.admin_page_send(&page, prp1, prp2, n).await
    }

    /// DMA `data` (a slice built elsewhere, at most [`ADMIN_XFER_MAX`]) to the host buffer given by `prp1` / `prp2` through pool pages.
    pub(crate) async fn admin_data_out(&self, prp1: u64, prp2: u64, data: &[u8]) -> Result<(), NvmeStatus> {
        let page = self.admin_pages_begin(data.len()).await;
        self.admin_page_with(&page, |w| w.bytes(data));
        self.admin_page_send(&page, prp1, prp2, data.len()).await
    }

    /// DMA `len` bytes (at most [`ADMIN_XFER_MAX`]) from the host buffer given by `prp1` / `prp2` into adjacent PRP pool pages and
    /// run `f` on them in place: no heap buffer.  `f` must not touch `Ssd::mem` (it is borrowed) and cannot await.
    pub(crate) async fn admin_data_in_with<R>(&self, prp1: u64, prp2: u64, len: usize, f: impl FnOnce(&[u8]) -> R) -> Result<R, NvmeStatus> {
        assert!(len <= ADMIN_XFER_MAX);
        let page = self.prp.acquire_bytes(len).await;
        if len > 0 {
            // (the pool page is held while the PRP list, which may need a pool page of its own, is fetched)
            let pl = self.prp_resolve(prp1, prp2, len).await?;
            self.dma.transfer(DMA_CH_H2D, &pl.descs_in(0, len, page.dev_addr())).await.map_err(|_| NvmeStatus::DATA_TRANSFER_ERROR)?;
        }
        let o = page.dev_off();
        let m = self.mem.borrow();
        Ok(f(&m.dev[o..o + len]))
    }

    /// DMA `len` bytes (at most [`ADMIN_XFER_MAX`]) from the host buffer into adjacent PRP pool pages and hand them back, so the
    /// caller can work on the bytes in place (`dev_off()`) and reuse the pages for a reply.
    #[cfg(feature = "vendor")]
    pub(crate) async fn admin_data_in_hold(&self, prp1: u64, prp2: u64, len: usize) -> Result<crate::prp::PoolPage<'_>, NvmeStatus> {
        assert!(len <= ADMIN_XFER_MAX);
        let page = self.prp.acquire_bytes(len).await;
        if len > 0 {
            let pl = self.prp_resolve(prp1, prp2, len).await?;
            self.dma.transfer(DMA_CH_H2D, &pl.descs_in(0, len, page.dev_addr())).await.map_err(|_| NvmeStatus::DATA_TRANSFER_ERROR)?;
        }
        Ok(page)
    }

    /// Zero `page` when the returned guard is dropped, whichever way the command ends (an error, or the future being
    /// dropped).  Declare it after the page so it runs before the page goes back to the pool.
    #[cfg(feature = "tcg")]
    pub(crate) fn wipe_guard<'a>(&'a self, page: &crate::prp::PoolPage<'_>) -> PageWipe<'a> {
        PageWipe { ssd: self, off: page.dev_off(), len: page.len() }
    }

    /// [`admin_data_in_with`](Self::admin_data_in_with) for secret data (Security Send): the pool pages are zeroed when
    /// `f` is done, and also when the transfer fails or the command is dropped.
    #[cfg(feature = "tcg")]
    pub(crate) async fn admin_data_in_secret<R>(&self, prp1: u64, prp2: u64, len: usize, f: impl FnOnce(&[u8]) -> R) -> Result<R, NvmeStatus> {
        assert!(len <= ADMIN_XFER_MAX);
        let page = self.prp.acquire_bytes(len).await;
        let _wipe = self.wipe_guard(&page);
        if len > 0 {
            let pl = self.prp_resolve(prp1, prp2, len).await?;
            self.dma.transfer(DMA_CH_H2D, &pl.descs_in(0, len, page.dev_addr())).await.map_err(|_| NvmeStatus::DATA_TRANSFER_ERROR)?;
        }
        let o = page.dev_off();
        let m = self.mem.borrow();
        Ok(f(&m.dev[o..o + len]))
    }

    // ---- Identify ---------------------------------------------------------------

    async fn admin_identify(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        // The structure is assembled in a PRP pool page of controller DRAM (no heap buffer) and DMAed from there.
        let page = self.prp.acquire().await;
        let pg = page.dev_off();
        let fw_rev = self.nvme.fwu.active_rev();
        let r = {
            let mut m = self.mem.borrow_mut();
            let b = &mut m.dev[pg..pg + PAGE_SIZE];
            b.fill(0);
            self.fill_identify(cmd, &fw_rev, b)
        };
        if let Err(s) = r {
            return (s, 0);
        }
        // (the pool page is held while the PRP list, which may need a pool page of its own, is fetched)
        let pl = match self.prp_resolve(cmd.prp1, cmd.prp2, PAGE_SIZE).await {
            Ok(p) => p,
            Err(e) => return (e, 0),
        };
        let r = self.dma.transfer(DMA_CH_D2H, &pl.descs_out(0, PAGE_SIZE, page.dev_addr())).await;
        drop(page);
        if r.is_err() {
            return (NvmeStatus::DATA_TRANSFER_ERROR, 0);
        }
        (NvmeStatus::SUCCESS, 0)
    }

    /// Build the Identify structure for `cmd` into the zeroed 4 KiB page `b`.
    fn fill_identify(&self, cmd: &AdminCmd, fw_rev: &[u8], b: &mut [u8]) -> Result<(), NvmeStatus> {
        let cns = (cmd.cdw10 & 0xFF) as u8;
        let ver = self.nvme.version;
        let csi = (cmd.cdw11 >> 24) as u8;
        if !crate::optional::cns_enabled(cns) {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        match cns {
            CNS_PRIMARY_CAPS => self.virt_primary_caps_page(b),
            CNS_SECONDARY_LIST => self.virt_secondary_list_page((cmd.cdw10 >> 16) as u16, b),
            CNS_CONTROLLER => {
                write_identify_controller_fw(ver, fw_rev, b);
                self.ns_patch_identify_controller(b);
            }
            CNS_ALLOC_NS_LIST | CNS_ALLOC_NS | CNS_NS_CTRL_LIST | CNS_CTRL_LIST if ver >= NvmeVersion::V2_0 => {
                match self.ns_identify(cns, cmd, b) {
                    Some(Ok(())) => {}
                    Some(Err(s)) => return Err(s),
                    None => return Err(NvmeStatus::INVALID_FIELD),
                }
            }
            CNS_NS_DESCRIPTORS => {
                if self.ns_active_csi(cmd.nsid).is_none() {
                    return Err(NvmeStatus::INVALID_NAMESPACE);
                }
                // a new NGUID for each life of the namespace
                let gen = self.ns.gen_of(cmd.nsid);
                let csi = self.ns_kind(cmd.nsid).map_or(CSI_NVM, crate::ns::NsKind::csi);
                write_ns_descriptors(ver, cmd.nsid, gen, csi, b);
            }
            // 2.0+: command-set specific and command-set independent structures.
            CNS_NVM_NAMESPACE | CNS_NVM_CONTROLLER | CNS_NS_INDEPENDENT if ver >= NvmeVersion::V2_0 => {
                if cns == CNS_NS_INDEPENDENT {
                    if self.ns_active_csi(cmd.nsid).is_none() {
                        return Err(NvmeStatus::INVALID_NAMESPACE);
                    }
                    // namespace-independent data exists for the NVM namespaces only
                    if self.ns_active_csi(cmd.nsid) != Some(CSI_NVM) {
                        return Err(NvmeStatus::INVALID_FIELD);
                    }
                    // all zero: private namespace, no reservations / ANA group / NVM set
                } else if cns == CNS_NVM_CONTROLLER {
                    match csi {
                        // VER (mandatory); the size limits stay 0 (no recommended limit: Verify, Write Zeroes, Write Uncorrectable
                        // and Dataset Management are bounded only by their own fields), KPIOCAP 0, AOCS 0 (Get LBA Status ATYPE 02h
                        // is not implemented): NVM Command Set 1.2 Figure 120
                        CSI_NVM => put_u32(b, 20, NVM_SPEC_VERSION),
                        // VER (KV 1.3 Figure 39): the key-value command set here is revision 1.0 (1.0e)
                        CSI_KV => put_u32(b, 0, KV_SPEC_VERSION),
                        CSI_COMPUTE if cfg!(feature = "cs") => crate::compute::write_cs_identify_controller(b),
                        CSI_SLM if cfg!(feature = "cs") => crate::slm::write_slm_identify_controller(b),
                        CSI_ZNS if cfg!(feature = "zns") => crate::zns::write_zns_identify_controller(b),
                        _ => return Err(NvmeStatus::INVALID_FIELD),
                    }
                } else {
                    self.write_cs_identify_ns(cmd.nsid, self.ns_active_csi(cmd.nsid), csi, b)?;
                }
            }
            // 1.4+: Namespace Granularity List, UUID List
            crate::idlists::CNS_NS_GRANULARITY => crate::idlists::write_ns_granularity(b),
            crate::idlists::CNS_UUID_LIST => crate::idlists::write_uuid_list(b),
            // 2.0+: domains, endurance groups, per command set allocated namespaces, command set combinations
            crate::idlists::CNS_DOMAIN_LIST if ver >= NvmeVersion::V2_0 => self.write_domain_list((cmd.cdw11 & 0xFFFF) as u16, b),
            crate::idlists::CNS_ENDURANCE_GROUP_LIST if ver >= NvmeVersion::V2_0 => crate::idlists::write_endurance_group_list((cmd.cdw11 & 0xFFFF) as u16, b),
            crate::idlists::CNS_IO_CMD_SET if ver >= NvmeVersion::V2_0 => crate::idlists::write_io_command_sets(b),
            crate::idlists::CNS_ALLOC_NS_LIST_CS if ver >= NvmeVersion::V2_0 => {
                if !Self::csi_supported(csi) {
                    return Err(NvmeStatus::INVALID_FIELD);
                }
                self.ns_alloc_list(cmd.nsid, Some(csi), b);
            }
            crate::idlists::CNS_ALLOC_NS_CS if ver >= NvmeVersion::V2_0 => {
                if !self.nsid_in_range(cmd.nsid) {
                    return Err(NvmeStatus::INVALID_NAMESPACE);
                }
                match self.ns_alloc_csi(cmd.nsid) {
                    // a managed NSID that is not allocated: zero filled, as for CNS 11h
                    None if ns_managed(cmd.nsid) => {
                        if !Self::csi_supported(csi) {
                            return Err(NvmeStatus::INVALID_FIELD);
                        }
                    }
                    have => self.write_cs_identify_ns(cmd.nsid, have, csi, b)?,
                }
            }
            CNS_NAMESPACE => {
                match self.ns_active_csi(cmd.nsid) {
                    Some(CSI_NVM) => match self.ns_io(cmd.nsid) {
                        Some(e) => self.ns_identify_nvm(&e, b),
                        None => return Err(NvmeStatus::INVALID_NAMESPACE),
                    },
                    // inactive but valid NSID: zero filled
                    None if ver >= NvmeVersion::V2_0 && ns_managed(cmd.nsid) && self.nsid_in_range(cmd.nsid) => {}
                    Some(CSI_ZNS) => self.zns_identify_ns(cmd.nsid, b),
                    _ => return Err(NvmeStatus::INVALID_NAMESPACE),
                }
            }
            CNS_ACTIVE_NS_LIST => self.ns_active_list(cmd.nsid, None, b),
            CNS_IO_ACTIVE_NS_LIST if ver >= NvmeVersion::V2_0 => {
                if !(csi == CSI_NVM || cfg!(feature = "kv") && csi == CSI_KV || cfg!(feature = "zns") && csi == CSI_ZNS) && !(cfg!(feature = "cs") && matches!(csi, CSI_SLM | CSI_COMPUTE)) {
                    return Err(NvmeStatus::INVALID_FIELD);
                }
                self.ns_active_list(cmd.nsid, Some(csi), b);
            }
            _ => return Err(NvmeStatus::INVALID_FIELD),
        }
        #[cfg(feature = "nswp")]
        if matches!(cns, CNS_NAMESPACE | CNS_ALLOC_NS) && self.nvme.nswp.get(cmd.nsid) != 0 {
            b[99] |= 1; // NSATTR bit 0: write protected
        }
        Ok(())
    }

    /// Command set specific Identify Namespace data of a namespace whose command set is `have`, asked for `csi`.
    fn write_cs_identify_ns(&self, nsid: u32, have: Option<u8>, csi: u8, b: &mut [u8]) -> Result<(), NvmeStatus> {
        match have {
            None => return Err(NvmeStatus::INVALID_NAMESPACE),
            Some(c) if c != csi => return Err(NvmeStatus::INVALID_FIELD),
            Some(CSI_NVM) => {
                self.pi_patch_nvm_identify(b); // LBSTM, PIC, the Extended LBA Formats
                crate::nvme::write_nvm_csi_ns_hints(b);
            }
            Some(CSI_SLM) => crate::slm::write_slm_identify_namespace(self.slm_size(), b),
            Some(CSI_KV) => self.kv_identify_ns(nsid, b),
            Some(CSI_ZNS) => crate::zns::write_zns_identify_namespace(b),
            Some(_) => crate::compute::write_cp_identify_namespace(b),
        }
        Ok(())
    }

    /// Is `csi` a command set this build has (the check CNS 07h makes)?
    fn csi_supported(csi: u8) -> bool {
        csi == CSI_NVM || cfg!(feature = "kv") && csi == CSI_KV || cfg!(feature = "zns") && csi == CSI_ZNS || cfg!(feature = "cs") && matches!(csi, CSI_SLM | CSI_COMPUTE)
    }

    // ---- Get Log Page --------------------------------------------------------------

    #[allow(clippy::similar_names)] // NUMDL / NUMDU are the specification's names
    async fn admin_get_log_page(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let lid = (cmd.cdw10 & 0xFF) as u8;
        let rae = ((cmd.cdw10 >> 15) & 1) != 0;
        let (numdl, numdu) = (u64::from((cmd.cdw10 >> 16) & 0xFFFF), u64::from(cmd.cdw11 & 0xFFFF));
        let len = ((((numdu << 16) | numdl) + 1) * 4) as usize;
        let offset = ((u64::from(cmd.cdw13) << 32) | u64::from(cmd.cdw12)) as usize;
        if cmd.nsid != 0 && cmd.nsid != NSID_ALL && !self.nsid_in_range(cmd.nsid) {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        #[cfg(feature = "pel")]
        if lid == crate::pel::LID_PEL {
            return self.admin_get_pel(cmd, len, offset).await;
        }
        // The page is assembled in a PRP pool page of controller DRAM (no heap buffer) and DMAed from there.
        let page = self.prp.acquire().await;
        let total = match self.fill_log_page(lid, cmd, page.dev_off()) {
            Ok(t) => t,
            Err(e) => return (e, 0),
        };
        if !offset.is_multiple_of(4) || offset >= total {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let n = (offset + len).min(total) - offset;
        // (the pool page is held while the PRP list, which may need a pool page of its own, is fetched)
        let pl = match self.prp_resolve(cmd.prp1, cmd.prp2, n).await {
            Ok(p) => p,
            Err(e) => return (e, 0),
        };
        let r = self.dma.transfer(DMA_CH_D2H, &pl.descs_out(0, n, page.dev_addr() + offset as u64)).await;
        drop(page);
        if r.is_err() {
            return (NvmeStatus::DATA_TRANSFER_ERROR, 0);
        }
        self.log_page_done(lid, rae, cmd.nsid);
        (NvmeStatus::SUCCESS, 0)
    }

    /// Build log page `lid` into the (zeroed) pool page at device offset `pg`; returns its length.
    fn fill_log_page(&self, lid: u8, cmd: &AdminCmd, pg: usize) -> Result<usize, NvmeStatus> {
        if !crate::optional::lid_enabled(lid) {
            return Err(NvmeStatus::INVALID_LOG_PAGE);
        }
        self.mem.borrow_mut().dev[pg..pg + PAGE_SIZE].fill(0);
        // Everything that needs `&self` state is read before the page is borrowed, the writers only touch the page.
        let out = |f: &mut dyn FnMut(&mut [u8]) -> usize| -> usize {
            let mut m = self.mem.borrow_mut();
            f(&mut m.dev[pg..pg + PAGE_SIZE])
        };
        let ver = self.nvme.version;
        Ok(match lid {
            LID_PROGRAM_LIST | LID_PROGRAM_TYPES | LID_MEMORY_RANGE_SETS | LID_HOST_ADDRESSABLE_NS if cfg!(feature = "cs") && ver >= NvmeVersion::V2_0 => {
                let mut m = self.mem.borrow_mut();
                self.cs_log_into(lid, cmd, &mut m.dev[pg..pg + PAGE_SIZE])?
            }
            LID_SUPPORTED if ver >= NvmeVersion::V2_0 => out(&mut |o| {
                let n = write_supported_log_pages(ver, o);
                self.vendor_overlay_lids(&mut o[..n]);
                n
            }),
            LID_CMD_EFFECTS => {
                let csi = (cmd.cdw14 >> 24) as u8;
                let mut r = None;
                out(&mut |o| {
                    r = write_cmd_effects_csi(ver, csi, o);
                    if r.is_some() {
                        self.vendor_overlay_effects(&mut o[..4096], csi);
                    }
                    0
                });
                r.ok_or(NvmeStatus::INVALID_FIELD)?
            }
            LID_CHANGED_NS if ver >= NvmeVersion::V2_0 => out(&mut |o| self.ns_changed_into(o)),
            LID_CHANGED_ALLOC_NS if ver >= NvmeVersion::V2_1 => out(&mut |o| self.ns_alloc_changed_into(o)),
            // Sanitize Namespace Status List (Base 2.3 section 5.2.12.1.34): LSP bit 0 (CDW10 bit 8) NLT, 0 in progress, 1 completed.
            // A namespace sanitize finishes before its command completes, so the in-progress list is always empty; the completed
            // list holds the last sanitized namespace while Namespace Data Erased still holds (no write since).
            #[cfg(all(feature = "sanitize", feature = "crypto-erase"))]
            LID_SANITIZE_NS_LIST if ver >= NvmeVersion::V2_3 && crate::optional::admin_opcode_enabled(OP_SANITIZE_NS) => {
                let (nsid, _, clean) = self.nvme.san_ns.get();
                let done = cmd.cdw10 >> 8 & 1 != 0 && clean && nsid != 0;
                let gen = self.nvme.san_ns_gen.get();
                out(&mut |o| {
                    put_u64(o, 0, gen); // GENCTR
                    put_u64(o, 8, u64::from(done)); // NUMNSID
                    if done {
                        put_u32(o, 16, nsid);
                    }
                    20
                })
            }
            LID_CHANGED_ZONE_LIST if cfg!(feature = "zns") && ver >= NvmeVersion::V2_0 => out(&mut |o| self.nvme.zns.zcl_into(self.cix, self.ns.zones_of(cmd.nsid), o)),
            LID_FEATURE_EFFECTS if ver >= NvmeVersion::V2_0 => out(&mut |o| {
                let n = write_feature_effects(ver, o);
                self.vendor_overlay_features(&mut o[..n]);
                n
            }),
            lid if crate::logpages::is_ext_lid(lid, ver) => {
                // (the values that need `&self` are read before the page is borrowed)
                let smart = Ssd::ext_log_needs_smart(lid).then(|| self.smart_info());
                let mut m = self.mem.borrow_mut();
                self.ext_log_into(lid, cmd, smart.as_ref(), &mut m.dev[pg..pg + PAGE_SIZE])?
            }
            LID_LBA_STATUS if ver >= NvmeVersion::V1_4 => out(&mut |o| self.lba_status_log_into(cmd.nsid, o)),
            LID_SELF_TEST => out(&mut |o| self.self_test_into(o)),
            LID_TELEMETRY_HOST | LID_TELEMETRY_CTRL => {
                // LSP bit 0 on 07h at offset 0: Create Telemetry Host-Initiated Data
                let offset = ((u64::from(cmd.cdw13) << 32) | u64::from(cmd.cdw12)) as usize;
                if lid == LID_TELEMETRY_HOST && (cmd.cdw10 >> 8) & 1 != 0 && offset == 0 {
                    self.telemetry_create_host();
                }
                out(&mut |o| self.telemetry_into(lid, o))
            }
            #[cfg(feature = "sanitize")]
            LID_SANITIZE => {
                // a specific active NSID asks for that namespace as the sanitization target (2.3+, with Sanitize Namespace)
                let target = (crate::optional::admin_opcode_enabled(OP_SANITIZE_NS)
                    && self.nvme.version >= NvmeVersion::V2_3
                    && cmd.nsid != 0
                    && cmd.nsid != NSID_ALL
                    && (self.ns_io(cmd.nsid).is_some() || self.ns_active_csi(cmd.nsid).is_some()))
                .then_some(cmd.nsid);
                let l = self.sanitize_status(target);
                out(&mut |o| write_sanitize_log(&l, o))
            }
            LID_ERROR => out(&mut |o| write_error_log(self.nvme.err_log.borrow().iter().rev().copied(), o)),
            LID_SMART => {
                let info = self.smart_info();
                out(&mut |o| {
                    write_smart_log(&info, o);
                    SMART_LOG_LEN
                })
            }
            LID_FW_SLOT => out(&mut |o| self.fw_slot_into(o)),
            #[cfg(feature = "rsv")]
            crate::rsv::LID_RSV_NOTIFY => out(&mut |o| self.rsv_log_into(o)),
            lid if lid >= crate::vendor::VENDOR_LOG_MIN => {
                // heap-free handlers write into the page; closures registered the old way hand over their own buffer
                let mut found = true;
                let r = out(&mut |o| if let Some(n) = self.vendor_log_into(lid, o) { n } else {
                    found = false;
                    0
                });
                if !found {
                    return Err(NvmeStatus::INVALID_LOG_PAGE);
                }
                r
            }
            _ => return Err(NvmeStatus::INVALID_LOG_PAGE),
        })
    }

    /// What follows a successful Get Log Page: telemetry bookkeeping, emptying lists that are cleared by reading, re-arming events.
    fn log_page_done(&self, lid: u8, rae: bool, nsid: u32) {
        self.telemetry_read_done(lid, rae);
        if !rae && lid == LID_CHANGED_NS {
            self.sub.clear_changed(self.cix); // reading it empties the list
        }
        if !rae && lid == LID_CHANGED_ALLOC_NS {
            self.sub.clear_alloc_changed(self.cix);
        }
        if !rae && lid == LID_CHANGED_ZONE_LIST {
            self.nvme.zns.zcl_clear(self.cix, self.ns.zones_of(nsid));
        }
        if !rae {
            // Reading the log re-arms the associated event type.
            let ty = match lid {
                LID_ERROR => Some(AET_ERROR),
                LID_SMART => Some(AET_SMART),
                LID_FW_SLOT | LID_CHANGED_NS | LID_CHANGED_ZONE_LIST | LID_TELEMETRY_CTRL | LID_LBA_STATUS | crate::ana::LID_ANA => Some(AET_NOTICE),
                #[cfg(feature = "rsv")]
                crate::rsv::LID_RSV_NOTIFY => Some(crate::rsv::AET_IO_CMD_SET),
                _ => None,
            };
            if let Some(t) = ty {
                self.nvme.aer_masked.set(self.nvme.aer_masked.get() & !(1 << t));
            }
            #[cfg(feature = "rsv")]
            if lid == crate::rsv::LID_RSV_NOTIFY {
                self.rsv_after_log(rae);
            }
        }
    }

    /// The values of the SMART / Health Information log page.
    pub(crate) fn smart_info(&self) -> SmartInfo {
        let th = self.thermal_tick();
        let sm = *self.nvme.smart.borrow();
        SmartInfo {
            critical_warning: self.nvme.critical_warning.get(),
            temperature_k: self.temperature_k(),
            available_spare: self.spare_pct(),
            spare_threshold: SPARE_THRESHOLD_PCT,
            percentage_used: self.pct_used(),
            data_units_read: (sm.bytes_read / 512).div_ceil(1000),
            data_units_written: (sm.bytes_written / 512).div_ceil(1000),
            host_read_cmds: sm.host_reads,
            host_write_cmds: sm.host_writes,
            controller_busy_min: 0,
            power_cycles: sm.power_cycles,
            power_on_hours: now_ns() / 3_600_000_000_000,
            unsafe_shutdowns: sm.unsafe_shutdowns,
            media_errors: sm.media_errors,
            error_log_entries: self.nvme.err_count.get(),
            warn_temp_min: (sm.warn_temp_ns / 60_000_000_000).min(u64::from(u32::MAX)) as u32,
            crit_temp_min: (sm.crit_temp_ns / 60_000_000_000).min(u64::from(u32::MAX)) as u32,
            tmt1_count: th.tmt1_count,
            tmt2_count: th.tmt2_count,
            tmt1_secs: (th.tmt1_ns / 1_000_000_000).min(u64::from(u32::MAX)) as u32,
            tmt2_secs: (th.tmt2_ns / 1_000_000_000).min(u64::from(u32::MAX)) as u32,
        }
    }

    /// Sanitize Status log: progress is linear in time over the running erase.
    #[cfg(feature = "sanitize")]
    fn sanitize_status(&self, target: Option<u32>) -> SanitizeLog {
        let now = now_ns();
        let sm = *self.nvme.smart.borrow();
        let (start, end) = (self.nvme.san_start.get(), self.nvme.san_end.get());
        let active = now < end;
        let (code, sprog) = if active {
            let frac = u128::from(now - start) * 65536 / u128::from((end - start).max(1));
            (SSTAT_IN_PROGRESS, frac.min(65535) as u16)
        } else if sm.san_ran {
            (SSTAT_COMPLETED, 0xFFFF)
        } else {
            (SSTAT_NEVER, 0)
        };
        // Estimated block-erase time, in seconds: the least that can be reported (an erase takes no modelled time)
        let tbee = 1;
        let l = SanitizeLog {
            sprog,
            sstat: code | if sm.gde { SSTAT_GDE } else { 0 },
            scdw10: sm.san_cdw10,
            toeo: SAN_NO_ESTIMATE,
            tbee,
            tcee: SAN_NO_ESTIMATE,
            toend: SAN_NO_ESTIMATE,
            tbend: SAN_NO_ESTIMATE,
            tcend: SAN_NO_ESTIMATE,
            mnsoip: 0,
            stnsid: 0,
        };
        if !(cfg!(all(feature = "sanitize", feature = "crypto-erase")) && self.nvme.version >= NvmeVersion::V2_3) {
            return l;
        }
        // one namespace sanitize at a time (each finishes before its command completes)
        let l = SanitizeLog { mnsoip: 1, ..l };
        let Some(ns) = target else { return l };
        let (last, cdw10, clean) = self.nvme.san_ns.get();
        if last == ns {
            SanitizeLog { sprog: 0xFFFF, sstat: SSTAT_COMPLETED | if clean { SSTAT_NDE } else { 0 }, scdw10: cdw10, stnsid: ns, ..l }
        } else {
            SanitizeLog { sstat: l.sstat & !SSTAT_GDE, stnsid: ns, ..l }
        }
    }

    /// Sanitize Namespace (Base 2.3 section 5.2.23): Crypto Erase of one namespace, done before the command completes (so MNSOIP is 1
    /// and no namespace sanitize is ever seen in progress).  NVM namespaces get new media keys and are deallocated; the key-value
    /// namespace loses every key, the zoned one every zone; the compute namespace loses its downloaded programs (range sets and the
    /// device programs' activation stay: CP 1.2 section 5.1); the memory namespace is zeroed (SLM 1.2 section 5.1).  Media
    /// verification is not supported (SANICAP NVERS = 0), so Exit Media Verification State is Invalid Field; a namespace sanitize
    /// never fails, so Exit Failure Mode succeeds and AUSE has nothing to change.
    #[cfg(all(feature = "sanitize", feature = "crypto-erase"))]
    async fn admin_sanitize_ns(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let nsid = cmd.nsid;
        let nvm = self.ns_io(nsid);
        if nsid == 0 || nsid == NSID_ALL || nvm.is_none() && self.ns_active_csi(nsid).is_none() {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        if self.nvme.sanitize_active() {
            return (NvmeStatus::SANITIZE_IN_PROGRESS, 0);
        }
        match (cmd.cdw10 & 7) as u8 {
            SANACT_EXIT_FAILURE => return (NvmeStatus::SUCCESS, 0),
            SANACT_CRYPTO_ERASE => {}
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        }
        #[cfg(feature = "nswp")]
        if self.nswp_blocks_admin(nsid) {
            return (NvmeStatus::NAMESPACE_WRITE_PROTECTED, 0);
        }
        if self.opal_erase_denied(nsid) {
            return (NvmeStatus::ACCESS_DENIED, 0);
        }
        self.drain_for_erase().await;
        use crate::ns::NsKind;
        let r = match (nvm, self.ns_kind(nsid)) {
            (Some(e), _) => {
                let slots = self.crypt_ns_slots(nsid);
                self.crypt_erase(|s| slots.contains(&s));
                if self.nor_attached() {
                    let _ = self.nor_sync().await; // the new keys are durable before the command completes
                }
                self.fw.unpoison(e.base, e.nsze);
                let mut ftl = self.ftl.lock().await;
                for l in e.base..e.base + e.nsze {
                    ftl.trim(l as u32);
                }
                Ok(())
            }
            (None, Some(NsKind::Kv)) => self.kv_clear(nsid).await,
            (None, Some(NsKind::Zoned)) => self.zns_clear(nsid).await,
            #[cfg(feature = "cs")]
            (None, Some(NsKind::Compute)) => {
                self.nvme.cs.erase_programs();
                Ok(())
            }
            #[cfg(feature = "cs")]
            (None, Some(NsKind::Memory)) => {
                self.nvme.cs.erase_slm();
                Ok(())
            }
            _ => Ok(()),
        };
        self.nvme.format_busy_clear();
        if let Err(e) = r {
            return (e, 0);
        }
        self.trace("namespace sanitize (crypto erase)");
        if self.nvme.san_ns.get() != (nsid, cmd.cdw10, true) {
            self.nvme.san_ns_gen.set(self.nvme.san_ns_gen.get().wrapping_add(1));
        }
        self.nvme.san_ns.set((nsid, cmd.cdw10, true));
        (NvmeStatus::SUCCESS, 0)
    }

    /// Available spare: share of the reserve blocks (flash beyond what the
    /// user capacity needs) that is still good.
    pub(crate) fn spare_pct(&self) -> u8 {
        let bad = self.ftl.wear().0 as usize;
        let need = LOGICAL_BLOCKS.div_ceil(PAGES_PER_BLOCK);
        let init_spare = (TOTAL_BLOCKS - INITIAL_BAD_BLOCKS).saturating_sub(need).max(1);
        let spare = (TOTAL_BLOCKS - bad.min(TOTAL_BLOCKS)).saturating_sub(need);
        ((spare * 100) / init_spare).min(100) as u8
    }

    /// Percentage of rated endurance used (average erase count; may exceed 100).
    pub(crate) fn pct_used(&self) -> u8 {
        let avg = self.ftl.wear().1;
        (u64::from(avg) * 100 / u64::from(PE_ENDURANCE)).min(255) as u8
    }

    /// Composite temperature: idle + a little self-heating per command in flight.
    pub(crate) fn temperature_k(&self) -> u16 {
        match self.nvme.temp_override.get() {
            Some(t) => t,
            None => match self.adc.fresh_k() {
                Some(t) => t, // measured
                None => TEMP_BASE_K + (2 * self.fw.inflight.get() as u16).min(20), // model
            },
        }
    }

    // ---- Features --------------------------------------------------------------------

    pub(crate) async fn admin_set_features(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if (cmd.cdw10 & 0xFF) as u8 == FID_NS_ADMIN_LABEL && cmd.cdw10 >> 31 == 0 {
            return self.set_ns_label(cmd).await; // the one feature whose value is in a data buffer
        }
        self.set_feature_value(cmd)
    }

    /// Set Features of a feature whose value is in the command's dwords (also the replay of a saved one).
    pub(crate) fn set_feature_value(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let fid = (cmd.cdw10 & 0xFF) as u8;
        if fid == FID_KV_CONFIG {
            return self.kv_set_feature(cmd);
        }
        #[cfg(feature = "pwrmeas")]
        if fid == crate::pwrmeas::FID_POWER_MEASUREMENT && self.nvme.version >= NvmeVersion::V2_1 {
            return self.pm_set(cmd);
        }
        #[cfg(feature = "bootpart")]
        if fid == crate::bootpart::FID_BP_WRITE_PROTECT && self.nvme.version >= NvmeVersion::V2_1 {
            return self.bp_set_wp(cmd);
        }
        if fid >= crate::vendor::VENDOR_FEATURE_MIN {
            return self.vendor_set_feature(cmd);
        }
        let save = (cmd.cdw10 >> 31) != 0;
        let v = cmd.cdw11;
        let res = {
            let mut f = self.nvme.features.borrow_mut();
            if f.get(fid).is_none() {
                (NvmeStatus::INVALID_FIELD, 0)
            } else if save && !crate::nor::feature_saveable(fid) {
                (NvmeStatus::FEATURE_NOT_SAVEABLE, 0) // not every feature can be saved
            } else {
                match fid {
                    FID_ARBITRATION => {
                        f.arbitration = v;
                        (NvmeStatus::SUCCESS, 0)
                    }
                    FID_POWER_MGMT => {
                        let ps = (v & 0x1F) as u8;
                        if ps > crate::power::NPSS {
                            (NvmeStatus::INVALID_FIELD, 0)
                        } else {
                            f.power_state = u32::from(ps);
                            self.ps_host_set(ps);
                            (NvmeStatus::SUCCESS, 0)
                        }
                    }
                    FID_TEMP_THRESHOLD => {
                        let tmpsel = (v >> 16) & 0xF;
                        let thsel = (v >> 20) & 3;
                        if tmpsel > 1 || thsel > 1 {
                            (NvmeStatus::INVALID_FIELD, 0) // composite (0) and sensor 1 only; over / under
                        } else {
                            let th = (v & 0xFFFF) as u16;
                            if thsel == 0 {
                                f.temp_over[tmpsel as usize] = th;
                            } else {
                                f.temp_under[tmpsel as usize] = th;
                            }
                            (NvmeStatus::SUCCESS, 0)
                        }
                    }
                    FID_VOLATILE_WC => {
                        f.vwc = (v & 1) != 0;
                        (NvmeStatus::SUCCESS, 0)
                    }
                    FID_NUM_QUEUES => {
                        let rs = v & 0xFFFF;
                        let rc = v >> 16;
                        if rs == 0xFFFF || rc == 0xFFFF {
                            (NvmeStatus::INVALID_FIELD, 0)
                        } else {
                            let nsq = (rs + 1).min(u32::from(self.nvme.qmax.get())) as u16;
                            let ncq = (rc + 1).min(u32::from(self.nvme.qmax.get())) as u16;
                            f.nsq = nsq;
                            f.ncq = ncq;
                            (NvmeStatus::SUCCESS, (u32::from(nsq) - 1) | ((u32::from(ncq) - 1) << 16))
                        }
                    }
                    FID_IRQ_COALESCING => {
                        f.irq_coalescing = v & 0xFFFF;
                        (NvmeStatus::SUCCESS, 0)
                    }
                    FID_ASYNC_EVENT_CFG => {
                        f.async_event_config = v & (0xFFFF | AEC_ZONE_NOTICE);
                        (NvmeStatus::SUCCESS, 0)
                    }
                    FID_SOFTWARE_PROGRESS => {
                        f.spm = (v & 0xFF) as u8; // PBSLC
                        (NvmeStatus::SUCCESS, 0)
                    }
                    FID_WRITE_ATOMICITY => {
                        f.write_atomicity_dn = v & 1 != 0;
                        (NvmeStatus::SUCCESS, 0)
                    }
                    _ if misc_set(&mut f, fid, cmd) => {
                        if matches!(fid, FID_NOP_POWER_STATE | FID_PLM_CONFIG | FID_PLM_WINDOW) {
                            self.fw.bg.signal(()); // what holds background work changed
                        }
                        (NvmeStatus::SUCCESS, 0)
                    }
                    _ => (NvmeStatus::INVALID_FIELD, 0), // (also 1Ch, read only)
                }
            }
        };
        if save && res.0 == NvmeStatus::SUCCESS {
            self.nor.save_feature(fid, &self.nvme.features.borrow(), v);
        }
        self.nvme_health_check(); // a new threshold / event mask can change the warnings
        res
    }

    async fn admin_get_features(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let fid = (cmd.cdw10 & 0xFF) as u8;
        if fid == FID_KV_CONFIG {
            return self.kv_get_feature(cmd);
        }
        #[cfg(feature = "pwrmeas")]
        if fid == crate::pwrmeas::FID_POWER_MEASUREMENT && self.nvme.version >= NvmeVersion::V2_1 {
            return self.pm_get(((cmd.cdw10 >> 8) & 7) as u8);
        }
        #[cfg(feature = "bootpart")]
        if fid == crate::bootpart::FID_BP_WRITE_PROTECT && self.nvme.version >= NvmeVersion::V2_1 {
            return self.bp_get_wp(((cmd.cdw10 >> 8) & 7) as u8);
        }
        if fid >= crate::vendor::VENDOR_FEATURE_MIN {
            return self.vendor_get_feature(cmd);
        }
        let sel = ((cmd.cdw10 >> 8) & 7) as u8;
        let src = match sel {
            0 => *self.nvme.features.borrow(), // current
            1 => FeatState::default(),         // default
            2 => self.nor.saved(),             // saved
            3 => {
                return match FeatState::default().get(fid) {
                    Some(_) => (NvmeStatus::SUCCESS, misc_capabilities(fid).unwrap_or(u32::from(crate::savefeat::saveable(fid)) | 0b100)),
                    None => (NvmeStatus::INVALID_FIELD, 0),
                };
            }
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        match fid {
            FID_NS_ADMIN_LABEL => return self.get_ns_label(cmd, sel == 0).await,
            FID_PERFORMANCE => return self.get_performance(cmd).await,
            _ if !misc_get_ok(fid, cmd) => return (NvmeStatus::INVALID_FIELD, 0),
            _ => {}
        }
        if fid == FID_TEMP_THRESHOLD {
            let tmpsel = ((cmd.cdw11 >> 16) & 0xF) as usize;
            let thsel = (cmd.cdw11 >> 20) & 3;
            if tmpsel > 1 || thsel > 1 {
                return (NvmeStatus::INVALID_FIELD, 0);
            }
            let v = if thsel == 0 { src.temp_over[tmpsel] } else { src.temp_under[tmpsel] };
            return (NvmeStatus::SUCCESS, u32::from(v));
        }
        match src.get(fid) {
            Some(v) => (NvmeStatus::SUCCESS, v),
            None => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    // ---- I/O queue management ----------------------------------------------------------

    fn admin_create_cq(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let qid = (cmd.cdw10 & 0xFFFF) as usize;
        let entries = ((cmd.cdw10 >> 16) & 0xFFFF) as usize + 1;
        let pc = (cmd.cdw11 & 1) != 0;
        let ien = ((cmd.cdw11 >> 1) & 1) != 0;
        let iv = (cmd.cdw11 >> 16) as u16;
        // QIDs above the count negotiated with Set Features (Number of Queues) are invalid.
        let ncq = self.nvme.features.borrow().ncq as usize;
        if qid == 0 || qid > MAX_IO_QUEUES || qid > ncq {
            return (NvmeStatus::INVALID_QID, 0);
        }
        let mut cqs = self.nvme.cqs.borrow_mut();
        if cqs[qid].exists {
            return (NvmeStatus::INVALID_QID, 0);
        }
        if !(2..=QUEUE_DEPTH).contains(&entries) {
            return (NvmeStatus::INVALID_QSIZE, 0);
        }
        // Only physically contiguous queues, with valid queue memory.
        if !pc || !self.regs.iocqes_ok() || !self.mem.borrow().is_mapped(cmd.prp1, entries * 16) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        #[cfg(feature = "cmb")]
        if !self.cmb_queue_allowed(false, cmd.prp1) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        cqs[qid] = CqInfo { exists: true, size: entries as u16, ien, iv, sq_count: 0 };
        #[cfg(feature = "cmb")]
        self.cmb_note_queue(false, qid, cmd.prp1);
        (NvmeStatus::SUCCESS, 0)
    }

    fn admin_create_sq(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let qid = (cmd.cdw10 & 0xFFFF) as usize;
        let entries = ((cmd.cdw10 >> 16) & 0xFFFF) as usize + 1;
        let pc = (cmd.cdw11 & 1) != 0;
        let prio = ((cmd.cdw11 >> 1) & 3) as u8;
        let cqid = (cmd.cdw11 >> 16) as usize;
        let nsq = self.nvme.features.borrow().nsq as usize;
        if qid == 0 || qid > MAX_IO_QUEUES || qid > nsq {
            return (NvmeStatus::INVALID_QID, 0);
        }
        let mut sqs = self.nvme.sqs.borrow_mut();
        let mut cqs = self.nvme.cqs.borrow_mut();
        if sqs[qid].exists {
            return (NvmeStatus::INVALID_QID, 0);
        }
        if cqid == 0 || cqid > MAX_IO_QUEUES || !cqs[cqid].exists {
            return (NvmeStatus::CQ_INVALID, 0);
        }
        if !(2..=QUEUE_DEPTH).contains(&entries) {
            return (NvmeStatus::INVALID_QSIZE, 0);
        }
        if !pc || !self.regs.iosqes_ok() || !self.mem.borrow().is_mapped(cmd.prp1, entries * 64) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        #[cfg(feature = "cmb")]
        if !self.cmb_queue_allowed(true, cmd.prp1) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        sqs[qid] = SqInfo { exists: true, size: entries as u16, cqid: cqid as u16, prio, outstanding: 0 };
        cqs[cqid].sq_count += 1;
        #[cfg(feature = "cmb")]
        self.cmb_note_queue(true, qid, cmd.prp1);
        (NvmeStatus::SUCCESS, 0)
    }

    /// `NVMe` aborts outstanding commands when an SQ is deleted; this controller
    /// lets them drain (they complete normally) and then deletes the queue.
    async fn admin_delete_sq(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let qid = (cmd.cdw10 & 0xFFFF) as usize;
        if qid == 0 || qid > MAX_IO_QUEUES || !self.nvme.sqs.borrow()[qid].exists {
            return (NvmeStatus::INVALID_QID, 0);
        }
        while self.nvme.sqs.borrow()[qid].outstanding > 0 {
            sleep_ns(1000).await;
        }
        let cqid = {
            let mut sqs = self.nvme.sqs.borrow_mut();
            let c = sqs[qid].cqid as usize;
            sqs[qid] = SqInfo::default();
            #[cfg(feature = "cmb")]
            self.cmb_forget_queue(true, qid);
            c
        };
        let mut cqs = self.nvme.cqs.borrow_mut();
        cqs[cqid].sq_count = cqs[cqid].sq_count.saturating_sub(1);
        (NvmeStatus::SUCCESS, 0)
    }

    fn admin_delete_cq(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let qid = (cmd.cdw10 & 0xFFFF) as usize;
        let mut cqs = self.nvme.cqs.borrow_mut();
        if qid == 0 || qid > MAX_IO_QUEUES || !cqs[qid].exists {
            return (NvmeStatus::INVALID_QID, 0);
        }
        if cqs[qid].sq_count > 0 {
            return (NvmeStatus::INVALID_QUEUE_DELETION, 0); // SQs still attached
        }
        cqs[qid] = CqInfo::default();
        #[cfg(feature = "cmb")]
        self.cmb_forget_queue(false, qid);
        (NvmeStatus::SUCCESS, 0)
    }

    // ---- Abort / Async Event Request -------------------------------------------------------

    /// A parked Async Event Request and an Execute Program that is still on the compute engine can be aborted; other I/O commands are
    /// already executing (DW0 bit 0 = 1: "command not aborted").
    fn admin_abort(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let sqid = cmd.cdw10 & 0xFFFF;
        let cid = (cmd.cdw10 >> 16) as u16;
        if sqid == 0 {
            let hit = {
                let mut w = self.nvme.aer_waiting.borrow_mut();
                let pos = w.iter().position(|(c, _)| *c == cid);
                pos.map(|i| w.remove(i))
            };
            if let Some((c, submitted)) = hit {
                self.admin_post(c, NvmeStatus::ABORT_REQUESTED, 0, submitted);
                return (NvmeStatus::SUCCESS, 0); // aborted
            }
        }
        #[cfg(feature = "cs")]
        if sqid != 0 && self.cs_abort(sqid as u16, cid) {
            return (NvmeStatus::SUCCESS, 0); // an Execute on the compute engine: aborted
        }
        (NvmeStatus::SUCCESS, 1) // not aborted
    }

    /// `None` = the request was parked (completes when an event occurs).
    fn admin_aer(&self, cmd: &AdminCmd) -> Option<(NvmeStatus, u32)> {
        #[cfg(feature = "rsv")]
        self.rsv_flush_aen();
        let mut waiting = self.nvme.aer_waiting.borrow_mut();
        if waiting.len() > AERL as usize {
            return Some((NvmeStatus::AER_LIMIT, 0));
        }
        let mut events = self.nvme.aer_events.borrow_mut();
        if !events.is_empty() {
            return Some((NvmeStatus::SUCCESS, events.remove(0))); // an event was already waiting
        }
        waiting.push((cmd.cid, cmd.submit_ns));
        None
    }

    /// Report an asynchronous event: complete a parked AER command with the
    /// event in DW0 (type | info << 8 | log page << 16), or queue the event
    /// for the next AER.  Events of a type stay masked until the host reads
    /// the associated log page without RAE.
    pub(crate) fn raise_event(&self, etype: u8, info: u8, lid: u8) {
        self.trace_fmt(format_args!("async event type {etype} info {info} log {lid:#04x}"));
        let masked = self.nvme.aer_masked.get();
        if masked & (1 << etype) != 0 {
            return;
        }
        self.nvme.aer_masked.set(masked | (1 << etype));
        let dw0 = u32::from(etype) | (u32::from(info) << 8) | (u32::from(lid) << 16);
        let parked = {
            let mut w = self.nvme.aer_waiting.borrow_mut();
            if w.is_empty() {
                None
            } else {
                Some(w.remove(0))
            }
        };
        if let Some((cid, submitted)) = parked { self.admin_post(cid, NvmeStatus::SUCCESS, dw0, submitted) } else {
            let mut ev = self.nvme.aer_events.borrow_mut();
            if ev.len() < 16 {
                ev.push(dw0);
            }
        }
    }

    // ---- Health monitoring (critical warnings + events) ------------------------------------------

    /// The `i`th newest error log entry (a copy; no allocation).
    pub(crate) fn nvme_err_nth_newest(&self, i: usize) -> Option<ErrorLogEntry> {
        self.nvme.err_log.borrow().iter().rev().nth(i).copied()
    }

    pub(crate) fn nvme_err_export_count(&self) -> u64 {
        self.nvme.err_count.get()
    }

    /// Newest-first walk over the error log (no copy).
    #[allow(dead_code)] // used by the shell only
    pub(crate) fn nvme_err_each_newest(&self, n: usize, mut f: impl FnMut(&ErrorLogEntry)) {
        for e in self.nvme.err_log.borrow().iter().rev().take(n) {
            f(e);
        }
    }

    pub(crate) fn nvme_err_import(&self, count: u64, mut entries: Vec<ErrorLogEntry>) {
        let keep = entries.len().saturating_sub(64);
        entries.drain(..keep);
        self.nvme.err_count.set(count);
        // into the log's own buffer: it keeps the room for 64 entries, so logging an error never allocates
        let mut l = self.nvme.err_log.borrow_mut();
        l.clear();
        l.extend_from_slice(&entries);
    }

    pub(crate) fn nvme_account_io(&self, sqe: &Sqe, status: Status) {
        self.nor_touch(if status == Status::Success || status == Status::SanitizeInProgress { NOR_LAZY_NS } else { NOR_SOON_NS });
        // A command bounced by a running sanitize did no work: it is neither
        // counted nor logged as an error.
        let rejected = status == Status::SanitizeInProgress;
        if !rejected {
            let mut sm = self.nvme.smart.borrow_mut();
            let bytes = u64::from(sqe.nblocks) * PAGE_SIZE as u64;
            match sqe.op {
                Op::Read => {
                    sm.host_reads += 1;
                    sm.bytes_read += bytes;
                }
                Op::Write | Op::ZoneAppend | Op::Copy => {
                    sm.host_writes += 1;
                    sm.bytes_written += bytes;
                    if status == Status::Success {
                        sm.gde = false; // host data now on the media
                    }
                }
                _ => {}
            }
            // Media and Data Integrity Errors: uncorrectable reads, and the end-to-end protection checks that failed
            if status == Status::MediaError || matches!(status, Status::Other(s) if crate::pi::is_e2e_error(s)) {
                sm.media_errors += 1;
            }
        }
        if status != Status::Success && !rejected {
            // a PI check names the block it failed on (and a Copy's source namespace); other errors the command's first LBA
            match self.pi_err_take(sqe) {
                Some((nsid, lba)) => self.nvme.push_error(sqe.qid, sqe.cid, status.to_nvme(), lba, nsid),
                None => self.nvme.log_error(sqe, status),
            }
        }
        {
            let mut sqs = self.nvme.sqs.borrow_mut();
            let q = &mut sqs[sqe.qid as usize];
            q.outstanding = q.outstanding.saturating_sub(1);
        }
        self.nvme_health_check();
    }

    /// Recompute the critical-warning bits; a warning that newly asserts and is
    /// enabled in the Async Event Configuration raises an event.
    pub(crate) fn nvme_health_check(&self) {
        let cfg = self.nvme.features.borrow().async_event_config;
        let (over, under) = {
            let f = self.nvme.features.borrow();
            (f.temp_over, f.temp_under)
        };
        let old = self.nvme.critical_warning.get();
        let mut cw = old;

        if self.spare_pct() < SPARE_THRESHOLD_PCT {
            cw |= CW_SPARE;
        } else {
            cw &= !CW_SPARE;
        }
        // Over / under temperature on the composite and on sensor 1 (the same reading).  The warning
        // clears only TEMP_HYST_K inside the thresholds so sensor noise does not make it flap.
        let t = u32::from(self.temperature_k());
        let tripped = over.iter().any(|&o| t > u32::from(o)) || under.iter().any(|&u| t < u32::from(u));
        let clear = over.iter().all(|&o| t + u32::from(TEMP_HYST_K) <= u32::from(o))
            && under.iter().all(|&u| t >= u32::from(u) + u32::from(TEMP_HYST_K) || u == 0);
        if tripped {
            cw |= CW_TEMPERATURE;
        } else if clear {
            cw &= !CW_TEMPERATURE;
        }
        if self.nvme.smart.borrow().media_errors >= 1 {
            cw |= CW_RELIABILITY; // sticky
        }
        self.nvme.critical_warning.set(cw);
        #[cfg(feature = "pel")]
        if (cw ^ old) & CW_TEMPERATURE != 0 {
            if cw & CW_TEMPERATURE != 0 {
                warn!("temperature warning: {} K", t);
            } else {
                info!("temperature back in range: {} K", t);
            }
            self.pel_thermal(cw & CW_TEMPERATURE != 0, t as u16);
        }

        let rising = cw & !old;
        if rising & CW_SPARE != 0 && cfg & u32::from(CW_SPARE) != 0 {
            self.raise_event(AET_SMART, AEI_SMART_SPARE, LID_SMART);
        }
        if rising & CW_TEMPERATURE != 0 && cfg & u32::from(CW_TEMPERATURE) != 0 {
            self.raise_event(AET_SMART, AEI_SMART_TEMPERATURE, LID_SMART);
        }
        if rising & CW_RELIABILITY != 0 && cfg & u32::from(CW_RELIABILITY) != 0 {
            self.raise_event(AET_SMART, AEI_SMART_RELIABILITY, LID_SMART);
        }
        if rising != 0 {
            self.capture_critical_warning(cw);
        }
    }

    /// Telemetry capture for a rising critical warning, with the reason ("critical warning 0x..") built on the stack.  Kept out of line so its
    /// buffer is not part of the frame of the (large, many times nested) callers' futures.
    #[inline(never)]
    fn capture_critical_warning(&self, cw: u8) {
        const HEX: &[u8; 16] = b"0123456789abcdef";
        let mut msg = *b"critical warning 0x00";
        let n = msg.len();
        msg[n - 2] = HEX[usize::from(cw >> 4)];
        msg[n - 1] = HEX[usize::from(cw & 15)];
        self.telemetry_capture_ctrl(core::str::from_utf8(&msg).unwrap_or("critical warning"));
    }

    // ---- Format NVM -------------------------------------------------------------------------------

    /// Hold off new I/O, wait for in-flight commands and cached writes, and
    /// forget the write cache.  The caller clears `format_busy` when done.
    /// Returns the time at which the media operation may start.
    pub(crate) async fn drain_for_erase(&self) {
        self.nvme.format_busy_begin(); // new I/O is held off in `process`, on every controller of the subsystem
        while self.fw.sub_inflight.get() > 0 || self.fw.inflight.get() > 0 || self.fw.writes_in_flight.get() > 0 {
            sleep_ns(1000).await;
        }
    }

    /// Quiesce host I/O, drop all mappings (and physically erase for SES != 0).
    async fn admin_format(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let lbaf = cmd.cdw10 & 0xF;
        let ses = (cmd.cdw10 >> 9) & 7;
        let kv_ns = self.kv_active(cmd.nsid);
        let zns_ns = self.zns_active(cmd.nsid);
        let nvm_ns = if cmd.nsid == NSID_ALL { None } else { self.ns_io(cmd.nsid) };
        // the memory namespace: one format (index 0), and formatting it clears every byte (SLM 1.2 sections 4.1.3, 4.1.6.1)
        #[cfg(feature = "cs")]
        if cmd.nsid == NSID_SLM {
            if lbaf != 0 || cmd.cdw10 >> 4 & 0x1F != 0 {
                return (NvmeStatus::INVALID_FORMAT, 0);
            }
            self.nvme.cs.erase_slm();
            return (NvmeStatus::SUCCESS, 0);
        }
        if cmd.nsid != NSID_ALL && nvm_ns.is_none() && !kv_ns && !zns_ns {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        // A namespace that is only part of the media cannot be erased physically: it is deallocated.
        let partial = nvm_ns.filter(|e| e.nsze < LOGICAL_BLOCKS as u64);
        let newfmt = match self.pi_format_check(cmd.cdw10) {
            Ok(f) => f,
            Err(e) => return (e, 0),
        };
        if (kv_ns || zns_ns) && lbaf != 0 {
            return (NvmeStatus::INVALID_FORMAT, 0); // only the NVM namespaces have metadata formats
        }
        if ses > 2 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if self.opal_erase_denied(cmd.nsid) {
            return (NvmeStatus::ACCESS_DENIED, 0); // TCG Opal: a locked range keeps its data
        }
        #[cfg(feature = "nswp")]
        if self.nswp_blocks_admin(cmd.nsid) {
            return (NvmeStatus::NAMESPACE_WRITE_PROTECTED, 0);
        }
        if self.nvme.sanitize_active() {
            return (NvmeStatus::SANITIZE_IN_PROGRESS, 0);
        }
        // a namespace with its own media key can be erased cryptographically even when it is only part of the media
        let crypto = cfg!(feature = "crypto-erase") && ses == 2;
        if partial.is_some() && ses != 0 && !crypto {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        self.trace_fmt(format_args!("format nvm nsid {:#x} ses {ses}", cmd.nsid));
        self.selftest_abort_format();
        #[cfg(feature = "rsv")]
        self.rsv_forget_ns(cmd.nsid);
        self.drain_for_erase().await;
        #[cfg(feature = "crypto-erase")]
        if crypto && !kv_ns && !zns_ns {
            // SES 2: the namespace's keys (or, for every namespace, all keys) are replaced; the blocks are then deallocated as for SES 0
            if cmd.nsid == NSID_ALL {
                self.crypt_erase(|_| true);
            } else {
                let slots = self.crypt_ns_slots(cmd.nsid);
                self.crypt_erase(|s| slots.contains(&s));
            }
            if self.nor_attached() {
                let _ = self.nor_sync().await; // the new keys are durable before the command completes
            }
        }
        if let Some(e) = partial {
            self.fw.unpoison(e.base, e.nsze);
            {
                let mut ftl = self.ftl.lock().await;
                for l in e.base..e.base + e.nsze {
                    ftl.trim(l as u32);
                }
            }
            self.pi_set_format(&[cmd.nsid], newfmt).await;
            self.nvme.format_busy_clear();
            return (NvmeStatus::SUCCESS, 0);
        }
        if kv_ns || zns_ns {
            // Formatting the KV namespace deletes every key, the zoned namespace
            // resets every zone; NVM data is untouched.
            if kv_ns {
                if let Err(e) = self.kv_clear(cmd.nsid).await {
                    self.nvme.format_busy_clear();
                    return (e, 0);
                }
            } else if let Err(e) = self.zns_clear(cmd.nsid).await {
                self.nvme.format_busy_clear();
                return (e, 0);
            }
            self.nvme.format_busy_clear();
            return (NvmeStatus::SUCCESS, 0);
        }
        self.fw.poison_clear();
        // At most the static namespace and the three dynamic ones: a fixed array, no heap.
        let mut ids = [cmd.nsid; 4];
        let nvm_ids: &[u32] = if cmd.nsid == NSID_ALL {
            let mut n = 0;
            for id in [NSID, NS_DYN_FIRST, NS_DYN_FIRST + 1, NS_DYN_FIRST + 2].into_iter().filter(|&n| self.ns_io(n).is_some()) {
                ids[n] = id;
                n += 1;
            }
            &ids[..n]
        } else {
            &ids[..1]
        };
        self.pi_set_format(nvm_ids, newfmt).await;
        if cmd.nsid == NSID_ALL {
            if let Err(e) = self.kv_clear(NSID_ALL).await {
                self.nvme.format_busy_clear();
                return (e, 0);
            }
            if let Err(e) = self.zns_clear(NSID_ALL).await {
                self.nvme.format_busy_clear();
                return (e, 0);
            }
        }
        // a cryptographic erase needs no physical erase: the blocks are deallocated
        self.ftl.lock().await.format_namespace(ses != 0 && !crypto).await;
        self.nvme.format_busy_clear();
        (NvmeStatus::SUCCESS, 0)
    }

    // ---- Sanitize ------------------------------------------------------------------------------

    /// Block Erase sanitize.  The command completes as soon as the operation has
    /// started (commands already executing are drained first; media commands
    /// that had not been picked up yet are rejected); the erase then runs "in
    /// the background" for its modelled duration, during which media commands,
    /// Format NVM and further Sanitize commands are rejected with *Sanitize In
    /// Progress*.  Progress and completion are reported by the Sanitize Status log.
    /// Overwrite, Crypto Erase, Exit Failure Mode and (2.1+) Exit Media
    /// Verification State are not supported (SANICAP advertises Block Erase only);
    /// NDAS is accepted and ignored.
    #[cfg(feature = "sanitize")]
    async fn admin_sanitize(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let sanact = (cmd.cdw10 & 7) as u8;
        info!("sanitize action {}", sanact);
        if self.nvme.sanitize_active() {
            return (NvmeStatus::SANITIZE_IN_PROGRESS, 0);
        }
        // From 2.0 (ECN003) Exit Failure Mode succeeds when nothing is running and
        // the last sanitize did not fail (this drive's sanitize never fails).
        if sanact == SANACT_EXIT_FAILURE && self.nvme.version >= NvmeVersion::V2_0 {
            return (NvmeStatus::SUCCESS, 0);
        }
        let crypto = cfg!(feature = "crypto-erase") && sanact == SANACT_CRYPTO_ERASE;
        if sanact != SANACT_BLOCK_ERASE && !crypto {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if self.opal_erase_denied(NSID_ALL) {
            return (NvmeStatus::ACCESS_DENIED, 0); // TCG Opal: it would erase a locked range
        }
        self.drain_for_erase().await;
        let t = now_ns();
        self.fw.poison_clear();
        let _ = self.kv_clear(NSID_ALL).await; // the keys and zones go first, so the erase below takes their old pages with it
        let _ = self.zns_clear(NSID_ALL).await;
        #[cfg(feature = "crypto-erase")]
        if crypto {
            self.crypt_erase(|_| true); // every media key replaced: nothing written before can be decrypted
            if self.nor_attached() {
                let _ = self.nor_sync().await;
            }
        }
        self.ftl.lock().await.format_namespace(!crypto).await; // a crypto erase deallocates; a block erase erases
        let done = now_ns();
        // Publish the running state and open the gate in one synchronous step, so
        // I/O that was held off sees "sanitize active" and is rejected.
        self.trace(if crypto { "sanitize crypto erase started" } else { "sanitize block erase started" });
        self.selftest_abort(crate::selftest::DST_ABORT_CMD); // a running self-test cannot go on
        self.nvme.san_start.set(t);
        self.nvme.san_end.set(done.max(t + 1000)); // "in progress" for at least a microsecond, so the Sanitize Status log can show it
        {
            let mut sm = self.nvme.smart.borrow_mut();
            sm.san_ran = true;
            sm.san_cdw10 = cmd.cdw10;
            sm.gde = true;
        }
        #[cfg(feature = "cs")]
        self.nvme.cs.sanitize();
        self.nvme.format_busy_clear();
        (NvmeStatus::SUCCESS, 0)
    }

    // ---- I/O completion delivery (interrupt coalescing) -------------------------------------------------

    /// Deliver an I/O completion to the host, honouring interrupt coalescing:
    /// THR (0's based) completions or TIME x 100 us, whichever comes first.
    /// TIME = 0 disables coalescing.
    pub(crate) fn deliver_completion(&self, cqe: Cqe, submit_ns: u64, qid: u16) {
        let (iv, ien) = {
            let cqid = self.nvme.sqs.borrow().get(qid as usize).map_or(0, |q| q.cqid);
            self.nvme.cqs.borrow().get(cqid as usize).map_or((0, true), |q| (q.iv, q.ien))
        };
        let tag = if ien { iv } else { iv | crate::msix::NO_IRQ };
        if self.vector_masked(iv) {
            self.regs.hold(cqe, submit_ns, tag); // INTMS: the interrupt (and so the completion) waits
            return;
        }
        self.deliver_completion_iv(cqe, submit_ns, tag);
    }

    /// Completion path after the interrupt mask, without coalescing: straight to the host.
    #[cfg(not(feature = "coalescing"))]
    pub(crate) fn deliver_completion_iv(&self, cqe: Cqe, submit_ns: u64, tag: u16) {
        self.led.kick();
        self.dbbuf_cq_post(cqe.cid, false);
        self.host.complete(Cqe { latency_ns: now_ns() - submit_ns, ..cqe });
        self.msix_fire(tag);
    }

    /// Without coalescing nothing is held.
    #[cfg(not(feature = "coalescing"))]
    pub(crate) fn flush_irq(&self) {}

    /// Without coalescing there is no timer: never finishes.
    #[cfg(not(feature = "coalescing"))]
    pub async fn irq_coalescer(&self) -> Infallible {
        core::future::pending().await
    }

    /// Completion path after the interrupt mask (coalescing, then the host).
    #[cfg(feature = "coalescing")]
    pub(crate) fn deliver_completion_iv(&self, cqe: Cqe, submit_ns: u64, tag: u16) {
        self.led.kick();
        let (thr, time) = {
            let f = self.nvme.features.borrow();
            ((f.irq_coalescing & 0xFF) as usize, u64::from((f.irq_coalescing >> 8) & 0xFF))
        };
        let now = now_ns();
        let vec = tag & !crate::msix::NO_IRQ;
        let cd = (vec as usize) < crate::msix::NVEC && self.nvme.ivcd.get() >> vec & 1 != 0;
        if time == 0 || cd {
            self.dbbuf_cq_post(cqe.cid, false);
            self.host.complete(Cqe { latency_ns: now - submit_ns, ..cqe });
            self.msix_fire(tag);
            return;
        }
        let must_flush = {
            let mut pend = self.nvme.irq_pending.borrow_mut();
            if pend.is_empty() {
                self.nvme.irq_deadline.set(now + time * 100_000);
                self.nvme.irq_kick.signal(());
            }
            pend.push((cqe, submit_ns, tag));
            pend.len() > thr
        };
        if must_flush {
            self.flush_irq();
        }
    }

    /// Raise the (single) interrupt for everything held so far.
    #[cfg(feature = "coalescing")]
    pub(crate) fn flush_irq(&self) {
        let mut items = core::mem::take(&mut *self.nvme.irq_pending.borrow_mut());
        let now = now_ns();
        for &(c, submitted, _) in &items {
            self.dbbuf_cq_post(c.cid, false);
            self.host.complete(Cqe { latency_ns: now - submitted, ..c });
        }
        // One message per vector per flush, in order of first appearance.  `items` holds at most one flush worth (the coalescing threshold, at most 256),
        // so looking back for an earlier item with the same vector is cheap and needs no list of the vectors seen.
        for (i, &(_, _, tag)) in items.iter().enumerate() {
            if !items[..i].iter().any(|&(_, _, t)| t == tag) {
                self.msix_fire(tag);
            }
        }
        // Hand the (now empty) buffer back so its capacity is reused: the next coalesced completion does not allocate.  Anything queued meanwhile stays.
        items.clear();
        let mut slot = self.nvme.irq_pending.borrow_mut();
        if slot.is_empty() {
            core::mem::swap(&mut *slot, &mut items);
        }
    }

    /// Fires the coalescing timer: flush when the aggregation time expires.
    #[cfg(feature = "coalescing")]
    pub async fn irq_coalescer(&self) -> Infallible {
        loop {
            self.nvme.irq_kick.wait().await;
            loop {
                if self.nvme.irq_pending.borrow().is_empty() {
                    break;
                }
                let deadline = self.nvme.irq_deadline.get();
                if now_ns() >= deadline {
                    self.flush_irq();
                    break;
                }
                sleep_until_ns(deadline).await;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Host side: admin queue API
// ---------------------------------------------------------------------------

impl Ssd {
    /// Non-blocking admin submit (rings the admin SQ doorbell).
    pub fn admin_submit(&self, cmd: AdminCmd) -> Result<AdminTicket, HostError> {
        self.admin_submit_inner(cmd, true)
    }

    /// Submit an admin command; `gated = false` is the management (NVMe-MI) path, which does not need CC.EN.
    pub(crate) fn admin_submit_inner(&self, mut cmd: AdminCmd, gated: bool) -> Result<AdminTicket, HostError> {
        let n = &self.nvme;
        self.ka_poll();
        if gated && !self.regs.operational() {
            return Err(HostError::NotReady);
        }
        if n.admin_outstanding.get() >= ADMIN_QUEUE_DEPTH - 1 {
            return Err(HostError::QueueFull);
        }
        let cid = {
            let mut used = n.admin_cid_used.borrow_mut();
            match used.iter().position(|u| !*u) {
                Some(c) => {
                    used[c] = true;
                    c
                }
                None => return Err(HostError::QueueFull),
            }
        };
        cmd.cid = cid as u16;
        cmd.submit_ns = now_ns();
        self.ka_on_submit(cmd.opcode);
        if n.admin_sq.try_send(cmd).is_err() {
            n.admin_cid_used.borrow_mut()[cid] = false;
            return Err(HostError::QueueFull);
        }
        n.admin_cpl[cid].reset();
        n.admin_outstanding.set(n.admin_outstanding.get() + 1);
        self.dbbuf_sq_submit(0, cid as u16, true);
        self.ps_on_submit();
        Ok(AdminTicket(cid as u16))
    }

    pub async fn admin_wait(&self, t: AdminTicket) -> AdminCqe {
        let cqe = self.nvme.admin_cpl[t.0 as usize].wait().await;
        self.dbbuf_cq_consume(t.0, true);
        self.nvme.admin_cid_used.borrow_mut()[t.0 as usize] = false;
        self.nvme.admin_outstanding.set(self.nvme.admin_outstanding.get() - 1);
        self.ps_check_idle();
        cqe
    }

    /// Submit (retrying while the admin queue is full) and wait.
    pub async fn admin(&self, cmd: AdminCmd) -> AdminCqe {
        loop {
            match self.admin_submit(cmd) {
                Ok(t) => return self.admin_wait(t).await,
                Err(HostError::NotReady) => {
                    // controller disabled: the command is never seen by the firmware
                    return AdminCqe { cid: 0, dw0: 0, status: NvmeStatus::INTERNAL_ERROR, latency_ns: 0 };
                }
                Err(_) => sleep_ns(1000).await,
            }
        }
    }

    /// A host buffer reserved for the convenience helpers below.
    pub(crate) fn admin_buf(&self) -> u64 {
        if let Some(a) = self.nvme.host_buf.get() { a } else {
            let a = self.host_alloc(ADMIN_XFER_MAX); // contiguous: PRP2 = the second page
            self.nvme.host_buf.set(Some(a));
            a
        }
    }

    #[cfg(feature = "host")]
    pub async fn identify_controller(&self) -> Result<IdCtrl, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::identify(CNS_CONTROLLER, 0, buf)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(parse_identify_controller(&self.host_copy_out(buf, 4096)))
    }

    #[cfg(feature = "host")]
    pub async fn identify_namespace(&self, nsid: u32) -> Result<IdNs, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::identify(CNS_NAMESPACE, nsid, buf)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(self.host_with(buf, 4096, |b| parse_identify_namespace(b)))
    }

    #[cfg(feature = "host")]
    /// Namespace Identification Descriptor list: `(NIDT, NID)` pairs.
    pub async fn identify_ns_descriptors(&self, nsid: u32) -> Result<Vec<(u8, Vec<u8>)>, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::identify(CNS_NS_DESCRIPTORS, nsid, buf)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(parse_ns_descriptors(&self.host_copy_out(buf, 4096)))
    }

    #[cfg(feature = "host")]
    pub async fn identify_ns_list(&self, after: u32) -> Result<Vec<u32>, NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd::identify(CNS_ACTIVE_NS_LIST, after, buf)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(parse_ns_list(&self.host_copy_out(buf, 4096)))
    }

    /// Read `len` bytes (multiple of 4, at most 4096) of a log page.
    pub async fn get_log_page(&self, lid: u8, len: usize, rae: bool) -> Result<Vec<u8>, NvmeStatus> {
        self.get_log_page_at(lid, len, 0, rae).await
    }

    pub async fn get_log_page_at(
        &self,
        lid: u8,
        len: usize,
        offset: u64,
        rae: bool,
    ) -> Result<Vec<u8>, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, len, 0);
        let c = self.admin(AdminCmd::get_log_page(lid, NSID_ALL, buf, len as u32, rae, offset)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(self.host_copy_out(buf, len))
    }

    pub async fn smart_log(&self, rae: bool) -> Result<SmartInfo, NvmeStatus> {
        Ok(parse_smart_log(&self.get_log_page(LID_SMART, 512, rae).await?))
    }

    #[cfg(feature = "host")]
    pub async fn error_log(&self, rae: bool) -> Result<Vec<ErrorLogEntry>, NvmeStatus> {
        Ok(parse_error_log(&self.get_log_page(LID_ERROR, (ELPE as usize + 1) * 64, rae).await?))
    }

    #[cfg(feature = "host")]
    pub async fn set_feature(&self, fid: u8, value: u32) -> AdminCqe {
        self.admin(AdminCmd::set_features(fid, value, false)).await
    }

    #[cfg(feature = "host")]
    /// Write Atomicity Normal: `disable = true` lets writes be stored block by block (no AWUN guarantee).
    pub async fn set_write_atomicity_normal(&self, disable: bool) -> NvmeStatus {
        self.set_feature(FID_WRITE_ATOMICITY, u32::from(disable)).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_feature(&self, fid: u8) -> AdminCqe {
        self.admin(AdminCmd::get_features(fid, 0)).await
    }

    /// Create CQ `qid` then SQ `qid` (attached to it), both `entries` deep.
    pub async fn create_io_queue_pair(&self, qid: u16, entries: u16) -> Result<(), NvmeStatus> {
        self.create_io_queue_pair_prio(qid, entries, 0).await
    }

    /// `create_io_queue_pair` with the SQ's priority class (QPRIO: 0 urgent, 1 high, 2 medium, 3 low).
    pub async fn create_io_queue_pair_prio(&self, qid: u16, entries: u16, prio: u8) -> Result<(), NvmeStatus> {
        let cq_mem = self.host_alloc(entries as usize * 16);
        let c = self.admin(AdminCmd::create_io_cq(qid, entries, cq_mem, true, qid)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let sq_mem = self.host_alloc(entries as usize * 64);
        let c = self.admin(AdminCmd::create_io_sq(qid, entries, sq_mem, qid, prio)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(())
    }

    /// Create several queue pairs: `(qid, entries, priority class)` each (QPRIO: 0 urgent, 1 high, 2 medium, 3 low).  Stops at the first failure and
    /// returns it with the index of the pair that failed.
    pub async fn create_io_queue_pairs(&self, pairs: &[(u16, u16, u8)]) -> Result<(), (usize, NvmeStatus)> {
        for (i, &(qid, entries, prio)) in pairs.iter().enumerate() {
            self.create_io_queue_pair_prio(qid, entries, prio).await.map_err(|s| (i, s))?;
        }
        Ok(())
    }

    /// Delete SQ `qid` then CQ `qid`.
    pub async fn delete_io_queue_pair(&self, qid: u16) -> Result<(), NvmeStatus> {
        let c = self.admin(AdminCmd::delete_io_sq(qid)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let c = self.admin(AdminCmd::delete_io_cq(qid)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(())
    }

    /// Park an Asynchronous Event Request; `admin_wait` the ticket for the event.
    pub fn async_event_request(&self) -> Result<AdminTicket, HostError> {
        self.admin_submit(AdminCmd::async_event_request())
    }

    #[cfg(feature = "host")]
    pub async fn abort(&self, sqid: u16, cid: u16) -> AdminCqe {
        self.admin(AdminCmd::abort(sqid, cid)).await
    }

    #[cfg(feature = "host")]
    /// Format NVM (`ses`: 0 = unmap only, 1 = erase user data, 2 = crypto erase).
    pub async fn format_nvm(&self, ses: u8) -> NvmeStatus {
        self.admin(AdminCmd::format_nvm(NSID, 0, ses)).await.status
    }

    #[cfg(all(feature = "host", feature = "sanitize"))]
    /// Start a Block Erase sanitize (the command completes once it has started).
    pub async fn sanitize_block_erase(&self) -> NvmeStatus {
        self.admin(AdminCmd::sanitize(SANACT_BLOCK_ERASE, false, false)).await.status
    }

    #[cfg(feature = "sanitize")]
    pub async fn sanitize_log(&self) -> Result<SanitizeLog, NvmeStatus> {
        Ok(parse_sanitize_log(&self.get_log_page(LID_SANITIZE, 512, true).await?))
    }

    #[cfg(feature = "host")]
    /// LIDs reported by the Supported Log Pages log.
    pub async fn supported_log_pages(&self) -> Result<Vec<u8>, NvmeStatus> {
        Ok(parse_supported_log_pages(&self.get_log_page(LID_SUPPORTED, 1024, true).await?))
    }

    #[cfg(feature = "host")]
    /// `(admin, io)` supported commands with their effects.
    pub async fn commands_effects(&self) -> Result<(Vec<(u8, u32)>, Vec<(u8, u32)>), NvmeStatus> {
        Ok(parse_cmd_effects(&self.get_log_page(LID_CMD_EFFECTS, 4096, true).await?))
    }

    #[cfg(feature = "host")]
    /// Features the controller reports as supported, with their effects (log page 12h; 2.0+).
    pub async fn feature_effects(&self) -> Result<Vec<(u8, u32)>, NvmeStatus> {
        Ok(parse_feature_effects(&self.get_log_page(LID_FEATURE_EFFECTS, 4096, true).await?))
    }

    // ---- emulator hooks -------------------------------------------------------------------------------

    /// Number of Async Event Requests currently parked in the controller.
    /// (SQs, CQs) that exist.
    #[allow(dead_code)] // used by the shell only
    pub(crate) fn queue_counts(&self) -> (usize, usize) {
        let s = self.nvme.sqs.borrow().iter().skip(1).filter(|q| q.exists).count();
        let c = self.nvme.cqs.borrow().iter().skip(1).filter(|q| q.exists).count();
        (s, c)
    }

    #[allow(dead_code)] // used by the shell only
    pub(crate) fn nvme_temp_overridden(&self) -> bool {
        self.nvme.temp_override.get().is_some()
    }

    /// (events waiting for an AER command, mask of event types held back until their log page is read)
    pub fn aer_pending(&self) -> (usize, u8) {
        (self.nvme.aer_events.borrow().len(), self.nvme.aer_masked.get())
    }

    pub fn aer_outstanding(&self) -> usize {
        self.nvme.aer_waiting.borrow().len()
    }

    /// Add `dt` to the warning / critical composite temperature time counters (SMART log) according to
    /// the current temperature: warning = WCTEMP <= T < CCTEMP, critical = T >= CCTEMP.
    pub(crate) fn account_temperature_time(&self, dt: u64) {
        let t = self.temperature_k();
        let mut sm = self.nvme.smart.borrow_mut();
        if t >= TEMP_WARN_K {
            self.nor_touch(NOR_LAZY_NS);
        }
        if t >= TEMP_CRIT_K {
            sm.crit_temp_ns += dt;
        } else if t >= TEMP_WARN_K {
            sm.warn_temp_ns += dt;
        }
    }

    /// Current critical-warning bits (SMART byte 0).
    pub fn critical_warning(&self) -> u8 {
        self.nvme.critical_warning.get()
    }

    /// Force the composite temperature (kelvin); `None` returns to the load model.
    /// Evaluated on the next I/O completion or Set Features.
    pub fn nvme_set_temperature(&self, k: Option<u16>) {
        self.nvme.temp_override.set(k);
    }
}

/// Zeroes a PRP pool page of controller DRAM when dropped.
#[cfg(feature = "tcg")]
pub(crate) struct PageWipe<'a> {
    ssd: &'a Ssd,
    off: usize,
    len: usize,
}

#[cfg(feature = "tcg")]
impl Drop for PageWipe<'_> {
    fn drop(&mut self) {
        // (skipped only if `mem` is borrowed at this very moment, which no caller does)
        if let Ok(mut m) = self.ssd.mem.try_borrow_mut() {
            wipe(&mut m.dev[self.off..self.off + self.len]);
        }
    }
}
