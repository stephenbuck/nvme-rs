//! NVMe admin command set: opcodes, status codes, command/completion
//! structures, and byte-exact builders/parsers for the Identify data
//! structures and log pages.  Pure data code (no tasks, no state).
//!
//! Targets the NVMe Base Specification family **1.4 to 2.4**: the controller
//! presents itself as any one of the revisions in [`NvmeVersion`] (default 2.4)
//! and the handful of behaviours that differ between them are gated on it
//! (`docs/NVME.md` has the matrix).  Layouts are little-endian; only the
//! fields this controller implements are filled, everything else is zero.
//!
//! Optional features whose layouts are not public in the revision change
//! lists (Rate Limiting, Voltage Threshold/Measurement, sanitize media
//! verification / purge bits, ...) are *not* implemented; see docs/NVME.md.

#[cfg(feature = "host")]
use alloc::string::String;
#[cfg(feature = "host")]
use alloc::vec;
#[cfg(feature = "host")]
use alloc::vec::Vec;

use crate::config::*;
use crate::types::Status;

// ---- admin opcodes -------------------------------------------------------------
pub const OP_DELETE_IOSQ: u8 = 0x00;
pub const OP_CREATE_IOSQ: u8 = 0x01;
pub const OP_GET_LOG_PAGE: u8 = 0x02;
pub const OP_DELETE_IOCQ: u8 = 0x04;
pub const OP_CREATE_IOCQ: u8 = 0x05;
pub const OP_IDENTIFY: u8 = 0x06;
pub const OP_ABORT: u8 = 0x08;
pub const OP_SET_FEATURES: u8 = 0x09;
pub const OP_GET_FEATURES: u8 = 0x0A;
pub const OP_NS_MGMT: u8 = 0x0D;
pub const OP_ASYNC_EVENT_REQUEST: u8 = 0x0C;
pub const OP_KEEP_ALIVE: u8 = 0x18;
pub const OP_VIRT_MGMT: u8 = 0x1C;
pub const OP_TRACK_SEND: u8 = 0x3D;
pub const OP_TRACK_RECEIVE: u8 = 0x3E;
pub const OP_MIGRATION_SEND: u8 = 0x41;
pub const OP_MIGRATION_RECEIVE: u8 = 0x42;
pub const OP_NS_ATTACH: u8 = 0x15;
pub const OP_DEVICE_SELF_TEST: u8 = 0x14;
pub const OP_CROSS_CONTROLLER_RESET: u8 = 0x38;
pub const OP_FW_COMMIT: u8 = 0x10;
pub const OP_FW_DOWNLOAD: u8 = 0x11;
pub const OP_FORMAT_NVM: u8 = 0x80;
pub const OP_SANITIZE: u8 = 0x84;
/// Sanitize Namespace (Base 2.3 section 5.2.23): a Crypto Erase of one namespace (features `sanitize` and `crypto-erase`, 2.3+).
pub const OP_SANITIZE_NS: u8 = 0x8C;
/// Sanitize Status log SSTAT bit 10: Namespace Data Erased (a namespace sanitization target).
pub const SSTAT_NDE: u16 = 1 << 10;
pub const OP_SECURITY_SEND: u8 = 0x81;
pub const OP_SECURITY_RECEIVE: u8 = 0x82;
// Computational Programs command set (CSI 04h) admin commands
pub const OP_LOAD_PROGRAM: u8 = 0x85;
pub const OP_PROGRAM_ACTIVATION: u8 = 0x88;
pub const OP_MEMORY_RANGE_SET_MGMT: u8 = 0x89;
// I/O opcodes of the computational command sets (the opcode space is per command set)
pub const IO_EXECUTE_PROGRAM: u8 = 0x01; // CSI 04h
pub const IO_SLM_COPY: u8 = 0x01; // CSI 03h
pub const IO_SLM_READ: u8 = 0x02;
pub const IO_SLM_FILL: u8 = 0x04;
pub const IO_SLM_WRITE: u8 = 0x05;

// ---- command set identifiers and the namespaces they live in ------------------------------
pub const CSI_NVM: u8 = 0;
pub const CSI_SLM: u8 = 3;
pub const CSI_KV: u8 = 1;
pub const CSI_ZNS: u8 = 2;
pub const CSI_COMPUTE: u8 = 4;
/// Namespace 1: NVM command set (the SSD). Namespaces 2 and 3 exist from 2.0:
/// a Compute namespace (Computational Programs) and a Subsystem Local Memory
/// namespace that programs operate on.
pub const NSID_COMPUTE: u32 = 2;
pub const NSID_SLM: u32 = 3;
/// Namespace 4 (2.0+): Key Value command set.
pub const NSID_KV: u32 = 4;
/// Key Value command set Specification Version Descriptor (KV 1.3 Figure 44): revision 1.0.0, the one implemented.
pub const KV_SPEC_VERSION: u32 = 0x0001_0000;
/// Namespace 5 (2.0+): Zoned Namespace command set.
pub const NSID_ZNS: u32 = 5;

/// Command set of namespace `nsid` at revision `ver` (`None` = no such namespace).
#[must_use]
pub fn ns_csi(ver: NvmeVersion, nsid: u32) -> Option<u8> {
    match nsid {
        1 => Some(CSI_NVM),
        2 if cfg!(feature = "cs") && ver >= NvmeVersion::V2_0 => Some(CSI_COMPUTE),
        3 if cfg!(feature = "cs") && ver >= NvmeVersion::V2_0 => Some(CSI_SLM),
        4 if cfg!(feature = "kv") && ver >= NvmeVersion::V2_0 => Some(CSI_KV),
        5 if cfg!(feature = "zns") && ver >= NvmeVersion::V2_0 => Some(CSI_ZNS),
        _ => None,
    }
}

/// Extra NSIDs (6 ..= 5 + NS_DYN_COUNT) that namespace management can use for NVM namespaces (2.0+).
/// NSID 1 is the default full-size NVM namespace and can be deleted and created again.
pub const NS_DYN_FIRST: u32 = 6;
pub const NS_DYN_COUNT: u32 = 11;

/// Number of namespaces (Identify Controller NN).
#[must_use]
pub fn num_namespaces(ver: NvmeVersion) -> u32 {
    if ver >= NvmeVersion::V2_0 { 5 + NS_DYN_COUNT } else { 1 }
}

/// NVMe Base Specification revision the controller claims to implement.
/// Ordered, so `ver >= NvmeVersion::V2_0` reads naturally.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug, Hash)]
#[derive(Default)]
pub enum NvmeVersion {
    V1_4,
    V2_0,
    V2_1,
    V2_2,
    V2_3,
    #[default]
    V2_4,
}

impl NvmeVersion {
    pub const ALL: [NvmeVersion; 6] = [
        NvmeVersion::V1_4,
        NvmeVersion::V2_0,
        NvmeVersion::V2_1,
        NvmeVersion::V2_2,
        NvmeVersion::V2_3,
        NvmeVersion::V2_4,
    ];

    /// Value of the VS register / Identify Controller VER field:
    /// major (31:16), minor (15:8), tertiary (7:0).
    #[must_use]
    pub const fn vs(self) -> u32 {
        match self {
            NvmeVersion::V1_4 => 0x0001_0400,
            NvmeVersion::V2_0 => 0x0002_0000,
            NvmeVersion::V2_1 => 0x0002_0100,
            NvmeVersion::V2_2 => 0x0002_0200,
            NvmeVersion::V2_3 => 0x0002_0300,
            NvmeVersion::V2_4 => 0x0002_0400,
        }
    }

    #[must_use]
    pub fn from_vs(vs: u32) -> Option<Self> {
        Self::ALL.into_iter().find(|v| v.vs() == vs)
    }

    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            NvmeVersion::V1_4 => "1.4",
            NvmeVersion::V2_0 => "2.0",
            NvmeVersion::V2_1 => "2.1",
            NvmeVersion::V2_2 => "2.2",
            NvmeVersion::V2_3 => "2.3",
            NvmeVersion::V2_4 => "2.4",
        }
    }
}

/// CNTRLTYPE: I/O controller.
pub const CNTRLTYPE_IO: u8 = 1;

// ---- Sanitize action (CDW10 bits 2:0) ----------------------------------------
pub const SANACT_EXIT_FAILURE: u8 = 1;
pub const SANACT_BLOCK_ERASE: u8 = 2;
pub const SANACT_OVERWRITE: u8 = 3;
pub const SANACT_CRYPTO_ERASE: u8 = 4;
/// SANICAP bit 1: Block Erase Sanitize supported (the only action this drive has).
/// Identify Controller OCFS bits: Copy descriptor formats 0 and 2 (cross-namespace).
pub const OCFS_FMT0: u16 = 1 << 0;
pub const OCFS_FMT2: u16 = 1 << 2;
/// Identify Controller OCFS bits: Copy descriptor formats 1 and 3, the 40 byte ones of the 32b and 64b guard PI formats.
pub const OCFS_FMT1: u16 = 1 << 1;
pub const OCFS_FMT3: u16 = 1 << 3;
/// Identify Controller CTRATT bit 15: Extended LBA Formats Supported (ELBAS).
pub const CTRATT_ELBAS: u32 = 1 << 15;
pub const SANICAP_BES: u32 = 1 << 1;
/// SANICAP bit 0: Crypto Erase Sanitize supported (feature `crypto-erase`).
pub const SANICAP_CES: u32 = 1 << 0;
/// FNA bit 2: cryptographic erase is supported as part of the secure erase functionality (Format NVM SES 2; feature `crypto-erase`).
pub const FNA_CRYPTO_ERASE: u8 = 1 << 2;

// ---- identify CNS values ----------------------------------------------------------
pub const CNS_NAMESPACE: u8 = 0x00;
pub const CNS_CONTROLLER: u8 = 0x01;
pub const CNS_ACTIVE_NS_LIST: u8 = 0x02;
/// Namespace management (2.0+): allocated NSID list, allocated namespace, controllers a namespace
/// is attached to, controllers in the subsystem.
pub const CNS_ALLOC_NS_LIST: u8 = 0x10;
pub const CNS_ALLOC_NS: u8 = 0x11;
pub const CNS_NS_CTRL_LIST: u8 = 0x12;
pub const CNS_CTRL_LIST: u8 = 0x13;
pub const CNS_PRIMARY_CAPS: u8 = 0x14;
pub const CNS_SECONDARY_LIST: u8 = 0x15;
/// Namespace Identification Descriptor list (1.3+).
pub const CNS_NS_DESCRIPTORS: u8 = 0x03;
/// NVM-command-set-specific Identify Namespace / Controller and the I/O Command
/// Set Independent Identify Namespace (2.0+; CSI in CDW11 bits 31:24).
pub const CNS_NVM_NAMESPACE: u8 = 0x05;
pub const CNS_NVM_CONTROLLER: u8 = 0x06;
pub const CNS_NS_INDEPENDENT: u8 = 0x08;
/// I/O Command Set specific active namespace list (2.0+; CSI in CDW11 31:24).
pub const CNS_IO_ACTIVE_NS_LIST: u8 = 0x07;

/// Namespace identifier types (NIDT) in the descriptor list.
pub const NIDT_NGUID: u8 = 2;
pub const NIDT_CSI: u8 = 4;

// ---- log page identifiers -----------------------------------------------------------
pub const LID_SUPPORTED: u8 = 0x00;
pub const LID_ERROR: u8 = 0x01;
pub const LID_SMART: u8 = 0x02;
pub const LID_FW_SLOT: u8 = 0x03;
pub const LID_CHANGED_NS: u8 = 0x04;
/// Changed Allocated Namespace List (2.1+).
pub const LID_CHANGED_ALLOC_NS: u8 = 0x1C;
/// Sanitize Namespace Status List (2.3+, with Sanitize Namespace).
pub const LID_SANITIZE_NS_LIST: u8 = 0x7F;

/// Identify Controller CTRATT bit 3 (libnvme `enum nvme_id_ctrl_ctratt`): Read Recovery Levels.
pub const CTRATT_READ_RECOVERY_LEVELS: u32 = 1 << 3;
/// Feature Identifiers Supported and Effects (2.0).
pub const LID_FEATURE_EFFECTS: u8 = 0x12;
pub const LID_CMD_EFFECTS: u8 = 0x05;
/// Device Self-test.
pub const LID_SELF_TEST: u8 = 0x06;
/// Telemetry Host-Initiated / Controller-Initiated.
pub const LID_TELEMETRY_HOST: u8 = 0x07;
pub const LID_TELEMETRY_CTRL: u8 = 0x08;
pub const LID_SANITIZE: u8 = 0x81;
/// LBA Status Information log (0Eh).
pub const LID_LBA_STATUS: u8 = 0x0E;
// Computational Programs command set log pages (2.0+ personalities)
pub const LID_PROGRAM_LIST: u8 = 0x82;
pub const LID_PROGRAM_TYPES: u8 = 0x83;
pub const LID_MEMORY_RANGE_SETS: u8 = 0x84;
/// Host Addressable Namespaces (layout from memory, unverified).
/// Host Addressable Namespaces: this drive's own log, not in Computational Programs 1.2, so in the vendor specific range.
pub const LID_HOST_ADDRESSABLE_NS: u8 = 0xE5;

/// Log pages this controller supports at revision `ver` (reported by LID 00h).
/// The Supported Log Pages log itself exists from 2.0 on.
#[cfg(feature = "host")]
#[must_use]
pub fn supported_lids(ver: NvmeVersion) -> Vec<u8> {
    let mut v = Vec::new();
    for_each_supported_lid(ver, &mut |l| v.push(l));
    v
}

/// [`supported_lids`] without building a list: calls `f` for each LID.
pub fn for_each_supported_lid(ver: NvmeVersion, f: &mut dyn FnMut(u8)) {
    for_each_lid_unfiltered(ver, &mut |l| {
        if crate::optional::lid_enabled(l) {
            f(l);
        }
    });
}

fn for_each_lid_unfiltered(ver: NvmeVersion, f: &mut dyn FnMut(u8)) {
    if ver >= NvmeVersion::V2_0 {
        f(LID_SUPPORTED);
    }
    for l in [LID_ERROR, LID_SMART, LID_FW_SLOT] {
        f(l);
    }
    if ver >= NvmeVersion::V2_0 {
        f(LID_CHANGED_NS);
    }
    if ver >= NvmeVersion::V2_1 {
        f(LID_CHANGED_ALLOC_NS);
    }
    if cfg!(feature = "zns") && ver >= NvmeVersion::V2_0 {
        f(LID_CHANGED_ZONE_LIST);
    }
    f(LID_CMD_EFFECTS);
    for l in [LID_SELF_TEST, LID_TELEMETRY_HOST, LID_TELEMETRY_CTRL] {
        f(l);
    }
    f(LID_LBA_STATUS);
    crate::logpages::for_each_ext_lid(ver, f);
    if ver >= NvmeVersion::V2_0 {
        f(LID_FEATURE_EFFECTS);
    }
    if cfg!(feature = "rsv") {
        f(0x80); // Reservation Notification
    }
    f(LID_SANITIZE);
    if cfg!(all(feature = "sanitize", feature = "crypto-erase")) && ver >= NvmeVersion::V2_3 {
        f(LID_SANITIZE_NS_LIST);
    }
    if cfg!(feature = "pel") {
        f(0x0D); // Persistent Event Log
    }
    if cfg!(feature = "cs") && ver >= NvmeVersion::V2_0 {
        for l in [LID_PROGRAM_LIST, LID_PROGRAM_TYPES, LID_MEMORY_RANGE_SETS, LID_HOST_ADDRESSABLE_NS] {
            f(l);
        }
    }
}

// ---- feature identifiers --------------------------------------------------------------
/// Bits of a Feature Identifiers Supported and Effects entry: supported, UUID dependent changes,
/// namespace capability changed, namespace inventory changed, controller capability changed.
pub const FE_FSUPP: u32 = 1 << 0;
pub const FE_UDCC: u32 = 1 << 1;
pub const FE_NCC: u32 = 1 << 2;
pub const FE_NIC: u32 = 1 << 3;
pub const FE_CCC: u32 = 1 << 4;
pub const FID_ARBITRATION: u8 = 0x01;
pub const FID_POWER_MGMT: u8 = 0x02;
pub const FID_TEMP_THRESHOLD: u8 = 0x04;
pub const FID_VOLATILE_WC: u8 = 0x06;
pub const FID_NUM_QUEUES: u8 = 0x07;
pub const FID_IRQ_COALESCING: u8 = 0x08;
/// Interrupt Vector Configuration: CDW11 IV (15:0), CD (16) = coalescing disable for that vector.
pub const FID_IRQ_VECTOR_CONFIG: u8 = 0x09;
pub const FID_ASYNC_EVENT_CFG: u8 = 0x0B;
/// Write Atomicity Normal: bit 0 = DN (disable normal write atomicity).
pub const FID_WRITE_ATOMICITY: u8 = 0x0A;
/// Software Progress Marker (pre-boot software load count).
pub const FID_SOFTWARE_PROGRESS: u8 = 0x80;

// ---- async event types / info -----------------------------------------------------------
pub const AET_ERROR: u8 = 0;
pub const AET_SMART: u8 = 1;
pub const AEI_SMART_RELIABILITY: u8 = 0;
pub const AEI_SMART_TEMPERATURE: u8 = 1;
pub const AEI_SMART_SPARE: u8 = 2;
/// Notice events (type 2); enabled per kind in the Async Event Configuration feature.
pub const AET_NOTICE: u8 = 2;
pub const AEI_NOTICE_NS_CHANGED: u8 = 0; // Namespace Attribute Changed (log page 04h)
pub const AEI_NOTICE_FW_ACTIVATION: u8 = 1;
/// Zone Descriptor Changed (ZNS; log page BFh, Async Event Configuration bit 27).  The value 0Bh is from memory, unchecked.
pub const AEI_NOTICE_ZONE_CHANGED: u8 = 0x0B;
pub const AEC_ZONE_NOTICE: u32 = 1 << 27;
pub const LID_CHANGED_ZONE_LIST: u8 = 0xBF; // Firmware Activation Starting (log page 03h)
/// Async Event Configuration bit 9: Firmware Activation Notices.
pub const AEC_NS_ATTR_NOTICE: u32 = 1 << 8;
pub const AEC_FW_ACTIVATION_NOTICE: u32 = 1 << 9;
/// AEC bit: LBA Status Information Alert notice.
pub const AEC_LBA_STATUS_NOTICE: u32 = 1 << 13;

// ---- critical warning bits (SMART byte 0 / async event config bits 0..4) ------------------
pub const CW_SPARE: u8 = 1 << 0;
pub const CW_TEMPERATURE: u8 = 1 << 1;
pub const CW_RELIABILITY: u8 = 1 << 2;
pub const CW_READ_ONLY: u8 = 1 << 3;

/// The single namespace.
pub const NSID: u32 = 1;
pub const NSID_ALL: u32 = 0xFFFF_FFFF;

/// Controller limits advertised in Identify.
pub const AERL: u8 = 3; // 4 outstanding Async Event Requests
pub const ELPE: u8 = 15; // 16 error log entries (0's based)
const MDTS_LOG2: u8 = MAX_XFER_BLOCKS.ilog2() as u8; // 2^MDTS * 4 KiB = MAX_XFER_BLOCKS pages (16: 64 KiB)

pub const SERIAL: &[u8] = b"SSDEMU0000000001";
pub const MODEL: &[u8] = MODEL_NUMBER.as_bytes();
pub const FIRMWARE: &[u8] = b"0.2.0";

// ---- status ---------------------------------------------------------------------------------

/// NVMe completion status: status code type + status code (+ Do-Not-Retry).
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(C)]
pub struct NvmeStatus {
    pub sct: u8,
    pub sc: u8,
    pub dnr: bool,
}

impl NvmeStatus {
    const fn ok() -> Self {
        Self { sct: 0, sc: 0, dnr: false }
    }
    const fn fail(sct: u8, sc: u8) -> Self {
        Self { sct, sc, dnr: true }
    }

    pub const SUCCESS: Self = Self::ok();
    // generic command status (SCT 0)
    pub const INVALID_OPCODE: Self = Self::fail(0, 0x01);
    pub const INVALID_FIELD: Self = Self::fail(0, 0x02);
    /// Namespace is Write Protected (generic 20h).
    pub const NAMESPACE_WRITE_PROTECTED: Self = Self::fail(0, 0x20);
    /// Command Aborted due to Preempt and Abort (generic 1Bh, from memory).
    pub const ABORTED_PREEMPT: Self = Self::fail(0, 0x1B);
    /// Reservation Conflict (generic 83h).
    pub const RESERVATION_CONFLICT: Self = Self::fail(0, 0x83);
    /// Access Denied: the range is locked by TCG Opal.
    pub const ACCESS_DENIED: Self = Self::fail(0, 0x86);
    /// Command Aborted due to Failed Fused Command (generic 09h).
    pub const FAILED_FUSED: Self = Self::fail(0, 0x09);
    /// Command Aborted due to Missing Fused Command (generic 0Ah).
    pub const MISSING_FUSED: Self = Self::fail(0, 0x0A);
    /// Deallocated or Unwritten Logical Block (media and data integrity 87h): a Read with DULBE set.
    pub const DEALLOCATED_OR_UNWRITTEN: Self = Self::fail(2, 0x87);
    pub const DATA_TRANSFER_ERROR: Self = Self::fail(0, 0x04);
    pub const INTERNAL_ERROR: Self = Self::fail(0, 0x06);
    pub const PRP_OFFSET_INVALID: Self = Self::fail(0, 0x13);
    pub const INVALID_IO_COMMAND_SET: Self = Self::fail(0, 0x2C);
    pub const ABORT_REQUESTED: Self = Self { sct: 0, sc: 0x07, dnr: false };
    /// Retryable: the host may resubmit once the sanitize finishes.
    pub const SANITIZE_IN_PROGRESS: Self = Self { sct: 0, sc: 0x1D, dnr: false };
    pub const INVALID_NAMESPACE: Self = Self::fail(0, 0x0B);
    /// Command Prohibited by Command and Feature Lockdown (code from memory).
    pub const LOCKDOWN_PROHIBITED: Self = Self::fail(1, 0x23);
    pub const LBA_OUT_OF_RANGE: Self = Self::fail(0, 0x80);
    pub const CAPACITY_EXCEEDED: Self = Self::fail(0, 0x81);
    /// Namespace Not Ready: may succeed if retried (DNR clear).
    pub const NAMESPACE_NOT_READY: Self = Self { sct: 0, sc: 0x82, dnr: false };
    // Zoned Namespace command set (SCT 1)
    pub const ZNS_INVALID_ZONE_OPERATION: Self = Self::fail(1, 0xB6);
    pub const ZONE_BOUNDARY_ERROR: Self = Self::fail(1, 0xB8);
    pub const ZONE_IS_FULL: Self = Self::fail(1, 0xB9);
    pub const ZONE_IS_READ_ONLY: Self = Self::fail(1, 0xBA);
    pub const ZONE_IS_OFFLINE: Self = Self::fail(1, 0xBB);
    pub const ZONE_INVALID_WRITE: Self = Self::fail(1, 0xBC);
    pub const TOO_MANY_ACTIVE_ZONES: Self = Self::fail(1, 0xBD);
    pub const TOO_MANY_OPEN_ZONES: Self = Self::fail(1, 0xBE);
    pub const INVALID_ZONE_STATE_TRANSITION: Self = Self::fail(1, 0xBF);
    // Key Value command set (SCT 1, 85h-89h)
    pub const KV_INVALID_VALUE_SIZE: Self = Self::fail(1, 0x85);
    pub const KV_INVALID_KEY_SIZE: Self = Self::fail(1, 0x86);
    pub const KV_KEY_DOES_NOT_EXIST: Self = Self::fail(1, 0x87);
    pub const KV_UNRECOVERED_ERROR: Self = Self::fail(1, 0x88);
    pub const KV_KEY_EXISTS: Self = Self::fail(1, 0x89);
    // command specific (SCT 1)
    pub const CQ_INVALID: Self = Self::fail(1, 0x00);
    pub const INVALID_QID: Self = Self::fail(1, 0x01);
    pub const INVALID_QSIZE: Self = Self::fail(1, 0x02);
    pub const AER_LIMIT: Self = Self::fail(1, 0x05);
    pub const INVALID_LOG_PAGE: Self = Self::fail(1, 0x09);
    pub const INVALID_FORMAT: Self = Self::fail(1, 0x0A);
    pub const INVALID_QUEUE_DELETION: Self = Self::fail(1, 0x0C);
    // SGL errors (generic status, from memory)
    pub const SGL_SEGMENT_DESCRIPTOR_INVALID: Self = Self::fail(0, 0x0D);
    pub const SGL_DESCRIPTOR_COUNT_INVALID: Self = Self::fail(0, 0x0E);
    pub const SGL_DATA_LENGTH_INVALID: Self = Self::fail(0, 0x0F);
    pub const SGL_DESCRIPTOR_TYPE_INVALID: Self = Self::fail(0, 0x11);
    /// A data digest did not match: the host may retry.
    pub const TRANSIENT_TRANSPORT_ERROR: Self = Self { sct: 0, sc: 0x22, dnr: false };
    // Fabrics Connect (SCT 1, from memory)
    pub const CONNECT_INCOMPATIBLE_FORMAT: Self = Self::fail(1, 0x80);
    pub const CONNECT_CONTROLLER_BUSY: Self = Self { sct: 1, sc: 0x81, dnr: false };
    pub const CONNECT_INVALID_PARAMETERS: Self = Self::fail(1, 0x82);
    pub const CONNECT_INVALID_HOST: Self = Self::fail(1, 0x84);
    /// The connection has to authenticate first (`NVME_SC_AUTH_REQUIRED`, 191h).
    pub const AUTH_REQUIRED: Self = Self::fail(1, 0x91);
    pub const COMMAND_SEQUENCE_ERROR: Self = Self::fail(0, 0x0C);
    pub const INVALID_CONTROLLER_ID: Self = Self::fail(1, 0x1F);
    /// Path related status (SCT 3), retryable on another path.
    pub const ANA_PERSISTENT_LOSS: Self = Self { sct: 3, sc: 0x01, dnr: false };
    pub const ANA_INACCESSIBLE: Self = Self { sct: 3, sc: 0x02, dnr: false };
    pub const ANA_TRANSITION: Self = Self { sct: 3, sc: 0x03, dnr: false };
    /// Namespace Management: the ANA group id is not one the subsystem has (assumed value).
    pub const ANA_GROUP_ID_INVALID: Self = Self::fail(1, 0x24);
    pub const INVALID_SECONDARY_STATE: Self = Self::fail(1, 0x20);
    pub const INVALID_NUM_RESOURCES: Self = Self::fail(1, 0x21);
    pub const INVALID_RESOURCE_ID: Self = Self::fail(1, 0x22);
    // Firmware update (SCT 1)
    pub const FW_INVALID_SLOT: Self = Self::fail(1, 0x06);
    pub const FW_INVALID_IMAGE: Self = Self::fail(1, 0x07);
    /// The image was committed, but it takes a controller level reset to activate it.
    pub const FW_ACT_REQUIRES_CONVENTIONAL_RESET: Self = Self { sct: 1, sc: 0x0B, dnr: false };
    pub const FW_ACT_REQUIRES_NSSR: Self = Self { sct: 1, sc: 0x10, dnr: false };
    pub const FW_ACT_REQUIRES_CTRL_RESET: Self = Self { sct: 1, sc: 0x11, dnr: false };
    pub const FW_ACT_MAX_TIME_VIOLATION: Self = Self { sct: 1, sc: 0x12, dnr: false };
    pub const FW_ACTIVATION_PROHIBITED: Self = Self::fail(1, 0x13);
    pub const OVERLAPPING_RANGE: Self = Self::fail(1, 0x14);
    /// Device Self-test in Progress.
    pub const SELF_TEST_IN_PROGRESS: Self = Self::fail(1, 0x1D);
    // Subsystem Local Memory command set (SCT 1)
    pub const COMMAND_SIZE_LIMIT_EXCEEDED: Self = Self::fail(1, 0x83);
    pub const INCOMPATIBLE_NS_OR_FORMAT: Self = Self::fail(1, 0x85);
    pub const OVERLAPPING_IO_RANGE: Self = Self::fail(1, 0x87);
    pub const NAMESPACE_NOT_REACHABLE: Self = Self::fail(1, 0x88);
    // Computational Programs command set (SCT 1)
    pub const INSUFFICIENT_PROGRAM_RESOURCES: Self = Self::fail(1, 0x8A);
    pub const INVALID_MEMORY_NAMESPACE: Self = Self::fail(1, 0x8B);
    pub const INVALID_MEMORY_RANGE_SET: Self = Self::fail(1, 0x8C);
    pub const INVALID_MEMORY_RANGE_SET_ID: Self = Self::fail(1, 0x8D);
    pub const INVALID_PROGRAM_DATA: Self = Self::fail(1, 0x8E);
    pub const INVALID_PROGRAM_INDEX: Self = Self::fail(1, 0x8F);
    pub const INVALID_PROGRAM_TYPE: Self = Self::fail(1, 0x90);
    pub const MAX_MEMORY_RANGES_EXCEEDED: Self = Self::fail(1, 0x91);
    pub const MAX_MEMORY_RANGE_SETS_EXCEEDED: Self = Self::fail(1, 0x92);
    pub const MAX_PROGRAMS_ACTIVATED: Self = Self::fail(1, 0x93);
    pub const MAX_PROGRAM_BYTES_EXCEEDED: Self = Self::fail(1, 0x94);
    pub const MEMORY_RANGE_SET_IN_USE: Self = Self::fail(1, 0x95);
    pub const NO_PROGRAM: Self = Self::fail(1, 0x96);
    pub const OVERLAPPING_MEMORY_RANGES: Self = Self::fail(1, 0x97);
    pub const PROGRAM_NOT_ACTIVATED: Self = Self::fail(1, 0x98);
    pub const PROGRAM_IN_USE: Self = Self::fail(1, 0x99);
    pub const PROGRAM_INDEX_NOT_DOWNLOADABLE: Self = Self::fail(1, 0x9A);
    pub const PROGRAM_TOO_BIG: Self = Self::fail(1, 0x9B);
    pub const FEATURE_NOT_SAVEABLE: Self = Self::fail(1, 0x0D);
    /// Set Features: the feature cannot be changed (now).
    pub const FEATURE_NOT_CHANGEABLE: Self = Self::fail(1, 0x0E);
    /// Firmware Commit: the boot partition is write locked.
    pub const BP_WRITE_PROHIBITED: Self = Self::fail(1, 0x1E);
    // namespace management (command specific status codes, from memory of the base spec)
    /// Compare Failure (media and data integrity errors, SCT 2).
    pub const COMPARE_FAILURE: Self = Self::fail(2, 0x85);
    /// End-to-end Guard / Application Tag / Reference Tag Check Error (SCT 2).
    pub const E2E_GUARD_ERROR: Self = Self::fail(2, 0x82);
    pub const E2E_APP_TAG_ERROR: Self = Self::fail(2, 0x83);
    pub const E2E_REF_TAG_ERROR: Self = Self::fail(2, 0x84);
    /// End-to-end Storage Tag Check Error (SCT 2; the value from memory of the base specification, after Deallocated or Unwritten
    /// Logical Block, 87h).
    pub const E2E_STORAGE_TAG_ERROR: Self = Self::fail(2, 0x88);
    /// Invalid Protection Information (SCT 1, an NVM command set specific code: Compare with PRACT set).
    pub const INVALID_PROT_INFO: Self = Self::fail(1, 0x81);
    pub const NS_INSUFFICIENT_CAPACITY: Self = Self::fail(1, 0x15);
    pub const NS_ID_UNAVAILABLE: Self = Self::fail(1, 0x16);
    pub const NS_ALREADY_ATTACHED: Self = Self::fail(1, 0x18);
    pub const NS_IS_PRIVATE: Self = Self::fail(1, 0x19);
    pub const NS_NOT_ATTACHED: Self = Self::fail(1, 0x1A);
    pub const THIN_PROVISIONING_NOT_SUPPORTED: Self = Self::fail(1, 0x1B);
    pub const CONTROLLER_LIST_INVALID: Self = Self::fail(1, 0x1C);
    // media and data integrity (SCT 2)
    pub const WRITE_FAULT: Self = Self::fail(2, 0x80);
    pub const UNRECOVERED_READ: Self = Self::fail(2, 0x81);

    #[must_use]
    pub fn is_success(&self) -> bool {
        self.sct == 0 && self.sc == 0
    }

    /// The 15-bit status field as stored in a CQE / error log (phase bit excluded):
    /// bit 15 DNR, bits 11:9 SCT, bits 8:1 SC.
    #[must_use]
    pub fn field(&self) -> u16 {
        (u16::from(self.dnr) << 15) | (u16::from(self.sct & 7) << 9) | (u16::from(self.sc) << 1)
    }

    /// The inverse of [`field`](Self::field): a status field from a CQE or the error log (the phase bit is ignored).
    #[must_use]
    pub const fn from_field(f: u16) -> Self {
        Self { sct: ((f >> 9) & 7) as u8, sc: (f >> 1) as u8, dnr: f & 0x8000 != 0 }
    }

    /// The spec name of this status, when the code has a single meaning here.  A command specific code (SCT 1, SC 80h and
    /// up) that two command sets use is named only by [`name_in`](Self::name_in) with the set.
    #[must_use]
    pub fn name(&self) -> Option<&'static str> {
        self.name_in(StatusSet::Any)
    }

    /// The name of this status for a command of `set`; `StatusSet::Any` names it only if the code has one meaning.
    #[must_use]
    pub fn name_in(&self, set: StatusSet) -> Option<&'static str> {
        let mut it = status_names(*self, set);
        let first = it.next()?;
        if it.next().is_some() { None } else { Some(first) }
    }

    /// Text for people: the name, then the code, e.g. `Invalid Namespace or Format (SCT 0, SC 0Bh, DNR)`.  Also what
    /// `Display` prints.  A code that two command sets share shows both names; [`text_in`](Self::text_in) picks one.
    #[must_use]
    pub fn text(self) -> StatusText {
        StatusText(self, StatusSet::Any)
    }

    /// [`text`](Self::text) for a command of `set`.
    #[must_use]
    pub fn text_in(self, set: StatusSet) -> StatusText {
        StatusText(self, set)
    }
}

/// The command set a status came from.  Command specific codes from 80h up are defined per I/O command set and reused
/// between them (1/87h is KV Key Does Not Exist and SLM Overlapping I/O Range): the set picks the meaning.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StatusSet {
    /// Unknown: a shared code shows every meaning.
    Any,
    /// Fabrics commands (Connect, authentication).
    Fabrics,
    /// Key Value command set.
    Kv,
    /// Computational programs and subsystem local memory.
    Compute,
    /// Zoned namespaces.
    Zns,
}

/// [`NvmeStatus::text`]: a status as name and code.
#[derive(Clone, Copy, Debug)]
pub struct StatusText(NvmeStatus, StatusSet);

impl core::fmt::Display for StatusText {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let s = self.0;
        if s.is_success() && !s.dnr {
            return f.write_str("Success");
        }
        let mut n = 0;
        for name in status_names(s, self.1) {
            f.write_str(if n == 0 { "" } else { " / " })?;
            f.write_str(name)?;
            n += 1;
        }
        if n == 0 {
            f.write_str(if s.sct == 1 { "command specific status" } else { "unknown status" })?;
        }
        write!(f, " (SCT {}, SC {:02X}h{})", s.sct, s.sc, if s.dnr { ", DNR" } else { "" })
    }
}

impl core::fmt::Display for NvmeStatus {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        self.text().fmt(f)
    }
}

impl core::fmt::Display for Status {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        self.to_nvme().fmt(f)
    }
}

/// The names that fit `s` for a command of `set`: with a set, its own name if it has one; otherwise every entry of the code.
fn status_names(s: NvmeStatus, set: StatusSet) -> impl Iterator<Item = &'static str> {
    let of_code = move |e: &&(u8, u8, StatusSet, &str)| e.0 == s.sct && e.1 == s.sc;
    let exact = set != StatusSet::Any && STATUS_NAMES.iter().filter(of_code).any(|e| e.2 == set);
    STATUS_NAMES.iter().filter(of_code).filter(move |e| !exact || e.2 == set).map(|e| e.3)
}

/// (SCT, SC, set, name) for every status this firmware returns.  `Any`: the code has one meaning whatever the command.
/// Names are the spec's wording from memory, unchecked, like the codes above.  Left out of `size-tiny` builds (about 3 KiB of
/// text): statuses then print as codes only.
#[cfg(feature = "size-tiny")]
const STATUS_NAMES: &[(u8, u8, StatusSet, &str)] = &[];
#[cfg(not(feature = "size-tiny"))]
const STATUS_NAMES: &[(u8, u8, StatusSet, &str)] = {
    use StatusSet::*;
    &[
        // generic command status (SCT 0)
        (0, 0x00, Any, "Successful Completion"),
        (0, 0x01, Any, "Invalid Command Opcode"),
        (0, 0x02, Any, "Invalid Field in Command"),
        (0, 0x04, Any, "Data Transfer Error"),
        (0, 0x06, Any, "Internal Error"),
        (0, 0x07, Any, "Command Abort Requested"),
        (0, 0x09, Any, "Command Aborted due to Failed Fused Command"),
        (0, 0x0A, Any, "Command Aborted due to Missing Fused Command"),
        (0, 0x0B, Any, "Invalid Namespace or Format"),
        (0, 0x0C, Any, "Command Sequence Error"),
        (0, 0x0D, Any, "Invalid SGL Segment Descriptor"),
        (0, 0x0E, Any, "Invalid Number of SGL Descriptors"),
        (0, 0x0F, Any, "Data SGL Length Invalid"),
        (0, 0x11, Any, "SGL Descriptor Type Invalid"),
        (0, 0x13, Any, "PRP Offset Invalid"),
        (0, 0x1B, Any, "Command Aborted due to Preempt and Abort"),
        (0, 0x1D, Any, "Sanitize In Progress"),
        (0, 0x20, Any, "Namespace is Write Protected"),
        (0, 0x22, Any, "Transient Transport Error"),
        (0, 0x2C, Any, "Invalid I/O Command Set"),
        (0, 0x80, Any, "LBA Out of Range"),
        (0, 0x81, Any, "Capacity Exceeded"),
        (0, 0x82, Any, "Namespace Not Ready"),
        (0, 0x83, Any, "Reservation Conflict"),
        (0, 0x86, Any, "Access Denied"),
        // command specific status (SCT 1), the admin commands' codes below 80h
        (1, 0x00, Any, "Completion Queue Invalid"),
        (1, 0x01, Any, "Invalid Queue Identifier"),
        (1, 0x02, Any, "Invalid Queue Size"),
        (1, 0x05, Any, "Asynchronous Event Request Limit Exceeded"),
        (1, 0x06, Any, "Invalid Firmware Slot"),
        (1, 0x07, Any, "Invalid Firmware Image"),
        (1, 0x09, Any, "Invalid Log Page"),
        (1, 0x0A, Any, "Invalid Format"),
        (1, 0x0C, Any, "Invalid Queue Deletion"),
        (1, 0x0D, Any, "Feature Identifier Not Saveable"),
        (1, 0x0B, Any, "Firmware Activation Requires Conventional Reset"),
        (1, 0x10, Any, "Firmware Activation Requires NVM Subsystem Reset"),
        (1, 0x11, Any, "Firmware Activation Requires Controller Level Reset"),
        (1, 0x12, Any, "Firmware Activation Requires Maximum Time Violation"),
        (1, 0x13, Any, "Firmware Activation Prohibited"),
        (1, 0x14, Any, "Overlapping Range"),
        (1, 0x15, Any, "Namespace Insufficient Capacity"),
        (1, 0x16, Any, "Namespace Identifier Unavailable"),
        (1, 0x18, Any, "Namespace Already Attached"),
        (1, 0x19, Any, "Namespace Is Private"),
        (1, 0x1A, Any, "Namespace Not Attached"),
        (1, 0x1B, Any, "Thin Provisioning Not Supported"),
        (1, 0x1C, Any, "Controller List Invalid"),
        (1, 0x1D, Any, "Device Self-test In Progress"),
        (1, 0x1F, Any, "Invalid Controller Identifier"),
        (1, 0x20, Any, "Invalid Secondary Controller State"),
        (1, 0x21, Any, "Invalid Number of Controller Resources"),
        (1, 0x22, Any, "Invalid Resource Identifier"),
        (1, 0x23, Any, "Command Prohibited by Command and Feature Lockdown"),
        (1, 0x24, Any, "ANA Group Identifier Invalid"),
        // command specific status (SCT 1) from 80h: per command set
        (1, 0x80, Fabrics, "Connect Incompatible Format"),
        (1, 0x81, Fabrics, "Connect Controller Busy"),
        (1, 0x82, Fabrics, "Connect Invalid Parameters"),
        (1, 0x84, Fabrics, "Connect Invalid Host"),
        (1, 0x91, Fabrics, "Authentication Required"),
        (1, 0x85, Kv, "KV Invalid Value Size"),
        (1, 0x86, Kv, "KV Invalid Key Size"),
        (1, 0x87, Kv, "KV Key Does Not Exist"),
        (1, 0x88, Kv, "KV Unrecovered Error"),
        (1, 0x89, Kv, "KV Key Exists"),
        (1, 0x83, Compute, "Command Size Limit Exceeded"),
        (1, 0x85, Compute, "Incompatible Namespace or Format"),
        (1, 0x87, Compute, "Overlapping I/O Range"),
        (1, 0x88, Compute, "Namespace Not Reachable"),
        (1, 0x8A, Compute, "Insufficient Program Resources"),
        (1, 0x8B, Compute, "Invalid Memory Namespace"),
        (1, 0x8C, Compute, "Invalid Memory Range Set"),
        (1, 0x8D, Compute, "Invalid Memory Range Set Identifier"),
        (1, 0x8E, Compute, "Invalid Program Data"),
        (1, 0x8F, Compute, "Invalid Program Index"),
        (1, 0x90, Compute, "Invalid Program Type"),
        (1, 0x91, Compute, "Maximum Memory Ranges Exceeded"),
        (1, 0x92, Compute, "Maximum Memory Range Sets Exceeded"),
        (1, 0x93, Compute, "Maximum Programs Activated"),
        (1, 0x94, Compute, "Maximum Program Bytes Exceeded"),
        (1, 0x95, Compute, "Memory Range Set In Use"),
        (1, 0x96, Compute, "No Program"),
        (1, 0x97, Compute, "Overlapping Memory Ranges"),
        (1, 0x98, Compute, "Program Not Activated"),
        (1, 0x99, Compute, "Program In Use"),
        (1, 0x9A, Compute, "Program Index Not Downloadable"),
        (1, 0x9B, Compute, "Program Too Big"),
        (1, 0xB6, Zns, "Invalid Zone Operation"),
        (1, 0xB8, Zns, "Zone Boundary Error"),
        (1, 0xB9, Zns, "Zone Is Full"),
        (1, 0xBA, Zns, "Zone Is Read Only"),
        (1, 0xBB, Zns, "Zone Is Offline"),
        (1, 0xBC, Zns, "Zone Invalid Write"),
        (1, 0xBD, Zns, "Too Many Active Zones"),
        (1, 0xBE, Zns, "Too Many Open Zones"),
        (1, 0xBF, Zns, "Invalid Zone State Transition"),
        // media and data integrity errors (SCT 2)
        (2, 0x80, Any, "Write Fault"),
        (2, 0x81, Any, "Unrecovered Read Error"),
        (2, 0x82, Any, "End-to-end Guard Check Error"),
        (2, 0x83, Any, "End-to-end Application Tag Check Error"),
        (2, 0x84, Any, "End-to-end Reference Tag Check Error"),
        (2, 0x85, Any, "Compare Failure"),
        (2, 0x87, Any, "Deallocated or Unwritten Logical Block"),
        // path related status (SCT 3)
        (3, 0x01, Any, "Asymmetric Access Persistent Loss"),
        (3, 0x02, Any, "Asymmetric Access Inaccessible"),
        (3, 0x03, Any, "Asymmetric Access Transition"),
    ]
};

impl Status {
    /// How an I/O command status is reported on the wire.
    #[must_use]
    pub fn to_nvme(self) -> NvmeStatus {
        match self {
            Status::Success => NvmeStatus::SUCCESS,
            Status::InvalidField => NvmeStatus::INVALID_FIELD,
            Status::MediaError => NvmeStatus::UNRECOVERED_READ,
            Status::DmaError => NvmeStatus::DATA_TRANSFER_ERROR,
            Status::NoSpace => NvmeStatus::CAPACITY_EXCEEDED,
            Status::SanitizeInProgress => NvmeStatus::SANITIZE_IN_PROGRESS,
            Status::Other(s) => s,
        }
    }
}

// ---- admin command / completion -----------------------------------------------------------------

/// Admin submission queue entry (the fields this controller uses).
#[derive(Clone, Copy, Debug, Default)]
#[repr(C)]
pub struct AdminCmd {
    pub opcode: u8,
    pub cid: u16, // assigned by the host driver on submit
    pub nsid: u32,
    pub prp1: u64, // bus address of the data buffer / queue memory
    pub prp2: u64, // second data page, or a PRP list (see `prp.rs`)
    pub cdw10: u32,
    pub cdw11: u32,
    pub cdw12: u32,
    pub cdw13: u32,
    pub cdw14: u32,
    pub cdw15: u32,
    pub submit_ns: u64, // emulator extension
}

/// Admin completion queue entry.
#[derive(Clone, Copy, Debug)]
#[repr(C)]
pub struct AdminCqe {
    pub cid: u16,
    pub dw0: u32, // command specific result
    pub status: NvmeStatus,
    pub latency_ns: u64,
}

/// Handle for a submitted admin command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdminTicket(pub u16);

impl AdminCmd {
    fn new(opcode: u8) -> Self {
        AdminCmd { opcode, ..Default::default() }
    }

    /// Keep Alive.
    #[must_use]
    pub fn keep_alive() -> Self {
        Self::new(OP_KEEP_ALIVE)
    }

    /// Device Self-test: `stc` 1 short, 2 extended, Fh abort.
    #[must_use]
    pub fn device_self_test(nsid: u32, stc: u8) -> Self {
        AdminCmd { nsid, cdw10: u32::from(stc) & 0xF, ..Self::new(OP_DEVICE_SELF_TEST) }
    }

    #[must_use]
    pub fn identify(cns: u8, nsid: u32, prp1: u64) -> Self {
        AdminCmd { nsid, prp1, cdw10: u32::from(cns), ..Self::new(OP_IDENTIFY) }
    }

    /// Identify with a Command Set Identifier (CDW11 bits 31:24); 0 = NVM command set.
    #[must_use]
    pub fn identify_csi(cns: u8, nsid: u32, prp1: u64, csi: u8) -> Self {
        AdminCmd { cdw11: u32::from(csi) << 24, ..Self::identify(cns, nsid, prp1) }
    }

    /// `len_bytes` must be a multiple of 4.  `rae` = Retain Asynchronous Event.
    #[must_use]
    pub fn get_log_page(lid: u8, nsid: u32, prp1: u64, len_bytes: u32, rae: bool, offset: u64) -> Self {
        let numd = (len_bytes / 4).saturating_sub(1);
        AdminCmd {
            nsid,
            prp1,
            cdw10: u32::from(lid) | (u32::from(rae) << 15) | ((numd & 0xFFFF) << 16),
            cdw11: numd >> 16,
            cdw12: offset as u32,
            cdw13: (offset >> 32) as u32,
            ..Self::new(OP_GET_LOG_PAGE)
        }
    }

    #[must_use]
    pub fn set_features(fid: u8, value: u32, save: bool) -> Self {
        AdminCmd { cdw10: u32::from(fid) | (u32::from(save) << 31), cdw11: value, ..Self::new(OP_SET_FEATURES) }
    }

    /// `sel`: 0 = current, 1 = default.
    #[must_use]
    pub fn get_features(fid: u8, sel: u8) -> Self {
        AdminCmd { cdw10: u32::from(fid) | ((u32::from(sel) & 7) << 8), ..Self::new(OP_GET_FEATURES) }
    }

    #[must_use]
    pub fn create_io_cq(qid: u16, entries: u16, prp1: u64, ien: bool, iv: u16) -> Self {
        AdminCmd {
            prp1,
            cdw10: u32::from(qid) | (u32::from(entries - 1) << 16),
            cdw11: 1 | (u32::from(ien) << 1) | (u32::from(iv) << 16),
            ..Self::new(OP_CREATE_IOCQ)
        }
    }

    #[must_use]
    pub fn create_io_sq(qid: u16, entries: u16, prp1: u64, cqid: u16, prio: u8) -> Self {
        AdminCmd {
            prp1,
            cdw10: u32::from(qid) | (u32::from(entries - 1) << 16),
            cdw11: 1 | (u32::from(prio & 3) << 1) | (u32::from(cqid) << 16),
            ..Self::new(OP_CREATE_IOSQ)
        }
    }

    #[must_use]
    pub fn delete_io_sq(qid: u16) -> Self {
        AdminCmd { cdw10: u32::from(qid), ..Self::new(OP_DELETE_IOSQ) }
    }
    #[must_use]
    pub fn delete_io_cq(qid: u16) -> Self {
        AdminCmd { cdw10: u32::from(qid), ..Self::new(OP_DELETE_IOCQ) }
    }
    #[must_use]
    pub fn async_event_request() -> Self {
        Self::new(OP_ASYNC_EVENT_REQUEST)
    }
    #[must_use]
    pub fn abort(sqid: u16, cid: u16) -> Self {
        AdminCmd { cdw10: u32::from(sqid) | (u32::from(cid) << 16), ..Self::new(OP_ABORT) }
    }
    /// `ses`: 0 = no secure erase (unmap), 1 = user data erase, 2 = cryptographic erase.
    #[must_use]
    pub fn format_nvm(nsid: u32, lbaf: u8, ses: u8) -> Self {
        AdminCmd { nsid, cdw10: u32::from(lbaf & 0xF) | (u32::from(ses & 7) << 9), ..Self::new(OP_FORMAT_NVM) }
    }
    /// `sanact`: `SANACT_*`; `ause` = allow unrestricted sanitize exit; `ndas` = no
    /// deallocate after sanitize.
    #[must_use]
    pub fn sanitize(sanact: u8, ause: bool, ndas: bool) -> Self {
        AdminCmd {
            cdw10: u32::from(sanact & 7) | (u32::from(ause) << 3) | (u32::from(ndas) << 9),
            ..Self::new(OP_SANITIZE)
        }
    }
}

pub(crate) use crate::util::bytes::{get_u16, get_u32, get_u64, put_str, put_u16, put_u32, put_u64};
#[cfg(feature = "host")]
pub(crate) use crate::util::bytes::get_str;

// ---- Identify ---------------------------------------------------------------------------------------------

/// Identify Controller data structure (CNS 01h), 4096 bytes.
#[cfg(feature = "host")]
#[must_use]
pub fn build_identify_controller(ver: NvmeVersion) -> Vec<u8> {
    build_identify_controller_fw(ver, FIRMWARE)
}

/// Identify Controller reporting `fr` as the running firmware revision.
#[cfg(feature = "host")]
#[must_use]
pub fn build_identify_controller_fw(ver: NvmeVersion, fr: &[u8]) -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_identify_controller_fw(ver, fr, &mut v);
    v
}

/// PCI vendor id and subsystem vendor id Identify Controller reports (arbitrary).
pub const PCI_VID: u16 = 0x1D1D;
pub const PCI_SSVID: u16 = 0x1D1D;

/// build_identify_controller_fw into `out` (zero filled, at least 4096 bytes).
pub fn write_identify_controller_fw(ver: NvmeVersion, fr: &[u8], out: &mut [u8]) {
    let b = &mut out[..4096];
    put_u16(b, 0, PCI_VID); // VID (arbitrary)
    put_u16(b, 2, PCI_SSVID); // SSVID
    put_str(b, 4, 20, SERIAL); // SN
    put_str(b, 24, 40, MODEL); // MN
    put_str(b, 64, 8, fr); // FR
    b[72] = 6; // RAB
    b[77] = MDTS_LOG2; // MDTS
    put_u16(b, 78, 0); // CNTLID
    put_u32(b, 80, ver.vs()); // VER
    // OACS: Format NVM, Firmware Commit / Image Download, (2.0+) Namespace Management and Attachment
    let mut oacs: u16 = if ver >= NvmeVersion::V2_0 { 0x03FF } else { 0x03F7 }; // + Security Send / Receive, Device Self-test
    if !cfg!(feature = "tcg") {
        oacs &= !(1 << 0); // Security Send / Receive
    }
    if !cfg!(feature = "mctp") {
        oacs &= !(1 << 6); // NVMe-MI Send / Receive
    }
    for (bit, on) in [(1, cfg!(feature = "format")), (2, cfg!(feature = "firmware")), (3, cfg!(feature = "nsmgmt")), (4, cfg!(feature = "selftest")), (5, cfg!(feature = "directives")), (7, cfg!(feature = "virt")), (8, cfg!(feature = "dbbuf")), (9, cfg!(feature = "lbastatus"))] {
        if !on {
            oacs &= !(1 << bit);
        }
    }
    put_u16(b, 256, oacs);
    #[cfg(any(feature = "tcp", feature = "rdma"))]
    crate::fabrics::fill_identify_fabrics(b);
    #[cfg(feature = "hmb")]
    {
        put_u32(b, 272, crate::hmb::HMPRE); // HMPRE
        put_u32(b, 276, crate::hmb::HMMIN); // HMMIN
    }
    #[cfg(feature = "sgl")]
    put_u32(b, 536, crate::sgl::SGLS_VALUE); // SGLS
    if cfg!(feature = "selftest") {
        put_u16(b, 316, crate::selftest::extended_test_minutes()); // EDSTT
    }
    #[cfg(feature = "nswp")]
    {
        b[531] = crate::nswp::NWPC_VALUE; // NWPC
    }
    #[cfg(feature = "pel")]
    {
        b[261] |= 0x10; // LPA bit 4: Persistent Event log
    }
    if cfg!(feature = "hctm") {
        put_u16(b, 322, 1); // HCTMA: host controlled thermal management supported
        put_u16(b, 324, crate::thermal::MNTMT);
        put_u16(b, 326, crate::thermal::MXTMT);
    }
    if cfg!(feature = "selftest") {
        b[318] = 1; // DSTO: one self-test at a time for the whole controller
    }
    b[258] = 3; // ACL: 4 concurrent Abort commands
    b[259] = AERL; // AERL
    b[264] = 1; // AVSCC: admin vendor specific commands use the standard format (NDT in CDW10)
    b[530] = 1; // NVSCC: same for NVM vendor specific commands
    if cfg!(feature = "firmware") {
        b[260] = ((FW_SLOTS as u8) << 1) | (1 << 4); // FRMW: slots, activation without reset
        put_u16(b, 270, FW_MTFA); // MTFA
        b[319] = FW_FWUG; // FWUG
    } else {
        b[260] = 1 << 1; // FRMW: one slot, no download / commit
    }
    if cfg!(feature = "keepalive") {
        put_u16(b, 320, 1); // KAS: KATO granularity 100 ms
    }
    b[111] = CNTRLTYPE_IO; // CNTRLTYPE (2.0+)
    b[261] |= 0x06; // LPA: Commands Supported & Effects log, log page offset (LPO) support
    if cfg!(feature = "telemetry") {
        b[261] |= 0x08; // LPA: telemetry
    }
    b[262] = ELPE; // ELPE
    b[263] = crate::power::NPSS; // NPSS
    b[265] = u8::from(cfg!(feature = "apst")); // APSTA: autonomous power state transitions
    crate::power::write_power_state_descriptors(&mut b[2048..2048 + 32 * crate::power::PS_COUNT]);
    put_u16(b, 266, TEMP_WARN_K); // WCTEMP
    put_u16(b, 268, TEMP_CRIT_K); // CCTEMP
    // CTRATT (bit numbers as libnvme's `enum nvme_id_ctrl_ctratt`): Read Recovery Levels (feature 12h), namespace granularity list, UUID list
    let mut ctratt = 0;
    if cfg!(feature = "errrec") {
        ctratt |= CTRATT_READ_RECOVERY_LEVELS;
    }
    if cfg!(feature = "idlists") {
        ctratt |= crate::idlists::CTRATT_NS_GRANULARITY | crate::idlists::CTRATT_UUID_LIST;
    }
    #[cfg(feature = "fdp")]
    {
        ctratt |= crate::fdp::CTRATT_FDPS;
    }
    // Endurance Groups (bit 4): the one group, id 1, with its log (09h), events and Identify list 19h
    if cfg!(feature = "idlists") && ver >= NvmeVersion::V2_0 {
        ctratt |= crate::idlists::CTRATT_EGS;
    }
    // Extended LBA Formats Supported: the NVM command set Identify Namespace (CNS 05h) lists each format's PI format and storage tag size
    if cfg!(feature = "pi") && ver >= NvmeVersion::V2_0 {
        ctratt |= CTRATT_ELBAS;
    }
    #[cfg(feature = "bootpart")]
    if ver >= NvmeVersion::V2_1 {
        b[102] = crate::bootpart::BPCAP; // Set Features boot partition write protection
    }
    // Power Measurement (bit 21), with its sample rate (IPMSR)
    #[cfg(feature = "pwrmeas")]
    if ver >= NvmeVersion::V2_1 {
        ctratt |= crate::pwrmeas::CTRATT_PMS;
        put_u16(b, 392, crate::pwrmeas::IPMSR);
    }
    put_u32(b, 96, ctratt);
    b[512] = 0x66; // SQES: 64 B entries
    b[513] = 0x44; // CQES: 16 B entries
    put_u16(b, 514, (QUEUE_DEPTH - 1) as u16); // MAXCMD
    put_u32(b, 516, num_namespaces(ver)); // NN
    // ONCS: Compare, Write Uncorrectable, Dataset Management, Write Zeroes, Timestamp, Verify, Copy
    let oncs = [(0x0001, cfg!(feature = "compare")), (0x0002, cfg!(feature = "write-uncorrectable")), (0x0004, cfg!(feature = "dsm")), (0x0008, cfg!(feature = "write-zeroes")), (0x0040, cfg!(feature = "timestamp")), (0x0080, cfg!(feature = "verify")), (0x0100, ver >= NvmeVersion::V2_0 && cfg!(feature = "copy")), (0x0020, cfg!(feature = "rsv"))];
    put_u16(b, 520, oncs.iter().filter(|&&(_, on)| on).fold(0u16, |a, &(bit, _)| a | bit));
    // OCFS (Optional Copy Formats Supported; offset from memory, unverified): descriptor format 0, and from 2.1 format 2 (cross-namespace);
    // with `pi` their 16 byte PI counterparts 1 and 3 (the 32b and 64b guard formats)
    if ver >= NvmeVersion::V2_0 && cfg!(feature = "copy") {
        let (f1, f3) = if cfg!(feature = "pi") { (OCFS_FMT1, OCFS_FMT3) } else { (0, 0) };
        // CDFS: format 4h (byte-addressed sources) with the memory namespace's Memory Copy (SLM 1.2 section 3.2.1)
        let f4 = if cfg!(feature = "cs") { 1 << 4 } else { 0 };
        put_u16(b, 534, if ver >= NvmeVersion::V2_1 { OCFS_FMT0 | OCFS_FMT2 | f1 | f3 | f4 } else { OCFS_FMT0 | f1 });
    }
    b[525] = 1; // VWC: volatile write cache present
    put_u16(b, 526, (AWUN_BLOCKS - 1) as u16); // AWUN (0's based, blocks)
    put_u16(b, 528, (AWUPF_BLOCKS - 1) as u16); // AWUPF
    if cfg!(all(feature = "fused", feature = "compare")) {
        put_u16(b, 522, 1); // FUSES: Compare and Write
        put_u16(b, 532, (MAX_XFER_BLOCKS - 1) as u16); // ACWU (0's based blocks): the pair is atomic
    }
    if cfg!(feature = "sanitize") {
        let ces = if cfg!(feature = "crypto-erase") { SANICAP_CES } else { 0 };
        put_u32(b, 328, SANICAP_BES | ces); // SANICAP: Block Erase sanitize (and Crypto Erase)
    }
    if cfg!(feature = "crypto-erase") {
        b[524] = FNA_CRYPTO_ERASE; // FNA: Format NVM SES 2 erases cryptographically
    }
}


/// Identify Namespace for a namespace of `nsze` / `ncap` logical blocks with the given NGUID text, written into the
/// zeroed page `out` (a PRP pool page; there is no heap-allocating variant).  `nuse` = logical blocks holding data.
/// NVM Command Set Specification Version Descriptor (NVM Command Set 1.2 Figure 121): revision 1.2.0.
pub const NVM_SPEC_VERSION: u32 = 0x0001_0200;

/// The read and large-deallocate hints of the NVM I/O command set specific Identify Namespace (CNS 05h; NVM Command Set 1.2 Figure
/// 118), valid by NSFEAT OPTPERF = 11b and OPTRPERF: deallocating a whole erase block is best (NPDGL, NPDAL, not 0's based); reads are
/// best in single blocks (NPRG, NPRA) and a whole command is the optimal read (NORS; 0's based).
pub fn write_nvm_csi_ns_hints(b: &mut [u8]) {
    put_u32(b, 268, PAGES_PER_BLOCK as u32); // NPDGL
    put_u32(b, 284, PAGES_PER_BLOCK as u32); // NPDAL
    put_u32(b, 272, 0); // NPRG: 1 block
    put_u32(b, 276, 0); // NPRA: 1 block
    put_u32(b, 280, (MAX_XFER_BLOCKS - 1) as u32); // NORS
}

/// Identify Namespace (CNS 00h) of an NVM namespace for a controller claiming `ver`.
pub fn write_identify_ns(ver: NvmeVersion, nsze: u64, ncap: u64, nuse: u64, nguid: &[u8], thin: bool, out: &mut [u8]) {
    let b = &mut out[..4096];
    put_u64(b, 0, nsze); // NSZE
    put_u64(b, 8, ncap); // NCAP
    put_u64(b, 16, nuse); // NUSE
    // NSFEAT bits 5:4 OPTPERF = 11b (NPWG, NPWA, NPDG, NPDA, NOWS here; NPDGL, NPDAL in CNS 05h) and bit 7 OPTRPERF (NPRG, NPRA, NORS in
    // CNS 05h): NVM Command Set 1.2 Figures 114 and 115
    // OPTPERF bit 4 exists from 1.4; its bit 5, UIDREUSE (bit 3: an NGUID is never reused, the namespace generation is kept in NOR)
    // and OPTRPERF (bit 7) from 2.0, reserved before
    let v2 = if ver >= NvmeVersion::V2_0 { 0x20 | 0x08 | 0x80 } else { 0 };
    b[24] = u8::from(thin) | 0x02 | if cfg!(feature = "errrec") { 0x04 } else { 0 } | 0x10 | v2; // NSFEAT: thin provisioning, NAWUN / NAWUPF / NACWU are valid, DULBE (Error Recovery feature)
    put_u16(b, 40, (AWUN_BLOCKS - 1) as u16); // NAWUN
    put_u16(b, 42, (AWUPF_BLOCKS - 1) as u16); // NAWUPF
    if cfg!(all(feature = "fused", feature = "compare")) {
        put_u16(b, 44, (MAX_XFER_BLOCKS - 1) as u16); // NACWU
    }
    // NABSN / NABO / NABSPF (46..54): no atomic boundaries
    b[25] = 0; // NLBAF: one format (0's based)
    b[26] = 0; // FLBAS: format 0
    b[33] = 0x01; // DLFEAT: deallocated blocks read as zeros
    #[cfg(feature = "rsv")]
    {
        b[31] = crate::rsv::RESCAP_VALUE; // RESCAP
    }
    put_str(b, 104, 16, nguid); // NGUID (stand-in)
    // NVM Command Set 1.2 Figure 114.  The logical block is the flash page, so writes and deallocation work in single blocks (0's
    // based 0); a whole command (MDTS) is the optimal write.  No boundary costs more (NOIOB 0).
    b[48..64].copy_from_slice(&(u128::from(nsze) * PAGE_SIZE as u128).to_le_bytes()); // NVMCAP, bytes
    put_u16(b, 64, 0); // NPWG: 1 block
    put_u16(b, 66, 0); // NPWA: 1 block
    put_u16(b, 68, 0); // NPDG: 1 block
    put_u16(b, 70, 0); // NPDA: 1 block
    put_u16(b, 72, (MAX_XFER_BLOCKS - 1) as u16); // NOWS
    // ENDGID: every namespace is in the one Endurance Group (CTRATT bit 4)
    if cfg!(feature = "idlists") && ver >= NvmeVersion::V2_0 {
        put_u16(b, 102, crate::idlists::ENDURANCE_GROUP_ID);
    }
    // Copy limits (the Copy command, 2.0+): blocks per source range and per command, source ranges (0's based)
    if cfg!(feature = "copy") {
        put_u16(b, 74, crate::nvmcmd::COPY_MAX_BLOCKS as u16); // MSSRL
        put_u32(b, 76, crate::nvmcmd::COPY_MAX_BLOCKS as u32); // MCL
        b[80] = (crate::nvmcmd::COPY_MAX_RANGES - 1) as u8; // MSRC
    }
    // LBAF0: metadata size 0, LBA data size 2^12, relative performance best
    put_u32(b, 128, 12 << 16);
}


/// Active Namespace ID list (CNS 02h) of the default configuration (fixed namespaces, NSID 1 attached):
/// NSIDs greater than `after`.  The controller builds the live list from its namespace table.
#[cfg(feature = "host")]
#[must_use]
pub fn build_ns_list(ver: NvmeVersion, after: u32) -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_ns_list(ver, after, &mut v);
    v
}

/// build_ns_list into `out` (zero filled, at least 4096 bytes).
pub fn write_ns_list(ver: NvmeVersion, after: u32, out: &mut [u8]) {
    let b = &mut out[..4096];
    let mut k = 0;
    for nsid in 1..=if ver >= NvmeVersion::V2_0 { 5 } else { 1 } {
        if nsid > after {
            put_u32(b, k * 4, nsid);
            k += 1;
        }
    }
}


/// I/O Command Set specific active NSID list (CNS 07h): NSIDs above `after`
/// that use command set `csi`.
#[cfg(feature = "host")]
#[must_use]
pub fn build_io_ns_list(ver: NvmeVersion, after: u32, csi: u8) -> Vec<u8> {
    let mut b = vec![0u8; 4096];
    let mut k = 0;
    for nsid in 1..=if ver >= NvmeVersion::V2_0 { 5 } else { 1 } {
        if nsid > after && ns_csi(ver, nsid) == Some(csi) {
            put_u32(&mut b, k * 4, nsid);
            k += 1;
        }
    }
    b
}

#[cfg(feature = "host")]
#[derive(Clone, Debug)]
#[repr(C)]
pub struct IdCtrl {
    /// Controller id and multi-path capabilities (CMIC bit 1: more than one controller in the subsystem).
    pub cntlid: u16,
    pub cmic: u8,
    /// Host controlled thermal management: HCTMA, MNTMT, MXTMT.
    pub hctma: u16,
    /// SGL support (SGLS, 0 = PRPs only).
    pub sgls: u32,
    /// Host memory buffer: preferred / minimum size in 4 KiB units (0 = not supported).
    pub hmpre: u32,
    pub hmmin: u32,
    pub mntmt: u16,
    pub mxtmt: u16,
    pub vid: u16,
    pub sn: String,
    pub mn: String,
    pub fr: String,
    pub mdts: u8,
    pub ver: u32,
    pub oacs: u16,
    pub acl: u8,
    pub aerl: u8,
    pub elpe: u8,
    pub npss: u8,
    pub wctemp: u16,
    pub cctemp: u16,
    pub sqes: u8,
    pub cqes: u8,
    pub maxcmd: u16,
    pub nn: u32,
    pub oncs: u16,
    /// Optional Copy Formats Supported: bit `n` = Copy descriptor format `n`.
    pub ocfs: u16,
    /// Atomic write units (0's based, logical blocks): normal, power fail, compare and write.
    /// Extended Device Self-test Time (minutes) and Device Self-test Options.
    pub edstt: u16,
    pub dsto: u8,
    pub awun: u16,
    pub awupf: u16,
    pub acwu: u16,
    pub vwc: u8,
    pub cntrltype: u8,
    pub lpa: u8,
    pub sanicap: u32,
    pub frmw: u8,
    pub mtfa: u16,
    pub fwug: u8,
    pub avscc: u8,
    pub nvscc: u8,
}

#[cfg(feature = "host")]
#[must_use]
pub fn parse_identify_controller(b: &[u8]) -> IdCtrl {
    IdCtrl {
        cntlid: get_u16(b, 78),
        cmic: b[76],
        vid: get_u16(b, 0),
        sn: get_str(b, 4, 20),
        mn: get_str(b, 24, 40),
        fr: get_str(b, 64, 8),
        mdts: b[77],
        ver: get_u32(b, 80),
        oacs: get_u16(b, 256),
        hctma: get_u16(b, 322),
        sgls: get_u32(b, 536),
        hmpre: get_u32(b, 272),
        hmmin: get_u32(b, 276),
        mntmt: get_u16(b, 324),
        mxtmt: get_u16(b, 326),
        acl: b[258],
        aerl: b[259],
        elpe: b[262],
        npss: b[263],
        wctemp: get_u16(b, 266),
        cctemp: get_u16(b, 268),
        sqes: b[512],
        cqes: b[513],
        maxcmd: get_u16(b, 514),
        nn: get_u32(b, 516),
        oncs: get_u16(b, 520),
        ocfs: get_u16(b, 534),
        vwc: b[525],
        cntrltype: b[111],
        lpa: b[261],
        sanicap: get_u32(b, 328),
        frmw: b[260],
        mtfa: get_u16(b, 270),
        fwug: b[319],
        avscc: b[264],
        nvscc: b[530],
        edstt: get_u16(b, 316),
        dsto: b[318],
        awun: get_u16(b, 526),
        awupf: get_u16(b, 528),
        acwu: get_u16(b, 532),
    }
}

#[derive(Clone, Debug)]
#[repr(C)]
pub struct IdNs {
    /// Namespace multi-path and sharing capabilities (NMIC bit 0: may be attached to several controllers).
    pub nmic: u8,
    /// Reservation capabilities (RESCAP, byte 31).
    pub rescap: u8,
    pub nsze: u64,
    pub ncap: u64,
    pub nuse: u64,
    pub nsfeat: u8,
    /// Metadata capabilities, data protection capabilities and settings, and the LBA formats (metadata size, log2 data size).
    pub mc: u8,
    pub dpc: u8,
    pub dps: u8,
    pub lbafs: LbafList,
    pub nawun: u16,
    pub nawupf: u16,
    pub nacwu: u16,
    pub nlbaf: u8,
    pub flbas: u8,
    pub dlfeat: u8,
    /// log2 of the LBA data size of format 0.
    pub lbads: u8,
}

/// The LBA formats of an Identify Namespace structure as `(MS, LBADS)` pairs, in a fixed array (the structure holds at most 64).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct LbafList {
    n: u8,
    f: [(u16, u8); 64],
}

impl LbafList {
    fn parse(b: &[u8]) -> Self {
        let n = (b[25] as usize + 1).min(64);
        let mut f = [(0u16, 0u8); 64];
        for (i, e) in f.iter_mut().enumerate().take(n) {
            *e = (get_u16(b, 128 + 4 * i), b[130 + 4 * i]);
        }
        LbafList { n: n as u8, f }
    }
}

impl core::ops::Deref for LbafList {
    type Target = [(u16, u8)];
    fn deref(&self) -> &[(u16, u8)] {
        &self.f[..self.n as usize]
    }
}

#[must_use]
pub fn parse_identify_namespace(b: &[u8]) -> IdNs {
    IdNs {
        nmic: b[30],
        nsze: get_u64(b, 0),
        ncap: get_u64(b, 8),
        nuse: get_u64(b, 16),
        nsfeat: b[24],
        rescap: b[31],
        mc: b[27],
        dpc: b[28],
        dps: b[29],
        lbafs: LbafList::parse(b),
        nawun: get_u16(b, 40),
        nawupf: get_u16(b, 42),
        nacwu: get_u16(b, 44),
        nlbaf: b[25],
        flbas: b[26],
        dlfeat: b[33],
        lbads: b[130],
    }
}

#[cfg(feature = "host")]
#[must_use]
pub fn parse_ns_list(b: &[u8]) -> Vec<u32> {
    (0..1024).map(|i| get_u32(b, i * 4)).take_while(|&id| id != 0).collect()
}

// ---- SMART / Health Information log (LID 02h), 512 bytes -----------------------------------------------------

#[derive(Clone, Copy, Debug, Default)]
#[repr(C)]
pub struct SmartInfo {
    pub critical_warning: u8,
    pub temperature_k: u16,
    pub available_spare: u8,
    pub spare_threshold: u8,
    pub percentage_used: u8,
    /// 512-byte units / 1000, rounded up.
    pub data_units_read: u64,
    pub data_units_written: u64,
    pub host_read_cmds: u64,
    pub host_write_cmds: u64,
    pub controller_busy_min: u64,
    pub power_cycles: u64,
    pub power_on_hours: u64,
    pub unsafe_shutdowns: u64,
    pub media_errors: u64,
    pub error_log_entries: u64,
    /// Minutes with WCTEMP <= composite < CCTEMP, and with composite >= CCTEMP.
    pub warn_temp_min: u32,
    pub crit_temp_min: u32,
    /// Thermal management: transitions to TMT1 / TMT2 and total seconds at or above each.
    pub tmt1_count: u32,
    pub tmt2_count: u32,
    pub tmt1_secs: u32,
    pub tmt2_secs: u32,
}

#[cfg(feature = "host")]
#[must_use]
pub fn build_smart_log(s: &SmartInfo) -> Vec<u8> {
    let mut b = vec![0u8; SMART_LOG_LEN];
    write_smart_log(s, &mut b);
    b
}

/// Size of the SMART / Health Information log page.
pub const SMART_LOG_LEN: usize = 512;

/// Fill `b` (at least [`SMART_LOG_LEN`] bytes, e.g. a PRP pool page in controller DRAM) with the SMART / Health Information log page.
pub fn write_smart_log(s: &SmartInfo, b: &mut [u8]) {
    use zerocopy::{FromZeros, IntoBytes};
    let mut w = crate::wire::SmartLog::new_zeroed();
    w.critical_warning = s.critical_warning;
    w.temperature = s.temperature_k.into();
    w.available_spare = s.available_spare;
    w.available_spare_threshold = s.spare_threshold;
    w.percentage_used = s.percentage_used;
    w.data_units_read = u128::from(s.data_units_read).into();
    w.data_units_written = u128::from(s.data_units_written).into();
    w.host_read_commands = u128::from(s.host_read_cmds).into();
    w.host_write_commands = u128::from(s.host_write_cmds).into();
    w.controller_busy_time = u128::from(s.controller_busy_min).into();
    w.power_cycles = u128::from(s.power_cycles).into();
    w.power_on_hours = u128::from(s.power_on_hours).into();
    w.unsafe_shutdowns = u128::from(s.unsafe_shutdowns).into();
    w.media_errors = u128::from(s.media_errors).into();
    w.error_log_entries = u128::from(s.error_log_entries).into();
    w.warning_temp_time = s.warn_temp_min.into();
    w.critical_temp_time = s.crit_temp_min.into();
    w.temp_sensor[0] = s.temperature_k.into();
    w.tmt1_transitions = s.tmt1_count.into();
    w.tmt2_transitions = s.tmt2_count.into();
    w.tmt1_total_time = s.tmt1_secs.into();
    w.tmt2_total_time = s.tmt2_secs.into();
    b[..SMART_LOG_LEN].copy_from_slice(w.as_bytes());
}

/// The counters are 128-bit on the wire; `SmartInfo` keeps the low 64 bits.
#[must_use]
pub fn parse_smart_log(b: &[u8]) -> SmartInfo {
    use zerocopy::FromBytes;
    let w = crate::wire::SmartLog::ref_from_prefix(b).expect("a SMART log is 512 bytes").0;
    SmartInfo {
        critical_warning: w.critical_warning,
        temperature_k: w.temperature.get(),
        available_spare: w.available_spare,
        spare_threshold: w.available_spare_threshold,
        percentage_used: w.percentage_used,
        data_units_read: w.data_units_read.get() as u64,
        data_units_written: w.data_units_written.get() as u64,
        host_read_cmds: w.host_read_commands.get() as u64,
        host_write_cmds: w.host_write_commands.get() as u64,
        controller_busy_min: w.controller_busy_time.get() as u64,
        power_cycles: w.power_cycles.get() as u64,
        power_on_hours: w.power_on_hours.get() as u64,
        unsafe_shutdowns: w.unsafe_shutdowns.get() as u64,
        media_errors: w.media_errors.get() as u64,
        error_log_entries: w.error_log_entries.get() as u64,
        warn_temp_min: w.warning_temp_time.get(),
        crit_temp_min: w.critical_temp_time.get(),
        tmt1_count: w.tmt1_transitions.get(),
        tmt2_count: w.tmt2_transitions.get(),
        tmt1_secs: w.tmt1_total_time.get(),
        tmt2_secs: w.tmt2_total_time.get(),
    }
}

// ---- Error Information log (LID 01h): 64-byte entries, newest first -------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct ErrorLogEntry {
    pub error_count: u64,
    pub sqid: u16,
    pub cid: u16,
    /// Status field as in a CQE (DNR | SCT | SC).
    pub status_field: u16,
    pub lba: u64,
    pub nsid: u32,
}

/// `entries` must be ordered newest first; the page is padded with empty
/// entries up to `ELPE + 1`.
#[cfg(feature = "host")]
#[must_use]
pub fn build_error_log(entries: &[ErrorLogEntry]) -> Vec<u8> {
    let mut b = vec![0u8; (ELPE as usize + 1) * 64];
    write_error_log(entries.iter().copied(), &mut b);
    b
}

/// Error log page into `out` (zero filled by the caller, at least `(ELPE + 1) * 64` bytes); returns its length.
pub fn write_error_log(entries: impl Iterator<Item = ErrorLogEntry>, out: &mut [u8]) -> usize {
    let n = ELPE as usize + 1;
    let b = &mut out[..n * 64];
    for (i, e) in entries.take(n).enumerate() {
        write_error_entry(&e, &mut b[i * 64..(i + 1) * 64]);
    }
    n * 64
}

/// One 64-byte error log entry into the zeroed `b`.
pub fn write_error_entry(e: &ErrorLogEntry, b: &mut [u8]) {
    use zerocopy::{FromZeros, IntoBytes};
    let mut w = crate::wire::ErrorLogWire::new_zeroed();
    w.error_count = e.error_count.into();
    w.sqid = e.sqid.into();
    w.cid = e.cid.into();
    w.status = e.status_field.into();
    w.param_error_location = 0xFFFF.into(); // none
    w.lba = e.lba.into();
    w.nsid = e.nsid.into();
    b[..64].copy_from_slice(w.as_bytes());
}

/// Non-empty entries of an error log page, newest first, one call of `f` each.
pub fn parse_error_log_each(b: &[u8], mut f: impl FnMut(ErrorLogEntry)) {
    use zerocopy::FromBytes;
    let n = b.len() / 64;
    let Ok(entries) = <[crate::wire::ErrorLogWire]>::ref_from_bytes(&b[..n * 64]) else { return };
    for w in entries.iter().take_while(|w| w.error_count.get() != 0) {
        f(ErrorLogEntry {
            error_count: w.error_count.get(),
            sqid: w.sqid.get(),
            cid: w.cid.get(),
            status_field: w.status.get(),
            lba: w.lba.get(),
            nsid: w.nsid.get(),
        });
    }
}

/// [`parse_error_log_each`] collected.
#[cfg(feature = "host")]
#[must_use]
pub fn parse_error_log(b: &[u8]) -> Vec<ErrorLogEntry> {
    let mut v = Vec::new();
    parse_error_log_each(b, |e| v.push(e));
    v
}

// ---- Supported Log Pages (LID 00h), 1024 bytes (NVMe 2.0+) ---------------------------------
//
// One dword per log page identifier: bit 0 LSUPP, bit 1 IOS (index offset supported).

#[cfg(feature = "host")]
#[must_use]
pub fn build_supported_log_pages(ver: NvmeVersion) -> Vec<u8> {
    let mut b = vec![0u8; 1024];
    write_supported_log_pages(ver, &mut b);
    b
}

/// Supported Log Pages into `out` (zero filled, at least 1024 bytes); returns its length.
pub fn write_supported_log_pages(ver: NvmeVersion, out: &mut [u8]) -> usize {
    let b = &mut out[..1024];
    for_each_supported_lid(ver, &mut |lid| put_u32(b, lid as usize * 4, 1)); // LSUPP
    1024
}

/// LIDs with LSUPP set.
#[cfg(feature = "host")]
#[must_use]
pub fn parse_supported_log_pages(b: &[u8]) -> Vec<u8> {
    (0..256usize).filter(|&i| get_u32(b, i * 4) & 1 != 0).map(|i| i as u8).collect()
}

// ---- Commands Supported and Effects (LID 05h), 4096 bytes ---------------------------------------
//
// 256 admin dwords (indexed by opcode) then 256 I/O dwords (NVM command set).

pub const CE_CSUPP: u32 = 1 << 0; // command supported
pub const CE_LBCC: u32 = 1 << 1; // logical block content change
pub const CE_NCC: u32 = 1 << 2; // namespace capability change
pub const CE_NIC: u32 = 1 << 3; // namespace inventory change
pub const CE_CCC: u32 = 1 << 4; // controller capability change
/// Command submission and execution (bits 18:16): `1` = no other command for the
/// namespace while executing, `2` = none for any namespace / the controller.
#[must_use]
pub const fn ce_cse(v: u32) -> u32 {
    (v & 7) << 16
}

/// (opcode, effects) of the supported admin commands.
pub const ADMIN_EFFECTS: [(u8, u32); 31] = [
    (OP_CROSS_CONTROLLER_RESET, CE_CSUPP),
    (crate::lockdown::OP_LOCKDOWN, CE_CSUPP),
    (crate::mctp::OP_NVME_MI_SEND, CE_CSUPP),
    (crate::mctp::OP_NVME_MI_RECEIVE, CE_CSUPP),
    (crate::directive::OP_DIRECTIVE_SEND, CE_CSUPP),
    (crate::directive::OP_DIRECTIVE_RECEIVE, CE_CSUPP),
    (crate::dbbuf::OP_DBBUF_CONFIG, CE_CSUPP),
    (crate::lbastatus::OP_GET_LBA_STATUS, CE_CSUPP),
    (OP_KEEP_ALIVE, CE_CSUPP),
    (OP_VIRT_MGMT, CE_CSUPP | CE_CCC),
    (OP_TRACK_SEND, CE_CSUPP),
    (OP_TRACK_RECEIVE, CE_CSUPP),
    (OP_MIGRATION_SEND, CE_CSUPP | ce_cse(2)),
    (OP_MIGRATION_RECEIVE, CE_CSUPP),
    (OP_SECURITY_SEND, CE_CSUPP),
    (OP_SECURITY_RECEIVE, CE_CSUPP),
    (OP_DEVICE_SELF_TEST, CE_CSUPP),
    (OP_DELETE_IOSQ, CE_CSUPP),
    (OP_CREATE_IOSQ, CE_CSUPP),
    (OP_GET_LOG_PAGE, CE_CSUPP),
    (OP_DELETE_IOCQ, CE_CSUPP),
    (OP_CREATE_IOCQ, CE_CSUPP),
    (OP_IDENTIFY, CE_CSUPP),
    (OP_ABORT, CE_CSUPP),
    (OP_SET_FEATURES, CE_CSUPP),
    (OP_GET_FEATURES, CE_CSUPP),
    (OP_ASYNC_EVENT_REQUEST, CE_CSUPP),
    (OP_FW_COMMIT, CE_CSUPP | CE_CCC),
    (OP_FW_DOWNLOAD, CE_CSUPP),
    (OP_FORMAT_NVM, CE_CSUPP | CE_LBCC | ce_cse(1)),
    (OP_SANITIZE, CE_CSUPP | CE_LBCC | ce_cse(2)),
];

/// (opcode, effects) of the supported NVM-command-set I/O commands.
pub const IO_EFFECTS: [(u8, u32); 8] = [
    (0x00, CE_CSUPP),           // Flush
    (0x01, CE_CSUPP | CE_LBCC), // Write
    (0x02, CE_CSUPP),           // Read
    (0x04, CE_CSUPP | CE_LBCC), // Write Uncorrectable
    (0x05, CE_CSUPP),           // Compare
    (0x08, CE_CSUPP | CE_LBCC), // Write Zeroes
    (0x0C, CE_CSUPP),           // Verify
    (0x09, CE_CSUPP | CE_LBCC), // Dataset Management (deallocate)
];

/// Admin commands of the computational command sets (2.0+ personalities).
/// Namespace Management / Attachment (2.0+): capability and inventory change, exclusive.
pub const NS_ADMIN_EFFECTS: [(u8, u32); 2] = [
    (OP_NS_MGMT, CE_CSUPP | CE_LBCC | CE_NCC | CE_NIC | ce_cse(2)),
    (OP_NS_ATTACH, CE_CSUPP | CE_NCC | CE_NIC | ce_cse(2)),
];
pub const CS_ADMIN_EFFECTS: [(u8, u32); 3] = [
    (OP_LOAD_PROGRAM, CE_CSUPP),
    (OP_PROGRAM_ACTIVATION, CE_CSUPP),
    (OP_MEMORY_RANGE_SET_MGMT, CE_CSUPP),
];
/// I/O commands of the Computational Programs (CSI 04h) and Subsystem Local
/// Memory (CSI 03h) command sets.
pub const CP_IO_EFFECTS: [(u8, u32); 1] = [(IO_EXECUTE_PROGRAM, CE_CSUPP)];
/// Key Value command set I/O opcodes.
pub const IO_KV_STORE: u8 = 0x01;
pub const IO_KV_RETRIEVE: u8 = 0x02;
pub const IO_KV_LIST: u8 = 0x06;
pub const IO_KV_DELETE: u8 = 0x10;
pub const IO_KV_EXIST: u8 = 0x14;
/// Feature Identifier 20h: Key Value Configuration (EDNEK in bit 0).
pub const FID_KV_CONFIG: u8 = 0x20;
/// Zoned Namespace command set I/O opcodes (the NVM command set's Flush / Write / Read too).
pub const IO_ZONE_MGMT_SEND: u8 = 0x79;
pub const IO_ZONE_MGMT_RECV: u8 = 0x7A;
pub const IO_ZONE_APPEND: u8 = 0x7D;
pub const ZNS_IO_EFFECTS: [(u8, u32); 6] = [
    (0x00, CE_CSUPP),
    (0x01, CE_CSUPP | CE_LBCC),
    (0x02, CE_CSUPP),
    (IO_ZONE_MGMT_SEND, CE_CSUPP | CE_LBCC),
    (IO_ZONE_MGMT_RECV, CE_CSUPP),
    (IO_ZONE_APPEND, CE_CSUPP | CE_LBCC),
];
pub const KV_IO_EFFECTS: [(u8, u32); 5] = [
    (IO_KV_STORE, CE_CSUPP | CE_LBCC),
    (IO_KV_RETRIEVE, CE_CSUPP),
    (IO_KV_LIST, CE_CSUPP),
    (IO_KV_DELETE, CE_CSUPP | CE_LBCC),
    (IO_KV_EXIST, CE_CSUPP),
];
pub const SLM_IO_EFFECTS: [(u8, u32); 4] = [
    (IO_SLM_COPY, CE_CSUPP),
    (IO_SLM_READ, CE_CSUPP),
    (IO_SLM_FILL, CE_CSUPP),
    (IO_SLM_WRITE, CE_CSUPP),
];

/// Commands Supported and Effects for command set `csi`: the admin part is the
/// same for all, the I/O part is that of the command set.  `None` = the
/// command set is not supported.
#[cfg(feature = "host")]
#[must_use]
pub fn build_cmd_effects_csi(ver: NvmeVersion, csi: u8) -> Option<Vec<u8>> {
    let mut b = vec![0u8; 4096];
    write_cmd_effects_csi(ver, csi, &mut b)?;
    Some(b)
}

/// Commands Supported and Effects into `out` (zero filled, at least 4096 bytes); returns its length.
pub fn write_cmd_effects_csi(ver: NvmeVersion, csi: u8, out: &mut [u8]) -> Option<usize> {
    let io: &[(u8, u32)] = match csi {
        CSI_NVM => &IO_EFFECTS,
        CSI_COMPUTE if cfg!(feature = "cs") && ver >= NvmeVersion::V2_0 => &CP_IO_EFFECTS,
        CSI_SLM if cfg!(feature = "cs") && ver >= NvmeVersion::V2_0 => &SLM_IO_EFFECTS,
        CSI_KV if cfg!(feature = "kv") && ver >= NvmeVersion::V2_0 => &KV_IO_EFFECTS,
        CSI_ZNS if cfg!(feature = "zns") && ver >= NvmeVersion::V2_0 => &ZNS_IO_EFFECTS,
        _ => return None,
    };
    let b = &mut out[..4096];
    for (op, e) in ADMIN_EFFECTS {
        let off = match op {
            OP_SECURITY_SEND | OP_SECURITY_RECEIVE => !cfg!(feature = "tcg"),
            crate::mctp::OP_NVME_MI_SEND | crate::mctp::OP_NVME_MI_RECEIVE => !cfg!(feature = "mctp"),
            op => !crate::optional::admin_opcode_enabled(op),
        };
        if !off {
            put_u32(b, op as usize * 4, e);
        }
    }
    if ver >= NvmeVersion::V2_3 && crate::optional::admin_opcode_enabled(OP_SANITIZE_NS) {
        put_u32(b, OP_SANITIZE_NS as usize * 4, CE_CSUPP | CE_LBCC | ce_cse(1));
    }
    if ver >= NvmeVersion::V2_0 {
        for (op, e) in NS_ADMIN_EFFECTS {
            if crate::optional::admin_opcode_enabled(op) {
                put_u32(b, op as usize * 4, e);
            }
        }
        if cfg!(feature = "cs") {
            for (op, e) in CS_ADMIN_EFFECTS {
                put_u32(b, op as usize * 4, e);
            }
        }
    }
    for &(op, e) in io {
        if csi != CSI_NVM || crate::optional::io_effects_opcode_enabled(op) {
            put_u32(b, 1024 + op as usize * 4, e);
        }
    }
    if csi == CSI_NVM && ver >= NvmeVersion::V2_0 && cfg!(feature = "copy") {
        put_u32(b, 1024 + 0x19 * 4, CE_CSUPP | CE_LBCC); // Copy
    }
    #[cfg(feature = "fdp")]
    if csi == CSI_NVM && ver >= NvmeVersion::V2_1 {
        put_u32(b, 1024 + crate::fdp::OP_IO_MGMT_RECV as usize * 4, CE_CSUPP); // I/O Management Receive
        put_u32(b, 1024 + crate::fdp::OP_IO_MGMT_SEND as usize * 4, CE_CSUPP | CE_LBCC); // I/O Management Send
    }
    if csi == CSI_NVM && cfg!(feature = "rsv") {
        for op in [0x0Du8, 0x0E, 0x11, 0x15] {
            put_u32(b, 1024 + op as usize * 4, CE_CSUPP); // Reservation Register / Report / Acquire / Release
        }
    }
    Some(4096)
}

/// Features this controller implements itself and the effects of setting each (none of them changes a
/// capability, an inventory or depends on a UUID).  Vendor features (C0h-FFh) are added at run time.
#[cfg(feature = "host")]
#[must_use]
pub fn builtin_feature_effects(ver: NvmeVersion) -> Vec<(u8, u32)> {
    let mut v = Vec::new();
    for_each_builtin_feature(ver, &mut |f, e| v.push((f, e)));
    v
}

/// [`builtin_feature_effects`] without building a list: calls `f(fid, effects)` for each feature.
pub fn for_each_builtin_feature(ver: NvmeVersion, f: &mut dyn FnMut(u8, u32)) {
    for_each_feature_unfiltered(ver, &mut |fid, e| {
        if crate::optional::fid_enabled(fid) {
            f(fid, e);
        }
    });
}

fn for_each_feature_unfiltered(ver: NvmeVersion, f: &mut dyn FnMut(u8, u32)) {
    for fid in crate::admin::MISC_FIDS {
        f(fid, FE_FSUPP);
    }
    #[cfg(feature = "fdp")]
    {
        f(crate::fdp::FID_FDP, FE_FSUPP);
        f(crate::fdp::FID_FDP_EVENTS, FE_FSUPP);
    }
    for fid in [FID_ARBITRATION, FID_POWER_MGMT, FID_TEMP_THRESHOLD, FID_VOLATILE_WC, FID_NUM_QUEUES, FID_IRQ_COALESCING, FID_IRQ_VECTOR_CONFIG, crate::thermal::FID_HCTM, FID_ASYNC_EVENT_CFG, FID_WRITE_ATOMICITY, FID_SOFTWARE_PROGRESS, crate::errrec::FID_LBA_RANGE_TYPE, crate::errrec::FID_ERROR_RECOVERY, crate::errrec::FID_READ_RECOVERY_LEVEL, crate::timestamp::FID_TIMESTAMP, crate::keepalive::FID_KATO, crate::power::FID_APST, crate::ratelimit::FID_RATE_LIMIT] {
        f(fid, FE_FSUPP);
    }
    if cfg!(feature = "rsv") {
        for fid in [0x81, 0x82, 0x83] {
            f(fid, FE_FSUPP);
        }
    }
    if cfg!(feature = "hmb") {
        f(0x0D, FE_FSUPP);
    }
    if cfg!(feature = "hbs") {
        f(0x16, FE_FSUPP);
    }
    if cfg!(feature = "nswp") {
        f(0x84, FE_FSUPP);
    }
    if cfg!(feature = "kv") && ver >= NvmeVersion::V2_0 {
        f(FID_KV_CONFIG, FE_FSUPP);
    }
    #[cfg(feature = "pwrmeas")]
    if ver >= NvmeVersion::V2_1 {
        f(crate::pwrmeas::FID_POWER_MEASUREMENT, FE_FSUPP);
    }
    #[cfg(feature = "bootpart")]
    if ver >= NvmeVersion::V2_1 {
        f(crate::bootpart::FID_BP_WRITE_PROTECT, FE_FSUPP);
    }
}

/// Feature Identifiers Supported and Effects log page (LID 12h): dword `n` of the first 1 KiB describes FID `n`.
#[cfg(feature = "host")]
#[must_use]
pub fn build_feature_effects(ver: NvmeVersion) -> Vec<u8> {
    let mut b = vec![0u8; 4096];
    write_feature_effects(ver, &mut b);
    b
}

/// Feature Identifiers Supported and Effects into `out` (zero filled, at least 4096 bytes); returns its length.
pub fn write_feature_effects(ver: NvmeVersion, out: &mut [u8]) -> usize {
    let b = &mut out[..4096];
    for_each_builtin_feature(ver, &mut |fid, e| put_u32(b, fid as usize * 4, e));
    4096
}

/// FIDs with FSUPP set and their entries.
#[cfg(feature = "host")]
#[must_use]
pub fn parse_feature_effects(b: &[u8]) -> Vec<(u8, u32)> {
    (0..256usize).filter_map(|f| { let e = get_u32(b, f * 4); (e & FE_FSUPP != 0).then_some((f as u8, e)) }).collect()
}

/// Effects of the NVM command set at the default (latest) revision.
#[cfg(feature = "host")]
#[must_use]
pub fn build_cmd_effects() -> Vec<u8> {
    // the NVM command set always has a table; the empty page is only a fallback
    build_cmd_effects_csi(NvmeVersion::default(), CSI_NVM).unwrap_or_else(|| alloc::vec![0u8; 4096])
}

/// `(opcode, effects)` of every command with CSUPP set.
#[cfg(feature = "host")]
pub type CmdEffectList = Vec<(u8, u32)>;

/// `(admin, io)` lists of `(opcode, effects)` for every command with CSUPP set.
#[cfg(feature = "host")]
#[must_use]
pub fn parse_cmd_effects(b: &[u8]) -> (CmdEffectList, CmdEffectList) {
    let scan = |base: usize| -> Vec<(u8, u32)> {
        (0..256usize)
            .map(|i| (i as u8, get_u32(b, base + i * 4)))
            .filter(|&(_, e)| e & CE_CSUPP != 0)
            .collect()
    };
    (scan(0), scan(1024))
}

// ---- Sanitize Status log (LID 81h), 512 bytes -------------------------------------------------------

pub const SSTAT_NEVER: u16 = 0;
pub const SSTAT_COMPLETED: u16 = 1;
pub const SSTAT_IN_PROGRESS: u16 = 2;
pub const SSTAT_FAILED: u16 = 3;
/// SSTAT bit 8: Global Data Erased (no host data written since the last sanitize / fabrication).
pub const SSTAT_GDE: u16 = 1 << 8;
/// "No time period reported" in the estimated-time fields.
pub const SAN_NO_ESTIMATE: u32 = 0xFFFF_FFFF;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct SanitizeLog {
    /// Progress: fraction complete in 1/65536ths (FFFFh once completed).
    pub sprog: u16,
    pub sstat: u16,
    /// CDW10 of the most recent Sanitize command.
    pub scdw10: u32,
    /// Estimated seconds: overwrite / block erase / crypto erase, then the same
    /// three with No-Deallocate-After-Sanitize.
    pub toeo: u32,
    pub tbee: u32,
    pub tcee: u32,
    pub toend: u32,
    pub tbend: u32,
    pub tcend: u32,
    /// Maximum Namespace Sanitize Operations In Progress (bytes 43:40; 0 = not reported).
    pub mnsoip: u32,
    /// Sanitization Target NSID (bytes 47:44): the namespace the log was read for, or 0.
    pub stnsid: u32,
}

impl SanitizeLog {
    /// Status code (SSTAT bits 2:0).
    #[must_use]
    pub fn status(&self) -> u16 {
        self.sstat & 7
    }
    #[must_use]
    pub fn global_data_erased(&self) -> bool {
        self.sstat & SSTAT_GDE != 0
    }
}

#[cfg(feature = "host")]
#[must_use]
pub fn build_sanitize_log(l: &SanitizeLog) -> Vec<u8> {
    let mut b = vec![0u8; 512];
    write_sanitize_log(l, &mut b);
    b
}

/// Sanitize Status log into `out` (zero filled, at least 512 bytes); returns its length.
pub fn write_sanitize_log(l: &SanitizeLog, out: &mut [u8]) -> usize {
    let b = &mut out[..512];
    put_u16(b, 0, l.sprog);
    put_u16(b, 2, l.sstat);
    put_u32(b, 4, l.scdw10);
    put_u32(b, 8, l.toeo);
    put_u32(b, 12, l.tbee);
    put_u32(b, 16, l.tcee);
    put_u32(b, 20, l.toend);
    put_u32(b, 24, l.tbend);
    put_u32(b, 28, l.tcend);
    put_u32(b, 40, l.mnsoip);
    put_u32(b, 44, l.stnsid);
    512
}

#[must_use]
pub fn parse_sanitize_log(b: &[u8]) -> SanitizeLog {
    SanitizeLog {
        sprog: get_u16(b, 0),
        sstat: get_u16(b, 2),
        scdw10: get_u32(b, 4),
        toeo: get_u32(b, 8),
        tbee: get_u32(b, 12),
        tcee: get_u32(b, 16),
        toend: get_u32(b, 20),
        tbend: get_u32(b, 24),
        tcend: get_u32(b, 28),
        mnsoip: get_u32(b, 40),
        stnsid: get_u32(b, 44),
    }
}

// ---- Namespace Identification Descriptor list (CNS 03h), 4096 bytes --------------------------------
//
// Each descriptor: NIDT (1), NIDL (1), 2 reserved, NID (NIDL bytes).  The list ends
// at the first descriptor with NIDT = 0.  From 2.0 the Command Set Identifier
// descriptor is mandatory.

#[cfg(feature = "host")]
#[must_use]
pub fn build_ns_descriptors(ver: NvmeVersion, nsid: u32, gen: u32) -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_ns_descriptors(ver, nsid, gen, &mut v);
    v
}

/// build_ns_descriptors into `out` (zero filled, at least 4096 bytes).
pub fn write_ns_descriptors(ver: NvmeVersion, nsid: u32, gen: u32, out: &mut [u8]) {
    let b = &mut out[..4096];
    let mut o = 0;
    b[o] = NIDT_NGUID;
    b[o + 1] = 16;
    // NSID 1 uses the NGUID of its Identify Namespace structure
    put_str(b, o + 4, 16, &crate::ns::ns_name(nsid, gen));
    o += 4 + 16;
    if ver >= NvmeVersion::V2_0 {
        b[o] = NIDT_CSI;
        b[o + 1] = 1;
        b[o + 4] = ns_csi(ver, nsid).unwrap_or(CSI_NVM); // NVM for the creatable namespaces
    }
}


/// `(NIDT, NID bytes)` of every descriptor in a list.
#[cfg(feature = "host")]
#[must_use]
pub fn parse_ns_descriptors(b: &[u8]) -> Vec<(u8, Vec<u8>)> {
    let mut v = Vec::new();
    let mut o = 0;
    while o + 4 <= b.len() && b[o] != 0 {
        let len = b[o + 1] as usize;
        v.push((b[o], b[o + 4..o + 4 + len].to_vec()));
        o += 4 + len;
    }
    v
}

// ---- 2.0+ Identify structures with no optional capability -------------------------------------------
//
// These are mandatory from 2.0.  Every field is zero, which the specification
// defines as "not supported / no limit reported": this controller has no
// protection information, extended LBA formats, Verify, Write Zeroes, or
// multi-controller / multi-path features.

/// NVM Command Set Identify Namespace (CNS 05h).
#[cfg(feature = "host")]
#[must_use]
pub fn build_identify_nvm_namespace() -> Vec<u8> {
    vec![0u8; 4096]
}

/// NVM Command Set Identify Controller (CNS 06h): VSL/WZSL/WUSL/DMRL/DMRSL/DMSL all 0.
#[cfg(feature = "host")]
#[must_use]
pub fn build_identify_nvm_controller() -> Vec<u8> {
    vec![0u8; 4096]
}

/// I/O Command Set Independent Identify Namespace (CNS 08h): private namespace,
/// no reservations, no ANA group, no NVM set / endurance group.
#[cfg(feature = "host")]
#[must_use]
pub fn build_identify_ns_independent() -> Vec<u8> {
    vec![0u8; 4096]
}
