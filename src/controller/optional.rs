//! Which optional NVMe features this build has.  Each is a Cargo feature (`docs/FEATURES.md`); with one off, the capability is
//! absent at run time: its opcodes are Invalid Opcode, its feature identifiers, log pages and Identify CNS values are unsupported,
//! and the Identify bits, effects logs and supported lists leave it out.  (The code stays compiled, as for `cs`, `zns`, `tcg`, `mctp`.)
//!
//! The functions are `const`, so the checks fold away at compile time.

// With a feature off, `cfg!` is the literal `false` and an arm looks like `matches!`; the arms are written per feature on purpose.
#![allow(clippy::match_like_matches_macro)]

use crate::nvme::*;
use crate::types::Op;

#[must_use]
pub const fn admin_opcode_enabled(op: u8) -> bool {
    match op {
        OP_NS_MGMT | OP_NS_ATTACH => cfg!(feature = "nsmgmt"),
        OP_FORMAT_NVM => cfg!(feature = "format"),
        OP_FW_DOWNLOAD | OP_FW_COMMIT => cfg!(feature = "firmware"),
        OP_SANITIZE => cfg!(feature = "sanitize"),
        OP_SANITIZE_NS => cfg!(all(feature = "sanitize", feature = "crypto-erase")),
        OP_DEVICE_SELF_TEST => cfg!(feature = "selftest"),
        crate::directive::OP_DIRECTIVE_SEND | crate::directive::OP_DIRECTIVE_RECEIVE => cfg!(feature = "directives"),
        crate::dbbuf::OP_DBBUF_CONFIG => cfg!(feature = "dbbuf"),
        OP_VIRT_MGMT | OP_CROSS_CONTROLLER_RESET => cfg!(feature = "virt"),
        OP_TRACK_SEND | OP_TRACK_RECEIVE | OP_MIGRATION_SEND | OP_MIGRATION_RECEIVE => cfg!(feature = "migration"),
        crate::lockdown::OP_LOCKDOWN => cfg!(feature = "lockdown"),
        crate::lbastatus::OP_GET_LBA_STATUS => cfg!(feature = "lbastatus"),
        OP_KEEP_ALIVE => cfg!(feature = "keepalive"),
        _ => true,
    }
}

#[must_use]
pub const fn fid_enabled(fid: u8) -> bool {
    match fid {
        crate::timestamp::FID_TIMESTAMP => cfg!(feature = "timestamp"),
        crate::keepalive::FID_KATO => cfg!(feature = "keepalive"),
        crate::thermal::FID_HCTM => cfg!(feature = "hctm"),
        crate::power::FID_APST => cfg!(feature = "apst"),
        crate::ratelimit::FID_RATE_LIMIT => cfg!(feature = "ratelimit"),
        FID_IRQ_COALESCING => cfg!(feature = "coalescing"),
        crate::errrec::FID_LBA_RANGE_TYPE | crate::errrec::FID_ERROR_RECOVERY | crate::errrec::FID_READ_RECOVERY_LEVEL => cfg!(feature = "errrec"),
        #[cfg(feature = "fdp")]
        f if crate::fdp::is_fdp_fid(f) => true,
        #[cfg(not(feature = "fdp"))]
        0x1D | 0x1E => false,
        _ => true,
    }
}

#[must_use]
pub const fn lid_enabled(lid: u8) -> bool {
    match lid {
        LID_SELF_TEST => cfg!(feature = "selftest"),
        LID_TELEMETRY_HOST | LID_TELEMETRY_CTRL => cfg!(feature = "telemetry"),
        LID_LBA_STATUS => cfg!(feature = "lbastatus"),
        LID_SANITIZE => cfg!(feature = "sanitize"),
        0x20..=0x23 => cfg!(feature = "fdp"),
        0x09 | 0x0A | 0x0B | 0x0C | 0x0F | 0x10 | 0x11 | 0x13 | 0x14 | 0x15 | 0x16 | 0x18 | 0x19 => cfg!(feature = "logpages"),
        _ => true,
    }
}

#[must_use]
pub const fn cns_enabled(cns: u8) -> bool {
    match cns {
        CNS_ALLOC_NS_LIST | CNS_ALLOC_NS => cfg!(feature = "nsmgmt"),
        CNS_NS_CTRL_LIST | CNS_CTRL_LIST => cfg!(any(feature = "nsmgmt", feature = "virt")),
        CNS_PRIMARY_CAPS | CNS_SECONDARY_LIST => cfg!(feature = "virt"),
        0x16..=0x1C => cfg!(feature = "idlists"),
        _ => true,
    }
}

/// NVM command set commands that are optional (ONCS).
#[must_use]
pub const fn io_opcode_enabled(op: Op) -> bool {
    match op {
        Op::Compare => cfg!(feature = "compare"),
        Op::WriteUncorrectable => cfg!(feature = "write-uncorrectable"),
        Op::Trim | Op::Dsm => cfg!(feature = "dsm"),
        Op::WriteZeroes => cfg!(feature = "write-zeroes"),
        Op::Verify => cfg!(feature = "verify"),
        Op::Copy => cfg!(feature = "copy"),
        Op::IoMgmtRecv | Op::IoMgmtSend => cfg!(feature = "fdp"),
        _ => true,
    }
}

/// The NVM command set opcode (as in the effects log) of an optional command, if it is one.
#[must_use]
pub const fn io_effects_opcode_enabled(opcode: u8) -> bool {
    match opcode {
        0x04 => io_opcode_enabled(Op::WriteUncorrectable),
        0x05 => io_opcode_enabled(Op::Compare),
        0x08 => io_opcode_enabled(Op::WriteZeroes),
        0x0C => io_opcode_enabled(Op::Verify),
        0x09 => io_opcode_enabled(Op::Trim),
        0x19 => io_opcode_enabled(Op::Copy),
        0x12 | 0x1D => cfg!(feature = "fdp"),
        _ => true,
    }
}
