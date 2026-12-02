//! The miscellaneous feature identifiers, one module each:
//!
//! | FID | Module | Feature |
//! |---|---|---|
//! | 11h | [`nops`] | NOP Power State Config |
//! | 13h, 14h | [`plm`] | Predictable Latency Mode config and window |
//! | 15h | [`lba_status_attrs`] | LBA Status Information Attributes |
//! | 17h | [`sanitize_config`] | Sanitize Config |
//! | 18h | [`eg_event`] | Endurance Group Event Config |
//! | 19h | [`iocs_profile`] | I/O Command Set Profile |
//! | 1Ah | [`spinup`] | Spinup Control |
//! | 1Bh | [`power_loss`] | Power Loss Signaling Config |
//! | 1Ch | [`performance`] | Performance Characteristics (read only) |
//! | 1Fh | [`ns_label`] | Namespace Admin Label |
//!
//! (03h, 05h and 12h are in `errrec.rs`; 1Dh Flexible Data Placement is in `fdp.rs`.)
//!
//! **FIDs, dword layouts and values are from memory of the NVMe specification and unverified**; 1Bh, 1Ch and 1Fh are the least certain
//! numbers.  Set Features and Get Features handle them with every other feature (`controller/admin.rs`): the dword values are fields of
//! [`FeatState`](crate::admin::FeatState), so they return to their defaults at a controller reset; the namespace labels belong to the
//! namespace and are kept.  None of them is saveable (Set Features with the Save bit completes Feature Not Saveable).

pub mod eg_event;
pub mod iocs_profile;
pub mod lba_status_attrs;
pub mod nops;
pub mod ns_label;
pub mod performance;
pub mod plm;
pub mod power_loss;
pub mod sanitize_config;
pub mod spinup;

pub use eg_event::*;
pub use iocs_profile::*;
pub use lba_status_attrs::*;
pub use nops::*;
pub use ns_label::*;
pub use performance::*;
pub use plm::*;
pub use power_loss::*;
pub use sanitize_config::*;
pub use spinup::*;

use crate::admin::FeatState;
use crate::nvme::AdminCmd;

pub const fn is_misc_fid(fid: u8) -> bool {
    matches!(
        fid,
        FID_NOP_POWER_STATE | FID_PLM_CONFIG | FID_PLM_WINDOW | FID_LBA_STATUS_ATTRS | FID_SANITIZE_CONFIG | FID_EG_EVENT_CONFIG | FID_IOCS_PROFILE | FID_SPINUP_CONTROL | FID_POWER_LOSS_SIGNALING | FID_NS_ADMIN_LABEL | FID_PERFORMANCE
    )
}

pub const MISC_FIDS: [u8; 11] = [FID_NOP_POWER_STATE, FID_PLM_CONFIG, FID_PLM_WINDOW, FID_LBA_STATUS_ATTRS, FID_SANITIZE_CONFIG, FID_EG_EVENT_CONFIG, FID_IOCS_PROFILE, FID_SPINUP_CONTROL, FID_POWER_LOSS_SIGNALING, FID_NS_ADMIN_LABEL, FID_PERFORMANCE];

/// Get Features select 3 for the features whose capabilities differ from "changeable" (bit 1 namespace specific, bit 2 changeable).
pub(crate) const fn capabilities(fid: u8) -> Option<u32> {
    match fid {
        FID_NS_ADMIN_LABEL => Some(0b110),
        FID_PERFORMANCE => Some(0),
        _ => None,
    }
}

/// The current dword value of a miscellaneous value feature (`None`: not one of them).
pub(crate) fn get(f: &FeatState, fid: u8) -> Option<u32> {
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
pub(crate) fn get_ok(fid: u8, cmd: &AdminCmd) -> bool {
    match fid {
        FID_PLM_CONFIG | FID_PLM_WINDOW => plm::get_ok(cmd),
        FID_EG_EVENT_CONFIG => eg_event::get_ok(cmd),
        _ => true,
    }
}

/// Set Features of a miscellaneous value feature: `false` is Invalid Field (also for the read-only and buffer features).
pub(crate) fn set(f: &mut FeatState, fid: u8, cmd: &AdminCmd) -> bool {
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

// ---- host side ----------------------------------------------------------------------------------------

#[cfg(feature = "host")]
impl crate::system::Ssd {
    pub async fn set_misc_feature(&self, fid: u8, cdw11: u32, cdw12: u32) -> crate::nvme::NvmeStatus {
        self.admin(AdminCmd { cdw12, ..AdminCmd::set_features(fid, cdw11, false) }).await.status
    }

    pub async fn get_misc_feature(&self, fid: u8, cdw11: u32) -> Result<u32, crate::nvme::NvmeStatus> {
        let c = self.admin(AdminCmd { cdw11, ..AdminCmd::get_features(fid, 0) }).await;
        if c.status.is_success() { Ok(c.dw0) } else { Err(c.status) }
    }
}
