//! 18h Endurance Group Event Config (CDW11 bits 15:0 endurance group, 23:16 critical warnings that raise an event, bit positions as
//! SMART's): when an enabled warning newly asserts, group 1 is listed in log 0Fh and a Notice (info 6, AEC bit 14) is raised; reading the
//! log without RAE clears the list.

use crate::admin::FeatState;
use crate::nvme::*;
use crate::system::Ssd;

pub const FID_EG_EVENT_CONFIG: u8 = 0x18;

/// The Endurance Group Event Notice: AEC bit and async event info.
pub const AEC_EG_EVENT_NOTICE: u32 = 1 << 14;
pub const AEI_NOTICE_EG_EVENT: u8 = 6;

const GROUP: u32 = crate::idlists::ENDURANCE_GROUP_ID as u32;

pub(crate) fn set(f: &mut FeatState, cmd: &AdminCmd) -> bool {
    let v = cmd.cdw11;
    if v & 0xFFFF != GROUP || v >> 24 != 0 || (v >> 16) as u8 & !(CW_SPARE | CW_RELIABILITY | CW_READ_ONLY) != 0 {
        return false;
    }
    f.eg_warn_enable = (v >> 16) as u8;
    true
}

pub(crate) fn get(f: &FeatState) -> u32 {
    u32::from(f.eg_warn_enable) << 16
}

/// CDW11 names endurance group 1.
pub(crate) fn get_ok(cmd: &AdminCmd) -> bool {
    cmd.cdw11 & 0xFFFF == GROUP
}

impl Ssd {
    /// A critical warning newly asserted: list the endurance group in log 0Fh and raise the notice, when the group's event config asks for it.
    #[allow(dead_code)] // not wired to its feature yet (docs/CLIPPY.md)
    pub(crate) fn eg_critical_warning(&self, rising: u8) {
        let (enabled, aec) = {
            let f = self.nvme.features.borrow();
            (f.eg_warn_enable, f.async_event_config)
        };
        if rising & enabled == 0 {
            return;
        }
        self.nvme.eg_event_pending.set(true);
        if aec & AEC_EG_EVENT_NOTICE != 0 {
            self.raise_event(AET_NOTICE, AEI_NOTICE_EG_EVENT, crate::logpages::LID_ENDURANCE_GROUP_EVENTS);
        }
    }

    #[allow(dead_code)] // endurance-group event hooks that nothing calls yet (docs/CLIPPY.md)
    pub(crate) fn eg_event_pending(&self) -> bool {
        self.nvme.eg_event_pending.get()
    }

    #[allow(dead_code)] // endurance-group event hooks that nothing calls yet (docs/CLIPPY.md)
    pub(crate) fn clear_eg_event(&self) {
        self.nvme.eg_event_pending.set(false);
    }
}
