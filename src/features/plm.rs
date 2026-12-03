//! 13h Predictable Latency Mode Config (CDW11 bits 15:0 = NVM set, only 1; CDW12 bit 0 PLE) enables the mode; the controller then starts in
//! the non-deterministic window.  14h Predictable Latency Mode Window (CDW11 = set, CDW12 bits 2:0 window select: 1 deterministic,
//! 2 non-deterministic) moves between the windows; **in the deterministic window non-urgent background work is held** (see
//! [`Ssd::bg_deferred`](crate::system::Ssd)).  Log 0Ah reports the window.

use crate::admin::FeatState;
use crate::nvme::AdminCmd;

pub const FID_PLM_CONFIG: u8 = 0x13;
pub const FID_PLM_WINDOW: u8 = 0x14;

/// Predictable Latency Mode windows.
pub const WINDOW_NONE: u8 = 0;
pub const WINDOW_DETERMINISTIC: u8 = 1;
pub const WINDOW_NON_DETERMINISTIC: u8 = 2;

const SET: u32 = crate::logpages::NVM_SET_ID as u32;

impl FeatState {
    /// The window the controller is in (none with the mode off).
    #[must_use]
    pub fn plm_window(&self) -> u8 {
        if self.plm_enabled { self.plm_window } else { WINDOW_NONE }
    }
}

pub(crate) fn set_config(f: &mut FeatState, cmd: &AdminCmd) -> bool {
    if cmd.cdw11 != SET || cmd.cdw12 >> 1 != 0 {
        return false;
    }
    let on = cmd.cdw12 & 1 != 0;
    if on && !f.plm_enabled {
        f.plm_window = WINDOW_NON_DETERMINISTIC;
    }
    f.plm_enabled = on;
    true
}

pub(crate) fn set_window(f: &mut FeatState, cmd: &AdminCmd) -> bool {
    let ws = (cmd.cdw12 & 7) as u8;
    if cmd.cdw11 != SET || cmd.cdw12 >> 3 != 0 || !matches!(ws, WINDOW_DETERMINISTIC | WINDOW_NON_DETERMINISTIC) || !f.plm_enabled {
        return false;
    }
    f.plm_window = ws;
    true
}

pub(crate) fn get_config(f: &FeatState) -> u32 {
    u32::from(f.plm_enabled)
}

pub(crate) fn get_window(f: &FeatState) -> u32 {
    u32::from(f.plm_window())
}

/// Both features name NVM set 1 in CDW11.
pub(crate) fn get_ok(cmd: &AdminCmd) -> bool {
    cmd.cdw11 == SET
}
