//! 1Bh Power Loss Signaling Config (CDW11 bits 3:0 mode: 0 off, 1 on): with the mode on, [`Ssd::signal_power_loss`] (the host side of the
//! early warning, a pin in hardware) drains the write cache at once and counts it; with the mode off the signal is ignored.

use crate::admin::FeatState;
use crate::nvme::AdminCmd;
use crate::system::Ssd;

pub const FID_POWER_LOSS_SIGNALING: u8 = 0x1B;

/// Power Loss Signaling modes.
pub const PLS_OFF: u8 = 0;
pub const PLS_ON: u8 = 1;

pub(crate) fn set(f: &mut FeatState, cmd: &AdminCmd) -> bool {
    let v = cmd.cdw11;
    if v >> 4 != 0 || !matches!(v as u8, PLS_OFF | PLS_ON) {
        return false;
    }
    f.pls_mode = v as u8;
    true
}

pub(crate) fn get(f: &FeatState) -> u32 {
    u32::from(f.pls_mode)
}

impl Ssd {
    /// The early power loss warning: with Power Loss Signaling on, drain the write cache now.  Returns whether the signal was acted on.
    pub async fn signal_power_loss(&self) -> bool {
        if self.nvme.features.borrow().pls_mode != PLS_ON {
            return false;
        }
        while self.fw.writes_in_flight.get() > 0 {
            crate::time::sleep_ns(1000).await;
        }
        crate::time::sleep_until_ns(self.fw.wbuf_drain_time()).await;
        self.nvme.pls_signals.set(self.nvme.pls_signals.get() + 1);
        true
    }

    /// How many power loss signals were acted on.
    pub fn power_loss_signals(&self) -> u32 {
        self.nvme.pls_signals.get()
    }
}
