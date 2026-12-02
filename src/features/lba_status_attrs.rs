//! 15h LBA Status Information Attributes (CDW11 bits 15:0 LSIRI, 31:16 LSIPI, 100 ms units): the LBA Status Information alert (log 0Eh) is
//! raised at most once per LSIRI (a change inside the interval still bumps the log's generation counter but raises nothing).  LSIPI is
//! stored.

use crate::admin::FeatState;
use crate::nvme::AdminCmd;
use crate::system::Ssd;

pub const FID_LBA_STATUS_ATTRS: u8 = 0x15;

pub(crate) fn set(f: &mut FeatState, cmd: &AdminCmd) -> bool {
    f.lsiri = cmd.cdw11 as u16;
    f.lsipi = (cmd.cdw11 >> 16) as u16;
    true
}

pub(crate) fn get(f: &FeatState) -> u32 {
    u32::from(f.lsiri) | u32::from(f.lsipi) << 16
}

impl FeatState {
    /// The LBA Status Information report interval.
    pub(crate) fn lsi_interval_ns(&self) -> u64 {
        u64::from(self.lsiri) * 100_000_000
    }
}

impl Ssd {
    /// Should the LBA Status Information alert be raised now?  (Records the time when it is.)
    #[allow(dead_code)] // not wired to its feature yet (docs/CLIPPY.md)
    pub(crate) fn lsi_alert_due(&self) -> bool {
        let now = crate::time::now_ns();
        let iv = self.nvme.features.borrow().lsi_interval_ns();
        let last = &self.nvme.lsi_last_alert;
        if iv != 0 && last.get().is_some_and(|t| now < t + iv) {
            return false;
        }
        last.set(Some(now));
        true
    }
}
