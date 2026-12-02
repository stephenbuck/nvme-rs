//! 11h NOP Power State Config (CDW11 bit 0 NOPPME): background work (wear levelling, refresh, non-urgent GC) does not run while the
//! controller is in a power state with the NOPS bit (power states 2 and 3), unless the permissive mode is on.  GC that the free-block pool
//! needs still runs.  The deterministic window of Predictable Latency Mode ([`super::plm`]) holds the same work.

use crate::admin::FeatState;
use crate::nvme::AdminCmd;
use crate::system::Ssd;

pub const FID_NOP_POWER_STATE: u8 = 0x11;

/// Polling time while background work is held.
const HOLD_POLL_NS: u64 = 1_000_000;

pub(crate) fn set(f: &mut FeatState, cmd: &AdminCmd) -> bool {
    if cmd.cdw11 >> 1 != 0 {
        return false;
    }
    f.noppme = cmd.cdw11 & 1 != 0;
    true
}

pub(crate) fn get(f: &FeatState) -> u32 {
    u32::from(f.noppme)
}

impl Ssd {
    /// Is non-urgent background work held right now (deterministic window, or a NOPS power state without the permissive mode)?
    pub(crate) fn bg_deferred(&self) -> bool {
        let f = self.nvme.features.borrow();
        if f.plm_window() == super::plm::WINDOW_DETERMINISTIC {
            return true;
        }
        let ps = self.power_state_now() as usize;
        !f.noppme && crate::power::POWER_STATES.get(ps).is_some_and(|d| d.nops)
    }

    /// Time the background task waits before it looks again while its work is held.
    pub(crate) const fn bg_hold_poll_ns() -> u64 {
        HOLD_POLL_NS
    }
}
