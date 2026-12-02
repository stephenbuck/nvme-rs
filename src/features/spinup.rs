//! 1Ah Spinup Control (CDW11 bit 0 SUC): stored and shown in the Rotational Media Information log (byte 4); flash has no spindle to control.

use crate::admin::FeatState;
use crate::nvme::AdminCmd;

pub const FID_SPINUP_CONTROL: u8 = 0x1A;

pub(crate) fn set(f: &mut FeatState, cmd: &AdminCmd) -> bool {
    if cmd.cdw11 >> 1 != 0 {
        return false;
    }
    f.spinup = cmd.cdw11 & 1 != 0;
    true
}

pub(crate) fn get(f: &FeatState) -> u32 {
    u32::from(f.spinup)
}
