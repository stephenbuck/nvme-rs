//! 19h I/O Command Set Profile (CDW11 bits 8:0 combination index): an index into the I/O command set combinations this build reports
//! (`idlists.rs`); one it does not have is Invalid Field.  Namespaces of a command set outside the chosen combination are not attached
//! (NVMe 2.0 and later).

use crate::admin::FeatState;
use crate::nvme::AdminCmd;
use crate::system::Ssd;

pub const FID_IOCS_PROFILE: u8 = 0x19;

pub(crate) fn set(f: &mut FeatState, cmd: &AdminCmd) -> bool {
    let v = cmd.cdw11;
    if v >> 9 != 0 || v as usize >= crate::idlists::combinations().1 {
        return false; // a combination index this build has
    }
    f.iocs_index = v as u16;
    true
}

pub(crate) fn get(f: &FeatState) -> u32 {
    u32::from(f.iocs_index)
}

impl Ssd {
    /// Is command set `csi` part of the I/O command set combination chosen with FID 19h?
    pub(crate) fn iocs_enabled(&self, csi: u8) -> bool {
        let (v, n) = crate::idlists::combinations();
        let k = (self.nvme.features.borrow().iocs_index as usize).min(n - 1);
        v[k] >> csi & 1 != 0
    }
}
