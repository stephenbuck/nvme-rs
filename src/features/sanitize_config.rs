//! 17h Sanitize Config (CDW11 bit 0 NDAS): a Sanitize (also with the command's own NDAS bit) erases the media but does not deallocate: the
//! blocks stay allocated (they read as zeros, DULBE and Get LBA Status still see them as written) until written, trimmed or formatted.
//! SANICAP NODMMAS says the media is modified.

use crate::admin::FeatState;
use crate::nvme::AdminCmd;
use crate::system::Ssd;

pub const FID_SANITIZE_CONFIG: u8 = 0x17;

/// SANICAP NODMMAS (bits 31:30): 2 = the media is modified when sanitize does not deallocate.
pub const SANICAP_NODMMAS_MODIFIED: u32 = 2 << 30;

pub(crate) fn set(f: &mut FeatState, cmd: &AdminCmd) -> bool {
    if cmd.cdw11 >> 1 != 0 {
        return false;
    }
    f.ndas = cmd.cdw11 & 1 != 0;
    true
}

pub(crate) fn get(f: &FeatState) -> u32 {
    u32::from(f.ndas)
}

impl Ssd {
    /// Sanitize with no deallocation: the Sanitize Config feature, or the command's NDAS bit (CDW10 bit 9).
    #[allow(dead_code)] // not wired to its feature yet (docs/CLIPPY.md)
    pub(crate) fn sanitize_no_dealloc(&self, cmd: &AdminCmd) -> bool {
        self.nvme.features.borrow().ndas || cmd.cdw10 >> 9 & 1 != 0
    }
}
