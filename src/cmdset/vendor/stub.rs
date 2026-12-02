//! Stand-in for the compiled-out `vendor` feature (src/cmdset/vendor/real.rs): the vendor ranges are Invalid Opcode / Invalid Field /
//! Invalid Log Page, nothing can be registered.
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::*;

pub const VENDOR_ADMIN_MIN: u8 = 0xC0;
pub const VENDOR_IO_MIN: u8 = 0x80;
pub const VENDOR_LOG_MIN: u8 = 0xC0;
pub const VENDOR_FEATURE_MIN: u8 = 0xC0;

impl Ssd {
    pub(crate) async fn vendor_admin(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
    pub(crate) async fn do_vendor_io(&self, _id: usize, _sqe: &Sqe) -> (Status, u64, u64) {
        (Status::Other(NvmeStatus::INVALID_OPCODE), 0, 0)
    }
    pub(crate) fn vendor_log_into(&self, _lid: u8, _o: &mut [u8]) -> Option<usize> {
        None
    }
    pub(crate) fn vendor_set_feature(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_FIELD, 0)
    }
    pub(crate) fn vendor_get_feature(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_FIELD, 0)
    }
    pub(crate) fn vendor_overlay_effects(&self, _page: &mut [u8], _csi: u8) {}
    pub(crate) fn vendor_overlay_lids(&self, _page: &mut [u8]) {}
    pub(crate) fn vendor_overlay_features(&self, _page: &mut [u8]) {}
    pub(crate) fn vendor_reset_features(&self) {}
}
