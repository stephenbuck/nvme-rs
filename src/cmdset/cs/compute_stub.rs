//! Stand-in for the compiled-out `cs` feature (src/cmdset/cs/compute.rs): NSID 2 / 3 do not exist, the program commands are Invalid Opcode.
use crate::nvme::*;
use crate::system::Ssd;

pub fn write_cs_identify_controller(_out: &mut [u8]) {}
pub fn write_cp_identify_namespace(_out: &mut [u8]) {}
impl Ssd {
    pub(crate) async fn cp_admin_load(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
    pub(crate) fn cp_admin_activation(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
    pub(crate) async fn cp_admin_mrs(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
    pub(crate) fn cs_namespace_reset(&self, _nsid: u32) {}
    pub(crate) fn cs_log_into(&self, _lid: u8, _cmd: &AdminCmd, _out: &mut [u8]) -> Result<usize, NvmeStatus> {
        Err(NvmeStatus::INVALID_LOG_PAGE)
    }
}
