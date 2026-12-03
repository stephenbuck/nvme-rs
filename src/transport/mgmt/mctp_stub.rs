//! Stand-in for the compiled-out `mctp` feature (src/transport/mgmt/mctp.rs): the NVMe-MI admin tunnel is Invalid Opcode, no packets are handled.
use crate::nvme::*;
use crate::system::Ssd;

pub const OP_NVME_MI_SEND: u8 = 0x1D;
pub const OP_NVME_MI_RECEIVE: u8 = 0x1E;

#[derive(Default, Debug)]
pub struct MctpState;
impl MctpState {
    pub fn new() -> Self {
        MctpState
    }
}
impl Ssd {
    pub(crate) async fn admin_mi_send(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
    pub(crate) async fn admin_mi_receive(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
}
