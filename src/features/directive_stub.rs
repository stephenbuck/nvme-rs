//! Stand-in for the compiled-out `directives` feature (src/features/directive.rs): Directive Send / Receive are Invalid Opcode, and a
//! write carrying a directive type is Invalid Field (except FDP's data placement type, which FDP handles without directives).
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::{Op, Sqe};

pub const OP_DIRECTIVE_SEND: u8 = 0x19;
pub const OP_DIRECTIVE_RECEIVE: u8 = 0x1A;

#[derive(Default, Debug)]
pub struct DirShared;
impl DirShared {
    #[must_use]
    pub fn new() -> Self {
        DirShared
    }
}

#[derive(Debug)]
pub struct DirState;
impl DirState {
    pub fn new(_shared: alloc::rc::Rc<DirShared>) -> Self {
        DirState
    }
    pub(crate) fn reset(&self) {}
    pub(crate) fn forget_ns(&self, _nsid: u32) {}
}

impl Ssd {
    /// A write's directive type: none, or FDP's placement type when FDP accepts it.  `Err` = Invalid Field.
    pub(crate) fn stream_check(&self, sqe: &Sqe) -> Result<(), ()> {
        let dtype = (sqe.cdw[12] >> 20) & 0xF;
        if sqe.op != Op::Write || dtype == 0 {
            return Ok(());
        }
        #[cfg(feature = "fdp")]
        if dtype == crate::fdp::DT_PLACEMENT && self.fdp_dtype_ok(dtype) {
            return Ok(()); // placed by `fdp_place`
        }
        Err(())
    }
    pub(crate) async fn admin_directive_send(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
    pub(crate) async fn admin_directive_receive(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
}
