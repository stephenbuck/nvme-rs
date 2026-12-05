//! Stand-in for the compiled-out `tcg` feature (src/cmdset/tcg/opal.rs): Security Send / Receive are Invalid Opcode, no range is ever locked.
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::Sqe;

pub struct OpalState;

impl core::fmt::Debug for OpalState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("OpalState").finish_non_exhaustive()
    }
}
pub struct OpalPersist;

impl core::fmt::Debug for OpalPersist {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("OpalPersist").finish_non_exhaustive()
    }
}
impl Default for OpalState {
    fn default() -> Self {
        OpalState
    }
}

impl OpalState {
    pub fn new() -> Self {
        OpalState
    }
    pub fn persist(&self) -> OpalPersist {
        OpalPersist
    }
    pub fn restore(&self, _p: OpalPersist) {}
}
impl Ssd {
    pub(crate) async fn admin_security_send(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
    pub(crate) async fn admin_security_receive(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
    pub(crate) fn opal_stack_reset(&self) {}
    pub(crate) fn opal_ns_removed(&self, _nsid: u32) {}
    pub(crate) fn opal_read_denied(&self, _nsid: u32, _lba: u64, _n: u64) -> bool {
        false
    }
    pub(crate) fn opal_io_denied(&self, _sqe: &Sqe, _kind: Option<crate::ns::NsKind>) -> bool {
        false
    }
    pub(crate) fn opal_erase_denied(&self, _nsid: u32) -> bool {
        false
    }
}
