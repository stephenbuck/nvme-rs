//! Stand-in for the compiled-out `keepalive` feature (src/features/keepalive.rs): no timer.  Keep Alive is Invalid Opcode and
//! feature 0Fh (KATO) is unsupported; Identify reports KAS 0.
use crate::nvme::*;
use crate::system::Ssd;

/// FID 0Fh.
pub const FID_KATO: u8 = 0x0F;

#[derive(Default, Debug)]
pub struct KaState;

#[allow(dead_code)] // the callers are in features that may be off (fabrics, migration)
impl KaState {
    #[must_use]
    pub fn new() -> Self {
        KaState
    }
    pub(crate) fn expirations(&self) -> u32 {
        0
    }
    pub(crate) fn kato_ms(&self) -> u32 {
        0
    }
    pub(crate) fn set_kato(&self, _ms: u32) {}
    pub(crate) fn reset(&self) {}
}

impl Ssd {
    pub(crate) fn ka_poll(&self) {}
    pub(crate) fn ka_on_submit(&self, _opcode: u8) {}
    pub(crate) fn admin_keep_alive(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_OPCODE, 0)
    }
    pub(crate) fn admin_set_kato(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_FIELD, 0)
    }
    pub(crate) fn admin_get_kato(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_FIELD, 0)
    }
}
