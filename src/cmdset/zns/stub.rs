//! Stand-in for the compiled-out `zns` feature (src/cmdset/zns/real.rs): there is no zoned namespace, the zone commands are Invalid Namespace.
use crate::system::Ssd;
use crate::types::*;

#[derive(Default, Debug)]
pub struct ZnsState;
#[derive(Debug)]
pub struct ZnsPersist;
/// Blocks of the zoned namespace (none without the feature).
pub const NSZE_BLOCKS: u64 = 0;

impl ZnsState {
    pub fn new() -> Self {
        ZnsState
    }
    pub fn into_persist(self) -> ZnsPersist {
        ZnsPersist
    }
    pub fn restore(&self, _p: ZnsPersist) {}
    pub(crate) fn zcl_any(&self, _ix: usize) -> bool {
        false
    }
    pub(crate) fn zcl_clear(&self, _ix: usize) {}
    pub(crate) fn zcl_into(&self, _ix: usize, _out: &mut [u8]) -> usize {
        0
    }
}
pub fn write_zns_identify_controller(_out: &mut [u8]) {}
pub fn write_zns_identify_namespace(_out: &mut [u8]) {}
impl Ssd {
    pub(crate) async fn zns_clear(&self) -> Result<(), crate::nvme::NvmeStatus> {
        Ok(())
    }
    pub(crate) async fn zns_mount_task(&self) -> core::convert::Infallible {
        core::future::pending().await
    }
    #[cfg_attr(not(feature = "encryption"), allow(dead_code))] // called only when the media keys are restored from NOR (feature `encryption`)
    pub(crate) fn zns_remount(&self) {}
    pub(crate) fn zns_identify_ns(&self, _b: &mut [u8]) {}
    pub(crate) async fn do_zns(&self, _id: usize, _sqe: &Sqe) -> (Status, u64, u64) {
        (Status::Other(crate::nvme::NvmeStatus::INVALID_NAMESPACE), 0, 0)
    }
}
