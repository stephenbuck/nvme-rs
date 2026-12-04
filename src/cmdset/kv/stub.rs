use crate::nvme::*;
use crate::system::Ssd;
use crate::types::*;

/// No key-value command set in this build.
pub const KV_BACKEND: &str = "none (feature kv off)";

#[derive(Default, Debug)]
pub struct KvState;
#[derive(Debug)]
pub struct KvPersist;
impl KvState {
    pub fn new() -> Self {
        KvState
    }
    pub fn into_persist(self) -> KvPersist {
        KvPersist
    }
    pub fn restore(&self, _p: KvPersist) {}
}
impl Ssd {
    pub(crate) async fn kv_clear(&self) -> Result<(), NvmeStatus> {
        Ok(())
    }
    pub(crate) async fn kv_persist_cfg(&self) -> Result<(), NvmeStatus> {
        Ok(())
    }
    pub(crate) async fn kv_start(&self) -> Result<(), NvmeStatus> {
        Ok(())
    }
    pub(crate) async fn kv_stop(&self) {}
    pub(crate) async fn kv_mount_task(&self) -> core::convert::Infallible {
        core::future::pending().await
    }
    #[cfg_attr(not(feature = "encryption"), allow(dead_code))] // called only when the media keys are restored from NOR (feature `encryption`)
    pub(crate) fn kv_remount(&self) {}
    pub(crate) fn kv_identify_ns(&self, _b: &mut [u8]) {}
    pub(crate) fn kv_set_feature(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_FIELD, 0)
    }
    pub(crate) fn kv_get_feature(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::INVALID_FIELD, 0)
    }
    pub(crate) async fn kv_flush(&self) -> (Status, u64, u64) {
        (Status::Other(NvmeStatus::INVALID_NAMESPACE), 0, 0)
    }
    pub(crate) async fn do_kv(&self, _id: usize, _sqe: &Sqe) -> (Status, u64, u64) {
        (Status::InvalidField, 0, 0)
    }
}
