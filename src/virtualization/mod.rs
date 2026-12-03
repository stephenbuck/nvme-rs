//! Virtual functions and live migration.

#[cfg(feature = "virt")]
pub mod virt;
#[cfg(not(feature = "virt"))]
pub mod virt {
    //! Stand-in for the compiled-out `virt` feature (src/virtualization/virt.rs): no secondary controllers, Virtualization Management and
    //! Cross-Controller Reset are Invalid Opcode.
    use crate::nvme::*;
    use crate::system::Ssd;
    use core::convert::Infallible;

    #[derive(Default, Debug)]
    pub struct VirtState;
    impl VirtState {
        pub fn new() -> Self {
            VirtState
        }
    }
    impl Ssd {
        pub(crate) fn virt_primary_caps_page(&self, _b: &mut [u8]) {}
        pub(crate) fn virt_secondary_list_page(&self, _start: u16, _b: &mut [u8]) {}
        pub(crate) fn admin_virt_mgmt(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
            (NvmeStatus::INVALID_OPCODE, 0)
        }
        pub(crate) fn admin_cross_reset(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
            (NvmeStatus::INVALID_OPCODE, 0)
        }
        /// Parks forever (the firmware task set has the same shape with or without the feature).
        pub(crate) async fn vf_task(&self) -> Infallible {
            core::future::pending().await
        }
    }
}
#[cfg(feature = "virt")]
pub mod sriov;
#[cfg(not(feature = "virt"))]
pub mod sriov {
    //! Stand-in for the compiled-out `virt` feature: the SR-IOV capability does not exist.
    use crate::system::Ssd;

    #[derive(Default, Debug)]
    pub struct SrIovState;
    impl SrIovState {
        pub fn new() -> Self {
            SrIovState
        }
    }
    impl Ssd {
        #[cfg(feature = "pcie")]
        pub(crate) fn pci_ext_read(&self, _off: u16) -> u32 {
            0
        }
        #[cfg(feature = "pcie")]
        pub(crate) fn pci_ext_write(&self, _off: u16, _v: u32) {}
    }
}
#[cfg(feature = "migration")]
pub mod migrate;
#[cfg(not(feature = "migration"))]
pub mod migrate {
    //! Stand-in for the compiled-out `migration` feature (src/virtualization/migrate.rs): no dirty tracking, no suspend; the Track and
    //! Migration commands are Invalid Opcode.
    use crate::nvme::*;
    use crate::system::Ssd;

    #[derive(Default, Debug)]
    pub struct MigState;
    impl MigState {
        pub fn new() -> Self {
            MigState
        }
        pub(crate) fn suspended(&self) -> bool {
            false
        }
        pub(crate) fn tracking(&self) -> bool {
            false
        }
        pub(crate) fn reset(&self) {}
        pub(crate) fn log(&self, _nsid: u32, _lba: u64, _n: u64) {}
    }
    impl Ssd {
        pub(crate) async fn admin_migration_send(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
            (NvmeStatus::INVALID_OPCODE, 0)
        }
        pub(crate) async fn admin_migration_receive(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
            (NvmeStatus::INVALID_OPCODE, 0)
        }
        pub(crate) fn admin_track_send(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
            (NvmeStatus::INVALID_OPCODE, 0)
        }
        pub(crate) async fn admin_track_receive(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
            (NvmeStatus::INVALID_OPCODE, 0)
        }
        pub(crate) fn migrate_mark_full(&self) {}
    }
}
