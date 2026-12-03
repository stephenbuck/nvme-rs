//! 1Ch Performance Characteristics (read only; CDW11 bits 7:0 attribute type, 0 only): 64 bytes in a data buffer (see
//! [`write_performance`]).

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;

pub const FID_PERFORMANCE: u8 = 0x1C;

pub const PERFORMANCE_LEN: usize = 64;

/// The 64 bytes of Performance Characteristics, attribute type 0: read / program / erase time (microseconds) and the read / program
/// bandwidth (MB/s) are 0, since the emulator models no media timing; then the page size, dies, channels and the nominal host link (MB/s).
pub fn write_performance(o: &mut [u8]) {
    put_u32(o, 0, 1); // structure version
    // bytes 4..24: read, program and erase time, read and program bandwidth: not modelled (0)
    put_u32(o, 24, PAGE_SIZE as u32);
    put_u32(o, 28, NUM_DIES as u32);
    put_u32(o, 32, NUM_CHANNELS as u32);
    put_u32(o, 36, HOST_LINK_MBPS);
}

impl Ssd {
    /// Get Features 1Ch: the structure into the host's buffer.
    pub(crate) async fn get_performance(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw11 & 0xFF != 0 {
            return (NvmeStatus::INVALID_FIELD, 0); // attribute type 0 only
        }
        let mut p = [0u8; PERFORMANCE_LEN];
        write_performance(&mut p);
        match self.admin_data_out(cmd.prp1, cmd.prp2, &p).await {
            Ok(()) => (NvmeStatus::SUCCESS, 0),
            Err(s) => (s, 0),
        }
    }

    #[cfg(feature = "host")]
    pub async fn get_performance_characteristics(&self) -> Result<[u8; PERFORMANCE_LEN], NvmeStatus> {
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_PERFORMANCE, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(crate::util::bytes::get_array(&self.host_copy_out(buf, PERFORMANCE_LEN), 0))
    }
}
