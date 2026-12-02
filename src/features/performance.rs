//! 1Ch Performance Characteristics (read only; CDW11 bits 7:0 attribute type, 0 only): 64 bytes in a data buffer, derived from this
//! drive's timing constants (see [`write_performance`]).

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;

pub const FID_PERFORMANCE: u8 = 0x1C;

pub const PERFORMANCE_LEN: usize = 64;

/// The 64 bytes of Performance Characteristics, attribute type 0, from this drive's timing constants: read / program / erase time
/// (microseconds), the bandwidth the NAND channels and the host link allow (MB/s), the page size, dies and channels.
pub fn write_performance(o: &mut [u8]) {
    let read_us = (T_READ_NS + ECC_DECODE_NS) / 1000;
    let chan_mbps = (NUM_CHANNELS as u64 * CHANNEL_MBPS as u64).min(HOST_LINK_MBPS as u64);
    // programs run on every die in parallel; the channel moves one page per PAGE_SIZE / CHANNEL_MBPS
    let prog_mbps = (NUM_DIES as u64 * PAGE_SIZE as u64 * 1000).checked_div(T_PROG_NS).unwrap_or(u64::MAX).min(chan_mbps); // bytes per ns * 1000 = MB/s
    let read_mbps = (NUM_DIES as u64 * PAGE_SIZE as u64 * 1000).checked_div(T_READ_NS + ECC_DECODE_NS).unwrap_or(u64::MAX).min(chan_mbps);
    put_u32(o, 0, 1); // structure version
    put_u32(o, 4, read_us as u32);
    put_u32(o, 8, (T_PROG_NS / 1000) as u32);
    put_u32(o, 12, (T_ERASE_NS / 1000) as u32);
    put_u32(o, 16, read_mbps as u32);
    put_u32(o, 20, prog_mbps as u32);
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
