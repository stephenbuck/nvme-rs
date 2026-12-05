//! Convenience commands built on `execute*`: NVM command set wrappers, namespace variants, fused compare-and-write.

#[cfg(feature = "host")]
use crate::config::*;
use crate::time::sleep_ns;
use crate::types::*;
use crate::system::Ssd;

impl Ssd {
    #[cfg(feature = "host")]
    pub async fn read(&self, lba: u64, n: u32, addr: u64) -> Status {
        self.execute(Op::Read, lba, n, addr).await.status
    }
    #[cfg(feature = "host")]
    pub async fn write(&self, lba: u64, n: u32, addr: u64) -> Status {
        self.execute(Op::Write, lba, n, addr).await.status
    }
    #[cfg(feature = "host")]
    /// Write carrying directive type `dtype` (CDW12 bits 23:20) and specific value `dspec` (CDW13 bits 31:16).
    pub async fn write_dtype(&self, nsid: u32, lba: u64, n: u32, addr: u64, dtype: u8, dspec: u16) -> Status {
        let mut cdw = [0u32; 16];
        cdw[12] = (u32::from(dtype) & 0xF) << 20;
        cdw[13] = u32::from(dspec) << 16;
        loop {
            match self.submit_raw(1, Op::Write, nsid, lba, n, addr, cdw) {
                Ok(t) => return self.wait(t).await.status,
                Err(crate::types::HostError::QueueFull) => crate::time::sleep_ns(1000).await,
                Err(_) => return Status::InvalidField,
            }
        }
    }

    #[cfg(feature = "host")]
    pub async fn flush(&self) -> Status {
        self.execute(Op::Flush, 0, 0, 0).await.status
    }
    #[cfg(feature = "host")]
    pub async fn trim(&self, lba: u64, n: u32) -> Status {
        self.execute(Op::Trim, lba, n, 0).await.status
    }

    /// NVM command to namespace `nsid` (queue pair 1), waiting for the completion.
    pub async fn execute_ns(&self, op: Op, nsid: u32, lba: u64, nblocks: u32, host_addr: u64) -> Status {
        loop {
            match self.submit_raw(1, op, nsid, lba, nblocks, host_addr, [0; 16]) {
                Ok(t) => return self.wait(t).await.status,
                Err(HostError::QueueFull) => sleep_ns(1000).await,
                Err(_) => return Status::InvalidField,
            }
        }
    }
    /// NVM command with command dwords (CDW10-15 at index 10-15), on queue pair 1.
    pub async fn execute_nvm(&self, op: Op, nsid: u32, lba: u64, nblocks: u32, host_addr: u64, cdw: [u32; 16]) -> Status {
        self.execute_nvm_on(1, op, nsid, lba, nblocks, host_addr, cdw).await
    }
    /// [`Ssd::execute_nvm`] on queue pair `qid`.
    #[allow(clippy::too_many_arguments)] // one per command field, as `submit_raw`
    pub async fn execute_nvm_on(&self, qid: u16, op: Op, nsid: u32, lba: u64, nblocks: u32, host_addr: u64, cdw: [u32; 16]) -> Status {
        loop {
            match self.submit_raw(qid, op, nsid, lba, nblocks, host_addr, cdw) {
                Ok(t) => return self.wait(t).await.status,
                Err(HostError::QueueFull) => sleep_ns(1000).await,
                Err(_) => return Status::InvalidField,
            }
        }
    }
    #[cfg_attr(not(feature = "host"), allow(dead_code))]
    pub(super) async fn execute_cdw(&self, op: Op, lba: u64, nblocks: u32, host_addr: u64, cdw: [u32; 16]) -> Status {
        self.execute_nvm(op, crate::nvme::NSID, lba, nblocks, host_addr, cdw).await
    }
    #[cfg(feature = "host")]
    /// Compare (05h): the data at `addr` against the media.
    pub async fn compare(&self, lba: u64, n: u32, addr: u64) -> Status {
        self.execute_cdw(Op::Compare, lba, n, addr, [0; 16]).await
    }
    #[cfg(feature = "host")]
    /// Verify (0Ch): read the media without transferring data.
    pub async fn verify(&self, lba: u64, n: u32) -> Status {
        self.execute_cdw(Op::Verify, lba, n, 0, [0; 16]).await
    }
    #[cfg(feature = "host")]
    /// Write Zeroes (08h); `deallocate` sets DEAC.
    pub async fn write_zeroes(&self, lba: u64, n: u32, deallocate: bool) -> Status {
        let mut c = [0u32; 16];
        c[12] = if deallocate { crate::nvmcmd::WZ_DEAC } else { 0 };
        self.execute_cdw(Op::WriteZeroes, lba, n, 0, c).await
    }
    #[cfg(feature = "host")]
    /// Write Uncorrectable (04h).
    pub async fn write_uncorrectable(&self, lba: u64, n: u32) -> Status {
        self.execute_cdw(Op::WriteUncorrectable, lba, n, 0, [0; 16]).await
    }
    #[cfg(feature = "host")]
    /// Copy (19h): `ranges` are (start LBA, block count) sources; the descriptors are built at `desc_addr`
    /// (host memory, 32 bytes per range).  Destination is `dest`.
    pub async fn copy(&self, dest: u64, ranges: &[(u64, u32)], desc_addr: u64) -> Status {
        use crate::nvmcmd::COPY_DESC_BYTES;
        let mut d = alloc::vec![0u8; ranges.len().max(1) * COPY_DESC_BYTES];
        for ((s, n), b) in ranges.iter().zip(d.chunks_mut(COPY_DESC_BYTES)) {
            b[8..16].copy_from_slice(&s.to_le_bytes());
            b[16..18].copy_from_slice(&((n.saturating_sub(1)) as u16).to_le_bytes());
        }
        self.host_copy_in(desc_addr, &d);
        let mut c = [0u32; 16];
        c[12] = ranges.len().saturating_sub(1) as u32 & 0xFF;
        self.execute_cdw(Op::Copy, dest, 0, desc_addr, c).await
    }
    #[cfg(feature = "host")]
    /// Cross-namespace Copy (19h, descriptor format 2, NVMe 2.1) into namespace `nsid` at `dest`: `ranges` are (source NSID, start LBA,
    /// block count); the 32-byte descriptors are built at `desc_addr`.
    pub async fn copy_across(&self, nsid: u32, dest: u64, ranges: &[(u32, u64, u32)], desc_addr: u64) -> Status {
        self.copy_across_on(1, nsid, dest, ranges, desc_addr).await
    }
    #[cfg(feature = "host")]
    /// [`Ssd::copy_across`] on queue pair `qid` (the host bound to that queue, for reservations).
    pub async fn copy_across_on(&self, qid: u16, nsid: u32, dest: u64, ranges: &[(u32, u64, u32)], desc_addr: u64) -> Status {
        use crate::nvmcmd::COPY_DESC_BYTES;
        let mut d = alloc::vec![0u8; ranges.len().max(1) * COPY_DESC_BYTES];
        for ((sn, s, n), b) in ranges.iter().zip(d.chunks_mut(COPY_DESC_BYTES)) {
            b[0..4].copy_from_slice(&sn.to_le_bytes());
            b[8..16].copy_from_slice(&s.to_le_bytes());
            b[16..18].copy_from_slice(&((n.saturating_sub(1)) as u16).to_le_bytes());
        }
        self.host_copy_in(desc_addr, &d);
        let mut c = [0u32; 16];
        c[12] = ranges.len().saturating_sub(1) as u32 & 0xFF | crate::nvmcmd::COPY_FMT_CROSS_NS << 8;
        self.execute_nvm_on(qid, Op::Copy, nsid, dest, 0, desc_addr, c).await
    }
    #[cfg(feature = "host")]
    /// Dataset Management (09h) on namespace `nsid`: `ranges` are (start LBA, block count); the 16-byte range entries are built at
    /// `range_addr` (host memory, 16 bytes per range, at most 256).  `deallocate` sets AD (Trim).  One command, one completion.
    pub async fn dataset_mgmt(&self, nsid: u32, ranges: &[(u64, u32)], deallocate: bool, range_addr: u64) -> Status {
        if ranges.is_empty() || ranges.len() > 256 {
            return Status::InvalidField;
        }
        use crate::nvmcmd::{DsmRange, DSM_RANGE_BYTES};
        let mut d = alloc::vec![0u8; ranges.len() * DSM_RANGE_BYTES];
        for ((s, n), b) in ranges.iter().zip(d.chunks_mut(DSM_RANGE_BYTES)) {
            b.copy_from_slice(&DsmRange { attrs: 0, nlb: *n, slba: *s }.to_le_bytes());
        }
        self.host_copy_in(range_addr, &d);
        let mut c = [0u32; 16];
        c[10] = ranges.len() as u32 - 1;
        c[11] = if deallocate { crate::nvmcmd::DSM_AD } else { 0 };
        self.execute_nvm(Op::Dsm, nsid, 0, 0, range_addr, c).await
    }
    /// Submit one half of a fused pair: `fuse` 1 = first, 2 = second (CDW0 bits 9:8).  The halves must be submitted back
    /// to back on the same queue; [`Ssd::compare_and_write`] does that.
    #[allow(clippy::too_many_arguments)] // the arguments are the fields of the wire format / command
    pub fn submit_fused_half(&self, fuse: u8, qid: u16, op: Op, nsid: u32, lba: u64, nblocks: u32, host_addr: u64) -> Result<Ticket, HostError> {
        self.host.next_fuse.set(fuse);
        let r = self.submit_raw(qid, op, nsid, lba, nblocks, host_addr, [0; 16]);
        self.host.next_fuse.set(0);
        r
    }

    #[cfg(feature = "host")]
    /// Fused Compare and Write on queue pair 1: the Compare of `n` blocks at `lba` against the data at `cmp_addr`, then,
    /// only if it matches, the Write of the data at `write_addr`, with no other write in between.  Returns the Compare's
    /// and the Write's status.
    pub async fn compare_and_write(&self, nsid: u32, lba: u64, n: u32, cmp_addr: u64, write_addr: u64) -> (Status, Status) {
        loop {
            // both halves need a free queue slot and command id, or neither is submitted
            let room = {
                let sqs = self.nvme.sqs.borrow();
                let q = sqs[1];
                q.exists && (q.outstanding as usize + 2) < q.size as usize && self.host.outstanding.get() + 2 < QUEUE_DEPTH
            };
            if !room {
                sleep_ns(1000).await;
                continue;
            }
            let a = self.submit_fused_half(1, 1, Op::Compare, nsid, lba, n, cmp_addr);
            let b = self.submit_fused_half(2, 1, Op::Write, nsid, lba, n, write_addr);
            return match (a, b) {
                (Ok(a), Ok(b)) => {
                    let (ca, cb) = (self.wait(a).await, self.wait(b).await);
                    (ca.status, cb.status)
                }
                (Ok(a), Err(_)) => (self.wait(a).await.status, Status::InvalidField),
                (Err(_), _) => (Status::InvalidField, Status::InvalidField),
            };
        }
    }

    #[cfg(feature = "host")]
    pub async fn read_ns(&self, nsid: u32, lba: u64, n: u32, addr: u64) -> Status {
        self.execute_ns(Op::Read, nsid, lba, n, addr).await
    }
    #[cfg(feature = "host")]
    pub async fn write_ns(&self, nsid: u32, lba: u64, n: u32, addr: u64) -> Status {
        self.execute_ns(Op::Write, nsid, lba, n, addr).await
    }
    #[cfg(feature = "host")]
    pub async fn trim_ns(&self, nsid: u32, lba: u64, n: u32) -> Status {
        self.execute_ns(Op::Trim, nsid, lba, n, 0).await
    }
    #[cfg(feature = "host")]
    pub async fn flush_ns(&self, nsid: u32) -> Status {
        self.execute_ns(Op::Flush, nsid, 0, 0, 0).await
    }
}
