//! DMA helpers shared by the I/O command sets (NVM, KV, ZNS, computational storage, vendor): host buffer <-> a worker's staging buffer.

use crate::controller::fw::{fail, IoRes};
use crate::nvme::*;
use crate::dma_drv::{DMA_CH_D2H, DMA_CH_H2D};
use crate::system::Ssd;
use crate::types::*;

impl Ssd {
    /// Host buffer of `sqe` (`len` bytes) -> this worker's staging buffer.
    #[cfg_attr(not(any(feature = "kv", feature = "zns", feature = "vendor", feature = "cs")), allow(dead_code))]
    pub(crate) async fn dma_in(&self, id: usize, sqe: &Sqe, len: usize) -> Result<(), Status> {
        if len == 0 {
            return Ok(());
        }
        let pl = self.sqe_pages(sqe, len).await?;
        self.dma.transfer(DMA_CH_H2D, &pl.descs_in(0, len, self.buf_dev(id))).await.map_err(|_| Status::DmaError)
    }

    /// This worker's staging buffer (`len` bytes) -> host buffer of `sqe`.
    #[cfg_attr(not(any(feature = "kv", feature = "zns", feature = "vendor", feature = "cs")), allow(dead_code))]
    pub(crate) async fn dma_out(&self, id: usize, sqe: &Sqe, len: usize) -> Result<(), Status> {
        if len == 0 {
            return Ok(());
        }
        let pl = self.sqe_pages(sqe, len).await?;
        self.dma.transfer(DMA_CH_D2H, &pl.descs_out(0, len, self.buf_dev(id))).await.map_err(|_| Status::DmaError)
    }

    /// Entry point from the firmware worker for the commands of the extra namespaces: computational storage (Execute Program, SLM access),
    /// Key Value, Zoned Namespace.  A compiled-out set falls through to Invalid Namespace.
    pub(crate) async fn do_ext(&self, id: usize, sqe: &Sqe) -> IoRes {
        if self.nvme.version < NvmeVersion::V2_0 {
            return fail(NvmeStatus::INVALID_OPCODE);
        }
        match sqe.op {
            #[cfg(feature = "cs")]
            Op::MemRead | Op::MemWrite | Op::MemFill | Op::MemCopy if sqe.nsid == NSID_SLM => self.do_slm(id, sqe).await,
            Op::KvStore | Op::KvRetrieve | Op::KvDelete | Op::KvExist | Op::KvList if sqe.nsid == NSID_KV => self.do_kv(id, sqe).await,
            Op::Flush if sqe.nsid == NSID_KV => self.kv_flush().await,
            Op::Flush if sqe.nsid == NSID_SLM || sqe.nsid == NSID_COMPUTE => (Status::Success, 0, 0), // no effect (SLM 2.1.3, CP 2.2)
            Op::Read | Op::Write | Op::Flush | Op::Trim | Op::ZoneAppend | Op::ZoneSend | Op::ZoneRecv if sqe.nsid == NSID_ZNS => self.do_zns(id, sqe).await,
            _ => fail(NvmeStatus::INVALID_NAMESPACE),
        }
    }
}
