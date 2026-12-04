//! Scatter Gather Lists (feature `sgl`): SGL1 data pointers for I/O commands, next to PRPs.
//!
//! A 16-byte descriptor is `address u64, length u32, reserved[3], identifier u8` (type in 7:4, subtype in 3:0).
//! Types handled: 0 Data Block, 2 Segment, 3 Last Segment.  Bit Bucket (1) and Keyed Data Block (4) are
//! rejected as SGL Descriptor Type Invalid; Transport Data Block (5) is handled by the TCP transport itself.
//! Layouts and status codes are from memory of the spec and unverified.
//!
//! The first descriptor (SGL1) lives in the submission entry, so it costs no fetch: the model carries it in
//! `Sqe::host_addr` (address) and `Sqe::prp2` (length in bits 31:0, identifier in bits 63:56) with `Sqe::sgl` set.
//! Segments are fetched through the PRP page pool like PRP lists (one pool page = up to 256 descriptors).
//!
//! Rules: a Segment descriptor points at `length / 16` descriptors; the last descriptor of a Segment may be
//! another Segment or a Last Segment, every other one must be a Data Block; a Last Segment holds Data Blocks
//! only.  The Data Blocks must add up to at least the transfer length (extra length is ignored, as the
//! controller advertises in SGLS bit 18); fewer bytes is Data SGL Length Invalid.  Zero length Data Blocks are skipped.

use core::cell::Cell;

use crate::config::*;
use crate::dma_drv::DMA_CH_H2D;
use crate::dma_hw::{DescChain, DescStatus, DmaDesc};
use crate::nvme::NvmeStatus;
use crate::prp::{PageList, PoolPage};
use crate::system::Ssd;
#[cfg(feature = "host")]
use crate::time::sleep_ns;
use crate::util::bytes::{get_u32, get_u64};
#[cfg_attr(not(feature = "host"), allow(unused_imports))]
use crate::types::*;

pub const SGL_DESC_SIZE: usize = 16;
pub const SGL_DATA_BLOCK: u8 = 0;
pub const SGL_BIT_BUCKET: u8 = 1;
pub const SGL_SEGMENT: u8 = 2;
pub const SGL_LAST_SEGMENT: u8 = 3;
pub const SGL_KEYED_DATA_BLOCK: u8 = 4;
pub const SGL_TRANSPORT_DATA_BLOCK: u8 = 5;
/// Most segment hops one command may take.
pub const SGL_MAX_SEGMENTS: usize = 64;
/// Descriptors one segment fetch can hold (one pool page).
pub const SGL_SEG_MAX_DESCS: usize = PAGE_SIZE / SGL_DESC_SIZE;
/// SGLS (Identify Controller bytes 536..540): bits 1:0 = 1 SGLs supported (dword aligned),
/// bit 18 SGL length may exceed the data length, bit 20 address field of Data Block may be an offset.
pub const SGLS_VALUE: u32 = 1 | 1 << 18;

/// One SGL descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SglDesc {
    pub addr: u64,
    pub len: u32,
    /// Type (7:4) and subtype (3:0).
    pub id: u8,
}

impl SglDesc {
    #[must_use]
    pub fn data_block(addr: u64, len: u32) -> Self {
        SglDesc { addr, len, id: SGL_DATA_BLOCK << 4 }
    }
    #[must_use]
    pub fn segment(addr: u64, ndesc: u32) -> Self {
        SglDesc { addr, len: ndesc * SGL_DESC_SIZE as u32, id: SGL_SEGMENT << 4 }
    }
    #[must_use]
    pub fn last_segment(addr: u64, ndesc: u32) -> Self {
        SglDesc { addr, len: ndesc * SGL_DESC_SIZE as u32, id: SGL_LAST_SEGMENT << 4 }
    }
    #[must_use]
    pub fn bit_bucket(len: u32) -> Self {
        SglDesc { addr: 0, len, id: SGL_BIT_BUCKET << 4 }
    }
    #[must_use]
    pub fn kind(&self) -> u8 {
        self.id >> 4
    }
    #[must_use]
    pub fn to_bytes(&self) -> [u8; SGL_DESC_SIZE] {
        let mut b = [0u8; SGL_DESC_SIZE];
        b[0..8].copy_from_slice(&self.addr.to_le_bytes());
        b[8..12].copy_from_slice(&self.len.to_le_bytes());
        b[15] = self.id;
        b
    }
    #[must_use]
    pub fn from_bytes(b: &[u8]) -> Self {
        SglDesc { addr: get_u64(b, 0), len: get_u32(b, 8), id: b[15] }
    }
    #[cfg_attr(not(feature = "host"), allow(dead_code))]
    /// The (host_addr, prp2) pair that carries this descriptor in an `Sqe`.
    pub(crate) fn pack(&self) -> (u64, u64) {
        (self.addr, u64::from(self.len) | u64::from(self.id) << 56)
    }
    pub(crate) fn unpack(host_addr: u64, word: u64) -> Self {
        SglDesc { addr: host_addr, len: word as u32, id: (word >> 56) as u8 }
    }
}

/// Counters of the SGL engine.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SglStats {
    pub walks: u64,
    pub errors: u64,
    /// Segments fetched from the host.
    pub segment_fetches: u64,
    /// Descriptors decoded.
    pub descriptors: u64,
}

#[derive(Default, Debug)]
pub struct SglState {
    stats: Cell<SglStats>,
}

impl SglState {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    fn bump(&self, f: impl FnOnce(&mut SglStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }
}

impl Ssd {
    /// Resolve SGL1 into the page list of a `len` byte transfer.
    pub(crate) async fn sgl_resolve(&self, d1: SglDesc, len: usize) -> Result<PageList, NvmeStatus> {
        self.nvme.sgl.bump(|s| s.walks += 1);
        let r = self.sgl_walk(d1, len).await;
        if r.is_err() {
            self.nvme.sgl.bump(|s| s.errors += 1);
        }
        r
    }

    async fn sgl_walk(&self, d1: SglDesc, len: usize) -> Result<PageList, NvmeStatus> {
        let mut out = PageList::new();
        if len == 0 {
            return Ok(out);
        }
        let cur = d1;
        let mut hops = 0;
        self.nvme.sgl.bump(|s| s.descriptors += 1);
        match cur.kind() {
            SGL_DATA_BLOCK => {
                if cur.id & 0xF != 0 {
                    return Err(NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID); // offset subtype is a fabrics thing
                }
                let n = (cur.len as usize).min(len - out.len());
                if n == 0 && out.len() < len {
                    return Err(NvmeStatus::SGL_DATA_LENGTH_INVALID);
                }
                if n != 0 && cur.addr == 0 {
                    return Err(NvmeStatus::INVALID_FIELD);
                }
                out.push(cur.addr, n);
                return if out.len() == len { Ok(out) } else { Err(NvmeStatus::SGL_DATA_LENGTH_INVALID) };
            }
            SGL_SEGMENT | SGL_LAST_SEGMENT => {}
            _ => return Err(NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID),
        }
        // walk segments
        let mut seg = cur;
        loop {
            hops += 1;
            if hops > SGL_MAX_SEGMENTS {
                return Err(NvmeStatus::SGL_DESCRIPTOR_COUNT_INVALID);
            }
            if seg.len == 0 || !(seg.len as usize).is_multiple_of(SGL_DESC_SIZE) || seg.addr == 0 || seg.addr & 3 != 0 {
                return Err(NvmeStatus::SGL_SEGMENT_DESCRIPTOR_INVALID);
            }
            let n = seg.len as usize / SGL_DESC_SIZE;
            if n > SGL_SEG_MAX_DESCS {
                return Err(NvmeStatus::SGL_DESCRIPTOR_COUNT_INVALID);
            }
            // The segment is fetched into a pool page and decoded in place, one descriptor at a time.
            let page = self.sgl_fetch_segment(seg.addr, n).await?;
            let is_last = seg.kind() == SGL_LAST_SEGMENT;
            let mut next: Option<SglDesc> = None;
            // One borrow of device memory for the whole segment.
            let mem = self.mem.borrow();
            let raw = &mem.dev[page.dev_off()..page.dev_off() + n * SGL_DESC_SIZE];
            for (i, rd) in raw.as_chunks::<SGL_DESC_SIZE>().0.iter().enumerate() {
                let d = &SglDesc::from_bytes(rd);
                match d.kind() {
                    SGL_DATA_BLOCK => {
                        if d.id & 0xF != 0 {
                            return Err(NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID);
                        }
                        let take = (d.len as usize).min(len - out.len());
                        if take != 0 && d.addr == 0 {
                            return Err(NvmeStatus::INVALID_FIELD);
                        }
                        out.push(d.addr, take);
                        if out.overflowed() {
                            return Err(NvmeStatus::SGL_DESCRIPTOR_COUNT_INVALID); // more pieces than one command may have
                        }
                    }
                    SGL_SEGMENT | SGL_LAST_SEGMENT if i == n - 1 && !is_last => next = Some(*d),
                    SGL_SEGMENT | SGL_LAST_SEGMENT => return Err(NvmeStatus::SGL_SEGMENT_DESCRIPTOR_INVALID),
                    _ => return Err(NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID),
                }
                if out.len() == len {
                    return Ok(out);
                }
            }
            drop(mem);
            match next {
                Some(d) => seg = d,
                None => return Err(NvmeStatus::SGL_DATA_LENGTH_INVALID),
            }
        }
    }

    /// DMA `n` descriptors at host address `addr` into a pool page; the caller decodes them in place and drops the page.
    async fn sgl_fetch_segment(&self, addr: u64, n: usize) -> Result<PoolPage<'_>, NvmeStatus> {
        let page = self.prp.acquire().await;
        let bytes = n * SGL_DESC_SIZE;
        let d = DmaDesc { src: addr, dst: page.dev_addr(), len: bytes as u32, status: DescStatus::Pending };
        self.dma.transfer(DMA_CH_H2D, &DescChain::one(d)).await.map_err(|_| NvmeStatus::DATA_TRANSFER_ERROR)?;
        self.nvme.sgl.bump(|s| s.segment_fetches += 1);
        Ok(page)
    }

    /// SGL engine counters.
    pub fn sgl_stats(&self) -> SglStats {
        self.nvme.sgl.stats.get()
    }

    /// Build SGL1 for `parts` (host address, length) with at most `per_seg` descriptors in each segment
    /// (at least 2: a chain link needs room next to a data block).  Segments are written to host memory.
    pub fn sgl_build(&self, parts: &[(u64, u32)], per_seg: usize) -> SglDesc {
        assert!((2..=SGL_SEG_MAX_DESCS).contains(&per_seg) && !parts.is_empty());
        if parts.len() == 1 {
            return SglDesc::data_block(parts[0].0, parts[0].1);
        }
        // Chunk i holds parts[i*(per_seg-1)..] (per_seg-1 of them, plus a link, unless it is the last chunk).
        let step = per_seg - 1;
        let nchunks = if parts.len() > per_seg { (parts.len() - per_seg).div_ceil(step) + 1 } else { 1 };
        let mut link: Option<SglDesc> = None;
        for i in (0..nchunks).rev() {
            let lo = i * step;
            let hi = if i + 1 == nchunks { parts.len() } else { lo + step };
            let base = self.host_alloc(SGL_SEG_MAX_DESCS * SGL_DESC_SIZE);
            let mut n = 0usize;
            for &(a, l) in &parts[lo..hi] {
                self.host_copy_in(base + (n * SGL_DESC_SIZE) as u64, &SglDesc::data_block(a, l).to_bytes());
                n += 1;
            }
            if let Some(l) = link {
                self.host_copy_in(base + (n * SGL_DESC_SIZE) as u64, &l.to_bytes());
                n += 1;
            }
            link = Some(if i + 1 == nchunks { SglDesc::last_segment(base, n as u32) } else { SglDesc::segment(base, n as u32) });
        }
        // `nchunks >= 1`, so the loop set `link`; the fallback is unreachable.
        link.unwrap_or_else(|| SglDesc::data_block(parts[0].0, parts[0].1))
    }

    #[cfg(feature = "host")]
    /// Non-blocking submit of an I/O command whose data buffer is described by SGL1.
    #[allow(clippy::too_many_arguments)] // one argument per field of the NVMe command it builds
    pub fn submit_sgl(&self, qid: u16, op: Op, nsid: u32, lba: u64, nblocks: u32, cdw: [u32; 16], d: SglDesc) -> Result<Ticket, HostError> {
        let (a, w) = d.pack();
        self.submit_sqe_x(qid, op, nsid, lba, nblocks, a, Some(w), cdw, true)
    }

    #[cfg(feature = "host")]
    /// Submit with an SGL (retrying while the queue is full) and wait.
    #[allow(clippy::too_many_arguments)] // one argument per field of the NVMe command it builds
    pub async fn execute_sgl(&self, qid: u16, op: Op, nsid: u32, lba: u64, nblocks: u32, cdw: [u32; 16], d: SglDesc) -> Result<Cqe, HostError> {
        loop {
            match self.submit_sgl(qid, op, nsid, lba, nblocks, cdw, d) {
                Ok(t) => return Ok(self.wait(t).await),
                Err(HostError::QueueFull) => sleep_ns(1000).await,
                Err(e) => return Err(e),
            }
        }
    }
}
