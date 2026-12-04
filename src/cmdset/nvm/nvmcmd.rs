//! The remaining optional NVM command set I/O commands (single controller):
//!
//! | Opcode | Command | |
//! |---|---|---|
//! | 04h | Write Uncorrectable | marks LBAs so reads fail with Unrecovered Read Error until rewritten / deallocated |
//! | 05h | Compare | host data against media; Compare Failure on mismatch |
//! | 08h | Write Zeroes | DEAC=1 deallocates, DEAC=0 programs zeroed blocks |
//! | 0Ch | Verify | reads media (ECC check) without transferring data |
//! | 19h | Copy (Simple Copy) | source range list (descriptor format 0) to a destination LBA |
//!
//! Reservations (0Dh / 0Eh / 11h / 15h) live in `rsv.rs` (feature `rsv`).  Not implemented: the Copy limits fields of Identify, PRINFO / end-to-end protection,
//! Limited Retry / stream hints (accepted and ignored; FUA is honoured for Read, Write, Write Zeroes and Copy, see `Ssd::fua`), fused Compare and Write.  Layouts of
//! the Copy descriptor are from memory of the specification.


use crate::config::*;
use crate::dma_drv::DMA_CH_H2D;
use crate::dma_hw::DescChain;
use crate::fw::scratch_off;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;
use crate::types::*;
use crate::util::bytes::{get_u16, get_u32, get_u64};

/// Source ranges of one Copy command (descriptor format 0: 32 bytes each, 128 per 4 KiB).
pub const COPY_MAX_RANGES: usize = 128;
/// Copy descriptor format (CDW12 bits 11:8, DESFMT) 0: a source range in the destination's namespace.
pub const COPY_FMT_SAME_NS: u32 = 0;
/// Copy descriptor format 2 (NVMe 2.1, cross-namespace copy): a source range with its own source namespace (SNSID, bytes 0-3).
pub const COPY_FMT_CROSS_NS: u32 = 2;

/// One Dataset Management range as it sits in the data buffer (NVMe 1.4 figure "Dataset Management Range Definition"): 16 bytes,
/// little endian.  `repr(C)` fixes the field order; the offsets are asserted below.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DsmRange {
    /// Context attributes (access frequency / latency / sequential hints); advisory, ignored here.
    pub attrs: u32,
    /// Length in logical blocks.
    pub nlb: u32,
    pub slba: u64,
}
const _: () = {
    assert!(size_of::<DsmRange>() == 16);
    assert!(core::mem::offset_of!(DsmRange, attrs) == 0);
    assert!(core::mem::offset_of!(DsmRange, nlb) == 4);
    assert!(core::mem::offset_of!(DsmRange, slba) == 8);
};

impl DsmRange {
    #[must_use]
    pub fn to_le_bytes(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        b[0..4].copy_from_slice(&self.attrs.to_le_bytes());
        b[4..8].copy_from_slice(&self.nlb.to_le_bytes());
        b[8..16].copy_from_slice(&self.slba.to_le_bytes());
        b
    }
    #[must_use]
    pub fn from_le_bytes(b: &[u8]) -> Self {
        Self { attrs: get_u32(b, 0), nlb: get_u32(b, 4), slba: get_u64(b, 8) }
    }
}
/// Blocks one Copy command may move (it is staged in controller memory).
pub const COPY_MAX_BLOCKS: u64 = if cfg!(feature = "size-tiny") { 8 } else { 64 };

impl Ssd {
    /// Write Uncorrectable.
    pub(crate) async fn do_write_unc(&self, sqe: &Sqe) -> (Status, u64) {
        let mut ftl = self.ftl.lock().await;
        let mut p = self.fw.poison.borrow_mut();
        for i in 0..u64::from(sqe.nblocks) {
            let lba = (sqe.lba + i) as u32;
            ftl.trim(lba); // the old data is gone
            p.insert(lba);
        }
        drop(p);
        drop(ftl);
        self.lba_status_changed();
        (Status::Success, now_ns())
    }

    /// Write Zeroes.  CDW12 bit 25 (DEAC): deallocate instead of programming zeros (they read as zeros).
    pub(crate) async fn do_write_zeroes(&self, sqe: &Sqe) -> (Status, u64) {
        let n = u64::from(sqe.nblocks);
        let now = now_ns();
        if sqe.cdw[12] & (1 << 25) != 0 {
            let mut ftl = self.ftl.lock().await;
            for i in 0..n {
                ftl.trim((sqe.lba + i) as u32);
            }
            self.fw.unpoison(sqe.lba, n);
            return (Status::Success, now);
        }
        let fmt = self.ns_fmt(sqe.nsid);
        static ZERO: [u8; PAGE_SIZE] = [0; PAGE_SIZE];
        let (mut t_ok, mut status) = (now, Status::Success);
        for i in 0..n {
            let lba = (sqe.lba + i) as u32;
            let mut m = self.ftl.lock().await;
            if fmt.ms() > 0 {
                // zero data with its protection information (or zero metadata), in the same program
                let mut md = [0u8; crate::pi::MD_MAX];
                let k = Self::pi_zero_block_md(sqe, fmt, i as usize, &mut md);
                m.md_next_write(&md[..k]);
            }
            if m.write(lba, &ZERO).await.is_err() {
                status = Status::NoSpace;
            }
        }
        if status == Status::Success && Self::fua(sqe) {
            t_ok = t_ok.max(self.fua_durable().await);
        }
        if status == Status::Success {
            self.fw.unpoison(sqe.lba, n);
        }
        (status, t_ok)
    }

    /// Read one block for Compare / Verify / Copy.  Returns when it is available.
    pub(crate) async fn media_block(&self, lba: u32, now: u64, out: &mut [u8]) -> Result<u64, Status> {
        if self.fw.poison.borrow().contains(lba) {
            return Err(Status::MediaError);
        }
        match self.ftl.lock().await.read(lba, out).await {
            Ok(()) => Ok(now),
            Err(_) => Err(Status::MediaError),
        }
    }

    /// `media_block`, and the block's metadata as namespace format `fmt` reads it into `md` (blank if none was stored).
    pub(crate) async fn media_block_md(&self, lba: u32, now: u64, out: &mut [u8], fmt: crate::pi::NsFmt, md: &mut [u8]) -> Result<u64, Status> {
        if self.fw.poison.borrow().contains(lba) {
            return Err(Status::MediaError);
        }
        let mut got = [0u8; crate::pi::MD_MAX];
        let mut m = self.ftl.lock().await;
        match m.read(lba, out).await {
            Ok(()) => {
                let k = m.read_md(lba, &mut got); // under the same lock: the page has not moved
                crate::pi::md_from_media(fmt, &got, k, md);
                Ok(now)
            }
            Err(_) => Err(Status::MediaError),
        }
    }

    /// `media_block` into the controller DRAM at `off`, through a bounce page: no borrow of the DRAM is held while the media works.
    pub(crate) async fn media_block_dev(&self, lba: u32, now: u64, off: usize) -> Result<u64, Status> {
        let mut page = self.fw.page_take();
        let r = self.media_block(lba, now, &mut page).await;
        self.mem.borrow_mut().dev[off..off + PAGE_SIZE].copy_from_slice(&page);
        self.fw.page_give(page);
        r
    }

    /// Verify: the media is read (and error corrected) but nothing is transferred.
    pub(crate) async fn do_verify(&self, id: usize, sqe: &Sqe) -> (Status, u64) {
        let now = now_ns();
        let (mut ready, mut status) = (now, Status::Success);
        let fmt = self.ns_fmt(sqe.nsid);
        let so = scratch_off(id);
        for i in 0..u64::from(sqe.nblocks) {
            // the block is read into this worker's scratch page in controller DRAM through a bounce page (no borrow across the media)
            let mut page = self.fw.page_take();
            let mut md = [0u8; crate::pi::MD_MAX];
            let r = self.media_block_md((sqe.lba + i) as u32, now, &mut page, fmt, &mut md).await;
            self.mem.borrow_mut().dev[so..so + PAGE_SIZE].copy_from_slice(&page);
            self.fw.page_give(page);
            match r {
                Ok(t) => {
                    ready = ready.max(t);
                    let m = self.mem.borrow();
                    if let Err(s) = Self::pi_verify_block(i, &m.dev[so..so + PAGE_SIZE], &md, sqe, fmt) {
                        status = s; // end-to-end protection check failed
                    }
                }
                Err(s) => status = s,
            }
        }
        self.ext_phase(sqe, crate::fw::CmdPhase::Media);
        (status, ready)
    }

    /// Compare: the host's data (DMA'd in like a Write) against what a Read would return.
    /// With extended LBAs the host buffer holds each block's metadata after its data: only the data is compared.
    pub(crate) async fn do_compare(&self, id: usize, sqe: &Sqe) -> (Status, u64) {
        let n = sqe.nblocks as usize;
        let stride = self.ns_fmt(sqe.nsid).stride(sqe.cdw[12]);
        let pages = match self.sqe_pages(sqe, n * stride).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        let descs: DescChain = (0..n)
            .flat_map(|i| pages.descs_in(i * stride, PAGE_SIZE, self.buf_dev(id) + (i * PAGE_SIZE) as u64))
            .collect();
        if self.dma.transfer(DMA_CH_H2D, &descs).await.is_err() {
            return (Status::DmaError, 0);
        }
        self.ext_phase(sqe, crate::fw::CmdPhase::DataIn);
        let now = now_ns();
        let (mut ready, mut status, mut differ) = (now, Status::Success, false);
        let mut tmp = self.fw.page_take();
        for i in 0..n {
            match self.media_block(sqe.lba as u32 + i as u32, now, &mut tmp).await {
                Ok(t) => {
                    ready = ready.max(t);
                    let off = self.buf_off(id) + i * PAGE_SIZE;
                    differ |= self.mem.borrow().dev[off..off + PAGE_SIZE] != tmp[..];
                }
                Err(s) => status = s,
            }
        }
        self.fw.page_give(tmp);
        self.ext_phase(sqe, crate::fw::CmdPhase::Media);
        if status == Status::Success && differ {
            status = Status::Other(NvmeStatus::COMPARE_FAILURE);
        }
        (status, ready)
    }

    /// Copy.  CDW12 bits 7:0 = number of ranges - 1, 11:8 = descriptor format: [`COPY_FMT_SAME_NS`], or from NVMe 2.1
    /// [`COPY_FMT_CROSS_NS`], whose ranges each name a source namespace; `sqe.lba` is the destination.  The sources are read first (so
    /// ranges may overlap the destination), then written.
    pub(crate) async fn do_copy(&self, id: usize, sqe: &mut Sqe, base: u64, size: u64) -> (Status, u64) {
        if self.ns_fmt(sqe.nsid).ms() > 0 {
            return (Status::InvalidField, 0); // Copy does not carry metadata / PI
        }
        let nr = (sqe.cdw[12] & 0xFF) as usize + 1;
        let fmt = (sqe.cdw[12] >> 8) & 0xF;
        let cross = fmt == COPY_FMT_CROSS_NS && self.nvme.version >= NvmeVersion::V2_1;
        if (fmt != COPY_FMT_SAME_NS && !cross) || nr > COPY_MAX_RANGES {
            return (Status::InvalidField, 0);
        }
        let pages = match self.sqe_pages(sqe, nr * 32).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        let d = pages.descs_in(0, nr * 32, self.buf_dev(id));
        if self.dma.transfer(DMA_CH_H2D, &d).await.is_err() {
            return (Status::DmaError, 0);
        }
        let mut ranges: SmallVec<(u64, u64), COPY_MAX_RANGES> = SmallVec::new();
        let mut total = 0u64;
        {
            let mem = self.mem.borrow();
            for r in 0..nr {
                let b = &mem.dev[self.buf_off(id) + r * 32..self.buf_off(id) + r * 32 + 32];
                let slba = get_u64(b, 8);
                let nlb = u64::from(get_u16(b, 16)) + 1;
                let (sbase, ssize) = if cross {
                    match self.copy_source(sqe, get_u32(b, 0), slba, nlb) {
                        Ok(e) => e,
                        Err(s) => return (s, 0),
                    }
                } else {
                    (base, size)
                };
                if slba > ssize || nlb > ssize - slba {
                    return (Status::InvalidField, 0);
                }
                total += nlb;
                ranges.push((sbase + slba, nlb)); // where the range starts in the FTL's LBA space
            }
        }
        if total > COPY_MAX_BLOCKS || sqe.lba + total > size {
            return (Status::InvalidField, 0);
        }
        sqe.nblocks = total as u32; // for the statistics
        // the staging area is shared by all workers: one copy at a time (the media waits inside `copy_staged` let other tasks run)
        let _gate = self.fw.copy_gate.enter().await;
        self.copy_staged(sqe, base, &ranges, total).await
    }

    /// A cross-namespace Copy's source: namespace `snsid` must be an attached NVM namespace with the destination's format, and its range
    /// readable by this host (Opal read lock, reservation).  Its (base, size) in the FTL's LBA space.
    fn copy_source(&self, sqe: &Sqe, snsid: u32, slba: u64, nlb: u64) -> Result<(u64, u64), Status> {
        let Some(e) = self.ns_io(snsid) else { return Err(Status::Other(NvmeStatus::INVALID_NAMESPACE)) };
        if self.ns_fmt(snsid).lbaf != self.ns_fmt(sqe.nsid).lbaf {
            return Err(Status::Other(NvmeStatus::INCOMPATIBLE_NS_OR_FORMAT));
        }
        if self.opal_read_denied(snsid, slba, nlb) {
            return Err(Status::Other(NvmeStatus::ACCESS_DENIED));
        }
        #[cfg(feature = "rsv")]
        if self.rsv_read_denied(sqe.qid, snsid) {
            return Err(Status::Other(NvmeStatus::RESERVATION_CONFLICT));
        }
        Ok((e.base, e.nsze))
    }

    /// Dataset Management (09h): CDW10 NR (0's based, at most 256 ranges of 16 bytes), CDW11 bit 2 AD (deallocate).  The range list
    /// is DMA'd into the worker's buffer page and every range is checked before any is applied, so an invalid range fails the
    /// whole command with nothing deallocated.  A range of length 0 is skipped.  The context attributes (IDR, IDW, per-range
    /// access hints) are advisory and ignored, as is any command with AD clear (it validates and does nothing else).
    pub(crate) async fn do_dsm(&self, id: usize, sqe: &mut Sqe, base: u64, size: u64) -> (Status, u64) {
        let nr = (sqe.cdw[10] & 0xFF) as usize + 1;
        if sqe.cdw[10] >> 8 != 0 {
            return (Status::InvalidField, 0);
        }
        let pages = match self.sqe_pages(sqe, nr * 16).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        let d = pages.descs_in(0, nr * 16, self.buf_dev(id));
        if self.dma.transfer(DMA_CH_H2D, &d).await.is_err() {
            return (Status::DmaError, 0);
        }
        // validate everything first; the buffer page is ours until the next await, and there is none below
        let mut total = 0u64;
        {
            let mem = self.mem.borrow();
            for r in 0..nr {
                let DsmRange { nlb, slba, .. } = DsmRange::from_le_bytes(&mem.dev[self.buf_off(id) + r * 16..self.buf_off(id) + r * 16 + 16]);
                let n = u64::from(nlb);
                if slba > size || n > size - slba {
                    return (Status::InvalidField, 0);
                }
                total += n;
            }
        }
        sqe.nblocks = total.min(u64::from(u32::MAX)) as u32; // for the statistics
        if sqe.cdw[11] & 4 == 0 || total == 0 {
            return (Status::Success, now_ns());
        }
        for r in 0..nr {
            let (n, slba) = {
                let mem = self.mem.borrow();
                let d = DsmRange::from_le_bytes(&mem.dev[self.buf_off(id) + r * 16..self.buf_off(id) + r * 16 + 16]);
                (u64::from(d.nlb), base + d.slba)
            };
            if n == 0 {
                continue;
            }
            self.fw.unpoison(slba, n);
            {
                let mut ftl = self.ftl.lock().await;
                for i in 0..n {
                    ftl.trim((slba + i) as u32);
                }
            }
            if self.nvme.mig.tracking() {
                self.nvme.mig.log(sqe.nsid, slba - base, n);
            }
        }
        (Status::Success, now_ns())
    }

    /// The read-everything-then-write part of Simple Copy, through the copy staging area (no await: the area is ours).
    async fn copy_staged(&self, sqe: &Sqe, base: u64, ranges: &[(u64, u64)], total: u64) -> (Status, u64) {
        // read everything
        let now = now_ns();
        let mut ready = now;
        let mut k = 0usize;
        for &(start, nlb) in ranges {
            for i in 0..nlb {
                let lba = (start + i) as u32;
                let o = COPY_OFF + k * PAGE_SIZE;
                let r = self.media_block_dev(lba, now, o).await;
                match r {
                    Ok(t) => ready = ready.max(t),
                    Err(s) => return (s, 0), // nothing is written
                }
                k += 1;
            }
        }
        // write it out
        let dest = base + sqe.lba;
        let (t_ok, mut status) = (ready, Status::Success);
        let mut page = self.fw.page_take();
        for i in 0..total as usize {
            let lba = (dest + i as u64) as u32;
            page.copy_from_slice(&self.mem.borrow().dev[COPY_OFF + i * PAGE_SIZE..COPY_OFF + (i + 1) * PAGE_SIZE]);
            if self.ftl.lock().await.write(lba, &page).await.is_err() {
                status = Status::NoSpace;
            }
        }
        self.fw.page_give(page);
        if status == Status::Success {
            self.fw.unpoison(dest, total);
        }
        (status, t_ok)
    }
}
