//! The remaining optional NVM command set I/O commands (single controller):
//!
//! | Opcode | Command | |
//! |---|---|---|
//! | 04h | Write Uncorrectable | marks LBAs so reads fail with Unrecovered Read Error until rewritten / deallocated |
//! | 05h | Compare | host data against media; Compare Failure on mismatch |
//! | 08h | Write Zeroes | DEAC=1 deallocates, DEAC=0 programs zeroed blocks |
//! | 0Ch | Verify | reads media (ECC check) without transferring data |
//! | 19h | Copy (Simple Copy) | source range list (descriptor formats 0-3) to a destination LBA |
//!
//! Reservations (0Dh / 0Eh / 11h / 15h) live in `rsv.rs` (feature `rsv`).  End-to-end protection of Compare, Verify, Write Zeroes and Copy is
//! in `docs/PI.md`.  Not implemented: the Copy limits fields of Identify,
//! Limited Retry / stream hints (accepted and ignored; FUA is honoured for Read, Write, Write Zeroes and Copy, see `Ssd::fua`), fused Compare and Write.  The Copy descriptor
//! layouts are from the NVM Command Set Specification 1.1 (figures 39 and 40).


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
/// Copy descriptor format 1 (feature `pi`): format 0 with 40 byte descriptors, whose expected tags fit the 16 byte PI of the 32b and
/// 64b guard formats (ELBT: an 80 bit storage and reference space at bytes 26-35).
pub const COPY_FMT_SAME_NS_16B: u32 = 1;
/// Copy descriptor format 3 (NVMe 2.1 and `pi`): format 2 with the 40 byte descriptors of format 1.
pub const COPY_FMT_CROSS_NS_16B: u32 = 3;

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
    #[cfg_attr(not(feature = "selftest"), allow(dead_code))] // used by the device self-test only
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
                    if let Err(s) = self.pi_verify_block(i, &m.dev[so..so + PAGE_SIZE], &md, sqe, fmt) {
                        status = s; // end-to-end protection check failed
                    }
                }
                Err(s) => status = s,
            }
        }
        self.ext_phase(sqe, crate::fw::CmdPhase::Media);
        (status, ready)
    }

    /// Compare: the host's data (DMA'd in like a Write) against what a Read would return.  On a namespace with metadata the host's
    /// metadata (after each block's data with extended LBAs, else at MPTR) is compared too, and with PI both sides are checked as
    /// PRINFO says (NVM Command Set 5.3.2.4: the host's blocks as a Write's, the stored ones as a Read's; PRACT is not allowed).
    pub(crate) async fn do_compare(&self, id: usize, sqe: &Sqe) -> (Status, u64) {
        let n = sqe.nblocks as usize;
        let fmt = self.ns_fmt(sqe.nsid);
        let c12 = sqe.cdw[12];
        if fmt.pi_on() && c12 & crate::pi::PRACT != 0 {
            return (Status::Other(NvmeStatus::INVALID_PROT_INFO), 0);
        }
        let (stride, xms) = (fmt.stride(c12), fmt.xfer_ms(c12));
        let md_src = match Self::host_md_src(sqe, fmt, n, false) {
            Ok(s) => s,
            Err(s) => return (s, 0),
        };
        let pages = match self.sqe_pages(sqe, n * stride).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        let descs: DescChain = (0..n)
            .flat_map(|i| pages.descs_in(i * stride, PAGE_SIZE, self.buf_dev(id) + (i * PAGE_SIZE) as u64))
            .collect();
        let mut r = self.dma.transfer(DMA_CH_H2D, &descs).await;
        if r.is_ok() && xms > 0 {
            // extended LBAs: each block's metadata into the scratch page, as a Write gathers it
            let md: DescChain = (0..n).flat_map(|i| pages.descs_in(i * stride + PAGE_SIZE, xms, Self::scratch_dev(id) + (i * xms) as u64)).collect();
            r = self.dma.transfer(DMA_CH_H2D, &md).await;
        }
        if r.is_err() {
            return (Status::DmaError, 0);
        }
        self.ext_phase(sqe, crate::fw::CmdPhase::DataIn);
        let ms = fmt.ms();
        let e = crate::pi::expect_of(sqe, fmt);
        let now = now_ns();
        let (mut ready, mut status, mut differ) = (now, Status::Success, false);
        let mut tmp = self.fw.page_take();
        for i in 0..n {
            let off = self.buf_off(id) + i * PAGE_SIZE;
            let mut host_md = [0u8; crate::pi::MD_MAX];
            self.host_md(id, md_src, fmt, i, &mut host_md);
            // the host's block first, as a Write would check it
            if fmt.pi_on() {
                let m = self.mem.borrow();
                if let Err(s) = crate::pi::check_block(&m.dev[off..off + PAGE_SIZE], &host_md[..ms], fmt, c12, &e, i as u64) {
                    drop(m);
                    self.pi_err_note_abs(sqe, sqe.lba + i as u64);
                    status = Status::Other(s);
                    break;
                }
            }
            let mut md = [0u8; crate::pi::MD_MAX];
            match self.media_block_md(sqe.lba as u32 + i as u32, now, &mut tmp, fmt, &mut md[..ms]).await {
                Ok(t) => {
                    ready = ready.max(t);
                    if let Err(s) = self.pi_verify_block(i as u64, &tmp, &md, sqe, fmt) {
                        status = s; // the stored block, as a Read would check it
                        break;
                    }
                    differ |= self.mem.borrow().dev[off..off + PAGE_SIZE] != tmp[..];
                    differ |= md_src.is_some() && host_md[..ms] != md[..ms];
                }
                Err(s) => {
                    status = s;
                    break;
                }
            }
        }
        self.fw.page_give(tmp);
        self.ext_phase(sqe, crate::fw::CmdPhase::Media);
        if status == Status::Success && differ {
            status = Status::Other(NvmeStatus::COMPARE_FAILURE);
        }
        (status, ready)
    }

    /// Copy.  CDW12 bits 7:0 = number of ranges - 1, 11:8 = descriptor format (DESFMT): [`COPY_FMT_SAME_NS`] / [`COPY_FMT_SAME_NS_16B`]
    /// (32 / 40 byte descriptors: PI of the 16b guard formats / of the 32b and 64b ones), or from NVMe 2.1 [`COPY_FMT_CROSS_NS`] /
    /// [`COPY_FMT_CROSS_NS_16B`], whose ranges each name a source namespace; `sqe.lba` is the destination.  The sources are read and
    /// checked first (so ranges may overlap the destination, and a failed check writes nothing), then written.
    ///
    /// Protection information (NVM Command Set 3.3.2.3, 3.3.2.4.2, 5.3.2.5): PRINFOR (CDW12 15:12) and STCR (bit 25) check each source
    /// block against its range's expected tags (ELBT, ELBAT, ELBATM); PRINFOW (29:26) and STCW (24) handle the write side with the
    /// command's tags (CDW2, CDW3, CDW14, CDW15).  Between two namespaces with PI the metadata passes through (both PRACT clear: the
    /// write side checks it) or the PI is replaced (both set); PRACT set on one side only inserts PI (a source without metadata) or
    /// strips it (a destination without).
    pub(crate) async fn do_copy(&self, id: usize, sqe: &mut Sqe, base: u64, size: u64) -> (Status, u64) {
        let c12 = sqe.cdw[12];
        let nr = (c12 & 0xFF) as usize + 1;
        let desfmt = (c12 >> 8) & 0xF;
        let v21 = self.nvme.version >= NvmeVersion::V2_1;
        let pi = cfg!(feature = "pi");
        let known = match desfmt {
            COPY_FMT_SAME_NS => true,
            COPY_FMT_SAME_NS_16B => pi,
            COPY_FMT_CROSS_NS => v21,
            COPY_FMT_CROSS_NS_16B => v21 && pi,
            _ => false,
        };
        if !known || nr > COPY_MAX_RANGES {
            return (Status::InvalidField, 0);
        }
        // formats 2h and 3h name other namespaces: the host enables them in Host Behavior Support (CDFE) first
        #[cfg(feature = "hbs")]
        if !self.hbs_copy_format_enabled(desfmt) {
            return (Status::InvalidField, 0);
        }
        let (cross, wide) = (matches!(desfmt, COPY_FMT_CROSS_NS | COPY_FMT_CROSS_NS_16B), matches!(desfmt, COPY_FMT_SAME_NS_16B | COPY_FMT_CROSS_NS_16B));
        let dfmt = self.ns_fmt(sqe.nsid);
        // the descriptor's PI fields must fit the destination's PI format
        if dfmt.pi_on() && (dfmt.pi_size() > crate::pi::PI_SIZE) != wide {
            return (Status::Other(NvmeStatus::INVALID_NAMESPACE), 0);
        }
        let dsz = if wide { 40 } else { 32 };
        let pages = match self.sqe_pages(sqe, nr * dsz).await {
            Ok(p) => p,
            Err(s) => return (s, 0),
        };
        let d = pages.descs_in(0, nr * dsz, self.buf_dev(id));
        if self.dma.transfer(DMA_CH_H2D, &d).await.is_err() {
            return (Status::DmaError, 0);
        }
        let cx = CopyCtx { id, cross, wide, dfmt, base, size };
        let mut total = 0u64;
        for r in 0..nr {
            match self.copy_range(sqe, &cx, r) {
                Ok(src) => total += src.nlb,
                Err(s) => return (s, 0),
            }
        }
        if total > COPY_MAX_BLOCKS || sqe.lba + total > size {
            return (Status::InvalidField, 0);
        }
        sqe.nblocks = total as u32; // for the statistics
        // the staging area is shared by all workers: one copy at a time (the media waits inside `copy_staged` let other tasks run)
        let _gate = self.fw.copy_gate.enter().await;
        self.copy_staged(sqe, &cx, nr, total).await
    }

    /// Source range `r` of a Copy, decoded from its descriptor (in the worker's buffer, where `do_copy` put it) and checked: its
    /// namespace, bounds and format against the destination's.  Decoded again for each pass instead of kept: no heap.
    fn copy_range(&self, sqe: &Sqe, cx: &CopyCtx, r: usize) -> Result<CopySrc, Status> {
        let c12 = sqe.cdw[12];
        let dsz = if cx.wide { 40 } else { 32 };
        let mut b = [0u8; 40];
        b[..dsz].copy_from_slice(&self.mem.borrow().dev[self.buf_off(cx.id) + r * dsz..self.buf_off(cx.id) + (r + 1) * dsz]);
        let slba = get_u64(&b, 8);
        let nlb = u64::from(get_u16(&b, 16)) + 1;
        let snsid = if cx.cross { get_u32(&b, 0) } else { sqe.nsid };
        let (sbase, ssize) = if cx.cross { self.copy_source(sqe, snsid, slba, nlb)? } else { (cx.base, cx.size) };
        if slba > ssize || nlb > ssize - slba {
            return Err(Status::InvalidField);
        }
        let sfmt = self.ns_fmt(snsid);
        if sfmt.pi_on() && (sfmt.pi_size() > crate::pi::PI_SIZE) != cx.wide {
            return Err(Status::Other(NvmeStatus::INCOMPATIBLE_NS_OR_FORMAT));
        }
        let mode = copy_mode(sfmt, cx.dfmt, c12 & (1 << 15) != 0, c12 & crate::pi::PRACT != 0)?;
        // the range's expected tags: ELBT (32 bits at 24, or the 80 bit space at 26), ELBAT, ELBATM after it
        let t = if cx.wide { 26 } else { 24 };
        let space = if cx.wide { b[t..t + 10].iter().rev().fold(0u128, |a, &x| a << 8 | u128::from(x)) } else { u128::from(get_u32(&b, t)) };
        let at = t + if cx.wide { 10 } else { 4 };
        let cdw15 = u32::from(get_u16(&b, at)) | u32::from(get_u16(&b, at + 2)) << 16;
        let exp = crate::pi::PiExpect::new(sfmt, space, cdw15, c12 & crate::pi::STCR != 0);
        Ok(CopySrc { nsid: snsid, slba, start: sbase + slba, nlb, fmt: sfmt, mode, exp })
    }

    /// A cross-namespace Copy's source: namespace `snsid` must be an attached NVM namespace, and its range readable by this host
    /// (Opal read lock, reservation).  Its (base, size) in the FTL's LBA space.  (Whether its format can be copied is `copy_mode`'s.)
    pub(crate) fn copy_source(&self, sqe: &Sqe, snsid: u32, slba: u64, nlb: u64) -> Result<(u64, u64), Status> {
        let Some(e) = self.ns_io(snsid) else { return Err(Status::Other(NvmeStatus::INVALID_NAMESPACE)) };
        if self.opal_read_denied(snsid, slba, nlb) {
            return Err(Status::Other(NvmeStatus::ACCESS_DENIED));
        }
        #[cfg(feature = "rsv")]
        if self.rsv_read_denied(sqe.qid, snsid) {
            return Err(Status::Other(NvmeStatus::RESERVATION_CONFLICT));
        }
        #[cfg(not(feature = "rsv"))]
        let _ = sqe;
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
    async fn copy_staged(&self, sqe: &Sqe, cx: &CopyCtx, nr: usize, total: u64) -> (Status, u64) {
        use crate::pi::{check_block, guard_of, set_pi, PiExpect, MD_MAX};
        let c12 = sqe.cdw[12];
        let (dfmt, base) = (cx.dfmt, cx.base);
        // the ranges were checked by `do_copy`: decoding them again cannot fail
        let src = |r: usize| self.copy_range(sqe, cx, r).unwrap_or_else(|_| unreachable!("range {r} was checked by do_copy"));
        let sms_max = (0..nr).map(|r| src(r).fmt.ms()).max().unwrap_or(0);
        let dms = dfmt.ms();
        // each block's metadata as read (`MD_MAX` bytes a block), then as it will be written: a few KiB, only for a copy with metadata
        let mut md = alloc::vec![0u8; if sms_max > 0 || dms > 0 { total as usize * MD_MAX } else { 0 }];
        // read and check everything
        let now = now_ns();
        let mut ready = now;
        let mut k = 0usize;
        let prinfo_r = (c12 >> 12 & 0xF) << 26;
        for r in 0..nr {
            let s = src(r);
            let sms = s.fmt.ms();
            for i in 0..s.nlb {
                let lba = (s.start + i) as u32;
                let o = COPY_OFF + k * PAGE_SIZE;
                let mut page = self.fw.page_take();
                let r = if sms > 0 {
                    self.media_block_md(lba, now, &mut page, s.fmt, &mut md[k * MD_MAX..k * MD_MAX + sms]).await
                } else {
                    self.media_block(lba, now, &mut page).await
                };
                self.mem.borrow_mut().dev[o..o + PAGE_SIZE].copy_from_slice(&page);
                self.fw.page_give(page);
                match r {
                    Ok(t) => ready = ready.max(t),
                    Err(st) => return (st, 0), // nothing is written
                }
                if s.fmt.pi_on() {
                    let m = self.mem.borrow();
                    if let Err(st) = check_block(&m.dev[o..o + PAGE_SIZE], &md[k * MD_MAX..k * MD_MAX + sms], s.fmt, prinfo_r, &s.exp, i) {
                        drop(m);
                        self.pi_err_note(sqe, s.nsid, s.slba + i);
                        return (Status::Other(st), 0);
                    }
                }
                k += 1;
            }
        }
        // the destination's metadata of every block, checked before anything is written
        if dms > 0 {
            let dexp = PiExpect::new(dfmt, copy_space(sqe.cdw[2], sqe.cdw[3], sqe.cdw[14]), sqe.cdw[15], c12 & crate::pi::STC != 0);
            let mut k = 0usize;
            for r in 0..nr {
                let s = src(r);
                for _ in 0..s.nlb {
                    let o = COPY_OFF + k * PAGE_SIZE;
                    let m = self.mem.borrow();
                    let data = &m.dev[o..o + PAGE_SIZE];
                    let b = &mut md[k * MD_MAX..k * MD_MAX + dms];
                    match s.mode {
                        CopyMode::Plain => {}
                        CopyMode::Pass => {
                            if let Err(st) = check_block(data, b, dfmt, c12, &dexp, k as u64) {
                                drop(m);
                                self.pi_err_note(sqe, sqe.nsid, sqe.lba + k as u64);
                                return (Status::Other(st), 0);
                            }
                        }
                        CopyMode::Replace | CopyMode::Insert => {
                            if s.mode == CopyMode::Insert {
                                b.fill(0); // the source had no metadata
                            }
                            let g = guard_of(data, b, dfmt);
                            set_pi(b, dfmt, dexp.make(dfmt, k as u64, g));
                        }
                        CopyMode::Strip => unreachable!("a destination without metadata"),
                    }
                    k += 1;
                }
            }
        }
        // write it out
        let dest = base + sqe.lba;
        let (t_ok, mut status) = (ready, Status::Success);
        let mut page = self.fw.page_take();
        for i in 0..total as usize {
            let lba = (dest + i as u64) as u32;
            page.copy_from_slice(&self.mem.borrow().dev[COPY_OFF + i * PAGE_SIZE..COPY_OFF + (i + 1) * PAGE_SIZE]);
            let mut ftl = self.ftl.lock().await;
            if dms > 0 {
                ftl.md_next_write(&md[i * MD_MAX..i * MD_MAX + dms]); // in the same program as the data
            }
            if ftl.write(lba, &page).await.is_err() {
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

/// What every range of a Copy is decoded with: the worker, the descriptor format, the destination namespace's format and extent.
struct CopyCtx {
    id: usize,
    cross: bool,
    wide: bool,
    dfmt: crate::pi::NsFmt,
    base: u64,
    size: u64,
}

/// One source range of a Copy, decoded and checked.
struct CopySrc {
    /// Its namespace, and the range's first LBA in it (for the error log).
    nsid: u32,
    slba: u64,
    /// The range's first LBA in the FTL's LBA space, and its length.
    start: u64,
    nlb: u64,
    fmt: crate::pi::NsFmt,
    mode: CopyMode,
    /// What its blocks' PI is checked against (PRINFOR).
    exp: crate::pi::PiExpect,
}

/// What a Copy does with the metadata of a source range (NVM Command Set 3.3.2.4.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CopyMode {
    /// No PI on either side: the metadata (if any, of the same size) is copied.
    Plain,
    /// PI on both sides, both PRACT clear: the metadata is copied and its PI checked as a Write's (PRINFOW).
    Pass,
    /// PI on both sides, both PRACT set: the PI is made again with the destination's tags.
    Replace,
    /// No metadata at the source, only PI at the destination (PRINFOW.PRACT): the PI is made.
    Insert,
    /// Only PI at the source (PRINFOR.PRACT), no metadata at the destination: it is dropped after the read check.
    Strip,
}

/// How a range of format `s` is copied into format `d`: an error if the formats cannot be (Incompatible Namespace or Format) or the
/// PRACT bits disagree (Invalid Field).  "Matching" formats are the same LBA format, PI type and PI location.
fn copy_mode(s: crate::pi::NsFmt, d: crate::pi::NsFmt, pract_r: bool, pract_w: bool) -> Result<CopyMode, Status> {
    let incompatible = Err(Status::Other(NvmeStatus::INCOMPATIBLE_NS_OR_FORMAT));
    match (s.pi_on(), d.pi_on()) {
        (true, true) if pract_r != pract_w => Err(Status::InvalidField),
        (true, true) if (s.lbaf, s.pit, s.pil_last) != (d.lbaf, d.pit, d.pil_last) => incompatible,
        (true, true) => Ok(if pract_r { CopyMode::Replace } else { CopyMode::Pass }),
        (false, false) if s.ms() != d.ms() => incompatible,
        (false, false) => Ok(CopyMode::Plain),
        (false, true) if pract_w && s.ms() == 0 && d.ms() == d.pi_size() => Ok(CopyMode::Insert),
        (true, false) if pract_r && d.ms() == 0 && s.ms() == s.pi_size() => Ok(CopyMode::Strip),
        _ => incompatible,
    }
}

/// A Copy's write-side storage and reference space (5.3.1.4.1 as Copy lays it out): LBTL in CDW14 (bits 31:00), LBTU in CDW2 (63:32)
/// and CDW3 15:00 (79:64).
fn copy_space(cdw2: u32, cdw3: u32, cdw14: u32) -> u128 {
    u128::from(cdw3 & 0xFFFF) << 64 | u128::from(cdw2) << 32 | u128::from(cdw14)
}
