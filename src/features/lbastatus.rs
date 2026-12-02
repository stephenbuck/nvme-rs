//! Get LBA Status (admin 86h).
//!
//! * `NSID`: an attached NVM namespace (not FFFFFFFFh).
//! * `CDW10/11`: starting LBA (namespace relative).  `CDW12`: MNDW, the maximum number of dwords to return (0's based).
//!   `CDW13`: RL in bits 15:0 (range length in LBAs, 0 = to the end of the namespace), ATYPE in bits 31:24.
//! * **ATYPE 10h** is the only action implemented: report the status of every LBA in the range as runs.  Anything else is
//!   Invalid Field.
//! * **Data** (this crate's reading of the layout, from memory): a 16-byte header (`u32` NLSD = descriptors that follow,
//!   `u8` RECS = 1 when more runs exist than fitted, 0 otherwise), then 16-byte descriptors: `u64` DSLBA (namespace
//!   relative), `u32` NLB (blocks in the run, 1-based), `u8` reserved, `u8` status (0 = mapped, 1 = deallocated /
//!   never written), 2 reserved.  Adjacent LBAs of the same status are one run.  The data is limited by MNDW and by
//!   [`LBA_STATUS_MAX_BYTES`] (MDTS: 64 KiB on the default build, so at most 4095 runs per command); a run is not split to
//!   fit.  The runs are built a pool page (256 runs) at a time and each page is DMAed to its place in the host buffer, then
//!   the header: no heap buffer.
//!
//! Poisoned (Write Uncorrectable) LBAs count as mapped.
//!
//! ## LBA Status Information log (LID 0Eh)
//!
//! Reports the LBA ranges the controller knows it cannot return (marked by Write Uncorrectable; a write, deallocate, Format
//! or Sanitize of them clears the mark).  Layout, this crate's reading from memory and unchecked: a 16-byte header (`u32`
//! LSIGC = LBA Status Information generation counter, `u32` NEL = namespace elements that follow), then per namespace with
//! at least one range a 16-byte element (`u32` NSID, `u16` element id 0, 2 reserved, `u32` NLRD = ranges, 4 reserved)
//! followed by NLRD 16-byte range descriptors (`u64` RSLBA namespace relative, `u32` RNLB blocks, 4 reserved).  The counter
//! changes whenever the set of marked LBAs does.  The page is one 4 KiB pool page: ranges that do not fit are left out
//! (there is no "more" flag).  The NSID of the command selects one namespace, 0 / FFFFFFFFh all attached NVM namespaces.
//! With AEC bit 13 set, Write Uncorrectable raises an LBA Status Information Alert notice (event info 05h) once, until the
//! log is read without RAE.  Set Features 15h (LBA Status Information Attributes) is not implemented.

use alloc::vec::Vec;

use crate::config::*;
use crate::dma_drv::DMA_CH_D2H;
use crate::nvme::*;
use crate::system::Ssd;

pub const OP_GET_LBA_STATUS: u8 = 0x86;
pub const ATYPE_SCAN: u8 = 0x10;
pub const LBAS_MAPPED: u8 = 0;
pub const LBAS_DEALLOCATED: u8 = 1;

/// The most data one Get LBA Status returns: the controller's maximum data transfer size (MDTS).
pub const LBA_STATUS_MAX_BYTES: usize = MAX_XFER_BLOCKS * PAGE_SIZE;
/// Run descriptors in one pool page.
const RUNS_PER_PAGE: usize = PAGE_SIZE / 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LbaStatusDesc {
    pub slba: u64,
    pub nlb: u32,
    pub status: u8,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LbaStatus {
    /// More runs exist beyond those returned.
    pub more: bool,
    pub runs: Vec<LbaStatusDesc>,
}

/// Async event info of the LBA Status Information Alert notice.
pub const AEI_NOTICE_LBA_STATUS: u8 = 5;

/// A parsed LBA Status Information log.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LbaStatusLog {
    pub generation: u32,
    /// (NSID, ranges as (start LBA, blocks)).
    pub namespaces: Vec<(u32, Vec<(u64, u32)>)>,
}

impl Ssd {
    /// A Write Uncorrectable changed the marked set: bump the counter (already done by whoever clears) and tell the host.
    pub(crate) fn lba_status_changed(&self) {
        self.fw.lba_status_gen.set(self.fw.lba_status_gen.get().wrapping_add(1));
        if self.nvme.features.borrow().async_event_config & AEC_LBA_STATUS_NOTICE != 0 {
            self.raise_event(AET_NOTICE, AEI_NOTICE_LBA_STATUS, LID_LBA_STATUS);
        }
    }

    /// Build the log into the zeroed page `o`; returns its length.  No heap.
    pub(crate) fn lba_status_log_into(&self, nsid: u32, o: &mut [u8]) -> usize {
        o[0..4].copy_from_slice(&self.fw.lba_status_gen.get().to_le_bytes());
        let (mut at, mut nel) = (16usize, 0u32);
        let poison = self.fw.poison.borrow();
        for id in core::iter::once(NSID).chain(NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT) {
            if nsid != 0 && nsid != NSID_ALL && nsid != id {
                continue;
            }
            let Some(ns) = self.ns_io(id) else { continue };
            if self.ns_active_csi(id) != Some(CSI_NVM) {
                continue;
            }
            let head = at;
            let (mut n, mut run): (u32, Option<(u64, u64)>) = (0, None);
            let put = |o: &mut [u8], at: &mut usize, n: &mut u32, s: u64, e: u64| {
                if *at + 16 + 16 > o.len() {
                    return; // no room for another range (the element header is already counted)
                }
                o[*at..*at + 8].copy_from_slice(&s.to_le_bytes());
                o[*at + 8..*at + 12].copy_from_slice(&((e - s) as u32).to_le_bytes());
                *at += 16;
                *n += 1;
            };
            // reserve the element header, fill the ranges after it
            if at + 32 > o.len() {
                break;
            }
            at += 16;
            for l in poison.iter_range(ns.base as u32, (ns.base + ns.nsze) as u32) {
                let l = l as u64 - ns.base;
                match run {
                    Some((s, e)) if e == l => run = Some((s, e + 1)),
                    Some((s, e)) => {
                        put(o, &mut at, &mut n, s, e);
                        run = Some((l, l + 1));
                    }
                    None => run = Some((l, l + 1)),
                }
            }
            if let Some((s, e)) = run {
                put(o, &mut at, &mut n, s, e);
            }
            if n == 0 {
                at = head; // nothing to report for this namespace
                continue;
            }
            o[head..head + 4].copy_from_slice(&id.to_le_bytes());
            o[head + 8..head + 12].copy_from_slice(&n.to_le_bytes());
            nel += 1;
        }
        o[4..8].copy_from_slice(&nel.to_le_bytes());
        at
    }

    #[cfg(feature = "host")]
    /// Read and parse the LBA Status Information log (`nsid` 0 = all namespaces).
    pub async fn lba_status_log(&self, nsid: u32, rae: bool) -> Result<LbaStatusLog, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, 4096, 0);
        let c = self.admin(AdminCmd::get_log_page(LID_LBA_STATUS, nsid, buf, 4096, rae, 0)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let d = self.host_copy_out(buf, 4096);
        let u32_at = |o: usize| crate::util::bytes::get_u32(&d, o);
        let mut log = LbaStatusLog { generation: u32_at(0), namespaces: Vec::new() };
        let mut at = 16;
        for _ in 0..u32_at(4) {
            let (id, n) = (u32_at(at), u32_at(at + 8) as usize);
            at += 16;
            let mut r = Vec::new();
            for _ in 0..n {
                r.push((crate::util::bytes::get_u64(&d, at), u32_at(at + 8)));
                at += 16;
            }
            log.namespaces.push((id, r));
        }
        Ok(log)
    }

    pub(crate) async fn admin_get_lba_status(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.nsid == NSID_ALL {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        let Some(ns) = self.ns_io(cmd.nsid) else { return (NvmeStatus::INVALID_NAMESPACE, 0) };
        if !ns.on(self.cix) || self.ns_active_csi(cmd.nsid) != Some(CSI_NVM) {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        let atype = (cmd.cdw13 >> 24) as u8;
        if atype != ATYPE_SCAN {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let slba = cmd.cdw10 as u64 | (cmd.cdw11 as u64) << 32;
        let rl = (cmd.cdw13 & 0xFFFF) as u64;
        let cap = (((cmd.cdw12 as u64) + 1) * 4).min(LBA_STATUS_MAX_BYTES as u64) as usize;
        if cap < 16 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        if slba >= ns.nsze {
            return (NvmeStatus::LBA_OUT_OF_RANGE, 0);
        }
        let end = if rl == 0 { ns.nsze } else { slba + rl };
        if end > ns.nsze {
            return (NvmeStatus::LBA_OUT_OF_RANGE, 0);
        }
        // at most one run per LBA: the host buffer is resolved for no more than the data can fill
        let max_runs = ((cap - 16) / 16).min((end - slba).min(usize::MAX as u64) as usize);
        let page = self.prp.acquire().await;
        let (pg, dev) = (page.dev_off(), page.dev_addr());
        let pl = match self.prp_resolve(cmd.prp1, cmd.prp2, 16 + max_runs * 16).await {
            Ok(p) => p,
            Err(e) => return (e, 0),
        };
        // The FTL is held for the whole scan, so every page of runs describes the same moment.
        let ftl = self.ftl.lock().await;
        let status_of = |l: u64| if ftl.is_mapped((ns.base + l) as u32) { LBAS_MAPPED } else { LBAS_DEALLOCATED };
        let (mut n, mut more, mut l, mut at) = (0usize, false, slba, 16usize);
        loop {
            // one pool page of runs (the memory model is not borrowed across the DMA below)
            let k = {
                let mut m = self.mem.borrow_mut();
                let b = &mut m.dev[pg..pg + PAGE_SIZE];
                b.fill(0);
                let mut k = 0;
                while l < end && k < RUNS_PER_PAGE {
                    let st = status_of(l);
                    let mut e = l + 1;
                    while e < end && status_of(e) == st {
                        e += 1;
                    }
                    if n == max_runs {
                        more = true;
                        break;
                    }
                    let o = k * 16;
                    b[o..o + 8].copy_from_slice(&l.to_le_bytes());
                    b[o + 8..o + 12].copy_from_slice(&((e - l) as u32).to_le_bytes());
                    b[o + 13] = st;
                    (n, k, l) = (n + 1, k + 1, e);
                }
                k
            };
            if k > 0 {
                if self.dma.transfer(DMA_CH_D2H, &pl.descs_out(at, k * 16, dev)).await.is_err() {
                    return (NvmeStatus::DATA_TRANSFER_ERROR, 0);
                }
                at += k * 16;
            }
            if more || l >= end {
                break;
            }
        }
        drop(ftl);
        {
            let mut m = self.mem.borrow_mut();
            let h = &mut m.dev[pg..pg + 16];
            h.fill(0);
            h[0..4].copy_from_slice(&(n as u32).to_le_bytes());
            h[4] = more as u8;
        }
        let r = self.dma.transfer(DMA_CH_D2H, &pl.descs_out(0, 16, dev)).await;
        drop(page);
        if r.is_err() {
            return (NvmeStatus::DATA_TRANSFER_ERROR, 0);
        }
        (NvmeStatus::SUCCESS, 0)
    }

    #[cfg(feature = "host")]
    /// Get LBA Status for `nsid`: runs in `[slba, slba + rl)` (`rl` = 0 for to the end), at most `max_dwords` of data.
    pub async fn get_lba_status(&self, nsid: u32, slba: u64, rl: u16, max_dwords: u32) -> Result<LbaStatus, NvmeStatus> {
        // a PRP list buffer when more than the one-page admin buffer is asked for
        let len = (max_dwords as usize).saturating_mul(4).clamp(16, LBA_STATUS_MAX_BYTES);
        let big = (len > ADMIN_BUF_SIZE).then(|| self.host_prp_buf(len, 0));
        let (prp1, prp2) = match &big {
            Some(b) => (b.prp1, b.prp2),
            None => (self.admin_buf(), 0),
        };
        if let Some(b) = &big {
            self.prp_write_data(b, &alloc::vec![0u8; len]);
        } else {
            self.host_fill(prp1, ADMIN_BUF_SIZE, 0);
        }
        let cmd = AdminCmd {
            opcode: OP_GET_LBA_STATUS,
            nsid,
            prp1,
            prp2,
            cdw10: slba as u32,
            cdw11: (slba >> 32) as u32,
            cdw12: max_dwords.saturating_sub(1),
            cdw13: rl as u32 | (ATYPE_SCAN as u32) << 24,
            ..Default::default()
        };
        let c = self.admin(cmd).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let d = match &big {
            Some(b) => self.prp_read_data(b),
            None => self.host_copy_out(prp1, ADMIN_BUF_SIZE),
        };
        let n = u32::from_le_bytes([d[0], d[1], d[2], d[3]]) as usize;
        let mut runs = Vec::new();
        for i in 0..n {
            let o = 16 + i * 16;
            runs.push(LbaStatusDesc {
                slba: crate::util::bytes::get_u64(&d, o),
                nlb: crate::util::bytes::get_u32(&d, o + 8),
                status: d[o + 13],
            });
        }
        Ok(LbaStatus { more: d[4] != 0, runs })
    }
}
