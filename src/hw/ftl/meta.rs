//! FTL metadata on flash: an L2P **checkpoint**, a TRIM **journal**, and a **bounded-time mount**.
//!
//! Without this the mapping lives in RAM only and is rebuilt after a power loss by reading the out-of-band record of every programmed
//! page, which takes time proportional to the amount of data on the drive, and forgets every TRIM and every non-erasing Format (the data
//! comes back).  With it (`config::FTL_META`):
//!
//! * **Meta blocks.**  A few blocks (taken from the free pool, marked `Blk::meta`, never garbage collected) hold *meta pages*: a 32 byte
//!   header (magic, kind, checkpoint id, chunk index and count, entry count, CRC-32, checkpoint sequence number) and a payload.  Their
//!   out-of-band record carries `META_LBA + kind`, so a block is recognised as a meta block by its first page.
//! * **Checkpoint.**  Every [`CKPT_INTERVAL_PAGES`](crate::config::CKPT_INTERVAL_PAGES) page programs, and after a Format, the whole L2P table
//!   is written as chunks (`K_L2P`), then the erase count of every block (`K_PE`), and last a **commit** page.  A checkpoint that has no
//!   commit page, or lacks a chunk, or has a chunk with a bad CRC, does not exist.  Only after the commit is durable are the blocks of the
//!   previous checkpoint erased, so there is always one complete checkpoint on the flash.
//! * **Journal.**  TRIMs are collected in RAM and written as `K_JOURNAL` pages (one page holds `JREC_PER_PAGE` records) when the host flushes,
//!   at a shutdown or power-fail notice, or when a page fills.  A journal page belongs to the checkpoint whose id it carries.
//!   (A TRIM that has not reached the flash may be undone by a power loss: the data comes back.  A huge TRIM that overflows the buffer
//!   forces a checkpoint instead.)
//! * **Mount** ([`Ftl::mount`]): probe the first page of every used block (finds the meta blocks), read the meta pages and take the newest
//!   complete checkpoint, drop the entries that point into blocks erased since (the erase counts differ), scan only the pages programmed
//!   after the checkpoint (their sequence number is at least the checkpoint's: found by walking each block back from its last page until
//!   an older page), replay the journal, done.  The work is `O(blocks) + O(checkpoint) + O(pages since the checkpoint)`, independent of
//!   how much data is on the drive.  Torn pages (`Oob::torn`) are skipped; a block whose last page is torn is scanned.
//!
//! Not covered: the retire / refresh flags and the FDP state are not stored (as before); the erase counts a real NAND does not report are
//! stored by the FTL itself in the checkpoint here only for validating entries.

use super::*;
use crate::util::crc::crc32_parts;

/// Out-of-band tag of meta pages: `META_LBA + kind`.
pub const META_LBA: u32 = 0xFFFF_FF00;
const MAGIC: u32 = 0x4D54_4131; // "MTA1"
const K_L2P: u8 = 1;
const K_PE: u8 = 2;
const K_COMMIT: u8 = 3;
const K_JOURNAL: u8 = 4;
const HDR: usize = 32;
const ENT_PER_PAGE: usize = (PAGE_SIZE - HDR) / 4;
const REC: usize = 16;
/// Journal records one page holds (also the size of the RAM buffer).
pub const JREC_PER_PAGE: usize = (PAGE_SIZE - HDR) / REC;
const UNMAPPED: u32 = u32::MAX;
const OP_TRIM: u32 = 1;

#[derive(Clone, Copy)]
pub(super) struct JRec {
    op: u32,
    lba: u32,
    seq: u64,
}

/// Counters of the metadata layer.
#[derive(Clone, Copy, Debug, Default)]
pub struct MetaStats {
    /// Id of the checkpoint the FTL is running on (0 = none yet).
    pub ckpt_id: u32,
    pub checkpoints: u64,
    pub checkpoint_failures: u64,
    pub journal_pages: u64,
    pub journal_records: u64,
    /// Page programs since the last checkpoint (what a mount would have to scan, at most).
    pub since_ckpt: u32,
    pub meta_blocks: u32,
    /// TRIMs waiting in RAM for the next journal page.
    pub journal_pending: u32,
}

/// What the last mount did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MountStats {
    /// A checkpoint was found and used (otherwise every programmed page was scanned).
    pub used_checkpoint: bool,
    pub ckpt_id: u32,
    /// Blocks whose first (and last) page was probed.
    pub blocks_probed: u32,
    pub meta_pages_read: u32,
    /// Data pages whose out-of-band record was examined in the scan.
    pub data_pages_scanned: u32,
    pub blocks_scanned: u32,
    pub torn_pages: u32,
    /// Pages of write groups with a member missing, ignored.
    pub group_pages_dropped: u32,
    pub entries_loaded: u32,
    /// Checkpoint entries dropped because their block was erased after the checkpoint.
    pub entries_dropped: u32,
    pub journal_records: u32,
    pub journal_applied: u32,
    /// An incomplete checkpoint (no commit page or a missing chunk) was ignored.
    pub incomplete_checkpoints: u32,
}

pub(super) struct MetaState {
    ckpt_id: u32,
    /// Highest id seen on the flash (a new checkpoint takes the next one, so a half-written older attempt can never mix with it).
    id_hwm: u32,
    ckpt_seq: u64,
    /// Blocks holding checkpoint and journal pages (the live ones and the superseded ones not yet erased).
    blocks: Vec<usize>,
    /// The blocks of the superseded checkpoint while a new one is written (empty otherwise).
    old: Vec<usize>,
    /// The open meta block and its next page.
    wp: Option<(usize, usize)>,
    jbuf: Vec<JRec>,
    /// The journal buffer overflowed: the next flush is a checkpoint.
    jover: bool,
    pub(super) since_ckpt: u32,
    pub(super) stats: MetaStats,
    pub(super) mount: MountStats,
}

/// Room reserved for the block lists (two checkpoints can exist at once); the lists only grow beyond this after repeated program failures.
const META_BLK_CAP: usize = 32;

impl MetaState {
    pub(super) fn new() -> Self {
        MetaState {
            ckpt_id: 0,
            id_hwm: 0,
            ckpt_seq: 0,
            blocks: Vec::with_capacity(if FTL_META { META_BLK_CAP } else { 0 }),
            old: Vec::with_capacity(if FTL_META { META_BLK_CAP } else { 0 }),
            wp: None,
            jbuf: Vec::with_capacity(if FTL_META { JREC_PER_PAGE } else { 0 }),
            jover: false,
            since_ckpt: 0,
            stats: MetaStats::default(),
            mount: MountStats::default(),
        }
    }
}

fn put_hdr(page: &mut [u8], kind: u8, id: u32, idx: u16, cnt: u16, n: u32, ckpt_seq: u64) {
    page[0..4].copy_from_slice(&MAGIC.to_le_bytes());
    page[4] = kind;
    page[8..12].copy_from_slice(&id.to_le_bytes());
    page[12..14].copy_from_slice(&idx.to_le_bytes());
    page[14..16].copy_from_slice(&cnt.to_le_bytes());
    page[16..20].copy_from_slice(&n.to_le_bytes());
    page[24..32].copy_from_slice(&ckpt_seq.to_le_bytes());
    let used = HDR + n as usize * entry_size(kind);
    let c = crc32_parts(&[&page[0..20], &page[24..used]]);
    page[20..24].copy_from_slice(&c.to_le_bytes());
}

fn entry_size(kind: u8) -> usize {
    match kind {
        K_JOURNAL => REC,
        K_COMMIT => 0,
        _ => 4,
    }
}

#[derive(Clone, Copy)]
struct Hdr {
    kind: u8,
    id: u32,
    idx: u16,
    cnt: u16,
    n: u32,
    ckpt_seq: u64,
}

/// Parse and verify a meta page.
fn parse_hdr(page: &[u8]) -> Option<Hdr> {
    if le32(page, 0) != MAGIC {
        return None;
    }
    let kind = page[4];
    let n = le32(page, 16);
    if !(K_L2P..=K_JOURNAL).contains(&kind) {
        return None;
    }
    let used = HDR.checked_add((n as usize).checked_mul(entry_size(kind))?)?;
    if used > PAGE_SIZE {
        return None;
    }
    let crc = le32(page, 20);
    if crc != crc32_parts(&[&page[0..20], &page[24..used]]) {
        return None;
    }
    Some(Hdr {
        kind,
        id: le32(page, 8),
        idx: get_u16(page, 12),
        cnt: get_u16(page, 14),
        n,
        ckpt_seq: get_u64(page, 24),
    })
}

use crate::util::bytes::{get_u16, get_u32 as le32, get_u64};

/// A meta page found on the flash.
#[derive(Clone, Copy)]
struct Found {
    ppn: u32,
    seq: u64,
    h: Hdr,
}

impl<N: NandDriver> Ftl<N> {
    /// Counters of the metadata layer.
    pub fn meta_stats(&self) -> MetaStats {
        let mut s = self.meta.stats;
        s.ckpt_id = self.meta.ckpt_id;
        s.since_ckpt = self.meta.since_ckpt;
        s.meta_blocks = self.meta.blocks.len() as u32;
        s.journal_pending = self.meta.jbuf.len() as u32;
        s
    }

    /// What the last mount did.
    pub fn mount_stats(&self) -> MountStats {
        self.meta.mount
    }

    /// Program one meta page into the open meta block (opening one if needed).  Returns when it is durable.
    async fn meta_program(&mut self, page: &[u8], kind: u8, t: u64) -> Result<u64, FtlError> {
        let mut t = t;
        for _ in 0..4 {
            let (gb, next) = match self.meta.wp {
                Some(w) => w,
                None => {
                    let gb = self.alloc_block(None, None, false).ok_or(FtlError::NoSpace)?;
                    self.blk[gb].state = BlkState::Full;
                    self.blk[gb].meta = true;
                    self.meta.blocks.push(gb);
                    (gb, 0)
                }
            };
            let ppn = (gb * PAGES_PER_BLOCK + next) as u32;
            let seq = self.seq_counter;
            self.seq_counter += 1;
            let (done, st) = self.nand.program(ppn, page, META_LBA + kind as u32, seq, t).await;
            self.meta.wp = if next + 1 >= PAGES_PER_BLOCK { None } else { Some((gb, next + 1)) };
            if st == NandStatus::Ok {
                self.prog_done = self.prog_done.max(done);
                return Ok(done);
            }
            // the page is burnt and carries no valid header; try the next one (a different block after a failure of this one)
            self.stats.program_failures += 1;
            self.meta.wp = None;
            t = done;
        }
        Err(FtlError::NoSpace)
    }

    /// Write a complete checkpoint of the mapping; returns the time it is durable (the commit page).  On failure the previous checkpoint
    /// stays the live one.
    pub async fn checkpoint(&mut self, t: u64) -> Result<u64, FtlError> {
        if !FTL_META {
            return Ok(t);
        }
        let mut buf = core::mem::take(&mut self.bounce);
        let r = self.checkpoint_with(t, &mut buf).await;
        self.bounce = buf;
        if r.is_err() {
            self.meta.stats.checkpoint_failures += 1;
        }
        r
    }

    async fn checkpoint_with(&mut self, t0: u64, buf: &mut [u8]) -> Result<u64, FtlError> {
        self.meta.id_hwm += 1;
        let id = self.meta.id_hwm;
        let ckpt_seq = self.seq_counter;
        // the live checkpoint's blocks move to `old`; both lists are preallocated so a checkpoint never touches the heap
        core::mem::swap(&mut self.meta.blocks, &mut self.meta.old);
        self.meta.wp = None; // the new checkpoint starts in a block of its own, so the old blocks can be erased whole
        let mut done = t0;
        let nl2p = FTL_LBAS.div_ceil(ENT_PER_PAGE);
        let npe = TOTAL_BLOCKS.div_ceil(ENT_PER_PAGE);
        let mut res: Result<(), FtlError> = Ok(());
        'write: {
            for c in 0..nl2p {
                buf.fill(0);
                let (lo, hi) = (c * ENT_PER_PAGE, ((c + 1) * ENT_PER_PAGE).min(FTL_LBAS));
                for (k, lba) in (lo..hi).enumerate() {
                    let v = self.l2p.get(lba).unwrap_or(UNMAPPED);
                    buf[HDR + 4 * k..HDR + 4 * k + 4].copy_from_slice(&v.to_le_bytes());
                }
                put_hdr(buf, K_L2P, id, c as u16, nl2p as u16, (hi - lo) as u32, ckpt_seq);
                match self.meta_program(buf, K_L2P, t0).await {
                    Ok(d) => done = done.max(d),
                    Err(e) => {
                        res = Err(e);
                        break 'write;
                    }
                }
            }
            for c in 0..npe {
                buf.fill(0);
                let (lo, hi) = (c * ENT_PER_PAGE, ((c + 1) * ENT_PER_PAGE).min(TOTAL_BLOCKS));
                for (k, gb) in (lo..hi).enumerate() {
                    buf[HDR + 4 * k..HDR + 4 * k + 4].copy_from_slice(&self.nand.pe_cycles(gb).to_le_bytes());
                }
                put_hdr(buf, K_PE, id, c as u16, npe as u16, (hi - lo) as u32, ckpt_seq);
                match self.meta_program(buf, K_PE, t0).await {
                    Ok(d) => done = done.max(d),
                    Err(e) => {
                        res = Err(e);
                        break 'write;
                    }
                }
            }
            // the commit page goes out only when every chunk is durable
            buf.fill(0);
            put_hdr(buf, K_COMMIT, id, nl2p as u16, npe as u16, 0, ckpt_seq);
            // ... and every data page the snapshot points to (programmed earlier, possibly on another die) is durable
            match self.meta_program(buf, K_COMMIT, done.max(self.prog_done)).await {
                Ok(d) => done = done.max(d),
                Err(e) => res = Err(e),
            }
        }
        if let Err(e) = res {
            // the half-written attempt is garbage to be erased with the next checkpoint; the old one stays live
            while let Some(gb) = self.meta.old.pop() {
                self.meta.blocks.push(gb);
            }
            return Err(e);
        }
        self.meta.ckpt_id = id;
        self.meta.ckpt_seq = ckpt_seq;
        self.meta.since_ckpt = 0;
        self.meta.jbuf.clear(); // the snapshot already contains every TRIM
        self.meta.jover = false;
        self.meta.stats.checkpoints += 1;
        // the superseded checkpoint and its journal can go now that the new one is durable
        while let Some(gb) = self.meta.old.pop() {
            let (ed, st) = self.nand.erase(gb, done).await;
            let _ = ed;
            self.blk[gb].meta = false;
            if st == NandStatus::Ok {
                self.blk[gb].state = BlkState::Free;
                self.free_blocks += 1;
                self.erases_since_wl += 1;
            } else {
                self.blk[gb].state = BlkState::Bad;
            }
        }
        Ok(done)
    }

    /// Remember a TRIM for the journal (called by `trim`).
    pub(super) fn journal_trim(&mut self, lba: u32) {
        if !FTL_META {
            return;
        }
        let seq = self.seq_counter;
        self.seq_counter += 1;
        if self.meta.jbuf.len() >= JREC_PER_PAGE {
            self.meta.jover = true;
            return;
        }
        self.meta.jbuf.push(JRec { op: OP_TRIM, lba, seq });
    }

    /// Make the metadata durable: write the pending TRIM records as a journal page (or a checkpoint if the buffer overflowed).  Returns
    /// the time they are on the flash.
    pub async fn flush_meta(&mut self, t: u64) -> Result<u64, FtlError> {
        if !FTL_META {
            return Ok(t);
        }
        if self.meta.jover {
            return self.checkpoint(t).await;
        }
        if self.meta.jbuf.is_empty() {
            return Ok(t);
        }
        let mut buf = core::mem::take(&mut self.bounce);
        buf.fill(0);
        let n = self.meta.jbuf.len();
        for (k, r) in self.meta.jbuf.iter().enumerate() {
            let o = HDR + REC * k;
            buf[o..o + 4].copy_from_slice(&r.op.to_le_bytes());
            buf[o + 4..o + 8].copy_from_slice(&r.lba.to_le_bytes());
            buf[o + 8..o + 16].copy_from_slice(&r.seq.to_le_bytes());
        }
        put_hdr(&mut buf, K_JOURNAL, self.meta.ckpt_id, 0, 0, n as u32, 0);
        let r = self.meta_program(&buf, K_JOURNAL, t).await;
        self.bounce = buf;
        let done = r?;
        self.meta.stats.journal_pages += 1;
        self.meta.stats.journal_records += n as u64;
        self.meta.jbuf.clear();
        Ok(done)
    }

    /// Checkpoint when enough has been programmed since the last one (bounds the next mount), flush a full journal page.
    pub(super) async fn maybe_checkpoint(&mut self, t: u64) -> u64 {
        if !FTL_META || self.free_blocks <= GC_FREE_MIN || self.grp.is_some() {
            return t;
        }
        if self.meta.since_ckpt >= CKPT_INTERVAL_PAGES || self.meta.jover {
            return self.checkpoint(t).await.unwrap_or(t);
        }
        if self.meta.jbuf.len() >= JREC_PER_PAGE {
            return self.flush_meta(t).await.unwrap_or(t);
        }
        t
    }

    /// Mount after a power loss or at boot: rebuild the mapping from the flash in time that does not depend on how much data it holds
    /// (module comment).  Everything volatile is reset; the flash is not modified.
    pub async fn mount(&mut self) -> MountStats {
        let mut ms = MountStats::default();
        self.l2p.clear();
        self.page_valid.clear();
        self.free_blocks = 0;
        self.erases_since_wl = 0;
        self.meta = MetaState::new();
        self.prog_done = 0;
        self.reset_write_points();
        let mut max_seq = 0u64;
        let mut metas: Vec<usize> = Vec::new();

        // 1. classify the blocks by their first page; find the highest sequence number from the last pages
        for gb in 0..TOTAL_BLOCKS {
            self.blk[gb] = Blk { state: BlkState::Free, reloc: false, retire: false, valid: 0, ruh: NO_RUH, meta: false, dep: 0 };
            if self.nand.is_bad(gb) {
                self.blk[gb].state = BlkState::Bad;
                continue;
            }
            let np = self.nand.next_page(gb);
            if np == 0 {
                self.free_blocks += 1;
                continue;
            }
            ms.blocks_probed += 1;
            self.blk[gb].state = BlkState::Full; // partially used blocks are closed; GC reclaims them later
            let o0 = *self.nand.oob(ppn_of(gb, 0));
            if o0.programmed && !o0.torn && (META_LBA..META_LBA + 16).contains(&o0.lba) {
                self.blk[gb].meta = true;
                metas.push(gb);
            }
            let ot = *self.nand.oob(ppn_of(gb, np - 1));
            for o in [o0, ot] {
                if o.programmed && !o.torn {
                    max_seq = max_seq.max(o.seq);
                }
            }
        }

        // 2. the meta pages: headers of everything that parses
        let mut found: Vec<Found> = Vec::new();
        let mut buf = core::mem::take(&mut self.bounce);
        for &gb in &metas {
            for p in 0..self.nand.next_page(gb) {
                let ppn = ppn_of(gb, p);
                let o = *self.nand.oob(ppn);
                if !o.programmed || o.torn || !(META_LBA..META_LBA + 16).contains(&o.lba) {
                    if o.torn {
                        ms.torn_pages += 1;
                    }
                    continue;
                }
                self.nand.peek(ppn, &mut buf).await;
                ms.meta_pages_read += 1;
                max_seq = max_seq.max(o.seq);
                if let Some(h) = parse_hdr(&buf) {
                    self.meta.id_hwm = self.meta.id_hwm.max(h.id);
                    found.push(Found { ppn, seq: o.seq, h });
                }
            }
        }

        // 3. the newest complete checkpoint: a commit page, every L2P chunk and every erase-count chunk of the same id
        let mut ids: Vec<u32> = found.iter().filter(|f| f.h.kind == K_COMMIT).map(|f| f.h.id).collect();
        ids.sort_unstable_by(|a, b| b.cmp(a));
        ids.dedup();
        let mut pe_snap: Vec<u32> = Vec::new();
        let mut ckpt_seq = 0u64;
        for id in ids {
            let Some(commit) = found.iter().find(|f| f.h.kind == K_COMMIT && f.h.id == id) else { continue };
            let (nl2p, npe) = (commit.h.idx as usize, commit.h.cnt as usize);
            let find = |kind: u8, idx: usize| found.iter().find(|f| f.h.kind == kind && f.h.id == id && f.h.idx as usize == idx);
            if (0..nl2p).any(|c| find(K_L2P, c).is_none()) || (0..npe).any(|c| find(K_PE, c).is_none()) || nl2p != FTL_LBAS.div_ceil(ENT_PER_PAGE) {
                ms.incomplete_checkpoints += 1;
                continue;
            }
            for c in 0..nl2p {
                let Some(&f) = find(K_L2P, c) else { continue };
                self.nand.peek(f.ppn, &mut buf).await;
                ms.meta_pages_read += 1;
                for k in 0..f.h.n as usize {
                    let v = le32(&buf, HDR + 4 * k);
                    if v != UNMAPPED && (v as usize) < TOTAL_PAGES {
                        self.l2p.set(c * ENT_PER_PAGE + k, Some(v));
                        ms.entries_loaded += 1;
                    }
                }
            }
            pe_snap = alloc::vec![0u32; TOTAL_BLOCKS];
            for c in 0..npe {
                let Some(&f) = find(K_PE, c) else { continue };
                self.nand.peek(f.ppn, &mut buf).await;
                ms.meta_pages_read += 1;
                for k in 0..f.h.n as usize {
                    pe_snap[c * ENT_PER_PAGE + k] = le32(&buf, HDR + 4 * k);
                }
            }
            self.meta.ckpt_id = id;
            self.meta.ckpt_seq = commit.h.ckpt_seq;
            ckpt_seq = commit.h.ckpt_seq;
            ms.used_checkpoint = true;
            ms.ckpt_id = id;
            break;
        }
        if !ms.used_checkpoint {
            ms.incomplete_checkpoints += found.iter().filter(|f| f.h.kind != K_COMMIT).map(|f| f.h.id).max().map_or(0, |_| 1);
        }

        // 4. entries into blocks erased since the checkpoint are stale (the data was moved: the copies are found by the scan)
        if ms.used_checkpoint {
            for lba in 0..FTL_LBAS {
                if let Some(ppn) = self.l2p.get(lba) {
                    if self.nand.pe_cycles(ppn_to_gb(ppn)) != pe_snap[ppn_to_gb(ppn)] || self.blk[ppn_to_gb(ppn)].state == BlkState::Bad {
                        self.l2p.set(lba, None);
                        ms.entries_dropped += 1;
                    }
                }
            }
        }

        // 5. the pages programmed since: walk each block back from its last page until a page older than the checkpoint
        let mut cand: Vec<u32> = Vec::new();
        for gb in 0..TOTAL_BLOCKS {
            if self.blk[gb].state != BlkState::Full || self.blk[gb].meta {
                continue;
            }
            let np = self.nand.next_page(gb);
            let tail = *self.nand.oob(ppn_of(gb, np - 1));
            if tail.programmed && !tail.torn && tail.seq < ckpt_seq {
                continue; // nothing in this block is newer than the checkpoint
            }
            ms.blocks_scanned += 1;
            for p in (0..np).rev() {
                let ppn = ppn_of(gb, p);
                let o = *self.nand.oob(ppn);
                if !o.programmed {
                    continue; // a failed program burnt the page
                }
                if o.torn {
                    ms.torn_pages += 1;
                    continue;
                }
                if o.seq < ckpt_seq {
                    break; // sequence numbers grow along a block: everything before is in the checkpoint
                }
                ms.data_pages_scanned += 1;
                max_seq = max_seq.max(o.seq);
                cand.push(ppn);
            }
        }
        // a write group with a page missing (cut short by the power loss) never happened
        let mut groups: alloc::collections::BTreeMap<u32, (u16, u32)> = alloc::collections::BTreeMap::new();
        for &ppn in &cand {
            let o = *self.nand.oob(ppn);
            if o.grp_n > 1 {
                groups.entry(o.grp).or_insert((o.grp_n, 0)).1 |= 1u32 << o.grp_idx.min(31);
            }
        }
        for &ppn in &cand {
            let o = *self.nand.oob(ppn);
            if o.grp_n > 1 {
                let (n, mask) = groups[&o.grp];
                let all = if n >= 32 { u32::MAX } else { (1u32 << n) - 1 };
                if mask != all {
                    ms.group_pages_dropped += 1;
                    continue;
                }
            }
            let l = o.lba as usize;
            if l < FTL_LBAS && self.l2p.get(l).map_or(true, |cur| o.seq > self.nand.oob(cur).seq) {
                self.l2p.set(l, Some(ppn));
            }
        }

        // 6. the journal of the checkpoint in use, in the order it was written
        let mut jp: Vec<Found> = found.iter().filter(|f| f.h.kind == K_JOURNAL && f.h.id == self.meta.ckpt_id).copied().collect();
        jp.sort_by_key(|f| f.seq);
        for f in jp {
            self.nand.peek(f.ppn, &mut buf).await;
            ms.meta_pages_read += 1;
            for k in 0..f.h.n as usize {
                let o = HDR + REC * k;
                let (op, lba, seq) = (le32(&buf, o), le32(&buf, o + 4) as usize, get_u64(&buf, o + 8));
                ms.journal_records += 1;
                max_seq = max_seq.max(seq);
                if op == OP_TRIM && lba < FTL_LBAS {
                    if let Some(cur) = self.l2p.get(lba) {
                        if self.nand.oob(cur).seq < seq {
                            self.l2p.set(lba, None);
                            ms.journal_applied += 1;
                        }
                    }
                }
            }
        }
        self.bounce = buf;

        // 7. counts
        self.seq_counter = max_seq.max(ckpt_seq) + 1;
        for lba in 0..FTL_LBAS {
            if let Some(ppn) = self.l2p.get(lba) {
                self.page_valid.insert(ppn);
                self.blk[ppn_to_gb(ppn)].valid += 1;
            }
        }
        self.meta.blocks = metas;
        self.meta.mount = ms;
        ms
    }
}

fn ppn_of(gb: usize, page: usize) -> u32 {
    (gb * PAGES_PER_BLOCK + page) as u32
}
