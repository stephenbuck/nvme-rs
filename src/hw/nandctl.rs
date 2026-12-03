//! A NAND flash controller: the layer between the FTL (`NandDriver`) and NAND chips driven at command level (`onfi::NandChip`).
//!
//! What it does that the behavioural model (`nand.rs`) only pretends to:
//!
//! * **Channel driver.**  Every operation is the real command sequence (`00h`..`30h`, `80h`..`10h`, `60h`..`D0h`, status, set features), with its
//!   command / address cycles and data transfers.  There is no timing: an operation is done when its sequence is.
//! * **ECC.**  Each page is eight 512-byte BCH codewords (`bch.rs`, `t` from the chip's parameter page); the 32-byte out-of-band record rides in the
//!   first codeword, so a bit error in it is corrected like any other.  The parity lives in the spare area.
//! * **Read retry.**  When a page does not decode, the read is repeated at the next read level of the vendor's table (set through the vendor's
//!   feature), and the level that worked is remembered per block until the block is erased.
//! * **Multi-plane and cache operations.**  `program_multi`, `erase_multi`, `read_multi` (two planes at once), `program_stream` (cache program),
//!   `read_stream` (cache read).  The FTL does not use them yet: `NandDriver` is one page at a time.
//! * **Characterisation.**  The vendor profile (`onfi::Profile`: retry table and feature address, error model) is picked by the
//!   read ID; the parameter page is read and checked against the geometry of `config.rs` and the engine's ECC strength.
//! * **Bad blocks.**  The factory marker is read at attach.  Persistence of blocks that go bad later is `BbtNand`'s job (`bbt.rs`), which can sit on top.
//!
//! **Only a simulated chip stands behind it** (`onfi::SimChip`), and the chip is the author's idea of one: command codes from memory of ONFI, the vendor
//! parts invented.  No LDPC: see `docs/NANDCTL.md`.

use alloc::vec;
use alloc::vec::Vec;

use crate::bch::{Bch, Decoded};
use crate::config::*;
use crate::nand::{NandStats, NandStatus, Oob, PowerCutReport, ReadResult};
use crate::nand_driver::NandDriver;
use crate::onfi::*;

/// Codewords per page and data bytes in each.
const CW: usize = 8;
const CW_DATA: usize = PAGE_SIZE / CW;
/// The out-of-band record: bytes, and where its parity starts in the spare area.
const REC: usize = 32;
const MAGIC_REC: u32 = 0x4F4F_4231; // "OOB1"
/// Bytes the controller moves per page: data, record, parity of every codeword (parity bytes are known once the engine is).
const SPARE_USED_MAX: usize = REC + CW * 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum CtlError {
    /// The read ID is not a part this firmware has a profile for, or the dies disagree.
    UnknownPart,
    /// The parameter page is missing, fails its CRC, or says something the firmware cannot work with (geometry, ECC strength).
    ParameterPage,
    /// The chip cannot show its stored pages, so the controller cannot rebuild its map of the spare areas.
    NoMirror,
}

impl core::fmt::Display for CtlError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            CtlError::UnknownPart => f.write_str("unknown NAND part, or the dies disagree"),
            CtlError::ParameterPage => f.write_str("NAND parameter page missing, corrupt or unusable"),
            CtlError::NoMirror => f.write_str("the chip cannot show its stored pages"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for CtlError {}

/// Counters of the controller's own work.
#[derive(Clone, Copy, Default, Debug)]
pub struct CtlStats {
    pub retry_success: u64,
    pub ecc_fail_attempts: u64,
    pub multi_programs: u64,
    pub multi_erases: u64,
    pub multi_reads: u64,
    pub cache_programs: u64,
    pub cache_reads: u64,
}

/// One page of a cache-program or multi-plane request.
#[derive(Debug)]
pub struct PageOp<'a> {
    pub ppn: u32,
    pub data: &'a [u8],
    pub lba: u32,
    pub seq: u64,
}

#[derive(Debug)]
pub struct NandCtl<C: NandChip> {
    chips: Vec<C>,
    prof: Profile,
    bch: Bch,
    pb: usize, // parity bytes per codeword
    oob: Vec<Oob>,
    nextp: Vec<u16>,
    pe: Vec<u32>,
    mark: Vec<u8>,
    learned: Vec<u8>,
    cur_level: Vec<u8>,
    pending_grp: Option<(u32, u16, u16)>,
    /// An armed power cut: programs / erases (chip commands) left before the one it falls in.
    cut_left: Option<u32>,
    cut_gone: bool,
    rbuf: Vec<u8>,
    wbuf: Vec<u8>,
    stats: NandStats,
    pub c: CtlStats,
}

fn put32(b: &mut [u8], o: usize, v: u32) {
    b[o..o + 4].copy_from_slice(&v.to_le_bytes());
}
fn get32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

fn crc(b: &[u8]) -> u32 {
    crate::util::crc::crc32_parts(&[b])
}

fn build_record(oob: &Oob) -> [u8; REC] {
    let mut r = [0u8; REC];
    put32(&mut r, 0, MAGIC_REC);
    put32(&mut r, 4, oob.lba);
    r[8..16].copy_from_slice(&oob.seq.to_le_bytes());
    put32(&mut r, 16, oob.grp);
    r[20..22].copy_from_slice(&oob.grp_idx.to_le_bytes());
    r[22..24].copy_from_slice(&oob.grp_n.to_le_bytes());
    r[24] = 1;
    let c = crc(&r[..28]);
    put32(&mut r, 28, c);
    r
}

/// The record in a spare area: `Some(oob)` for a valid one, `None` if the bytes are not one.
fn parse_record(r: &[u8]) -> Option<Oob> {
    if get32(r, 0) != MAGIC_REC || get32(r, 28) != crc(&r[..28]) || r[24] != 1 {
        return None;
    }
    let mut seq = [0u8; 8];
    seq.copy_from_slice(&r[8..16]);
    Some(Oob {
        lba: get32(r, 4),
        seq: u64::from_le_bytes(seq),
        programmed: true,
        torn: false,
        grp: get32(r, 16),
        grp_idx: u16::from_le_bytes([r[20], r[21]]),
        grp_n: u16::from_le_bytes([r[22], r[23]]),
    })
}

fn addr5(col: usize, blk: usize, page: usize) -> [u8; 5] {
    let row = ((blk as u32) << 7) | page as u32;
    [col as u8, (col >> 8) as u8, row as u8, (row >> 8) as u8, (row >> 16) as u8]
}

fn addr3(blk: usize) -> [u8; 3] {
    let row = (blk as u32) << 7;
    [row as u8, (row >> 8) as u8, (row >> 16) as u8]
}

impl<C: NandChip> NandCtl<C> {
    /// Bring up the dies: reset, read ID, pick the profile, read and check the parameter page, scan the factory bad-block markers, rebuild the map of
    /// spare areas.
    pub fn attach(mut chips: Vec<C>) -> Result<Self, CtlError> {
        assert_eq!(chips.len(), NUM_DIES);
        let mut prof: Option<Profile> = None;
        for chip in &mut chips {
            chip.cmd(C_RESET);
            chip.cmd(C_READ_ID);
            chip.addr(&[0x00]);
            let mut id = [0u8; 5];
            chip.data_out(&mut id);
            let p = profile_for_id(&id).ok_or(CtlError::UnknownPart)?;
            if let Some(q) = prof {
                if q.id != p.id {
                    return Err(CtlError::UnknownPart);
                }
            }
            prof = Some(*p);
            // parameter page
            chip.cmd(C_PARAM_PAGE);
            chip.addr(&[0x00]);
            let mut pp = [0u8; 256];
            chip.data_out(&mut pp);
            let okc = u16::from_le_bytes([pp[254], pp[255]]) == param_crc(&pp[..254]);
            if &pp[0..4] != b"ONFI" || !okc {
                return Err(CtlError::ParameterPage);
            }
            let ps = get32(&pp, 80) as usize;
            let sp = u16::from_le_bytes([pp[84], pp[85]]) as usize;
            let ppb = get32(&pp, 92) as usize;
            let bpl = get32(&pp, 96) as usize;
            if ps != PAGE_SIZE || sp != SPARE_SIZE || ppb != PAGES_PER_BLOCK || bpl != BLOCKS_PER_DIE || pp[100] != 1 {
                return Err(CtlError::ParameterPage);
            }
            let ecc = pp[112] as usize;
            if ecc == 0 || ecc > crate::bch::MAX_T {
                return Err(CtlError::ParameterPage); // the chip wants more correction than the engine has
            }
        }
        let prof = prof.ok_or(CtlError::UnknownPart)?;
        let bch = Bch::new(prof.ecc_bits as usize);
        let pb = bch.parity_bytes();
        assert!(REC + CW * pb <= SPARE_SIZE);
        let _ = SPARE_USED_MAX;
        let mut s = NandCtl {
            chips,
            prof,
            bch,
            pb,
            oob: vec![Oob::default(); TOTAL_PAGES],
            nextp: vec![0; TOTAL_BLOCKS],
            pe: vec![0; TOTAL_BLOCKS],
            mark: vec![0xFF; TOTAL_BLOCKS],
            learned: vec![0; TOTAL_BLOCKS],
            cur_level: vec![0; NUM_DIES],
            pending_grp: None,
            cut_left: None,
            cut_gone: false,
            rbuf: vec![0; PAGE_SIZE + SPARE_SIZE],
            wbuf: vec![0; PAGE_SIZE + SPARE_SIZE],
            stats: NandStats::default(),
            c: CtlStats::default(),
        };
        // factory marker scan: read the marker byte of page 0 of every block
        for gb in 0..TOTAL_BLOCKS {
            let die = gb / BLOCKS_PER_DIE;
            let blk = gb % BLOCKS_PER_DIE;
            let chip = &mut s.chips[die];
            chip.cmd(C_READ);
            chip.addr(&addr5(PAGE_SIZE + MARKER_OFF, blk, 0));
            chip.cmd(C_READ_CONFIRM);
            let mut m = [0xFFu8];
            chip.data_out(&mut m);
            s.stats.page_senses += 1;
            if m[0] != 0xFF {
                s.mark[gb] = 0x00;
                s.stats.bad_blocks += 1;
            }
        }
        if !s.rebuild() {
            return Err(CtlError::NoMirror);
        }
        Ok(s)
    }

    #[must_use]
    pub fn profile(&self) -> &Profile {
        &self.prof
    }

    pub fn chip_mut(&mut self, die: usize) -> &mut C {
        &mut self.chips[die]
    }

    #[must_use]
    pub fn into_chips(self) -> Vec<C> {
        self.chips
    }

    /// The controller's own counters.
    #[must_use]
    pub fn ctl_stats(&self) -> CtlStats {
        self.c
    }

    /// A program or erase command is about to go to die `die`: if the armed cut falls in it, the die tears it and every other die loses power.
    fn cut_tick(&mut self, die: usize) {
        match self.cut_left {
            Some(0) => {
                self.cut_left = None;
                self.cut_gone = true;
                for (d, c) in self.chips.iter_mut().enumerate() {
                    if d == die {
                        c.arm_cut(0);
                    } else {
                        c.power_gone();
                    }
                }
            }
            Some(k) => self.cut_left = Some(k - 1),
            None => {}
        }
    }

    fn split(ppn: u32) -> (usize, usize, usize, usize) {
        let gb = ppn as usize / PAGES_PER_BLOCK;
        (gb, gb / BLOCKS_PER_DIE, gb % BLOCKS_PER_DIE, ppn as usize % PAGES_PER_BLOCK)
    }

    /// Bytes of a page image on the bus: data, record, parity.
    fn img_len(&self) -> usize {
        PAGE_SIZE + REC + CW * self.pb
    }

    // ---- mirror of the spare areas ----

    /// Rebuild the RAM map (spare records, next page, erase counts) from what the chips store.  `false` if a chip cannot show its pages.
    fn rebuild(&mut self) -> bool {
        let mut data = vec![0u8; PAGE_SIZE];
        let mut spare = vec![0u8; SPARE_SIZE];
        for gb in 0..TOTAL_BLOCKS {
            let (die, blk) = (gb / BLOCKS_PER_DIE, gb % BLOCKS_PER_DIE);
            self.pe[gb] = self.chips[die].pe_cycles(blk);
            let mut next = PAGES_PER_BLOCK;
            for page in 0..PAGES_PER_BLOCK {
                if !self.chips[die].peek(blk, page, &mut data, &mut spare) {
                    return false;
                }
                let ppn = gb * PAGES_PER_BLOCK + page;
                let used = REC + CW * self.pb;
                if spare[..used].iter().all(|&b| b == 0xFF) {
                    self.oob[ppn] = Oob::default();
                    next = next.min(page);
                } else {
                    match parse_record(&spare[..REC]) {
                        Some(o) => self.oob[ppn] = o,
                        None => self.oob[ppn] = Oob { programmed: true, torn: true, ..Oob::default() },
                    }
                }
            }
            // pages are programmed in order, so the first erased page ends the programmed run; a block with a hole is a torn erase: full
            self.nextp[gb] = next as u16;
        }
        true
    }

    // ---- ECC ----

    /// Decode the raw page image in `rb` in place.  `Some((worst codeword's corrected bits, total corrected bits, page was erased))`, or `None` if it does not decode.
    fn decode(&self, rb: &mut [u8]) -> Option<(u32, u32, bool)> {
        let pb = self.pb;
        let used = REC + CW * pb;
        if rb[PAGE_SIZE..PAGE_SIZE + used].iter().all(|&b| b == 0xFF) {
            // an erased page: no parity.  A few stuck zeros are tolerated (they are what an erased page's own errors look like).
            let zeros: u32 = rb[..PAGE_SIZE].iter().map(|b| b.count_zeros()).sum();
            if zeros <= 64 {
                rb[..PAGE_SIZE].fill(0xFF);
                return Some((zeros / CW as u32, zeros, true));
            }
            return None;
        }
        let mut worst = 0u32;
        let mut total = 0u32;
        for k in 0..CW {
            let po = PAGE_SIZE + REC + k * pb;
            let mut par = [0u8; 16];
            par[..pb].copy_from_slice(&rb[po..po + pb]);
            let r = if k == 0 {
                let mut tmp = [0u8; CW_DATA + REC];
                tmp[..CW_DATA].copy_from_slice(&rb[..CW_DATA]);
                tmp[CW_DATA..].copy_from_slice(&rb[PAGE_SIZE..PAGE_SIZE + REC]);
                let r = self.bch.decode(&mut tmp, &mut par);
                rb[..CW_DATA].copy_from_slice(&tmp[..CW_DATA]);
                rb[PAGE_SIZE..PAGE_SIZE + REC].copy_from_slice(&tmp[CW_DATA..]);
                r
            } else {
                self.bch.decode(&mut rb[k * CW_DATA..(k + 1) * CW_DATA], &mut par)
            };
            match r {
                Decoded::Corrected(n) => {
                    worst = worst.max(n);
                    total += n;
                }
                Decoded::Uncorrectable => return None,
            }
            rb[po..po + pb].copy_from_slice(&par[..pb]);
        }
        Some((worst, total, false))
    }

    /// The page image to program: data, record, parity of each codeword, the rest ones.
    fn build_image(&self, img: &mut [u8], data: &[u8], oob: &Oob) {
        img.fill(0xFF);
        img[..PAGE_SIZE].copy_from_slice(&data[..PAGE_SIZE]);
        let rec = build_record(oob);
        img[PAGE_SIZE..PAGE_SIZE + REC].copy_from_slice(&rec);
        let pb = self.pb;
        for k in 0..CW {
            let po = PAGE_SIZE + REC + k * pb;
            let mut par = [0u8; 16];
            if k == 0 {
                let mut tmp = [0u8; CW_DATA + REC];
                tmp[..CW_DATA].copy_from_slice(&data[..CW_DATA]);
                tmp[CW_DATA..].copy_from_slice(&rec);
                self.bch.encode(&tmp, &mut par);
            } else {
                self.bch.encode(&data[k * CW_DATA..(k + 1) * CW_DATA], &mut par);
            }
            img[po..po + pb].copy_from_slice(&par[..pb]);
        }
    }

    // ---- read ----

    fn set_level(&mut self, die: usize, level: u8) {
        if self.cur_level[die] == level {
            return;
        }
        let (feat, tbl) = (self.prof.retry_feature, self.prof.retry_table[level as usize]);
        let chip = &mut self.chips[die];
        chip.cmd(C_SET_FEATURES);
        chip.addr(&[feat]);
        chip.data_in(&tbl);
        self.cur_level[die] = level;
    }

    /// One sense of a page at a read level: the raw image lands in `rb`.
    fn sense(&mut self, die: usize, blk: usize, page: usize, level: u8, rb: &mut [u8]) {
        let n = self.img_len();
        self.set_level(die, level);
        let chip = &mut self.chips[die];
        chip.cmd(C_READ);
        chip.addr(&addr5(0, blk, page));
        chip.cmd(C_READ_CONFIRM);
        chip.data_out(&mut rb[..n]);
        self.stats.page_senses += 1;
    }

    /// Read one page with ECC and read retry.
    fn read_page(&mut self, ppn: u32, buf: &mut [u8]) -> ReadResult {
        let (gb, die, blk, page) = Self::split(ppn);
        let mut rb = core::mem::take(&mut self.rbuf);
        let levels = self.prof.retry_table.len() as u8;
        let first = self.learned[gb].min(levels - 1);
        let mut result = None;
        for attempt in 0..levels {
            let level = if attempt == 0 { first } else {
                // then the others in order, skipping the one tried first
                let l = attempt - 1;
                if l >= first { attempt } else { l }
            };
            self.sense(die, blk, page, level, &mut rb);
            match self.decode(&mut rb) {
                Some((bits, total, erased)) => {
                    if attempt > 0 {
                        self.stats.read_retries += u64::from(attempt);
                        self.c.retry_success += 1;
                        self.learned[gb] = level;
                    }
                    if bits > 0 && !erased {
                        self.stats.ecc_corrected_pages += 1;
                        self.stats.ecc_corrected_bits += u64::from(total);
                    }
                    result = Some(bits);
                    break;
                }
                None => self.c.ecc_fail_attempts += 1,
            }
        }
        let r = match result {
            Some(bits) => {
                buf[..PAGE_SIZE].copy_from_slice(&rb[..PAGE_SIZE]);
                ReadResult { status: NandStatus::Ok, corrected_bits: bits }
            }
            None => {
                self.stats.read_retries += u64::from(levels) - 1;
                self.stats.uncorrectable += 1;
                buf[..PAGE_SIZE].fill(0);
                ReadResult { status: NandStatus::Uncorrectable, corrected_bits: 0 }
            }
        };
        self.rbuf = rb;
        r
    }

    // ---- program ----

    fn finish_program(&mut self, ppn: u32, lba: u32, seq: u64, failed: bool) {
        let gb = ppn as usize / PAGES_PER_BLOCK;
        self.nextp[gb] += 1; // the page is consumed even on failure
        self.stats.page_progs += 1;
        if failed {
            self.stats.program_fails += 1;
        } else {
            let (grp, grp_idx, grp_n) = self.pending_grp.take().unwrap_or((0, 0, 0));
            self.oob[ppn as usize] = Oob { lba, seq, programmed: true, torn: false, grp, grp_idx, grp_n };
        }
    }

    fn take_oob(&mut self, lba: u32, seq: u64) -> Oob {
        let (grp, grp_idx, grp_n) = self.pending_grp.unwrap_or((0, 0, 0));
        Oob { lba, seq, programmed: true, torn: false, grp, grp_idx, grp_n }
    }

    fn program_page(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64) -> NandStatus {
        let (gb, die, blk, page) = Self::split(ppn);
        if self.mark[gb] != 0xFF {
            return NandStatus::BadBlock;
        }
        assert_eq!(page, self.nextp[gb] as usize, "NAND: pages must be programmed in order");
        let n = self.img_len();
        let mut wb = core::mem::take(&mut self.wbuf);
        let oob = self.take_oob(lba, seq);
        self.build_image(&mut wb[..n], data, &oob);
        self.cut_tick(die);
        let chip = &mut self.chips[die];
        chip.cmd(C_PROGRAM);
        chip.addr(&addr5(0, blk, page));
        chip.data_in(&wb[..n]);
        chip.cmd(C_PROGRAM_CONFIRM);
        let failed = chip.status() & ST_FAIL != 0;
        self.wbuf = wb;
        self.finish_program(ppn, lba, seq, failed);
        if failed { NandStatus::ProgramFail } else { NandStatus::Ok }
    }

    fn erase_block(&mut self, gb: usize) -> NandStatus {
        if self.mark[gb] != 0xFF {
            return NandStatus::BadBlock;
        }
        let (die, blk) = (gb / BLOCKS_PER_DIE, gb % BLOCKS_PER_DIE);
        self.cut_tick(die);
        let chip = &mut self.chips[die];
        chip.cmd(C_ERASE);
        chip.addr(&addr3(blk));
        chip.cmd(C_ERASE_CONFIRM);
        let failed = chip.status() & ST_FAIL != 0;
        self.after_erase(gb, failed);
        if failed { NandStatus::EraseFail } else { NandStatus::Ok }
    }

    fn after_erase(&mut self, gb: usize, failed: bool) {
        self.pe[gb] += 1;
        self.nextp[gb] = 0;
        self.learned[gb] = 0;
        for p in 0..PAGES_PER_BLOCK {
            self.oob[gb * PAGES_PER_BLOCK + p] = Oob::default();
        }
        if failed {
            self.stats.erase_fails += 1;
            self.mark[gb] = 0xF0;
            self.stats.bad_blocks += 1;
        } else {
            self.stats.block_erases += 1;
        }
    }

    // ---- multi-plane and cache operations ----

    /// Program two pages, one in each plane of a die, with one program command.  Both must be page `p` of blocks in different planes of the same
    /// die, each the next page of its block.  `ProgramFail` means at least one of them failed.
    pub fn program_multi(&mut self, a: PageOp<'_>, b: PageOp<'_>) -> NandStatus {
        let (gba, die, blka, pa) = Self::split(a.ppn);
        let (gbb, dieb, blkb, pb) = Self::split(b.ppn);
        assert!(self.prof.multi_plane && die == dieb && blka & 1 != blkb & 1 && pa == pb, "multi-plane program: same die, other plane, same page");
        if self.mark[gba] != 0xFF || self.mark[gbb] != 0xFF {
            return NandStatus::BadBlock;
        }
        assert!(pa == self.nextp[gba] as usize && pb == self.nextp[gbb] as usize, "NAND: pages must be programmed in order");
        let n = self.img_len();
        let mut wb = core::mem::take(&mut self.wbuf);
        let mut grp = self.pending_grp;
        self.cut_tick(die); // the pair is one program command
        for (i, op) in [&a, &b].into_iter().enumerate() {
            let oob = { let (g, gi, gn) = grp.unwrap_or((0, 0, 0)); Oob { lba: op.lba, seq: op.seq, programmed: true, torn: false, grp: g, grp_idx: gi, grp_n: gn } };
            self.build_image(&mut wb[..n], op.data, &oob);
            let (_, _, blk, page) = Self::split(op.ppn);
            let chip = &mut self.chips[die];
            chip.cmd(C_PROGRAM);
            chip.addr(&addr5(0, blk, page));
            chip.data_in(&wb[..n]);
            chip.cmd(if i == 0 { C_PROGRAM_MP } else { C_PROGRAM_CONFIRM });
            if i == 0 {
                if let Some((_, gi, _)) = grp.as_mut() {
                    *gi += 1; // the second page of the pair is the next of the group
                }
            }
        }
        self.wbuf = wb;
        let failed = self.chips[die].status() & ST_FAIL != 0;
        // the pair is accounted as two programs; the group tag (if any) covers the first page, the second takes the next index
        let g0 = self.pending_grp;
        self.finish_program(a.ppn, a.lba, a.seq, failed);
        self.pending_grp = g0.map(|(g, i, n)| (g, i + 1, n));
        self.finish_program(b.ppn, b.lba, b.seq, failed);
        self.c.multi_programs += 1;
        if failed { NandStatus::ProgramFail } else { NandStatus::Ok }
    }

    /// Erase two blocks of different planes of one die with one erase command.
    pub fn erase_multi(&mut self, gba: usize, gbb: usize) -> NandStatus {
        let (die, blka) = (gba / BLOCKS_PER_DIE, gba % BLOCKS_PER_DIE);
        let (dieb, blkb) = (gbb / BLOCKS_PER_DIE, gbb % BLOCKS_PER_DIE);
        assert!(self.prof.multi_plane && die == dieb && blka & 1 != blkb & 1, "multi-plane erase: same die, other plane");
        if self.mark[gba] != 0xFF || self.mark[gbb] != 0xFF {
            return NandStatus::BadBlock;
        }
        self.cut_tick(die);
        let chip = &mut self.chips[die];
        chip.cmd(C_ERASE);
        chip.addr(&addr3(blka));
        chip.cmd(C_ERASE);
        chip.addr(&addr3(blkb));
        chip.cmd(C_ERASE_CONFIRM);
        let failed = chip.status() & ST_FAIL != 0;
        self.after_erase(gba, failed);
        self.after_erase(gbb, failed);
        self.c.multi_erases += 1;
        if failed { NandStatus::EraseFail } else { NandStatus::Ok }
    }

    /// Cache program: consecutive pages of one block, one cache-program command each and a program command for the last.
    pub fn program_stream(&mut self, pages: &[PageOp<'_>]) -> NandStatus {
        assert!(self.prof.cache_ops && !pages.is_empty());
        let (gb, die, blk, p0) = Self::split(pages[0].ppn);
        if self.mark[gb] != 0xFF {
            return NandStatus::BadBlock;
        }
        assert_eq!(p0, self.nextp[gb] as usize, "NAND: pages must be programmed in order");
        let n = self.img_len();
        let mut wb = core::mem::take(&mut self.wbuf);
        for (i, op) in pages.iter().enumerate() {
            assert_eq!(op.ppn, pages[0].ppn + i as u32, "cache program: consecutive pages of one block");
            let oob = self.take_oob(op.lba, op.seq);
            self.build_image(&mut wb[..n], op.data, &oob);
            let last = i + 1 == pages.len();
            self.cut_tick(die); // each page's (cache) program command
            let chip = &mut self.chips[die];
            chip.cmd(C_PROGRAM);
            chip.addr(&addr5(0, blk, p0 + i));
            chip.data_in(&wb[..n]);
            chip.cmd(if last { C_PROGRAM_CONFIRM } else { C_PROGRAM_CACHE });
        }
        self.wbuf = wb;
        let failed = self.chips[die].status() & ST_FAIL != 0;
        for op in pages {
            self.finish_program(op.ppn, op.lba, op.seq, failed);
        }
        self.c.cache_programs += 1;
        if failed { NandStatus::ProgramFail } else { NandStatus::Ok }
    }

    /// Read two pages, one per plane of a die, with one read command.
    pub fn read_multi(&mut self, a: u32, b: u32, out_a: &mut [u8], out_b: &mut [u8]) -> (ReadResult, ReadResult) {
        let (_, die, blka, pa) = Self::split(a);
        let (_, dieb, blkb, pbb) = Self::split(b);
        assert!(self.prof.multi_plane && die == dieb && blka & 1 != blkb & 1 && pa == pbb, "multi-plane read: same die, other plane, same page");
        let n = self.img_len();
        self.set_level(die, 0);
        let chip = &mut self.chips[die];
        chip.cmd(C_READ);
        chip.addr(&addr5(0, blka, pa));
        chip.cmd(C_READ_MP);
        chip.cmd(C_READ);
        chip.addr(&addr5(0, blkb, pa));
        chip.cmd(C_READ_CONFIRM);
        self.stats.page_senses += 2;
        let mut rb = core::mem::take(&mut self.rbuf);
        let mut res = [ReadResult { status: NandStatus::Uncorrectable, corrected_bits: 0 }; 2];
        for (i, (blk, out)) in [(blka, &mut *out_a), (blkb, &mut *out_b)].into_iter().enumerate() {
            let chip = &mut self.chips[die];
            chip.cmd(C_COL_CHANGE_MP);
            chip.addr(&addr5(0, blk, pa));
            chip.cmd(C_COL_CONFIRM);
            chip.data_out(&mut rb[..n]);
            if let Some((bits, _, _)) = self.decode(&mut rb) {
                out[..PAGE_SIZE].copy_from_slice(&rb[..PAGE_SIZE]);
                res[i] = ReadResult { status: NandStatus::Ok, corrected_bits: bits };
            }
        }
        self.rbuf = rb;
        self.c.multi_reads += 1;
        (res[0], res[1])
    }

    /// Cache read of `n` consecutive pages of one block starting at `ppn`.  A page that does not decode is read again with the full retry
    /// procedure.
    pub fn read_stream(&mut self, ppn: u32, n: usize, out: &mut [u8]) -> NandStatus {
        assert!(self.prof.cache_ops && n >= 1 && out.len() >= n * PAGE_SIZE);
        let (_, die, blk, p0) = Self::split(ppn);
        assert!(p0 + n <= PAGES_PER_BLOCK);
        let len = self.img_len();
        self.set_level(die, 0);
        let chip = &mut self.chips[die];
        chip.cmd(C_READ);
        chip.addr(&addr5(0, blk, p0));
        chip.cmd(C_READ_CONFIRM);
        self.stats.page_senses += 1;
        let mut rb = core::mem::take(&mut self.rbuf);
        let mut status = NandStatus::Ok;
        let mut redo: Vec<usize> = Vec::new();
        for i in 0..n {
            let last = i + 1 == n;
            let chip = &mut self.chips[die];
            chip.cmd(if last { C_READ_CACHE_END } else { C_READ_CACHE_SEQ });
            if !last {
                self.stats.page_senses += 1;
            }
            self.chips[die].data_out(&mut rb[..len]);
            match self.decode(&mut rb) {
                Some(_) => out[i * PAGE_SIZE..(i + 1) * PAGE_SIZE].copy_from_slice(&rb[..PAGE_SIZE]),
                None => redo.push(i),
            }
            self.c.cache_reads += 1;
        }
        self.rbuf = rb;
        for i in redo {
            let mut page = vec![0u8; PAGE_SIZE];
            if self.read_page(ppn + i as u32, &mut page).status != NandStatus::Ok {
                status = NandStatus::Uncorrectable;
            }
            out[i * PAGE_SIZE..(i + 1) * PAGE_SIZE].copy_from_slice(&page);
        }
        status
    }
}

#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
impl<C: NandChip> NandDriver for NandCtl<C> {
    fn kind(&self) -> &'static str {
        "flash controller over raw NAND chips (BCH ECC, read retry)"
    }
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadResult {
        self.read_page(ppn, buf)
    }

    async fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64) -> NandStatus {
        self.program_page(ppn, data, lba, seq)
    }

    async fn erase(&mut self, gb: usize) -> NandStatus {
        self.erase_block(gb)
    }

    async fn peek(&mut self, ppn: u32, buf: &mut [u8]) {
        let (_, die, blk, page) = Self::split(ppn);
        let mut spare = [0u8; SPARE_SIZE];
        self.chips[die].peek(blk, page, &mut buf[..PAGE_SIZE], &mut spare);
    }

    fn oob(&self, ppn: u32) -> &Oob {
        &self.oob[ppn as usize]
    }

    fn is_bad(&self, gb: usize) -> bool {
        self.mark[gb] != 0xFF
    }

    fn pe_cycles(&self, gb: usize) -> u32 {
        self.pe[gb]
    }

    fn next_page(&self, gb: usize) -> usize {
        self.nextp[gb] as usize
    }

    fn stats(&self) -> &NandStats {
        &self.stats
    }

    fn stats_reset(&mut self) {
        let bad = self.stats.bad_blocks;
        self.stats = NandStats::default();
        self.stats.bad_blocks = bad;
    }

    fn power_cut(&mut self) -> PowerCutReport {
        let mut r = PowerCutReport::default();
        for c in &mut self.chips {
            let (tp, rp, te) = c.power_cut();
            r.torn_programs += tp;
            r.reverted_programs += rp;
            r.torn_erases += te;
            c.power_on();
        }
        self.cut_left = None;
        self.cut_gone = false;
        self.cur_level.fill(0);
        self.rebuild();
        r
    }

    /// Arm a power cut after `n` more program / erase commands (a multi-plane one counts once, a cache program once per page).
    fn arm_cut(&mut self, n: u32) {
        self.cut_left = Some(n);
        self.cut_gone = false;
    }
    fn cut_gone(&self) -> bool {
        self.cut_gone
    }

    fn tag_next_program(&mut self, id: u32, idx: u16, n: u16) {
        self.pending_grp = Some((id, idx, n));
    }

    fn block_marker(&self, gb: usize) -> u8 {
        self.mark[gb]
    }

    async fn mark_block_bad(&mut self, gb: usize) {
        if self.mark[gb] == 0xFF {
            self.mark[gb] = 0xF0;
            self.stats.bad_blocks += 1;
        }
    }

    fn inject_read_errors(&mut self, ppn: u32, bits: u16) {
        let (_, die, blk, page) = Self::split(ppn);
        self.chips[die].inject_read_errors(blk, page, bits);
    }

    fn inject_program_fail(&mut self, gb: usize) {
        self.chips[gb / BLOCKS_PER_DIE].inject_program_fail(gb % BLOCKS_PER_DIE);
    }

    fn set_endurance(&mut self, pe_cycles: u32) {
        for c in &mut self.chips {
            c.set_endurance(pe_cycles);
        }
    }
}
