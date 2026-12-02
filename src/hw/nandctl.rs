//! A NAND flash controller: the layer between the FTL (`NandDriver`) and NAND chips driven at command level (`onfi::NandChip`).
//!
//! What it does that the behavioural model (`nand.rs`) only pretends to:
//!
//! * **Channel driver.**  Every operation is the real command sequence (`00h`..`30h`, `80h`..`10h`, `60h`..`D0h`, status, set features), with its
//!   command / address cycles and data transfers booked on the channel's bus schedule, so dies of one channel share the bus and overlap their array
//!   times.  `profile.toggle` selects the Toggle-mode cycle time; the command set is the same here.
//! * **ECC.**  Each page is eight 512-byte BCH codewords (`bch.rs`, `t` from the chip's parameter page); the 32-byte out-of-band record rides in the
//!   first codeword, so a bit error in it is corrected like any other.  The parity lives in the spare area.
//! * **Read retry.**  When a page does not decode, the read is repeated at the next read level of the vendor's table (set through the vendor's
//!   feature), and the level that worked is remembered per block until the block is erased.
//! * **Program / erase suspend.**  A read that arrives while a long erase is running suspends it, reads, and resumes it (programs are not suspended: the
//!   completion time already given to the caller would be wrong).
//! * **Multi-plane and cache operations.**  `program_multi`, `erase_multi`, `read_multi` (two planes at once), `program_stream` (cache program),
//!   `read_stream` (cache read).  The FTL does not use them yet: `NandDriver` is one page at a time.
//! * **Characterisation.**  The vendor profile (`onfi::Profile`: timings, retry table and feature address, suspend codes, error model) is picked by the
//!   read ID; the parameter page is read and checked against the geometry of `config.rs` and the engine's ECC strength.
//! * **Bad blocks.**  The factory marker is read at attach.  Persistence of blocks that go bad later is `BbtNand`'s job (`bbt.rs`), which can sit on top.
//!
//! **Only a simulated chip stands behind it** (`onfi::SimChip`), and the chip is the author's idea of one: command codes from memory of ONFI, the vendor
//! parts invented.  No LDPC: see `docs/NANDCTL.md`.

use alloc::vec;
use alloc::vec::Vec;

use crate::bch::{Bch, Decoded};
use crate::config::*;
use crate::nand::{die_to_ch, Chan, NandStats, NandStatus, Oob, PowerCutReport, ReadResult};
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
pub enum CtlError {
    /// The read ID is not a part this firmware has a profile for, or the dies disagree.
    UnknownPart,
    /// The parameter page is missing, fails its CRC, or says something the firmware cannot work with (geometry, ECC strength).
    ParameterPage,
    /// The chip cannot show its stored pages, so the controller cannot rebuild its map of the spare areas.
    NoMirror,
}

/// Counters of the controller's own work.
#[derive(Clone, Copy, Default, Debug)]
pub struct CtlStats {
    pub retry_success: u64,
    pub ecc_fail_attempts: u64,
    pub suspends: u64,
    pub multi_programs: u64,
    pub multi_erases: u64,
    pub multi_reads: u64,
    pub cache_programs: u64,
    pub cache_reads: u64,
    pub bus_ns: u64,
}

/// Policy.
#[derive(Clone, Copy, Debug)]
pub struct CtlOpts {
    /// Suspend a running erase for a read that would otherwise wait for it.
    pub suspend_reads: bool,
    /// ... but only when at least this much of the erase is left.
    pub suspend_min_ns: u64,
}

impl Default for CtlOpts {
    fn default() -> Self {
        CtlOpts { suspend_reads: true, suspend_min_ns: 200_000 }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum OpKind {
    Prog,
    Erase,
}

/// One page of a cache-program or multi-plane request.
pub struct PageOp<'a> {
    pub ppn: u32,
    pub data: &'a [u8],
    pub lba: u32,
    pub seq: u64,
}

pub struct NandCtl<C: NandChip> {
    chips: Vec<C>,
    prof: Profile,
    bch: Bch,
    pb: usize, // parity bytes per codeword
    chan: [Chan; NUM_CHANNELS],
    oob: Vec<Oob>,
    nextp: Vec<u16>,
    pe: Vec<u32>,
    mark: Vec<u8>,
    learned: Vec<u8>,
    cur_level: Vec<u8>,
    die_op: Vec<Option<(OpKind, u64, u64)>>, // kind, start, end of the last long operation
    pending_grp: Option<(u32, u16, u16)>,
    rbuf: Vec<u8>,
    wbuf: Vec<u8>,
    stats: NandStats,
    pub c: CtlStats,
    pub opts: CtlOpts,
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
    /// spare areas.  Returns the controller and the time the bring-up ended.
    pub fn attach(mut chips: Vec<C>, t: u64) -> Result<(Self, u64), CtlError> {
        assert_eq!(chips.len(), NUM_DIES);
        let tm = t;
        let mut prof: Option<Profile> = None;
        let mut t_end = t;
        for (die, chip) in chips.iter_mut().enumerate() {
            let ch = die_to_ch(die);
            let _ = ch;
            chip.cmd(C_RESET, tm);
            let ready = chip.array_ready_at();
            chip.cmd(C_READ_ID, ready);
            chip.addr(&[0x00], ready);
            let mut id = [0u8; 5];
            chip.data_out(&mut id, ready);
            let p = profile_for_id(&id).ok_or(CtlError::UnknownPart)?;
            if let Some(q) = prof {
                if q.id != p.id {
                    return Err(CtlError::UnknownPart);
                }
            }
            prof = Some(*p);
            // parameter page
            chip.cmd(C_PARAM_PAGE, ready);
            chip.addr(&[0x00], ready);
            let mut pp = [0u8; 256];
            chip.data_out(&mut pp, ready);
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
            t_end = t_end.max(ready + 3 * (p.cycle_ns * 4 + xfer_ns(256, CHANNEL_MBPS)));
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
            chan: [Chan::new(); NUM_CHANNELS],
            oob: vec![Oob::default(); TOTAL_PAGES],
            nextp: vec![0; TOTAL_BLOCKS],
            pe: vec![0; TOTAL_BLOCKS],
            mark: vec![0xFF; TOTAL_BLOCKS],
            learned: vec![0; TOTAL_BLOCKS],
            cur_level: vec![0; NUM_DIES],
            die_op: vec![None; NUM_DIES],
            pending_grp: None,
            rbuf: vec![0; PAGE_SIZE + SPARE_SIZE],
            wbuf: vec![0; PAGE_SIZE + SPARE_SIZE],
            stats: NandStats::default(),
            c: CtlStats::default(),
            opts: CtlOpts::default(),
        };
        // factory marker scan: read the marker byte of page 0 of every block (a timed read each)
        for gb in 0..TOTAL_BLOCKS {
            let die = gb / BLOCKS_PER_DIE;
            let blk = gb % BLOCKS_PER_DIE;
            let ch = die_to_ch(die);
            let ready = t_end.max(s.chips[die].array_ready_at());
            let e = s.book(ch, ready, s.cyc(7));
            let chip = &mut s.chips[die];
            chip.cmd(C_READ, e);
            chip.addr(&addr5(PAGE_SIZE + MARKER_OFF, blk, 0), e);
            chip.cmd(C_READ_CONFIRM, e);
            let r = chip.array_ready_at();
            let e2 = s.book(ch, r, s.xfer(1));
            let mut m = [0xFFu8];
            s.chips[die].data_out(&mut m, e2);
            s.stats.page_senses += 1;
            if m[0] != 0xFF {
                s.mark[gb] = 0x00;
                s.stats.bad_blocks += 1;
            }
            if blk == BLOCKS_PER_DIE - 1 {
                t_end = t_end.max(e2);
            }
        }
        if !s.rebuild() {
            return Err(CtlError::NoMirror);
        }
        for d in 0..NUM_DIES {
            t_end = t_end.max(s.chips[d].array_ready_at());
        }
        Ok((s, t_end))
    }

    pub fn profile(&self) -> &Profile {
        &self.prof
    }

    pub fn chip_mut(&mut self, die: usize) -> &mut C {
        &mut self.chips[die]
    }

    pub fn into_chips(self) -> Vec<C> {
        self.chips
    }

    /// The bus time of the bring-up and every operation so far, for reporting.
    pub fn ctl_stats(&self) -> CtlStats {
        self.c
    }

    // ---- bus ----

    fn cyc(&self, n: u64) -> u64 {
        n * self.prof.cycle_ns
    }

    fn xfer(&self, bytes: usize) -> u64 {
        xfer_ns(bytes, CHANNEL_MBPS)
    }

    /// Book `dur` on channel `ch` no earlier than `ready`; returns the end.
    fn book(&mut self, ch: usize, ready: u64, dur: u64) -> u64 {
        let s = self.chan[ch].reserve(ready, dur);
        self.c.bus_ns += dur;
        s + dur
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

    fn set_level(&mut self, die: usize, level: u8, ready: u64) -> u64 {
        if self.cur_level[die] == level {
            return ready;
        }
        let ch = die_to_ch(die);
        let e = self.book(ch, ready, self.cyc(3) + self.xfer(4));
        let (feat, tbl) = (self.prof.retry_feature, self.prof.retry_table[level as usize]);
        let chip = &mut self.chips[die];
        chip.cmd(C_SET_FEATURES, e);
        chip.addr(&[feat], e);
        chip.data_in(&tbl, e);
        self.cur_level[die] = level;
        e.max(chip.array_ready_at()) + 1_000 // tFEAT, invented
    }

    /// One sense of a page at a read level: the raw image lands in `rb`; returns when the transfer ended.
    fn sense(&mut self, die: usize, blk: usize, page: usize, level: u8, t: u64, rb: &mut [u8]) -> u64 {
        let ch = die_to_ch(die);
        let n = self.img_len();
        let mut tm = t.max(self.chips[die].array_ready_at());
        let mut suspended = false;
        if let (true, true, Some((OpKind::Erase, start, end))) = (self.opts.suspend_reads, self.prof.suspend, self.die_op[die]) {
            if t >= start && end > t + self.opts.suspend_min_ns && self.chips[die].array_ready_at() == end {
                let e = self.book(ch, t, self.cyc(1));
                self.chips[die].cmd(self.prof.cmd_suspend, e);
                tm = e.max(self.chips[die].array_ready_at());
                suspended = true;
                self.c.suspends += 1;
            }
        }
        tm = self.set_level(die, level, tm);
        let e = self.book(ch, tm, self.cyc(7));
        let chip = &mut self.chips[die];
        chip.cmd(C_READ, e);
        chip.addr(&addr5(0, blk, page), e);
        chip.cmd(C_READ_CONFIRM, e);
        let ready = chip.array_ready_at();
        let e2 = self.book(ch, ready, self.xfer(n));
        self.chips[die].data_out(&mut rb[..n], e2);
        self.stats.page_senses += 1;
        let mut end = e2;
        if suspended {
            let e3 = self.book(ch, e2, self.cyc(1));
            self.chips[die].cmd(self.prof.cmd_resume, e3);
            let resumed = self.chips[die].array_ready_at();
            if let Some(op) = self.die_op[die].as_mut() {
                op.2 = resumed;
            }
            end = e3;
        }
        end
    }

    /// Read one page with ECC and read retry.
    fn read_page(&mut self, ppn: u32, buf: &mut [u8], t: u64) -> ReadResult {
        let (gb, die, blk, page) = Self::split(ppn);
        let mut rb = core::mem::take(&mut self.rbuf);
        let levels = self.prof.retry_table.len() as u8;
        let first = self.learned[gb].min(levels - 1);
        let mut tm = t;
        let mut result = None;
        for attempt in 0..levels {
            let level = if attempt == 0 { first } else {
                // then the others in order, skipping the one tried first
                let l = attempt - 1;
                if l >= first { attempt } else { l }
            };
            tm = self.sense(die, blk, page, level, tm, &mut rb);
            tm += ECC_DECODE_NS;
            match self.decode(&mut rb) {
                Some((bits, total, erased)) => {
                    if attempt > 0 {
                        self.stats.read_retries += attempt as u64;
                        self.c.retry_success += 1;
                        self.learned[gb] = level;
                    }
                    if bits > 0 && !erased {
                        self.stats.ecc_corrected_pages += 1;
                        self.stats.ecc_corrected_bits += total as u64;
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
                ReadResult { done: tm, status: NandStatus::Ok, corrected_bits: bits }
            }
            None => {
                self.stats.read_retries += levels as u64 - 1;
                self.stats.uncorrectable += 1;
                buf[..PAGE_SIZE].fill(0);
                ReadResult { done: tm, status: NandStatus::Uncorrectable, corrected_bits: 0 }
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

    fn program_page(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64, t: u64) -> (u64, NandStatus) {
        let (gb, die, blk, page) = Self::split(ppn);
        if self.mark[gb] != 0xFF {
            return (t, NandStatus::BadBlock);
        }
        assert_eq!(page, self.nextp[gb] as usize, "NAND: pages must be programmed in order");
        let n = self.img_len();
        let mut wb = core::mem::take(&mut self.wbuf);
        let oob = self.take_oob(lba, seq);
        self.build_image(&mut wb[..n], data, &oob);
        let ch = die_to_ch(die);
        let ready = t.max(self.chips[die].array_ready_at());
        let e = self.book(ch, ready, self.cyc(7) + self.xfer(n));
        let chip = &mut self.chips[die];
        chip.cmd(C_PROGRAM, e);
        chip.addr(&addr5(0, blk, page), e);
        chip.data_in(&wb[..n], e);
        chip.cmd(C_PROGRAM_CONFIRM, e);
        let done = chip.array_ready_at();
        self.die_op[die] = Some((OpKind::Prog, e, done));
        self.wbuf = wb;
        let e2 = self.book(ch, done, self.cyc(2) + self.xfer(1)); // status
        let failed = self.chips[die].status(done) & ST_FAIL != 0;
        self.finish_program(ppn, lba, seq, failed);
        (e2, if failed { NandStatus::ProgramFail } else { NandStatus::Ok })
    }

    fn erase_block(&mut self, gb: usize, t: u64) -> (u64, NandStatus) {
        if self.mark[gb] != 0xFF {
            return (t, NandStatus::BadBlock);
        }
        let (die, blk) = (gb / BLOCKS_PER_DIE, gb % BLOCKS_PER_DIE);
        let ch = die_to_ch(die);
        let ready = t.max(self.chips[die].array_ready_at());
        let e = self.book(ch, ready, self.cyc(5));
        let chip = &mut self.chips[die];
        chip.cmd(C_ERASE, e);
        chip.addr(&addr3(blk), e);
        chip.cmd(C_ERASE_CONFIRM, e);
        let done = chip.array_ready_at();
        self.die_op[die] = Some((OpKind::Erase, e, done));
        let e2 = self.book(ch, done, self.cyc(2) + self.xfer(1));
        let failed = self.chips[die].status(done) & ST_FAIL != 0;
        self.after_erase(gb, failed);
        (e2, if failed { NandStatus::EraseFail } else { NandStatus::Ok })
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

    /// Program two pages, one in each plane of a die, with one array time.  Both must be page `p` of blocks in different planes of the same die, each
    /// the next page of its block.  `ProgramFail` means at least one of them failed.
    pub fn program_multi(&mut self, a: PageOp<'_>, b: PageOp<'_>, t: u64) -> (u64, NandStatus) {
        let (gba, die, blka, pa) = Self::split(a.ppn);
        let (gbb, dieb, blkb, pb) = Self::split(b.ppn);
        assert!(self.prof.multi_plane && die == dieb && blka & 1 != blkb & 1 && pa == pb, "multi-plane program: same die, other plane, same page");
        if self.mark[gba] != 0xFF || self.mark[gbb] != 0xFF {
            return (t, NandStatus::BadBlock);
        }
        assert!(pa == self.nextp[gba] as usize && pb == self.nextp[gbb] as usize, "NAND: pages must be programmed in order");
        let n = self.img_len();
        let ch = die_to_ch(die);
        let mut wb = core::mem::take(&mut self.wbuf);
        let mut tm = t.max(self.chips[die].array_ready_at());
        let mut grp = self.pending_grp;
        for (i, op) in [&a, &b].into_iter().enumerate() {
            let oob = { let (g, gi, gn) = grp.unwrap_or((0, 0, 0)); Oob { lba: op.lba, seq: op.seq, programmed: true, torn: false, grp: g, grp_idx: gi, grp_n: gn } };
            self.build_image(&mut wb[..n], op.data, &oob);
            let (_, _, blk, page) = Self::split(op.ppn);
            let e = self.book(ch, tm, self.cyc(7) + self.xfer(n));
            let chip = &mut self.chips[die];
            chip.cmd(C_PROGRAM, e);
            chip.addr(&addr5(0, blk, page), e);
            chip.data_in(&wb[..n], e);
            chip.cmd(if i == 0 { C_PROGRAM_MP } else { C_PROGRAM_CONFIRM }, e);
            tm = e.max(chip.reg_ready_at());
            if i == 0 {
                if let Some((g, gi, gn)) = grp.as_mut() {
                    let _ = (g, gn);
                    *gi += 1; // the second page of the pair is the next of the group
                }
            }
        }
        self.wbuf = wb;
        let done = self.chips[die].array_ready_at();
        self.die_op[die] = Some((OpKind::Prog, tm, done));
        let e2 = self.book(ch, done, self.cyc(2) + self.xfer(1));
        let failed = self.chips[die].status(done) & ST_FAIL != 0;
        // the pair is accounted as two programs; the group tag (if any) covers the first page, the second takes the next index
        let g0 = self.pending_grp;
        self.finish_program(a.ppn, a.lba, a.seq, failed);
        self.pending_grp = g0.map(|(g, i, n)| (g, i + 1, n));
        self.finish_program(b.ppn, b.lba, b.seq, failed);
        self.c.multi_programs += 1;
        (e2, if failed { NandStatus::ProgramFail } else { NandStatus::Ok })
    }

    /// Erase two blocks of different planes of one die with one erase time.
    pub fn erase_multi(&mut self, gba: usize, gbb: usize, t: u64) -> (u64, NandStatus) {
        let (die, blka) = (gba / BLOCKS_PER_DIE, gba % BLOCKS_PER_DIE);
        let (dieb, blkb) = (gbb / BLOCKS_PER_DIE, gbb % BLOCKS_PER_DIE);
        assert!(self.prof.multi_plane && die == dieb && blka & 1 != blkb & 1, "multi-plane erase: same die, other plane");
        if self.mark[gba] != 0xFF || self.mark[gbb] != 0xFF {
            return (t, NandStatus::BadBlock);
        }
        let ch = die_to_ch(die);
        let ready = t.max(self.chips[die].array_ready_at());
        let e = self.book(ch, ready, self.cyc(9));
        let chip = &mut self.chips[die];
        chip.cmd(C_ERASE, e);
        chip.addr(&addr3(blka), e);
        chip.cmd(C_ERASE, e);
        chip.addr(&addr3(blkb), e);
        chip.cmd(C_ERASE_CONFIRM, e);
        let done = chip.array_ready_at();
        self.die_op[die] = Some((OpKind::Erase, e, done));
        let e2 = self.book(ch, done, self.cyc(2) + self.xfer(1));
        let failed = self.chips[die].status(done) & ST_FAIL != 0;
        self.after_erase(gba, failed);
        self.after_erase(gbb, failed);
        self.c.multi_erases += 1;
        (e2, if failed { NandStatus::EraseFail } else { NandStatus::Ok })
    }

    /// Cache program: consecutive pages of one block, the next page's data moving over the bus while the previous one is programmed.
    pub fn program_stream(&mut self, pages: &[PageOp<'_>], t: u64) -> (u64, NandStatus) {
        assert!(self.prof.cache_ops && !pages.is_empty());
        let (gb, die, blk, p0) = Self::split(pages[0].ppn);
        if self.mark[gb] != 0xFF {
            return (t, NandStatus::BadBlock);
        }
        assert_eq!(p0, self.nextp[gb] as usize, "NAND: pages must be programmed in order");
        let n = self.img_len();
        let ch = die_to_ch(die);
        let mut wb = core::mem::take(&mut self.wbuf);
        let mut tm = t.max(self.chips[die].array_ready_at());
        let mut start = tm;
        for (i, op) in pages.iter().enumerate() {
            assert_eq!(op.ppn, pages[0].ppn + i as u32, "cache program: consecutive pages of one block");
            let oob = self.take_oob(op.lba, op.seq);
            self.build_image(&mut wb[..n], op.data, &oob);
            let e = self.book(ch, tm, self.cyc(7) + self.xfer(n));
            if i == 0 {
                start = e;
            }
            let last = i + 1 == pages.len();
            let chip = &mut self.chips[die];
            chip.cmd(C_PROGRAM, e);
            chip.addr(&addr5(0, blk, p0 + i), e);
            chip.data_in(&wb[..n], e);
            chip.cmd(if last { C_PROGRAM_CONFIRM } else { C_PROGRAM_CACHE }, e);
            tm = e.max(chip.reg_ready_at());
            self.die_op[die] = Some((OpKind::Prog, start, chip.array_ready_at()));
        }
        self.wbuf = wb;
        let done = self.chips[die].array_ready_at();
        let e2 = self.book(ch, done, self.cyc(2) + self.xfer(1));
        let failed = self.chips[die].status(done) & ST_FAIL != 0;
        for op in pages {
            self.finish_program(op.ppn, op.lba, op.seq, failed);
        }
        self.c.cache_programs += 1;
        (e2, if failed { NandStatus::ProgramFail } else { NandStatus::Ok })
    }

    /// Read two pages, one per plane of a die, with one array time.
    pub fn read_multi(&mut self, a: u32, b: u32, out_a: &mut [u8], out_b: &mut [u8], t: u64) -> (ReadResult, ReadResult) {
        let (_, die, blka, pa) = Self::split(a);
        let (_, dieb, blkb, pbb) = Self::split(b);
        assert!(self.prof.multi_plane && die == dieb && blka & 1 != blkb & 1 && pa == pbb, "multi-plane read: same die, other plane, same page");
        let n = self.img_len();
        let ch = die_to_ch(die);
        let tm = self.set_level(die, 0, t.max(self.chips[die].array_ready_at()));
        let e = self.book(ch, tm, self.cyc(14));
        let chip = &mut self.chips[die];
        chip.cmd(C_READ, e);
        chip.addr(&addr5(0, blka, pa), e);
        chip.cmd(C_READ_MP, e);
        let tm2 = e.max(chip.reg_ready_at());
        let e = self.book(ch, tm2, self.cyc(7));
        let chip = &mut self.chips[die];
        chip.cmd(C_READ, e);
        chip.addr(&addr5(0, blkb, pa), e);
        chip.cmd(C_READ_CONFIRM, e);
        let ready = chip.array_ready_at();
        self.stats.page_senses += 2;
        let mut rb = core::mem::take(&mut self.rbuf);
        let mut tt = ready;
        let mut res = [None, None];
        for (i, (blk, out)) in [(blka, &mut *out_a), (blkb, &mut *out_b)].into_iter().enumerate() {
            let e = self.book(ch, tt, self.cyc(12) + self.xfer(n));
            let chip = &mut self.chips[die];
            chip.cmd(C_COL_CHANGE_MP, e);
            chip.addr(&addr5(0, blk, pa), e);
            chip.cmd(C_COL_CONFIRM, e);
            chip.data_out(&mut rb[..n], e);
            tt = e + ECC_DECODE_NS;
            res[i] = Some(match self.decode(&mut rb) {
                Some((bits, _, _)) => {
                    out[..PAGE_SIZE].copy_from_slice(&rb[..PAGE_SIZE]);
                    ReadResult { done: tt, status: NandStatus::Ok, corrected_bits: bits }
                }
                None => ReadResult { done: tt, status: NandStatus::Uncorrectable, corrected_bits: 0 },
            });
        }
        self.rbuf = rb;
        self.c.multi_reads += 1;
        // Both slots are filled by the loop above; the fallback is never taken.
        let miss = || ReadResult { done: tt, status: NandStatus::Uncorrectable, corrected_bits: 0 };
        let [a, b] = res;
        (a.unwrap_or_else(miss), b.unwrap_or_else(miss))
    }

    /// Cache read of `n` consecutive pages of one block starting at `ppn`: the next page is sensed while the previous one is transferred.  A page that
    /// does not decode is read again with the full retry procedure.
    pub fn read_stream(&mut self, ppn: u32, n: usize, out: &mut [u8], t: u64) -> (u64, NandStatus) {
        assert!(self.prof.cache_ops && n >= 1 && out.len() >= n * PAGE_SIZE);
        let (gb, die, blk, p0) = Self::split(ppn);
        assert!(p0 + n <= PAGES_PER_BLOCK);
        let _ = gb;
        let len = self.img_len();
        let ch = die_to_ch(die);
        let tm = self.set_level(die, 0, t.max(self.chips[die].array_ready_at()));
        let e = self.book(ch, tm, self.cyc(7));
        let chip = &mut self.chips[die];
        chip.cmd(C_READ, e);
        chip.addr(&addr5(0, blk, p0), e);
        chip.cmd(C_READ_CONFIRM, e);
        self.stats.page_senses += 1;
        let mut tt = chip.array_ready_at();
        let mut rb = core::mem::take(&mut self.rbuf);
        let mut status = NandStatus::Ok;
        let mut redo: Vec<usize> = Vec::new();
        for i in 0..n {
            let last = i + 1 == n;
            let e = self.book(ch, tt, self.cyc(1));
            let chip = &mut self.chips[die];
            chip.cmd(if last { C_READ_CACHE_END } else { C_READ_CACHE_SEQ }, e);
            if !last {
                self.stats.page_senses += 1;
            }
            let rdy = chip.reg_ready_at();
            let e2 = self.book(ch, e.max(rdy), self.xfer(len));
            self.chips[die].data_out(&mut rb[..len], e2);
            tt = e2 + ECC_DECODE_NS;
            // the next page's array time runs while this one transfers; the next command waits for it
            let arr = self.chips[die].array_ready_at();
            match self.decode(&mut rb) {
                Some(_) => out[i * PAGE_SIZE..(i + 1) * PAGE_SIZE].copy_from_slice(&rb[..PAGE_SIZE]),
                None => redo.push(i),
            }
            tt = tt.max(arr);
            self.c.cache_reads += 1;
        }
        self.rbuf = rb;
        for i in redo {
            let mut page = vec![0u8; PAGE_SIZE];
            let r = self.read_page(ppn + i as u32, &mut page, tt);
            tt = tt.max(r.done);
            if r.status != NandStatus::Ok {
                status = NandStatus::Uncorrectable;
            }
            out[i * PAGE_SIZE..(i + 1) * PAGE_SIZE].copy_from_slice(&page);
        }
        (tt, status)
    }
}

#[allow(async_fn_in_trait)]
impl<C: NandChip> NandDriver for NandCtl<C> {
    fn kind(&self) -> &'static str {
        "flash controller over raw NAND chips (BCH ECC, read retry)"
    }
    async fn read(&mut self, ppn: u32, buf: &mut [u8], t: u64) -> ReadResult {
        self.read_page(ppn, buf, t)
    }

    async fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64, t: u64) -> (u64, NandStatus) {
        self.program_page(ppn, data, lba, seq, t)
    }

    async fn erase(&mut self, gb: usize, t: u64) -> (u64, NandStatus) {
        self.erase_block(gb, t)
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

    fn reset_timing(&mut self) {
        self.chan = [Chan::new(); NUM_CHANNELS];
        for d in 0..NUM_DIES {
            self.chips[d].power_on();
            self.die_op[d] = None;
            self.cur_level[d] = 0;
        }
    }

    fn power_cut(&mut self, t: u64) -> PowerCutReport {
        let mut r = PowerCutReport::default();
        for c in self.chips.iter_mut() {
            let (tp, rp, te) = c.power_cut(t);
            r.torn_programs += tp;
            r.reverted_programs += rp;
            r.torn_erases += te;
        }
        self.rebuild();
        r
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
        for c in self.chips.iter_mut() {
            c.set_endurance(pe_cycles);
        }
    }
}
