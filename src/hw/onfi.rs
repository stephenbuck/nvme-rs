//! A simulated ONFI-style NAND die (one LUN, two planes) driven at command level, and the vendor characterisation ("profile") that describes it.
//!
//! **Everything in this file is the simulator's.**  The command bytes (`00h-30h` read, `80h-10h` program, `60h-D0h` erase, `70h` status, `90h` read ID,
//! `ECh` read parameter page, `EFh`/`EEh` set / get features, `31h`/`3Fh` cache read, `15h` cache program, `32h`/`11h` multi-plane) and the shape of
//! the parameter page are written from memory of the ONFI specification, not checked against it.  The vendor extras (read-retry feature address and
//! offset tables, error model) are **made up** for two fictional vendors: real parts differ and
//! need their datasheets and the vendor's NDA tables.  The point is to give the controller layer (`nandctl.rs`) something to drive that behaves like a
//! chip, so its sequences, arbitration and recovery paths can be tested.
//!
//! ## What the die does
//!
//! * a page is `PAGE_SIZE` data bytes plus `SPARE_SIZE` spare bytes; blocks alternate between plane 0 and plane 1 (`block & 1`); pages of a block are
//!   programmed in order;
//! * the row address is `(block << 7) | page`, the column address a byte offset in the page plus spare;
//! * the die has a data register per plane and a cache register per plane: a cache read or cache program overlaps the transfer of the next page with
//!   the array operation on the current one;
//! * a **raw bit-error** model: a page read returns the stored bits with some flipped; the count grows with the block's wear, and depends on the *read
//!   level* the controller selected through the vendor's set-feature (the "retry" table): the right level for a worn block gives the fewest errors;
//! * operations complete at once (there is no timing model): the status register always reads ready;
//! * a power cut armed by operation count ([`SimChip::arm_cut`], as `nand.rs`) tears the program or erase it falls in and undoes the later ones.

use alloc::vec;
use alloc::vec::Vec;

use crate::config::*;
use crate::nand::CutAct;

/// Spare bytes per page: room for the out-of-band record and the ECC parity (BCH: 13 bytes per 512; LDPC, feature `ecc-ldpc`: 128 per 512
/// and 32 for the record), with the bad-block marker in the last byte.
pub const SPARE_SIZE: usize = if cfg!(feature = "ecc-ldpc") { 1152 } else { 160 };
/// Byte of the spare area that carries the factory bad-block marker (page 0 and the last page of the block): `0xFF` good.
pub const MARKER_OFF: usize = SPARE_SIZE - 1;
const PLANES: usize = 2;
const ROW_PAGE_BITS: u32 = 7;
const PAGE_REG: usize = PAGE_SIZE + SPARE_SIZE;

// ---- command bytes (from memory of ONFI) ----
pub const C_READ: u8 = 0x00;
pub const C_READ_CONFIRM: u8 = 0x30;
pub const C_READ_MP: u8 = 0x32; // multi-plane read: queue this plane
pub const C_READ_CACHE_SEQ: u8 = 0x31;
pub const C_READ_CACHE_END: u8 = 0x3F;
pub const C_COL_CHANGE: u8 = 0x05; // + 2 address cycles, then E0h
pub const C_COL_CHANGE_MP: u8 = 0x06; // + 5 address cycles, then E0h: select plane and column for data out
pub const C_COL_CONFIRM: u8 = 0xE0;
pub const C_PROGRAM: u8 = 0x80;
pub const C_PROGRAM_CONFIRM: u8 = 0x10;
pub const C_PROGRAM_MP: u8 = 0x11; // multi-plane: queue this plane
pub const C_PROGRAM_CACHE: u8 = 0x15;
pub const C_ERASE: u8 = 0x60;
pub const C_ERASE_CONFIRM: u8 = 0xD0;
pub const C_STATUS: u8 = 0x70;
pub const C_READ_ID: u8 = 0x90;
pub const C_PARAM_PAGE: u8 = 0xEC;
pub const C_SET_FEATURES: u8 = 0xEF;
pub const C_GET_FEATURES: u8 = 0xEE;
pub const C_RESET: u8 = 0xFF;

// status bits
pub const ST_FAIL: u8 = 0x01;
pub const ST_ARDY: u8 = 0x20; // the array is idle
pub const ST_RDY: u8 = 0x40; // the register can be accessed
pub const ST_WP: u8 = 0x80; // not write protected

/// The characterisation of a NAND part: what a controller must know that the chip itself does not say (or says only in the parameter page).
#[derive(Clone, Copy, Debug)]
pub struct Profile {
    pub name: &'static str,
    /// Read ID bytes: manufacturer, device, three more.
    pub id: [u8; 5],
    /// Feature address the read level is set through, and the table of 4-byte parameters, one per level (level 0 = default).
    pub retry_feature: u8,
    pub retry_table: &'static [[u8; 4]],
    /// Raw error model: mean errors per page x1000 for a fresh block, extra per P/E cycle, and P/E cycles per step the best read level moves.
    pub rber_base_milli: u32,
    pub rber_slope_milli: u32,
    pub pe_per_level: u32,
    /// Extra errors (as a multiple of the base count) per step of distance between the level in use and the best level.
    pub level_penalty: u32,
    /// ECC the chip requires, per 512 bytes.
    pub ecc_bits: u8,
    pub cache_ops: bool,
    pub multi_plane: bool,
}

const RETRY_A: [[u8; 4]; 6] = [[0x00, 0x00, 0x00, 0x00], [0x02, 0x04, 0x02, 0x00], [0x04, 0x08, 0x04, 0x00], [0xFE, 0xFC, 0xFE, 0x00], [0xFC, 0xF8, 0xFC, 0x00], [0xFA, 0xF4, 0xFA, 0x00]];
const RETRY_B: [[u8; 4]; 4] = [[0x00, 0x00, 0x00, 0x00], [0x01, 0x01, 0x00, 0x00], [0x02, 0x02, 0x01, 0x00], [0x03, 0x03, 0x02, 0x01]];

/// Fictional vendor A: ONFI-style, read level through feature `89h`, six levels.
pub const VENDOR_A: Profile = Profile {
    name: "SimFlash-A (ONFI)",
    id: [0xA5, 0x3C, 0x00, 0x26, 0x64],
    retry_feature: 0x89,
    retry_table: &RETRY_A,
    rber_base_milli: RBER_BASE_MILLI,
    rber_slope_milli: RBER_SLOPE_MILLI,
    pe_per_level: 500,
    level_penalty: 4,
    ecc_bits: 8,
    cache_ops: true,
    multi_plane: true,
};

/// Fictional vendor B: a different feature address and table, four levels.
pub const VENDOR_B: Profile = Profile {
    name: "SimFlash-B",
    id: [0xB7, 0x4D, 0x10, 0x16, 0x42],
    retry_feature: 0xA0,
    retry_table: &RETRY_B,
    rber_base_milli: 300,
    rber_slope_milli: 3,
    pe_per_level: 700,
    level_penalty: 4,
    ecc_bits: 8,
    cache_ops: true,
    multi_plane: true,
};

/// The profiles this firmware knows, picked by the manufacturer and device bytes of the read ID.
pub const PROFILES: [&Profile; 2] = [&VENDOR_A, &VENDOR_B];

#[must_use]
pub fn profile_for_id(id: &[u8]) -> Option<&'static Profile> {
    PROFILES.iter().copied().find(|p| id.len() >= 2 && p.id[0] == id[0] && p.id[1] == id[1])
}

/// CRC-16 of the parameter page: polynomial 8005h, initial value 4F4Eh (from memory of ONFI).
#[must_use]
pub fn param_crc(b: &[u8]) -> u16 {
    let mut crc: u16 = 0x4F4E;
    for &byte in b {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x8005 } else { crc << 1 };
        }
    }
    crc
}

/// The 256-byte parameter page a die of this geometry and profile reports (the first copy; the chip returns three).
#[must_use]
pub fn build_param_page(p: &Profile) -> [u8; 256] {
    let mut b = [0u8; 256];
    b[0..4].copy_from_slice(b"ONFI");
    b[4] = 0x20; // revision: 2.x (bit 5 of the 16-bit field)
    let features: u16 = (1 << 1) | (1 << 3) | if p.multi_plane { 1 << 4 } else { 0 }; // multiple LUN, interleaved, multi-plane
    b[6..8].copy_from_slice(&features.to_le_bytes());
    let opt: u16 = u16::from(p.cache_ops) | (u16::from(p.cache_ops) << 1);
    b[8..10].copy_from_slice(&opt.to_le_bytes());
    pad_str(&mut b[32..44], "SIMFLASH");
    pad_str(&mut b[44..64], p.name);
    b[64] = p.id[0];
    b[80..84].copy_from_slice(&(PAGE_SIZE as u32).to_le_bytes());
    b[84..86].copy_from_slice(&(SPARE_SIZE as u16).to_le_bytes());
    b[92..96].copy_from_slice(&(PAGES_PER_BLOCK as u32).to_le_bytes());
    b[96..100].copy_from_slice(&(BLOCKS_PER_DIE as u32).to_le_bytes());
    b[100] = 1; // LUNs per chip enable
    b[101] = 0x23; // address cycles: 3 row, 2 column
    b[102] = 1; // bits per cell
    b[103..105].copy_from_slice(&(BLOCKS_PER_DIE as u16 / 20).to_le_bytes()); // max bad blocks per LUN
    b[105..107].copy_from_slice(&(PE_ENDURANCE as u16).to_le_bytes());
    b[107] = 1; // guaranteed valid blocks at the beginning
    b[112] = p.ecc_bits;
    b[113] = 1; // multi-plane address bits
    // bytes 133-138 (tPROG, tBERS, tR) stay 0: the simulated die has no timing
    let crc = param_crc(&b[..254]);
    b[254..256].copy_from_slice(&crc.to_le_bytes());
    b
}

fn pad_str(dst: &mut [u8], s: &str) {
    for (i, d) in dst.iter_mut().enumerate() {
        *d = s.as_bytes().get(i).copied().unwrap_or(b' ');
    }
}

/// An operation after the power was gone (see `arm_cut`), to be undone at the power cut.
enum Undo {
    Program { blk: usize, page: usize },
    Erase { blk: usize, st: BlkState, data: Vec<u8>, spare: Vec<u8> },
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Idle,
    ReadAddr,
    ProgAddr,
    EraseAddr,
    Id,
    Param,
    SetFeat,
    GetFeat,
    ColAddr,
    ColAddrMp,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Out {
    None,
    Status,
    Id,
    Param,
    Feat,
    Page,
}

#[derive(Clone, Copy, Default)]
struct BlkState {
    pe: u32,
    next_page: u16,
    bad: bool,
    /// The read level that gives the fewest errors for this block (0 = default).
    best_level: u8,
    fail_next: bool,
}

pub struct SimChip {
    prof: Profile,
    data: Vec<u8>,  // inverted: erased = zero bytes
    spare: Vec<u8>, // inverted
    blk: Vec<BlkState>,
    injected: Vec<u16>,
    /// Error injection's random stream (reproducible from the seed).
    rng: crate::crypto::rng::SimRng,
    endurance: u32,
    // registers
    creg: [Vec<u8>; PLANES], // cache register (the host side), one per plane
    preg: [Vec<u8>; PLANES], // data register (the array side)
    // command state
    mode: Mode,
    out: Out,
    col: usize,
    out_plane: usize,
    cur_row: u32,
    cur_col: usize,
    rows: [u32; PLANES],
    nrows: usize,
    addr_n: usize,
    addr_buf: [u8; 5],
    feat_addr: u8,
    feat_buf: [u8; 4],
    features: [[u8; 4]; 256],
    level: u8,
    fail: bool,
    last_read: Option<(u32, u16)>, // block and page the data register holds, for cache read
    cut: crate::nand::CutArm,
    undo: Vec<Undo>,
    pub stats: ChipStats,
}

impl core::fmt::Debug for SimChip {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SimChip").finish_non_exhaustive()
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub struct ChipStats {
    pub reads: u64,
    pub programs: u64,
    pub erases: u64,
    pub multi_plane_ops: u64,
    pub cache_ops: u64,
    pub raw_bits_flipped: u64,
}

impl SimChip {
    #[must_use]
    pub fn new(prof: Profile, seed: u32, factory_bad: &[usize]) -> Self {
        let blocks = BLOCKS_PER_DIE;
        let pages = blocks * PAGES_PER_BLOCK;
        let mut c = SimChip {
            prof,
            data: vec![0; pages * PAGE_SIZE],
            spare: vec![0; pages * SPARE_SIZE],
            blk: vec![BlkState::default(); blocks],
            injected: vec![0; pages],
            rng: crate::crypto::rng::SimRng::new(u64::from(seed)),
            endurance: PE_ENDURANCE,
            creg: [vec![0xFF; PAGE_REG], vec![0xFF; PAGE_REG]],
            preg: [vec![0xFF; PAGE_REG], vec![0xFF; PAGE_REG]],
            mode: Mode::Idle,
            out: Out::None,
            col: 0,
            out_plane: 0,
            cur_row: 0,
            cur_col: 0,
            rows: [0; PLANES],
            nrows: 0,
            addr_n: 0,
            addr_buf: [0; 5],
            feat_addr: 0,
            feat_buf: [0; 4],
            features: [[0; 4]; 256],
            level: 0,
            fail: false,
            last_read: None,
            cut: crate::nand::CutArm::default(),
            undo: Vec::new(),
            stats: ChipStats::default(),
        };
        for &b in factory_bad {
            c.blk[b].bad = true;
            c.set_spare_byte(b, 0, MARKER_OFF, 0x00);
            c.set_spare_byte(b, PAGES_PER_BLOCK - 1, MARKER_OFF, 0x00);
        }
        c
    }

    #[must_use]
    pub fn profile(&self) -> &Profile {
        &self.prof
    }

    fn rnd(&mut self) -> u32 {
        self.rng.next_u32()
    }

    fn set_spare_byte(&mut self, blk: usize, page: usize, off: usize, v: u8) {
        self.spare[(blk * PAGES_PER_BLOCK + page) * SPARE_SIZE + off] = !v;
    }

    // ---- the pins ----

    /// A command cycle.
    pub fn cmd(&mut self, c: u8) {
        match c {
            C_RESET => self.reset(),
            C_STATUS => self.out = Out::Status,
            C_READ_ID => {
                self.mode = Mode::Id;
                self.addr_n = 0;
            }
            C_PARAM_PAGE => {
                self.mode = Mode::Param;
                self.addr_n = 0;
            }
            C_SET_FEATURES => {
                self.mode = Mode::SetFeat;
                self.addr_n = 0;
            }
            C_GET_FEATURES => {
                self.mode = Mode::GetFeat;
                self.addr_n = 0;
            }
            C_READ => {
                if self.mode != Mode::Idle || self.nrows == 0 || self.out != Out::None {
                    // a fresh read, unless the previous command was a multi-plane queue (32h), which keeps its rows
                }
                self.mode = Mode::ReadAddr;
                self.addr_n = 0;
            }
            C_READ_MP => {
                self.rows[self.nrows.min(PLANES - 1)] = self.cur_row;
                self.nrows = (self.nrows + 1).min(PLANES);
                self.mode = Mode::Idle;
            }
            C_READ_CONFIRM => self.start_read(),
            C_READ_CACHE_SEQ => self.cache_read(true),
            C_READ_CACHE_END => self.cache_read(false),
            C_COL_CHANGE => {
                self.mode = Mode::ColAddr;
                self.addr_n = 0;
            }
            C_COL_CHANGE_MP => {
                self.mode = Mode::ColAddrMp;
                self.addr_n = 0;
            }
            C_COL_CONFIRM => {
                self.mode = Mode::Idle;
                self.out = Out::Page;
            }
            C_PROGRAM => {
                self.mode = Mode::ProgAddr;
                self.addr_n = 0;
            }
            C_PROGRAM_MP => self.queue_program_plane(),
            C_PROGRAM_CACHE => self.program(true),
            C_PROGRAM_CONFIRM => self.program(false),
            C_ERASE => {
                self.mode = Mode::EraseAddr;
                self.addr_n = 0;
            }
            C_ERASE_CONFIRM => self.erase(),
            _ => {}
        }
    }

    /// Address cycles.
    pub fn addr(&mut self, a: &[u8]) {
        for &b in a {
            match self.mode {
                Mode::ReadAddr | Mode::ProgAddr | Mode::ColAddrMp => {
                    if self.addr_n < 5 {
                        self.addr_buf[self.addr_n] = b;
                        self.addr_n += 1;
                    }
                    if self.addr_n == 5 {
                        self.cur_col = (self.addr_buf[0] as usize) | ((self.addr_buf[1] as usize) << 8);
                        self.cur_row = u32::from(self.addr_buf[2]) | (u32::from(self.addr_buf[3]) << 8) | (u32::from(self.addr_buf[4]) << 16);
                        if self.mode == Mode::ColAddrMp {
                            self.out_plane = (self.cur_row >> ROW_PAGE_BITS) as usize & 1;
                            self.col = self.cur_col;
                        }
                        if self.mode == Mode::ProgAddr {
                            self.col = self.cur_col;
                        }
                    }
                }
                Mode::ColAddr => {
                    if self.addr_n < 2 {
                        self.addr_buf[self.addr_n] = b;
                        self.addr_n += 1;
                    }
                    if self.addr_n == 2 {
                        self.col = (self.addr_buf[0] as usize) | ((self.addr_buf[1] as usize) << 8);
                    }
                }
                Mode::EraseAddr => {
                    if self.addr_n < 3 {
                        self.addr_buf[self.addr_n] = b;
                        self.addr_n += 1;
                    }
                    if self.addr_n == 3 {
                        let row = u32::from(self.addr_buf[0]) | (u32::from(self.addr_buf[1]) << 8) | (u32::from(self.addr_buf[2]) << 16);
                        self.rows[self.nrows.min(PLANES - 1)] = row;
                        self.nrows = (self.nrows + 1).min(PLANES);
                        self.mode = Mode::Idle;
                    }
                }
                Mode::Id => {
                    self.col = if b == 0x20 { 0x100 } else { 0 };
                    self.out = Out::Id;
                }
                Mode::Param => {
                    self.col = 0;
                    self.out = Out::Param;
                }
                Mode::SetFeat | Mode::GetFeat => {
                    self.feat_addr = b;
                    if self.mode == Mode::GetFeat {
                        self.feat_buf = self.features[b as usize];
                        self.col = 0;
                        self.out = Out::Feat;
                    }
                }
                Mode::Idle => {}
            }
        }
    }

    /// Data into the die (program data, feature parameters).
    pub fn data_in(&mut self, d: &[u8]) {
        match self.mode {
            Mode::ProgAddr => {
                let plane = (self.cur_row >> ROW_PAGE_BITS) as usize & 1;
                for &b in d {
                    if self.col < PAGE_REG {
                        self.creg[plane][self.col] = b;
                    }
                    self.col += 1;
                }
            }
            Mode::SetFeat => {
                for (i, &b) in d.iter().take(4).enumerate() {
                    self.feat_buf[i] = b;
                }
                if d.len() >= 4 {
                    self.features[self.feat_addr as usize] = self.feat_buf;
                    if self.feat_addr == self.prof.retry_feature {
                        self.level = self.prof.retry_table.iter().position(|e| *e == self.feat_buf).unwrap_or(0) as u8;
                    }
                }
                self.mode = Mode::Idle;
            }
            _ => {}
        }
    }

    /// Data out of the die: status, ID, parameter page, features, or the selected page register from the current column.
    pub fn data_out(&mut self, o: &mut [u8]) {
        match self.out {
            Out::Status => {
                if let Some(b) = o.first_mut() {
                    *b = self.status();
                }
            }
            Out::Id => {
                for (i, b) in o.iter_mut().enumerate() {
                    let k = self.col + i;
                    *b = if k < 5 { self.prof.id[k] } else if (0x100..0x104).contains(&k) { b"ONFI"[k - 0x100] } else { 0 };
                }
                self.col += o.len();
            }
            Out::Param => {
                let page = build_param_page(&self.prof);
                for (i, b) in o.iter_mut().enumerate() {
                    *b = page[(self.col + i) % 256];
                }
                self.col += o.len();
            }
            Out::Feat => {
                for (i, b) in o.iter_mut().enumerate() {
                    *b = self.feat_buf.get(i).copied().unwrap_or(0);
                }
            }
            Out::Page => {
                let p = self.out_plane;
                for (i, b) in o.iter_mut().enumerate() {
                    *b = self.creg[p].get(self.col + i).copied().unwrap_or(0xFF);
                }
                self.col += o.len();
            }
            Out::None => {}
        }
    }

    /// The status byte: always ready (operations complete at once), the fail bit of the last program / erase.
    #[must_use]
    pub fn status(&self) -> u8 {
        let mut s = ST_WP | ST_RDY | ST_ARDY;
        if self.fail {
            s |= ST_FAIL;
        }
        s
    }

    // ---- the operations ----

    fn row_split(row: u32) -> (usize, usize) {
        ((row >> ROW_PAGE_BITS) as usize, (row & ((1 << ROW_PAGE_BITS) - 1)) as usize)
    }

    /// Bits that read flipped in a page: the injected count plus the wear model, scaled by the distance between the level in use and the best one.
    fn raw_bits(&mut self, blk: usize, ppn: usize) -> u32 {
        let pe = self.blk[blk].pe;
        let mean = self.prof.rber_base_milli + self.prof.rber_slope_milli * pe;
        let base = mean / 1000 + u32::from(self.rnd() % 1000 < mean % 1000);
        let best = (pe / self.prof.pe_per_level.max(1)).min(self.prof.retry_table.len() as u32 - 1).max(u32::from(self.blk[blk].best_level));
        let dist = (i32::from(self.level) - best as i32).unsigned_abs();
        (base + u32::from(self.injected[ppn])) * (1 + self.prof.level_penalty * dist)
    }

    fn load_register(&mut self, plane: usize, blk: usize, page: usize) {
        let ppn = blk * PAGES_PER_BLOCK + page;
        let reg = &mut self.preg[plane];
        for (d, s) in reg[..PAGE_SIZE].iter_mut().zip(&self.data[ppn * PAGE_SIZE..(ppn + 1) * PAGE_SIZE]) {
            *d = !*s;
        }
        for (d, s) in reg[PAGE_SIZE..].iter_mut().zip(&self.spare[ppn * SPARE_SIZE..(ppn + 1) * SPARE_SIZE]) {
            *d = !*s;
        }
        let programmed = page < self.blk[blk].next_page as usize;
        if programmed {
            let n = self.raw_bits(blk, ppn);
            for _ in 0..n {
                let bit = self.rnd() as usize % (PAGE_REG * 8);
                self.preg[plane][bit / 8] ^= 1 << (bit % 8);
            }
            self.stats.raw_bits_flipped += u64::from(n);
        }
    }

    fn start_read(&mut self) {
        let (blk0, page0) = Self::row_split(self.cur_row);
        let mut n = self.nrows;
        if n < PLANES {
            self.rows[n] = self.cur_row;
            n += 1;
        }
        self.nrows = 0;
        for i in 0..n {
            let (blk, page) = Self::row_split(self.rows[i]);
            if blk < BLOCKS_PER_DIE && page < PAGES_PER_BLOCK {
                self.load_register(blk & 1, blk, page);
                // plain read: the cache register mirrors the data register when the array read ends
                let p = blk & 1;
                self.creg[p].copy_from_slice(&self.preg[p]);
            }
        }
        if n > 1 {
            self.stats.multi_plane_ops += 1;
        }
        self.stats.reads += n as u64;
        self.last_read = Some((blk0 as u32, page0 as u16));
        self.out_plane = blk0 & 1;
        self.col = self.cur_col;
        self.out = Out::Page;
        self.mode = Mode::Idle;
    }

    /// `31h`: move the data register to the cache register and start reading the next page of the block; `3Fh`: just move it.
    fn cache_read(&mut self, next: bool) {
        let Some((blk, page)) = self.last_read else { return };
        let (blk, page) = (blk as usize, page as usize);
        let p = blk & 1;
        self.creg[p].copy_from_slice(&self.preg[p]);
        self.out_plane = p;
        self.col = 0;
        self.out = Out::Page;
        self.stats.cache_ops += 1;
        if next && page + 1 < PAGES_PER_BLOCK {
            self.load_register(p, blk, page + 1);
            self.last_read = Some((blk as u32, page as u16 + 1));
        } else {
            self.last_read = None;
        }
    }

    fn queue_program_plane(&mut self) {
        self.rows[self.nrows.min(PLANES - 1)] = self.cur_row;
        self.nrows = (self.nrows + 1).min(PLANES);
        self.mode = Mode::Idle;
        self.stats.multi_plane_ops += 1;
    }

    fn program(&mut self, cache: bool) {
        let mut n = self.nrows;
        if n < PLANES {
            self.rows[n] = self.cur_row;
            n += 1;
        }
        self.nrows = 0;
        self.mode = Mode::Idle;
        let act = self.cut.op();
        let mut failed = false;
        for i in 0..n {
            let (blk, page) = Self::row_split(self.rows[i]);
            let plane = blk & 1;
            if blk >= BLOCKS_PER_DIE || page >= PAGES_PER_BLOCK || self.blk[blk].bad || page != self.blk[blk].next_page as usize {
                failed = true; // out of order, bad block, out of range: the chip rejects it
                continue;
            }
            let ppn = blk * PAGES_PER_BLOCK + page;
            self.blk[blk].next_page += 1;
            self.stats.programs += 1;
            if self.blk[blk].fail_next {
                self.blk[blk].fail_next = false;
                failed = true;
            }
            for (d, s) in self.data[ppn * PAGE_SIZE..(ppn + 1) * PAGE_SIZE].iter_mut().zip(&self.creg[plane][..PAGE_SIZE]) {
                *d = !*s;
            }
            for (d, s) in self.spare[ppn * SPARE_SIZE..(ppn + 1) * SPARE_SIZE].iter_mut().zip(&self.creg[plane][PAGE_SIZE..]) {
                *d = !*s;
            }
            match act {
                CutAct::Run => {}
                CutAct::Tear => {
                    self.scramble(ppn);
                    self.cut.report.torn_programs += 1;
                }
                CutAct::Undo => self.undo.push(Undo::Program { blk, page }),
            }
        }
        for r in &mut self.creg {
            r.fill(0xFF);
        }
        self.fail = failed;
        if cache {
            self.stats.cache_ops += 1;
        }
    }

    fn erase(&mut self) {
        let n = self.nrows;
        self.nrows = 0;
        self.mode = Mode::Idle;
        let act = self.cut.op();
        let mut failed = false;
        for i in 0..n {
            let (blk, _) = Self::row_split(self.rows[i]);
            if blk >= BLOCKS_PER_DIE || self.blk[blk].bad {
                failed = true;
                continue;
            }
            let b = blk * PAGES_PER_BLOCK;
            if act == CutAct::Undo {
                self.undo.push(Undo::Erase {
                    blk,
                    st: self.blk[blk],
                    data: self.data[b * PAGE_SIZE..(b + PAGES_PER_BLOCK) * PAGE_SIZE].to_vec(),
                    spare: self.spare[b * SPARE_SIZE..(b + PAGES_PER_BLOCK) * SPARE_SIZE].to_vec(),
                });
            }
            self.blk[blk].pe += 1;
            self.stats.erases += 1;
            self.data[b * PAGE_SIZE..(b + PAGES_PER_BLOCK) * PAGE_SIZE].fill(0);
            self.spare[b * SPARE_SIZE..(b + PAGES_PER_BLOCK) * SPARE_SIZE].fill(0);
            self.injected[b..b + PAGES_PER_BLOCK].fill(0);
            self.blk[blk].next_page = 0;
            self.blk[blk].best_level = 0;
            if self.blk[blk].pe > self.endurance {
                self.blk[blk].bad = true;
                failed = true;
            } else if act == CutAct::Tear {
                for p in 0..PAGES_PER_BLOCK {
                    self.scramble(b + p);
                }
                self.blk[blk].next_page = PAGES_PER_BLOCK as u16; // nothing to program until it is erased again
                self.cut.report.torn_erases += 1;
            }
        }
        if n > 1 {
            self.stats.multi_plane_ops += 1;
        }
        self.fail = failed;
    }

    fn reset(&mut self) {
        self.mode = Mode::Idle;
        self.out = Out::None;
        self.nrows = 0;
        self.level = 0;
        self.features = [[0; 4]; 256];
        self.fail = false;
        self.last_read = None;
    }

    // ---- power ----

    /// Arm a power cut: the next `n` programs / erases complete, the one after is cut short (a multi-plane operation is one), the later ones are
    /// undone by [`SimChip::power_cut`].
    pub fn arm_cut(&mut self, n: u32) {
        self.cut.arm(n);
        self.undo.clear();
    }

    /// The power went while another die was working: every later program / erase here is undone at the power cut.
    pub fn power_gone(&mut self) {
        self.cut.set_gone();
        self.undo.clear();
    }

    /// Power is lost.  Returns (torn programs, reverted programs, torn erases).
    pub fn power_cut(&mut self) -> (u32, u32, u32) {
        let mut undo = core::mem::take(&mut self.undo);
        while let Some(u) = undo.pop() {
            match u {
                Undo::Program { blk, page } => {
                    let ppn = blk * PAGES_PER_BLOCK + page;
                    self.data[ppn * PAGE_SIZE..(ppn + 1) * PAGE_SIZE].fill(0);
                    self.spare[ppn * SPARE_SIZE..(ppn + 1) * SPARE_SIZE].fill(0);
                    self.blk[blk].next_page = self.blk[blk].next_page.min(page as u16);
                    self.cut.report.reverted_programs += 1;
                }
                Undo::Erase { blk, st, data, spare } => {
                    let b = blk * PAGES_PER_BLOCK;
                    self.data[b * PAGE_SIZE..(b + PAGES_PER_BLOCK) * PAGE_SIZE].copy_from_slice(&data);
                    self.spare[b * SPARE_SIZE..(b + PAGES_PER_BLOCK) * SPARE_SIZE].copy_from_slice(&spare);
                    self.blk[blk] = st;
                    self.cut.report.reverted_erases += 1;
                }
            }
        }
        let r = self.cut.take();
        (r.torn_programs, r.reverted_programs, r.torn_erases)
    }

    fn scramble(&mut self, ppn: usize) {
        for i in 0..PAGE_SIZE {
            let r = self.rnd() as u8;
            self.data[ppn * PAGE_SIZE + i] = r;
        }
        for i in 0..SPARE_SIZE {
            let r = self.rnd() as u8;
            self.spare[ppn * SPARE_SIZE + i] = r;
        }
        // the factory marker byte must stay what it was: a cut does not make a block bad
    }

    /// Power cycle: the registers restart, the cells keep their contents.
    pub fn power_on(&mut self) {
        self.mode = Mode::Idle;
        self.out = Out::None;
        self.nrows = 0;
        self.level = 0;
        self.features = [[0; 4]; 256];
        self.fail = false;
        self.last_read = None;
    }

    // ---- test and model access ----

    /// The page's stored bytes, without errors: (data, spare).
    pub fn peek(&self, blk: usize, page: usize, data: &mut [u8], spare: &mut [u8]) {
        let ppn = blk * PAGES_PER_BLOCK + page;
        for (d, s) in data.iter_mut().zip(&self.data[ppn * PAGE_SIZE..(ppn + 1) * PAGE_SIZE]) {
            *d = !*s;
        }
        for (d, s) in spare.iter_mut().zip(&self.spare[ppn * SPARE_SIZE..(ppn + 1) * SPARE_SIZE]) {
            *d = !*s;
        }
    }

    #[must_use]
    pub fn next_page(&self, blk: usize) -> usize {
        self.blk[blk].next_page as usize
    }

    #[must_use]
    pub fn pe_cycles(&self, blk: usize) -> u32 {
        self.blk[blk].pe
    }

    #[must_use]
    pub fn is_bad(&self, blk: usize) -> bool {
        self.blk[blk].bad
    }

    /// Add `bits` raw errors to page `page` of block `blk` (counted at the best read level) until the block is erased.
    pub fn inject_read_errors(&mut self, blk: usize, page: usize, bits: u16) {
        self.injected[blk * PAGES_PER_BLOCK + page] = bits;
    }

    /// The read level that gives the fewest errors for `blk` (the other levels are `level_penalty` times worse per step of distance).
    pub fn set_best_level(&mut self, blk: usize, level: u8) {
        self.blk[blk].best_level = level;
    }

    pub fn inject_program_fail(&mut self, blk: usize) {
        self.blk[blk].fail_next = true;
    }

    pub fn set_endurance(&mut self, pe: u32) {
        self.endurance = pe;
    }

    /// The read level the die is currently set to.
    #[must_use]
    pub fn level(&self) -> u8 {
        self.level
    }

    pub fn set_pe(&mut self, blk: usize, pe: u32) {
        self.blk[blk].pe = pe;
    }
}

/// One chip enable of a NAND bus, as the controller sees it: the cycle-level interface.  A driver for real flash implements this over the
/// controller's pins or peripheral (and waits on the status register or R/B# itself); the hooks at the end are for the simulator and default to
/// doing nothing.
pub trait NandChip {
    /// A command cycle.
    fn cmd(&mut self, c: u8);
    /// Address cycles.
    fn addr(&mut self, a: &[u8]);
    /// Data to the chip.
    fn data_in(&mut self, d: &[u8]);
    /// Data from the chip (status, ID, parameter page, a page register).
    fn data_out(&mut self, o: &mut [u8]);
    /// The status byte.
    fn status(&self) -> u8;

    // ---- simulation hooks ----
    /// Power is lost (returns torn programs, reverted programs, torn erases).
    fn power_cut(&mut self) -> (u32, u32, u32) {
        (0, 0, 0)
    }
    /// Arm a power cut after `n` more programs / erases of this chip.
    fn arm_cut(&mut self, _n: u32) {}
    /// The power went (another chip's operation was cut): every later program / erase of this chip is undone at the power cut.
    fn power_gone(&mut self) {}
    /// Power came back: the registers restart.
    fn power_on(&mut self) {}
    /// The stored bytes of a page, free of read errors.  `false`: the chip cannot (the controller then cannot rebuild its map).
    fn peek(&self, _blk: usize, _page: usize, _data: &mut [u8], _spare: &mut [u8]) -> bool {
        false
    }
    fn pe_cycles(&self, _blk: usize) -> u32 {
        0
    }
    fn inject_read_errors(&mut self, _blk: usize, _page: usize, _bits: u16) {}
    fn inject_program_fail(&mut self, _blk: usize) {}
    fn set_endurance(&mut self, _pe: u32) {}
}

impl NandChip for SimChip {
    fn cmd(&mut self, c: u8) {
        SimChip::cmd(self, c);
    }
    fn addr(&mut self, a: &[u8]) {
        SimChip::addr(self, a);
    }
    fn data_in(&mut self, d: &[u8]) {
        SimChip::data_in(self, d);
    }
    fn data_out(&mut self, o: &mut [u8]) {
        SimChip::data_out(self, o);
    }
    fn status(&self) -> u8 {
        SimChip::status(self)
    }
    fn power_cut(&mut self) -> (u32, u32, u32) {
        SimChip::power_cut(self)
    }
    fn arm_cut(&mut self, n: u32) {
        SimChip::arm_cut(self, n);
    }
    fn power_gone(&mut self) {
        SimChip::power_gone(self);
    }
    fn power_on(&mut self) {
        SimChip::power_on(self);
    }
    fn peek(&self, blk: usize, page: usize, data: &mut [u8], spare: &mut [u8]) -> bool {
        SimChip::peek(self, blk, page, data, spare);
        true
    }
    fn pe_cycles(&self, blk: usize) -> u32 {
        SimChip::pe_cycles(self, blk)
    }
    fn inject_read_errors(&mut self, blk: usize, page: usize, bits: u16) {
        SimChip::inject_read_errors(self, blk, page, bits);
    }
    fn inject_program_fail(&mut self, blk: usize) {
        SimChip::inject_program_fail(self, blk);
    }
    fn set_endurance(&mut self, pe: u32) {
        SimChip::set_endurance(self, pe);
    }
}
