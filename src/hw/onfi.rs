//! A simulated ONFI-style NAND die (one LUN, two planes) driven at command level, and the vendor characterisation ("profile") that describes it.
//!
//! **Everything in this file is the simulator's.**  The command bytes (`00h-30h` read, `80h-10h` program, `60h-D0h` erase, `70h` status, `90h` read ID,
//! `ECh` read parameter page, `EFh`/`EEh` set / get features, `31h`/`3Fh` cache read, `15h` cache program, `32h`/`11h` multi-plane) and the shape of
//! the parameter page are written from memory of the ONFI specification, not checked against it.  The vendor extras (read-retry feature address and
//! offset tables, suspend and resume command codes, timing numbers, error model) are **made up** for two fictional vendors: real parts differ and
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
//! * **suspend / resume** of a running program or erase so a read can go first;
//! * a power cut leaves a program in progress as a torn page, an erase in progress as a torn block, and a cache-program page that had not started
//!   as erased.

use alloc::vec;
use alloc::vec::Vec;

use crate::config::*;

/// Spare bytes per page.
pub const SPARE_SIZE: usize = 160;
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
    pub t_r_ns: u64,
    pub t_prog_ns: u64,
    pub t_bers_ns: u64,
    /// Busy after a cache read / program command (`31h`, `15h`) before the register is free.
    pub t_cbsy_ns: u64,
    /// Busy after the plane-queueing commands (`11h`, `32h`).
    pub t_dbsy_ns: u64,
    pub t_suspend_ns: u64,
    pub t_resume_ns: u64,
    /// Vendor command bytes.
    pub cmd_suspend: u8,
    pub cmd_resume: u8,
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
    pub suspend: bool,
    /// The interface runs in Toggle mode (timing only here: cycle time and double data rate; the command set is the same in this model).
    pub toggle: bool,
    /// Time of one command / address cycle on the bus, and of one data byte pair.
    pub cycle_ns: u64,
}

const RETRY_A: [[u8; 4]; 6] = [[0x00, 0x00, 0x00, 0x00], [0x02, 0x04, 0x02, 0x00], [0x04, 0x08, 0x04, 0x00], [0xFE, 0xFC, 0xFE, 0x00], [0xFC, 0xF8, 0xFC, 0x00], [0xFA, 0xF4, 0xFA, 0x00]];
const RETRY_B: [[u8; 4]; 4] = [[0x00, 0x00, 0x00, 0x00], [0x01, 0x01, 0x00, 0x00], [0x02, 0x02, 0x01, 0x00], [0x03, 0x03, 0x02, 0x01]];

/// Fictional vendor A: ONFI-style, read level through feature `89h`, six levels, suspend `B0h` / resume `D0h`.
pub const VENDOR_A: Profile = Profile {
    name: "SimFlash-A (ONFI)",
    id: [0xA5, 0x3C, 0x00, 0x26, 0x64],
    t_r_ns: T_READ_NS,
    t_prog_ns: T_PROG_NS,
    t_bers_ns: T_ERASE_NS,
    t_cbsy_ns: crate::config::model(3_000),
    t_dbsy_ns: crate::config::model(500),
    t_suspend_ns: crate::config::model(20_000),
    t_resume_ns: crate::config::model(10_000),
    cmd_suspend: 0xB0,
    cmd_resume: 0xD0,
    retry_feature: 0x89,
    retry_table: &RETRY_A,
    rber_base_milli: RBER_BASE_MILLI,
    rber_slope_milli: RBER_SLOPE_MILLI,
    pe_per_level: 500,
    level_penalty: 4,
    ecc_bits: 8,
    cache_ops: true,
    multi_plane: true,
    suspend: true,
    toggle: false,
    cycle_ns: crate::config::model(10),
};

/// Fictional vendor B: Toggle interface, a different feature address and table, four levels, other suspend codes, no multi-plane read.
pub const VENDOR_B: Profile = Profile {
    name: "SimFlash-B (Toggle)",
    id: [0xB7, 0x4D, 0x10, 0x16, 0x42],
    t_r_ns: crate::config::model(70_000),
    t_prog_ns: crate::config::model(600_000),
    t_bers_ns: crate::config::model(4_500_000),
    t_cbsy_ns: crate::config::model(4_000),
    t_dbsy_ns: crate::config::model(700),
    t_suspend_ns: crate::config::model(30_000),
    t_resume_ns: crate::config::model(15_000),
    cmd_suspend: 0xB1,
    cmd_resume: 0xB2,
    retry_feature: 0xA0,
    retry_table: &RETRY_B,
    rber_base_milli: 300,
    rber_slope_milli: 3,
    pe_per_level: 700,
    level_penalty: 4,
    ecc_bits: 8,
    cache_ops: true,
    multi_plane: true,
    suspend: true,
    toggle: true,
    cycle_ns: crate::config::model(5),
};

/// The profiles this firmware knows, picked by the manufacturer and device bytes of the read ID.
pub const PROFILES: [&Profile; 2] = [&VENDOR_A, &VENDOR_B];

pub fn profile_for_id(id: &[u8]) -> Option<&'static Profile> {
    PROFILES.iter().copied().find(|p| id.len() >= 2 && p.id[0] == id[0] && p.id[1] == id[1])
}

/// CRC-16 of the parameter page: polynomial 8005h, initial value 4F4Eh (from memory of ONFI).
pub fn param_crc(b: &[u8]) -> u16 {
    let mut crc: u16 = 0x4F4E;
    for &byte in b {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x8005 } else { crc << 1 };
        }
    }
    crc
}

/// The 256-byte parameter page a die of this geometry and profile reports (the first copy; the chip returns three).
pub fn build_param_page(p: &Profile) -> [u8; 256] {
    let mut b = [0u8; 256];
    b[0..4].copy_from_slice(b"ONFI");
    b[4] = 0x20; // revision: 2.x (bit 5 of the 16-bit field)
    let features: u16 = (1 << 1) | (1 << 3) | if p.multi_plane { 1 << 4 } else { 0 }; // multiple LUN, interleaved, multi-plane
    b[6..8].copy_from_slice(&features.to_le_bytes());
    let opt: u16 = (p.cache_ops as u16) | ((p.cache_ops as u16) << 1) | ((p.suspend as u16) << 7);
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
    b[133..135].copy_from_slice(&((p.t_prog_ns / 1000) as u16).to_le_bytes());
    b[135..137].copy_from_slice(&((p.t_bers_ns / 1000) as u16).to_le_bytes());
    b[137..139].copy_from_slice(&((p.t_r_ns / 1000) as u16).to_le_bytes());
    let crc = param_crc(&b[..254]);
    b[254..256].copy_from_slice(&crc.to_le_bytes());
    b
}

fn pad_str(dst: &mut [u8], s: &str) {
    for (i, d) in dst.iter_mut().enumerate() {
        *d = s.as_bytes().get(i).copied().unwrap_or(b' ');
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Kind {
    Program,
    Erase,
}

/// An array operation the die has accepted.
#[derive(Clone, Copy, Debug)]
struct Op {
    kind: Kind,
    start: u64,
    end: u64,
    planes: u8,
    blk: [u32; PLANES],
    page: [u16; PLANES],
    failed: bool,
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
    rng: u64,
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
    // timing
    array_end: u64,
    reg_ready: u64,
    fail: bool,
    last_read: Option<(u32, u16)>, // block and page the data register holds, for cache read
    ops: [Option<Op>; 4],
    suspended: Option<(Op, u64)>,
    pub stats: ChipStats,
}

#[derive(Clone, Copy, Default, Debug)]
pub struct ChipStats {
    pub reads: u64,
    pub programs: u64,
    pub erases: u64,
    pub multi_plane_ops: u64,
    pub cache_ops: u64,
    pub suspends: u64,
    pub resumes: u64,
    pub raw_bits_flipped: u64,
}

impl SimChip {
    pub fn new(prof: Profile, seed: u32, factory_bad: &[usize]) -> Self {
        let blocks = BLOCKS_PER_DIE;
        let pages = blocks * PAGES_PER_BLOCK;
        let mut c = SimChip {
            prof,
            data: vec![0; pages * PAGE_SIZE],
            spare: vec![0; pages * SPARE_SIZE],
            blk: vec![BlkState::default(); blocks],
            injected: vec![0; pages],
            rng: if seed != 0 { seed as u64 } else { 1 },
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
            array_end: 0,
            reg_ready: 0,
            fail: false,
            last_read: None,
            ops: [None; 4],
            suspended: None,
            stats: ChipStats::default(),
        };
        for &b in factory_bad {
            c.blk[b].bad = true;
            c.set_spare_byte(b, 0, MARKER_OFF, 0x00);
            c.set_spare_byte(b, PAGES_PER_BLOCK - 1, MARKER_OFF, 0x00);
        }
        c
    }

    pub fn profile(&self) -> &Profile {
        &self.prof
    }

    fn rnd(&mut self) -> u32 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.rng = x;
        (x.wrapping_mul(2685821657736338717) >> 32) as u32
    }

    fn set_spare_byte(&mut self, blk: usize, page: usize, off: usize, v: u8) {
        self.spare[(blk * PAGES_PER_BLOCK + page) * SPARE_SIZE + off] = !v;
    }

    // ---- the pins ----

    /// A command cycle completed at time `t`.
    pub fn cmd(&mut self, c: u8, t: u64) {
        if self.prof.suspend && c == self.prof.cmd_suspend && c != C_ERASE_CONFIRM {
            return self.suspend(t);
        }
        match c {
            C_RESET => self.reset(t),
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
                self.reg_ready = t + self.prof.t_dbsy_ns;
                self.mode = Mode::Idle;
            }
            C_READ_CONFIRM => self.start_read(t),
            C_READ_CACHE_SEQ => self.cache_read(t, true),
            C_READ_CACHE_END => self.cache_read(t, false),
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
            C_PROGRAM_MP => self.queue_program_plane(t),
            C_PROGRAM_CACHE => self.program(t, true),
            C_PROGRAM_CONFIRM => self.program(t, false),
            C_ERASE => {
                self.mode = Mode::EraseAddr;
                self.addr_n = 0;
            }
            C_ERASE_CONFIRM => {
                if self.suspended.is_some() && self.prof.cmd_resume == C_ERASE_CONFIRM && self.mode != Mode::EraseAddr && self.nrows == 0 {
                    self.resume(t);
                } else {
                    self.erase(t);
                }
            }
            x if self.prof.suspend && x == self.prof.cmd_resume => self.resume(t),
            _ => {}
        }
    }

    /// Address cycles completed at time `t`.
    pub fn addr(&mut self, a: &[u8], _t: u64) {
        for &b in a {
            match self.mode {
                Mode::ReadAddr | Mode::ProgAddr | Mode::ColAddrMp => {
                    if self.addr_n < 5 {
                        self.addr_buf[self.addr_n] = b;
                        self.addr_n += 1;
                    }
                    if self.addr_n == 5 {
                        self.cur_col = (self.addr_buf[0] as usize) | ((self.addr_buf[1] as usize) << 8);
                        self.cur_row = (self.addr_buf[2] as u32) | ((self.addr_buf[3] as u32) << 8) | ((self.addr_buf[4] as u32) << 16);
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
                        let row = (self.addr_buf[0] as u32) | ((self.addr_buf[1] as u32) << 8) | ((self.addr_buf[2] as u32) << 16);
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
    pub fn data_in(&mut self, d: &[u8], t: u64) {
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
                    self.array_end = self.array_end.max(t); // tFEAT is short; the controller waits on status
                }
                self.mode = Mode::Idle;
            }
            _ => {}
        }
    }

    /// Data out of the die: status, ID, parameter page, features, or the selected page register from the current column.
    pub fn data_out(&mut self, o: &mut [u8], t: u64) {
        match self.out {
            Out::Status => {
                if let Some(b) = o.first_mut() {
                    *b = self.status(t);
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

    pub fn status(&self, t: u64) -> u8 {
        let mut s = ST_WP;
        if t >= self.reg_ready {
            s |= ST_RDY;
        }
        if t >= self.array_end && self.suspended.is_none() {
            s |= ST_ARDY;
        }
        if self.fail {
            s |= ST_FAIL;
        }
        s
    }

    /// The R/B# pin: when the die can take a new command (array idle, or suspended with the suspend done).
    pub fn array_ready_at(&self) -> u64 {
        self.array_end
    }

    /// When the registers can be read or loaded.
    pub fn reg_ready_at(&self) -> u64 {
        self.reg_ready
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
        let best = (pe / self.prof.pe_per_level.max(1)).min(self.prof.retry_table.len() as u32 - 1).max(self.blk[blk].best_level as u32);
        let dist = (self.level as i32 - best as i32).unsigned_abs();
        (base + self.injected[ppn] as u32) * (1 + self.prof.level_penalty * dist)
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
            self.stats.raw_bits_flipped += n as u64;
        }
    }

    fn start_read(&mut self, t: u64) {
        let (blk0, page0) = Self::row_split(self.cur_row);
        let mut n = self.nrows;
        if n < PLANES {
            self.rows[n] = self.cur_row;
            n += 1;
        }
        self.nrows = 0;
        let start = t.max(self.array_end);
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
        self.array_end = start + self.prof.t_r_ns;
        self.reg_ready = self.array_end;
        self.out_plane = blk0 & 1;
        self.col = self.cur_col;
        self.out = Out::Page;
        self.mode = Mode::Idle;
    }

    /// `31h`: move the data register to the cache register and start reading the next page of the block; `3Fh`: just move it.
    fn cache_read(&mut self, t: u64, next: bool) {
        let Some((blk, page)) = self.last_read else { return };
        let (blk, page) = (blk as usize, page as usize);
        let p = blk & 1;
        let start = t.max(self.array_end); // the page being read must have finished
        self.creg[p].copy_from_slice(&self.preg[p]);
        self.out_plane = p;
        self.col = 0;
        self.out = Out::Page;
        self.stats.cache_ops += 1;
        if next && page + 1 < PAGES_PER_BLOCK {
            self.load_register(p, blk, page + 1);
            self.last_read = Some((blk as u32, page as u16 + 1));
            self.reg_ready = start + self.prof.t_cbsy_ns;
            self.array_end = start + self.prof.t_r_ns;
        } else {
            self.last_read = None;
            self.reg_ready = start + self.prof.t_cbsy_ns;
            self.array_end = start;
        }
    }

    fn queue_program_plane(&mut self, t: u64) {
        self.rows[self.nrows.min(PLANES - 1)] = self.cur_row;
        self.nrows = (self.nrows + 1).min(PLANES);
        self.reg_ready = t + self.prof.t_dbsy_ns;
        self.mode = Mode::Idle;
        self.stats.multi_plane_ops += 1;
    }

    fn program(&mut self, t: u64, cache: bool) {
        let mut n = self.nrows;
        if n < PLANES {
            self.rows[n] = self.cur_row;
            n += 1;
        }
        self.nrows = 0;
        self.mode = Mode::Idle;
        let start = t.max(self.array_end);
        let mut op = Op { kind: Kind::Program, start, end: start + self.prof.t_prog_ns, planes: 0, blk: [0; PLANES], page: [0; PLANES], failed: false };
        self.fail = false;
        for i in 0..n {
            let (blk, page) = Self::row_split(self.rows[i]);
            let plane = blk & 1;
            if blk >= BLOCKS_PER_DIE || page >= PAGES_PER_BLOCK || self.blk[blk].bad || page != self.blk[blk].next_page as usize {
                op.failed = true; // out of order, bad block, out of range: the chip rejects it
                continue;
            }
            let ppn = blk * PAGES_PER_BLOCK + page;
            self.blk[blk].next_page += 1;
            self.stats.programs += 1;
            if self.blk[blk].fail_next {
                self.blk[blk].fail_next = false;
                op.failed = true;
            }
            for (d, s) in self.data[ppn * PAGE_SIZE..(ppn + 1) * PAGE_SIZE].iter_mut().zip(&self.creg[plane][..PAGE_SIZE]) {
                *d = !*s;
            }
            for (d, s) in self.spare[ppn * SPARE_SIZE..(ppn + 1) * SPARE_SIZE].iter_mut().zip(&self.creg[plane][PAGE_SIZE..]) {
                *d = !*s;
            }
            op.blk[plane] = blk as u32;
            op.page[plane] = page as u16;
            op.planes |= 1 << plane;
        }
        for r in self.creg.iter_mut() {
            r.fill(0xFF);
        }
        self.fail = op.failed;
        self.array_end = op.end;
        self.reg_ready = if cache { start + self.prof.t_cbsy_ns } else { op.end };
        if cache {
            self.stats.cache_ops += 1;
        }
        self.note(op);
    }

    fn erase(&mut self, t: u64) {
        let n = self.nrows;
        self.nrows = 0;
        self.mode = Mode::Idle;
        let start = t.max(self.array_end);
        let mut op = Op { kind: Kind::Erase, start, end: start + self.prof.t_bers_ns, planes: 0, blk: [0; PLANES], page: [0; PLANES], failed: false };
        self.fail = false;
        for i in 0..n {
            let (blk, _) = Self::row_split(self.rows[i]);
            if blk >= BLOCKS_PER_DIE || self.blk[blk].bad {
                op.failed = true;
                continue;
            }
            self.blk[blk].pe += 1;
            self.stats.erases += 1;
            let b = blk * PAGES_PER_BLOCK;
            self.data[b * PAGE_SIZE..(b + PAGES_PER_BLOCK) * PAGE_SIZE].fill(0);
            self.spare[b * SPARE_SIZE..(b + PAGES_PER_BLOCK) * SPARE_SIZE].fill(0);
            self.injected[b..b + PAGES_PER_BLOCK].fill(0);
            self.blk[blk].next_page = 0;
            self.blk[blk].best_level = 0;
            if self.blk[blk].pe > self.endurance {
                self.blk[blk].bad = true;
                op.failed = true;
            }
            let plane = blk & 1;
            op.blk[plane] = blk as u32;
            op.planes |= 1 << plane;
        }
        if n > 1 {
            self.stats.multi_plane_ops += 1;
        }
        self.fail = op.failed;
        self.array_end = op.end;
        self.reg_ready = op.end;
        self.note(op);
    }

    fn note(&mut self, op: Op) {
        // keep the last four operations for a power cut; an older one has certainly finished
        for i in (1..4).rev() {
            self.ops[i] = self.ops[i - 1];
        }
        self.ops[0] = Some(op);
    }

    fn suspend(&mut self, t: u64) {
        if let Some(op) = self.ops[0] {
            if t < op.end && t >= op.start && self.suspended.is_none() {
                self.suspended = Some((op, op.end - t));
                self.ops[0].as_mut().unwrap().end = u64::MAX; // unknown until resumed: a power cut finds it unfinished
                self.array_end = t + self.prof.t_suspend_ns;
                self.reg_ready = self.array_end;
                self.stats.suspends += 1;
            }
        }
    }

    fn resume(&mut self, t: u64) {
        if let Some((op, remaining)) = self.suspended.take() {
            let start = t.max(self.array_end);
            let end = start + self.prof.t_resume_ns + remaining;
            if let Some(o) = self.ops[0].as_mut() {
                o.end = end;
            }
            let _ = op;
            self.array_end = end;
            self.reg_ready = end;
            self.stats.resumes += 1;
        }
    }

    fn reset(&mut self, t: u64) {
        self.cut(t); // whatever the array was doing is abandoned
        self.mode = Mode::Idle;
        self.out = Out::None;
        self.nrows = 0;
        self.level = 0;
        self.features = [[0; 4]; 256];
        self.suspended = None;
        self.fail = false;
        self.last_read = None;
        self.array_end = t + 5_000;
        self.reg_ready = self.array_end;
    }

    // ---- power ----

    /// Power is lost at `t`: what the array was doing is cut short.  Returns (torn programs, reverted programs, torn erases).
    pub fn power_cut(&mut self, t: u64) -> (u32, u32, u32) {
        self.cut(t)
    }

    fn cut(&mut self, t: u64) -> (u32, u32, u32) {
        let (mut tp, mut rp, mut te) = (0, 0, 0);
        let ops = self.ops;
        for op in ops.iter().flatten() {
            if op.end <= t {
                continue;
            }
            for plane in 0..PLANES {
                if op.planes & (1 << plane) == 0 {
                    continue;
                }
                let blk = op.blk[plane] as usize;
                match op.kind {
                    Kind::Program => {
                        let page = op.page[plane] as usize;
                        let ppn = blk * PAGES_PER_BLOCK + page;
                        if op.start >= t {
                            // never started: the page is still erased
                            self.data[ppn * PAGE_SIZE..(ppn + 1) * PAGE_SIZE].fill(0);
                            self.spare[ppn * SPARE_SIZE..(ppn + 1) * SPARE_SIZE].fill(0);
                            self.blk[blk].next_page = self.blk[blk].next_page.min(page as u16);
                            rp += 1;
                        } else {
                            self.scramble(ppn);
                            tp += 1;
                        }
                    }
                    Kind::Erase => {
                        let b = blk * PAGES_PER_BLOCK;
                        for p in 0..PAGES_PER_BLOCK {
                            self.scramble(b + p);
                        }
                        self.blk[blk].next_page = PAGES_PER_BLOCK as u16; // nothing to program until it is erased again
                        te += 1;
                    }
                }
            }
        }
        self.ops = [None; 4];
        self.suspended = None;
        (tp, rp, te)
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

    /// Power cycle: the registers and timing restart, the cells keep their contents.
    pub fn power_on(&mut self) {
        self.mode = Mode::Idle;
        self.out = Out::None;
        self.nrows = 0;
        self.level = 0;
        self.features = [[0; 4]; 256];
        self.array_end = 0;
        self.reg_ready = 0;
        self.fail = false;
        self.last_read = None;
        self.suspended = None;
        self.ops = [None; 4];
    }

    // ---- test and model access ----

    /// The page's stored bytes, without errors or timing: (data, spare).
    pub fn peek(&self, blk: usize, page: usize, data: &mut [u8], spare: &mut [u8]) {
        let ppn = blk * PAGES_PER_BLOCK + page;
        for (d, s) in data.iter_mut().zip(&self.data[ppn * PAGE_SIZE..(ppn + 1) * PAGE_SIZE]) {
            *d = !*s;
        }
        for (d, s) in spare.iter_mut().zip(&self.spare[ppn * SPARE_SIZE..(ppn + 1) * SPARE_SIZE]) {
            *d = !*s;
        }
    }

    pub fn next_page(&self, blk: usize) -> usize {
        self.blk[blk].next_page as usize
    }

    pub fn pe_cycles(&self, blk: usize) -> u32 {
        self.blk[blk].pe
    }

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
    pub fn level(&self) -> u8 {
        self.level
    }

    pub fn set_pe(&mut self, blk: usize, pe: u32) {
        self.blk[blk].pe = pe;
    }
}

/// One chip enable of a NAND bus, as the controller sees it: the cycle-level interface.  The controller (`nandctl.rs`) decides *when* each
/// cycle happens (it owns the bus); the chip says when it is ready.  A driver for real flash implements this over the controller's pins or peripheral;
/// the hooks at the end are for the simulator and default to doing nothing.
pub trait NandChip {
    /// A command cycle, completed at time `t`.
    fn cmd(&mut self, c: u8, t: u64);
    /// Address cycles, completed at `t`.
    fn addr(&mut self, a: &[u8], t: u64);
    /// Data to the chip.
    fn data_in(&mut self, d: &[u8], t: u64);
    /// Data from the chip (status, ID, parameter page, a page register).
    fn data_out(&mut self, o: &mut [u8], t: u64);
    /// The status byte as read at `t`.
    fn status(&self, t: u64) -> u8;
    /// R/B#: when the array is idle and a new command is accepted.
    fn array_ready_at(&self) -> u64;
    /// When the page registers may be read or loaded (earlier than the array in cache operations).
    fn reg_ready_at(&self) -> u64;

    // ---- simulation hooks ----
    /// Power is lost at `t` (returns torn programs, reverted programs, torn erases).
    fn power_cut(&mut self, _t: u64) -> (u32, u32, u32) {
        (0, 0, 0)
    }
    /// Power came back: registers and timing restart.
    fn power_on(&mut self) {}
    /// The stored bytes of a page, free of read errors and without timing.  `false`: the chip cannot (the controller then cannot rebuild its map).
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
    fn cmd(&mut self, c: u8, t: u64) {
        SimChip::cmd(self, c, t)
    }
    fn addr(&mut self, a: &[u8], t: u64) {
        SimChip::addr(self, a, t)
    }
    fn data_in(&mut self, d: &[u8], t: u64) {
        SimChip::data_in(self, d, t)
    }
    fn data_out(&mut self, o: &mut [u8], t: u64) {
        SimChip::data_out(self, o, t)
    }
    fn status(&self, t: u64) -> u8 {
        SimChip::status(self, t)
    }
    fn array_ready_at(&self) -> u64 {
        SimChip::array_ready_at(self)
    }
    fn reg_ready_at(&self) -> u64 {
        SimChip::reg_ready_at(self)
    }
    fn power_cut(&mut self, t: u64) -> (u32, u32, u32) {
        SimChip::power_cut(self, t)
    }
    fn power_on(&mut self) {
        SimChip::power_on(self)
    }
    fn peek(&self, blk: usize, page: usize, data: &mut [u8], spare: &mut [u8]) -> bool {
        SimChip::peek(self, blk, page, data, spare);
        true
    }
    fn pe_cycles(&self, blk: usize) -> u32 {
        SimChip::pe_cycles(self, blk)
    }
    fn inject_read_errors(&mut self, blk: usize, page: usize, bits: u16) {
        SimChip::inject_read_errors(self, blk, page, bits)
    }
    fn inject_program_fail(&mut self, blk: usize) {
        SimChip::inject_program_fail(self, blk)
    }
    fn set_endurance(&mut self, pe: u32) {
        SimChip::set_endurance(self, pe)
    }
}
