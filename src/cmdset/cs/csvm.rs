//! CSVM: the small register machine that runs *downloadable* computational
//! programs (program type C0h, "vendor specific").
//!
//! A real computational-storage drive runs native or eBPF code; an emulator
//! cannot execute arbitrary machine code, so downloadable programs here are
//! CSVM images.  They are really loaded, validated, activated and executed
//! over subsystem-local-memory ranges, with a step budget that also drives
//! the timing model.
//!
//! ## Image format (little endian)
//! ```text
//! 0   "CSVM"          magic
//! 4   u16             ISA version (1)
//! 6   u16             reserved (0)
//! 8   u32             number of instructions N (1 ..= MAX_INSNS)
//! 12  N x 8 bytes     instructions:  op a b c imm(i32)
//! ```
//! The image length must be exactly `12 + 8 N`.
//!
//! ## Machine
//! 16 registers `r0..r15` (u64).  On entry `r0 = CPARAM1`, `r1 = CPARAM2`,
//! `r2` = total bytes of the mapped memory ranges, `r3` = bytes of program
//! data (the part of the Execute Program data buffer after the range list),
//! all others 0.  *Memory* is the concatenation of the memory ranges in
//! order, addressed from 0; *program data* is a separate read-only byte array.
//! Any access outside either faults.  `HALT a` ends the program and returns
//! `r[a]` as the 64-bit program return value.

use alloc::vec::Vec;

pub const MAGIC: [u8; 4] = *b"CSVM";
pub const ISA_VERSION: u16 = 1;
pub const HEADER_LEN: usize = 12;
pub const INSN_LEN: usize = 8;
pub const MAX_INSNS: usize = 2048;
pub const NUM_REGS: usize = 16;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OpCode {
    Halt,
    Movi,
    Mov,
    Add,
    Sub,
    Mul,
    And,
    Or,
    Xor,
    Shl,
    Shr,
    Addi,
    Ldb,
    Stb,
    Ldw,
    Stw,
    Ldp,
    Jmp,
    Jeq,
    Jne,
    Jlt,
    Jge,
}

impl OpCode {
    const ALL: [OpCode; 22] = [
        OpCode::Halt,
        OpCode::Movi,
        OpCode::Mov,
        OpCode::Add,
        OpCode::Sub,
        OpCode::Mul,
        OpCode::And,
        OpCode::Or,
        OpCode::Xor,
        OpCode::Shl,
        OpCode::Shr,
        OpCode::Addi,
        OpCode::Ldb,
        OpCode::Stb,
        OpCode::Ldw,
        OpCode::Stw,
        OpCode::Ldp,
        OpCode::Jmp,
        OpCode::Jeq,
        OpCode::Jne,
        OpCode::Jlt,
        OpCode::Jge,
    ];

    pub fn code(self) -> u8 {
        self as u8
    }
    pub fn from_code(c: u8) -> Option<OpCode> {
        Self::ALL.get(c as usize).copied()
    }
    fn is_jump(self) -> bool {
        matches!(self, OpCode::Jmp | OpCode::Jeq | OpCode::Jne | OpCode::Jlt | OpCode::Jge)
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Insn {
    pub op: OpCode,
    pub a: u8,
    pub b: u8,
    pub c: u8,
    pub imm: i32,
}

// ---- assembler helpers (host side / tests) --------------------------------------------------

const fn i(op: OpCode, a: u8, b: u8, c: u8, imm: i32) -> Insn {
    Insn { op, a, b, c, imm }
}
/// Return `r[a]`.
pub const fn halt(a: u8) -> Insn { i(OpCode::Halt, a, 0, 0, 0) }
pub const fn movi(a: u8, imm: i32) -> Insn { i(OpCode::Movi, a, 0, 0, imm) }
pub const fn mov(a: u8, b: u8) -> Insn { i(OpCode::Mov, a, b, 0, 0) }
pub const fn add(a: u8, b: u8, c: u8) -> Insn { i(OpCode::Add, a, b, c, 0) }
pub const fn sub(a: u8, b: u8, c: u8) -> Insn { i(OpCode::Sub, a, b, c, 0) }
pub const fn mul(a: u8, b: u8, c: u8) -> Insn { i(OpCode::Mul, a, b, c, 0) }
pub const fn and(a: u8, b: u8, c: u8) -> Insn { i(OpCode::And, a, b, c, 0) }
pub const fn or(a: u8, b: u8, c: u8) -> Insn { i(OpCode::Or, a, b, c, 0) }
pub const fn xor(a: u8, b: u8, c: u8) -> Insn { i(OpCode::Xor, a, b, c, 0) }
pub const fn shl(a: u8, b: u8, c: u8) -> Insn { i(OpCode::Shl, a, b, c, 0) }
pub const fn shr(a: u8, b: u8, c: u8) -> Insn { i(OpCode::Shr, a, b, c, 0) }
/// `r[a] = r[b] + imm`
pub const fn addi(a: u8, b: u8, imm: i32) -> Insn { i(OpCode::Addi, a, b, 0, imm) }
/// `r[a] = mem[r[b]]` (byte)
pub const fn ldb(a: u8, b: u8) -> Insn { i(OpCode::Ldb, a, b, 0, 0) }
/// `mem[r[b]] = r[a] as u8`
pub const fn stb(a: u8, b: u8) -> Insn { i(OpCode::Stb, a, b, 0, 0) }
/// `r[a] = mem32[r[b]]`
pub const fn ldw(a: u8, b: u8) -> Insn { i(OpCode::Ldw, a, b, 0, 0) }
pub const fn stw(a: u8, b: u8) -> Insn { i(OpCode::Stw, a, b, 0, 0) }
/// `r[a] = program_data[r[b]]`
pub const fn ldp(a: u8, b: u8) -> Insn { i(OpCode::Ldp, a, b, 0, 0) }
/// Jump to instruction index `target`.
pub const fn jmp(target: i32) -> Insn { i(OpCode::Jmp, 0, 0, 0, target) }
pub const fn jeq(a: u8, b: u8, target: i32) -> Insn { i(OpCode::Jeq, a, b, 0, target) }
pub const fn jne(a: u8, b: u8, target: i32) -> Insn { i(OpCode::Jne, a, b, 0, target) }
/// Jump if `r[a] < r[b]` (unsigned).
pub const fn jlt(a: u8, b: u8, target: i32) -> Insn { i(OpCode::Jlt, a, b, 0, target) }
/// Jump if `r[a] >= r[b]` (unsigned).
pub const fn jge(a: u8, b: u8, target: i32) -> Insn { i(OpCode::Jge, a, b, 0, target) }

/// Encode instructions as a program image.
pub fn assemble(code: &[Insn]) -> Vec<u8> {
    let mut v = Vec::with_capacity(HEADER_LEN + code.len() * INSN_LEN);
    v.extend_from_slice(&MAGIC);
    v.extend_from_slice(&ISA_VERSION.to_le_bytes());
    v.extend_from_slice(&0u16.to_le_bytes());
    v.extend_from_slice(&(code.len() as u32).to_le_bytes());
    for x in code {
        v.extend_from_slice(&[x.op.code(), x.a, x.b, x.c]);
        v.extend_from_slice(&x.imm.to_le_bytes());
    }
    v
}

// ---- validation -----------------------------------------------------------------------------

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum ImageError {
    TooShort,
    BadMagic,
    BadVersion,
    /// No instructions, or more than `MAX_INSNS`.
    BadCount,
    /// Length is not `12 + 8 N`.
    BadLength,
    BadOpcode(usize),
    BadRegister(usize),
    BadTarget(usize),
}

/// Validate and decode an image.  Everything that could crash the interpreter
/// (unknown opcodes, register numbers, jump targets) is rejected here.
pub fn decode(image: &[u8]) -> Result<Vec<Insn>, ImageError> {
    if image.len() < HEADER_LEN {
        return Err(ImageError::TooShort);
    }
    if image[0..4] != MAGIC {
        return Err(ImageError::BadMagic);
    }
    if u16::from_le_bytes([image[4], image[5]]) != ISA_VERSION {
        return Err(ImageError::BadVersion);
    }
    let n = u32::from_le_bytes([image[8], image[9], image[10], image[11]]) as usize;
    if n == 0 || n > MAX_INSNS {
        return Err(ImageError::BadCount);
    }
    if image.len() != HEADER_LEN + n * INSN_LEN {
        return Err(ImageError::BadLength);
    }
    let mut out = Vec::with_capacity(n);
    for k in 0..n {
        let o = HEADER_LEN + k * INSN_LEN;
        let op = OpCode::from_code(image[o]).ok_or(ImageError::BadOpcode(k))?;
        let (a, b, c) = (image[o + 1], image[o + 2], image[o + 3]);
        if a as usize >= NUM_REGS || b as usize >= NUM_REGS || c as usize >= NUM_REGS {
            return Err(ImageError::BadRegister(k));
        }
        let imm = i32::from_le_bytes([image[o + 4], image[o + 5], image[o + 6], image[o + 7]]);
        if op.is_jump() && (imm < 0 || imm as usize >= n) {
            return Err(ImageError::BadTarget(k));
        }
        out.push(Insn { op, a, b, c, imm });
    }
    Ok(out)
}

// ---- interpreter ------------------------------------------------------------------------------

/// The memory a program sees: byte addressable, offsets from 0 (defined in `compute.rs`, shared with the eBPF interpreter).
pub use crate::compute::Mem;

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum Fault {
    /// Access outside the mapped memory ranges / program data.
    OutOfBounds,
    /// More than the allowed number of steps (probably an endless loop).
    StepLimit,
    /// Ran past the last instruction without HALT.
    FallOffEnd,
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub struct RunOk {
    pub value: u64,
    pub steps: u64,
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub struct RunErr {
    pub fault: Fault,
    pub steps: u64,
}

pub fn run(
    code: &[Insn],
    mem: &mut dyn Mem,
    pdata: &[u8],
    p1: u64,
    p2: u64,
    max_steps: u64,
) -> Result<RunOk, RunErr> {
    let mut r = [0u64; NUM_REGS];
    r[0] = p1;
    r[1] = p2;
    r[2] = mem.len();
    r[3] = pdata.len() as u64;
    let mut pc = 0usize;
    let mut steps = 0u64;
    loop {
        if steps >= max_steps {
            return Err(RunErr { fault: Fault::StepLimit, steps });
        }
        let ins = match code.get(pc) {
            Some(x) => *x,
            None => return Err(RunErr { fault: Fault::FallOffEnd, steps }),
        };
        steps += 1;
        let oob = RunErr { fault: Fault::OutOfBounds, steps };
        let (a, b, c) = (ins.a as usize, ins.b as usize, ins.c as usize);
        let mut next = pc + 1;
        match ins.op {
            OpCode::Halt => return Ok(RunOk { value: r[a], steps }),
            OpCode::Movi => r[a] = ins.imm as i64 as u64,
            OpCode::Mov => r[a] = r[b],
            OpCode::Add => r[a] = r[b].wrapping_add(r[c]),
            OpCode::Sub => r[a] = r[b].wrapping_sub(r[c]),
            OpCode::Mul => r[a] = r[b].wrapping_mul(r[c]),
            OpCode::And => r[a] = r[b] & r[c],
            OpCode::Or => r[a] = r[b] | r[c],
            OpCode::Xor => r[a] = r[b] ^ r[c],
            OpCode::Shl => r[a] = r[b] << (r[c] & 63),
            OpCode::Shr => r[a] = r[b] >> (r[c] & 63),
            OpCode::Addi => r[a] = r[b].wrapping_add(ins.imm as i64 as u64),
            OpCode::Ldb => r[a] = mem.load(r[b]).ok_or(oob)? as u64,
            OpCode::Stb => {
                if !mem.store(r[b], r[a] as u8) {
                    return Err(oob);
                }
            }
            OpCode::Ldw => {
                let base = r[b];
                if base.checked_add(4).map_or(true, |e| e > mem.len()) {
                    return Err(oob);
                }
                let mut v = 0u32;
                for k in 0..4u64 {
                    v |= (mem.load(base + k).ok_or(oob)? as u32) << (8 * k);
                }
                r[a] = v as u64;
            }
            OpCode::Stw => {
                let base = r[b];
                if base.checked_add(4).map_or(true, |e| e > mem.len()) {
                    return Err(oob);
                }
                for k in 0..4u64 {
                    if !mem.store(base + k, (r[a] >> (8 * k)) as u8) {
                        return Err(oob);
                    }
                }
            }
            OpCode::Ldp => {
                r[a] = *pdata.get(usize::try_from(r[b]).map_err(|_| oob)?).ok_or(oob)? as u64;
            }
            OpCode::Jmp => next = ins.imm as usize,
            OpCode::Jeq => {
                if r[a] == r[b] {
                    next = ins.imm as usize
                }
            }
            OpCode::Jne => {
                if r[a] != r[b] {
                    next = ins.imm as usize
                }
            }
            OpCode::Jlt => {
                if r[a] < r[b] {
                    next = ins.imm as usize
                }
            }
            OpCode::Jge => {
                if r[a] >= r[b] {
                    next = ins.imm as usize
                }
            }
        }
        pc = next;
    }
}
