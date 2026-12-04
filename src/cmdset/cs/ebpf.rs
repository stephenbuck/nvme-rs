//! eBPF programs for the Computational Programs command set: a verifier and an interpreter.
//!
//! A program image is a plain eBPF instruction stream: 8 byte instructions (`opcode`, `dst | src << 4`, 16 bit
//! offset, 32 bit immediate, all little endian), `LD_IMM64` taking two slots, exactly what `clang -target bpf`
//! puts in a `.text` section.  There is no ELF loader, no maps and no BTF.
//!
//! **Execution model.**  R1 holds a pointer to the *context* (6 u64 at [`CTX_BASE`]: memory pointer, memory
//! length, program-data pointer, program-data length, command parameters 1 and 2), R10 the frame pointer of a
//! 512 byte stack.  R0 at `EXIT` is the program's result.  Pointers are 64 bit *virtual addresses* in four windows:
//! the context (read only), the memory ranges of the command ([`MEM_BASE`], read / write), the program data
//! buffer ([`DATA_BASE`], read only) and the stack ([`STACK_BASE`]).  Every access is range checked while it runs
//! (a fault fails the command), so unlike Linux this interpreter needs no pointer-type tracking in the verifier.
//!
//! **Verifier** (load time): length and alignment, every opcode known, register numbers, no write to R10, jump
//! targets inside the program and never into the middle of `LD_IMM64`, constant shift counts in range, known helpers
//! only, the last instruction an `EXIT` or an unconditional jump.  Loops are allowed; the step limit stops them.
//!
//! **Helpers** (`CALL imm`; R1-R5 are clobbered):
//! 1 `get_time_ns()`; 2 `crc32c(ptr, len, seed)`; 3 `memcpy(dst, src, len)`; 4 `memset(dst, byte, len)`; 5 `trace(value)`.
//!
//! The opcode map is from memory of the eBPF instruction set documentation (RFC 9669).  Not supported: 32 bit
//! signed division / modulo variants, sign-extending loads, `LD_ABS` / `LD_IND`, tail calls, BPF-to-BPF calls, maps,
//! `JMP32` `gotol`, atomics other than add / fetch-add.

use alloc::vec::Vec;

use crate::compute::Mem;

pub const INSN_BYTES: usize = 8;
pub const MAX_INSNS: usize = 2048;
pub const STACK_SIZE: u64 = 512;
pub const CTX_BASE: u64 = 0x1000_0000;
pub const CTX_LEN: u64 = 48;
pub const MEM_BASE: u64 = 0x2000_0000_0000;
pub const DATA_BASE: u64 = 0x3000_0000_0000;
pub const STACK_BASE: u64 = 0x4000_0000_0000;
pub const TRACE_MAX: usize = 64;

pub const HELPER_TIME: i32 = 1;
pub const HELPER_CRC32C: i32 = 2;
pub const HELPER_MEMCPY: i32 = 3;
pub const HELPER_MEMSET: i32 = 4;
pub const HELPER_TRACE: i32 = 5;

// classes
const LD: u8 = 0x00;
const LDX: u8 = 0x01;
const ST: u8 = 0x02;
const STX: u8 = 0x03;
const ALU: u8 = 0x04;
const JMP: u8 = 0x05;
const JMP32: u8 = 0x06;
const ALU64: u8 = 0x07;

/// One decoded instruction (an `LD_IMM64` is two entries; the second has opcode 0).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Insn {
    pub op: u8,
    pub dst: u8,
    pub src: u8,
    pub off: i16,
    pub imm: i32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum VerifyError {
    /// Empty, not a multiple of 8 bytes, or more than `MAX_INSNS`.
    BadLength,
    BadOpcode(usize),
    BadRegister(usize),
    WriteToFramePointer(usize),
    BadJump(usize),
    BadHelper(usize),
    BadShift(usize),
    /// Control can run off the end.
    FallsOffEnd,
    BadLdImm64(usize),
}

impl core::fmt::Display for VerifyError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            VerifyError::BadLength => f.write_str("program is empty, not a multiple of 8 bytes, or too long"),
            VerifyError::BadOpcode(pc) => write!(f, "bad opcode at instruction {pc}"),
            VerifyError::BadRegister(pc) => write!(f, "bad register at instruction {pc}"),
            VerifyError::WriteToFramePointer(pc) => write!(f, "write to the frame pointer at instruction {pc}"),
            VerifyError::BadJump(pc) => write!(f, "jump out of the program at instruction {pc}"),
            VerifyError::BadHelper(pc) => write!(f, "unknown helper at instruction {pc}"),
            VerifyError::BadShift(pc) => write!(f, "shift out of range at instruction {pc}"),
            VerifyError::FallsOffEnd => f.write_str("control can run off the end of the program"),
            VerifyError::BadLdImm64(pc) => write!(f, "malformed 64 bit load at instruction {pc}"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for VerifyError {}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    OutOfBounds,
    StepLimit,
    /// A helper argument was invalid (bad pointer or length).
    BadHelperArg,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RunOk {
    pub value: u64,
    pub steps: u64,
    pub trace: Vec<u64>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RunErr {
    pub fault: Fault,
    pub steps: u64,
    pub trace: Vec<u64>,
}

/// Parse and verify an image.
pub fn decode(image: &[u8]) -> Result<Vec<Insn>, VerifyError> {
    if image.is_empty() || !image.len().is_multiple_of(INSN_BYTES) || image.len() / INSN_BYTES > MAX_INSNS {
        return Err(VerifyError::BadLength);
    }
    let code: Vec<Insn> = image
        .as_chunks::<INSN_BYTES>().0.iter()
        .map(|b| Insn { op: b[0], dst: b[1] & 0xF, src: b[1] >> 4, off: i16::from_le_bytes([b[2], b[3]]), imm: i32::from_le_bytes([b[4], b[5], b[6], b[7]]) })
        .collect();
    verify(&code)?;
    Ok(code)
}

fn verify(code: &[Insn]) -> Result<(), VerifyError> {
    let n = code.len();
    // second slots of LD_IMM64
    let mut second = alloc::vec![false; n];
    let mut i = 0;
    while i < n {
        if code[i].op == 0x18 {
            if i + 1 >= n || code[i + 1].op != 0 || code[i + 1].dst != 0 || code[i + 1].src != 0 || code[i + 1].off != 0 {
                return Err(VerifyError::BadLdImm64(i));
            }
            second[i + 1] = true;
            i += 2;
        } else {
            i += 1;
        }
    }
    for (pc, ins) in code.iter().enumerate() {
        if second[pc] {
            continue;
        }
        if ins.dst > 10 || ins.src > 10 {
            return Err(VerifyError::BadRegister(pc));
        }
        let bad = VerifyError::BadOpcode(pc);
        let cls = ins.op & 7;
        let writes_dst = match cls {
            LD => {
                if ins.op != 0x18 {
                    return Err(bad);
                }
                true
            }
            LDX => {
                if ins.op & 0xE0 != 0x60 {
                    return Err(bad); // only MEM mode
                }
                true
            }
            ST => {
                if ins.op & 0xE0 != 0x60 {
                    return Err(bad);
                }
                false
            }
            STX => {
                match ins.op & 0xE0 {
                    0x60 => {}
                    0xC0 if (ins.op & 0x18 == 0x00 || ins.op & 0x18 == 0x18) && (ins.imm == 0 || ins.imm == 1) => {} // atomic add / fetch add, W or DW
                    _ => return Err(bad),
                }
                false
            }
            ALU | ALU64 => {
                let op = ins.op & 0xF0;
                match op {
                    0x00 | 0x10 | 0x20 | 0x30 | 0x40 | 0x50 | 0x90 | 0xA0 | 0xB0 => {}
                    0x60 | 0x70 | 0xC0 => {
                        if ins.op & 0x08 == 0 {
                            let lim = if cls == ALU { 32 } else { 64 };
                            if ins.imm < 0 || ins.imm >= lim {
                                return Err(VerifyError::BadShift(pc));
                            }
                        }
                    }
                    0x80 => {}
                    0xD0 => {
                        if !matches!(ins.imm, 16 | 32 | 64) {
                            return Err(bad);
                        }
                        if cls == ALU64 && ins.op != 0xD7 {
                            return Err(bad);
                        }
                    }
                    _ => return Err(bad),
                }
                true
            }
            JMP | JMP32 => {
                let op = ins.op & 0xF0;
                match op {
                    0x00 if cls == JMP && ins.op == 0x05 => {}
                    0x10 | 0x20 | 0x30 | 0x40 | 0x50 | 0x60 | 0x70 | 0xA0 | 0xB0 | 0xC0 | 0xD0 => {}
                    0x80 if cls == JMP && ins.op == 0x85 => {
                        if ins.src != 0 || !(HELPER_TIME..=HELPER_TRACE).contains(&ins.imm) {
                            return Err(VerifyError::BadHelper(pc));
                        }
                    }
                    0x90 if cls == JMP && ins.op == 0x95 => {}
                    _ => return Err(bad),
                }
                if !matches!(op, 0x80 | 0x90) {
                    let target = pc as i64 + 1 + i64::from(ins.off);
                    if target < 0 || target >= n as i64 || second[target as usize] {
                        return Err(VerifyError::BadJump(pc));
                    }
                }
                false
            }
            _ => return Err(bad),
        };
        if writes_dst && ins.dst == 10 {
            return Err(VerifyError::WriteToFramePointer(pc));
        }
    }
    let last = code.last().expect("an empty image was rejected above (BadLength)");
    if !(last.op == 0x95 || last.op == 0x05) {
        return Err(VerifyError::FallsOffEnd);
    }
    Ok(())
}

struct Machine<'a> {
    mem: &'a mut dyn Mem,
    pdata: &'a [u8],
    ctx: [u8; CTX_LEN as usize],
    stack: [u8; STACK_SIZE as usize],
    trace: Vec<u64>,
}

enum Win {
    Ctx(usize),
    Mem(u64),
    Data(usize),
    Stack(usize),
}

impl Machine<'_> {
    fn window(&self, addr: u64, len: u64, write: bool) -> Option<Win> {
        let within = |base: u64, size: u64| addr >= base && addr - base <= size && len <= size - (addr - base);
        if within(CTX_BASE, CTX_LEN) && !write {
            return Some(Win::Ctx((addr - CTX_BASE) as usize));
        }
        if within(MEM_BASE, self.mem.len()) {
            return Some(Win::Mem(addr - MEM_BASE));
        }
        if within(DATA_BASE, self.pdata.len() as u64) && !write {
            return Some(Win::Data((addr - DATA_BASE) as usize));
        }
        if within(STACK_BASE, STACK_SIZE) {
            return Some(Win::Stack((addr - STACK_BASE) as usize));
        }
        None
    }

    fn load(&self, addr: u64, size: u64) -> Option<u64> {
        let w = self.window(addr, size, false)?;
        let mut v = 0u64;
        for k in 0..size {
            let b = match w {
                Win::Ctx(o) => self.ctx[o + k as usize],
                Win::Mem(o) => self.mem.load(o + k)?,
                Win::Data(o) => self.pdata[o + k as usize],
                Win::Stack(o) => self.stack[o + k as usize],
            };
            v |= u64::from(b) << (8 * k);
        }
        Some(v)
    }

    fn store(&mut self, addr: u64, size: u64, v: u64) -> bool {
        let Some(w) = self.window(addr, size, true) else { return false };
        for k in 0..size {
            let b = (v >> (8 * k)) as u8;
            match w {
                Win::Mem(o) => {
                    if !self.mem.store(o + k, b) {
                        return false;
                    }
                }
                Win::Stack(o) => self.stack[o + k as usize] = b,
                _ => return false,
            }
        }
        true
    }

    fn read_bytes(&self, addr: u64, len: u64) -> Option<Vec<u8>> {
        (0..len).map(|k| self.load(addr + k, 1).map(|b| b as u8)).collect()
    }
}

use crate::util::crc::crc32c_update as crc32c;

fn size_of(op: u8) -> u64 {
    match op & 0x18 {
        0x00 => 4,
        0x08 => 2,
        0x10 => 1,
        _ => 8,
    }
}

/// Run a verified program.  `time_ns` is what `get_time_ns` returns.
pub fn run(code: &[Insn], mem: &mut dyn Mem, pdata: &[u8], p1: u64, p2: u64, time_ns: u64, max_steps: u64) -> Result<RunOk, RunErr> {
    let mut m = Machine { mem, pdata, ctx: [0; CTX_LEN as usize], stack: [0; STACK_SIZE as usize], trace: Vec::new() };
    let mlen = m.mem.len();
    for (i, v) in [MEM_BASE, mlen, DATA_BASE, pdata.len() as u64, p1, p2].iter().enumerate() {
        m.ctx[8 * i..8 * i + 8].copy_from_slice(&v.to_le_bytes());
    }
    let mut r = [0u64; 11];
    r[1] = CTX_BASE;
    r[10] = STACK_BASE + STACK_SIZE;
    let mut pc = 0usize;
    let mut steps = 0u64;
    macro_rules! fail {
        ($f:expr) => {
            return Err(RunErr { fault: $f, steps, trace: core::mem::take(&mut m.trace) })
        };
    }
    loop {
        if steps >= max_steps {
            fail!(Fault::StepLimit);
        }
        let ins = code[pc];
        steps += 1;
        let (d, s) = (ins.dst as usize, ins.src as usize);
        let cls = ins.op & 7;
        let mut next = pc + 1;
        match cls {
            LD => {
                // LD_IMM64
                let hi = u64::from(code[pc + 1].imm as u32);
                r[d] = u64::from(ins.imm as u32) | (hi << 32);
                next = pc + 2;
            }
            LDX => {
                let a = r[s].wrapping_add(i64::from(ins.off) as u64);
                match m.load(a, size_of(ins.op)) {
                    Some(v) => r[d] = v,
                    None => fail!(Fault::OutOfBounds),
                }
            }
            ST | STX => {
                let a = r[d].wrapping_add(i64::from(ins.off) as u64);
                let sz = size_of(ins.op);
                if cls == STX && ins.op & 0xE0 == 0xC0 {
                    // atomic add (imm 0) / fetch add (imm 1)
                    let Some(old) = m.load(a, sz) else { fail!(Fault::OutOfBounds) };
                    let sum = if sz == 4 { u64::from((old as u32).wrapping_add(r[s] as u32)) } else { old.wrapping_add(r[s]) };
                    if !m.store(a, sz, sum) {
                        fail!(Fault::OutOfBounds);
                    }
                    if ins.imm == 1 {
                        r[s] = old;
                    }
                } else {
                    let v = if cls == ST { i64::from(ins.imm) as u64 } else { r[s] };
                    if !m.store(a, sz, v) {
                        fail!(Fault::OutOfBounds);
                    }
                }
            }
            ALU | ALU64 => {
                let wide = cls == ALU64;
                let x = ins.op & 0x08 != 0;
                let src = if x { r[s] } else { i64::from(ins.imm) as u64 };
                let (a, b) = if wide { (r[d], src) } else { (u64::from(r[d] as u32), u64::from(src as u32)) };
                let bits = if wide { 63 } else { 31 };
                let v = match ins.op & 0xF0 {
                    0x00 => a.wrapping_add(b),
                    0x10 => a.wrapping_sub(b),
                    0x20 => a.wrapping_mul(b),
                    0x30 => a.checked_div(b).unwrap_or(0),
                    0x40 => a | b,
                    0x50 => a & b,
                    0x60 => a << (b & bits),
                    0x70 => a >> (b & bits),
                    0x80 => (a as i64).wrapping_neg() as u64,
                    0x90 => a.checked_rem(b).unwrap_or(a),
                    0xA0 => a ^ b,
                    0xB0 => b,
                    0xC0 => {
                        if wide {
                            ((a as i64) >> (b & 63)) as u64
                        } else {
                            u64::from(((a as u32 as i32) >> (b & 31)) as u32)
                        }
                    }
                    _ => {
                        // END: 0xDC converts to big endian, 0xD4 to little endian (a no-op on this host);
                        // 0xD7 (ALU64) is the unconditional byte swap.
                        let be = ins.op & 0x08 != 0 || wide;
                        let v = r[d];
                        match (ins.imm, be) {
                            (16, false) => v & 0xFFFF,
                            (32, false) => v & 0xFFFF_FFFF,
                            (64, false) => v,
                            (16, true) => u64::from((v as u16).swap_bytes()),
                            (32, true) => u64::from((v as u32).swap_bytes()),
                            _ => v.swap_bytes(),
                        }
                    }
                };
                r[d] = if wide || ins.op & 0xF0 == 0xD0 { v } else { u64::from(v as u32) };
            }
            JMP | JMP32 => {
                let wide = cls == JMP;
                let op = ins.op & 0xF0;
                if op == 0x90 {
                    return Ok(RunOk { value: r[0], steps, trace: m.trace });
                }
                if op == 0x80 {
                    let (a1, a2, a3) = (r[1], r[2], r[3]);
                    let ret = match ins.imm {
                        HELPER_TIME => time_ns,
                        HELPER_CRC32C => match m.read_bytes(a1, a2) {
                            Some(b) if a2 <= 65_536 => {
                                steps += a2 / 8;
                                u64::from(crc32c(a3 as u32, &b))
                            }
                            _ => fail!(Fault::BadHelperArg),
                        },
                        HELPER_MEMCPY => {
                            if a3 > 65_536 {
                                fail!(Fault::BadHelperArg);
                            }
                            let Some(b) = m.read_bytes(a2, a3) else { fail!(Fault::BadHelperArg) };
                            steps += a3 / 8;
                            for (k, v) in b.iter().enumerate() {
                                if !m.store(a1 + k as u64, 1, u64::from(*v)) {
                                    fail!(Fault::BadHelperArg);
                                }
                            }
                            0
                        }
                        HELPER_MEMSET => {
                            if a3 > 65_536 {
                                fail!(Fault::BadHelperArg);
                            }
                            steps += a3 / 8;
                            for k in 0..a3 {
                                if !m.store(a1 + k, 1, a2 & 0xFF) {
                                    fail!(Fault::BadHelperArg);
                                }
                            }
                            0
                        }
                        _ => {
                            if m.trace.len() < TRACE_MAX {
                                m.trace.push(a1);
                            }
                            0
                        }
                    };
                    r[0] = ret;
                    for x in r.iter_mut().take(6).skip(1) {
                        *x = 0;
                    }
                } else {
                    let take = if op == 0x00 {
                        true
                    } else {
                        let src = if ins.op & 0x08 != 0 { r[s] } else { i64::from(ins.imm) as u64 };
                        let (a, b) = if wide { (r[d], src) } else { (u64::from(r[d] as u32), u64::from(src as u32)) };
                        let (sa, sb) = if wide { (a as i64, b as i64) } else { (i64::from(a as u32 as i32), i64::from(b as u32 as i32)) };
                        match op {
                            0x10 => a == b,
                            0x20 => a > b,
                            0x30 => a >= b,
                            0x40 => a & b != 0,
                            0x50 => a != b,
                            0x60 => sa > sb,
                            0x70 => sa >= sb,
                            0xA0 => a < b,
                            0xB0 => a <= b,
                            0xC0 => sa < sb,
                            _ => sa <= sb,
                        }
                    };
                    if take {
                        next = (pc as i64 + 1 + i64::from(ins.off)) as usize;
                    }
                }
            }
            _ => unreachable!("verified"),
        }
        pc = next;
    }
}

/// A small assembler for tests and tools.
pub mod asm {
    /// The sample program (the shell's `compute prog load <n> sumbytes` and selftest): the sum of every byte of the memory ranges.
    /// 5 instructions per byte.
    #[must_use]
    pub const fn sum_bytes() -> [Insn; 10] {
        [
            ldx(DW, 2, 1, 0),       // r2 = memory pointer
            ldx(DW, 3, 1, 8),       // r3 = memory length
            alu64_reg(ADD, 3, 2),   // r3 = end
            mov64_imm(0, 0),        // r0 = sum
            jmp_reg(JGE, 2, 3, 4),  // 4: done?
            ldx(B, 6, 2, 0),
            alu64_reg(ADD, 0, 6),
            alu64_imm(ADD, 2, 1),
            ja(-5),                 // back to 4
            exit(),
        ]
    }

    use super::*;

    pub const ADD: u8 = 0x00;
    pub const SUB: u8 = 0x10;
    pub const MUL: u8 = 0x20;
    pub const DIV: u8 = 0x30;
    pub const OR: u8 = 0x40;
    pub const AND: u8 = 0x50;
    pub const LSH: u8 = 0x60;
    pub const RSH: u8 = 0x70;
    pub const MOD: u8 = 0x90;
    pub const XOR: u8 = 0xA0;
    pub const ARSH: u8 = 0xC0;
    pub const JEQ: u8 = 0x10;
    pub const JGT: u8 = 0x20;
    pub const JGE: u8 = 0x30;
    pub const JSET: u8 = 0x40;
    pub const JNE: u8 = 0x50;
    pub const JSGT: u8 = 0x60;
    pub const JSGE: u8 = 0x70;
    pub const JLT: u8 = 0xA0;
    pub const JLE: u8 = 0xB0;
    pub const JSLT: u8 = 0xC0;
    pub const JSLE: u8 = 0xD0;
    pub const B: u8 = 0x10;
    pub const H: u8 = 0x08;
    pub const W: u8 = 0x00;
    pub const DW: u8 = 0x18;

    #[must_use]
    pub const fn i(op: u8, dst: u8, src: u8, off: i16, imm: i32) -> Insn {
        Insn { op, dst, src, off, imm }
    }
    #[must_use]
    pub const fn mov64_imm(dst: u8, imm: i32) -> Insn {
        i(0xB7, dst, 0, 0, imm)
    }
    #[must_use]
    pub const fn mov64_reg(dst: u8, src: u8) -> Insn {
        i(0xBF, dst, src, 0, 0)
    }
    #[must_use]
    pub const fn mov32_imm(dst: u8, imm: i32) -> Insn {
        i(0xB4, dst, 0, 0, imm)
    }
    #[must_use]
    pub const fn alu64_imm(op: u8, dst: u8, imm: i32) -> Insn {
        i(0x07 | op, dst, 0, 0, imm)
    }
    #[must_use]
    pub const fn alu64_reg(op: u8, dst: u8, src: u8) -> Insn {
        i(0x0F | op, dst, src, 0, 0)
    }
    #[must_use]
    pub const fn alu32_imm(op: u8, dst: u8, imm: i32) -> Insn {
        i(0x04 | op, dst, 0, 0, imm)
    }
    #[must_use]
    pub const fn alu32_reg(op: u8, dst: u8, src: u8) -> Insn {
        i(0x0C | op, dst, src, 0, 0)
    }
    #[must_use]
    pub const fn neg64(dst: u8) -> Insn {
        i(0x87, dst, 0, 0, 0)
    }
    /// Convert to big endian (`bits` 16 / 32 / 64).
    #[must_use]
    pub const fn be(dst: u8, bits: i32) -> Insn {
        i(0xDC, dst, 0, 0, bits)
    }
    #[must_use]
    pub const fn le(dst: u8, bits: i32) -> Insn {
        i(0xD4, dst, 0, 0, bits)
    }
    #[must_use]
    pub const fn ldx(size: u8, dst: u8, src: u8, off: i16) -> Insn {
        i(0x61 | size, dst, src, off, 0)
    }
    #[must_use]
    pub const fn stx(size: u8, dst: u8, off: i16, src: u8) -> Insn {
        i(0x63 | size, dst, src, off, 0)
    }
    #[must_use]
    pub const fn st_imm(size: u8, dst: u8, off: i16, imm: i32) -> Insn {
        i(0x62 | size, dst, 0, off, imm)
    }
    #[must_use]
    pub const fn xadd(size: u8, dst: u8, off: i16, src: u8, fetch: bool) -> Insn {
        i(0xC3 | size, dst, src, off, fetch as i32)
    }
    #[must_use]
    pub const fn jmp_imm(op: u8, dst: u8, imm: i32, off: i16) -> Insn {
        i(0x05 | op, dst, 0, off, imm)
    }
    #[must_use]
    pub const fn jmp_reg(op: u8, dst: u8, src: u8, off: i16) -> Insn {
        i(0x0D | op, dst, src, off, 0)
    }
    #[must_use]
    pub const fn jmp32_imm(op: u8, dst: u8, imm: i32, off: i16) -> Insn {
        i(0x06 | op, dst, 0, off, imm)
    }
    #[must_use]
    pub const fn jmp32_reg(op: u8, dst: u8, src: u8, off: i16) -> Insn {
        i(0x0E | op, dst, src, off, 0)
    }
    #[must_use]
    pub const fn ja(off: i16) -> Insn {
        i(0x05, 0, 0, off, 0)
    }
    #[must_use]
    pub const fn call(helper: i32) -> Insn {
        i(0x85, 0, 0, 0, helper)
    }
    #[must_use]
    pub const fn exit() -> Insn {
        i(0x95, 0, 0, 0, 0)
    }
    #[must_use]
    pub const fn ld_imm64(dst: u8, v: u64) -> [Insn; 2] {
        [i(0x18, dst, 0, 0, v as u32 as i32), i(0, 0, 0, 0, (v >> 32) as u32 as i32)]
    }
    /// Pointer to a window address in a register.
    #[must_use]
    pub fn encode(code: &[Insn]) -> Vec<u8> {
        let mut b = Vec::with_capacity(code.len() * 8);
        for x in code {
            b.push(x.op);
            b.push(x.dst | x.src << 4);
            b.extend_from_slice(&x.off.to_le_bytes());
            b.extend_from_slice(&x.imm.to_le_bytes());
        }
        b
    }
}
