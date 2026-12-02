//! eBPF program type: verifier, interpreter, helpers and the Computational Programs integration.
//!
//! Run:  cargo test --release --features sim --test ebpf_tests

use std::future::Future;

use ssd_dma_fw_embassy::compute::*;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::csvm::{self, Mem};
use ssd_dma_fw_embassy::ebpf::asm::*;
use ssd_dma_fw_embassy::ebpf::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{sim, Ssd};

fn run_ssd<R>(ssd: &Ssd, body: impl Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

struct M(Vec<u8>);
impl Mem for M {
    fn len(&self) -> u64 {
        self.0.len() as u64
    }
    fn load(&self, a: u64) -> Option<u8> {
        self.0.get(a as usize).copied()
    }
    fn store(&mut self, a: u64, v: u8) -> bool {
        match self.0.get_mut(a as usize) {
            Some(x) => {
                *x = v;
                true
            }
            None => false,
        }
    }
}

fn exec(code: &[Insn]) -> Result<RunOk, RunErr> {
    let img = encode(code);
    let c = decode(&img).expect("verifies");
    run(&c, &mut M(vec![0; 64]), &[], 0, 0, 1234, 100_000)
}

fn val(code: &[Insn]) -> u64 {
    exec(code).unwrap().value
}

fn verr(code: &[Insn]) -> VerifyError {
    decode(&encode(code)).unwrap_err()
}

// ---- verifier -----------------------------------------------------------------------------

#[test]
fn verifier_rejects_bad_images() {
    assert_eq!(decode(&[]).unwrap_err(), VerifyError::BadLength);
    assert_eq!(decode(&[0x95, 0, 0, 0, 0, 0, 0]).unwrap_err(), VerifyError::BadLength);
    assert_eq!(decode(&vec![0u8; 8 * (MAX_INSNS + 1)]).unwrap_err(), VerifyError::BadLength);
    assert_eq!(verr(&[mov64_imm(0, 1)]), VerifyError::FallsOffEnd);
    assert_eq!(verr(&[i(0xFF, 0, 0, 0, 0), exit()]), VerifyError::BadOpcode(0));
    assert_eq!(verr(&[mov64_imm(11, 1), exit()]), VerifyError::BadRegister(0));
    assert_eq!(verr(&[mov64_imm(10, 1), exit()]), VerifyError::WriteToFramePointer(0));
    assert_eq!(verr(&[ldx(DW, 10, 1, 0), exit()]), VerifyError::WriteToFramePointer(0));
    assert_eq!(verr(&[ja(5), exit()]), VerifyError::BadJump(0));
    assert_eq!(verr(&[ja(-3), exit()]), VerifyError::BadJump(0));
    assert_eq!(verr(&[call(99), exit()]), VerifyError::BadHelper(0));
    assert_eq!(verr(&[call(0), exit()]), VerifyError::BadHelper(0));
    assert_eq!(verr(&[alu64_imm(LSH, 0, 64), exit()]), VerifyError::BadShift(0));
    assert_eq!(verr(&[alu32_imm(LSH, 0, 32), exit()]), VerifyError::BadShift(0));
    assert_eq!(verr(&[alu64_imm(RSH, 0, -1), exit()]), VerifyError::BadShift(0));
    assert_eq!(verr(&[be(0, 8), exit()]), VerifyError::BadOpcode(0));
}

#[test]
fn verifier_accepts_boundary_shifts_and_checks_ld_imm64() {
    assert!(decode(&encode(&[alu64_imm(LSH, 0, 63), exit()])).is_ok());
    assert!(decode(&encode(&[alu32_imm(ARSH, 0, 31), exit()])).is_ok());
    let [a, b] = ld_imm64(0, 1);
    assert!(decode(&encode(&[a, b, exit()])).is_ok());
    // truncated LD_IMM64
    assert_eq!(verr(&[a]), VerifyError::BadLdImm64(0));
    // second slot must be zero opcode
    assert_eq!(verr(&[a, mov64_imm(0, 0), exit()]), VerifyError::BadLdImm64(0));
    // a jump into the middle of LD_IMM64
    assert_eq!(verr(&[ja(1), a, b, exit()]), VerifyError::BadJump(0));
}

#[test]
fn trailing_unconditional_jump_is_allowed() {
    // an infinite loop is legal for the verifier; the step limit handles it
    let c = decode(&encode(&[ja(-1)])).unwrap();
    let e = run(&c, &mut M(vec![]), &[], 0, 0, 0, 50).unwrap_err();
    assert_eq!(e.fault, Fault::StepLimit);
    assert_eq!(e.steps, 50);
}

// ---- ALU ------------------------------------------------------------------------------------

#[test]
fn alu64_operations() {
    let r = |op, a: i32, b: i32| val(&[mov64_imm(0, a), alu64_imm(op, 0, b), exit()]);
    assert_eq!(r(ADD, 5, 7), 12);
    assert_eq!(r(SUB, 5, 7), (-2i64) as u64);
    assert_eq!(r(MUL, 6, 7), 42);
    assert_eq!(r(DIV, 43, 7), 6);
    assert_eq!(r(MOD, 43, 7), 1);
    assert_eq!(r(OR, 0xF0, 0x0F), 0xFF);
    assert_eq!(r(AND, 0xFF, 0x3C), 0x3C);
    assert_eq!(r(XOR, 0xFF, 0x0F), 0xF0);
    assert_eq!(r(LSH, 1, 40), 1 << 40);
    assert_eq!(r(RSH, -1, 60), 0xF);
    assert_eq!(r(ARSH, -16, 2), (-4i64) as u64);
    assert_eq!(val(&[mov64_imm(0, 9), neg64(0), exit()]), (-9i64) as u64);
}

#[test]
fn division_and_modulo_by_zero_follow_the_standard() {
    assert_eq!(val(&[mov64_imm(0, 9), alu64_imm(DIV, 0, 0), exit()]), 0);
    assert_eq!(val(&[mov64_imm(0, 9), alu64_imm(MOD, 0, 0), exit()]), 9);
    assert_eq!(val(&[mov64_imm(0, 9), mov64_imm(1, 0), alu64_reg(DIV, 0, 1), exit()]), 0);
    assert_eq!(val(&[mov64_imm(0, 9), mov64_imm(1, 0), alu32_reg(MOD, 0, 1), exit()]), 9);
}

#[test]
fn alu32_truncates_and_zero_extends() {
    let [a, b] = ld_imm64(0, 0xFFFF_FFFF_FFFF_FFFF);
    assert_eq!(val(&[a, b, alu32_imm(ADD, 0, 1), exit()]), 0);
    assert_eq!(val(&[a, b, alu32_imm(ADD, 0, 0), exit()]), 0xFFFF_FFFF);
    assert_eq!(val(&[mov32_imm(0, -1), exit()]), 0xFFFF_FFFF);
    assert_eq!(val(&[mov64_imm(0, -1), exit()]), u64::MAX);
    assert_eq!(val(&[mov32_imm(0, -16), alu32_imm(ARSH, 0, 2), exit()]), 0xFFFF_FFFC);
    assert_eq!(val(&[mov32_imm(0, 1), alu32_imm(LSH, 0, 31), exit()]), 0x8000_0000);
}

#[test]
fn byte_swaps() {
    let [a, b] = ld_imm64(0, 0x1122_3344_5566_7788);
    assert_eq!(val(&[a, b, be(0, 16), exit()]), 0x8877);
    assert_eq!(val(&[a, b, be(0, 32), exit()]), 0x8877_6655);
    assert_eq!(val(&[a, b, be(0, 64), exit()]), 0x8877_6655_4433_2211);
    assert_eq!(val(&[a, b, le(0, 16), exit()]), 0x7788);
    assert_eq!(val(&[a, b, le(0, 32), exit()]), 0x5566_7788);
    assert_eq!(val(&[a, b, le(0, 64), exit()]), 0x1122_3344_5566_7788);
    // ALU64 class 0xD7 swaps unconditionally
    assert_eq!(val(&[a, b, i(0xD7, 0, 0, 0, 64), exit()]), 0x8877_6655_4433_2211);
    assert_eq!(val(&[a, b, i(0xD7, 0, 0, 0, 16), exit()]), 0x8877);
}

#[test]
fn ld_imm64_builds_wide_constants() {
    let [a, b] = ld_imm64(3, 0xDEAD_BEEF_0123_4567);
    assert_eq!(val(&[a, b, mov64_reg(0, 3), exit()]), 0xDEAD_BEEF_0123_4567);
}

// ---- jumps ----------------------------------------------------------------------------------

#[test]
fn conditional_jumps_signed_and_unsigned() {
    // jump taken => skips the first exit and returns 1 via the second block
    let t = |op, a: i32, b: i32| {
        val(&[mov64_imm(1, a), jmp_imm(op, 1, b, 2), mov64_imm(0, 0), exit(), mov64_imm(0, 1), exit()]) == 1
    };
    assert!(t(JEQ, 5, 5) && !t(JEQ, 5, 6));
    assert!(t(JNE, 5, 6) && !t(JNE, 5, 5));
    assert!(t(JGT, 6, 5) && !t(JGT, 5, 5));
    assert!(t(JGE, 5, 5) && !t(JGE, 4, 5));
    assert!(t(JLT, 4, 5) && !t(JLT, 5, 5));
    assert!(t(JLE, 5, 5) && !t(JLE, 6, 5));
    assert!(t(JSET, 0b101, 0b100) && !t(JSET, 0b101, 0b010));
    // -1 is huge unsigned but small signed (imm sign-extends)
    assert!(t(JGT, -1, 5));
    assert!(!t(JSGT, -1, 5));
    assert!(t(JSLT, -1, 5));
    assert!(t(JSGE, -1, -1) && !t(JSGE, -2, -1));
    assert!(t(JSLE, -1, -1) && !t(JSLE, 0, -1));
}

#[test]
fn jmp32_compares_low_halves_only() {
    let [a, b] = ld_imm64(1, 0x1_0000_0005);
    let code = |op| {
        val(&[a, b, jmp32_imm(op, 1, 5, 2), mov64_imm(0, 0), exit(), mov64_imm(0, 1), exit()])
    };
    assert_eq!(code(JEQ), 1);
    // the 64 bit compare sees the high word
    assert_eq!(val(&[a, b, jmp_imm(JEQ, 1, 5, 2), mov64_imm(0, 0), exit(), mov64_imm(0, 1), exit()]), 0);
    // signed 32 bit: 0xFFFFFFFF is -1
    assert_eq!(val(&[mov32_imm(1, -1), jmp32_imm(JSLT, 1, 0, 2), mov64_imm(0, 0), exit(), mov64_imm(0, 1), exit()]), 1);
}

#[test]
fn register_compares() {
    assert_eq!(val(&[mov64_imm(1, 3), mov64_imm(2, 3), jmp_reg(JEQ, 1, 2, 2), mov64_imm(0, 0), exit(), mov64_imm(0, 1), exit()]), 1);
    assert_eq!(val(&[mov64_imm(1, 3), mov64_imm(2, 4), jmp_reg(JEQ, 1, 2, 2), mov64_imm(0, 0), exit(), mov64_imm(0, 1), exit()]), 0);
    assert_eq!(val(&[mov64_imm(1, 3), mov64_imm(2, 4), jmp32_reg(JLT, 1, 2, 2), mov64_imm(0, 0), exit(), mov64_imm(0, 1), exit()]), 1);
}

#[test]
fn a_counting_loop_runs_and_counts_steps() {
    // r0 = sum 1..=10
    let code = [mov64_imm(0, 0), mov64_imm(1, 10), alu64_reg(ADD, 0, 1), alu64_imm(SUB, 1, 1), jmp_imm(JNE, 1, 0, -3), exit()];
    let ok = exec(&code).unwrap();
    assert_eq!(ok.value, 55);
    assert_eq!(ok.steps, 2 + 10 * 3 + 1);
}

// ---- memory ---------------------------------------------------------------------------------

#[test]
fn context_exposes_pointers_and_parameters() {
    let code = |off| [ldx(DW, 0, 1, off), exit()];
    let go = |off: i16| {
        let c = decode(&encode(&code(off))).unwrap();
        run(&c, &mut M(vec![0; 100]), &[1, 2, 3], 0xAA, 0xBB, 0, 100).unwrap().value
    };
    assert_eq!(go(0), MEM_BASE);
    assert_eq!(go(8), 100);
    assert_eq!(go(16), DATA_BASE);
    assert_eq!(go(24), 3);
    assert_eq!(go(32), 0xAA);
    assert_eq!(go(40), 0xBB);
}

#[test]
fn context_is_read_only_and_bounded() {
    assert_eq!(exec(&[st_imm(DW, 1, 0, 5), exit()]).unwrap_err().fault, Fault::OutOfBounds);
    assert_eq!(exec(&[ldx(DW, 0, 1, 44), exit()]).unwrap_err().fault, Fault::OutOfBounds); // straddles the end
    assert_eq!(exec(&[ldx(DW, 0, 1, 48), exit()]).unwrap_err().fault, Fault::OutOfBounds);
    assert!(exec(&[ldx(W, 0, 1, 44), exit()]).is_ok());
    assert_eq!(exec(&[ldx(DW, 0, 1, -8), exit()]).unwrap_err().fault, Fault::OutOfBounds);
}

#[test]
fn stack_loads_and_stores_every_width() {
    let code = [
        mov64_imm(2, 0),
        st_imm(DW, 10, -8, -1),
        st_imm(B, 10, -8, 0x12),
        ldx(DW, 0, 10, -8),
        exit(),
    ];
    assert_eq!(val(&code), 0xFFFF_FFFF_FFFF_FF12);
    let [a, b] = ld_imm64(2, 0x1122_3344_5566_7788);
    let w = |sz| val(&[a, b, stx(DW, 10, -8, 2), ldx(sz, 0, 10, -8), exit()]);
    assert_eq!(w(B), 0x88);
    assert_eq!(w(H), 0x7788);
    assert_eq!(w(W), 0x5566_7788);
    assert_eq!(w(DW), 0x1122_3344_5566_7788);
    assert_eq!(val(&[st_imm(H, 10, -2, 0x1234), ldx(H, 0, 10, -2), exit()]), 0x1234);
}

#[test]
fn stack_bounds_are_exact() {
    assert!(exec(&[st_imm(DW, 10, -8, 1), exit()]).is_ok());
    assert!(exec(&[st_imm(DW, 10, -512, 1), exit()]).is_ok());
    assert_eq!(exec(&[st_imm(DW, 10, -520, 1), exit()]).unwrap_err().fault, Fault::OutOfBounds);
    assert_eq!(exec(&[st_imm(DW, 10, -4, 1), exit()]).unwrap_err().fault, Fault::OutOfBounds); // crosses the top
    assert_eq!(exec(&[st_imm(B, 10, 0, 1), exit()]).unwrap_err().fault, Fault::OutOfBounds);
    assert!(exec(&[st_imm(B, 10, -1, 1), exit()]).is_ok());
}

#[test]
fn memory_window_reads_and_writes_the_command_ranges() {
    let [a, b] = ld_imm64(2, MEM_BASE);
    let code = [a, b, ldx(W, 0, 2, 4), alu64_imm(ADD, 0, 1), stx(W, 2, 8, 0), exit()];
    let c = decode(&encode(&code)).unwrap();
    let mut mem = M((0..32).collect());
    let ok = run(&c, &mut mem, &[], 0, 0, 0, 100).unwrap();
    assert_eq!(ok.value, 0x0706_0504 + 1);
    assert_eq!(&mem.0[8..12], &(0x0706_0505u32).to_le_bytes());
    assert_eq!(mem.0[12], 12); // neighbours untouched
}

#[test]
fn memory_window_edges() {
    let [a, b] = ld_imm64(2, MEM_BASE);
    let rd = |off: i16, sz| {
        let c = decode(&encode(&[a, b, ldx(sz, 0, 2, off), exit()])).unwrap();
        run(&c, &mut M(vec![7; 16]), &[], 0, 0, 0, 100)
    };
    assert!(rd(15, B).is_ok());
    assert!(rd(8, DW).is_ok());
    assert_eq!(rd(16, B).unwrap_err().fault, Fault::OutOfBounds);
    assert_eq!(rd(9, DW).unwrap_err().fault, Fault::OutOfBounds);
    assert_eq!(rd(-1, B).unwrap_err().fault, Fault::OutOfBounds);
}

#[test]
fn program_data_is_read_only() {
    let [a, b] = ld_imm64(2, DATA_BASE);
    let c = decode(&encode(&[a, b, ldx(B, 0, 2, 2), exit()])).unwrap();
    assert_eq!(run(&c, &mut M(vec![]), &[10, 20, 30], 0, 0, 0, 10).unwrap().value, 30);
    let c = decode(&encode(&[a, b, st_imm(B, 2, 0, 1), exit()])).unwrap();
    assert_eq!(run(&c, &mut M(vec![]), &[10], 0, 0, 0, 10).unwrap_err().fault, Fault::OutOfBounds);
    let c = decode(&encode(&[a, b, ldx(B, 0, 2, 3), exit()])).unwrap();
    assert_eq!(run(&c, &mut M(vec![]), &[10, 20, 30], 0, 0, 0, 10).unwrap_err().fault, Fault::OutOfBounds);
}

#[test]
fn wild_pointers_fault() {
    assert_eq!(exec(&[mov64_imm(2, 0), ldx(B, 0, 2, 0), exit()]).unwrap_err().fault, Fault::OutOfBounds);
    assert_eq!(exec(&[mov64_imm(2, 100), stx(B, 2, 0, 2), exit()]).unwrap_err().fault, Fault::OutOfBounds);
}

#[test]
fn atomic_add_and_fetch_add() {
    let code = [st_imm(DW, 10, -8, 40), mov64_imm(2, 2), xadd(DW, 10, -8, 2, false), ldx(DW, 0, 10, -8), exit()];
    assert_eq!(val(&code), 42);
    let code = [st_imm(DW, 10, -8, 40), mov64_imm(2, 2), xadd(DW, 10, -8, 2, true), ldx(DW, 0, 10, -8), alu64_reg(MUL, 0, 2), exit()];
    assert_eq!(val(&code), 42 * 40); // r2 now holds the old value
    let code = [st_imm(DW, 10, -8, -1), mov64_imm(2, 1), xadd(W, 10, -8, 2, false), ldx(DW, 0, 10, -8), exit()];
    assert_eq!(val(&code), 0xFFFF_FFFF_0000_0000); // 32 bit add wraps without carrying
}

// ---- helpers --------------------------------------------------------------------------------

#[test]
fn helper_time() {
    assert_eq!(val(&[call(HELPER_TIME), exit()]), 1234);
}

#[test]
fn helpers_clobber_argument_registers() {
    assert_eq!(val(&[mov64_imm(3, 9), call(HELPER_TIME), mov64_reg(0, 3), exit()]), 0);
    // callee saved registers survive
    assert_eq!(val(&[mov64_imm(6, 9), call(HELPER_TIME), mov64_reg(0, 6), exit()]), 9);
}

#[test]
fn helper_crc32c_matches_the_check_value() {
    let [a, b] = ld_imm64(1, DATA_BASE);
    let c = decode(&encode(&[a, b, mov64_imm(2, 9), mov64_imm(3, 0), call(HELPER_CRC32C), exit()])).unwrap();
    assert_eq!(run(&c, &mut M(vec![]), b"123456789", 0, 0, 0, 1000).unwrap().value, 0xE306_9283);
    // seed chains: crc(a||b) == crc(b, seed = crc(a))
    let [a2, b2] = ld_imm64(1, DATA_BASE + 4);
    let code = [
        a, b, mov64_imm(2, 4), mov64_imm(3, 0), call(HELPER_CRC32C), mov64_reg(3, 0), a2, b2, mov64_imm(2, 5), call(HELPER_CRC32C), exit(),
    ];
    let c = decode(&encode(&code)).unwrap();
    assert_eq!(run(&c, &mut M(vec![]), b"123456789", 0, 0, 0, 1000).unwrap().value, 0xE306_9283);
}

#[test]
fn helper_crc32c_rejects_bad_ranges() {
    let [a, b] = ld_imm64(1, DATA_BASE);
    let c = decode(&encode(&[a, b, mov64_imm(2, 10), mov64_imm(3, 0), call(HELPER_CRC32C), exit()])).unwrap();
    assert_eq!(run(&c, &mut M(vec![]), b"123456789", 0, 0, 0, 1000).unwrap_err().fault, Fault::BadHelperArg);
}

#[test]
fn helper_memcpy_and_memset() {
    let [m1, m2] = ld_imm64(1, MEM_BASE);
    let [d1, d2] = ld_imm64(2, DATA_BASE);
    let code = [m1, m2, d1, d2, mov64_imm(3, 4), call(HELPER_MEMCPY), exit()];
    let c = decode(&encode(&code)).unwrap();
    let mut mem = M(vec![0; 8]);
    run(&c, &mut mem, &[1, 2, 3, 4, 5], 0, 0, 0, 100).unwrap();
    assert_eq!(mem.0, vec![1, 2, 3, 4, 0, 0, 0, 0]);

    let [m1, m2] = ld_imm64(1, MEM_BASE + 2);
    let c = decode(&encode(&[m1, m2, mov64_imm(2, 0x1AB), mov64_imm(3, 3), call(HELPER_MEMSET), exit()])).unwrap();
    let mut mem = M(vec![0; 8]);
    run(&c, &mut mem, &[], 0, 0, 0, 100).unwrap();
    assert_eq!(mem.0, vec![0, 0, 0xAB, 0xAB, 0xAB, 0, 0, 0]); // low byte only
}

#[test]
fn helper_memcpy_memset_bounds() {
    let [m1, m2] = ld_imm64(1, MEM_BASE + 6);
    let c = decode(&encode(&[m1, m2, mov64_imm(2, 1), mov64_imm(3, 3), call(HELPER_MEMSET), exit()])).unwrap();
    assert_eq!(run(&c, &mut M(vec![0; 8]), &[], 0, 0, 0, 100).unwrap_err().fault, Fault::BadHelperArg);
    // writing into the read-only data window is refused
    let [d1, d2] = ld_imm64(1, DATA_BASE);
    let c = decode(&encode(&[d1, d2, mov64_imm(2, 1), mov64_imm(3, 1), call(HELPER_MEMSET), exit()])).unwrap();
    assert_eq!(run(&c, &mut M(vec![]), &[0], 0, 0, 0, 100).unwrap_err().fault, Fault::BadHelperArg);
    // a huge length is refused before any work
    let [m1, m2] = ld_imm64(1, MEM_BASE);
    let c = decode(&encode(&[m1, m2, mov64_imm(2, 1), mov64_imm(3, 70_000), call(HELPER_MEMSET), exit()])).unwrap();
    assert_eq!(run(&c, &mut M(vec![0; 80_000]), &[], 0, 0, 0, 100).unwrap_err().fault, Fault::BadHelperArg);
}

#[test]
fn bulk_helpers_cost_steps_proportional_to_length() {
    let [m1, m2] = ld_imm64(1, MEM_BASE);
    let c = decode(&encode(&[m1, m2, mov64_imm(2, 1), mov64_imm(3, 4096), call(HELPER_MEMSET), exit()])).unwrap();
    let ok = run(&c, &mut M(vec![0; 4096]), &[], 0, 0, 0, 10_000).unwrap();
    assert!(ok.steps >= 4 + 4096 / 8);
    // the step limit applies to it
    let e = run(&c, &mut M(vec![0; 4096]), &[], 0, 0, 0, 300).unwrap_err();
    assert_eq!(e.fault, Fault::StepLimit);
}

#[test]
fn trace_helper_collects_values_up_to_the_cap() {
    let code = [mov64_imm(1, 7), call(HELPER_TRACE), mov64_imm(1, 8), call(HELPER_TRACE), mov64_imm(0, 0), exit()];
    assert_eq!(exec(&code).unwrap().trace, vec![7, 8]);
    let mut v = Vec::new();
    for k in 0..(TRACE_MAX + 10) as i32 {
        v.push(mov64_imm(1, k));
        v.push(call(HELPER_TRACE));
    }
    v.push(exit());
    let t = exec(&v).unwrap().trace;
    assert_eq!(t.len(), TRACE_MAX);
    assert_eq!(t[0], 0);
    assert_eq!(*t.last().unwrap(), TRACE_MAX as u64 - 1);
}

#[test]
fn trace_survives_a_fault() {
    let e = exec(&[mov64_imm(1, 5), call(HELPER_TRACE), mov64_imm(2, 0), ldx(B, 0, 2, 0), exit()]).unwrap_err();
    assert_eq!(e.trace, vec![5]);
}

// ---- integration: program type and Execute Program -------------------------------------------

#[test]
fn ebpf_program_runs_through_execute_program() {
    let ssd = Ssd::new();
    run_ssd(&ssd, async {
        // r0 = mem[0..4] (u32) * 3 + p1; trace p2; write the result back to mem[4..8]
        let [a, b] = ld_imm64(6, MEM_BASE);
        let code = [
            ldx(DW, 7, 1, 32), // p1
            ldx(DW, 8, 1, 40), // p2
            a, b,
            ldx(W, 0, 6, 0),
            alu64_imm(MUL, 0, 3),
            alu64_reg(ADD, 0, 7),
            stx(W, 6, 4, 0),
            mov64_reg(9, 0), // helper calls clobber r0
            mov64_reg(1, 8),
            call(HELPER_TRACE),
            mov64_reg(0, 9),
            exit(),
        ];
        ssd.cp_load_program(5, PTYPE_EBPF, None, &encode(&code)).await.unwrap();
        ssd.cp_activate(5).await.unwrap();
        ssd.slm_write(0, &14u32.to_le_bytes()).await.unwrap();
        let r = ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[], 100, 0xBEEF).await.unwrap();
        assert_eq!(r, 142);
        assert_eq!(ssd.slm_read(4, 4).await.unwrap(), 142u32.to_le_bytes());
        assert_eq!(ssd.cp_ebpf_trace(), vec![0xBEEF]);
        // the program list reports the downloaded program
        let pl = ssd.cp_program_list().await.unwrap();
        assert_eq!(pl[5].peocc, PEOCC_DOWNLOADABLE);
    });
}

#[test]
fn ebpf_program_sees_the_data_buffer() {
    let ssd = Ssd::new();
    run_ssd(&ssd, async {
        let [a, b] = ld_imm64(1, DATA_BASE);
        let code = [a, b, mov64_imm(2, 5), mov64_imm(3, 0), call(HELPER_CRC32C), exit()];
        ssd.cp_load_program(4, PTYPE_EBPF, None, &encode(&code)).await.unwrap();
        ssd.cp_activate(4).await.unwrap();
        let r = ssd.cp_execute(4, RangeSel::Ranges(&[(0, 8)]), b"hello", 0, 0).await.unwrap();
        // CRC-32C("hello")
        assert_eq!(r, 0x9A71_BB4C);
    });
}

#[test]
fn ebpf_fault_fails_the_command() {
    let ssd = Ssd::new();
    run_ssd(&ssd, async {
        let [a, b] = ld_imm64(6, MEM_BASE);
        // reads 1 byte past the 8 mapped bytes
        let code = [a, b, ldx(B, 0, 6, 8), exit()];
        ssd.cp_load_program(4, PTYPE_EBPF, None, &encode(&code)).await.unwrap();
        ssd.cp_activate(4).await.unwrap();
        assert!(ssd.cp_execute(4, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await.is_err());
    });
}

#[test]
fn ebpf_runaway_loop_hits_the_step_limit_and_the_engine_recovers() {
    let ssd = Ssd::new();
    run_ssd(&ssd, async {
        ssd.cp_load_program(4, PTYPE_EBPF, None, &encode(&[ja(-1)])).await.unwrap();
        ssd.cp_activate(4).await.unwrap();
        assert!(ssd.cp_execute(4, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await.is_err());
        ssd.cp_load_program(5, PTYPE_EBPF, None, &encode(&[mov64_imm(0, 7), exit()])).await.unwrap();
        ssd.cp_activate(5).await.unwrap();
        assert_eq!(ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Ok(7));
    });
}

#[test]
fn ebpf_load_rejects_unverifiable_images_and_leaves_the_slot_empty() {
    let ssd = Ssd::new();
    run_ssd(&ssd, async {
        let bad = encode(&[mov64_imm(0, 1)]); // falls off the end
        assert_eq!(ssd.cp_load_program(4, PTYPE_EBPF, None, &bad).await.unwrap_err(), NvmeStatus::INVALID_PROGRAM_DATA);
        let pl = ssd.cp_program_list().await.unwrap();
        assert_eq!(pl[4].peocc, PEOCC_EMPTY);
        // a CSVM image is not an eBPF image and vice versa
        assert!(ssd.cp_load_program(4, PTYPE_EBPF, None, &[1, 2, 3]).await.is_err());
        // and the good one loads into the same index
        ssd.cp_load_program(4, PTYPE_EBPF, None, &encode(&[mov64_imm(0, 1), exit()])).await.unwrap();
    });
}

#[test]
fn ebpf_and_csvm_programs_coexist() {
    let ssd = Ssd::new();
    run_ssd(&ssd, async {
        ssd.cp_load_program(4, PTYPE_EBPF, None, &encode(&[mov64_imm(0, 11), exit()])).await.unwrap();
        ssd.cp_load_program(5, PTYPE_CSVM, None, &csvm::assemble(&[csvm::movi(1, 22), csvm::halt(1)])).await.unwrap();
        ssd.cp_activate(4).await.unwrap();
        ssd.cp_activate(5).await.unwrap();
        assert_eq!(ssd.cp_execute(4, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Ok(11));
        assert_eq!(ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Ok(22));
        // reloading index 4 as CSVM replaces the eBPF code
        ssd.cp_deactivate(4).await.unwrap();
        ssd.cp_unload_program(4).await.unwrap();
        ssd.cp_load_program(4, PTYPE_CSVM, None, &csvm::assemble(&[csvm::movi(1, 33), csvm::halt(1)])).await.unwrap();
        ssd.cp_activate(4).await.unwrap();
        assert_eq!(ssd.cp_execute(4, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Ok(33));
    });
}

#[test]
fn program_types_log_lists_ebpf() {
    let ssd = Ssd::new();
    run_ssd(&ssd, async {
        let t = ssd.cp_program_types().await.unwrap();
        assert!(t.contains(&(PTYPE_EBPF, 0, 1)));
        assert_eq!(t.len(), 2);
    });
}

#[test]
fn execution_time_scales_with_steps() {
    let ssd = Ssd::new();
    run_ssd(&ssd, async {
        ssd.cp_load_program(4, PTYPE_EBPF, None, &encode(&[mov64_imm(0, 1), exit()])).await.unwrap();
        let long = [mov64_imm(1, 1000), alu64_imm(SUB, 1, 1), jmp_imm(JNE, 1, 0, -2), exit()];
        ssd.cp_load_program(5, PTYPE_EBPF, None, &encode(&long)).await.unwrap();
        ssd.cp_activate(4).await.unwrap();
        ssd.cp_activate(5).await.unwrap();
        let t0 = ssd_dma_fw_embassy::time::now_ns();
        ssd.cp_execute(4, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await.unwrap();
        let t1 = ssd_dma_fw_embassy::time::now_ns();
        ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await.unwrap();
        let t2 = ssd_dma_fw_embassy::time::now_ns();
        assert!((t2 - t1) > (t1 - t0) + 1500 * CP_STEP_NS);
    });
}

#[test]
fn crc_and_memcpy_helpers_also_cost_steps_by_length() {
    let [d1, d2] = ld_imm64(1, DATA_BASE);
    let crc = decode(&encode(&[d1, d2, mov64_imm(2, 4096), mov64_imm(3, 0), call(HELPER_CRC32C), exit()])).unwrap();
    let data = vec![1u8; 4096];
    let ok = run(&crc, &mut M(vec![]), &data, 0, 0, 0, 10_000).unwrap();
    assert!(ok.steps >= 4 + 4096 / 8, "crc steps {}", ok.steps);
    assert_eq!(run(&crc, &mut M(vec![]), &data, 0, 0, 0, 300).unwrap_err().fault, Fault::StepLimit);

    let [m1, m2] = ld_imm64(1, MEM_BASE);
    let [s1, s2] = ld_imm64(2, DATA_BASE);
    let cp = decode(&encode(&[m1, m2, s1, s2, mov64_imm(3, 4096), call(HELPER_MEMCPY), exit()])).unwrap();
    let ok = run(&cp, &mut M(vec![0; 4096]), &data, 0, 0, 0, 10_000).unwrap();
    assert!(ok.steps >= 5 + 4096 / 8, "memcpy steps {}", ok.steps);
    assert_eq!(run(&cp, &mut M(vec![0; 4096]), &data, 0, 0, 0, 300).unwrap_err().fault, Fault::StepLimit);
}
