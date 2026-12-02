# eBPF programs (Computational Programs command set)

`src/cmdset/cs/ebpf.rs` is the downloadable program type of the Computational Programs command set: **eBPF** (`PTYPE_EBPF` =
0x01, revision 1; feature `cs-ebpf`).  Programs are downloaded with Load Program, activated with Activate, and run with Execute
Program; the Program Types log (LID 83h) lists it.  (An earlier vendor-specific bytecode type, CSVM C0h, has been removed.)

## Image format

A raw eBPF instruction stream: 8-byte instructions (`opcode`, `dst | src << 4`, `off` i16, `imm` i32, little endian),
`LD_IMM64` occupying two slots. This is what `clang -target bpf` leaves in a `.text` section; there is **no ELF
loader, no BTF and no maps**. At most 2048 instructions.

## Execution model

R1 points at the context at entry, R10 is the frame pointer (512 byte stack), R0 at `EXIT` is the result of the
command. Pointers are virtual addresses in four windows, every access range-checked at run time:

| Window | Base | Access | Content |
|---|---|---|---|
| context | `0x1000_0000` | read | 6 x u64: mem ptr, mem len, data ptr, data len, command param 1, param 2 |
| memory | `0x2000_0000_0000` | read/write | the command's memory ranges, concatenated (SLM) |
| data | `0x3000_0000_0000` | read | the Execute Program data buffer |
| stack | `0x4000_0000_0000` | read/write | 512 bytes, R10 = top |

A fault (out of bounds, bad helper argument) or running past the step limit (`CP_MAX_STEPS`) fails the command;
the engine stays usable. Execution time is `CP_SETUP_NS + steps * CP_STEP_NS`, bulk helpers cost one step per 8 bytes.

## Verifier

Run at Load Program time; a failing image gets *Invalid Program Data* and the index stays empty. It checks: length
(multiple of 8, 1..2048 insns), known opcodes, register numbers 0..10, no write to R10, constant shift counts in range,
jump targets inside the program and not into the second slot of `LD_IMM64`, well-formed `LD_IMM64`, only known
helpers, last instruction `EXIT` or an unconditional jump. Loops are allowed. Pointer *types* are not tracked: safety
comes from the run-time checks instead, which is simpler but means a bad pointer fails at run time, not at load.

## Helpers

| # | Call | Result |
|---|---|---|
| 1 | `get_time_ns()` | device time |
| 2 | `crc32c(ptr, len, seed)` | CRC-32C (Castagnoli); seed chains |
| 3 | `memcpy(dst, src, len)` | 0; dst must be writable |
| 4 | `memset(dst, byte, len)` | 0 |
| 5 | `trace(value)` | 0; up to 64 values kept, read with `cp_ebpf_trace()` |

R1-R5 are clobbered by a call, R6-R9 preserved. Length limit 64 KiB for helpers.

## Instruction support

Supported: 64/32 bit ALU (add sub mul div or and lsh rsh neg mod xor mov arsh), byte swaps (`be`/`le`, and the ALU64
`0xD7` unconditional swap), `LD_IMM64`, `LDX`/`ST`/`STX` in B/H/W/DW, atomic add and fetch-add (W/DW), all
conditional jumps in 64 and 32 bit (`JMP32`), `JA`, `CALL`, `EXIT`. Division and modulo by zero follow the standard
(0 and unchanged dividend).

Not supported: signed division/modulo (`sdiv`/`smod`), sign-extending loads, `LD_ABS`/`LD_IND`, other atomics,
tail calls, BPF-to-BPF calls, maps, `gotol`, JIT.

## Caveats

* The opcode map is from memory of the eBPF instruction-set documentation (RFC 9669) and was only checked against
  this crate's own assembler (`ebpf::asm`), **not** against clang output or a real eBPF toolchain.
* The context layout, windows, helper numbers and the "revision 1" in the Program Types log are this crate's own;
  the NVMe spec does not define an eBPF program type, so program type 0x01 is an assumption.
* The last eBPF trace is device-global (not per command).

Tests: `tests/ebpf_tests.rs`.
