# WebAssembly programs in the compute namespace

Feature `cs-wasm` (needs `cs`) adds a second downloadable **Program Type** beside eBPF (`EBPF.md`): WebAssembly modules, run by the
[`wasmi`](https://github.com/wasmi-labs/wasmi) interpreter (`no_std`, so it builds for the boards as well as the host).  The runtime is
`src/cmdset/cs/wasm.rs`, plugged in through the `ProgramRuntime` seam (`src/cmdset/cs/runtime.rs`); the compute engine, Load Program,
Program Activation, Memory Range Set Management and Execute Program are unchanged.

| | |
|---|---|
| Program Type (PTYPE) | `F0h` (vendor specific: NVMe defines no WebAssembly type); eBPF stays `01h` |
| Program Types log | lists both, the type-specific dword of WebAssembly is 1 (this host interface, revision 1) |
| Image | a binary `.wasm` module (core WebAssembly, validated at load); the text format is not accepted.  Load Program wants a multiple of 4 bytes: pad the module with a custom section (`wasm::pad_image`), which every engine skips |
| Start function | a module's `start` function runs once at load (wasmi instantiates and starts in one step), on no memory ranges, with 1,000,000 fuel: one that faults is refused |
| Load | the module is decoded, validated and instantiated once against an empty memory: an unknown import, an import with another signature or no entry point is Invalid Program Data |

## Entry point

* `run(p1: i64, p2: i64) -> i64`: called with the Execute's command parameters (CDW 12-13, 14-15); its result is the program's result.
* Otherwise `_start()` (a WASI command, as `cargo build --target wasm32-wasip1` makes it): the result is the `proc_exit` status, or 0 if it
  returns.

Each Execute runs a **new instance**: the module's linear memory, globals and tables start from their initial values every time.

## Host functions

### `nvme`: the memory ranges

| import | |
|---|---|
| `mem_len() -> i64` | bytes of the Execute's memory ranges (laid end to end, as eBPF sees them) |
| `mem_read(off: i64, ptr: i32, len: i32) -> i32` | copy `len` bytes at `off` of the ranges into the module's memory at `ptr`; 0 |
| `mem_write(off: i64, ptr: i32, len: i32) -> i32` | the other way; 0 |
| `param(i: i32) -> i64` | 0: p1, 1: p2, 2: length of the program data |
| `trace(v: i64)` | one value of the run's trace (at most 64, as for eBPF) |

An access outside the ranges faults the run (`OutOfBounds`); a pointer outside the module's own memory, or a module without a `memory`
export, faults it with `BadHelperArg`.

### `wasi_snapshot_preview1`: a WASI subset

| import | |
|---|---|
| `fd_write` | fd 1 and 2: the run's **output** (up to 4 KiB kept, more counted and dropped); other fds `EBADF` |
| `fd_read` | fd 0: the Execute's program data, read from its start; other fds `EBADF` |
| `clock_time_get` | the controller's time (ns) for every clock |
| `random_get` | xorshift64 seeded from the controller's time: reproducible on the simulator, **not** a secret source |
| `args_sizes_get`, `args_get`, `environ_sizes_get`, `environ_get` | no arguments, no environment |
| `proc_exit` | ends the run; the status is the result |
| `sched_yield` | returns at once |

Nothing else of WASI is provided (no files, sockets, directories or `poll_oneoff`): a module that imports it is refused at load.  Rust's
`std` on `wasm32-wasip1` needs only these for a program that prints and exits; one that opens files does not load.

## Limits and faults

| | |
|---|---|
| step limit | fuel metering: the Execute's step limit is the fuel (about one unit per instruction); out of fuel = `StepLimit` (a runaway, counted as for eBPF) |
| WebAssembly trap | `unreachable`, an access outside its own memory, division by zero, a bad indirect call: `Trap` |
| result | the Execute completes with the result in the completion (as eBPF); a fault fails it as for eBPF |
| output | `Ssd::cp_output()` (host builds) and the shell's `compute` show the last run's output |

## Gaps

* No WASI files, preopens or `poll_oneoff`; no component model.
* The module is decoded again into the engine per Load, but instantiated per Execute: a large module pays its instantiation every run.
* The time a run takes is not modelled (no compute timing), as for eBPF.
