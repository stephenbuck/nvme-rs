//! The WebAssembly program type of Computational Storage (feature `cs-wasm`, docs/WASM.md): modules run by the `wasmi` interpreter,
//! with a WASI subset and the namespace memory as host functions.
//!
//! **Entry point**: an export `run(p1: i64, p2: i64) -> i64` (the Execute's command parameters in, the result out), or, for a WASI
//! command (`wasm32-wasip1`), `_start`: its result is the exit status (`proc_exit`), 0 when it returns.
//!
//! **Imports** a module may have (any other is refused at load, with Invalid Program Data):
//! * `wasi_snapshot_preview1`: `fd_write` (fd 1 and 2: the run's output, kept for the host; others EBADF), `fd_read` (fd 0: the Execute's
//!   program data, from the start), `clock_time_get` (the controller's time), `random_get` (a generator seeded from that time: runs are
//!   reproducible on the simulator), `args_sizes_get` / `args_get` / `environ_sizes_get` / `environ_get` (none), `proc_exit`,
//!   `sched_yield`.
//! * `nvme`: `mem_len() -> i64` (bytes of the memory ranges), `mem_read(off: i64, ptr: i32, len: i32) -> i32` and `mem_write(..)` (between
//!   the ranges and the module's own memory; 0, or a fault outside them), `param(i: i32) -> i64` (0: p1, 1: p2, 2: program data length),
//!   `trace(v: i64)` (one value of the run's trace).
//!
//! **Limits**: fuel metering is the step limit (one unit is about one instruction): a run out of fuel is `StepLimit`.  A WebAssembly
//! trap (unreachable, a bad access to its own memory, division by zero) is `Trap`; a pointer into the module's memory that is out of it,
//! or a missing `memory` export, `BadHelperArg`.  The module's linear memory and tables are its own: each run starts from a new instance.

use alloc::vec::Vec;

use wasmi::{Caller, Config, Engine, Error, Extern, Linker, Module, Store, TrapCode};

use super::compute::Mem;
use super::runtime::{ExecCtx, RunFault, RunOutcome};

const WASI: &str = "wasi_snapshot_preview1";
const NVME: &str = "nvme";
/// Values `trace` keeps per run (as for eBPF).
pub const TRACE_MAX: usize = 64;
/// Fuel for a module's `start` function when it is checked at load.
const LOAD_FUEL: u64 = 1_000_000;
/// Output kept per run (stdout and stderr together); more is counted as written and dropped.
pub const OUTPUT_MAX: usize = 4096;

const ESUCCESS: i32 = 0;
const EBADF: i32 = 8;
const EINVAL: i32 = 28;

/// A loaded module: validated, its imports checked, its entry point found.
#[derive(Clone, Debug)]
pub struct WasmProgram {
    engine: Engine,
    module: Module,
    entry: Entry,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Entry {
    /// `run(p1, p2) -> i64`
    Run,
    /// WASI `_start()`
    Start,
}

/// What the host functions of one run work on.
struct Host<'a> {
    mem: &'a mut dyn Mem,
    pdata: &'a [u8],
    /// Next byte of the program data `fd_read` returns.
    pdata_pos: usize,
    params: [u64; 2],
    time_ns: u64,
    rng: u64,
    trace: Vec<u64>,
    output: Vec<u8>,
    /// Why a host function stopped the run (a trap of its own).
    fault: Option<RunFault>,
}

/// An empty memory, to check a module's imports at load.
struct NoMem;
impl Mem for NoMem {
    fn len(&self) -> u64 {
        0
    }
    fn load(&self, _off: u64) -> Option<u8> {
        None
    }
    fn store(&mut self, _off: u64, _v: u8) -> bool {
        false
    }
}

/// Stop the run with `f`.
fn fault<R>(h: &mut Host<'_>, f: RunFault) -> Result<R, Error> {
    h.fault.get_or_insert(f);
    Err(Error::new(f.as_str()))
}

/// The module's memory and the host state, for a host function that reads or writes the module's memory.
fn guest<'c, 'a>(c: &'c mut Caller<'_, Host<'a>>) -> Result<(&'c mut [u8], &'c mut Host<'a>), Error> {
    match c.get_export("memory").and_then(Extern::into_memory) {
        Some(m) => Ok(m.data_and_store_mut(c)),
        None => fault(c.data_mut(), RunFault::BadHelperArg),
    }
}

/// `len` bytes at `ptr` of the module's memory, if they are in it.
fn span(g: &[u8], ptr: i32, len: i32) -> Option<core::ops::Range<usize>> {
    let (p, n) = (usize::try_from(ptr as u32).ok()?, usize::try_from(len as u32).ok()?);
    let end = p.checked_add(n)?;
    (end <= g.len()).then_some(p..end)
}

/// The iovec array (`{buf: u32, len: u32}` pairs) at `iovs`: each buffer's range in the module's memory.
fn iovecs(g: &[u8], iovs: i32, n: i32) -> Option<Vec<core::ops::Range<usize>>> {
    let a = span(g, iovs, n.checked_mul(8)?)?;
    g[a].as_chunks::<8>()
        .0
        .iter()
        .map(|v| {
            let (buf, len) = (u32::from_le_bytes([v[0], v[1], v[2], v[3]]), u32::from_le_bytes([v[4], v[5], v[6], v[7]]));
            span(g, buf as i32, len as i32)
        })
        .collect()
}

fn put_u32(g: &mut [u8], ptr: i32, v: u32) -> bool {
    span(g, ptr, 4).map(|r| g[r].copy_from_slice(&v.to_le_bytes())).is_some()
}

/// The host functions a module may import.
fn linker<'a>(engine: &Engine) -> Linker<Host<'a>> {
    let mut l = Linker::new(engine);
    let r = (|| -> Result<(), wasmi::errors::LinkerError> {
        // ---- nvme: the memory ranges -------------------------------------------------------------------------------------------
        l.func_wrap(NVME, "mem_len", |c: Caller<'_, Host<'a>>| -> i64 { c.data().mem.len() as i64 })?;
        l.func_wrap(NVME, "mem_read", |mut c: Caller<'_, Host<'a>>, off: i64, ptr: i32, len: i32| -> Result<i32, Error> {
            let (g, h) = guest(&mut c)?;
            let Some(r) = span(g, ptr, len) else { return fault(h, RunFault::BadHelperArg) };
            for (i, b) in g[r].iter_mut().enumerate() {
                match h.mem.load((off as u64).wrapping_add(i as u64)) {
                    Some(v) => *b = v,
                    None => return fault(h, RunFault::OutOfBounds),
                }
            }
            Ok(0)
        })?;
        l.func_wrap(NVME, "mem_write", |mut c: Caller<'_, Host<'a>>, off: i64, ptr: i32, len: i32| -> Result<i32, Error> {
            let (g, h) = guest(&mut c)?;
            let Some(r) = span(g, ptr, len) else { return fault(h, RunFault::BadHelperArg) };
            for (i, &b) in g[r].iter().enumerate() {
                if !h.mem.store((off as u64).wrapping_add(i as u64), b) {
                    return fault(h, RunFault::OutOfBounds);
                }
            }
            Ok(0)
        })?;
        l.func_wrap(NVME, "param", |c: Caller<'_, Host<'a>>, i: i32| -> i64 {
            let h = c.data();
            match i {
                0 => h.params[0] as i64,
                1 => h.params[1] as i64,
                2 => h.pdata.len() as i64,
                _ => 0,
            }
        })?;
        l.func_wrap(NVME, "trace", |mut c: Caller<'_, Host<'a>>, v: i64| {
            let t = &mut c.data_mut().trace;
            if t.len() < TRACE_MAX {
                t.push(v as u64);
            }
        })?;
        // ---- WASI subset --------------------------------------------------------------------------------------------------------
        l.func_wrap(WASI, "fd_write", |mut c: Caller<'_, Host<'a>>, fd: i32, iovs: i32, n: i32, nwritten: i32| -> Result<i32, Error> {
            let (g, h) = guest(&mut c)?;
            if fd != 1 && fd != 2 {
                return Ok(EBADF);
            }
            let Some(v) = iovecs(g, iovs, n) else { return Ok(EINVAL) };
            let mut total = 0u32;
            for r in v {
                let room = OUTPUT_MAX - h.output.len();
                let k = r.len().min(room);
                h.output.extend_from_slice(&g[r.start..r.start + k]);
                total = total.saturating_add(r.len() as u32);
            }
            Ok(if put_u32(g, nwritten, total) { ESUCCESS } else { EINVAL })
        })?;
        l.func_wrap(WASI, "fd_read", |mut c: Caller<'_, Host<'a>>, fd: i32, iovs: i32, n: i32, nread: i32| -> Result<i32, Error> {
            let (g, h) = guest(&mut c)?;
            if fd != 0 {
                return Ok(EBADF);
            }
            let Some(v) = iovecs(g, iovs, n) else { return Ok(EINVAL) };
            let mut total = 0u32;
            for r in v {
                let src = &h.pdata[h.pdata_pos..];
                let k = r.len().min(src.len());
                g[r.start..r.start + k].copy_from_slice(&src[..k]);
                h.pdata_pos += k;
                total += k as u32;
            }
            Ok(if put_u32(g, nread, total) { ESUCCESS } else { EINVAL })
        })?;
        l.func_wrap(WASI, "clock_time_get", |mut c: Caller<'_, Host<'a>>, _id: i32, _precision: i64, out: i32| -> Result<i32, Error> {
            let (g, h) = guest(&mut c)?;
            let t = h.time_ns;
            Ok(match span(g, out, 8) {
                Some(r) => {
                    g[r].copy_from_slice(&t.to_le_bytes());
                    ESUCCESS
                }
                None => EINVAL,
            })
        })?;
        l.func_wrap(WASI, "random_get", |mut c: Caller<'_, Host<'a>>, buf: i32, len: i32| -> Result<i32, Error> {
            let (g, h) = guest(&mut c)?;
            let Some(r) = span(g, buf, len) else { return Ok(EINVAL) };
            for b in &mut g[r] {
                // xorshift64: reproducible, not secret
                h.rng ^= h.rng << 13;
                h.rng ^= h.rng >> 7;
                h.rng ^= h.rng << 17;
                *b = (h.rng >> 24) as u8;
            }
            Ok(ESUCCESS)
        })?;
        for name in ["args_sizes_get", "environ_sizes_get"] {
            // no arguments, no environment: counts and sizes 0
            l.func_wrap(WASI, name, |mut c: Caller<'_, Host<'a>>, count: i32, size: i32| -> Result<i32, Error> {
                let (g, _) = guest(&mut c)?;
                Ok(if put_u32(g, count, 0) && put_u32(g, size, 0) { ESUCCESS } else { EINVAL })
            })?;
        }
        for name in ["args_get", "environ_get"] {
            l.func_wrap(WASI, name, |_c: Caller<'_, Host<'a>>, _ptrs: i32, _buf: i32| -> i32 { ESUCCESS })?;
        }
        l.func_wrap(WASI, "proc_exit", |_c: Caller<'_, Host<'a>>, code: i32| -> Result<(), Error> { Err(Error::i32_exit(code)) })?;
        l.func_wrap(WASI, "sched_yield", |_c: Caller<'_, Host<'a>>| -> i32 { ESUCCESS })?;
        Ok(())
    })();
    r.expect("the host functions are defined once each");
    l
}

/// `image` padded to a multiple of the Load Program granularity (`CP_LOAD_GRANULARITY_LOG2`, 4 bytes) with a nameless **custom section**
/// at its end, which every WebAssembly engine skips: what a host does before Load Program (a module's length is anything).
#[must_use]
pub fn pad_image(image: &[u8]) -> Vec<u8> {
    let gran = 1usize << crate::config::CP_LOAD_GRANULARITY_LOG2;
    let mut v = image.to_vec();
    let rem = v.len() % gran;
    if rem != 0 {
        // the smallest custom section is 3 bytes (id 0, size, empty name): pad by 3 or more, keeping the multiple
        let mut pad = gran - rem;
        while pad < 3 {
            pad += gran;
        }
        v.extend_from_slice(&[0, (pad - 2) as u8, 0]); // section id 0, its size, a name of length 0
        v.resize(v.len() + pad - 3, 0);
    }
    v
}

fn engine() -> Engine {
    let mut cfg = Config::default();
    cfg.consume_fuel(true);
    Engine::new(&cfg)
}

/// Decode and validate `image`, check its imports against the host functions and find its entry point.
pub fn load(image: &[u8]) -> Option<WasmProgram> {
    let engine = engine();
    let module = Module::new(&engine, image).ok()?;
    let entry = if module.exports().any(|e| e.name() == "run") { Entry::Run } else { Entry::Start };
    // instantiate once against an empty memory: an import that is not provided, or has another signature, is refused here and not at
    // the first Execute.  (wasmi instantiates and starts in one step: a module's `start` function runs here too, on no memory ranges,
    // with `LOAD_FUEL`; one that faults or runs out is refused.)
    let mut nomem = NoMem;
    let mut store = Store::new(&engine, host(&mut nomem, &ExecCtx { pdata: &[], p1: 0, p2: 0, time_ns: 0, max_steps: 0 }));
    store.set_fuel(LOAD_FUEL).ok()?;
    let inst = linker(&engine).instantiate_and_start(&mut store, &module).ok()?;
    let ok = match entry {
        Entry::Run => inst.get_typed_func::<(i64, i64), i64>(&store, "run").is_ok(),
        Entry::Start => inst.get_typed_func::<(), ()>(&store, "_start").is_ok(),
    };
    ok.then_some(WasmProgram { engine, module, entry })
}

fn host<'a>(mem: &'a mut dyn Mem, ctx: &ExecCtx<'a>) -> Host<'a> {
    Host {
        mem,
        pdata: ctx.pdata,
        pdata_pos: 0,
        params: [ctx.p1, ctx.p2],
        time_ns: ctx.time_ns,
        rng: ctx.time_ns ^ 0x9E37_79B9_7F4A_7C15 | 1,
        trace: Vec::new(),
        output: Vec::new(),
        fault: None,
    }
}

/// Run `prog` on `mem`: a new instance, `max_steps` of fuel.
pub fn run(prog: &WasmProgram, mem: &mut dyn Mem, ctx: &ExecCtx<'_>) -> RunOutcome {
    let mut store = Store::new(&prog.engine, host(mem, ctx));
    let fuel = ctx.max_steps;
    let _ = store.set_fuel(fuel);
    let r: Result<u64, Error> = match linker(&prog.engine).instantiate_and_start(&mut store, &prog.module) {
        Err(e) => Err(e),
        Ok(inst) => match prog.entry {
            Entry::Run => inst.get_typed_func::<(i64, i64), i64>(&store, "run").and_then(|f| f.call(&mut store, (ctx.p1 as i64, ctx.p2 as i64))).map(|v| v as u64),
            Entry::Start => inst.get_typed_func::<(), ()>(&store, "_start").and_then(|f| f.call(&mut store, ())).map(|()| 0),
        },
    };
    let steps = fuel - store.get_fuel().unwrap_or(0);
    let h = store.into_data();
    let value = match r {
        Ok(v) => Ok(v),
        Err(e) => match (h.fault, e.i32_exit_status(), e.as_trap_code()) {
            (Some(f), _, _) => Err(f),
            (None, Some(code), _) => Ok(u64::from(code as u32)), // WASI proc_exit: the status is the result
            (None, None, Some(TrapCode::OutOfFuel)) => Err(RunFault::StepLimit),
            _ => Err(RunFault::Trap),
        },
    };
    RunOutcome { value, steps, trace: h.trace, output: h.output }
}
