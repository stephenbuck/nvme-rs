//! Program runtimes: what runs a downloadable program of one Program Type (PTYPE).
//!
//! A runtime turns a loaded image into a program ([`ProgramRuntime::load`], once, when the last piece of Load Program arrives) and
//! runs it on the memory ranges of an Execute Program ([`ProgramRuntime::run`]).  The compute engine knows nothing of a runtime
//! beyond this trait: adding a program type is one `impl ProgramRuntime` and one variant of [`Loaded`] (with its arms in the
//! dispatch functions below), behind its own feature.  The Program Types log and the type check of Load Program follow from
//! [`RUNTIMES`].
//!
//! Compiled in: eBPF (feature `cs-ebpf`, [`Ebpf`]), WebAssembly (feature `cs-wasm`, [`Wasm`], docs/WASM.md).

use alloc::vec::Vec;

use super::compute::Mem;

/// What a program gets besides its memory: the Execute command's program data and parameters.
#[derive(Clone, Copy, Debug)]
pub struct ExecCtx<'a> {
    /// The data buffer that follows the memory range descriptors.
    pub pdata: &'a [u8],
    /// Command parameter 1 (CDW 12-13).
    pub p1: u64,
    /// Command parameter 2 (CDW 14-15).
    pub p2: u64,
    /// The controller's time, for programs that read a clock.
    pub time_ns: u64,
    /// The runaway guard: the run faults past this many steps.
    pub max_steps: u64,
}

/// Why a run stopped without a result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum RunFault {
    /// A load or store outside the memory the program was given.
    OutOfBounds,
    /// The runaway guard: more than [`ExecCtx::max_steps`] steps.
    StepLimit,
    /// A helper call with a bad argument (pointer or length).
    BadHelperArg,
    /// The memory behind the ranges failed an access (the SLM backend's fault).
    MemoryFault,
    /// A trap of the program's own machine (WebAssembly: `unreachable`, an access outside its memory, division by zero).
    Trap,
}

impl RunFault {
    /// The [`Display`](core::fmt::Display) text, as a `&'static str` (what the log macros take on every backend, defmt included).
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            RunFault::OutOfBounds => "program accessed memory outside its ranges",
            RunFault::StepLimit => "program ran past its step limit",
            RunFault::BadHelperArg => "program passed a bad argument to a helper",
            RunFault::MemoryFault => "the local memory failed an access",
            RunFault::Trap => "program trapped",
        }
    }
}

impl core::fmt::Display for RunFault {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.as_str())
    }
}

#[cfg(feature = "std")]
impl std::error::Error for RunFault {}

/// The result of one run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RunOutcome {
    /// The program's return value, or why it faulted (the Execute fails).
    pub value: Result<u64, RunFault>,
    /// Steps taken (instructions, or the runtime's own unit).
    pub steps: u64,
    /// What the program traced, for `cp_ebpf_trace` / the shell.
    pub trace: Vec<u64>,
    /// What it wrote to its standard output and error (WASI), for `cp_output` / the shell; empty for the other runtimes.
    pub output: Vec<u8>,
}

/// A runtime for one downloadable Program Type.
///
/// Sealed: a runtime also needs a variant of [`Loaded`] and its arms in [`load`] and [`run`], so only this crate can add one.
pub trait ProgramRuntime: private::Sealed {
    /// The Program Type (PTYPE) of Load Program and of the Program Types log.
    const PTYPE: u8;
    /// The type-specific dword of its Program Types log descriptor (e.g. an instruction set revision).
    const TYPE_INFO: u32;
    /// A program ready to run: decoded and verified.
    type Program;

    /// Decode and verify a complete image; `None` rejects it (Invalid Program Data).
    fn load(image: &[u8]) -> Option<Self::Program>;

    /// Run `prog` on `mem`.  Never panics on any program `load` accepted: a bad access or a runaway loop is a fault.
    fn run(prog: &Self::Program, mem: &mut dyn Mem, ctx: &ExecCtx<'_>) -> RunOutcome;
}

mod private {
    /// Implemented only by this crate's runtimes (see [`super::ProgramRuntime`]).
    pub trait Sealed {}
    #[cfg(feature = "cs-ebpf")]
    impl Sealed for super::Ebpf {}
    #[cfg(feature = "cs-wasm")]
    impl Sealed for super::Wasm {}
}

/// The WebAssembly runtime: modules run by `wasmi` ([`crate::wasm`]).
#[cfg(feature = "cs-wasm")]
#[derive(Debug)]
pub struct Wasm;

#[cfg(feature = "cs-wasm")]
impl ProgramRuntime for Wasm {
    const PTYPE: u8 = super::compute::PTYPE_WASM;
    const TYPE_INFO: u32 = 1; // host interface revision 1 (docs/WASM.md)
    type Program = super::wasm::WasmProgram;

    fn load(image: &[u8]) -> Option<Self::Program> {
        super::wasm::load(image)
    }

    fn run(prog: &Self::Program, mem: &mut dyn Mem, ctx: &ExecCtx<'_>) -> RunOutcome {
        super::wasm::run(prog, mem, ctx)
    }
}

/// The eBPF runtime: the verifier and interpreter of [`crate::ebpf`].
#[cfg(feature = "cs-ebpf")]
#[derive(Debug)]
pub struct Ebpf;

#[cfg(feature = "cs-ebpf")]
impl ProgramRuntime for Ebpf {
    const PTYPE: u8 = super::compute::PTYPE_EBPF;
    const TYPE_INFO: u32 = 1; // instruction set revision 1 (this crate's verifier)
    type Program = Vec<crate::ebpf::Insn>;

    fn load(image: &[u8]) -> Option<Self::Program> {
        crate::ebpf::decode(image).ok()
    }

    fn run(prog: &Self::Program, mem: &mut dyn Mem, ctx: &ExecCtx<'_>) -> RunOutcome {
        match crate::ebpf::run(prog, mem, ctx.pdata, ctx.p1, ctx.p2, ctx.time_ns, ctx.max_steps) {
            Ok(o) => RunOutcome { value: Ok(o.value), steps: o.steps, trace: o.trace, output: Vec::new() },
            Err(e) => {
                let fault = match e.fault {
                    crate::ebpf::Fault::OutOfBounds => RunFault::OutOfBounds,
                    crate::ebpf::Fault::StepLimit => RunFault::StepLimit,
                    crate::ebpf::Fault::BadHelperArg => RunFault::BadHelperArg,
                };
                RunOutcome { value: Err(fault), steps: e.steps, trace: e.trace, output: Vec::new() }
            }
        }
    }
}

/// A loaded downloadable program, of whichever compiled-in runtime.
#[derive(Clone, Debug, Default)]
#[non_exhaustive]
pub enum Loaded {
    /// Not loaded (an empty or partly loaded slot).
    #[default]
    None,
    /// A verified eBPF program.
    #[cfg(feature = "cs-ebpf")]
    Ebpf(<Ebpf as ProgramRuntime>::Program),
    /// A validated WebAssembly module.
    #[cfg(feature = "cs-wasm")]
    Wasm(<Wasm as ProgramRuntime>::Program),
}

/// `(PTYPE, type-specific dword)` of every compiled-in runtime, in Program Types log order.
pub const RUNTIMES: &[(u8, u32)] = &[
    #[cfg(feature = "cs-ebpf")]
    (Ebpf::PTYPE, Ebpf::TYPE_INFO),
    #[cfg(feature = "cs-wasm")]
    (Wasm::PTYPE, Wasm::TYPE_INFO),
];

/// Is there a runtime for this Program Type?
#[must_use]
pub fn supported(ptype: u8) -> bool {
    RUNTIMES.iter().any(|&(t, _)| t == ptype)
}

/// Load a complete image with the runtime of `ptype`; `None` if it is rejected or no runtime has that type.
#[must_use]
pub fn load(ptype: u8, image: &[u8]) -> Option<Loaded> {
    match ptype {
        #[cfg(feature = "cs-ebpf")]
        Ebpf::PTYPE => Ebpf::load(image).map(Loaded::Ebpf),
        #[cfg(feature = "cs-wasm")]
        Wasm::PTYPE => Wasm::load(image).map(Loaded::Wasm),
        _ => {
            let _ = image;
            None
        }
    }
}

/// Run a loaded program; `None` if the slot holds none (cannot happen for an active program).
pub fn run(prog: &Loaded, mem: &mut dyn Mem, ctx: &ExecCtx<'_>) -> Option<RunOutcome> {
    match prog {
        #[cfg(feature = "cs-ebpf")]
        Loaded::Ebpf(p) => Some(Ebpf::run(p, mem, ctx)),
        #[cfg(feature = "cs-wasm")]
        Loaded::Wasm(p) => Some(Wasm::run(p, mem, ctx)),
        Loaded::None => {
            let _ = (mem, ctx);
            None
        }
    }
}
