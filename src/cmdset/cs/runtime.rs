//! Program runtimes: what runs a downloadable program of one Program Type (PTYPE).
//!
//! A runtime turns a loaded image into a program ([`ProgramRuntime::load`], once, when the last piece of Load Program arrives) and
//! runs it on the memory ranges of an Execute Program ([`ProgramRuntime::run`]).  The compute engine knows nothing of a runtime
//! beyond this trait: adding a program type is one `impl ProgramRuntime` and one variant of [`Loaded`] (with its arms in the
//! dispatch functions below), behind its own feature.  The Program Types log and the type check of Load Program follow from
//! [`RUNTIMES`].
//!
//! Compiled in: eBPF (feature `cs-ebpf`, [`Ebpf`]).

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

/// The result of one run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RunOutcome {
    /// The program's return value, or `None` if it faulted (the Execute fails).
    pub value: Option<u64>,
    /// Steps taken (instructions, or the runtime's own unit).
    pub steps: u64,
    /// What the program traced, for `cp_ebpf_trace` / the shell.
    pub trace: Vec<u64>,
}

/// A runtime for one downloadable Program Type.
pub trait ProgramRuntime {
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
            Ok(o) => RunOutcome { value: Some(o.value), steps: o.steps, trace: o.trace },
            Err(e) => RunOutcome { value: None, steps: e.steps, trace: e.trace },
        }
    }
}

/// A loaded downloadable program, of whichever compiled-in runtime.
#[derive(Clone, Debug, Default)]
pub enum Loaded {
    /// Not loaded (an empty or partly loaded slot).
    #[default]
    None,
    /// A verified eBPF program.
    #[cfg(feature = "cs-ebpf")]
    Ebpf(<Ebpf as ProgramRuntime>::Program),
}

/// `(PTYPE, type-specific dword)` of every compiled-in runtime, in Program Types log order.
pub const RUNTIMES: &[(u8, u32)] = &[
    #[cfg(feature = "cs-ebpf")]
    (Ebpf::PTYPE, Ebpf::TYPE_INFO),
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
        Loaded::None => {
            let _ = (mem, ctx);
            None
        }
    }
}
