//! A small interactive shell for looking at (and poking) the controller.
//!
//! * [`Ssd::shell_exec`] runs one command line and returns its output in a fixed [`ShellOut`] buffer (also useful for logging and tests).
//! * [`Ssd::shell_run`] is a line editor over any [`ShellIo`] (UART, USB CDC, RTT): echo, backspace,
//!   Ctrl-U, Ctrl-C, Ctrl-D, `\r` or `\n` to run.  Escape sequences (arrow keys) are ignored; there is no
//!   history or tab completion.
//! * Built-in commands (`help` lists them): `status`, `version`, `uptime`, `smart`, `temp`, `errors`, `fw`,
//!   `nor`, `boot`, `queues`, `features`, `ftl`, `led`, `log <lid>`, `tasks`; actions: `fw confirm`,
//!   `fw activate <slot>`, `nor flush`, `nor shutdown`, `temp set <K>|off`.
//! * Console transports, each behind its own feature: the UART of `uart.rs` (`uart`; `Ssd::uart_io`, `Ssd::uart_shell_task`, the `uart` command) and the USB CDC-ACM
//!   console of `usb.rs` (`usb`; `Ssd::usb_shell_task`, the `usb` command) and the telnet console of `telnet.rs` (`telnet`; `Ssd::telnet_shell_task`, the `telnet` command).  The shell itself (feature `shell`) needs neither.
//! * [`Ssd::shell_register`] adds commands (plain `fn(&Ssd, &[&str], &mut ShellOut)` handlers, at most `SHELL_CMDS_MAX`).
//!
//! **No heap.**  Everything above the simulated terminal at the bottom of this file allocates nothing: output goes
//! to a `SHELL_OUT_MAX`-byte buffer (longer output ends in `[truncated]`), command lines are at most `SHELL_LINE_MAX`
//! bytes and `SHELL_WORDS_MAX` words, the command table is a fixed array of function pointers.  [`SimTerminal`] is a
//! test model of a serial line and still uses `Rc`/`Vec`.
//!
//! **Relation to `embassy-shell`.**  That crate (0.2: `Shell::add_command(name, help, |args, io| Box::pin(..))`,
//! `Shell::run(input, output)` over `embedded-io-async`) is not a dependency here: there is no network in the
//! environment this was built in, so nothing was compiled against it.  `ShellIo` has the shape of
//! `embedded_io_async::{Read, Write}`; to use `embassy-shell` as the front end, register one command per
//! built-in that forwards to [`Ssd::shell_exec`] (sketch, untested):
//!
//! ```ignore
//! for name in ["status", "smart", "temp", "errors", "fw", "nor", "boot", "queues", "features", "ftl", "log", "tasks"] {
//!     shell.add_command(name, "see `help` of the built-in shell", move |args, mut io| Box::pin(async move {
//!         let line = format_args_joined(name, args);          // rebuild "name arg arg"
//!         io.println(&ssd.shell_exec(&line).await).await;
//!         Ok(())
//!     }));
//! }
//! ```

use core::cell::{Cell, RefCell};
use core::convert::Infallible;
use core::fmt::{self, Debug, Display, Write};

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;
#[cfg(feature = "cmdtrace")]
use crate::types::Sqe;
use crate::types::{Op, Status};
#[cfg(feature = "zns")]
use crate::zns::ZoneState;

/// The transport failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IoError;

impl core::fmt::Display for IoError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("shell transport failed")
    }
}

#[cfg(feature = "std")]
impl std::error::Error for IoError {}

/// Byte stream for the shell; same shape as `embedded_io_async::Read` / `Write`.
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait ShellIo {
    /// Read at least one byte; `Ok(0)` means the stream ended.
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError>;
    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError>;
}

/// An `embedded_io_async::Read + Write` stream (a HAL's buffered UART, an embassy-net TCP socket) as the shell's [`ShellIo`]
/// (feature `embedded-io`).
#[cfg(feature = "embedded-io")]
#[derive(Debug)]
pub struct EmbeddedIo<T>(pub T);

#[cfg(feature = "embedded-io")]
impl<T: embedded_io_async::Read + embedded_io_async::Write> ShellIo for EmbeddedIo<T> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        embedded_io_async::Read::read(&mut self.0, buf).await.map_err(|_| IoError)
    }
    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError> {
        embedded_io_async::Write::write_all(&mut self.0, buf).await.map_err(|_| IoError)?;
        embedded_io_async::Write::flush(&mut self.0).await.map_err(|_| IoError)
    }
}

/// What a command prints into: a fixed buffer of [`SHELL_OUT_MAX`] bytes.  Output that does not fit is cut
/// (at a character boundary) and ends in `[truncated]`; writing never fails, so `write!` results can be ignored.
pub struct ShellOut {
    buf: [u8; SHELL_OUT_MAX],
    len: usize,
    cut: bool,
}

const TRUNC_MARK: &str = "\n[truncated]\n";

impl Default for ShellOut {
    fn default() -> Self {
        Self::new()
    }
}

impl ShellOut {
    #[must_use]
    pub const fn new() -> Self {
        ShellOut { buf: [0; SHELL_OUT_MAX], len: 0, cut: false }
    }

    #[must_use]
    pub fn as_str(&self) -> &str {
        // only whole `&str`s are ever copied in
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    pub fn clear(&mut self) {
        self.len = 0;
        self.cut = false;
    }

    #[must_use]
    pub fn is_truncated(&self) -> bool {
        self.cut
    }

    /// `text` word-wrapped at [`SHELL_WRAP`]: the first line continues from column `col`, the others start at column `indent`.
    /// Ends with a newline.  A word longer than the room left is not split.
    pub fn push_wrapped(&mut self, mut col: usize, indent: usize, text: &str) {
        for (i, line) in text.split('\n').enumerate() {
            if i > 0 {
                self.push_str("\n");
                self.pad(indent);
                col = indent;
            }
            let mut first = true;
            for word in line.split(' ').filter(|w| !w.is_empty()) {
                let n = word.chars().count();
                if !first && col + 1 + n > SHELL_WRAP {
                    self.push_str("\n");
                    self.pad(indent);
                    col = indent;
                } else if !first {
                    self.push_str(" ");
                    col += 1;
                }
                self.push_str(word);
                col += n;
                first = false;
            }
        }
        self.push_str("\n");
    }

    fn pad(&mut self, n: usize) {
        for _ in 0..n {
            self.push_str(" ");
        }
    }

    pub fn push_str(&mut self, s: &str) {
        if self.cut {
            return;
        }
        let room = SHELL_OUT_MAX - TRUNC_MARK.len();
        if self.len + s.len() <= room {
            self.buf[self.len..self.len + s.len()].copy_from_slice(s.as_bytes());
            self.len += s.len();
            return;
        }
        let mut take = room - self.len;
        while !s.is_char_boundary(take) {
            take -= 1;
        }
        self.buf[self.len..self.len + take].copy_from_slice(&s.as_bytes()[..take]);
        self.len += take;
        self.buf[self.len..self.len + TRUNC_MARK.len()].copy_from_slice(TRUNC_MARK.as_bytes());
        self.len += TRUNC_MARK.len();
        self.cut = true;
    }
}

impl Write for ShellOut {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.push_str(s);
        Ok(())
    }
}

impl core::ops::Deref for ShellOut {
    type Target = str;
    fn deref(&self) -> &str {
        self.as_str()
    }
}

impl Display for ShellOut {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl Debug for ShellOut {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        Debug::fmt(self.as_str(), f)
    }
}

impl PartialEq<str> for ShellOut {
    fn eq(&self, o: &str) -> bool {
        self.as_str() == o
    }
}

impl PartialEq<&str> for ShellOut {
    fn eq(&self, o: &&str) -> bool {
        self.as_str() == *o
    }
}

/// A command handler: plain function (no captures, so no allocation); prints into the buffer.
pub type ShellFn = fn(&Ssd, &[&str], &mut ShellOut);

type CmdSlot = Option<(&'static str, &'static str, ShellFn)>;

// `ShellState` (the command registry plus the state of the commands) is defined with the command log below.
impl ShellState {
    fn find(&self, name: &str) -> Option<ShellFn> {
        self.cmds.borrow().iter().flatten().find(|e| e.0 == name).map(|e| e.2)
    }
}

macro_rules! w {
    ($o:expr, $($a:tt)*) => {{
        let _ = core::fmt::Write::write_fmt(&mut *$o, format_args!($($a)*));
    }};
}

// ---- Command log and the state of the commands (docs/SHELL.md) ------------------------------------------------------------
//
// * **Command log.**  Every I/O command (`fw.rs`: `process` start, `complete_r` end) and every admin command (`admin_process` end) is recorded as a structured
//   [`CmdRec`]: an in-flight table (`cmds`), an always-on ring of the last [`LAST_N`] completions (`lastcmd`) and an opt-in ring of [`TRACE_N`] with filters (`trace`).
//   Fixed arrays, no heap.  With the `defmt` feature each I/O completion is also a `defmt::trace!` line.
// * **Commands** (in `COMMANDS` with the rest): inspection (`regs identify features cmds lastcmd`; log pages are the built-in `log`), data path (`read write hexdump verify fill trim bench`),
//   latency and health (`lat wear bad scrub trace`), faults (`inject list|clear|delay|uncorrectable|bitflip`, `selftest pf flr`), operations (`set save ratelimit
//   ns create|delete|attach|detach time dumpstate`) and shell utilities (`echo repeat alias unalias run source`, `-h`, `;`, history, Tab, `more`).
// * Destructive commands need the word `confirm` as their last argument.
//
// Nothing here allocates.  The data path uses one 64 KiB buffer taken once from the host memory model.


// the command trace's tables; without `cmdtrace` they have no entries (and the hooks that fill them are not compiled)
pub const LAST_N: usize = if cfg!(feature = "cmdtrace") { 16 } else { 0 };
pub const TRACE_N: usize = if cfg!(feature = "cmdtrace") { 64 } else { 0 };
const INFL_N: usize = if cfg!(feature = "cmdtrace") { 32 } else { 0 };
const HIST_N: usize = 8;
const ALIAS_N: usize = 4;
const ALIAS_NAME: usize = 12;
const ALIAS_BODY: usize = 64;
const BUF_BYTES: usize = MAX_XFER_BLOCKS * PAGE_SIZE; // one command at most (64 KiB by default, 16 KiB with `size-tiny`)
const BUF_BLOCKS: u32 = (BUF_BYTES / PAGE_SIZE) as u32;


// ---- command records -------------------------------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Io(Op),
    Admin(u8),
}

#[derive(Clone, Copy, Debug)]
pub enum Res {
    Io(Status),
    Admin(NvmeStatus),
    /// Still running.
    Pending,
}

impl Res {
    #[cfg_attr(not(feature = "cmdtrace"), allow(dead_code))] // the trace filter (only the trace hooks record)
    fn ok(&self) -> bool {
        match self {
            Res::Io(s) => *s == Status::Success,
            Res::Admin(s) => s.is_success(),
            Res::Pending => true,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CmdRec {
    pub kind: Kind,
    pub nsid: u32,
    pub qid: u16,
    pub cid: u16,
    /// I/O: starting LBA.  Admin: CDW10.
    pub lba: u64,
    /// I/O: blocks.  Admin: CDW11.
    pub n: u32,
    pub t_submit: u64,
    pub t_done: u64,
    pub res: Res,
    /// When each [`CmdPhase`] was reached, in ns after `t_submit` ([`PHASE_NONE`]: not reached, or not timed for this command).
    pub phases: [u32; PHASES],
}

pub use crate::fw::CmdPhase;
/// Phases a record times: [`CmdPhase`] start, data in, media, data out.
pub const PHASES: usize = 4;
/// A phase not reached.
pub const PHASE_NONE: u32 = u32::MAX;
const PHASE_NAMES: [&str; PHASES] = ["start", "in", "media", "out"];

impl CmdRec {
    /// When phase `p` was reached, in ns after submission.
    #[must_use]
    pub fn phase_ns(&self, p: CmdPhase) -> Option<u32> {
        Some(self.phases[p as usize]).filter(|&t| t != PHASE_NONE)
    }
}

struct Name([u8; 24], usize);

impl Write for Name {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for b in s.bytes() {
            if self.1 < 24 {
                self.0[self.1] = b.to_ascii_lowercase();
                self.1 += 1;
            }
        }
        Ok(())
    }
}

const ADMIN_NAMES: &[(u8, &str)] = &[
    (0x00, "delete-sq"), (0x01, "create-sq"), (0x02, "get-log"), (0x04, "delete-cq"), (0x05, "create-cq"), (0x06, "identify"), (0x08, "abort"),
    (0x09, "set-feat"), (0x0A, "get-feat"), (0x0C, "aer"), (0x0D, "ns-mgmt"), (0x10, "fw-commit"), (0x11, "fw-download"), (0x14, "selftest"),
    (0x15, "ns-attach"), (0x18, "keep-alive"), (0x19, "dir-send"), (0x1A, "dir-recv"), (0x1C, "virt-mgmt"), (0x1D, "mi-send"), (0x1E, "mi-recv"),
    (0x1F, "cross-reset"), (0x7C, "dbbuf"), (0x80, "format"), (0x81, "sec-send"), (0x82, "sec-recv"), (0x84, "sanitize"), (0x86, "get-lba-status"),
];

impl Kind {
    fn is_admin(&self) -> bool {
        matches!(self, Kind::Admin(_))
    }
    /// Lower-case name into a small buffer.
    fn name(&self) -> Name {
        let mut n = Name([0; 24], 0);
        match self {
            Kind::Io(op) => {
                let _ = write!(n, "{op:?}");
            }
            Kind::Admin(c) => match ADMIN_NAMES.iter().find(|e| e.0 == *c) {
                Some(e) => {
                    let _ = n.write_str(e.1);
                }
                None => {
                    let _ = write!(n, "admin-{c:02x}");
                }
            },
        }
        n
    }
}

impl Name {
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.0[..self.1]).unwrap_or("?")
    }
}

struct Ring<const N: usize> {
    buf: [Option<CmdRec>; N],
    next: usize,
    total: u64,
}

impl<const N: usize> Ring<N> {
    const fn new() -> Self {
        Ring { buf: [None; N], next: 0, total: 0 }
    }
    #[cfg_attr(not(feature = "cmdtrace"), allow(dead_code))] // only the trace hooks record
    fn push(&mut self, r: CmdRec) {
        if N == 0 {
            return;
        }
        self.buf[self.next] = Some(r);
        self.next = (self.next + 1) % N;
        self.total += 1;
    }
    /// `back` = 0 is the newest; returns its sequence number too.
    fn get(&self, back: usize) -> Option<(u64, CmdRec)> {
        if back as u64 >= self.total.min(N as u64) {
            return None;
        }
        self.buf[(self.next + N - 1 - back) % N].map(|r| (self.total - back as u64, r))
    }
    fn len(&self) -> usize {
        self.total.min(N as u64) as usize
    }
    fn clear(&mut self) {
        *self = Self::new();
    }
}

/// Which completions the trace ring keeps.
#[derive(Clone, Copy, Default)]
struct Filter {
    errors_only: bool,
    qid: Option<u16>,
    nsid: Option<u32>,
    op: Option<[u8; 12]>, // lower-case name prefix, zero padded
}

impl Filter {
    #[cfg_attr(not(feature = "cmdtrace"), allow(dead_code))] // only the trace hooks record
    fn keep(&self, r: &CmdRec) -> bool {
        if self.errors_only && r.res.ok() {
            return false;
        }
        if self.qid.is_some_and(|q| q != r.qid) || self.nsid.is_some_and(|n| n != r.nsid) {
            return false;
        }
        if let Some(p) = self.op {
            let plen = p.iter().position(|&b| b == 0).unwrap_or(12);
            let n = r.kind.name();
            if !n.as_str().as_bytes().starts_with(&p[..plen]) {
                return false;
            }
        }
        true
    }
}

#[derive(Clone, Copy)]
struct Alias {
    name: [u8; ALIAS_NAME],
    nl: u8,
    body: [u8; ALIAS_BODY],
    bl: u8,
}

impl Alias {
    const EMPTY: Alias = Alias { name: [0; ALIAS_NAME], nl: 0, body: [0; ALIAS_BODY], bl: 0 };
    fn name(&self) -> &str {
        core::str::from_utf8(&self.name[..self.nl as usize]).unwrap_or("")
    }
    fn body(&self) -> &str {
        core::str::from_utf8(&self.body[..self.bl as usize]).unwrap_or("")
    }
}

struct History {
    lines: [[u8; SHELL_LINE_MAX]; HIST_N],
    lens: [u8; HIST_N],
    next: usize,
    total: usize,
}

/// Everything the shell keeps: the registry of commands added by the application, and the command log, trace, history, aliases, snapshots, etc.
/// of the built-in commands.
pub struct ShellState {
    cmds: RefCell<[CmdSlot; SHELL_CMDS_MAX]>,
    infl: RefCell<[Option<CmdRec>; INFL_N]>,
    infl_lost: Cell<u32>,
    last: RefCell<Ring<LAST_N>>,
    trace: RefCell<Ring<TRACE_N>>,
    trace_on: Cell<bool>,
    /// The command trace records at all (`trace record on|off`).
    record: Cell<bool>,
    filter: Cell<Filter>,
    hist: RefCell<History>,
    alias: RefCell<[Alias; ALIAS_N]>,
    snap: Cell<Option<[u64; SNAP_N]>>,
    /// The named snapshots a, b, c.
    snaps: [Cell<Option<[u64; SNAP_N]>>; 3],
    buf: Cell<Option<u64>>,
    buf_len: Cell<usize>,
    scrub_at: Cell<u32>,
    /// (extra completion delay in ns, commands left to delay)
    delay: Cell<(u64, u32)>,
    delayed: Cell<u64>,
    /// A requested power cut (`cut`).
    cut: Cell<Cut>,
    /// `expect` tally: (passed, failed).
    expect: Cell<(u32, u32)>,
}

impl core::fmt::Debug for ShellState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("ShellState").finish_non_exhaustive()
    }
}

impl Default for ShellState {
    fn default() -> Self {
        Self::new()
    }
}

impl ShellState {
    #[must_use]
    pub fn new() -> Self {
        ShellState {
            cmds: RefCell::new([None; SHELL_CMDS_MAX]),
            infl: RefCell::new([None; INFL_N]),
            infl_lost: Cell::new(0),
            last: RefCell::new(Ring::new()),
            trace: RefCell::new(Ring::new()),
            trace_on: Cell::new(false),
            record: Cell::new(true),
            filter: Cell::new(Filter::default()),
            hist: RefCell::new(History { lines: [[0; SHELL_LINE_MAX]; HIST_N], lens: [0; HIST_N], next: 0, total: 0 }),
            alias: RefCell::new([Alias::EMPTY; ALIAS_N]),
            snap: Cell::new(None),
            snaps: [Cell::new(None), Cell::new(None), Cell::new(None)],
            buf: Cell::new(None),
            buf_len: Cell::new(0),
            scrub_at: Cell::new(0),
            delay: Cell::new((0, 0)),
            delayed: Cell::new(0),
            cut: Cell::new(Cut::None),
            expect: Cell::new((0, 0)),
        }
    }
}

// ---- hooks (called from fw.rs / admin.rs) ---------------------------------------------------------------------------------------

impl Ssd {
    /// Extra completion delay from `inject delay` (counts down).
    pub(crate) fn ext_delay_ns(&self) -> u64 {
        let (ns, left) = self.shell.delay.get();
        if left == 0 || ns == 0 {
            return 0;
        }
        self.shell.delay.set((ns, left - 1));
        self.shell.delayed.set(self.shell.delayed.get() + 1);
        ns
    }
}

// ---- command trace hooks (feature `cmdtrace`; stubs in fw.rs without it) ---------------------------------------------------------

#[cfg(feature = "cmdtrace")]
impl Ssd {
    pub(crate) fn ext_cmd_start(&self, sqe: &Sqe) {
        if !self.shell.record.get() {
            return;
        }
        let mut phases = [PHASE_NONE; PHASES];
        phases[CmdPhase::Start as usize] = Self::phase_off(sqe.submit_ns);
        let rec = CmdRec { kind: Kind::Io(sqe.op), nsid: sqe.nsid, qid: sqe.qid, cid: sqe.cid, lba: sqe.lba, n: sqe.nblocks, t_submit: sqe.submit_ns, t_done: 0, res: Res::Pending, phases };
        let mut t = self.shell.infl.borrow_mut();
        match t.iter_mut().find(|s| s.is_none()) {
            Some(s) => *s = Some(rec),
            None => self.shell.infl_lost.set(self.shell.infl_lost.get() + 1),
        }
    }

    /// ns from `submit` to now, saturated below [`PHASE_NONE`].
    fn phase_off(submit: u64) -> u32 {
        now_ns().saturating_sub(submit).min(u64::from(PHASE_NONE - 1)) as u32
    }

    /// The in-flight record of `sqe`.
    fn infl_of<'a>(t: &'a mut [Option<CmdRec>; INFL_N], sqe: &Sqe) -> Option<&'a mut Option<CmdRec>> {
        t.iter_mut().find(|s| s.is_some_and(|r| r.qid == sqe.qid && r.cid == sqe.cid && r.t_submit == sqe.submit_ns))
    }

    /// `sqe` reached phase `p`.
    pub(crate) fn ext_phase(&self, sqe: &Sqe, p: CmdPhase) {
        if !self.shell.record.get() {
            return;
        }
        if let Some(Some(r)) = Self::infl_of(&mut self.shell.infl.borrow_mut(), sqe) {
            r.phases[p as usize] = Self::phase_off(sqe.submit_ns);
        }
    }

    pub(crate) fn ext_cmd_done(&self, sqe: &Sqe, status: Status, now: u64) {
        if !self.shell.record.get() {
            return;
        }
        // its phases, from the in-flight record (none if the table was full when it started)
        let phases = Self::infl_of(&mut self.shell.infl.borrow_mut(), sqe).and_then(Option::take).map_or([PHASE_NONE; PHASES], |r| r.phases);
        trace!("cmd q{} c{} lba {} n {} lat {} ns ok {}", sqe.qid, sqe.cid, sqe.lba, sqe.nblocks, now.saturating_sub(sqe.submit_ns), status == Status::Success);
        self.ext_record(CmdRec { kind: Kind::Io(sqe.op), nsid: sqe.nsid, qid: sqe.qid, cid: sqe.cid, lba: sqe.lba, n: sqe.nblocks, t_submit: sqe.submit_ns, t_done: now, res: Res::Io(status), phases });
    }

    pub(crate) fn ext_admin_done(&self, cmd: &AdminCmd, status: NvmeStatus) {
        if !self.shell.record.get() {
            return;
        }
        self.ext_record(CmdRec { kind: Kind::Admin(cmd.opcode), nsid: cmd.nsid, qid: 0, cid: cmd.cid, lba: u64::from(cmd.cdw10), n: cmd.cdw11, t_submit: cmd.submit_ns, t_done: now_ns(), res: Res::Admin(status), phases: [PHASE_NONE; PHASES] });
    }

    fn ext_record(&self, r: CmdRec) {
        let e = &self.shell;
        e.last.borrow_mut().push(r);
        if e.trace_on.get() && e.filter.get().keep(&r) {
            e.trace.borrow_mut().push(r);
        }
    }
}

impl Ssd {

    // ---- line editor support -------------------------------------------------------------------------------------------

    fn ext_hist_push(&self, line: &str) {
        if line.trim().is_empty() {
            return;
        }
        let mut h = self.shell.hist.borrow_mut();
        if h.total > 0 {
            let newest = (h.next + HIST_N - 1) % HIST_N;
            if &h.lines[newest][..h.lens[newest] as usize] == line.as_bytes() {
                return;
            }
        }
        let i = h.next;
        h.lines[i][..line.len()].copy_from_slice(line.as_bytes());
        h.lens[i] = line.len() as u8;
        h.next = (i + 1) % HIST_N;
        h.total += 1;
    }

    /// The `back`-th newest line (1 = newest) copied into `out`.
    fn ext_hist_get(&self, back: usize, out: &mut [u8; SHELL_LINE_MAX]) -> Option<usize> {
        let h = self.shell.hist.borrow();
        if back == 0 || back > h.total.min(HIST_N) {
            return None;
        }
        let i = (h.next + HIST_N - back) % HIST_N;
        let n = h.lens[i] as usize;
        out[..n].copy_from_slice(&h.lines[i][..n]);
        Some(n)
    }

    fn ext_hist_len(&self) -> usize {
        self.shell.hist.borrow().total.min(HIST_N)
    }

    /// Command names starting with `prefix`: the longest common prefix goes to `common`, the matches (space separated) to `list`; returns (common length, matches).
    fn complete_cmd(&self, prefix: &str, common: &mut [u8; 24], list: &mut ShellOut) -> (usize, usize) {
        let (mut clen, mut count) = (0usize, 0usize);
        let mut see = |n: &str| {
            if !n.starts_with(prefix) {
                return;
            }
            if count == 0 {
                let k = n.len().min(24);
                common[..k].copy_from_slice(&n.as_bytes()[..k]);
                clen = k;
            } else {
                let k = n.bytes().zip(common[..clen].iter()).take_while(|(a, b)| a == *b).count();
                clen = k;
            }
            count += 1;
            list.push_str(n);
            list.push_str(" ");
        };
        for (n, _) in COMMANDS {
            see(n);
        }
        for e in self.shell.cmds.borrow().iter().flatten() {
            see(e.0);
        }
        for a in self.shell.alias.borrow().iter().filter(|a| a.nl > 0) {
            see(a.name());
        }
        (clen, count)
    }
}

// ---- small helpers -----------------------------------------------------------------------------------------------------------

#[cfg_attr(not(any(feature = "tcp", feature = "tcg")), allow(dead_code))] // used by `fabrics` and the Opal views
fn on_off(v: bool) -> &'static str {
    if v { "on" } else { "off" }
}

/// `i` in decimal, zero-padded, into the bytes of `name` after the first `prefix` (a generated key name such as `k0042`).
#[cfg(all(feature = "kv", feature = "host"))]
fn number_into(name: &mut [u8], prefix: usize, mut i: u64) {
    for d in name[prefix..].iter_mut().rev() {
        *d = b'0' + (i % 10) as u8;
        i /= 10;
    }
}

fn num(s: &str) -> Option<u64> {
    match s.strip_prefix("0x") {
        Some(h) => u64::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

fn ascii(b: &[u8]) -> &str {
    core::str::from_utf8(b).unwrap_or("?").trim_matches(|c: char| c == ' ' || c == '\0')
}

fn hexdump(o: &mut ShellOut, data: &[u8], base: usize) {
    for (i, c) in data.chunks(16).enumerate() {
        w!(o, "{:05x}:", base + i * 16);
        for x in c {
            w!(o, " {x:02x}");
        }
        for _ in c.len()..16 {
            o.push_str("   ");
        }
        o.push_str("  ");
        for &x in c {
            let ch = if (0x20..0x7F).contains(&x) { x as char } else { '.' };
            w!(o, "{ch}");
        }
        o.push_str("\n");
    }
}

#[derive(Clone, Copy)]
enum Pat {
    Byte(u8),
    Inc,
    Rand,
}

fn pattern(s: &str) -> Option<Pat> {
    match s {
        "inc" => Some(Pat::Inc),
        "rand" => Some(Pat::Rand),
        h => u8::from_str_radix(h.trim_start_matches("0x"), 16).ok().map(Pat::Byte),
    }
}

fn fill_pat(s: &mut [u8], p: Pat, rng: &mut crate::crypto::rng::SimRng) {
    match p {
        Pat::Byte(b) => s.fill(b),
        Pat::Inc => s.iter_mut().enumerate().for_each(|(i, x)| *x = i as u8),
        Pat::Rand => rng.fill(s),
    }
}

const FEATS: &[(u8, &str)] = &[
    (0x01, "arbitration"), (0x02, "power-mgmt"), (0x03, "lba-range"), (0x04, "temp-threshold"), (0x05, "error-recovery"), (0x06, "volatile-wc"),
    (0x07, "num-queues"), (0x08, "irq-coalescing"), (0x09, "irq-vector"), (0x0A, "write-atomicity"), (0x0B, "async-events"), (0x0C, "apst"), (0x0D, "hmb"),
    (0x0E, "timestamp"), (0x0F, "kato"), (0x10, "hctm"), (0x11, "nopsc"), (0x12, "read-recovery"), (0x15, "lba-status-interval"), (0x16, "host-behavior"),
    (0x17, "sanitize-config"), (0x80, "sw-progress"), (0x81, "host-id"), (0x82, "rsv-notify-mask"), (0x83, "rsv-persist"), (0x84, "ns-write-protect"),
    (0xCE, "rate-limit"),
];

fn fid_of(s: &str) -> Option<u8> {
    FEATS.iter().find(|f| f.1 == s).map(|f| f.0).or_else(|| u8::from_str_radix(s.trim_start_matches("0x"), 16).ok())
}

fn fid_name(f: u8) -> &'static str {
    FEATS.iter().find(|e| e.0 == f).map_or("?", |e| e.1)
}

/// Cut `s` at the first `;` outside double quotes.
fn cut(s: &str) -> (&str, Option<&str>) {
    let mut q = false;
    for (i, c) in s.char_indices() {
        match c {
            '"' => q = !q,
            ';' if !q => return (&s[..i], Some(&s[i + 1..])),
            _ => {}
        }
    }
    (s, None)
}

fn first_word(s: &str) -> &str {
    s.split_whitespace().next().unwrap_or("")
}

/// The clock of a timed run (`bench`, `kv bench`): wall time on a host build (the simulator's clock only moves with timers, and
/// commands take none of it), the firmware clock on a board (which is real time there).  Nanoseconds from an arbitrary start.
fn bench_ns() -> u64 {
    #[cfg(feature = "std")]
    {
        static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
        u64::try_from(START.get_or_init(std::time::Instant::now).elapsed().as_nanos()).unwrap_or(u64::MAX)
    }
    #[cfg(not(feature = "std"))]
    now_ns()
}

/// Latencies of a timed run (`bench`, `kv bench`): count, sum, max and the controller's log-linear buckets of nanoseconds
/// (`fw::hist_idx`), so no list of samples is kept.
struct LatHist {
    n: u64,
    sum: u64,
    max: u64,
    buckets: [u32; crate::fw::LAT_BUCKETS],
}

impl LatHist {
    fn new() -> Self {
        LatHist { n: 0, sum: 0, max: 0, buckets: [0; crate::fw::LAT_BUCKETS] }
    }
    fn add(&mut self, ns: u64) {
        self.n += 1;
        self.sum += ns;
        self.max = self.max.max(ns);
        self.buckets[crate::fw::hist_idx(ns)] += 1;
    }
    /// Upper bound of the `p`th percentile's bucket, ns (no more than the largest latency seen).
    fn pct(&self, p: u64) -> u64 {
        let (mut acc, target) = (0u64, (self.n * p).div_ceil(100));
        for (i, &c) in self.buckets.iter().enumerate() {
            acc += u64::from(c);
            if acc >= target {
                return crate::fw::hist_lower(i + 1).min(self.max);
            }
        }
        self.max
    }
    /// "latency avg .. us  p50 <= .. us  p99 <= .. us  max .. us".
    fn line(&self, o: &mut ShellOut) {
        w!(o, "latency avg {} us  p50 <= {} us  p99 <= {} us  max {} us   (percentiles are bucket bounds, within 12.5%)\n", self.sum / self.n.max(1) / 1000, self.pct(50) / 1000, self.pct(99) / 1000, self.max / 1000);
    }
}

fn kib(n: u64) -> impl Display {
    struct K(u64);
    impl Display for K {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            write!(f, "{}.{:02}", self.0 / 1000, self.0 % 1000 / 10)
        }
    }
    K(n)
}

// ---- execution of a line (aliases, `;`, repeat, -h) ------------------------------------------------------------------------------

impl Ssd {
    /// `line` with aliases, `;` lists, `repeat`, `run`, `more` and `-h` applied (the plain commands are run by `shell_exec_one`).
    async fn exec_line(&self, line: &str, o: &mut ShellOut) {
        let mut rest = line;
        loop {
            let (seg, tail) = cut(rest);
            self.exec_seg(seg, o).await;
            match tail {
                Some(t) => rest = t,
                None => break,
            }
        }
    }

    async fn exec_seg(&self, seg: &str, o: &mut ShellOut) {
        let seg = seg.trim();
        let first = first_word(seg);
        let tail = seg[first.len()..].trim_start();
        // `more cmd` is the pager's prefix: the session strips it, a plain call just runs the command
        if first == "more" {
            return self.exec_leaf(tail, o).await;
        }
        let mut exp = [0u8; SHELL_LINE_MAX];
        let mut n = 0usize;
        let body = if first == "run" {
            self.alias_get(first_word(tail)).map(|a| (a, ""))
        } else {
            self.alias_get(first).map(|a| (a, tail))
        };
        let Some((a, args)) = body else {
            return self.exec_leaf(seg, o).await;
        };
        for part in [a.as_str(), " ", args] {
            let k = part.len().min(SHELL_LINE_MAX - n);
            exp[n..n + k].copy_from_slice(&part.as_bytes()[..k]);
            n += k;
        }
        let mut rest = core::str::from_utf8(&exp[..n]).unwrap_or("");
        loop {
            let (s, t) = cut(rest);
            self.exec_leaf(s.trim(), o).await;
            match t {
                Some(t) => rest = t,
                None => break,
            }
        }
    }

    /// One command: `repeat`, `-h`, or a plain command.
    async fn exec_leaf(&self, seg: &str, o: &mut ShellOut) {
        let first = first_word(seg);
        let tail = seg[first.len()..].trim_start();
        if first == "repeat" {
            let n = first_word(tail);
            let (Some(count), cmd) = (n.parse::<u32>().ok(), tail[n.len()..].trim_start()) else { return o.push_str("usage: repeat <n> <command...>\n") };
            if cmd.is_empty() || count == 0 || count > 50 {
                return o.push_str("usage: repeat <n 1..50> <command...>\n");
            }
            for _ in 0..count {
                self.shell_exec_one(cmd, o).await;
            }
            return;
        }
        if first == "expect" && !tail.is_empty() && tail != "reset" {
            return self.sh_expect(tail, o).await;
        }
        if first == "watch" {
            let (n, rest) = (first_word(tail), tail[first_word(tail).len()..].trim_start());
            let (ms, cmd) = (first_word(rest), rest[first_word(rest).len()..].trim_start());
            let (Ok(count), Ok(ms)) = (n.parse::<u32>(), ms.parse::<u64>()) else { return o.push_str("usage: watch <n 1..20> <ms 0..10000> <command...>\n") };
            if cmd.is_empty() || count == 0 || count > 20 || ms > 10_000 {
                return o.push_str("usage: watch <n 1..20> <ms 0..10000> <command...>\n");
            }
            for i in 0..count {
                w!(o, "--- {}/{count} at {}\n", i + 1, Dur(now_ns()));
                self.shell_exec_one(cmd, o).await;
                if i + 1 < count {
                    crate::time::sleep_ns(ms * 1_000_000).await;
                }
            }
            return;
        }
        if tail.split_whitespace().last().is_some_and(|l| l == "-h" || l == "--help") {
            if !self.help_with_example(first, o) {
                w!(o, "{first}: command not found (try `help`)\n");
            }
            return;
        }
        self.shell_exec_one(seg, o).await;
    }

    fn alias_get(&self, name: &str) -> Option<AliasText> {
        if name.is_empty() {
            return None;
        }
        let t = self.shell.alias.borrow();
        let a = t.iter().find(|a| a.nl > 0 && a.name() == name)?;
        let mut r = AliasText([0; ALIAS_BODY], a.bl as usize);
        r.0[..r.1].copy_from_slice(&a.body[..a.bl as usize]);
        Some(r)
    }
}

/// An alias body copied out (the table is not borrowed while the commands run).
struct AliasText([u8; ALIAS_BODY], usize);

impl AliasText {
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.0[..self.1]).unwrap_or("")
    }
}

// ---- argument completion and examples ---------------------------------------------------------------------------------------------

/// One example line for `help <name>` / `<name> -h`.
const EXAMPLES: &[(&str, &str)] = &[
    ("read", "read 1 0 4"),
    ("write", "write 1 100 inc 8 confirm"),
    ("cmp", "write 1 100 aa 4 confirm ; cmp 1 100 4 aa"),
    ("verify", "verify 1 0 1024"),
    ("fill", "fill 1 0 256 inc confirm"),
    ("trim", "trim 1 0 128 confirm"),
    ("bench", "bench 1 rand r 5"),
    ("lba", "lba 1 100"),
    ("blocks", "blocks 0"),
    ("features", "features get volatile-wc ; features set volatile-wc 1 ; features set temp-threshold 0x15e save"),
    ("log", "log 02 ; log 02 512"),
    ("identify", "identify ns 1"),
    ("trace", "trace on err ; trace dump 5"),
    ("watch", "watch 5 200 stats"),
    ("repeat", "repeat 3 read 1 0 1"),
    ("alias", "alias health \"status ; smart\""),
    ("expect", "expect Success : write 1 0 00 1 confirm"),
    ("snap", "snap ; fill 1 0 64 inc confirm ; diff"),
    ("cut", "cut after 100 writes"),
    ("fault", "fault prog 0 2"),
    ("export", "export /tmp/state.json"),
    ("ns", "ns create 4096 shared group 2"),
    ("inject", "inject uncorrectable 100 2"),
    ("pmr", "pmr lossy on"),
];

/// Commands (with their subcommand) whose next argument is a feature (name or id).
const FEATURE_ARG: &[&str] = &["features get", "features set"];
/// Commands whose first argument is a namespace id.
const NSID_ARG: &[&str] = &["read", "write", "verify", "fill", "trim", "bench", "lba", "cmp"];

impl Ssd {
    /// `help <name>` text: the description and, when there is one, an example.  False when the command is unknown.
    fn help_with_example(&self, name: &str, o: &mut ShellOut) -> bool {
        let Some(h) = self.help_of(name) else { return false };
        w!(o, "{name}: ");
        o.push_wrapped(name.len() + 2, 2, h);
        if let Some(c) = category_of(name) {
            w!(o, "  category: {c} (`help {c}`)\n");
        }
        if let Some((_, e)) = EXAMPLES.iter().find(|e| e.0 == name) {
            o.push_str("  example: ");
            o.push_wrapped(11, 11, e);
        }
        true
    }

    /// Completion of the first argument of `cmd` that starts with `prefix`: feature names, or the ids of the namespaces.  Same contract as `complete_cmd`.
    fn complete_arg(&self, cmd: &str, prefix: &str, common: &mut [u8; 24], list: &mut ShellOut) -> (usize, usize) {
        let (mut clen, mut count) = (0usize, 0usize);
        let mut see = |n: &str| {
            if !n.starts_with(prefix) {
                return;
            }
            if count == 0 {
                let k = n.len().min(24);
                common[..k].copy_from_slice(&n.as_bytes()[..k]);
                clen = k;
            } else {
                clen = n.bytes().zip(common[..clen].iter()).take_while(|(a, b)| a == *b).count();
            }
            count += 1;
            list.push_str(n);
            list.push_str(" ");
        };
        if FEATURE_ARG.contains(&cmd) {
            for f in FEATS {
                see(f.1);
            }
        } else if NSID_ARG.contains(&cmd) {
            for e in self.sub.ns.list().iter().filter(|e| e.on(self.cix)) {
                let mut b = [0u8; 10];
                let mut i = b.len();
                let mut v = e.nsid;
                loop {
                    i -= 1;
                    b[i] = b'0' + (v % 10) as u8;
                    v /= 10;
                    if v == 0 {
                        break;
                    }
                }
                see(core::str::from_utf8(&b[i..]).unwrap_or(""));
            }
        }
        (clen, count)
    }
}

// ---- the commands --------------------------------------------------------------------------------------------------------------------

impl Ssd {

    fn shell_buf(&self) -> Option<u64> {
        if let Some(a) = self.shell.buf.get() {
            return Some(a);
        }
        if self.host_alloc_left() < BUF_BYTES {
            return None;
        }
        let a = self.host_alloc(BUF_BYTES);
        self.shell.buf.set(Some(a));
        Some(a)
    }

    /// Size of namespace `nsid` in blocks (Identify Namespace).
    async fn ns_blocks(&self, nsid: u32) -> Option<u64> {
        let buf = self.admin_buf();
        self.host_fill(buf, 8, 0);
        let c = self.admin(AdminCmd::identify(0, nsid, buf)).await;
        if !c.status.is_success() {
            return None;
        }
        let b = self.host_copy_out(buf, 8);
        Some(u64::from_le_bytes(b[..8].try_into().ok()?))
    }

    /// `(nsid, lba, n)` from `a[0..3]`; n defaults to `dflt`.
    fn io_args(a: &[&str], dflt: Option<u64>) -> Option<(u32, u64, u64)> {
        let nsid = num(a.first()?)? as u32;
        let lba = num(a.get(1)?)?;
        let n = match a.get(2) {
            Some(s) => num(s)?,
            None => dflt?,
        };
        Some((nsid, lba, n))
    }

    // ---- inspection ----

    fn sh_regs(&self, o: &mut ShellOut) {
        let cap = self.reg_read64(0x00);
        let (vs, intms, cc, csts, aqa) = (self.reg_read32(0x08), self.reg_read32(0x0C), self.reg_read32(0x14), self.reg_read32(0x1C), self.reg_read32(0x24));
        w!(o, "CAP   {cap:#018x}  MQES {}  CQR {}  AMS {}  TO {} ms  DSTRD {}  NSSRS {}  CSS {:#x}  BPS {}  MPSMIN {}  MPSMAX {}\n", (cap & 0xFFFF) + 1, cap >> 16 & 1, cap >> 17 & 3, (cap >> 24 & 0xFF) * 500, cap >> 32 & 0xF, cap >> 36 & 1, cap >> 37 & 0xFF, cap >> 45 & 1, cap >> 48 & 0xF, cap >> 52 & 0xF);
        w!(o, "VS    {vs:#010x}  ({}.{}.{})\n", vs >> 16, vs >> 8 & 0xFF, vs & 0xFF);
        w!(o, "INTMS {intms:#010x}\n");
        w!(o, "CC    {cc:#010x}  EN {}  CSS {}  MPS {}  AMS {}  SHN {}  IOSQES {}  IOCQES {}\n", cc & 1, cc >> 4 & 7, cc >> 7 & 0xF, cc >> 11 & 7, cc >> 14 & 3, cc >> 16 & 0xF, cc >> 20 & 0xF);
        w!(o, "CSTS  {csts:#010x}  RDY {}  CFS {}  SHST {}  NSSRO {}  PP {}\n", csts & 1, csts >> 1 & 1, csts >> 2 & 3, csts >> 4 & 1, csts >> 5 & 1);
        w!(o, "AQA   {aqa:#010x}  ASQS {}  ACQS {}\n", (aqa & 0xFFF) + 1, (aqa >> 16 & 0xFFF) + 1);
        w!(o, "ASQ   {:#018x}  ACQ {:#018x}\n", self.reg_read64(0x28), self.reg_read64(0x30));
        w!(o, "controller resets {}  bad doorbell writes {}\n", self.regs.resets(), self.regs.bad_doorbells());
    }

    async fn sh_identify(&self, a: &[&str], o: &mut ShellOut) {
        let buf = self.admin_buf();
        self.host_fill(buf, 4096, 0);
        match a.first().copied() {
            // the command set specific controller structure (CNS 06h)
            Some("ctrl") if a.get(1).is_some() => {
                let Some(csi) = a.get(1).and_then(|s| csi_of(s)) else { return o.push_str("usage: identify ctrl [nvm|kv|zns|compute|slm]\n") };
                let c = self.admin(AdminCmd::identify_csi(CNS_NVM_CONTROLLER, 0, buf, csi)).await;
                if !c.status.is_success() {
                    return w!(o, "identify ctrl {}: {}\n", csi_name(csi), c.status);
                }
                let b = self.host_copy_out(buf, 4096);
                let u32_ = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
                w!(o, "{} command set, controller structure (CNS 06h)\n", csi_name(csi));
                match csi {
                    CSI_ZNS => w!(o, "ZASL {} (zone append size limit, 2^n units of the minimum page size; 0 = MDTS)  version {}\n", b[0], Ver(u32_(32))),
                    CSI_COMPUTE | CSI_SLM => w!(o, "version {}\n", Ver(u32_(0))),
                    _ => o.push_str("no fields: all zero\n"),
                }
            }
            Some("ctrl") => {
                let c = self.admin(AdminCmd::identify(1, 0, buf)).await;
                if !c.status.is_success() {
                    return w!(o, "identify: {}\n", c.status);
                }
                let b = self.host_copy_out(buf, 4096);
                let (u16_, u32_) = (|i: usize| u32::from(u16::from_le_bytes([b[i], b[i + 1]])), |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]));
                w!(o, "VID {:#06x}  SSVID {:#06x}  CNTLID {}  VER {}.{}.{}\n", u16_(0), u16_(2), u16_(78), b[82], b[81], b[80]);
                w!(o, "SN {}\nMN {}\nFR {}\n", ascii(&b[4..24]), ascii(&b[24..64]), ascii(&b[64..72]));
                w!(o, "RAB {}  IEEE {:02x}{:02x}{:02x}  CMIC {:#x}  MDTS {}  CTRATT {:#x}\n", b[72], b[75], b[74], b[73], b[76], b[77], u32_(96));
                w!(o, "OACS {:#06x}  ACL {}  AERL {}  FRMW {:#x}  LPA {:#x}  ELPE {}  NPSS {}\n", u16_(256), b[258], b[259], b[260], b[261], b[262], b[263]);
                w!(o, "SQES {:#x}  CQES {:#x}  MAXCMD {}  NN {}  ONCS {:#06x}  FUSES {:#x}  FNA {:#x}  VWC {:#x}\n", b[512], b[513], u16_(514), u32_(516), u16_(520), u16_(522), b[524], b[525]);
                w!(o, "AWUN {}  AWUPF {}  SGLS {:#x}\n", u16_(526), u16_(528), u32_(536));
            }
            Some("ns") => {
                let nsid = a.get(1).and_then(|s| num(s)).unwrap_or(1) as u32;
                self.sh_identify_ns(nsid, buf, o).await;
            }
            // the command set namespaces by name: the NSIDs they have
            Some(name @ ("kv" | "zns" | "compute" | "slm")) => {
                let nsid = match name {
                    "kv" => self.kv_nsid(),
                    "zns" => self.zns_nsid(),
                    "compute" => Some(NSID_COMPUTE),
                    _ => Some(NSID_SLM),
                };
                match nsid {
                    Some(n) => self.sh_identify_ns(n, buf, o).await,
                    None => w!(o, "no {name} namespace (`ns create` makes one)\n"),
                }
            }
            Some("list") => {
                let c = self.admin(AdminCmd::identify(2, 0, buf)).await;
                if !c.status.is_success() {
                    return w!(o, "identify list: {}\n", c.status);
                }
                let b = self.host_copy_out(buf, 4096);
                o.push_str("active namespaces:");
                for ch in b.chunks(4).take(1024) {
                    let n = u32::from_le_bytes([ch[0], ch[1], ch[2], ch[3]]);
                    if n == 0 {
                        break;
                    }
                    match self.ns_active_csi(n) {
                        Some(csi) => w!(o, " {n} ({})", csi_name(csi)),
                        None => w!(o, " {n}"),
                    }
                }
                o.push_str("\n");
            }
            _ => o.push_str("usage: identify ctrl [nvm|kv|zns|compute|slm] | ns [nsid] | kv | zns | compute | slm | list\n"),
        }
    }

    /// Identify one namespace whatever its command set: the NVM structure (CNS 00h) where it has one (NVM, zoned), then its
    /// command set's own structure (CNS 05h with its CSI), decoded.
    async fn sh_identify_ns(&self, nsid: u32, buf: u64, o: &mut ShellOut) {
        let Some(csi) = self.ns_active_csi(nsid) else {
            // not active here: let the controller say why (Invalid Namespace, or a zero filled inactive namespace)
            let c = self.admin(AdminCmd::identify(CNS_NAMESPACE, nsid, buf)).await;
            if !c.status.is_success() {
                return w!(o, "identify ns {nsid}: {}\n", c.status);
            }
            let note = if self.nvme.version >= NvmeVersion::V2_0 && self.regs.css() == 0 && self.ns_kind(nsid).is_some_and(|k| !k.has_lbas()) {
                " (CC.CSS enables the NVM command set only)"
            } else {
                ""
            };
            return w!(o, "namespace {nsid} is not active{note}\n");
        };
        w!(o, "namespace {nsid}: {} command set (CSI {csi:#04x})\n", csi_name(csi));
        if matches!(csi, CSI_NVM | CSI_ZNS) {
            let c = self.admin(AdminCmd::identify(CNS_NAMESPACE, nsid, buf)).await;
            if !c.status.is_success() {
                return w!(o, "identify ns {nsid}: {}\n", c.status);
            }
            let b = self.host_copy_out(buf, 4096);
            let u64_ = |i: usize| u64::from_le_bytes(b[i..i + 8].try_into().unwrap_or([0; 8]));
            w!(o, "NSZE {}  NCAP {}  NUSE {}\n", u64_(0), u64_(8), u64_(16));
            w!(o, "NSFEAT {:#x}  NLBAF {}  FLBAS {:#x}  MC {:#x}  DPC {:#x}  DPS {:#x}  NMIC {:#x}  RESCAP {:#x}\n", b[24], u32::from(b[25]) + 1, b[26], b[27], b[28], b[29], b[30], b[31]);
            for i in 0..=(b[25] as usize).min(15) {
                let o4 = 128 + 4 * i;
                if b[o4 + 2] != 0 {
                    w!(o, "LBAF{i}: MS {}  LBADS {} ({} bytes)  RP {}\n", u16::from_le_bytes([b[o4], b[o4 + 1]]), b[o4 + 2], 1u32 << b[o4 + 2], b[o4 + 3] & 3);
                }
            }
        }
        if csi == CSI_NVM {
            return;
        }
        self.host_fill(buf, 4096, 0);
        let c = self.admin(AdminCmd::identify_csi(CNS_NVM_NAMESPACE, nsid, buf, csi)).await;
        if !c.status.is_success() {
            return w!(o, "identify ns {nsid} ({}): {}\n", csi_name(csi), c.status);
        }
        let b = self.host_copy_out(buf, 4096);
        let u16_ = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
        let u32_ = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
        let u64_ = |i: usize| u64::from_le_bytes(b[i..i + 8].try_into().unwrap_or([0; 8]));
        w!(o, "{} namespace structure (CNS 05h):\n", csi_name(csi));
        match csi {
            CSI_KV => {
                w!(o, "NSZE {} bytes  NUSE {} bytes  NKVF {}  NOVG {} bytes\n", u64_(0), u64_(16), u32::from(b[25]) + 1, u32_(32));
                for i in 0..=(b[25] as usize).min(15) {
                    let f = 72 + 16 * i;
                    w!(o, "KVF{i}: max key {} bytes  max value {} bytes  max keys ", u16_(f), u32_(f + 4));
                    match u32_(f + 8) {
                        0 => o.push_str("not indicated"),
                        k => w!(o, "{k}"),
                    }
                    w!(o, "  RP {}\n", b[f + 3] & 3);
                }
            }
            CSI_ZNS => {
                w!(o, "ZOC {:#06x}  OZCS {:#06x}", u16_(0), u16_(2));
                for (name, v) in [("MAR", u32_(4)), ("MOR", u32_(8))] {
                    match v {
                        u32::MAX => w!(o, "  {name} no limit"),
                        v => w!(o, "  {name} {}", u64::from(v) + 1), // 0's based
                    }
                }
                o.push_str("\n");
                w!(o, "ZRWA: NUMZRWA {}  ZRWAS {} blocks  ZRWAFG {} blocks\n", u32_(28), u32_(32), u32_(36));
                w!(o, "LBAFE0: ZSZE {} blocks  ZDES {} bytes\n", u64_(2816), u32::from(b[2824]) * 64);
            }
            CSI_SLM => {
                w!(o, "NSZE {} bytes  NF {}  NOWG {} dwords\n", u64_(0), b[8], 1u64 << (u32_(9) & 63));
                w!(o, "memory copy: MCMCL {} bytes  MCMSSRL {} bytes  MCMSRC {} ranges\n", u64_(13), u32_(21), u32::from(b[25]) + 1);
                w!(o, "copy format 0: {}  data size 2^{} bytes\n", if b[527] & 0x80 != 0 { "valid" } else { "not valid" }, b[512]);
            }
            _ => {
                let maxpb = u64_(8);
                w!(o, "MAXACT {}  MAXMEMRS {}  MRSG {}  MAXMEMR {}\n", u16_(0), u16_(2), u16_(4), b[6]);
                match maxpb {
                    0 => o.push_str("MAXPB no limit"),
                    m => w!(o, "MAXPB {m} MiB"),
                }
                w!(o, "  LPG {}\n", b[16]);
            }
        }
    }

    async fn sh_getfeat(&self, a: &[&str], o: &mut ShellOut) {
        let Some(fid) = a.first().and_then(|s| fid_of(s)) else { return o.push_str("usage: features get <fid hex|name> [sel]   names: arbitration power-mgmt temp-threshold kato timestamp ...\n") };
        let sel = a.get(1).and_then(|s| num(s)).unwrap_or(0) as u8 & 7;
        let buf = self.admin_buf();
        self.host_fill(buf, 64, 0);
        let c = self.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(fid, sel) }).await;
        if !c.status.is_success() {
            return w!(o, "get feature {fid:#04x} ({}): {}\n", fid_name(fid), c.status);
        }
        w!(o, "feature {fid:#04x} ({})  value {:#010x} ({})\n", fid_name(fid), c.dw0, c.dw0);
        let d = self.host_copy_out(buf, 32);
        if d.iter().any(|&x| x != 0) {
            o.push_str("data:\n");
            hexdump(o, &d, 0);
        }
    }

    async fn sh_setfeat(&self, a: &[&str], o: &mut ShellOut) {
        let (Some(fid), Some(val)) = (a.first().and_then(|s| fid_of(s)), a.get(1).and_then(|s| num(s))) else { return o.push_str("usage: features set <fid hex|name> <value> [save]\n") };
        let save = a.get(2) == Some(&"save");
        let buf = self.admin_buf();
        let c = self.admin(AdminCmd { prp1: buf, ..AdminCmd::set_features(fid, val as u32, save) }).await;
        w!(o, "set feature {fid:#04x} ({}) = {val:#x}: {}  result {:#x}\n", fid_name(fid), c.status, c.dw0);
        // a saved value goes to NOR now rather than at the next flush
        if save && c.status.is_success() {
            self.sh_save(o).await;
        }
    }

    // ---- command log ----

    fn put_rec(o: &mut ShellOut, seq: u64, r: &CmdRec, now: u64) {
        let n = r.kind.name();
        let t = if matches!(r.res, Res::Pending) { r.t_submit } else { r.t_done };
        w!(o, "#{seq:<5} {:>10}us ", t / 1000);
        if r.kind.is_admin() {
            w!(o, "admin    c{:<5} {:<12} ns {:#x} cdw10 {:#x} cdw11 {:#x}", r.cid, n.as_str(), r.nsid, r.lba, r.n);
        } else {
            w!(o, "q{:<3} c{:<5} {:<12} ns {} lba {} n {}", r.qid, r.cid, n.as_str(), r.nsid, r.lba, r.n);
        }
        match r.res {
            Res::Io(s) => w!(o, "  {s}  {}us", (r.t_done - r.t_submit) / 1000),
            Res::Admin(s) => w!(o, "  {s}  {}us", (r.t_done - r.t_submit) / 1000),
            Res::Pending => w!(o, "  running {}us", now.saturating_sub(r.t_submit) / 1000),
        }
        // the phases reached, after submission (in us, one decimal)
        let mut first = true;
        for (name, &t) in PHASE_NAMES.iter().zip(&r.phases).filter(|(_, &t)| t != PHASE_NONE) {
            w!(o, "{}{name} +{}.{}", if first { "  [" } else { " " }, t / 1000, t % 1000 / 100);
            first = false;
        }
        o.push_str(if first { "\n" } else { "]\n" });
    }

    fn sh_cmds(&self, o: &mut ShellOut) {
        let now = now_ns();
        let mut k = 0;
        for r in self.shell.infl.borrow().iter().flatten() {
            k += 1;
            Self::put_rec(o, k, r, now);
        }
        w!(o, "{k} in flight (admin commands are logged when they complete)");
        if self.shell.infl_lost.get() > 0 {
            w!(o, "; {} not tracked (table full)", self.shell.infl_lost.get());
        }
        o.push_str("\n");
    }

    fn dump_ring<const N: usize>(&self, ring: &RefCell<Ring<N>>, n: usize, skip: usize, o: &mut ShellOut) {
        let r = ring.borrow();
        let mut shown = 0;
        for back in skip..skip + n {
            let Some((seq, rec)) = r.get(back) else { break };
            Self::put_rec(o, seq, &rec, 0);
            shown += 1;
        }
        w!(o, "{shown} of {} kept ({} seen), newest first\n", r.len(), r.total);
    }

    /// The last `n` completed commands, newest first (the `lastcmd` ring; empty without `cmdtrace` or with `trace record off`).
    #[cfg(feature = "host")]
    pub fn cmd_log(&self, n: usize) -> Vec<CmdRec> {
        let r = self.shell.last.borrow();
        (0..n).map_while(|b| r.get(b).map(|x| x.1)).collect()
    }

    fn sh_lastcmd(&self, a: &[&str], o: &mut ShellOut) {
        let n = a.first().and_then(|s| s.parse::<usize>().ok()).unwrap_or(8).min(self.shell.last.borrow().buf.len());
        self.dump_ring(&self.shell.last, n, 0, o);
    }

    fn sh_trace(&self, a: &[&str], o: &mut ShellOut) {
        let e = &self.shell;
        match a.first().copied() {
            Some("on") => {
                let mut f = Filter::default();
                for x in &a[1..] {
                    if *x == "err" {
                        f.errors_only = true;
                    } else if let Some(v) = x.strip_prefix("q=") {
                        f.qid = num(v).map(|v| v as u16);
                    } else if let Some(v) = x.strip_prefix("ns=") {
                        f.nsid = num(v).map(|v| v as u32);
                    } else if let Some(v) = x.strip_prefix("op=") {
                        let mut p = [0u8; 12];
                        for (d, s) in p.iter_mut().zip(v.bytes()) {
                            *d = s.to_ascii_lowercase();
                        }
                        f.op = Some(p);
                    } else {
                        return w!(o, "trace on: unknown filter {x}   (err q=<n> ns=<n> op=<name prefix>)\n");
                    }
                }
                e.filter.set(f);
                e.trace_on.set(true);
                o.push_str("tracing on");
                self.put_filter(&f, o);
            }
            Some("off") => {
                e.trace_on.set(false);
                o.push_str("tracing off (the ring is kept)\n");
            }
            Some("filter") => {
                w!(o, "tracing {}", if e.trace_on.get() { "on" } else { "off" });
                self.put_filter(&e.filter.get(), o);
            }
            Some("clear") => {
                e.trace.borrow_mut().clear();
                o.push_str("trace ring cleared\n");
            }
            Some("record") if cfg!(feature = "cmdtrace") => match a.get(1).copied() {
                Some("on") => {
                    e.record.set(true);
                    o.push_str("command records on\n");
                }
                Some("off") => {
                    // the hooks return at once; what is in flight is forgotten (its completion would find no record)
                    e.record.set(false);
                    e.infl.borrow_mut().fill(None);
                    o.push_str("command records off (cmds, lastcmd and trace stop; one flag test per command)\n");
                }
                None => w!(o, "command records {}\n", if e.record.get() { "on" } else { "off" }),
                Some(_) => o.push_str("usage: trace record [on|off]\n"),
            },
            _ if !cfg!(feature = "cmdtrace") => o.push_str("command tracing is compiled out (feature `cmdtrace`)\n"),
            Some("dump") => {
                let n = a.get(1).and_then(|s| s.parse::<usize>().ok()).unwrap_or(20).min(30);
                let skip = a.get(2).and_then(|s| s.parse::<usize>().ok()).unwrap_or(0);
                self.dump_ring(&e.trace, n, skip, o);
            }
            _ => o.push_str("usage: trace on [err] [op=x] [q=n] [ns=n] | off | filter | dump [n] [skip] | clear | record [on|off]\n"),
        }
    }

    fn put_filter(&self, f: &Filter, o: &mut ShellOut) {
        if f.errors_only {
            o.push_str("  errors only");
        }
        if let Some(q) = f.qid {
            w!(o, "  queue {q}");
        }
        if let Some(n) = f.nsid {
            w!(o, "  nsid {n}");
        }
        if let Some(p) = f.op {
            let l = p.iter().position(|&b| b == 0).unwrap_or(12);
            w!(o, "  op {}*", core::str::from_utf8(&p[..l]).unwrap_or("?"));
        }
        o.push_str("\n");
    }

    // ---- data path ----

    async fn sh_read(&self, a: &[&str], o: &mut ShellOut) {
        let (Some((nsid, lba, n)), Some(buf)) = (Self::io_args(a, Some(1)), self.shell_buf()) else { return o.push_str("usage: read <nsid> <lba> [n]\n") };
        if n == 0 || n > u64::from(BUF_BLOCKS) {
            return w!(o, "n must be 1..{BUF_BLOCKS}\n");
        }
        self.host_fill(buf, n as usize * PAGE_SIZE, 0xEE);
        let t = now_ns();
        let st = self.execute_ns(Op::Read, nsid, lba, n as u32, buf).await;
        self.shell.buf_len.set(n as usize * PAGE_SIZE);
        w!(o, "read ns {nsid} lba {lba} n {n}: {st}  {} us\n", (now_ns() - t) / 1000);
        if st == Status::Success {
            self.host_with(buf, 64, |s| hexdump(o, s, 0));
            o.push_str("(`hexdump <offset> <len>` shows more)\n");
        }
    }

    fn sh_hexdump(&self, a: &[&str], o: &mut ShellOut) {
        let (Some(buf), len) = (self.shell_buf(), self.shell.buf_len.get()) else { return };
        if len == 0 {
            return o.push_str("hexdump: nothing read yet\n");
        }
        let off = a.first().and_then(|s| num(s)).unwrap_or(0) as usize;
        let n = a.get(1).and_then(|s| num(s)).unwrap_or(128).min(512) as usize;
        if off >= len {
            return w!(o, "offset beyond the {len} bytes read\n");
        }
        let n = n.min(len - off);
        self.host_with(buf + off as u64, n, |s| hexdump(o, s, off));
    }

    /// A key given as text (up to 16 bytes) or as `0x` and hex digits; `None` when empty, longer than 16 bytes or malformed hex.
    #[cfg(all(feature = "kv", feature = "host"))]
    fn kv_key<'b>(s: &str, buf: &'b mut [u8; KV_MAX_KEY_LEN]) -> Option<&'b [u8]> {
        let n = match s.strip_prefix("0x") {
            Some(h) if !h.is_empty() && h.len() % 2 == 0 && h.len() / 2 <= crate::kv::KV_LIMITS.max_key_len => {
                for (d, c) in buf.iter_mut().zip(h.as_bytes().as_chunks::<2>().0.iter()) {
                    *d = u8::from_str_radix(core::str::from_utf8(c).ok()?, 16).ok()?;
                }
                h.len() / 2
            }
            Some(_) => return None,
            None if !s.is_empty() && s.len() <= crate::kv::KV_LIMITS.max_key_len => {
                buf[..s.len()].copy_from_slice(s.as_bytes());
                s.len()
            }
            None => return None,
        };
        Some(&buf[..n])
    }

    /// Print bytes as text when every one is printable ASCII, else as `0x` hex.
    #[cfg(all(feature = "kv", feature = "host"))]
    fn kv_show(o: &mut ShellOut, b: &[u8]) {
        match core::str::from_utf8(b) {
            Ok(t) if b.iter().all(|&x| (0x20..0x7F).contains(&x)) => o.push_str(t),
            _ => {
                o.push_str("0x");
                for x in b {
                    w!(o, "{x:02x}");
                }
            }
        }
    }

    /// Store the value already placed in the KV host buffer (`len` bytes).
    #[cfg(all(feature = "kv", feature = "host"))]
    async fn kv_put(&self, key: &[u8], len: usize, so: u32, o: &mut ShellOut) {
        match self.kv_command(Op::KvStore, crate::kv::kv_cdw(key, len as u32, so), self.kv_buf()).await {
            Ok(c) if c.status == Status::Success => w!(o, "stored {len} B\n"),
            Ok(c) => w!(o, "not stored: {}\n", c.status.to_nvme().text_in(StatusSet::Kv)),
            Err(e) => w!(o, "failed: {}\n", e.text_in(StatusSet::Kv)),
        }
    }

    /// Parse `off:len[,off:len...]` (numbers decimal or 0x hex) into SLM ranges.
    #[cfg(all(feature = "cs", feature = "host"))]
    fn cs_ranges(s: &str) -> Option<Vec<(u64, u32)>> {
        let mut v = Vec::new();
        for part in s.split(',') {
            let (off, len) = part.split_once(':')?;
            let (off, len) = (num(off)?, u32::try_from(num(len)?).ok()?);
            if len == 0 {
                return None;
            }
            v.push((off, len));
        }
        (!v.is_empty() && v.len() <= CP_MAX_RANGES).then_some(v)
    }

    /// Hex digits (optionally `0x`-prefixed) into bytes.
    #[cfg(all(feature = "cs", feature = "host"))]
    fn cs_hex(s: &str) -> Option<Vec<u8>> {
        let h = s.strip_prefix("0x").unwrap_or(s);
        if h.is_empty() || !h.len().is_multiple_of(2) || !h.bytes().all(|c| c.is_ascii_hexdigit()) {
            return None;
        }
        h.as_bytes().as_chunks::<2>().0.iter().map(|c| core::str::from_utf8(c).ok().and_then(|x| u8::from_str_radix(x, 16).ok())).collect()
    }

    /// A program given as a number or the name of a device-defined one (the registry, `src/cmdset/cs/device/`).
    #[cfg(all(feature = "cs", feature = "host"))]
    fn cs_prog(s: &str) -> Option<u16> {
        match crate::cs::device::index_of(s) {
            Some(i) => u16::try_from(i).ok(),
            None => num(s).and_then(|n| u16::try_from(n).ok()),
        }
    }

    /// Print `name: ok` or the difference; returns whether the check passed.
    #[cfg(all(feature = "cs", feature = "host"))]
    fn cs_check(o: &mut ShellOut, name: &str, got: Result<u64, NvmeStatus>, want: u64) -> bool {
        match got {
            Ok(v) if v == want => {
                w!(o, "  {name}: ok ({v:#x})\n");
                true
            }
            Ok(v) => {
                w!(o, "  {name}: FAIL got {v:#x}, expected {want:#x}\n");
                false
            }
            Err(e) => {
                w!(o, "  {name}: FAIL {}\n", e.text_in(StatusSet::Compute));
                false
            }
        }
    }

    /// `fabrics`: what an NVMe-oF host would see of this controller.
    #[cfg(feature = "tcp")]
    fn sh_fabrics(&self, a: &[&str], o: &mut ShellOut) {
        use crate::nvmetcp::FabricsConfig;
        if !a.is_empty() {
            let mut cfg = self.fabrics_config();
            match a {
                ["reset"] => cfg = FabricsConfig::default(),
                ["allow", "any"] => cfg.allow_any = true,
                ["allow", "add", nqn] if !nqn.is_empty() && nqn.len() < 224 => {
                    if !cfg.hosts.iter().any(|h| h == nqn) {
                        cfg.hosts.push((*nqn).into());
                    }
                    cfg.allow_any = false;
                }
                ["allow", "del", nqn] => cfg.hosts.retain(|h| h != nqn),
                ["allow", "list"] => {}
                ["digest", which @ ("header" | "data"), v @ ("on" | "off")] => {
                    if *which == "header" {
                        cfg.require_hdgst = *v == "on";
                    } else {
                        cfg.require_ddgst = *v == "on";
                    }
                }
                _ => return o.push_str("usage: fabrics [reset | allow any|list|add <hostnqn>|del <hostnqn> | digest header|data on|off]   (authentication: `crypto auth`)\n"),
            }
            self.set_fabrics_config(cfg.clone());
            w!(o, "policy: {}", if cfg.allow_any { "any host may connect" } else { "only the listed hosts may connect" });
            for h in &cfg.hosts {
                w!(o, "\n  allowed {h}");
            }
            w!(o, "\n  require header digest {}, data digest {}  (new connections only; not stored over a power cycle)\n", on_off(cfg.require_hdgst), on_off(cfg.require_ddgst));
            return;
        }
        w!(o, "subsystem NQN {}\ndiscovery NQN {}\n", crate::fabrics::SUBNQN, crate::discovery::DISCOVERY_NQN);
        match self.tcp_listener() {
            Some(((addr, svc), n)) => w!(o, "listener {addr}:{svc}  accepted {}  bytes in {}  out {}  closed {}\n", n[0], n[1], n[2], n[3]),
            None => o.push_str("no socket listener (connections come from inside this process)\n"),
        }
        w!(o, "transports: tcp{}\n", if cfg!(feature = "rdma") { ", rdma" } else { "" });
        match self.tcp_host() {
            Some((nqn, id)) => {
                w!(o, "association open: host {nqn}  host id ");
                for b in id {
                    w!(o, "{b:02x}");
                }
                o.push_str("\n");
            }
            None => o.push_str("no association open\n"),
        }
        let cfg = self.fabrics_config();
        w!(o, "policy: {}; require header digest {}, data digest {}; authentication {} ({} host secret(s))\n", if cfg.allow_any { "any host" } else { "listed hosts only" }, on_off(cfg.require_hdgst), on_off(cfg.require_ddgst), if cfg.require_auth { "required" } else { "per host" }, cfg.auth_secrets.len());
        let open = self.tcp_conns().iter().filter(|c| !c.closed).count();
        let t = self.tcp_stats();
        w!(o, "tcp: {open} open connection(s), {} commands, {} connects, {} PDUs in / {} out, {} R2T, {} termination(s), {} digest error(s), auth {} ok / {} failed\n", t.commands, t.connects, t.pdus_in, t.pdus_out, t.r2ts, t.term_reqs, t.digest_errors, t.auth_ok, t.auth_fail);
        w!(o, "in-capsule data up to {} B, bounce buffer {} B\n", crate::fabrics::MAX_INCAPSULE, crate::fabrics::BOUNCE_SIZE);
    }

    /// `crypto auth`: the DH-HMAC-CHAP secrets and policy of the fabrics (`a` is what follows `auth`).  Secrets are never printed.
    #[cfg(feature = "tcp")]
    fn sh_crypto_auth(&self, a: &[&str], o: &mut ShellOut) {
        let mut cfg = self.fabrics_config();
        match a {
            ["host", nqn, secret] if !nqn.is_empty() && nqn.len() < 224 && secret.len() >= 8 && secret.len() <= 64 => {
                cfg.auth_secrets.retain(|(h, _)| h != nqn);
                cfg.auth_secrets.push(((*nqn).into(), secret.as_bytes().to_vec()));
            }
            ["del", nqn] => cfg.auth_secrets.retain(|(h, _)| h != nqn),
            ["ctrl", "none"] => cfg.ctrl_secret = None,
            ["ctrl", secret] if secret.len() >= 8 && secret.len() <= 64 => cfg.ctrl_secret = Some(secret.as_bytes().to_vec()),
            ["require", v @ ("on" | "off")] => cfg.require_auth = *v == "on",
            [] => {}
            _ => return o.push_str("usage: crypto auth [host <hostnqn> <secret 8-64 chars> | del <hostnqn> | ctrl <secret>|none | require on|off]\n"),
        }
        self.set_fabrics_config(cfg.clone());
        w!(o, "authentication (DH-HMAC-CHAP, SHA-256, NULL group): required for all hosts {}, controller secret {}  (new connections only; not stored over a power cycle)\n", on_off(cfg.require_auth), if cfg.ctrl_secret.is_some() { "set" } else { "none" });
        for (h, _) in &cfg.auth_secrets {
            w!(o, "  host {h}: secret set\n");
        }
    }

    /// `tcp [conns|stats|close <id|all>|selftest confirm [hdgst] [ddgst]]`.
    #[cfg(all(feature = "tcp", feature = "host"))]
    async fn sh_tcp(&self, a: &[&str], o: &mut ShellOut) {
        match a {
            [] | ["conns"] => {
                let v = self.tcp_conns();
                let open = v.iter().filter(|c| !c.closed).count();
                w!(o, "{} connection(s), {open} open\n", v.len());
                for c in v.iter().filter(|c| !c.closed) {
                    w!(o, "  {:>3}: ", c.id);
                    match c.qid {
                        Some(0) if c.discovery => o.push_str("discovery"),
                        Some(0) => o.push_str("admin"),
                        Some(q) => w!(o, "io queue {q}"),
                        None => o.push_str("no Connect yet"),
                    }
                    if !c.ready {
                        o.push_str(", not initialized");
                    }
                    if c.hdgst {
                        o.push_str(", header digest");
                    }
                    if c.ddgst {
                        o.push_str(", data digest");
                    }
                    if c.pending > 0 {
                        w!(o, ", {} command(s) waiting for data", c.pending);
                    }
                    o.push_str("\n");
                }
                if let Some((nqn, _)) = self.tcp_host() {
                    w!(o, "host {nqn}\n");
                }
            }
            ["stats"] => {
                let t = self.tcp_stats();
                w!(o, "PDUs in {}  out {}   bytes in {}  out {}\ncommands {}  connects {}  R2T {}  termination requests {}  digest errors {}\n", t.pdus_in, t.pdus_out, t.bytes_in, t.bytes_out, t.commands, t.connects, t.r2ts, t.term_reqs, t.digest_errors);
            }
            ["close", which] => {
                let ids: Vec<u16> = if *which == "all" {
                    // I/O connections first, the admin connection (which ends the association) last
                    let mut v: Vec<_> = self.tcp_conns().into_iter().filter(|c| !c.closed).collect();
                    v.sort_by_key(|c| c.qid == Some(0));
                    v.into_iter().map(|c| c.id).collect()
                } else {
                    match num(which).and_then(|n| u16::try_from(n).ok()) {
                        Some(id) => alloc::vec![id],
                        None => return o.push_str("usage: tcp close <id|all>\n"),
                    }
                };
                let mut n = 0;
                for id in ids {
                    match self.tcp_close(id).await {
                        Ok(()) => n += 1,
                        Err(e) => w!(o, "  {id}: {e:?}\n"),
                    }
                }
                w!(o, "closed {n} connection(s)\n");
            }
            ["discover"] => self.tcp_discover(o).await,
            ["selftest", "confirm", rest @ ..] => {
                let dg = crate::nvmetcp::Digests { header: rest.contains(&"hdgst"), data: rest.contains(&"ddgst") };
                self.tcp_selftest(dg, o).await;
            }
            ["selftest", ..] => o.push_str("usage: tcp selftest confirm [hdgst] [ddgst]   (brings up an admin and an I/O connection, deletes I/O queue pair 1, rewrites LBA 0 and restores it)\n"),
            _ => o.push_str("usage: tcp [conns|stats|discover|close <id|all>|selftest confirm [hdgst] [ddgst]]\n"),
        }
    }

    /// Connect to the discovery controller over a loopback connection and read its log: `(entries as text)` or the step that failed.
    #[cfg(all(feature = "tcp", feature = "host"))]
    async fn tcp_discover_log(&self, dg: crate::nvmetcp::Digests) -> Result<Vec<(String, String, String)>, &'static str> {
        use crate::discovery::{DISCOVERY_NQN, DISC_ENTRY, LID_DISCOVERY};
        use crate::fabrics::{connect_data, sqe_admin, sqe_connect};
        let c = self.tcp_accept().ok_or("open a connection (every slot is in use)")?;
        let r = async {
            self.tcp_init(c, dg, 3).await.map_err(|_| "initialize connection")?;
            let d = connect_data([0x5E; 16], 0xFFFF, DISCOVERY_NQN, "nqn.2024-01.org.example:shell-discover");
            match self.tcp_exec(c, &sqe_connect(0, 0, 7, 0), &d, dg).await {
                Ok(r) if r.status == 0 => {}
                _ => return Err("connect to the discovery controller"),
            }
            let cdw10 = u32::from(LID_DISCOVERY) | (((2 * DISC_ENTRY / 4 - 1) as u32) << 16);
            let r = self.tcp_exec(c, &sqe_admin(OP_GET_LOG_PAGE, 1, 0, cdw10, 0, (2 * DISC_ENTRY) as u32, false), &[], dg).await.map_err(|_| "get log page")?;
            if r.status != 0 || r.data.len() < 2 * DISC_ENTRY {
                return Err("get log page");
            }
            let text = |b: &[u8]| String::from_utf8_lossy(&b[..b.iter().position(|&x| x == 0).unwrap_or(b.len())]).into_owned();
            let numrec = u64::from_le_bytes(crate::util::bytes::get_array(&r.data, 8));
            let e = &r.data[DISC_ENTRY..];
            Ok(if numrec >= 1 { alloc::vec![(text(&e[512..768]), text(&e[32..64]), text(&e[256..512]))] } else { Vec::new() })
        }
        .await;
        let _ = self.tcp_close(c).await;
        r
    }

    /// `tcp discover`: what `nvme discover` would list.
    #[cfg(all(feature = "tcp", feature = "host"))]
    async fn tcp_discover(&self, o: &mut ShellOut) {
        match self.tcp_discover_log(crate::nvmetcp::Digests::NONE).await {
            Ok(v) if v.is_empty() => o.push_str("discovery log: no entries\n"),
            Ok(v) => {
                w!(o, "discovery log: {} entry(ies)\n", v.len());
                for (addr, svc, nqn) in v {
                    w!(o, "  tcp {addr}:{svc}  {nqn}\n");
                }
            }
            Err(step) => w!(o, "discovery failed at: {step}\n"),
        }
    }

    /// The discovery part of `tcp selftest`.
    #[cfg(all(feature = "tcp", feature = "host"))]
    async fn tcp_discover_step(&self, dg: crate::nvmetcp::Digests, o: &mut ShellOut) -> bool {
        let good = matches!(self.tcp_discover_log(dg).await, Ok(v) if v.iter().any(|e| e.2 == crate::fabrics::SUBNQN));
        w!(o, "  discovery log lists the subsystem: {}\n", if good { "ok" } else { "FAIL" });
        good
    }

    /// A loopback NVMe/TCP session against this controller: handshake, admin Connect, Identify, I/O Connect, write / read back / restore LBA 0, close.
    #[cfg(all(feature = "tcp", feature = "host"))]
    async fn tcp_selftest(&self, dg: crate::nvmetcp::Digests, o: &mut ShellOut) {
        use crate::fabrics::{sqe_admin, sqe_nvm, SUBNQN};
        const HOST: &str = "nqn.2024-01.org.example:shell-selftest";
        fn step(o: &mut ShellOut, name: &str, good: bool) -> bool {
            w!(o, "  {name}: {}\n", if good { "ok" } else { "FAIL" });
            good
        }
        if self.tcp_host().is_some() {
            return o.push_str("a fabrics association is already open; `tcp close all` first\n");
        }
        w!(o, "tcp selftest (header digest {}, data digest {}):\n", if dg.header { "on" } else { "off" }, if dg.data { "on" } else { "off" });
        let Some(adm) = self.tcp_accept() else {
            return o.push_str("  FAIL open a connection: every slot is in use\n");
        };
        let mut io = None;
        let ok = 'run: {
            if !step(o, "initialize connection (admin)", self.tcp_init(adm, dg, 3).await.is_ok()) {
                break 'run false;
            }
            if !step(o, "connect admin queue", matches!(self.tcp_connect(adm, 0, 7, 0, HOST, dg).await, Ok(r) if r.status == 0)) {
                break 'run false;
            }
            // a fabrics host wants queue 1 for itself
            let _ = self.delete_io_queue_pair(1).await;
            let id = self.tcp_exec(adm, &sqe_admin(OP_IDENTIFY, 1, 0, 1, 0, 4096, false), &[], dg).await;
            if !step(o, "identify controller reports the subsystem NQN", matches!(&id, Ok(r) if r.status == 0 && r.data.get(768..768 + SUBNQN.len()) == Some(SUBNQN.as_bytes()))) {
                break 'run false;
            }
            let Some(c) = self.tcp_accept() else {
                step(o, "open the I/O connection", false);
                break 'run false;
            };
            io = Some(c);
            if !step(o, "initialize connection (I/O)", self.tcp_init(c, dg, 3).await.is_ok()) {
                break 'run false;
            }
            if !step(o, "connect I/O queue 1", matches!(self.tcp_connect(c, 1, 15, 0, HOST, dg).await, Ok(r) if r.status == 0)) {
                break 'run false;
            }
            let rd = |cid: u16| sqe_nvm(0x02, cid, NSID, 0, 0, PAGE_SIZE as u32, false);
            let orig = match self.tcp_exec(c, &rd(10), &[], dg).await {
                Ok(r) if r.status == 0 && r.data.len() == PAGE_SIZE => r.data,
                _ => {
                    step(o, "read LBA 0", false);
                    break 'run false;
                }
            };
            let pat: Vec<u8> = (0..PAGE_SIZE).map(|i| (i as u8).wrapping_mul(7).wrapping_add(0x5A)).collect();
            let wr = |cid: u16| sqe_nvm(0x01, cid, NSID, 0, 0, PAGE_SIZE as u32, false);
            let wrote = matches!(self.tcp_exec(c, &wr(11), &pat, dg).await, Ok(r) if r.status == 0);
            let back = matches!(self.tcp_exec(c, &rd(12), &[], dg).await, Ok(r) if r.status == 0 && r.data == pat);
            let restored = matches!(self.tcp_exec(c, &wr(13), &orig, dg).await, Ok(r) if r.status == 0);
            step(o, "write LBA 0 and read it back (R2T path)", wrote && back) & step(o, "restore LBA 0", restored)
        };
        if let Some(c) = io {
            let _ = self.tcp_close(c).await;
        }
        let _ = self.tcp_close(adm).await;
        let ok = ok & self.tcp_discover_step(dg, o).await;
        o.push_str(if ok { "tcp selftest passed (I/O queue pair 1 was deleted; the connections are closed)\n" } else { "tcp selftest FAILED\n" });
    }

    /// `slm read|write|fill|copy ...`: Memory Read / Write / Fill / Copy commands on the local memory namespace.
    #[cfg(all(feature = "cs", feature = "host"))]
    async fn sh_slm_cmd(&self, a: &[&str], o: &mut ShellOut) {
        const SLM_USAGE: &str = "usage: slm [stats]                   backend, size, counters\n       slm write <off> <hex>            write bytes to local memory\n       slm read <off> <len>             hexdump (len <= 256)\n       slm fill <off> <len>             zero the range       \n       slm copy <dst> <off:len>[,..]    gather ranges to dst\n       slm bench read|write|fill|copy <bytes> <secs 1..60> [confirm]   one command at a time across the memory; all but read need confirm\nnumbers: decimal or 0x hex; offsets and lengths are dword multiples\n";
        fn fail(o: &mut ShellOut, e: NvmeStatus) {
            w!(o, "failed: {}\n", e.text_in(StatusSet::Compute));
        }
        match a {
            ["write", off, hex] => match (num(off), Self::cs_hex(hex)) {
                (Some(off), Some(d)) => match self.slm_write(off, &d).await {
                    Ok(()) => w!(o, "wrote {} B at {off:#x}\n", d.len()),
                    Err(e) => fail(o, e),
                },
                _ => o.push_str(SLM_USAGE),
            },
            ["read", off, len] => match (num(off), num(len)) {
                (Some(off), Some(len)) if (1..=256).contains(&len) => match self.slm_read(off, len as usize).await {
                    Ok(d) => hexdump(o, &d, off as usize),
                    Err(e) => fail(o, e),
                },
                _ => o.push_str("len must be 1..256\n"),
            },
            ["fill", off, len] => match (num(off), num(len)) {
                (Some(off), Some(len)) => match self.slm_fill(off, len as usize).await {
                    Ok(()) => w!(o, "zeroed {len} B at {off:#x}\n"),
                    Err(e) => fail(o, e),
                },
                _ => o.push_str(SLM_USAGE),
            },
            ["copy", dst, src] => match (num(dst), Self::cs_ranges(src)) {
                (Some(dst), Some(r)) => match self.slm_copy_enabled(dst, &r).await {
                    Ok(()) => w!(o, "copied {} B to {dst:#x}\n", r.iter().map(|x| u64::from(x.1)).sum::<u64>()),
                    Err(e) => fail(o, e),
                },
                _ => o.push_str(SLM_USAGE),
            },
            [] | ["stats"] => self.sh_slm_stats(o),
            ["bench", rest @ ..] => self.sh_slm_bench(rest, o).await,
            _ => o.push_str(SLM_USAGE),
        }
    }

    /// `slm bench <read|write|fill|copy> <bytes> <secs> [confirm]`: Memory Read / Write / Fill / Copy commands of `bytes` each, one at a
    /// time (queue depth 1), walking through the local memory (a copy moves the lower half into the upper), for `secs` seconds of wall
    /// time on the host (virtual time on the simulator) or 200,000 commands.  Prints commands per second, MB/s and the latency spread.
    #[cfg(all(feature = "cs", feature = "host"))]
    async fn sh_slm_bench(&self, a: &[&str], o: &mut ShellOut) {
        let usage = "usage: slm bench read|write|fill|copy <bytes 4..65536, a dword multiple> <secs 1..60> [confirm]   (write, fill and copy change the memory: confirm)\n";
        let (Some(&kind), Some(len), Some(secs)) = (a.first(), a.get(1).and_then(|s| num(s)).filter(|n| (4..=65536).contains(n) && n % 4 == 0), a.get(2).and_then(|s| num(s)).filter(|s| (1..=60).contains(s))) else {
            return o.push_str(usage);
        };
        if !matches!(kind, "read" | "write" | "fill" | "copy") || kind != "read" && a.get(3) != Some(&"confirm") {
            return o.push_str(usage);
        }
        let size = self.slm_size();
        // a copy reads the lower half and writes the upper one: the two never overlap
        let span = if kind == "copy" { size / 2 } else { size };
        if len > span {
            return w!(o, "slm bench: {len} B does not fit the local memory ({size} B{})\n", if kind == "copy" { ", half of it for a copy" } else { "" });
        }
        let data = alloc::vec![0xA5u8; len as usize];
        #[cfg(feature = "hbs")]
        if kind == "copy" {
            if let Err(e) = self.slm_enable_copy_formats().await {
                return w!(o, "slm bench: enabling the copy formats failed: {e:?}\n");
            }
        }
        let (t0, mut off) = (bench_ns(), 0u64);
        let (mut ops, mut errs) = (0u64, 0u64);
        let mut first_err = None;
        let mut lat = LatHist::new();
        while bench_ns() < t0 + secs * 1_000_000_000 && ops < 200_000 {
            if off + len > span {
                off = 0;
            }
            let ts = bench_ns();
            let r = match kind {
                "read" => self.slm_read(off, len as usize).await.map(drop),
                "write" => self.slm_write(off, &data).await,
                "fill" => self.slm_fill(off, len as usize).await,
                _ => self.slm_copy(span + off, &[(off, len as u32)]).await,
            };
            lat.add(bench_ns() - ts);
            if let Err(e) = r {
                errs += 1;
                first_err.get_or_insert(e);
            }
            ops += 1;
            off += len;
        }
        let el = (bench_ns() - t0).max(1);
        w!(o, "slm {kind} {len} B (backend {}): {ops} commands in {} ms  {errs} errors", self.slm_backend(), el / 1_000_000);
        if let Some(e) = first_err {
            w!(o, " (first: {})", e.text_in(StatusSet::Compute));
        }
        // in u128: commands x bytes x 1e9 comes within a factor of 1.4 of u64::MAX at today's limits
        let mbps = u64::try_from(u128::from(ops) * u128::from(len) * 1_000_000_000 / u128::from(el) / 1024).unwrap_or(u64::MAX);
        w!(o, "\n{} commands/s  {} MB/s  ", ops * 1_000_000_000 / el, kib(mbps));
        lat.line(o);
    }

    /// `compute <queue|set|prog|run|selftest> ...`: exercise the compute namespace (NSID 2); the local memory (NSID 3) is the top-level `slm`.
    #[cfg(all(feature = "cs", feature = "host"))]
    async fn sh_compute_cmd(&self, a: &[&str], o: &mut ShellOut) {
        use crate::cs::compute::*;
        const USAGE: &str = "usage: compute                          programs, range sets, counters\n       compute queue                    parked Execute commands\n       compute set new <off:len>[,..]   create a range set, prints its id\n       compute set del <id>\n       compute set list\n       compute run <prog> <off:len>[,..]|set:<id> [p1] [p2]   prog: number, crc32, count, fill, sum32\n       compute prog list                program list log page\n       compute prog activate|deactivate <n|all>\n       compute prog unload <n>\n       compute prog load <n> sumbytes   built-in eBPF sample (sum of all bytes)\n       compute prog load <n> ebpf <hex>|slm:<off>:<len>   raw eBPF program image, on the line or staged in local memory\n       compute prog load <n> wasm <hex>|slm:<off>:<len>   WebAssembly module (feature cs-wasm; examples/csd-wasm)\n       compute selftest                 run the device programs and compare with host results\nnumbers: decimal or 0x hex\n";
        if self.nvme.version < NvmeVersion::V2_0 {
            return o.push_str("not available before NVMe 2.0\n");
        }
        fn fail(o: &mut ShellOut, e: NvmeStatus) {
            w!(o, "failed: {}\n", e.text_in(StatusSet::Compute));
        }
        match a {
            ["set", "new", r] => match Self::cs_ranges(r) {
                Some(r) => match self.cp_create_range_set(&r).await {
                    Ok(id) => w!(o, "range set {id} created\n"),
                    Err(e) => fail(o, e),
                },
                None => o.push_str(USAGE),
            },
            ["set", "del", id] => match num(id).and_then(|n| u16::try_from(n).ok()) {
                Some(id) => match self.cp_delete_range_set(id).await {
                    Ok(()) => w!(o, "range set {id} deleted\n"),
                    Err(e) => fail(o, e),
                },
                None => o.push_str(USAGE),
            },
            ["set", "list"] => match self.cp_range_set_list(false).await {
                Ok(v) => {
                    // the list holds an empty placeholder for RSID 0
                    let v: Vec<_> = v.into_iter().filter(|(_, r)| !r.is_empty()).collect();
                    w!(o, "{} range set(s)\n", v.len());
                    for (id, ranges) in &v {
                        w!(o, "  {id}:");
                        for r in ranges {
                            w!(o, " {:#x}:{}", r.sb, r.len);
                        }
                        o.push_str("\n");
                    }
                }
                Err(e) => fail(o, e),
            },
            ["run", prog, sel, rest @ ..] if rest.len() <= 2 => {
                let p1 = rest.first().map_or(Some(0), |v| num(v));
                let p2 = rest.get(1).map_or(Some(0), |v| num(v));
                let (Some(pind), Some(p1), Some(p2)) = (Self::cs_prog(prog), p1, p2) else { return o.push_str(USAGE) };
                let ranges;
                let sel = match sel.strip_prefix("set:") {
                    Some(id) => match num(id).and_then(|n| u16::try_from(n).ok()) {
                        Some(id) => RangeSel::Set(id),
                        None => return o.push_str(USAGE),
                    },
                    None => match Self::cs_ranges(sel) {
                        Some(r) => {
                            ranges = r;
                            RangeSel::Ranges(&ranges)
                        }
                        None => return o.push_str(USAGE),
                    },
                };
                match self.cp_execute(pind, sel, &[], p1, p2).await {
                    Ok(v) => w!(o, "program {pind} returned {v} ({v:#x})\n"),
                    Err(e) => fail(o, e),
                }
            }
            ["prog", "list"] => match self.cp_program_list().await {
                Ok(v) => {
                    for p in v.iter().filter(|p| p.peocc != PEOCC_EMPTY) {
                        w!(o, "  {}: {}, {}\n", p.pind, if p.peocc == PEOCC_DEVICE { "device-defined" } else { "downloadable" }, if p.act { "active" } else { "inactive" });
                    }
                }
                Err(e) => fail(o, e),
            },
            ["prog", op @ ("activate" | "deactivate"), n] => {
                let pind = if *n == "all" { Some(0xFFFF) } else { num(n).and_then(|v| u16::try_from(v).ok()) };
                let Some(pind) = pind else { return o.push_str(USAGE) };
                let r = if *op == "activate" { self.cp_activate(pind).await } else { self.cp_deactivate(pind).await };
                match r {
                    Ok(()) => w!(o, "{op}d {n}\n"),
                    Err(e) => fail(o, e),
                }
            }
            ["prog", "unload", n] => match num(n).and_then(|v| u16::try_from(v).ok()) {
                Some(pind) => match self.cp_unload_program(pind).await {
                    Ok(()) => w!(o, "unloaded {pind}\n"),
                    Err(e) => fail(o, e),
                },
                None => o.push_str(USAGE),
            },
            #[cfg(any(feature = "cs-ebpf", feature = "cs-wasm"))]
            ["prog", "load", n, kind, rest @ ..] => {
                let Some(pind) = num(n).and_then(|v| u16::try_from(v).ok()) else { return o.push_str(USAGE) };
                // the image: hex on the line, or `slm:<off>:<len>`, read from the local memory (a command line is SHELL_LINE_MAX bytes:
                // a real image is staged there with `slm write`s first)
                enum ImageErr {
                    Usage(&'static str),
                    Status(NvmeStatus),
                }
                let image_of = async |h: &str| -> Result<alloc::vec::Vec<u8>, ImageErr> {
                    let Some(at) = h.strip_prefix("slm:") else { return Self::cs_hex(h).ok_or(ImageErr::Usage("hex: an even number of hex digits\n")) };
                    let Some((Some(off), Some(len))) = at.split_once(':').map(|(a, b)| (num(a), num(b))) else { return Err(ImageErr::Usage("slm:<off>:<len>\n")) };
                    // bounded before any arithmetic: a typed length must neither overflow the rounding below nor truncate on a 32 bit board
                    let Some(len) = usize::try_from(len).ok().filter(|&l| l <= crate::config::SLM_MAX_XFER) else {
                        return Err(ImageErr::Usage("slm: <len> is at most the local memory transfer limit\n"));
                    };
                    // Memory Read moves whole dwords: read up to the next one, keep `len`
                    let mut b = self.slm_read(off, len.next_multiple_of(4)).await.map_err(ImageErr::Status)?;
                    b.truncate(len);
                    Ok(b)
                };
                // typed: without cs-ebpf and cs-wasm every arm returns, and nothing else names the type
                let (ptype, image): (u8, alloc::vec::Vec<u8>) = match (*kind, rest) {
                    #[cfg(feature = "cs-ebpf")]
                    ("sumbytes", []) => (PTYPE_EBPF, crate::ebpf::asm::encode(&crate::ebpf::asm::sum_bytes())),
                    #[cfg(feature = "cs-ebpf")]
                    ("ebpf", [h]) => match image_of(h).await {
                        Ok(b) => (PTYPE_EBPF, b),
                        Err(ImageErr::Usage(m)) => return o.push_str(m),
                        Err(ImageErr::Status(e)) => return fail(o, e),
                    },
                    // padded to a multiple of 4 bytes, as Load Program wants (docs/WASM.md)
                    #[cfg(feature = "cs-wasm")]
                    ("wasm", [h]) => match image_of(h).await {
                        Ok(b) => (PTYPE_WASM, crate::wasm::pad_image(&b)),
                        Err(ImageErr::Usage(m)) => return o.push_str(m),
                        Err(ImageErr::Status(e)) => return fail(o, e),
                    },
                    _ => return o.push_str(USAGE),
                };
                match self.cp_load_program(pind, ptype, None, &image).await {
                    Ok(()) => w!(o, "loaded {} B as program {pind} (inactive; `compute prog activate {pind}`)\n", image.len()),
                    Err(e) => fail(o, e),
                }
            }
            ["selftest"] => self.cs_selftest(o).await,
            _ => o.push_str(USAGE),
        }
    }

    /// Fill local memory with a known pattern, run each device program (and the eBPF sample when built) and compare with host results.
    #[cfg(all(feature = "cs", feature = "host"))]
    async fn cs_selftest(&self, o: &mut ShellOut) {
        use crate::cs::compute::*;
        const LEN: usize = 256;
        let data: Vec<u8> = (0..LEN).map(|i| i as u8).collect();
        if let Err(e) = self.slm_write(0, &data).await {
            return w!(o, "failed to write local memory: {}\n", e.text_in(StatusSet::Compute));
        }
        let sel = [(0u64, LEN as u32)];
        // device-defined programs must be active to run; activate the ones that are not and put them back afterwards
        let was: Vec<u16> = match self.cp_program_list().await {
            Ok(l) => l.iter().filter(|p| (p.pind as usize) < CP_DEVICE_PROGRAMS && p.act).map(|p| p.pind).collect(),
            Err(e) => return w!(o, "failed to read the program list: {}\n", e.text_in(StatusSet::Compute)),
        };
        let mut raised = Vec::new();
        for pind in (0..CP_DEVICE_PROGRAMS as u16).filter(|p| !was.contains(p)) {
            if self.cp_activate(pind).await.is_ok() {
                raised.push(pind);
            }
        }
        let mut crc = !0u32;
        for &b in &data {
            crc ^= u32::from(b);
            for _ in 0..8 {
                crc = if crc & 1 != 0 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
            }
        }
        let sum32: u64 = data.as_chunks::<4>().0.iter().fold(0u64, |s, w| s.wrapping_add(u64::from(u32::from_le_bytes([w[0], w[1], w[2], w[3]]))));
        let mut ok = true;
        o.push_str("selftest (256 B incrementing pattern in local memory):\n");
        ok &= Self::cs_check(o, "crc32", self.cp_execute(DP_CRC32 as u16, RangeSel::Ranges(&sel), &[], 0, 0).await, u64::from(!crc));
        ok &= Self::cs_check(o, "count 7", self.cp_execute(DP_COUNT_BYTE as u16, RangeSel::Ranges(&sel), &[], 7, 0).await, 1);
        ok &= Self::cs_check(o, "sum32", self.cp_execute(DP_SUM32 as u16, RangeSel::Ranges(&sel), &[], 0, 0).await, sum32);
        let fsel = [(LEN as u64, 64u32)];
        ok &= Self::cs_check(o, "fill 0xAA", self.cp_execute(DP_FILL as u16, RangeSel::Ranges(&fsel), &[], 0xAA, 0).await, 64);
        match self.slm_read(LEN as u64, 64).await {
            Ok(d) if d.iter().all(|&b| b == 0xAA) => o.push_str("  fill readback: ok\n"),
            _ => {
                o.push_str("  fill readback: FAIL\n");
                ok = false;
            }
        }
        // the active-program limit is shared with the sample below
        for pind in raised {
            let _ = self.cp_deactivate(pind).await;
        }
        #[cfg(feature = "cs-ebpf")]
        {
            let free = self.cp_program_list().await.ok().and_then(|l| l.iter().find(|p| p.pind as usize >= CP_DEVICE_PROGRAMS && p.peocc == PEOCC_EMPTY).map(|p| p.pind));
            match free {
                Some(pind) => {
                    let img = crate::ebpf::asm::encode(&crate::ebpf::asm::sum_bytes());
                    let r = match self.cp_load_program(pind, PTYPE_EBPF, None, &img).await {
                        Ok(()) => match self.cp_activate(pind).await {
                            Ok(()) => self.cp_execute(pind, RangeSel::Ranges(&sel), &[], 0, 0).await,
                            Err(e) => Err(e),
                        },
                        Err(e) => Err(e),
                    };
                    ok &= Self::cs_check(o, "ebpf sumbytes", r, data.iter().map(|&b| u64::from(b)).sum());
                    let _ = self.cp_deactivate(pind).await;
                    let _ = self.cp_unload_program(pind).await;
                }
                None => o.push_str("  ebpf sumbytes: skipped (no free program slot)\n"),
            }
        }
        o.push_str(if ok { "selftest passed\n" } else { "selftest FAILED\n" });
    }

    /// `kv <put|putx|putp|get|del|exists|list|clear|fill|bench> ...`: the key-value namespace.  Without arguments `kv` prints the counters.
    #[cfg(all(feature = "kv", feature = "host"))]
    async fn sh_kv_cmd(&self, a: &[&str], o: &mut ShellOut) {
        use crate::kv::{SO_ONLY_IF_EXISTS, SO_ONLY_IF_NEW};
        const USAGE: &str = "usage: kv                              counters\n       kv put [-n|-e] <key> <text...>   store text (-n only if new, -e only if it exists)\n       kv putx [-n|-e] <key> <hex>      store bytes given in hex\n       kv putp <key> <byte|inc|rand> <len>  store a patterned value of len bytes\n       kv get <key>                     show a value\n       kv del <key>                     delete a key\n       kv exists <key>\n       kv list [-k] [prefix] [from <n>] keys and values (first 16 B) in order, -k keys only; from <n> pages\n       kv fill <n> [len]                keys k0000.. with an incrementing pattern\n       kv clear confirm                 delete every key\n       kv use <nsid>                    the key-value namespace these commands address\n       kv bench put|get|mix <secs> [len] [keys] [confirm]  timed Store / Retrieve of keys kvb00000.. (len 64, 256 keys;\n                                        mix: 70% get; put and mix change the store and need confirm)\nkey: up to 16 bytes of text, or 0x and hex digits\n";
        let mut kb = [0u8; KV_MAX_KEY_LEN];
        let (sub, mut rest) = (a[0], &a[1..]);
        let mut so = 0u32;
        if matches!(sub, "put" | "putx") {
            match rest.first().copied() {
                Some("-n") => (so, rest) = (SO_ONLY_IF_NEW, &rest[1..]),
                Some("-e") => (so, rest) = (SO_ONLY_IF_EXISTS, &rest[1..]),
                _ => {}
            }
        }
        match (sub, rest) {
            ("use", [n]) => match num(n).map(|n| n as u32).filter(|&n| self.kv_ns_of(n).is_some()) {
                Some(n) => {
                    self.kv_select(Some(n));
                    w!(o, "kv commands address namespace {n}\n");
                }
                None => w!(o, "{n} is no key-value namespace\n"),
            },
            ("put", [k, text @ ..]) if !text.is_empty() => {
                let Some(key) = Self::kv_key(k, &mut kb) else { return w!(o, "bad key (1..{} bytes)\n", crate::kv::KV_LIMITS.max_key_len) };
                // the words rejoined with single spaces
                let len = text.iter().map(|t| t.len()).sum::<usize>() + text.len() - 1;
                self.host_with(self.kv_buf(), len, |s| {
                    let mut at = 0usize;
                    for (i, t) in text.iter().enumerate() {
                        if i > 0 {
                            s[at] = b' ';
                            at += 1;
                        }
                        s[at..at + t.len()].copy_from_slice(t.as_bytes());
                        at += t.len();
                    }
                });
                self.kv_put(key, len, so, o).await;
            }
            ("putx", [k, hex]) => {
                let Some(key) = Self::kv_key(k, &mut kb) else { return w!(o, "bad key (1..{} bytes)\n", crate::kv::KV_LIMITS.max_key_len) };
                let h = hex.strip_prefix("0x").unwrap_or(hex);
                if h.is_empty() || h.len() % 2 != 0 || h.len() / 2 > crate::kv::KV_LIMITS.max_value_len || !h.bytes().all(|c| c.is_ascii_hexdigit()) {
                    return o.push_str("hex: an even number of hex digits\n");
                }
                self.host_with(self.kv_buf(), h.len() / 2, |s| {
                    for (d, c) in s.iter_mut().zip(h.as_bytes().as_chunks::<2>().0.iter()) {
                        *d = core::str::from_utf8(c).ok().and_then(|x| u8::from_str_radix(x, 16).ok()).unwrap_or(0); // digits were checked above
                    }
                });
                self.kv_put(key, h.len() / 2, so, o).await;
            }
            ("putp", [k, pat, len]) => {
                let (Some(key), Some(p), Some(len)) = (Self::kv_key(k, &mut kb), pattern(pat), num(len)) else { return o.push_str(USAGE) };
                if len == 0 || len as usize > crate::kv::KV_LIMITS.max_value_len {
                    return w!(o, "len must be 1..{}\n", crate::kv::KV_LIMITS.max_value_len);
                }
                let mut rng = crate::crypto::rng::SimRng::new(now_ns());
                self.host_with(self.kv_buf(), len as usize, |s| fill_pat(s, p, &mut rng));
                self.kv_put(key, len as usize, 0, o).await;
            }
            ("get", [k]) => {
                let Some(key) = Self::kv_key(k, &mut kb) else { return w!(o, "bad key (1..{} bytes)\n", crate::kv::KV_LIMITS.max_key_len) };
                match self.kv_retrieve_buf(key, KV_MAX_VALUE).await {
                    Ok((v, size)) => {
                        w!(o, "{size} B: ");
                        let shown = &v[..v.len().min(128)];
                        if shown.iter().all(|&x| (0x20..0x7F).contains(&x)) {
                            Self::kv_show(o, shown);
                            o.push_str("\n");
                        } else {
                            o.push_str("\n");
                            hexdump(o, shown, 0);
                        }
                        if v.len() > shown.len() {
                            w!(o, "... {} more bytes\n", v.len() - shown.len());
                        }
                    }
                    Err(e) => w!(o, "{}\n", e.text_in(StatusSet::Kv)),
                }
            }
            ("del", [k]) => {
                let Some(key) = Self::kv_key(k, &mut kb) else { return w!(o, "bad key (1..{} bytes)\n", crate::kv::KV_LIMITS.max_key_len) };
                match self.kv_delete(key).await {
                    Ok(()) => o.push_str("deleted\n"),
                    Err(e) => w!(o, "{}\n", e.text_in(StatusSet::Kv)),
                }
            }
            ("exists", [k]) => {
                let Some(key) = Self::kv_key(k, &mut kb) else { return w!(o, "bad key (1..{} bytes)\n", crate::kv::KV_LIMITS.max_key_len) };
                match self.kv_exist(key).await {
                    Ok(y) => w!(o, "{}\n", if y { "yes" } else { "no" }),
                    Err(e) => w!(o, "{}\n", e.text_in(StatusSet::Kv)),
                }
            }
            ("list", _) => {
                // kv list [-k] [prefix] [from <n>]: keys with their values unless -k (-v, the old switch for values, is accepted)
                const PREVIEW: usize = 16;
                const PAGE: usize = 40;
                let (mut verbose, mut prefix, mut from) = (true, &[][..], 0usize);
                let mut it = rest.iter();
                while let Some(&t) = it.next() {
                    match t {
                        "-v" => verbose = true,
                        "-k" => verbose = false,
                        "from" => match it.next().and_then(|s| num(s)) {
                            Some(v) => from = v as usize,
                            None => return o.push_str(USAGE),
                        },
                        _ if prefix.is_empty() => prefix = t.as_bytes(),
                        _ => return o.push_str(USAGE),
                    }
                }
                let keys = match self.kv_list_all(512).await {
                    Ok(k) => k,
                    Err(e) => return w!(o, "{}\n", e.text_in(StatusSet::Kv)),
                };
                let total = keys.iter().filter(|k| k.starts_with(prefix)).count();
                let mut next = from;
                for k in keys.iter().filter(|k| k.starts_with(prefix)).skip(from).take(PAGE) {
                    // a value line is at most about 100 bytes: stop before the output buffer fills
                    if o.len() + 120 > SHELL_OUT_MAX {
                        break;
                    }
                    o.push_str("  ");
                    Self::kv_show(o, k);
                    if verbose {
                        match self.kv_retrieve_buf(k, PREVIEW).await {
                            Ok((v, size)) => {
                                w!(o, "  ({size} B) ");
                                Self::kv_show(o, &v);
                                if size as usize > v.len() {
                                    o.push_str("...");
                                }
                            }
                            Err(e) if e == NvmeStatus::KV_KEY_DOES_NOT_EXIST => o.push_str("  (deleted since the listing)"),
                            Err(e) => w!(o, "  {}", e.text_in(StatusSet::Kv)),
                        }
                    }
                    o.push_str("\n");
                    next += 1;
                }
                if next < total {
                    w!(o, "  ... {} more (kv list{} from {next})\n", total - next, if verbose { "" } else { " -k" });
                }
                if from > 0 {
                    w!(o, "{total} key(s) matching, shown from #{from} (positions move if keys change between calls)\n");
                } else {
                    w!(o, "{total} key(s)\n");
                }
            }
            ("fill", [n] | [n, _]) => {
                let (Some(n), len) = (num(n), rest.get(1).and_then(|s| num(s)).unwrap_or(64)) else { return o.push_str(USAGE) };
                let lim = crate::kv::KV_LIMITS;
                let max_n = lim.max_keys.map_or(10_000, |m| m.get() as u64);
                if n == 0 || n > max_n || len == 0 || len as usize > lim.max_value_len {
                    return w!(o, "n 1..{max_n}, len 1..{}\n", lim.max_value_len);
                }
                self.host_with(self.kv_buf(), len as usize, |s| s.iter_mut().enumerate().for_each(|(i, x)| *x = i as u8));
                let mut ok = 0u64;
                for i in 0..n {
                    let mut name = *b"k0000";
                    number_into(&mut name, 1, i);
                    match self.kv_command(Op::KvStore, crate::kv::kv_cdw(&name, len as u32, 0), self.kv_buf()).await {
                        Ok(c) if c.status == Status::Success => ok += 1,
                        Ok(c) => {
                            w!(o, "k{i:04}: {}\n", c.status.to_nvme().text_in(StatusSet::Kv));
                            break;
                        }
                        Err(e) => {
                            w!(o, "{}\n", e.text_in(StatusSet::Kv));
                            break;
                        }
                    }
                }
                w!(o, "stored {ok} of {n} keys of {len} B\n");
            }
            ("bench", _) => self.sh_kv_bench(rest, o).await,
            ("clear", ["confirm"]) => match self.kv_list_all(512).await {
                Ok(keys) => {
                    let mut gone = 0usize;
                    for k in &keys {
                        if self.kv_delete(k).await.is_ok() {
                            gone += 1;
                        }
                    }
                    w!(o, "deleted {gone} of {} keys\n", keys.len());
                }
                Err(e) => w!(o, "{}\n", e.text_in(StatusSet::Kv)),
            },
            _ => o.push_str(USAGE),
        }
    }

    /// `kv bench put|get|mix <secs 1..60> [len] [keys] [confirm]`: Store / Retrieve at queue depth 1 for `secs` seconds (at most
    /// 200 000 commands) on keys `kvb00000`.. chosen at random among `keys`, values of `len` bytes.  A Retrieve of a key not stored is
    /// a miss, not an error; one that returns another size than `len` is an error.
    #[cfg(all(feature = "kv", feature = "host"))]
    async fn sh_kv_bench(&self, a: &[&str], o: &mut ShellOut) {
        const USAGE: &str = "usage: kv bench put|get|mix <secs 1..60> [len] [keys] [confirm]   (put and mix need confirm)\n";
        let words: Vec<&str> = a.iter().copied().filter(|w| *w != "confirm").collect();
        let confirmed = words.len() < a.len();
        let (Some(&mode), Some(secs)) = (words.first(), words.get(1).and_then(|s| num(s)).filter(|s| (1..=60).contains(s))) else { return o.push_str(USAGE) };
        let get_pct: u64 = match mode {
            "put" => 0,
            "get" => 100,
            "mix" => 70,
            _ => return o.push_str(USAGE),
        };
        let lim = crate::kv::KV_LIMITS;
        let len = words.get(2).and_then(|s| num(s)).unwrap_or(64);
        let keys = words.get(3).and_then(|s| num(s)).unwrap_or(256);
        let max_keys = lim.max_keys.map_or(100_000, |m| m.get() as u64).min(100_000);
        if words.len() > 4 || len == 0 || len as usize > lim.max_value_len || keys == 0 || keys > max_keys {
            return w!(o, "len 1..{}, keys 1..{max_keys}\n{USAGE}", lim.max_value_len);
        }
        if get_pct < 100 && !confirmed {
            return o.push_str(USAGE);
        }
        let buf = self.kv_buf();
        let (t0, mut rng) = (bench_ns(), crate::crypto::rng::SimRng::new(now_ns() ^ bench_ns()));
        let (mut puts, mut gets, mut misses, mut errs) = (0u64, 0u64, 0u64, 0u64);
        let (mut put_lat, mut get_lat) = (LatHist::new(), LatHist::new());
        let mut first_err = None;
        while bench_ns() < t0 + secs * 1_000_000_000 && puts + gets < 200_000 {
            let i = rng.below(keys);
            let mut name = *b"kvb00000";
            number_into(&mut name, 3, i);
            let get = rng.below(100) < get_pct;
            if !get {
                // the value depends on the key, so a value stored under another key shows in a later `kv get`
                self.host_with(buf, len as usize, |s| s.iter_mut().enumerate().for_each(|(k, x)| *x = (k as u64 ^ i) as u8));
            }
            let ts = bench_ns();
            let r = self.kv_command(if get { Op::KvRetrieve } else { Op::KvStore }, crate::kv::kv_cdw(&name, len as u32, 0), buf).await;
            let d = bench_ns() - ts;
            let status = r.map(|c| (c.status, c.result));
            match status {
                Ok((Status::Success, size)) if !get || size == len => {}
                Ok((s, _)) if get && s.to_nvme() == NvmeStatus::KV_KEY_DOES_NOT_EXIST => misses += 1,
                Ok((Status::Success, size)) => {
                    errs += 1;
                    first_err.get_or_insert(alloc::format!("{}: value of {size} B, expected {len}", core::str::from_utf8(&name).unwrap_or("?")));
                }
                Ok((s, _)) => {
                    errs += 1;
                    first_err.get_or_insert(alloc::format!("{}", s.to_nvme().text_in(StatusSet::Kv)));
                }
                Err(e) => {
                    errs += 1;
                    first_err.get_or_insert(alloc::format!("{}", e.text_in(StatusSet::Kv)));
                }
            }
            if get {
                gets += 1;
                get_lat.add(d);
            } else {
                puts += 1;
                put_lat.add(d);
            }
        }
        let el = (bench_ns() - t0).max(1);
        let ops = puts + gets;
        w!(o, "kv bench {mode}: {ops} ops in {} ms on {keys} keys of {len} B: {} ops/s  {} MB/s   {errs} errors\n", el / 1_000_000, ops * 1_000_000_000 / el, kib(ops * len * 1_000_000_000 / el / 1024));
        if puts > 0 {
            w!(o, "  store     {puts:>7}  ");
            put_lat.line(o);
        }
        if gets > 0 {
            w!(o, "  retrieve  {gets:>7}  ({misses} misses)  ");
            get_lat.line(o);
        }
        if let Some(e) = first_err {
            w!(o, "  first error: {e}\n");
        }
        if misses > 0 && get_pct == 100 {
            o.push_str("  (misses: the keys are not there yet; `kv bench put <secs> ... confirm` stores them)\n");
        }
    }

    async fn sh_write(&self, a: &[&str], o: &mut ShellOut) {
        let usage = "usage: write <nsid> <lba> <hexbyte|inc|rand> [n] confirm\n";
        let (Some(buf), true) = (self.shell_buf(), a.last() == Some(&"confirm")) else { return o.push_str(usage) };
        let (Some(nsid), Some(lba), Some(p)) = (a.first().and_then(|s| num(s)), a.get(1).and_then(|s| num(s)), a.get(2).and_then(|s| pattern(s))) else { return o.push_str(usage) };
        let n = a.get(3).and_then(|s| num(s)).filter(|_| a.len() == 5).unwrap_or(1);
        if n == 0 || n > u64::from(BUF_BLOCKS) {
            return w!(o, "n must be 1..{BUF_BLOCKS}\n");
        }
        let mut rng = crate::crypto::rng::SimRng::new(now_ns());
        self.host_with(buf, n as usize * PAGE_SIZE, |s| fill_pat(s, p, &mut rng));
        let st = self.execute_ns(Op::Write, nsid as u32, lba, n as u32, buf).await;
        w!(o, "write ns {nsid} lba {lba} n {n}: {st}\n");
    }

    async fn sh_verify(&self, a: &[&str], o: &mut ShellOut) {
        let Some((nsid, lba, n)) = Self::io_args(a, None) else { return o.push_str("usage: verify <nsid> <lba> <n>\n") };
        if n == 0 || n > 1 << 20 {
            return o.push_str("n must be 1..1048576\n");
        }
        let (mut bad, mut listed, mut done) = (0u64, 0, 0u64);
        while done < n {
            let k = (n - done).min(64);
            let st = self.execute_ns(Op::Verify, nsid, lba + done, k as u32, 0).await;
            if st != Status::Success {
                for i in 0..k {
                    let s1 = self.execute_ns(Op::Verify, nsid, lba + done + i, 1, 0).await;
                    if s1 != Status::Success {
                        bad += 1;
                        if listed < 8 {
                            w!(o, "  lba {}: {s1}\n", lba + done + i);
                            listed += 1;
                        }
                    }
                }
            }
            done += k;
        }
        w!(o, "verified {n} blocks from lba {lba}: {bad} failing{}\n", if bad > listed { " (first 8 listed)" } else { "" });
    }

    async fn sh_fill(&self, a: &[&str], o: &mut ShellOut) {
        let usage = "usage: fill <nsid> <lba> <n> <hexbyte|inc|rand> confirm\n";
        let (Some(buf), true, Some((nsid, lba, n)), Some(p)) = (self.shell_buf(), a.last() == Some(&"confirm") && a.len() == 5, Self::io_args(a, None), a.get(3).and_then(|s| pattern(s))) else { return o.push_str(usage) };
        if n == 0 || n > 65536 {
            return o.push_str("n must be 1..65536\n");
        }
        let mut rng = crate::crypto::rng::SimRng::new(now_ns());
        let (mut done, mut st) = (0u64, Status::Success);
        while done < n && st == Status::Success {
            let k = (n - done).min(u64::from(BUF_BLOCKS));
            self.host_with(buf, k as usize * PAGE_SIZE, |s| fill_pat(s, p, &mut rng));
            st = self.execute_ns(Op::Write, nsid, lba + done, k as u32, buf).await;
            if st == Status::Success {
                done += k;
            }
        }
        w!(o, "filled {done} of {n} blocks from lba {lba}: {st}\n");
    }

    async fn sh_trim(&self, a: &[&str], o: &mut ShellOut) {
        let (true, Some((nsid, lba, n))) = (a.last() == Some(&"confirm") && a.len() == 4, Self::io_args(a, None)) else { return o.push_str("usage: trim <nsid> <lba> <n> confirm\n") };
        if n == 0 || n > 1 << 20 {
            return o.push_str("n must be 1..1048576\n");
        }
        let st = self.execute_ns(Op::Trim, nsid, lba, n as u32, 0).await;
        w!(o, "trim ns {nsid} lba {lba} n {n}: {st}\n");
    }

    async fn sh_bench(&self, a: &[&str], o: &mut ShellOut) {
        let usage = "usage: bench <nsid> seq|rand r|w <secs 1..60> [confirm]   (queue depth 1, 4 KiB; writes need confirm)\n";
        let (Some(nsid), Some(seq), Some(write), Some(secs)) = (a.first().and_then(|s| num(s)), a.get(1).and_then(|s| match *s { "seq" => Some(true), "rand" => Some(false), _ => None }), a.get(2).and_then(|s| match *s { "r" => Some(false), "w" => Some(true), _ => None }), a.get(3).and_then(|s| num(s)).filter(|s| (1..=60).contains(s))) else { return o.push_str(usage) };
        if write && a.get(4) != Some(&"confirm") {
            return o.push_str(usage);
        }
        let (Some(buf), Some(nb)) = (self.shell_buf(), self.ns_blocks(nsid as u32).await) else { return o.push_str("bench: no such namespace or no buffer\n") };
        if nb == 0 {
            return o.push_str("bench: empty namespace\n");
        }
        self.host_fill(buf, PAGE_SIZE, 0x5A);
        let op = if write { Op::Write } else { Op::Read };
        let (t0, mut rng) = (bench_ns(), crate::crypto::rng::SimRng::new(now_ns() ^ bench_ns()));
        let (mut ops, mut errs, mut lba) = (0u64, 0u64, 0u64);
        let mut lat = LatHist::new();
        while bench_ns() < t0 + secs * 1_000_000_000 && ops < 200_000 {
            if seq {
                lba = (lba + 1) % nb;
            } else {
                lba = rng.below(nb);
            }
            let ts = bench_ns();
            if self.execute_ns(op, nsid as u32, lba, 1, buf).await != Status::Success {
                errs += 1;
            }
            lat.add(bench_ns() - ts);
            ops += 1;
        }
        let el = (bench_ns() - t0).max(1);
        w!(o, "{} {} ns {nsid}: {ops} ops in {} ms  {} errors\n", if seq { "seq" } else { "rand" }, if write { "write" } else { "read" }, el / 1_000_000, errs);
        w!(o, "{} IOPS  {} MB/s  ", ops * 1_000_000_000 / el, kib(ops * 4096 * 1_000_000_000 / el / 1024));
        lat.line(o);
    }

    // ---- latency and health ----

    fn sh_lat(&self, a: &[&str], o: &mut ShellOut) {
        if a.first() == Some(&"reset") {
            self.fw.stats.borrow_mut().reset_latency();
            return o.push_str("latency samples cleared\n");
        }
        let st = self.fw.stats.borrow();
        let us = |ns: u64| (ns / 1000, ns % 1000 / 100);
        for (w_, name) in [(false, "read "), (true, "write")] {
            let i = usize::from(w_);
            let n = st.lat_cnt[i];
            if n == 0 {
                w!(o, "{name}  no samples\n");
                continue;
            }
            let (avg, p50, p90, p99, p999, mx) = (us(st.lat_sum[i] / n), us(st.latency_permille_ns(w_, 500)), us(st.latency_permille_ns(w_, 900)), us(st.latency_permille_ns(w_, 990)), us(st.latency_permille_ns(w_, 999)), us(st.lat_max[i]));
            w!(o, "{name} {n} cmds  avg {}.{}  p50 {}.{}  p90 {}.{}  p99 {}.{}  p99.9 {}.{}  max {}.{} us\n", avg.0, avg.1, p50.0, p50.1, p90.0, p90.1, p99.0, p99.1, p999.0, p999.1, mx.0, mx.1);
        }
    }

    fn sh_wear(&self, o: &mut ShellOut) {
        let Some(ftl) = self.ftl.try_get() else { return o.push_str("media busy (a flash operation is in flight): try again\n") };
        if ftl.block_info(0).is_none() {
            return o.push_str("this media does not report block wear\n");
        }
        let (mut lo, mut hi, mut nbad, mut sum, mut cnt) = (u32::MAX, 0u32, 0u32, 0u64, 0u64);
        let mut top = [(0u32, 0usize); 5];
        for gb in 0..TOTAL_BLOCKS {
            let Some((pe, bad)) = ftl.block_info(gb) else { break };
            if bad {
                nbad += 1;
                continue;
            }
            lo = lo.min(pe);
            hi = hi.max(pe);
            sum += u64::from(pe);
            cnt += 1;
            if pe > top[4].0 {
                top[4] = (pe, gb);
                top.sort_unstable_by_key(|t| core::cmp::Reverse(t.0));
            }
        }
        if cnt == 0 {
            return o.push_str("no usable blocks\n");
        }
        w!(o, "{cnt} blocks  erase count min {lo} max {hi} avg {}  bad {nbad}\n", sum / cnt);
        let width = (hi - lo) / 8 + 1;
        let mut h = [0u32; 8];
        for gb in 0..TOTAL_BLOCKS {
            if let Some((pe, false)) = ftl.block_info(gb) {
                h[(((pe - lo) / width) as usize).min(7)] += 1;
            }
        }
        let peak = h.iter().copied().max().unwrap_or(1).max(1);
        for (i, c) in h.iter().enumerate() {
            let b = lo + i as u32 * width;
            w!(o, "{b:>7}-{:<7} {c:>6} ", b + width - 1);
            for _ in 0..(u64::from(*c) * 30 / u64::from(peak)) {
                o.push_str("#");
            }
            o.push_str("\n");
        }
        o.push_str("most worn:");
        for (pe, gb) in top.iter().filter(|t| t.0 > 0) {
            w!(o, "  blk {gb} (die {} #{}) {pe}", gb / BLOCKS_PER_DIE, gb % BLOCKS_PER_DIE);
        }
        o.push_str("\n");
        drop(ftl); // wl_lines takes the media again
        self.wl_lines(o);
    }

    fn sh_bad(&self, o: &mut ShellOut) {
        let Some(ftl) = self.ftl.try_get() else { return o.push_str("media busy (a flash operation is in flight): try again\n") };
        if ftl.block_info(0).is_none() {
            return o.push_str("this media does not report bad blocks\n");
        }
        let mut n = 0;
        for gb in 0..TOTAL_BLOCKS {
            if let Some((pe, true)) = ftl.block_info(gb) {
                if n < 40 {
                    w!(o, "blk {gb} (die {} #{}) erased {pe}x\n", gb / BLOCKS_PER_DIE, gb % BLOCKS_PER_DIE);
                }
                n += 1;
            }
        }
        w!(o, "{n} bad blocks{}  of {TOTAL_BLOCKS}  (spare {}%)\n", if n > 40 { " (first 40 listed)" } else { "" }, self.spare_pct());
    }

    async fn sh_scrub(&self, a: &[&str], o: &mut ShellOut) {
        if a.first() == Some(&"reset") {
            self.shell.scrub_at.set(0);
            return o.push_str("scrub position back at LBA 0\n");
        }
        let Some(buf) = self.shell_buf() else { return o.push_str("scrub: no buffer\n") };
        let want = a.first().and_then(|s| s.parse::<u32>().ok()).unwrap_or(128).clamp(1, 4096);
        let (mut at, mut read, mut unc, mut scanned) = (self.shell.scrub_at.get(), 0u32, 0u32, 0u32);
        let before = self.ftl.get().stats().refresh_flagged;
        let mut page = self.fw.page_take();
        while read < want && scanned < 16384 && (at as usize) < LOGICAL_BLOCKS {
            scanned += 1;
            let mapped = self.ftl.lock().await.is_mapped(at);
            if mapped {
                let r = self.ftl.lock().await.read(at, &mut page).await;
                self.host_copy_in(buf, &page);
                read += 1;
                if r.is_err() {
                    unc += 1;
                }
            }
            at += 1;
        }
        self.fw.page_give(page);
        let flagged = self.ftl.get().stats().refresh_flagged - before;
        if at as usize >= LOGICAL_BLOCKS {
            at = 0; // wrapped
        }
        self.shell.scrub_at.set(at);
        w!(o, "scrubbed {read} pages ({scanned} LBAs scanned), {unc} uncorrectable, {flagged} blocks flagged for refresh; next LBA {at} of {LOGICAL_BLOCKS}  (`gc run` relocates flagged blocks)\n");
    }

    // ---- faults ----

    /// `inject list|clear|delay|uncorrectable|bitflip`; false when `a` is something else.
    fn inject_more(&self, a: &[&str], o: &mut ShellOut) -> bool {
        let e = &self.shell;
        match a.first().copied() {
            Some("list") => {
                let (ns, left) = e.delay.get();
                w!(o, "delay: {} us on the next {left} completions ({} delayed so far)\n", ns / 1000, e.delayed.get());
                w!(o, "uncorrectable LBAs: {}\n", self.fw.poison.borrow().count());
                o.push_str("(read-error, program-fail, zone and pcie injections are one-shot or live in the media; `reset subsystem` or `format` clears them)\n");
            }
            Some("clear") => {
                e.delay.set((0, 0));
                self.fw.poison_clear();
                o.push_str("delay off, uncorrectable marks cleared\n");
            }
            Some("delay") => match (a.get(1).and_then(|s| num(s)), a.get(2).map_or(Some(1), |s| num(s))) {
                (Some(us), Some(n)) => {
                    e.delay.set((us * 1000, n as u32));
                    w!(o, "the next {n} completions are delayed by {us} us\n");
                }
                _ => o.push_str("usage: inject delay <us> [count]   (0 = off)\n"),
            },
            Some("uncorrectable") => match (a.get(1).and_then(|s| num(s)), a.get(2).map_or(Some(1), |s| num(s))) {
                (Some(lba), Some(n)) if n >= 1 && lba + n <= LOGICAL_BLOCKS as u64 => {
                    {
                        let mut ftl = self.ftl.get();
                        let mut p = self.fw.poison.borrow_mut();
                        for l in lba..lba + n {
                            ftl.trim(l as u32);
                            p.insert(l as u32);
                        }
                    }
                    self.lba_status_changed();
                    w!(o, "{n} LBAs from {lba} now read as uncorrectable until written\n");
                }
                _ => o.push_str("usage: inject uncorrectable <lba> [n]\n"),
            },
            Some("bitflip") => match (a.get(1).and_then(|s| num(s)), a.get(2).and_then(|s| num(s))) {
                (Some(lba), Some(bits)) if lba < LOGICAL_BLOCKS as u64 => {
                    let ppn = self.ftl.get().lookup(lba as u32);
                    match ppn {
                        Some(p) => {
                            self.ftl.get().inject_read_errors(p, bits as u16);
                            w!(o, "lba {lba} (page {p}): {bits} extra bit errors until its block is erased\n");
                        }
                        None => w!(o, "lba {lba} is not mapped\n"),
                    }
                }
                _ => o.push_str("usage: inject bitflip <lba> <bits>\n"),
            },
            _ => return false,
        }
        true
    }

    async fn sh_selftest(&self, a: &[&str], o: &mut ShellOut) {
        let stc = match a.first().copied() {
            Some("short") => 1,
            Some("ext") => 2,
            Some("abort") => 0xF,
            _ => return o.push_str("usage: selftest short | ext | abort\n"),
        };
        let c = self.admin(AdminCmd::device_self_test(NSID_ALL, stc)).await;
        w!(o, "device self-test {}: {}\n", a[0], c.status);
    }

    // ---- operations ----

    async fn sh_save(&self, o: &mut ShellOut) {
        if self.nor_attached() {
            self.sh_nor(&["flush"], o).await;
        } else {
            o.push_str("no NOR attached: nothing persists\n");
        }
    }

    async fn sh_ratelimit(&self, a: &[&str], o: &mut ShellOut) {
        #[cfg(feature = "ratelimit")]
        {
            use crate::ratelimit::{FID_RATE_LIMIT, RATE_BYTES};
            let buf = self.admin_buf();
            match a.first().copied() {
                Some("show") => {
                    let nsid = a.get(1).and_then(|s| num(s)).unwrap_or(0) as u32;
                    self.host_fill(buf, RATE_BYTES, 0);
                    let c = self.admin(AdminCmd { nsid, prp1: buf, ..AdminCmd::get_features(FID_RATE_LIMIT, 0) }).await;
                    if !c.status.is_success() {
                        return w!(o, "ratelimit: {}\n", c.status);
                    }
                    let d = self.host_copy_out(buf, RATE_BYTES);
                    let u = |i: usize| u32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]]);
                    let s = self.rate_stats(nsid);
                    w!(o, "scope {}: {} IOPS  {} KiB/s  burst {} us  (0 = unlimited)\n", if nsid == 0 { "controller".into() } else { alloc::format!("nsid {nsid}") }, u(0), u(4), u(8));
                    w!(o, "admitted {}  delayed {}  total delay {} us\n", s.admitted, s.delayed, s.delay_ns / 1000);
                }
                Some("set") => {
                    let v: [Option<u64>; 4] = core::array::from_fn(|i| a.get(i + 1).and_then(|s| num(s)));
                    let (Some(nsid), Some(iops), Some(kib_s), Some(burst)) = (v[0], v[1], v[2], v[3]) else { return o.push_str("usage: ratelimit set <nsid|0> <iops> <kib_s> <burst_us>\n") };
                    let mut b = [0u8; RATE_BYTES];
                    b[0..4].copy_from_slice(&(iops as u32).to_le_bytes());
                    b[4..8].copy_from_slice(&(kib_s as u32).to_le_bytes());
                    b[8..12].copy_from_slice(&(burst as u32).to_le_bytes());
                    self.host_copy_in(buf, &b);
                    let c = self.admin(AdminCmd { nsid: nsid as u32, prp1: buf, ..AdminCmd::set_features(FID_RATE_LIMIT, 0, false) }).await;
                    w!(o, "ratelimit set: {}\n", c.status);
                }
                _ => o.push_str("usage: ratelimit show [nsid] | set <nsid|0> <iops> <kib_s> <burst_us>\n"),
            }
        }
        #[cfg(not(feature = "ratelimit"))]
        {
            let _ = a;
            o.push_str("ratelimit: the ratelimit feature is not compiled\n");
        }
    }

    async fn sh_time(&self, o: &mut ShellOut) {
        w!(o, "uptime {}\n", Dur(now_ns()));
        let buf = self.admin_buf();
        self.host_fill(buf, 8, 0);
        let c = self.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(0x0E, 0) }).await;
        if !c.status.is_success() {
            return w!(o, "timestamp feature: {}\n", c.status);
        }
        let d = self.host_copy_out(buf, 8);
        let ms = u64::from_le_bytes([d[0], d[1], d[2], d[3], d[4], d[5], 0, 0]);
        w!(o, "timestamp {ms} ms since the epoch the host set  (flags {:#x})\n", d[6]);
    }

    fn sh_dumpstate(&self, o: &mut ShellOut) {
        self.sh_version(o);
        self.sh_status(o);
        self.sh_ftl(o);
        self.sh_aer(o);
        let s = self.watchdog_stats();
        w!(o, "watchdog     fed {}  withheld {}  stuck {:?}\n", s.feeds, s.withheld, s.stuck);
        self.sh_errors(&["3"], o);
        o.push_str("last commands:\n");
        self.dump_ring(&self.shell.last, 4, 0, o);
        #[cfg(feature = "log-text")]
        {
            o.push_str("log:\n");
            self.sh_dmesg(&["4"], o);
        }
        #[cfg(feature = "pcie")]
        self.sh_pcie(o);
    }

    // ---- namespaces ----

    async fn sh_ns_manage(&self, a: &[&str], o: &mut ShellOut) {
        let usage = "usage: ns | ns wp | ns create <blocks> [shared] [group N] | ns create <bytes> kv | ns create zns [blocks] | ns delete <nsid> confirm | ns attach <nsid> | ns detach <nsid>\n";
        let id = a.get(1).and_then(|s| num(s));
        match (a[0], id) {
            // a zoned namespace: whole zones (every zone when no size is given)
            ("create", None) if a.get(1) == Some(&"zns") => {
                let blocks = a.get(2).and_then(|s| num(s)).unwrap_or(crate::zns::NSZE_BLOCKS);
                match self.ns_create_zns_blocks(blocks).await {
                    Ok(n) => w!(o, "created zoned namespace {n} ({blocks} blocks)\n"),
                    Err(s) => w!(o, "create failed: {s}\n"),
                }
            }
            ("create", Some(blocks)) if blocks > 0 => self.sh_ns_create_opts(blocks, &a[2..], o).await,
            ("delete", Some(n)) if a.get(2) == Some(&"confirm") => match self.ns_delete(n as u32).await {
                Ok(()) => w!(o, "deleted namespace {n}\n"),
                Err(e) => w!(o, "delete failed: {e}\n"),
            },
            ("attach", Some(n)) => match self.ns_attach(n as u32).await {
                Ok(()) => w!(o, "attached {n}\n"),
                Err(e) => w!(o, "attach failed: {e}\n"),
            },
            ("detach", Some(n)) => match self.ns_detach(n as u32).await {
                Ok(()) => w!(o, "detached {n}\n"),
                Err(e) => w!(o, "detach failed: {e}\n"),
            },
            _ => o.push_str(usage),
        }
    }

    // ---- aliases ----

    fn sh_alias(&self, a: &[&str], o: &mut ShellOut) {
        let mut t = self.shell.alias.borrow_mut();
        match a.len() {
            0 => {
                let mut any = false;
                for x in t.iter().filter(|x| x.nl > 0) {
                    any = true;
                    w!(o, "{} = {}\n", x.name(), x.body());
                }
                if !any {
                    o.push_str("no aliases (alias <name> \"cmd; cmd\" defines one)\n");
                }
            }
            1 => match t.iter().find(|x| x.nl > 0 && x.name() == a[0]) {
                Some(x) => w!(o, "{} = {}\n", x.name(), x.body()),
                None => w!(o, "alias: no alias {}\n", a[0]),
            },
            _ => {
                let name = a[0];
                if name.len() > ALIAS_NAME || name.starts_with('-') || self.help_of(name).is_some() {
                    return w!(o, "alias: bad name (at most {ALIAS_NAME} characters, not a command)\n");
                }
                let mut body = [0u8; ALIAS_BODY];
                let mut n = 0;
                for (i, w_) in a[1..].iter().enumerate() {
                    for part in [if i > 0 { " " } else { "" }, w_] {
                        if n + part.len() > ALIAS_BODY {
                            return o.push_str("alias: body too long\n");
                        }
                        body[n..n + part.len()].copy_from_slice(part.as_bytes());
                        n += part.len();
                    }
                }
                let slot = t.iter().position(|x| x.nl > 0 && x.name() == name).or_else(|| t.iter().position(|x| x.nl == 0));
                let Some(i) = slot else { return w!(o, "alias: table full ({ALIAS_N})\n") };
                t[i].name = [0; ALIAS_NAME];
                t[i].name[..name.len()].copy_from_slice(name.as_bytes());
                t[i].nl = name.len() as u8;
                t[i].body = body;
                t[i].bl = n as u8;
            }
        }
    }
}

// ---- more commands: looking inside the media (`lba`, `blocks`), the security fuses (`otp`, `rot`), the state of the optional features
// (`zrwa`, `streams`, `opal`, `nswp`, `pi`, `virt`), `snap` / `diff` and `ns create` options.  Everything here only reads state, except `ns create`,
// which runs the same admin command a host would.



/// Counter names for `snap` / `diff`; `gauge` ones can go down.
const SNAP_N: usize = 15;
const SNAP_NAMES: [&str; SNAP_N] = ["reads", "writes", "flushes", "trims", "errors", "bytes read", "bytes written", "ftl host writes", "ftl host reads", "gc runs", "gc pages moved", "wear-level runs", "program failures", "free blocks", "valid pages"];

/// Name of counter `i` of a snapshot.
fn snap_name(i: usize) -> &'static str {
    SNAP_NAMES[i]
}

impl Ssd {
    /// The counters `snap` records.
    fn snap_now(&self) -> Option<[u64; SNAP_N]> {
        let s = self.fw.stats.borrow();
        let ftl = self.ftl.try_get()?;
        let f = ftl.stats();
        Some([s.reads, s.writes, s.flushes, s.trims, s.errors, s.bytes_read, s.bytes_written, f.host_writes, f.host_reads, f.gc_runs, f.gc_pages_moved, f.wl_runs, f.program_failures, ftl.free_blocks() as u64, u64::from(ftl.valid_pages())])
    }

    fn sh_snap(&self, a: &[&str], o: &mut ShellOut) {
        let slot = match a.first().copied() {
            Some("clear") => {
                self.shell.snap.set(None);
                self.shell.snaps.iter().for_each(|c| c.set(None));
                return o.push_str("snapshots cleared\n");
            }
            Some("a") => Some(0),
            Some("b") => Some(1),
            Some("c") => Some(2),
            Some(_) => return o.push_str("usage: snap [a|b|c|clear]\n"),
            None => None,
        };
        match self.snap_now() {
            Some(v) => match slot {
                Some(i) => {
                    self.shell.snaps[i].set(Some(v));
                    w!(o, "snapshot {} taken: `diff {} now` or `diff {} b` later\n", ["a", "b", "c"][i], ["a", "b", "c"][i], ["a", "b", "c"][i]);
                }
                None => {
                    self.shell.snap.set(Some(v));
                    o.push_str("snapshot taken: run a workload, then `diff`\n");
                }
            },
            None => o.push_str("media busy (a flash operation is in flight): try again\n"),
        }
    }

    /// One side of `diff x y`: `snap`, `a`, `b`, `c` or `now`.
    fn snap_side(&self, name: &str) -> Result<[u64; SNAP_N], &'static str> {
        let pick = |c: &Cell<Option<[u64; SNAP_N]>>| c.get().ok_or("that snapshot has not been taken");
        match name {
            "now" => self.snap_now().ok_or("media busy (a flash operation is in flight): try again"),
            "snap" | "s" => pick(&self.shell.snap),
            "a" => pick(&self.shell.snaps[0]),
            "b" => pick(&self.shell.snaps[1]),
            "c" => pick(&self.shell.snaps[2]),
            _ => Err("usage: diff [x y]  (x, y: snap, a, b, c, now)"),
        }
    }

    fn sh_diff(&self, a: &[&str], o: &mut ShellOut) {
        let (then, now) = match (a.first(), a.get(1)) {
            (Some(x), Some(y)) => match (self.snap_side(x), self.snap_side(y)) {
                (Ok(t), Ok(n)) => (t, n),
                (Err(e), _) | (_, Err(e)) => return w!(o, "{e}\n"),
            },
            (Some(_), None) => return o.push_str("usage: diff [x y]  (x, y: snap, a, b, c, now)\n"),
            _ => {
                let Some(then) = self.shell.snap.get() else { return o.push_str("no snapshot: run `snap` first\n") };
                let Some(now) = self.snap_now() else { return o.push_str("media busy (a flash operation is in flight): try again\n") };
                (then, now)
            }
        };
        let mut any = false;
        for i in 0..SNAP_N {
            let d = i128::from(now[i]) - i128::from(then[i]);
            if d != 0 {
                any = true;
                w!(o, "  {:<18} {:+}\n", SNAP_NAMES[i], d);
            }
        }
        if !any {
            o.push_str("nothing changed between the two snapshots\n");
        }
    }

    async fn sh_lba(&self, a: &[&str], o: &mut ShellOut) {
        self.sh_lba_place(a, o);
        // the block's metadata, read from the media with the data (after the placement: that one does not wait for the media)
        let (Some(nsid), Some(lba)) = (a.first().and_then(|s| num(s)), a.get(1).and_then(|s| num(s))) else { return };
        let Some(e) = self.ns_io(nsid as u32).filter(|e| lba < e.nsze) else { return };
        let Some(p) = self.md_peek(nsid as u32, (e.base + lba) as u32).await else { return };
        let ms = p.fmt.ms();
        w!(o, "  metadata  {ms} bytes{}:", if p.stored { "" } else { " (none stored: blank)" });
        for (i, b) in p.md[..ms].iter().enumerate() {
            if i > 0 && i % 32 == 0 {
                o.push_str("\n           ");
            }
            w!(o, " {b:02x}");
        }
        o.push_str("\n");
        if p.fmt.pi_on() {
            let pi = crate::pi::get_pi(&p.md[..ms], p.fmt);
            let pif = p.fmt.pif();
            // hex digits of the guard and of the reference tag in this PI format
            let (gw, rw) = (match pif { crate::pi::Pif::G16 => 4, crate::pi::Pif::G32 => 8, crate::pi::Pif::G64 => 16 }, pif.ref_bits().div_ceil(4) as usize);
            w!(o, "  PI        type {}, {:?} guard, guard {:0gw$x}", p.fmt.pit, pif, pi.guard);
            match p.guard {
                Some(d) if d == pi.guard => o.push_str(" (matches the data)"),
                Some(d) => w!(o, " (the data's is {d:0gw$x}: MISMATCH)"),
                None => {}
            }
            if pif.sts() > 0 {
                w!(o, ", storage tag {:04x}", pi.st);
            }
            w!(o, ", application tag {:04x}, reference tag {:0rw$x}{}\n", pi.app, pi.rf, if pi.app == 0xFFFF { " (checks off)" } else { "" });
        }
    }

    fn sh_lba_place(&self, a: &[&str], o: &mut ShellOut) {
        let (Some(nsid), Some(lba)) = (a.first().and_then(|s| num(s)), a.get(1).and_then(|s| num(s))) else { return o.push_str("usage: lba <nsid> <lba>\n") };
        let Some(e) = self.ns_io(nsid as u32) else { return w!(o, "namespace {nsid} is not attached to this controller\n") };
        if lba >= e.nsze {
            return w!(o, "lba {lba} is past the end of namespace {nsid} ({} blocks)\n", e.nsze);
        }
        let flba = e.base + lba;
        w!(o, "namespace {nsid} lba {lba} = FTL lba {flba}\n");
        if self.fw.poison.borrow().contains(flba as u32) {
            o.push_str("  marked uncorrectable (Write Uncorrectable or injected)\n");
        }
        let Some(ftl) = self.ftl.try_get() else { return o.push_str("  media busy (a flash operation is in flight): try again\n") };
        let Some(ppn) = ftl.lookup(flba as u32) else { return o.push_str("  not mapped (never written or deallocated): reads as zeros\n") };
        let gb = ppn as usize / PAGES_PER_BLOCK;
        let die = gb / BLOCKS_PER_DIE;
        // where it lives: die (and its channel), the block within the die, the page within the block
        w!(o, "  lives at   die {die} (channel {}), block {} of the die, page {}", crate::nand::die_to_ch(die), gb % BLOCKS_PER_DIE, ppn as usize % PAGES_PER_BLOCK);
        if PLANES > 1 {
            w!(o, ", plane {}", crate::nand::gb_to_plane(gb));
        }
        w!(o, "  (global block {gb}, physical page {ppn})\n");
        // the block around it: valid pages and wear
        o.push_str("  block     ");
        match ftl.block_state(gb) {
            Some((st, valid, meta)) => w!(o, "{valid} of {PAGES_PER_BLOCK} pages valid, state {}{}", block_state_name(st), if meta { ", holds metadata" } else { "" }),
            None => o.push_str("valid count not reported by this media"),
        }
        match ftl.block_info(gb) {
            Some((pe, bad)) => w!(o, ", erased {pe} times{}\n", if bad { ", BAD" } else { "" }),
            None => o.push_str(", erase count not reported\n"),
        }
    }

    fn sh_blocks(&self, a: &[&str], o: &mut ShellOut) {
        if a.first() == Some(&"bad") {
            return self.sh_bad(o);
        }
        let Some(ftl) = self.ftl.try_get() else { return o.push_str("media busy (a flash operation is in flight): try again\n") };
        if ftl.block_state(0).is_none() {
            return o.push_str("this media does not report block states\n");
        }
        let only = a.first().and_then(|s| s.parse::<usize>().ok());
        let mut n = [0usize; 4];
        for die in (0..NUM_DIES).filter(|d| only.is_none_or(|k| k == *d)) {
            w!(o, "die {die} (channel {}): ", crate::nand::die_to_ch(die));
            for b in 0..BLOCKS_PER_DIE {
                let gb = die * BLOCKS_PER_DIE + b;
                let Some((c, valid, _)) = ftl.block_state(gb) else { break };
                n[match c {
                    'F' => 0,
                    'O' => 1,
                    'U' => 2,
                    _ => 3,
                }] += 1;
                // a full block shows its fill in tenths of valid pages, so GC candidates (low digits) stand out
                if c == 'U' {
                    let t = (valid as usize * 10 / PAGES_PER_BLOCK).min(9);
                    w!(o, "{t}");
                } else {
                    w!(o, "{}", if c == 'F' { '.' } else { c });
                }
            }
            o.push_str("\n");
        }
        w!(o, "free {}  open {}  full {}  bad {}   (digit = valid pages of a full block in tenths; `.` free, `O` open, `B` bad)\n", n[0], n[1], n[2], n[3]);
    }

    /// `crypto`: every cryptographic backend this build uses, the media keys, and the security commands grouped under it.
    async fn sh_crypto(&self, a: &[&str], o: &mut ShellOut) {
        match a {
            [] => self.sh_crypto_backends(o),
            ["keys"] => self.sh_crypto_keys(o),
            ["random"] => self.sh_crypto_random(32, o),
            ["random", n] => match n.parse::<usize>() {
                Ok(n @ 1..=64) => self.sh_crypto_random(n, o),
                _ => o.push_str("usage: crypto random [1..64]\n"),
            },
            #[cfg(feature = "otp")]
            ["otp"] => self.sh_otp(o),
            #[cfg(feature = "rot")]
            ["rot"] => self.sh_rot(o),
            #[cfg(all(feature = "tcg", feature = "host"))]
            ["opal", "block-sid", rest @ ..] => match rest {
                ["confirm"] => {
                    let st = self.opal_block_sid().await;
                    if st.is_success() { o.push_str("SID authentication blocked until the next power cycle\n") } else { w!(o, "Block SID failed: {st}\n") }
                }
                _ => o.push_str("usage: crypto opal block-sid confirm   (refuses SID authentication until the next power cycle)\n"),
            },
            #[cfg(all(feature = "tcg", feature = "host"))]
            ["opal", "psid-revert", rest @ ..] => match rest {
                [psid, "confirm"] => match self.opal_psid_revert(psid.as_bytes()).await {
                    Ok(()) => o.push_str("reverted: all data erased, SID password is MSID, Locking SP inactive\n"),
                    Err(st) => w!(o, "PSID revert failed: TCG status {st:#04x}\n"),
                },
                _ => o.push_str("usage: crypto opal psid-revert <psid> confirm   (erases every namespace; the PSID is the label value)\n"),
            },
            #[cfg(feature = "tcg")]
            ["opal", "mbr"] => {
                let (en, done, dor) = self.opal_mbr_state();
                w!(o, "MBR shadow {}: enable {}  done {}  done on reset {}  ({} KiB table, NSID 1 blocks 0..{})\n", if cfg!(feature = "opal-mbr") { "supported" } else { "not built (feature opal-mbr)" }, on_off(en), on_off(done), on_off(dor), crate::opal::MBR_SIZE / 1024, crate::opal::MBR_BLOCKS);
                let sum = self.opal_sum_rows();
                w!(o, "Single User Mode {}: rows {:#x}\n", if cfg!(feature = "opal-sum") { "supported" } else { "not built (feature opal-sum)" }, sum);
            }
            #[cfg(feature = "tcg")]
            ["opal", rest @ ..] => self.sh_opal(rest, o),
            #[cfg(feature = "tcp")]
            ["auth", rest @ ..] => self.sh_crypto_auth(rest, o),
            _ => o.push_str("usage: crypto [keys | random [n] | opal [locks|mbr|block-sid confirm|psid-revert <psid> confirm] | otp | rot | auth host <hostnqn> <secret>|del <hostnqn>|ctrl <secret>|none|require on|off]\n"),
        }
    }

    /// The backends: what each cryptographic job is done with in this build.
    fn sh_crypto_backends(&self, o: &mut ShellOut) {
        let on = |b: bool, s: &'static str| if b { s } else { "not built" };
        o.push_str("cryptographic backends (chosen at compile time):\n");
        #[cfg(feature = "encryption")]
        {
            let v = self.crypt_view();
            w!(o, "  media cipher      {}  ({})\n", v.engine, if self.media_encrypted() { "AES-256-XTS, tweak = media LBA, one data unit per block" } else { "NOT ENCRYPTING: data is stored as written" });
            o.push_str("  key wrap          RustCrypto aes-kw (AES-256 Key Wrap, RFC 3394)\n");
            o.push_str("  key hygiene       zeroize (keys wiped on drop), subtle (constant-time compares)\n");
        }
        #[cfg(not(feature = "encryption"))]
        o.push_str("  media cipher      none (feature encryption not built): data is stored as written\n");
        w!(o, "  protocol random   RustCrypto chacha20 ChaCha20Rng, entropy: {}\n", self.rng.source().name());
        o.push_str("  simulation random RustCrypto chacha20 ChaCha8Rng (seeded, reproducible)\n");
        o.push_str("  hash / MAC / KDF  RustCrypto sha2 (SHA-256), hmac (HMAC-SHA-256), pbkdf2 (PBKDF2-HMAC-SHA-256)\n");
        w!(o, "  passwords         {}\n", if cfg!(feature = "encryption") { "PBKDF2, 10000 iterations, per-drive random salt; verifier and key-encryption key derived apart" } else { "PBKDF2, 64 iterations, fixed salt" });
        w!(o, "  signatures        {}\n", on(cfg!(feature = "rot"), "LMS / LM-OTS (SHA-256, H5, W8), crypto/rot.rs: secure boot, attestation"));
        w!(o, "  fabrics auth      {}\n", on(cfg!(feature = "tcp"), "DH-HMAC-CHAP (SHA-256, NULL DH group), crypto/auth.rs"));
        w!(o, "  TCG Opal          {}\n", on(cfg!(feature = "tcg"), "Opal 2 TPer, cmdset/tcg/opal.rs"));
        let feats = [("encryption", cfg!(feature = "encryption")), ("crypto-erase", cfg!(feature = "crypto-erase")), ("cipher-null", cfg!(feature = "cipher-null")), ("opal-random", cfg!(feature = "opal-random")), ("opal-mbr", cfg!(feature = "opal-mbr")), ("opal-datastore", cfg!(feature = "opal-datastore")), ("opal-sum", cfg!(feature = "opal-sum")), ("opal-sessions", cfg!(feature = "opal-sessions"))];
        o.push_str("  features         ");
        for (n, b) in feats {
            w!(o, " {n}{}", if b { "" } else { "(off)" });
        }
        o.push_str("\n");
        #[cfg(feature = "encryption")]
        {
            let v = self.crypt_view();
            w!(o, "keys: {} slot(s), {} sealed, Locking SP key {}; blocks encrypted {}  decrypted {}  refused (no key) {}  crypto erases {}\n", v.slots.len(), v.slots.iter().filter(|s| s.sealed).count(), if v.lsk_open { "open" } else { "closed" }, v.stats.encrypted, v.stats.decrypted, v.stats.no_key, v.erases);
        }
    }

    fn sh_crypto_keys(&self, o: &mut ShellOut) {
        #[cfg(feature = "encryption")]
        {
            let v = self.crypt_view();
            w!(o, "engine {}  key loads {}  clears {}\n", v.engine, v.stats.key_loads, v.stats.key_clears);
            w!(o, "Locking SP key {}, wrapped for {} authorit{}\n", if v.lsk_open { "open" } else { "closed" }, v.lsk_authorities, if v.lsk_authorities == 1 { "y" } else { "ies" });
            for s in &v.slots {
                let what = if s.slot == crate::crypto::keystore::DRIVE_SLOT { "drive (unclaimed blocks, KV, zones)".into() } else if cfg!(feature = "tcg") { alloc::format!("Opal row {}", s.slot) } else { alloc::format!("namespace {}", s.slot) };
                w!(o, "  slot {:<2} {what:<36} {}  {}  generation {}\n", s.slot, if s.loaded { "in RAM " } else { "wrapped" }, if s.pending { "sealed, pending  " } else if s.sealed { "sealed (password)" } else { "device key       " }, s.kgen);
            }
            o.push_str("key map (media LBAs; ranges before namespaces, the rest is the drive slot):\n");
            for e in &v.map {
                w!(o, "  {:>8} .. {:<8} slot {}\n", e.start, e.end, e.slot);
            }
        }
        #[cfg(not(feature = "encryption"))]
        o.push_str("no media keys: feature encryption not built\n");
    }

    fn sh_crypto_random(&self, n: usize, o: &mut ShellOut) {
        let mut b = [0u8; 64];
        self.rng.fill(&mut b[..n]);
        for x in &b[..n] {
            w!(o, "{x:02x}");
        }
        w!(o, "\n({n} bytes, ChaCha20, entropy: {})\n", self.rng.source().name());
        b.fill(0);
    }

    #[cfg(feature = "otp")]
    fn sh_otp(&self, o: &mut ShellOut) {
        use crate::otp::*;
        let otp = &self.nvme.otp;
        let (cfg, locks) = (otp.config(), otp.word(W_LOCKS));
        w!(o, "lifecycle {:?}  debug interfaces {}\n", otp.lifecycle(), if self.debug_allowed() { "open" } else { "locked" });
        w!(o, "config 0x{cfg:08x}: secure boot {}  debug lock {}  rollback protection {}  ROTPK0 revoked {}  ROTPK1 revoked {}\n", yn(cfg & CFG_SECURE_BOOT), yn(cfg & CFG_DEBUG_LOCK), yn(cfg & CFG_ROLLBACK), yn(cfg & CFG_REVOKE0), yn(cfg & CFG_REVOKE1));
        w!(o, "locks 0x{locks:02x}: config {} rotpk0 {} rotpk1 {} uid {} uds {} oem {}\n", yn(locks & LOCK_CONFIG), yn(locks & LOCK_ROTPK0), yn(locks & LOCK_ROTPK1), yn(locks & LOCK_UID), yn(locks & LOCK_UDS), yn(locks & LOCK_OEM));
        for s in 0..2 {
            let h = otp.rotpk_hash(s);
            if h.iter().any(|b| *b != 0) {
                w!(o, "ROTPK{s} hash {:02x}{:02x}{:02x}{:02x}...\n", h[0], h[1], h[2], h[3]);
            } else {
                w!(o, "ROTPK{s} hash blank\n");
            }
        }
        w!(o, "minimum security version {}\n", otp.min_svn());
        let st = otp.stats();
        w!(o, "programmed {} words, {} fuses blown, {} rejected\n", st.programs, st.bits_blown, st.rejected);
    }

    #[cfg(feature = "rot")]
    fn sh_rot(&self, o: &mut ShellOut) {
        let b = self.rot_boot_record();
        w!(o, "boot {:?}: slot {}  SVN {}{}\n", b.status, b.slot, b.svn, if b.golden { "  (golden factory image)" } else { "" });
        w!(o, "firmware hash {:02x}{:02x}{:02x}{:02x}...  signer key hash {:02x}{:02x}{:02x}{:02x}...\n", b.fw_hash[0], b.fw_hash[1], b.fw_hash[2], b.fw_hash[3], b.key_hash[0], b.key_hash[1], b.key_hash[2], b.key_hash[3]);
        let s = self.rot_stats();
        w!(o, "boots {}  verifications {}  failures {}  commit rejects {}  fallbacks {}  SVN burns {}  attestations {}\n", s.boots, s.verifications, s.failures, s.commit_rejects, s.fallbacks, s.svn_burns, s.attestations);
    }

    #[cfg(feature = "zns")]
    fn sh_zrwa(&self, o: &mut ShellOut) {
        let v = self.nvme.zns.zrwa_view();
        if v.is_empty() {
            return w!(o, "no zone has a random write area ({} resources, window {}+{} blocks); open one with ZRWAA\n", ZNS_MAX_ZRWA, ZNS_ZRWAS, ZNS_ZRWAFG);
        }
        w!(o, "{} of {} windows in use (size {} blocks: {} window + {} implicit flush region)\n", v.len(), ZNS_MAX_ZRWA, ZNS_ZRWAS + ZNS_ZRWAFG, ZNS_ZRWAS, ZNS_ZRWAFG);
        for (z, wp, filled, size) in v {
            w!(o, "  zone {z:<3} write pointer {wp:>3}  window covers {wp}..{}  {filled} of {size} blocks written\n", wp + u64::from(size));
        }
    }

    #[cfg(feature = "streams")]
    fn sh_streams(&self, o: &mut ShellOut) {
        let (mine, n, rows) = self.dir_view();
        w!(o, "Streams: {} on this controller, enabled on {n} controller(s)\n", if mine { "enabled" } else { "disabled" });
        if rows.is_empty() {
            return o.push_str("no namespace has streams allocated\n");
        }
        for (ns, alloc, open, blocks) in rows {
            w!(o, "  nsid {ns}: {alloc} allocated, {open} open, {blocks} blocks written\n");
        }
    }

    #[cfg(feature = "tcg")]
    fn sh_opal(&self, a: &[&str], o: &mut ShellOut) {
        if a.first() == Some(&"locks") {
            return self.sh_opal_locks(o);
        }
        let (active, session, rows, users) = self.opal.view();
        w!(o, "Opal locking SP {}  session {}  {users} user(s) enabled  SID authentication {}\n", if active { "active" } else { "not active (manufactured)" }, if session { "open" } else { "none" }, if self.opal.sid_blocked() { "BLOCKED until power cycle" } else { "allowed" });
        for (i, r) in rows {
            w!(o, "  range {i:<2} ns {} start {} len {}  read lock {}/{}  write lock {}/{}  lock on reset {}\n", r.nsid, r.start, r.len, locked_word(r.rl), if r.rle { "enabled" } else { "off" }, locked_word(r.wl), if r.wle { "enabled" } else { "off" }, if r.lor { "yes" } else { "no" });
        }
    }

    /// `opal locks`: every locking row that is a namespace's global row or has a range or a lock, with the namespace it is bound to.
    #[cfg(feature = "tcg")]
    fn sh_opal_locks(&self, o: &mut ShellOut) {
        let (active, session, _, _) = self.opal.view();
        w!(o, "Opal {}  session {}  transaction {}\n", if active { "active" } else { "not active" }, if session { "open" } else { "none" }, if self.opal.txn_open() { "OPEN (uncommitted changes)" } else { "none" });
        for i in 0..crate::opal::ROWS {
            let Some((r, global)) = self.opal.lock_row(i) else { break };
            if global.is_none() && r.len == 0 && !(r.rle || r.wle || r.rl || r.wl) {
                continue;
            }
            match global {
                Some(ns) => w!(o, "  row {i:<2} global of ns {ns}"),
                None => w!(o, "  row {i:<2} range ns {} [{}, +{}]", r.nsid, r.start, r.len),
            }
            w!(o, "  read {}/{}  write {}/{}{}\n", locked_word(r.rl), on_off(r.rle), locked_word(r.wl), on_off(r.wle), if r.lor { "  lock on reset" } else { "" });
        }
    }

    #[cfg(feature = "nswp")]
    fn sh_nswp(&self, o: &mut ShellOut) {
        let mut any = false;
        for n in 1..=crate::nvme::num_namespaces(self.nvme.version) {
            if self.ns_active_csi(n).is_none() {
                continue;
            }
            any = true;
            let s = match self.nvme.nswp.get(n) {
                crate::nswp::WP_NONE => "not protected",
                crate::nswp::WP_PROTECT => "write protected",
                crate::nswp::WP_UNTIL_POWER_CYCLE => "protected until power cycle",
                _ => "permanently protected",
            };
            w!(o, "  nsid {n}: {s}\n");
        }
        if !any {
            o.push_str("no active namespaces\n");
        }
        w!(o, "commands refused: {}\n", self.nswp_denied());
    }

    #[cfg(feature = "pi")]
    fn sh_pi(&self, o: &mut ShellOut) {
        for n in 1..=crate::nvme::num_namespaces(self.nvme.version) {
            if self.ns_active_csi(n).is_none() {
                continue;
            }
            let f = self.ns_fmt(n);
            if f.pit == 0 && f.ms() == 0 {
                w!(o, "  nsid {n}: LBAF {}  no metadata, no PI\n", f.lbaf);
            } else {
                let at = if f.ext { "extended LBAs" } else { "separate buffer" };
                w!(o, "  nsid {n}: LBAF {}  {} bytes metadata per block ({at})  PI type {}{}\n", f.lbaf, f.ms(), f.pit, if f.pit != 0 { if f.pil_last { " (last 8 bytes)" } else { " (first 8 bytes)" } } else { "" });
            }
        }
    }

    #[cfg(feature = "virt")]
    fn sh_virt(&self, o: &mut ShellOut) {
        let (vq, vi, sec) = self.virt_view();
        w!(o, "primary: {vq} VQ resources, {vi} VI resources assigned to it\n");
        for (id, on, q, i, x) in sec {
            w!(o, "  secondary {id}: {}  VQ {q}  VI {i}  cross-controller resets {x}\n", if on { "online" } else { "offline" });
        }
    }

    #[cfg(feature = "pmr")]
    fn sh_pmr(&self, a: &[&str], o: &mut ShellOut) {
        use crate::pmr::*;
        match a.first().copied() {
            Some("flush") => {
                self.pmr_flush();
                return o.push_str("flushed: everything written is persistent\n");
            }
            Some("lossy") => match a.get(1).copied() {
                Some("on") => self.pmr_set_lossy(true),
                Some("off") => self.pmr_set_lossy(false),
                _ => return o.push_str("usage: pmr lossy on|off\n"),
            },
            Some(_) => return o.push_str("usage: pmr | pmr flush | pmr lossy on|off\n"),
            None => {}
        }
        let (ctl, sts, msc) = (self.reg_read32(REG_PMRCTL), self.reg_read32(REG_PMRSTS), self.reg_read32(REG_PMRMSCL));
        w!(o, "PMR {} KiB  {}  {}  memory space {}{}\n", PMR_SIZE / 1024, if ctl & PMRCTL_EN != 0 { "enabled" } else { "disabled" }, if sts & PMRSTS_NRDY != 0 { "not ready" } else { "ready" }, if msc & PMRMSC_CMSE != 0 { "enabled" } else { "off" }, if sts & PMRSTS_CBAI != 0 { "  (base address invalid)" } else { "" });
        w!(o, "writes {}  (a write is persistent after a read of the region or `pmr flush`; power loss {})  not yet persistent: {}\n", if self.pmr_stats().mmio_writes > 0 { "seen" } else { "none" }, if self.nvme.pmr.lossy() { "loses the rest" } else { "loses nothing (writes are durable at once)" }, self.pmr_unflushed());
        let s = self.pmr_stats();
        w!(o, "mmio reads {}  writes {}  flushes {}  lost writes {} ({} bytes)  backing errors {}\n", s.mmio_reads, s.mmio_writes, s.flushes, s.lost_writes, s.lost_bytes, s.backing_errors);
    }

    /// `ns create <blocks> [shared] [group N]`, or `ns create <bytes> kv`
    async fn sh_ns_create_opts(&self, blocks: u64, rest: &[&str], o: &mut ShellOut) {
        if rest == ["kv"] {
            // the key-value namespace: the number is its capacity in bytes of keys + values
            match self.ns_create_kv(blocks).await {
                Ok(n) => w!(o, "created key-value namespace {n} ({blocks} bytes of keys + values, {})\n", crate::kv::KV_BACKEND),
                Err(s) => w!(o, "create failed: {s}\n"),
            }
            return;
        }
        let (mut shared, mut group) = (false, 0u32);
        let mut it = rest.iter();
        while let Some(w_) = it.next() {
            match *w_ {
                "shared" => shared = true,
                "group" => match it.next().and_then(|s| num(s)) {
                    Some(g) => group = g as u32,
                    None => return o.push_str("usage: ns create <blocks> [shared] [group N] | ns create <bytes> kv | ns create zns\n"),
                },
                _ => return o.push_str("usage: ns create <blocks> [shared] [group N] | ns create <bytes> kv | ns create zns\n"),
            }
        }
        let mut d = crate::ns::build_ns_create_data(blocks, blocks);
        if shared {
            d[30] = 1;
        }
        d[92..96].copy_from_slice(&group.to_le_bytes());
        let buf = self.admin_buf();
        self.host_copy_in(buf, &d);
        let c = self.admin(AdminCmd::ns_create(buf)).await;
        if c.status.is_success() {
            w!(o, "created namespace {} ({blocks} blocks{}{}); `ns attach {}` to expose it\n", c.dw0, if shared { ", shareable" } else { "" }, if group != 0 { " , ANA group set" } else { "" }, c.dw0);
        } else {
            w!(o, "create failed: {}\n", c.status);
        }
    }
}

#[cfg(feature = "otp")]
fn yn(v: u32) -> &'static str {
    if v != 0 { "yes" } else { "no" }
}

#[cfg(feature = "tcg")]
fn locked_word(v: bool) -> &'static str {
    if v { "locked" } else { "unlocked" }
}

// ---- the rest: `cmp`, `wl`, `gcstat`, `cut`, `fault`, `ctl`, `events`, `export`, `expect`, `heap` (and the live part of `mem`).
// `cut` cannot power-cycle the drive itself (a power cycle consumes the controller): it records a request; the shell session ends when it is due
// (checked when a command line has finished) and whoever owns the drive (`src/bin/shell.rs`, a test) takes it with `Ssd::cut_take` and calls `power_cycle`.


/// A pending power-cut request.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Cut {
    None,
    Now,
    /// When the controller's write count reaches this total.
    Writes(u64),
    /// At this time (ns of virtual time).
    At(u64),
}

/// The command set an Identify argument names.
fn csi_of(s: &str) -> Option<u8> {
    Some(match s {
        "nvm" => CSI_NVM,
        "kv" => CSI_KV,
        "zns" => CSI_ZNS,
        "slm" => CSI_SLM,
        "compute" | "cp" => CSI_COMPUTE,
        _ => return u8::try_from(num(s)?).ok(),
    })
}

/// A command set's name.
fn csi_name(csi: u8) -> &'static str {
    match csi {
        CSI_NVM => "NVM",
        CSI_KV => "key value",
        CSI_ZNS => "zoned",
        CSI_SLM => "subsystem local memory",
        CSI_COMPUTE => "computational programs",
        _ => "unknown",
    }
}

/// An NVMe-style version dword, shown as major.minor.tertiary.
struct Ver(u32);

impl Display for Ver {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}.{}.{}", self.0 >> 16, self.0 >> 8 & 0xFF, self.0 & 0xFF)
    }
}

/// The word for a `Media::block_state` letter.
fn block_state_name(c: char) -> &'static str {
    match c {
        'F' => "free",
        'O' => "open",
        'U' => "full",
        'B' => "bad",
        _ => "?",
    }
}

const NO_FTL: &str = "media busy (a flash operation is in flight): try again\n";

impl Ssd {

    // ---- cmp ----

    async fn sh_cmp(&self, a: &[&str], o: &mut ShellOut) {
        let usage = "usage: cmp <nsid> <lba> <n> <hexbyte|inc|zero>   (compares with what `write ... <pattern> <n>` stores)\n";
        let (Some(nsid), Some(lba), Some(n), Some(p)) = (a.first().and_then(|s| num(s)), a.get(1).and_then(|s| num(s)), a.get(2).and_then(|s| num(s)), a.get(3)) else { return o.push_str(usage) };
        let pat = match *p {
            "zero" => Pat::Byte(0),
            "rand" => return o.push_str("rand cannot be compared: the bytes are not reproducible\n"),
            s => match pattern(s) {
                Some(p) => p,
                None => return o.push_str(usage),
            },
        };
        let Some(buf) = self.shell_buf() else { return o.push_str("no host memory left for the shell buffer\n") };
        if n == 0 || n > u64::from(BUF_BLOCKS) {
            return w!(o, "n must be 1..{BUF_BLOCKS}\n");
        }
        let len = n as usize * PAGE_SIZE;
        self.host_fill(buf, len, 0xEE);
        let st = self.execute_ns(Op::Read, nsid as u32, lba, n as u32, buf).await;
        self.shell.buf_len.set(len);
        if st != Status::Success {
            return w!(o, "read failed: {st}\n");
        }
        let (mut bad, mut first) = (0usize, None);
        self.host_with(buf, len, |s| {
            for (i, &x) in s.iter().enumerate() {
                let want = match pat {
                    Pat::Byte(b) => b,
                    _ => i as u8, // `inc`: the index in the whole transfer, as `write` fills it
                };
                if x != want {
                    bad += 1;
                    if first.is_none() {
                        first = Some((i, x, want));
                    }
                }
            }
        });
        match first {
            None => w!(o, "ns {nsid} lba {lba} n {n}: all {len} bytes match\n"),
            Some((i, got, want)) => w!(o, "ns {nsid} lba {lba} n {n}: {bad} of {len} bytes differ; first at byte {i} (lba {}, offset {}): read {got:#04x}, expected {want:#04x}\n  (`hexdump {} 64` shows it)\n", lba + (i / PAGE_SIZE) as u64, i % PAGE_SIZE, i & !15),
        }
    }

    // ---- wl ----

    /// The wear-levelling part of `wear` (whose caller has already said when the media does not report wear): the coldest blocks,
    /// whether a static move is due, and the moves so far.
    fn wl_lines(&self, o: &mut ShellOut) {
        let Some(ftl) = self.ftl.try_get() else { return o.push_str(NO_FTL) };
        let mut cold = [(u32::MAX, 0usize); 3];
        let mut hi = None::<u32>;
        for gb in 0..TOTAL_BLOCKS {
            let Some((pe, bad)) = ftl.block_info(gb) else { break };
            if bad {
                continue;
            }
            hi = Some(hi.map_or(pe, |h| h.max(pe)));
            if pe < cold[2].0 {
                cold[2] = (pe, gb);
                cold.sort_unstable_by_key(|t| t.0);
            }
        }
        let Some(hi) = hi else { return }; // no usable block (`wear` said so)
        let lo = cold[0].0;
        o.push_str("coldest:");
        for (pe, gb) in cold.iter().filter(|t| t.0 != u32::MAX) {
            let st = ftl.block_state(*gb).map_or('?', |s| s.0);
            w!(o, "  block {gb} ({pe}x, {st})");
        }
        o.push_str("\n");
        let s = ftl.stats();
        w!(o, "static wear levelling moves a cold block when the spread reaches {WL_DELTA} (at most every {WL_ERASE_INTERVAL} erases): {}\n", if hi - lo >= WL_DELTA { "due" } else { "not due" });
        w!(o, "runs so far {}  pages moved {}\n", s.wl_runs, s.wl_pages_moved);
    }

    // ---- gcstat ----

    // ---- nand, heap ----

    fn sh_nand(&self, o: &mut ShellOut) {
        let Some(m) = self.ftl.try_get() else { return o.push_str(NO_FTL) };
        let has_nand = match m.backend() {
            (media, Some(nand)) => {
                w!(o, "backend: {media} over {nand}\n");
                true
            }
            (media, None) => {
                w!(o, "backend: {media}\n");
                false
            }
        };
        w!(o, "{} dies  {} blocks of {} pages of {} bytes  ({} KiB)\n", NUM_DIES, TOTAL_BLOCKS, PAGES_PER_BLOCK, PAGE_SIZE, TOTAL_PAGES * PAGE_SIZE / 1024);
        if !has_nand {
            return; // no flash, no controller counters
        }
        let n = m.nand_stats();
        w!(o, "page reads {}  programs {}  erases {}\n", n.page_senses, n.page_progs, n.block_erases);
        w!(o, "ECC corrected {} pages, {} bits  read retries {}  uncorrectable {}\n", n.ecc_corrected_pages, n.ecc_corrected_bits, n.read_retries, n.uncorrectable);
        w!(o, "program fails {}  erase fails {}  bad blocks {}\n", n.program_fails, n.erase_fails, n.bad_blocks);
        let per = n.ecc_corrected_bits.checked_div(n.ecc_corrected_pages).unwrap_or(0);
        w!(o, "average {per} corrected bits per corrected page\n");
    }

    /// The `heap:` part of `mem`: the counting allocator's totals, when one is installed.
    fn sh_heap(o: &mut ShellOut) {
        use crate::heapstat;
        if !heapstat::installed() {
            return o.push_str("heap: no counting allocator installed (wrap the global allocator in heapstat::Counting)\n");
        }
        let h = heapstat::read();
        w!(o, "heap: allocations {}  frees {}  live {} blocks, {} bytes  peak {} bytes\n", h.allocs, h.frees, h.allocs.saturating_sub(h.frees), h.live_bytes, h.peak_bytes);
        w!(o, "allocations since `mem mark`: {}\n", h.since_mark);
    }

    // ---- qd ----

    // ---- cut ----

    fn sh_cut(&self, a: &[&str], o: &mut ShellOut) {
        let usage = "usage: cut now | cut after <n> writes | cut in <ms> | cut cancel | cut status\n";
        let now = now_ns();
        let plan = match (a.first().copied(), a.get(1).and_then(|s| num(s))) {
            (Some("now"), _) => Cut::Now,
            (Some("after"), Some(n)) if a.get(2) == Some(&"writes") && n > 0 => Cut::Writes(self.fw.stats.borrow().writes + n),
            (Some("in"), Some(ms)) => Cut::At(now + ms * 1_000_000),
            (Some("cancel"), _) => {
                self.shell.cut.set(Cut::None);
                return o.push_str("power cut cancelled\n");
            }
            (Some("status") | None, _) => {
                return match self.shell.cut.get() {
                    Cut::None => o.push_str("no power cut requested\n"),
                    Cut::Now => o.push_str("power cut requested now: the session ends after this line\n"),
                    Cut::Writes(t) => w!(o, "power cut when the write count reaches {t} (now {})\n", self.fw.stats.borrow().writes),
                    Cut::At(t) => w!(o, "power cut at {} (now {})\n", Dur(t), Dur(now)),
                };
            }
            _ => return o.push_str(usage),
        };
        self.shell.cut.set(plan);
        match plan {
            Cut::Now => o.push_str("power cut requested: the session ends when this line is done, then the owner of the drive power-cycles it\n"),
            Cut::Writes(t) => w!(o, "power cut when {t} writes have completed (checked at the end of each line)\n"),
            Cut::At(t) => w!(o, "power cut at {}\n", Dur(t)),
            Cut::None => {}
        }
    }

    /// Is a requested power cut due?  (Evaluated at the end of a command line.)
    pub fn cut_due(&self) -> bool {
        match self.shell.cut.get() {
            Cut::None => false,
            Cut::Now => true,
            Cut::Writes(t) => self.fw.stats.borrow().writes >= t,
            Cut::At(t) => now_ns() >= t,
        }
    }

    /// If a requested power cut is due, clear it and return true: the caller power-cycles the drive (`Ssd::power_cycle`).
    pub fn cut_take(&self) -> bool {
        let due = self.cut_due();
        if due {
            self.shell.cut.set(Cut::None);
        }
        due
    }

    // ---- fault ----

    fn sh_fault(&self, a: &[&str], o: &mut ShellOut) {
        let usage = "usage: fault read <die> [n] | fault prog <die> [n] | fault erase <die>\n";
        let (Some(kind), Some(die)) = (a.first().copied(), a.get(1).and_then(|s| num(s))) else { return o.push_str(usage) };
        let n = a.get(2).and_then(|s| num(s)).unwrap_or(1).clamp(1, 16) as usize;
        let die = die as usize;
        if die >= NUM_DIES {
            return w!(o, "die {die}: the drive has {NUM_DIES}\n");
        }
        let Some(mut ftl) = self.ftl.try_get() else { return o.push_str(NO_FTL) };
        match kind {
            "prog" => {
                let mut done = 0;
                for want in ['O', 'F'] {
                    for b in 0..BLOCKS_PER_DIE {
                        if done == n {
                            break;
                        }
                        let gb = die * BLOCKS_PER_DIE + b;
                        if ftl.block_state(gb).map(|s| s.0) == Some(want) {
                            ftl.inject_program_fail(gb);
                            w!(o, "block {gb} ({}): the next program fails\n", if want == 'O' { "open" } else { "free" });
                            done += 1;
                        }
                    }
                }
                if done == 0 {
                    o.push_str("no open or free block on that die\n");
                }
            }
            "read" => {
                let (mut done, mut scanned) = (0, 0u32);
                for lba in 0..LOGICAL_BLOCKS as u32 {
                    if done == n || scanned > 1 << 18 {
                        break;
                    }
                    scanned += 1;
                    let Some(ppn) = ftl.lookup(lba) else { continue };
                    if ppn as usize / PAGES_PER_BLOCK / BLOCKS_PER_DIE != die {
                        continue;
                    }
                    ftl.inject_read_errors(ppn, (ECC_T + 8) as u16); // beyond what the ECC corrects
                    w!(o, "lba {lba} (page {ppn}): {} bit errors until its block is erased\n", ECC_T + 8);
                    done += 1;
                }
                if done == 0 {
                    o.push_str("no mapped page found on that die (write some data first)\n");
                }
            }
            "erase" => o.push_str("erase failures: the media model has no erase-fail injection\n"),
            _ => o.push_str(usage),
        }
    }

    // ---- ctl ----

    fn sh_ctl(&self, o: &mut ShellOut) {
        use crate::subsystem::{CNTLIDS, DYNAMIC_SLOTS, MAX_CONTROLLERS};
        let sub = &self.sub;
        w!(o, "{} controller(s) in the subsystem:\n", sub.controller_count());
        for ix in (0..MAX_CONTROLLERS).filter(|&i| sub.present(i)) {
            let cn = CNTLIDS[ix];
            let kind = if ix < DYNAMIC_SLOTS { if ix == 0 { "primary" } else { "additional" } } else { "SR-IOV secondary" };
            w!(o, "  cntlid {cn} ({kind}){}\n    namespaces:", if ix == self.cix { " <- this shell" } else { "" });
            let mut any = false;
            for e in sub.ns.list().iter().filter(|e| e.on(ix)) {
                w!(o, " {}", e.nsid);
                any = true;
            }
            if !any {
                o.push_str(" none");
            }
            o.push_str("\n    ANA:");
            for g in 1..=crate::ana::ANA_GROUPS as u32 {
                let st = self.ana_state(cn, g).unwrap_or(0);
                w!(o, " g{g}={}", match st {
                    1 => "optimized",
                    2 => "non-optimized",
                    3 => "inaccessible",
                    4 => "loss",
                    0xF => "change",
                    _ => "?",
                });
            }
            o.push_str("\n");
            if ix == self.cix {
                let (sq, cq) = self.queue_counts();
                w!(o, "    I/O queues {sq} SQ / {cq} CQ, NVMe {}, in flight {}\n", self.nvme.version.name(), self.fw.inflight.get());
            }
        }
    }

    // ---- events ----

    fn sh_events(&self, o: &mut ShellOut) {
        let (queued, masked) = self.aer_pending();
        w!(o, "Asynchronous Event Request commands waiting: {}  events queued: {queued}  masked types: {masked:#04x}\n", self.aer_outstanding());
        for (i, ev) in self.nvme.aer_events.borrow().iter().enumerate() {
            let ty = ev & 7;
            let name = match ty {
                0 => "error",
                1 => "smart/health",
                2 => "notice",
                6 => "I/O command set",
                7 => "vendor",
                _ => "?",
            };
            w!(o, "  {}: type {ty} ({name}) info {:#04x} log page {:#04x}\n", i + 1, (ev >> 8) & 0xFF, (ev >> 16) & 0xFF);
        }
        if queued == 0 {
            o.push_str("  no event is waiting for an Asynchronous Event Request\n");
        }
    }

    // ---- export ----

    fn sh_export(&self, a: &[&str], o: &mut ShellOut) {
        let Some(now) = self.snap_now() else { return o.push_str(NO_FTL) };
        let mut j = ShellOut::new();
        w!(&mut j, "{{\"time_ns\":{},\"controller\":{},\"counters\":{{", now_ns(), self.cntlid());
        for (i, v) in now.iter().enumerate() {
            w!(&mut j, "{}\"{}\":{v}", if i > 0 { "," } else { "" }, snap_name(i));
        }
        j.push_str("}");
        if let Some(then) = self.shell.snap.get() {
            j.push_str(",\"since_snapshot\":{");
            for (i, (n, t)) in now.iter().zip(then.iter()).enumerate() {
                w!(&mut j, "{}\"{}\":{}", if i > 0 { "," } else { "" }, snap_name(i), i128::from(*n) - i128::from(*t));
            }
            j.push_str("}");
        }
        j.push_str(",\"namespaces\":[");
        for (i, e) in self.sub.ns.list().iter().enumerate() {
            w!(&mut j, "{}{{\"nsid\":{},\"blocks\":{},\"shared\":{},\"ana_group\":{}}}", if i > 0 { "," } else { "" }, e.nsid, e.nsze, e.shared, self.ana_group_of(e.nsid));
        }
        j.push_str("]}\n");
        match a.first() {
            None => o.push_str(j.as_str()),
            #[cfg(feature = "std")]
            Some(path) => match std::fs::write(path, j.as_str()) {
                Ok(()) => w!(o, "wrote {} bytes to {path}\n", j.as_str().len()),
                Err(e) => w!(o, "{path}: {e}\n"),
            },
            #[cfg(not(feature = "std"))]
            Some(_) => o.push_str("export <file> needs the std feature; `export` prints the JSON\n"),
        }
        if j.is_truncated() {
            o.push_str("(the JSON did not fit the output buffer and is cut)\n");
        }
    }

    // ---- expect ----

    fn sh_expect_tally(&self, a: &[&str], o: &mut ShellOut) {
        if a.first() == Some(&"reset") {
            self.shell.expect.set((0, 0));
            return o.push_str("expect tally cleared\n");
        }
        if !a.is_empty() {
            return o.push_str("usage: expect [!]<text> : <command...> | expect | expect reset\n");
        }
        let (p, f) = self.shell.expect.get();
        w!(o, "expect: {p} passed, {f} failed{}\n", if f == 0 { "" } else { "  <- FAILED" });
    }

    /// `expect [!]<text> : <command>`: run the command and check its output.
    async fn sh_expect(&self, tail: &str, o: &mut ShellOut) {
        let usage = "usage: expect [!]<text> : <command...>   (the text may not contain ` : `)\n";
        let Some((needle, cmd)) = tail.split_once(" : ") else { return o.push_str(usage) };
        let (needle, cmd) = (needle.trim(), cmd.trim());
        let (neg, needle) = match needle.strip_prefix('!') {
            Some(n) => (true, n.trim()),
            None => (false, needle),
        };
        if needle.is_empty() || cmd.is_empty() {
            return o.push_str(usage);
        }
        let mut t = ShellOut::new();
        self.shell_exec_one(cmd, &mut t).await;
        let found = t.as_str().contains(needle);
        let (p, f) = self.shell.expect.get();
        if found != neg {
            self.shell.expect.set((p + 1, f));
            w!(o, "PASS  `{cmd}` {} `{needle}`\n", if neg { "lacks" } else { "has" });
        } else {
            self.shell.expect.set((p, f + 1));
            w!(o, "FAIL  `{cmd}` {} `{needle}`; its output:\n{}", if neg { "has" } else { "lacks" }, t.as_str());
        }
    }

    // ---- live memory (the second half of `mem`) ----

    fn mem_live(&self, o: &mut ShellOut) {
        o.push_str("live use:\n");
        let used = HOST_MEM_SIZE.saturating_sub(self.host_alloc_left());
        w!(o, "  host RAM model {} of {} KiB handed out\n", used / 1024, HOST_MEM_SIZE / 1024);
        w!(o, "  PRP pool pages free {} of {PRP_POOL_PAGES}  walks {}  list fetches {}\n", self.prp_pool_free(), self.prp_stats().walks, self.prp_stats().list_fetches);
        #[cfg(feature = "cs")]
        w!(o, "  compute: {} parked Execute completions\n", self.nvme.cs.parked.borrow().len());
        #[cfg(feature = "pmr")]
        w!(o, "  PMR: {} writes not yet durable\n", self.pmr_unflushed());
        w!(o, "  commands tracked in flight {} of {}\n", self.shell.infl.borrow().iter().flatten().count(), INFL_N);
    }
}

/// Every built-in command: (name, one-line help).  `help` sorts them by name; registered commands (`shell_register`) come on top.
const COMMANDS: &[(&str, &str)] = &[
    ("help", "list commands"),
    ("status", "one-screen summary"),
    ("version", "firmware and NVMe revision"),
    ("board", "the board the firmware runs on: target, clock, host link and the backends wired in (media, NAND, GC, DMA, NOR, compute)"),
    ("uptime", "time since power-up"),
    ("smart", "SMART / health information"),
    ("temp", "temperature, source, thresholds; `temp set <K>|off` overrides the reading"),
    ("errors", "[n] last error log entries"),
    ("fw", "firmware slots; `fw confirm`, `fw activate <slot>`"),
    ("boot", "boot state (trial / revert)"),
    ("nor", "NOR flash persistence: the flash backend and counters; `nor flush`, `nor shutdown`"),
    ("ns", "[wp | create | delete | attach | detach]: namespaces: allocation, attachment, free space; `wp` their write protection"),
    ("topology", "NVM subsystem: controllers, shared resources, namespace attachment"),
    ("ana", "asymmetric namespace access: `ana` shows, `ana <cntlid> <group> opt|nonopt|inacc|loss|change` sets"),
    ("queues", "the admin and I/O queues (size, outstanding and tracked commands, CQ, priority and commands served), commands in flight, the oldest one, PRP pool"),
    ("features", "[get <fid|name> [sel] | set <fid|name> <value> [save]]: current values; Get / Set Features"),
    ("ftl", "flash translation layer: the media, NAND driver and GC policy backends, free blocks and wear"),
    ("log", "<lid hex> [bytes]: a log page, decoded for 01 (errors) 02 (SMART) 03 (firmware slots), hex dump otherwise; with a byte count always a hex dump"),
    ("tasks", "supervised services"),
    #[cfg(feature = "uart")]
    ("uart", "UART configuration and counters"),
    #[cfg(feature = "usb")]
    ("usb", "USB console state and counters"),
    #[cfg(feature = "telnet")]
    ("telnet", "telnet console state and counters"),
    #[cfg(feature = "log-text")]
    ("dmesg", "[n]: the text log (info and above); `dmesg level <trace|debug|info|warn|error>`, `dmesg clear`"),
    ("watchdog", "watchdog feeding: feeds, withheld feeds, stuck command"),
    ("stats", "host I/O counts, bytes, latency (avg / max)"),
    ("power", "power state, APST transitions, wake-ups, residency"),
    #[cfg(feature = "pcie")]
    ("pcie", "link speed / width, bandwidth, counters"),
    #[cfg(feature = "fdp")]
    ("fdp", "Flexible Data Placement: configuration, per handle usage"),
    ("debug", "[args] developer hook (empty stub for now)"),
    ("mem", "[mark | reset]: memory sizes, live use, heap counters (`mark`: count from now; `reset`: clear the peak)"),
    ("config", "compile-time geometry, limits and Cargo features"),
    #[cfg(feature = "smbus")]
    ("smbus", "SMBus / I2C addresses, bus owner, frame counters"),
    #[cfg(feature = "hmb")]
    ("hmb", "Host Memory Buffer: state, hit / miss counters"),
    #[cfg(feature = "rsv")]
    ("rsv", "[nsid] reservations: holders, registrants, counters"),
    ("gc", "[run]: garbage collection: policy and thresholds, blocks per die, cheapest victim, counters, write amplification; `run` does one pass"),
    ("aer", "async event requests waiting, events queued, masked types"),
    #[cfg(feature = "zns")]
    ("zones", "[n | changed | die | zrwa] zone states and write pointers; changed lists; die placement; random write areas"),
    #[cfg(feature = "tcp")]
    ("crypto", "[keys | random [n] | opal [locks|mbr|block-sid confirm|psid-revert <psid> confirm] | otp | rot | auth ...]: cryptography: the backends in use (cipher engine, random generators and their entropy, hash / MAC / KDF / key wrap, signatures), the media keys and key map; `opal`, `otp` and `rot` are the Opal, fuse array and root of trust views; `auth` sets the fabrics DH-HMAC-CHAP secrets"),
    ("fabrics", "[reset | allow any|list|add <hostnqn>|del <hostnqn> | digest header|data on|off] NVMe-oF state: subsystem NQN, transports, the open association, TCP counters; with arguments the connection policy"),
    #[cfg(all(feature = "tcp", feature = "host"))]
    ("tcp", "[conns|stats|discover|close <id|all>|selftest confirm [hdgst] [ddgst]] NVMe/TCP connections, counters, the discovery log, close, loopback self test (which includes discovery)"),
    #[cfg(feature = "kv")]
    ("kv", "key value store: counters; put|putx|putp|get|del|exists|list|fill|clear|bench"),
    #[cfg(feature = "cs")]
    ("slm", "[stats|read|write|fill|copy|bench] the subsystem local memory namespace (NSID 3): backend, size and counters; Memory Read / Write / Fill / Copy; bench: their speed at queue depth 1"),
    #[cfg(feature = "cs")]
    ("compute", "[queue|set|prog|run|selftest] computational programs, range sets and counters (the local memory is `slm`); `compute` alone shows the state, `queue` the parked Execute commands, `compute selftest` runs the programs"),
    ("dma", "DMA copy backend; engine transfers, bytes, errors"),
    #[cfg(feature = "sanitize")]
    ("sanitize", "sanitize status; `sanitize start confirm` runs a block erase (destroys all data)"),
    ("reset", "ctrl | subsystem | stats: controller / NVM subsystem reset, clear counters"),
    ("panic", "the panic record found at boot (message, location, uptime, last log lines); `clear` erases it from flash"),
    ("powerfail", "power-fail signal (hold-up flush); `status`, `plp on|off`, `budget <us>`, `nssr confirm` (abrupt subsystem reset)"),
    ("inject", "faults: read-error <ppn> <bits>, program-fail <block>, zone ro|offline <n>, pcie <error>"),
    ("regs", "controller registers (CAP VS CC CSTS AQA ASQ ACQ) decoded"),
    ("identify", "ctrl [cmdset] | ns [nsid] | kv | zns | compute | slm | list: decoded Identify data of any namespace's command set"),
    ("cmds", "commands in flight"),
    ("lastcmd", "[n]: the last completed commands (I/O and admin)"),
    ("trace", "on [err] [op=x] [q=n] [ns=n] | off | filter | dump [n] [skip] | clear | record [on|off]: command records with phase times"),
    ("read", "<nsid> <lba> [n]: read blocks, show the first 64 bytes"),
    ("write", "<nsid> <lba> <hexbyte|inc|rand> [n] confirm"),
    ("hexdump", "[offset] [len]: the buffer of the last read"),
    ("verify", "<nsid> <lba> <n>: Verify, report failing LBAs"),
    ("fill", "<nsid> <lba> <n> <hexbyte|inc|rand> confirm"),
    ("trim", "<nsid> <lba> <n> confirm: deallocate"),
    ("bench", "<nsid> seq|rand r|w <secs> [confirm]: queue depth 1 load"),
    ("lat", "[reset]: read / write latency percentiles"),
    ("wear", "erase counts: distribution, most worn and coldest blocks, and whether static wear levelling is due"),
    ("scrub", "[pages] | reset: read pages to flag blocks for refresh"),
    ("selftest", "short | ext | abort: device self-test"),
    ("flr", "PCIe function level reset"),
    ("save", "persist to NOR now"),
    ("ratelimit", "show [nsid] | set <nsid> <iops> <kib_s> <burst_us>"),
    ("time", "clock and the timestamp feature"),
    ("dumpstate", "compact state for a bug report"),
    ("echo", "print the arguments"),
    ("repeat", "<n> <command...>: run a command n times (n <= 50)"),
    ("alias", "[name [command...]]: define or list aliases (`;` separates commands inside quotes)"),
    ("unalias", "<name>"),
    ("run", "<alias>: run an alias"),
    ("more", "<command...>: page long output (interactive sessions)"),
    ("cmp", "<nsid> <lba> <n> <hexbyte|inc|zero>: read and compare with the pattern `write` stores; first mismatch"),
    ("nand", "the media backend (the FTL, or another media) and the NAND driver under it, the geometry, and the flash controller's counters (reads, programs, erases, ECC, read retries, failures)"),
    ("cut", "now | after <n> writes | in <ms> | cancel | status: request a power cut (the owner of the drive power-cycles it)"),
    ("fault", "read <die> [n] | prog <die> [n]: make programs fail / pages unreadable on a die"),
    ("ctl", "every controller of the subsystem: kind, attached namespaces, ANA states"),
    ("events", "asynchronous events queued, requests waiting, masked types"),
    ("export", "[file]: counters, snapshot difference and namespaces as JSON"),
    ("expect", "[!]<text> : <command>: PASS when the output has (lacks) the text; `expect` shows the tally, `expect reset`"),
    ("lba", "<nsid> <lba>: where a block lives (die, channel, block, page) and its flash block's valid pages and erase count; unmapped or uncorrectable; with a metadata format its metadata, and the PI (guard checked against the data, application and reference tags)"),
    ("blocks", "[die] | bad: map of block states (F free, O open, U full, B bad) with valid pages and wear; `bad` lists the bad blocks"),
    #[cfg(feature = "zns")]
    #[cfg(feature = "streams")]
    ("streams", "Streams directive: enabled controllers, per-namespace streams and write counts"),
    #[cfg(feature = "pi")]
    ("pi", "protection information and metadata format per namespace"),
    #[cfg(feature = "virt")]
    ("virt", "SR-IOV: primary and secondary controllers, resource assignment"),
    #[cfg(feature = "pmr")]
    ("pmr", "Persistent Memory Region: state; `pmr flush`, `pmr lossy on|off`"),
    ("snap", "[a|b|c|clear]: take a counter snapshot (into slot a, b or c if given); `diff` shows what changed since"),
    ("diff", "[x y]: counters changed since `snap`, or between two of snap / a / b / c / now"),
    ("watch", "<n> <ms> <command...>: run a command n times, ms apart (n <= 20, ms <= 10000)"),
];

/// A command line cut into words, in a fixed buffer (quotes removed in place).
struct Words {
    buf: [u8; SHELL_LINE_MAX],
    rng: [(u8, u8); SHELL_WORDS_MAX],
    n: usize,
}

enum SplitError {
    LineTooLong,
    TooManyWords,
}

impl Words {
    fn push(&mut self, a: usize, b: usize) -> bool {
        if self.n == SHELL_WORDS_MAX {
            return false;
        }
        self.rng[self.n] = (a as u8, b as u8);
        self.n += 1;
        true
    }

    fn get(&self, i: usize) -> &str {
        let (a, b) = self.rng[i];
        core::str::from_utf8(&self.buf[a as usize..b as usize]).unwrap_or("")
    }
}

/// Split a line into words; double quotes group.
fn split(line: &str) -> Result<Words, SplitError> {
    if line.len() > SHELL_LINE_MAX {
        return Err(SplitError::LineTooLong);
    }
    let mut w = Words { buf: [0; SHELL_LINE_MAX], rng: [(0, 0); SHELL_WORDS_MAX], n: 0 };
    let (mut q, mut any) = (false, false);
    let (mut pos, mut start) = (0usize, 0usize);
    let mut tmp = [0u8; 4];
    for c in line.chars() {
        match c {
            '"' => {
                q = !q;
                any = true;
            }
            c if c.is_whitespace() && !q => {
                if any || pos > start {
                    if !w.push(start, pos) {
                        return Err(SplitError::TooManyWords);
                    }
                    start = pos;
                    any = false;
                }
            }
            c => {
                let b = c.encode_utf8(&mut tmp).as_bytes();
                w.buf[pos..pos + b.len()].copy_from_slice(b);
                pos += b.len();
            }
        }
    }
    if (any || pos > start) && !w.push(start, pos) {
        return Err(SplitError::TooManyWords);
    }
    Ok(w)
}

/// `300 K (27 C)`
struct Kc(u16);

impl Display for Kc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} K ({} C)", self.0, i32::from(self.0) - 273)
    }
}

/// `0d 00:01:02.345`
struct Dur(u64);

impl Display for Dur {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (ns, s) = (self.0, self.0 / 1_000_000_000);
        write!(f, "{}d {:02}:{:02}:{:02}.{:03}", s / 86400, s / 3600 % 24, s / 60 % 60, s % 60, ns / 1_000_000 % 1000)
    }
}

/// `Debug` text padded to a width (derived `Debug` ignores width).  Used by `zones` and `tasks`.
struct Pad<T>(T, usize);

impl<T: Debug> Display for Pad<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        struct Cnt<'a, 'b>(&'a mut fmt::Formatter<'b>, usize);
        impl Write for Cnt<'_, '_> {
            fn write_str(&mut self, s: &str) -> fmt::Result {
                self.1 += s.chars().count();
                self.0.write_str(s)
            }
        }
        let mut c = Cnt(f, 0);
        write!(c, "{:?}", self.0)?;
        for _ in c.1..self.1 {
            c.0.write_char(' ')?;
        }
        Ok(())
    }
}

#[cfg(feature = "pcie")]
fn pcie_error_by_name(n: &str) -> Option<crate::pcie::PcieError> {
    use crate::pcie::PcieError::*;
    Some(match n {
        "data-link" => DataLinkProtocol,
        "surprise-down" => SurpriseDown,
        "poisoned-tlp" => PoisonedTlp,
        "flow-control" => FlowControlProtocol,
        "timeout" => CompletionTimeout,
        "completer-abort" => CompleterAbort,
        "unexpected-completion" => UnexpectedCompletion,
        "overflow" => ReceiverOverflow,
        "malformed" => MalformedTlp,
        "ecrc" => Ecrc,
        "unsupported" => UnsupportedRequest,
        "receiver" => ReceiverError,
        _ => return None,
    })
}

/// Command categories shown by `help`: (name, heading, members).  Both the categories and the members of each are in name order (`categories_and_members_are_sorted` checks it).  A member that is not compiled in (or not registered) is left out.
const CATEGORIES: &[(&str, &str, &[&str])] = &[
    ("controller", "controller state and features:\n", &["ana", "ctl", "events", "fabrics", "features", "identify", "log", "ns", "queues", "ratelimit", "regs", "save", "topology", "virt"]),
    ("data", "data path and namespaces:\n", &["bench", "cmp", "compute", "fill", "hexdump", "kv", "lba", "pi", "read", "sanitize", "scrub", "slm", "streams", "trim", "verify", "write", "zones"]),
    ("firmware", "firmware and persistence:\n", &["boot", "fw", "nor"]),
    ("hardware", "transports and hardware:\n", &["fdp", "hmb", "pcie", "pmr", "rsv", "smbus", "tcp", "telnet", "uart", "usb"]),
    ("health", "health and performance:\n", &["aer", "blocks", "diff", "dma", "errors", "ftl", "gc", "lat", "nand", "power", "smart", "snap", "stats", "temp", "wear"]),
    ("security", "security and encryption:\n", &["crypto"]),
    ("shell", "the shell itself:\n", &["alias", "echo", "expect", "help", "more", "repeat", "run", "unalias", "watch"]),
    ("system", "system:\n", &["board", "config", "debug", "dumpstate", "export", "flr", "mem", "panic", "powerfail", "reset", "status", "tasks", "time", "uptime", "version", "watchdog"]),
    ("test", "fault injection and self-test:\n", &["cut", "fault", "inject", "selftest"]),
    ("trace", "command log and tracing:\n", &["cmds", "dmesg", "lastcmd", "trace"]),
];

/// The category of a command, if it is in one.
fn category_of(name: &str) -> Option<&'static str> {
    CATEGORIES.iter().find(|c| c.2.contains(&name)).map(|c| c.0)
}


/// A firmware revision as text.
fn rev_str(rev: &[u8; 8]) -> &str {
    core::str::from_utf8(rev).unwrap_or("?").trim()
}

impl Ssd {
    /// Add a shell command (or replace one of the same name).  `f` must not capture (it is a plain function
    /// pointer; a non-capturing closure coerces).  Returns false when all [`SHELL_CMDS_MAX`] slots are taken.
    pub fn shell_register(&self, name: &'static str, help: &'static str, f: ShellFn) -> bool {
        let mut c = self.shell.cmds.borrow_mut();
        let slot = c.iter().position(|e| matches!(e, Some(x) if x.0 == name)).or_else(|| c.iter().position(Option::is_none));
        match slot {
            Some(i) => {
                c[i] = Some((name, help, f));
                true
            }
            None => false,
        }
    }

    /// Run one command line and return its output (a fixed buffer, not a `String`).
    pub async fn shell_exec(&self, line: &str) -> ShellOut {
        let mut o = ShellOut::new();
        self.shell_exec_into(line, &mut o).await;
        o
    }

    /// Run one command line, appending its output to `o`.  Aliases, `;` lists, `repeat`, `run` and `-h` apply.
    pub async fn shell_exec_into(&self, line: &str, o: &mut ShellOut) {
        self.exec_line(line, o).await;
    }

    /// One plain command (no aliases or lists).
    async fn shell_exec_one(&self, line: &str, o: &mut ShellOut) {
        let words = match split(line) {
            Ok(w) => w,
            Err(SplitError::LineTooLong) => return o.push_str("line too long\n"),
            Err(SplitError::TooManyWords) => return o.push_str("too many words\n"),
        };
        if words.n == 0 {
            return;
        }
        let mut ws = [""; SHELL_WORDS_MAX];
        for (i, slot) in ws.iter_mut().enumerate().take(words.n) {
            *slot = words.get(i);
        }
        let (cmd, args) = (ws[0], &ws[1..words.n]);
        #[cfg(feature = "otp")]
        if !self.debug_allowed() && cmd != "help" {
            return o.push_str("debug interfaces are locked (fuse)\n");
        }
        // registered commands win over built-ins of the same name
        if let Some(f) = self.shell.find(cmd) {
            return f(self, args, o);
        }
        match cmd {
            "help" => self.sh_help(args, o),
            "status" => self.sh_status(o),
            "version" => self.sh_version(o),
            "board" => self.sh_board(o),
            "uptime" => w!(o, "{}\n", Dur(now_ns())),
            "smart" => self.sh_smart(o),
            "temp" => self.sh_temp(args, o),
            "errors" => self.sh_errors(args, o),
            "fw" => self.sh_fw(args, o).await,
            "boot" => self.sh_boot(o),
            "nor" => self.sh_nor(args, o).await,
            "ns" => match args.first().copied() {
                None => self.ns_summary_to(o),
                #[cfg(feature = "nswp")]
                Some("wp") => self.sh_nswp(o),
                Some(_) => self.sh_ns_manage(args, o).await,
            },
            "topology" => self.sh_topology(o),
            "ana" => self.sh_ana(args, o),
            "queues" => self.sh_queues(o),
            "features" => match args {
                [] => self.sh_features(o),
                ["get", rest @ ..] => self.sh_getfeat(rest, o).await,
                ["set", rest @ ..] => self.sh_setfeat(rest, o).await,
                _ => o.push_str("usage: features | features get <fid|name> [sel] | features set <fid|name> <value> [save]\n"),
            },
            "ftl" => self.sh_ftl(o),
            "log" => self.sh_log(args, o).await,
            "tasks" => self.sh_tasks(o),
            #[cfg(feature = "uart")]
            "uart" => self.sh_uart(o),
            #[cfg(feature = "usb")]
            "usb" => self.sh_usb(o),
            #[cfg(feature = "telnet")]
            "telnet" => self.sh_telnet(o),
            #[cfg(feature = "log-text")]
            "dmesg" => self.sh_dmesg(args, o),
            "stats" => self.sh_stats(o),
            "power" => self.sh_power(o),
            #[cfg(feature = "pcie")]
            "pcie" => self.sh_pcie(o),
            #[cfg(feature = "fdp")]
            "fdp" => self.sh_fdp(o),
            "debug" => self.sh_debug(args, o),
            "mem" => self.sh_mem(args, o),
            "config" => self.sh_config(o),
            #[cfg(feature = "smbus")]
            "smbus" => self.sh_smbus(o),
            #[cfg(feature = "hmb")]
            "hmb" => self.sh_hmb(o),
            #[cfg(feature = "rsv")]
            "rsv" => self.sh_rsv(args, o),
            "gc" => self.sh_gc(args, o).await,
            "aer" => self.sh_aer(o),
            #[cfg(feature = "zns")]
            "zones" => match args {
                ["zrwa"] => self.sh_zrwa(o),
                _ => self.sh_zones(args, o),
            },
            // `kv` alone prints the counters; put, get, ... change the store (host builds)
            #[cfg(all(feature = "kv", feature = "host"))]
            "kv" if !args.is_empty() => self.sh_kv_cmd(args, o).await,
            #[cfg(feature = "kv")]
            "kv" => self.sh_kv(o),
            // `compute` and `compute queue` print the state; the other forms load and run programs (host builds)
            #[cfg(all(feature = "cs", feature = "host"))]
            "compute" if args.first().is_some_and(|f| *f != "queue") => self.sh_compute_cmd(args, o).await,
            #[cfg(feature = "cs")]
            "compute" => self.sh_compute(args, o),
            #[cfg(feature = "cs")]
            "slm" => self.sh_slm(args, o).await,
            "dma" => self.sh_dma(o),
            #[cfg(feature = "sanitize")]
            "sanitize" => self.sh_sanitize(args, o).await,
            "reset" => self.sh_reset(args, o).await,
            "panic" => self.sh_panic(args, o),
            "powerfail" => self.sh_powerfail(args, o).await,
            "inject" => self.sh_inject(args, o),
            "watchdog" => {
                let s = self.watchdog_stats();
                w!(o, "fed {} times, withheld {}  commands in progress {}  stuck {:?}  watchdog resets {}\n", s.feeds, s.withheld, s.busy, s.stuck, s.resets);
            }
            "regs" => self.sh_regs(o),
            "identify" => self.sh_identify(args, o).await,
            "cmds" => self.sh_cmds(o),
            "lastcmd" => self.sh_lastcmd(args, o),
            "trace" => self.sh_trace(args, o),
            "read" => self.sh_read(args, o).await,
            "write" => self.sh_write(args, o).await,
            #[cfg(all(feature = "tcp", feature = "host"))]
            "tcp" => self.sh_tcp(args, o).await,
            #[cfg(feature = "tcp")]
            "fabrics" => self.sh_fabrics(args, o),
            "hexdump" => self.sh_hexdump(args, o),
            "verify" => self.sh_verify(args, o).await,
            "fill" => self.sh_fill(args, o).await,
            "trim" => self.sh_trim(args, o).await,
            "bench" => self.sh_bench(args, o).await,
            "lat" => self.sh_lat(args, o),
            "wear" => self.sh_wear(o),
            "scrub" => self.sh_scrub(args, o).await,
            "selftest" => self.sh_selftest(args, o).await,
            "flr" => {
                #[cfg(feature = "pcie")]
                {
                    self.pcie_flr();
                    o.push_str("function level reset done\n");
                }
                #[cfg(not(feature = "pcie"))]
                o.push_str("flr: needs the pcie feature\n");
            }
            "save" => self.sh_save(o).await,
            "ratelimit" => self.sh_ratelimit(args, o).await,
            "time" => self.sh_time(o).await,
            "dumpstate" => self.sh_dumpstate(o),
            "echo" => {
                for (i, x) in args.iter().enumerate() {
                    w!(o, "{}{x}", if i > 0 { " " } else { "" });
                }
                o.push_str("\n");
            }
            "alias" => self.sh_alias(args, o),
            "unalias" => match args.first() {
                Some(n) => {
                    let mut t = self.shell.alias.borrow_mut();
                    match t.iter_mut().find(|x| x.nl > 0 && x.name() == *n) {
                        Some(x) => *x = Alias::EMPTY,
                        None => w!(o, "unalias: no alias {n}\n"),
                    }
                }
                None => o.push_str("usage: unalias <name>\n"),
            },
            "run" => o.push_str("usage: run <alias>   (no such alias)\n"), // args defined alias is run by the line executor
            "more" => o.push_str("usage: more <command...>\n"),
            "repeat" => o.push_str("usage: repeat <n> <command...>\n"),
            "lba" => self.sh_lba(args, o).await,
            "blocks" => self.sh_blocks(args, o),
            "crypto" => self.sh_crypto(args, o).await,
            #[cfg(feature = "streams")]
            "streams" => self.sh_streams(o),
            #[cfg(feature = "pi")]
            "pi" => self.sh_pi(o),
            #[cfg(feature = "virt")]
            "virt" => self.sh_virt(o),
            #[cfg(feature = "pmr")]
            "pmr" => self.sh_pmr(args, o),
            "snap" => self.sh_snap(args, o),
            "diff" => self.sh_diff(args, o),
            "watch" => o.push_str("usage: watch <n> <ms> <command...>\n"),
            "cmp" => self.sh_cmp(args, o).await,
            "nand" => self.sh_nand(o),
            "cut" => self.sh_cut(args, o),
            "fault" => self.sh_fault(args, o),
            "ctl" => self.sh_ctl(o),
            "events" => self.sh_events(o),
            "export" => self.sh_export(args, o),
            "expect" => self.sh_expect_tally(args, o),
            other => w!(o, "{other}: command not found (try `help`)\n"),
        }
    }

    /// `help`: the commands by category; `help <category>` lists one with descriptions, `help all` every command in name order,
    /// `help <name>` one.  No heap: names are looked up in the tables.
    fn sh_help(&self, args: &[&str], o: &mut ShellOut) {
        match args.first().copied() {
            None => {
                o.push_str("commands by category (`help <category>`, `help all`, `help <name>`, `<name> -h`):\n");
                // categories in name order, "other" (commands outside every category) among them; members in name order
                let mut last: Option<&str> = None;
                loop {
                    let next = CATEGORIES.iter().map(|c| c.0).chain(core::iter::once("other")).filter(|n| last.is_none_or(|l| *n > l)).min();
                    let Some(cat) = next else { break };
                    last = Some(cat);
                    let mut any = false;
                    // one line per category, however long (scripts and `more` read it a line at a time)
                    let member = |o: &mut ShellOut, m: &str| w!(o, " {m}");
                    if cat == "other" {
                        // every command outside the categories (registered ones, and any built-in missing from `CATEGORIES`),
                        // so the overview never hides a command that `help other` and `help all` list
                        let reg = self.shell.cmds.borrow();
                        let names = || COMMANDS.iter().map(|e| e.0).chain(reg.iter().flatten().map(|e| e.0));
                        let mut prev: Option<&str> = None;
                        while let Some(n) = names().filter(|n| category_of(n).is_none() && prev.is_none_or(|p| *n > p)).min() {
                            prev = Some(n);
                            if !any {
                                o.push_str("  other     ");
                                any = true;
                            }
                            member(o, n);
                        }
                    } else if let Some((_, _, members)) = CATEGORIES.iter().find(|c| c.0 == cat) {
                        for m in members.iter().filter(|m| self.help_of(m).is_some()) {
                            if !any {
                                w!(o, "  {cat:<10}");
                                any = true;
                            }
                            member(o, m);
                        }
                    }
                    if any {
                        o.push_str("\n");
                    }
                }
            }
            Some("all") => {
                let page = args.get(1).and_then(|p| p.parse::<usize>().ok()).unwrap_or(1).max(1);
                self.help_list(o, "commands:\n", |_| true, (page - 1) * HELP_PAGE, HELP_PAGE);
            }
            Some("other") => self.help_list(o, "other commands:\n", |n| category_of(n).is_none(), 0, usize::MAX),
            Some(x) => match CATEGORIES.iter().find(|c| c.0 == x) {
                Some((_, title, _)) => self.help_list(o, title, |n| category_of(n) == Some(x), 0, usize::MAX),
                None => {
                    let known = self.help_with_example(x, o);
                    if !known {
                        w!(o, "{x}: no such command or category\n");
                    }
                }
            },
        }
    }

    /// The commands accepted by `keep`, in name order, one line each.  Each pass picks the smallest name after the one printed last.
    /// A registered command hides a built-in of the same name, as it does when the line is run.
    fn help_list(&self, o: &mut ShellOut, title: &str, keep: impl Fn(&str) -> bool, skip: usize, take: usize) {
        o.push_str(title);
        let mut idx = 0usize;
        let reg = self.shell.cmds.borrow();
        let mut last: Option<&str> = None;
        loop {
            let mut best: Option<(&str, &str)> = None;
            let all = COMMANDS.iter().copied().chain(reg.iter().flatten().map(|e| (e.0, e.1)));
            for (n, h) in all {
                if last.is_some_and(|l| n <= l) || !keep(n) {
                    continue;
                }
                if best.is_none_or(|b| n <= b.0) {
                    best = Some((n, h)); // `<=`: a later (registered) entry of the same name wins
                }
            }
            let Some((n, h)) = best else { break };
            if idx >= skip && idx - skip < take {
                w!(o, "  {n:<10} {h}\n"); // one line per command: the lists are parsed
            }
            idx += 1;
            last = Some(n);
        }
        if take != usize::MAX && idx > take {
            let pages = idx.div_ceil(take);
            w!(o, "-- page {} of {pages}{}\n", skip / take + 1, if skip / take + 1 < pages { " (`help all <n>` for the others)" } else { "" });
        }
    }

    /// One-line help of a command (built-in or registered).
    pub(crate) fn help_of(&self, name: &str) -> Option<&'static str> {
        if let Some(e) = self.shell.cmds.borrow().iter().flatten().find(|e| e.0 == name) {
            return Some(e.1);
        }
        COMMANDS.iter().find(|e| e.0 == name).map(|e| e.1)
    }

    /// (active slot, its revision)
    fn active_fw(&self) -> (u8, [u8; 8]) {
        let (slots, active, _) = self.nvme.fwu.snapshot();
        (active, slots[active as usize - 1].map_or([0; 8], |s| s.rev))
    }

    fn sh_board(&self, o: &mut ShellOut) {
        use crate::platform::PLATFORM as P;
        w!(o, "board         {} ({})\n", P.description, P.name);
        w!(o, "clock         {}\n", if P.virtual_time { "virtual (simulator)" } else { "hardware / OS" });
        w!(o, "host link     {}\n", P.host_link.text());
        w!(o, "data on       {}\n", P.media.text());
        w!(o, "size set      {}  ({} MiB of flash, {} workers)\n", if cfg!(feature = "size-tiny") { "tiny" } else if cfg!(feature = "size-psram") { "psram" } else { "default" }, (TOTAL_PAGES * PAGE_SIZE) >> 20, SSD_NUM_CTX);
        o.push_str("backends\n");
        match self.ftl.try_get() {
            Some(m) => {
                let (media, nand) = m.backend();
                w!(o, "  media       {media}\n  NAND        {}\n  GC policy   {}\n", nand.unwrap_or("none"), m.gc_info().0);
            }
            None => o.push_str("  media       busy (a flash operation is in flight)\n"),
        }
        w!(o, "  DMA copy    {}\n", self.dma.copier_name());
        w!(o, "  NOR         {}\n", if self.nor_attached() { self.nor_backend() } else { "not attached" });
        #[cfg(feature = "cs")]
        w!(o, "  compute     {}\n", crate::cs::compute::ENGINE_BACKEND);
        o.push_str("(geometry and features: `config`)\n");
    }

    fn sh_version(&self, o: &mut ShellOut) {
        let (slot, rev) = self.active_fw();
        w!(o, "firmware {}  (slot {})\nNVMe {}\n", rev_str(&rev), slot, self.nvme.version.name());
    }

    fn sh_status(&self, o: &mut ShellOut) {
        let sm = self.smart_info();
        let (sqs, cqs) = self.queue_counts();
        let b = self.boot_info();
        let t = self.temperature_k();
        let (_, rev) = self.active_fw();
        w!(o, "uptime        {}\n", Dur(now_ns()));
        w!(o, "firmware      {}  NVMe {}  boot {:?}\n", rev_str(&rev), self.nvme.version.name(), b.state);
        w!(o, "health        warning 0x{:02x}  spare {}%  used {}%\n", sm.critical_warning, sm.available_spare, sm.percentage_used);
        w!(o, "temperature   {}  ({})\n", Kc(t), self.temp_source());
        w!(o, "io            {} reads  {} writes  {} media errors  {} in flight\n", sm.host_read_cmds, sm.host_write_cmds, sm.media_errors, self.fw.inflight.get());
        w!(o, "queues        {} SQ  {} CQ  {} async event requests waiting\n", sqs, cqs, self.aer_outstanding());
        w!(o, "nor           {}\n", if self.nor_attached() { "attached" } else { "not attached" });
        w!(o, "power cycles  {}  unsafe shutdowns {}\n", sm.power_cycles, sm.unsafe_shutdowns);
    }

    fn sh_smart(&self, o: &mut ShellOut) {
        let m = self.smart_info();
        w!(o, "critical warning      0x{:02x}\n", m.critical_warning);
        w!(o, "temperature           {}\n", Kc(m.temperature_k));
        w!(o, "available spare       {}% (threshold {}%)\n", m.available_spare, m.spare_threshold);
        w!(o, "percentage used       {}%\n", m.percentage_used);
        w!(o, "data units read       {}\n", m.data_units_read);
        w!(o, "data units written    {}\n", m.data_units_written);
        w!(o, "host read commands    {}\n", m.host_read_cmds);
        w!(o, "host write commands   {}\n", m.host_write_cmds);
        w!(o, "power cycles          {}\n", m.power_cycles);
        w!(o, "power on hours        {}\n", m.power_on_hours);
        w!(o, "unsafe shutdowns      {}\n", m.unsafe_shutdowns);
        w!(o, "media errors          {}\n", m.media_errors);
        w!(o, "error log entries     {}\n", m.error_log_entries);
        w!(o, "warning temp time     {} min\n", m.warn_temp_min);
        w!(o, "critical temp time    {} min\n", m.crit_temp_min);
    }

    fn temp_source(&self) -> &'static str {
        if self.nvme_temp_overridden() {
            "override"
        } else if self.adc_temperature().is_some() {
            "adc"
        } else if self.adc_faulted() {
            "model, adc sensor faulty"
        } else {
            "model"
        }
    }

    fn sh_temp(&self, a: &[&str], o: &mut ShellOut) {
        if a.first() == Some(&"set") {
            match a.get(1) {
                Some(&"off") => {
                    self.nvme_set_temperature(None);
                    o.push_str("override removed\n");
                }
                Some(v) => match v.parse::<u16>() {
                    Ok(k) => {
                        self.nvme_set_temperature(Some(k));
                        w!(o, "override {}\n", Kc(k));
                    }
                    Err(_) => o.push_str("usage: temp set <kelvin>|off\n"),
                },
                None => o.push_str("usage: temp set <kelvin>|off\n"),
            }
            return;
        }
        let f = *self.nvme.features.borrow();
        let st = self.adc_stats();
        w!(o, "composite    {}  source: {}\n", Kc(self.temperature_k()), self.temp_source());
        w!(o, "over  thresholds (composite, sensor 1)  {} K, {} K\n", f.temp_over[0], f.temp_over[1]);
        w!(o, "under thresholds (composite, sensor 1)  {} K, {} K\n", f.temp_under[0], f.temp_under[1]);
        w!(o, "WCTEMP {} K  CCTEMP {} K  warning bit {}\n", TEMP_WARN_K, TEMP_CRIT_K, self.critical_warning() & CW_TEMPERATURE != 0);
        w!(
            o,
            "adc          {} updates, {} read errors, {} rail faults, {} bad updates, {} faults{}\n",
            st.updates,
            st.read_errors,
            st.rail_faults,
            st.bad_updates,
            st.fault_events,
            if self.adc_faulted() { "  (FAULTY NOW)" } else { "" }
        );
    }

    fn sh_errors(&self, a: &[&str], o: &mut ShellOut) {
        let n = a.first().and_then(|v| v.parse::<usize>().ok()).unwrap_or(8);
        w!(o, "{} errors in total, newest first\n", self.nvme_err_export_count());
        self.nvme_err_each_newest(n, |x| {
            w!(o, "  #{:<5} sq {} cid {:<5} nsid {}  lba {}  {}\n", x.error_count, x.sqid, x.cid, x.nsid, x.lba, NvmeStatus::from_field(x.status_field));
        });
    }

    async fn sh_fw(&self, a: &[&str], o: &mut ShellOut) {
        match a.first().copied() {
            Some("confirm") => {
                return match self.boot_mark_booted().await {
                    Ok(()) => o.push_str("running image confirmed\n"),
                    Err(()) => o.push_str("failed: flash error\n"),
                };
            }
            Some("activate") => {
                let Some(slot) = a.get(1).and_then(|v| v.parse::<u8>().ok()) else { return o.push_str("usage: fw activate <slot>\n") };
                // Firmware Commit's slot field is 3 bits: a larger number would be cut to another slot (9 -> 1), so refuse it here
                if slot == 0 || slot as usize > FW_SLOTS {
                    return w!(o, "slot must be 1..{FW_SLOTS}\n");
                }
                let st = self.fw_commit(slot, 2).await;
                return if st == NvmeStatus::SUCCESS { w!(o, "slot {slot} will be activated at the next reset\n") } else { w!(o, "failed: {}\n", st) };
            }
            Some(x) => return w!(o, "fw: unknown subcommand {x}\n"),
            None => {}
        }
        let (slots, active, next) = self.nvme.fwu.snapshot();
        for (i, sl) in slots.iter().enumerate() {
            let n = i as u8 + 1;
            let (act, nxt) = (if n == active { " active" } else { "" }, if n == next { " next" } else { "" });
            match sl {
                Some(x) => w!(o, "slot {n}: {:<8} {:>8} bytes{}{}{}\n", rev_str(&x.rev), x.size, if x.activation.needs_reset() { " (reset)" } else { "" }, act, nxt),
                None => w!(o, "slot {n}: empty{act}{nxt}\n"),
            }
        }
        self.sh_boot(o);
    }

    fn sh_boot(&self, o: &mut ShellOut) {
        let b = self.boot_info();
        w!(o, "boot state {:?}  trial slot {}  previous slot {}  trials {}  reverts {}  fallbacks {}\n", b.state, b.trial, b.prev, b.swaps, b.reverts, b.fallbacks);
    }

    async fn sh_nor(&self, a: &[&str], o: &mut ShellOut) {
        match a.first().copied() {
            Some("flush") => {
                return o.push_str(if self.nor_flush().await.is_ok() { "flushed\n" } else { "flush failed (or no NOR attached)\n" });
            }
            Some("shutdown") => {
                return o.push_str(if self.nor_clean_shutdown().await.is_ok() { "clean shutdown recorded; safe to remove power\n" } else { "shutdown flush failed\n" });
            }
            Some(x) => return w!(o, "nor: unknown subcommand {x}\n"),
            None => {}
        }
        if !self.nor_attached() {
            return o.push_str("no NOR flash attached\n");
        }
        w!(o, "backend {}\n", self.nor_backend());
        let s = self.nor_stats();
        w!(
            o,
            "flushes {} ({} failed)  records {} ({} bytes)  erases {}  rotations {}\nmount repairs {}  torn tails {}  image writes {}  bad images dropped {}\n",
            s.flushes, s.failed_flushes, s.store.records, s.store.bytes, s.store.erases, s.store.rotations, s.store.mount_repairs, s.store.torn_tails, s.store.image_writes, s.bad_images
        );
    }

    fn sh_queues(&self, o: &mut ShellOut) {
        // commands the shell tracks in flight, per queue (7 = queue 7 and above), and the oldest
        let now = now_ns();
        let mut per = [0u32; 8];
        let (mut total, mut oldest) = (0u32, 0u64);
        for r in self.shell.infl.borrow().iter().flatten() {
            total += 1;
            per[(r.qid as usize).min(7)] += 1;
            oldest = oldest.max(now.saturating_sub(r.t_submit));
        }
        w!(o, "admin: {} entries  {} outstanding  {} tracked\n", ADMIN_QUEUE_DEPTH, self.nvme.admin_outstanding.get(), per[0]);
        let mut any = false;
        for (i, q) in self.nvme.sqs.borrow().iter().enumerate().filter(|(i, q)| *i > 0 && q.exists) {
            #[cfg(feature = "arb")]
            w!(o, "SQ {i}: priority {}  {} entries  {} outstanding  {} tracked  {} served  (CQ {})\n", ["urgent", "high", "medium", "low"][q.prio as usize & 3], q.size, q.outstanding, per[i.min(7)], self.arb_served()[i], q.cqid);
            #[cfg(not(feature = "arb"))]
            w!(o, "SQ {i}: {} entries  {} outstanding  {} tracked  (CQ {})\n", q.size, q.outstanding, per[i.min(7)], q.cqid);
            any = true;
        }
        for (i, q) in self.nvme.cqs.borrow().iter().enumerate().filter(|(i, q)| *i > 0 && q.exists) {
            w!(o, "CQ {i}: {} entries, {} SQs\n", q.size, q.sq_count);
            any = true;
        }
        if !any {
            o.push_str("no I/O queues created\n");
        }
        w!(o, "commands in flight {} (firmware count), {total} tracked; oldest {} us\n", self.fw.inflight.get(), oldest / 1000);
        w!(o, "PRP pool pages free {} of {}\n", self.prp_pool_free(), PRP_POOL_PAGES);
    }

    fn sh_features(&self, o: &mut ShellOut) {
        let f = *self.nvme.features.borrow();
        w!(
            o,
            "arbitration {:#x}  power state {}  volatile write cache {}\ninterrupt coalescing {:#x}  async event config {:#x}\nI/O queues allocated {} SQ / {} CQ\n",
            f.arbitration, f.power_state, f.vwc, f.irq_coalescing, f.async_event_config, f.nsq, f.ncq
        );
    }

    fn sh_stats(&self, o: &mut ShellOut) {
        let s = self.fw.stats.borrow();
        w!(o, "reads {}  writes {}  flushes {}  trims {}  errors {}\n", s.reads, s.writes, s.flushes, s.trims, s.errors);
        w!(o, "bytes read {}  written {}\n", s.bytes_read, s.bytes_written);
        for (i, n) in ["read ", "write"].iter().enumerate() {
            let avg = s.lat_sum[i].checked_div(s.lat_cnt[i]).unwrap_or(0);
            w!(o, "{n} latency  avg {} us  max {} us  ({} samples)\n", avg / 1000, s.lat_max[i] / 1000, s.lat_cnt[i]);
        }
    }

    fn sh_power(&self, o: &mut ShellOut) {
        let p = self.power_stats();
        w!(o, "state {}  transitions {}  wake-ups {}  wake latency {} us\n", self.power_state_now(), p.transitions, p.wakeups, p.wake_latency_us);
        for (i, r) in p.residency_ns.iter().enumerate().filter(|(_, r)| **r > 0) {
            w!(o, "  PS{i}: {}\n", Dur(*r));
        }
    }

    #[cfg(feature = "pcie")]
    fn sh_pcie(&self, o: &mut ShellOut) {
        let (speed, width) = self.pcie_link();
        let s = self.pcie_stats();
        w!(o, "link Gen{speed} x{width}  {} MB/s  first error 0x{:02x}  device status 0x{:04x}\n", self.pcie_bandwidth_mbps(), self.pcie_first_error(), self.pcie_device_status());
        w!(o, "mmio reads {}  writes {}  unsupported {}  errors {}  FLRs {}  retrains {}\n", s.mmio_reads, s.mmio_writes, s.unsupported, s.errors, s.flrs, s.retrains);
    }

    #[cfg(feature = "fdp")]
    fn sh_fdp(&self, o: &mut ShellOut) {
        let f = &self.nvme.fdp;
        if !f.enabled() {
            return o.push_str("FDP disabled\n");
        }
        let c = f.config();
        w!(o, "FDP on  {} reclaim groups  {} handles  {}  invalid placement ids {}\n", c.nrg, c.nruh, if c.persistent { "persistently isolated" } else { "initially isolated" }, f.invalid_pids.get());
        let Some(ftl) = self.ftl.try_get() else { return o.push_str("media busy (a flash operation is in flight): try again\n") };
        for r in 0..c.nruh as usize {
            w!(o, "  RUH {r}: {} pages written  {} blocks  {} pages left in open blocks\n", ftl.ruh_pages(r), ftl.ruh_blocks(r), ftl.ruh_available(r, 0, NUM_DIES));
        }
    }

    /// `debug [args]`: the shell front end of the developer hook; forwards its arguments to [`Self::debug_stub`].
    fn sh_debug(&self, args: &[&str], o: &mut ShellOut) {
        self.debug_stub(args, o);
    }

    /// Empty stub: a place to hang temporary developer code (dump a structure, poke a model, start a trace).  Prints nothing and changes
    /// nothing.  Reached only through the shell, so the OTP "debug interfaces locked" check applies to it.
    pub fn debug_stub(&self, _args: &[&str], _o: &mut ShellOut) {}

    /// `mem [mark | reset]`: configured sizes, live use, and the heap counters; `mark` starts the allocations-since count, `reset` the peak.
    fn sh_mem(&self, a: &[&str], o: &mut ShellOut) {
        match a {
            [] => {}
            ["mark"] => crate::heapstat::mark(),
            ["reset"] => crate::heapstat::reset_peak(),
            _ => return o.push_str("usage: mem [mark | reset]\n"),
        }
        let kib = |b: usize| b / 1024;
        o.push_str("configured sizes (KiB), not live heap:\n");
        w!(o, "  NAND {}  L2P {}  host RAM model {}\n", kib(TOTAL_PAGES * PAGE_SIZE), kib(LOGICAL_BLOCKS * 4), kib(HOST_MEM_SIZE));
        #[cfg(feature = "cs")]
        w!(o, "  computational storage SLM {} ({} backend)\n", kib(self.slm_size() as usize), self.slm_backend());
        #[cfg(feature = "zns")]
        w!(o, "  ZNS data {} (hidden flash pages)\n", kib(ZNS_ZONES * ZNS_ZONE_CAP as usize * PAGE_SIZE));
        self.mem_live(o);
        Self::sh_heap(o);
    }

    fn sh_config(&self, o: &mut ShellOut) {
        w!(o, "product {PRODUCT_NAME}  model number {MODEL_NUMBER}\n");
        w!(o, "NVMe {}  geometry: {} channels x {} dies, {} blocks/die, {} pages/block, {} B pages, {}% over-provisioning\n", self.nvme.version.name(), NUM_CHANNELS, DIES_PER_CHANNEL, BLOCKS_PER_DIE, PAGES_PER_BLOCK, PAGE_SIZE, OP_PERCENT);
        if PLANES > 1 {
            w!(o, "{PLANES} planes per die ({NUM_LANES} write lanes)\n");
        }
        w!(o, "{} logical blocks  max transfer {} blocks  queue depth {}  admin depth {}\n", LOGICAL_BLOCKS, MAX_XFER_BLOCKS, QUEUE_DEPTH, ADMIN_QUEUE_DEPTH);
        const FEATURES: &[(&str, bool)] = &[
            ("kv", cfg!(feature = "kv")),
            ("cs", cfg!(feature = "cs")),
            ("zns", cfg!(feature = "zns")),
            ("tcg", cfg!(feature = "tcg")),
            ("mctp", cfg!(feature = "mctp")),
            ("shell", cfg!(feature = "shell")),
            ("sgl", cfg!(feature = "sgl")),
            ("tcp", cfg!(feature = "tcp")),
            ("pcie", cfg!(feature = "pcie")),
            ("hmb", cfg!(feature = "hmb")),
            ("cmb", cfg!(feature = "cmb")),
            ("rdma", cfg!(feature = "rdma")),
            ("rsv", cfg!(feature = "rsv")),
            ("otp", cfg!(feature = "otp")),
            ("rot", cfg!(feature = "rot")),
            ("nswp", cfg!(feature = "nswp")),
            ("hbs", cfg!(feature = "hbs")),
            ("pel", cfg!(feature = "pel")),
            ("nsmgmt", cfg!(feature = "nsmgmt")),
            ("format", cfg!(feature = "format")),
            ("firmware", cfg!(feature = "firmware")),
            ("sanitize", cfg!(feature = "sanitize")),
            ("selftest", cfg!(feature = "selftest")),
            ("directives", cfg!(feature = "directives")),
            ("streams", cfg!(feature = "streams")),
            ("dbbuf", cfg!(feature = "dbbuf")),
            ("virt", cfg!(feature = "virt")),
            ("migration", cfg!(feature = "migration")),
            ("lockdown", cfg!(feature = "lockdown")),
            ("lbastatus", cfg!(feature = "lbastatus")),
            ("telemetry", cfg!(feature = "telemetry")),
            ("timestamp", cfg!(feature = "timestamp")),
            ("keepalive", cfg!(feature = "keepalive")),
            ("hctm", cfg!(feature = "hctm")),
            ("apst", cfg!(feature = "apst")),
            ("ratelimit", cfg!(feature = "ratelimit")),
            ("compare", cfg!(feature = "compare")),
            ("write-uncorrectable", cfg!(feature = "write-uncorrectable")),
            ("dsm", cfg!(feature = "dsm")),
            ("write-zeroes", cfg!(feature = "write-zeroes")),
            ("verify", cfg!(feature = "verify")),
            ("copy", cfg!(feature = "copy")),
            ("fused", cfg!(feature = "fused")),
            ("errrec", cfg!(feature = "errrec")),
            ("idlists", cfg!(feature = "idlists")),
            ("logpages", cfg!(feature = "logpages")),
            ("fdp", cfg!(feature = "fdp")),
            ("host", cfg!(feature = "host")),
            ("sim", cfg!(feature = "sim")),
            ("defmt", cfg!(feature = "defmt")),
        ];
        for (title, want) in [("features on: ", true), ("features off:", false)] {
            o.push_str(title);
            for (n, _) in FEATURES.iter().filter(|f| f.1 == want) {
                w!(o, " {n}");
            }
            o.push_str("\n");
        }
    }

    #[cfg(feature = "smbus")]
    fn sh_smbus(&self, o: &mut ShellOut) {
        let (m, b) = self.smbus_addresses();
        let s = self.smbus_stats();
        w!(o, "MCTP endpoint 0x{m:02x}  basic management 0x{b:02x}  bus owner ");
        match self.smbus_peer() {
            Some(p) => w!(o, "0x{p:02x}\n"),
            None => o.push_str("not seen yet\n"),
        }
        w!(o, "received {}  sent {}  PEC errors {}  bad frames {}  send failures {}  basic reads {}\n", s.rx_frames, s.tx_frames, s.pec_errors, s.bad_frames, s.tx_failed, s.mi_reads);
    }

    #[cfg(feature = "hmb")]
    fn sh_hmb(&self, o: &mut ShellOut) {
        let (on, c, slots) = self.hmb_info();
        let s = self.hmb_stats();
        w!(o, "HMB {}  {} pages  {} descriptors at 0x{:x}  {} cache slots\n", if on { "enabled" } else { "disabled" }, c.hsize, c.entries, c.list, slots);
        w!(o, "hits {}  misses {}  updates {}  errors {}\n", s.hits, s.misses, s.updates, s.errors);
        w!(o, "bytes written {}  read {}  enables {} (retained {})\n", s.bytes_written, s.bytes_read, s.enables, s.retained);
    }

    #[cfg(feature = "rsv")]
    fn sh_rsv(&self, a: &[&str], o: &mut ShellOut) {
        let s = self.rsv_stats();
        w!(o, "registers {}  acquires {}  preempts {}  aborts {}  releases {}  clears {}  conflicts {}\n", s.registers, s.acquires, s.preempts, s.aborts, s.releases, s.clears, s.conflicts);
        w!(o, "reports {}  notifications {} ({} masked, {} pending)\n", s.reports, s.notifications, s.masked, self.rsv_pending());
        let ids: alloc::vec::Vec<u32> = match a.first().and_then(|x| x.parse::<u32>().ok()) {
            Some(n) => alloc::vec![n],
            None => self.rsv_nsids(),
        };
        for n in ids {
            match self.rsv_state(n) {
                Some(r) => {
                    w!(o, "ns {n}: type {}  holder {}  generation {}  PTPL {}  {} registrants\n", r.rtype, if r.holder.is_some() { "yes" } else { "none" }, r.gen, r.ptpl, r.regs.len());
                }
                None => w!(o, "ns {n}: no reservation state\n"),
            }
        }
    }

    async fn sh_gc(&self, a: &[&str], o: &mut ShellOut) {
        if a.first() == Some(&"run") {
            let moved = self.ftl.lock().await.background().await;
            w!(o, "{}\n", if moved { "one background pass done" } else { "nothing to do" });
        }
        self.gc_report(o);
    }

    /// `gc`: policy and thresholds, the blocks of each die, the cheapest victim, then the counters and the write amplification.
    fn gc_report(&self, o: &mut ShellOut) {
        let Some(f) = self.ftl.try_get() else { return o.push_str(NO_FTL) };
        let s = f.stats();
        let (pol, bg, fg) = f.gc_info();
        if PLANES > 1 {
            w!(o, "{PLANES} planes per die: writes are striped over {NUM_LANES} lanes (die, plane)\n");
        }
        w!(o, "GC policy {pol}  free blocks {} (background GC below {bg}, foreground at {fg} or fewer)  background wanted: {}\n", f.free_blocks(), f.bg_needed());
        if f.block_state(0).is_some() {
            let mut victim: Option<(usize, u16)> = None;
            'dies: for die in 0..NUM_DIES {
                let mut c = [0u32; 4]; // free, open, full, bad
                for b in 0..BLOCKS_PER_DIE {
                    let gb = die * BLOCKS_PER_DIE + b;
                    let Some((st, valid, meta)) = f.block_state(gb) else { break 'dies };
                    c[match st {
                        'F' => 0,
                        'O' => 1,
                        'B' => 3,
                        _ => 2,
                    }] += 1;
                    if st == 'U' && !meta && victim.is_none_or(|v| valid < v.1) {
                        victim = Some((gb, valid));
                    }
                }
                w!(o, "die {die:>2}: free {:>4} open {:>2} full {:>4} bad {:>3}\n", c[0], c[1], c[2], c[3]);
            }
            match victim {
                Some((gb, v)) => w!(o, "cheapest GC victim: block {gb} with {v} of {PAGES_PER_BLOCK} pages valid\n"),
                None => o.push_str("no full block to collect\n"),
            }
        }
        w!(o, "GC runs {}  pages moved {}  foreground stalls {}\n", s.gc_runs, s.gc_pages_moved, s.fg_gc_stalls);
        w!(o, "wear levelling runs {}  pages moved {}\n", s.wl_runs, s.wl_pages_moved);
        w!(o, "program failures {}  blocks retired {}  refresh flagged {}  lost pages {}\n", s.program_failures, s.blocks_retired, s.refresh_flagged, s.lost_pages);
        let sm = self.smart_info();
        let host = s.host_writes.max(1);
        w!(o, "write amplification {}.{:02}  (host {} + GC {} + WL {} pages;  smart writes {})\n", (host + s.gc_pages_moved + s.wl_pages_moved) / host, (host + s.gc_pages_moved + s.wl_pages_moved) * 100 / host % 100, s.host_writes, s.gc_pages_moved, s.wl_pages_moved, sm.host_write_cmds);
    }

    fn sh_aer(&self, o: &mut ShellOut) {
        let (ev, masked) = self.aer_pending();
        w!(o, "AER commands waiting {}  events queued {}  masked types 0x{:02x}\n", self.aer_outstanding(), ev, masked);
    }

    #[cfg(feature = "zns")]
    fn sh_zones(&self, a: &[&str], o: &mut ShellOut) {
        let z = self.nvme.zns.snapshot();
        let mut n = [0usize; 7];
        for (s, _) in &z {
            n[match s {
                ZoneState::Empty => 0,
                ZoneState::ImpOpen => 1,
                ZoneState::ExpOpen => 2,
                ZoneState::Closed => 3,
                ZoneState::ReadOnly => 4,
                ZoneState::Full => 5,
                ZoneState::Offline => 6,
            }] += 1;
        }
        for (nsid, r) in self.ns.list().zoned() {
            w!(o, "nsid {nsid}: zones {}..{}\n", r.first, r.first + r.count);
        }
        w!(o, "{} zones of {} blocks: empty {}  open {} (implicit {} explicit {})  closed {}  full {}  read only {}  offline {}\n", z.len(), ZNS_ZONE_CAP, n[0], n[1] + n[2], n[1], n[2], n[3], n[5], n[4], n[6]);
        match a.first().copied() {
            Some("changed") => return self.sh_zones_changed(o),
            Some("die") => return self.sh_zones_die(&z, o),
            _ => {}
        }
        let one = a.first().and_then(|x| x.parse::<usize>().ok());
        for (i, (s, wp)) in z.iter().enumerate() {
            if one.map_or(*wp != 0 || *s != ZoneState::Empty, |k| k == i) {
                w!(o, "  zone {i:<3} {}  written {} of {}\n", Pad(*s, 8), wp, ZNS_ZONE_CAP);
            }
        }
    }

    /// `zones changed`: every controller's Changed Zone List (not cleared).
    #[cfg(feature = "zns")]
    fn sh_zones_changed(&self, o: &mut ShellOut) {
        use crate::subsystem::{CNTLIDS, MAX_CONTROLLERS};
        let mut any = false;
        for ix in (0..MAX_CONTROLLERS).filter(|&i| self.sub.present(i)) {
            let m = self.nvme.zns.zcl_mask(ix);
            w!(o, "controller {}{}: {} zone(s) to report", CNTLIDS[ix], if ix == self.cix { " (this)" } else { "" }, m.count_ones());
            for z in (0..ZNS_ZONES).filter(|z| m >> z & 1 != 0) {
                w!(o, " {z}");
                any = true;
            }
            o.push_str("\n");
        }
        if !any {
            o.push_str("nothing to report\n");
        }
    }

    /// `zones die`: the die each zone is meant for and where its pages are.
    #[cfg(feature = "zns")]
    fn sh_zones_die(&self, z: &[(ZoneState, u64); ZNS_ZONES], o: &mut ShellOut) {
        if !ZNS_DIE_MAP {
            o.push_str("zone-to-die mapping is off (feature zns-die-map): zone blocks are striped over the dies\n");
        }
        let Some(ftl) = self.ftl.try_get() else { return o.push_str("media busy (a flash operation is in flight): try again\n") };
        for (zi, (_, wp)) in z.iter().enumerate() {
            let mut on = [0u32; NUM_DIES];
            let mut mapped = 0u32;
            for p in 0..*wp {
                if let Some(ppn) = ftl.lookup(self.nvme.zns.zone_lba(zi, p)) {
                    on[(ppn as usize / PAGES_PER_BLOCK / BLOCKS_PER_DIE).min(NUM_DIES - 1)] += 1;
                    mapped += 1;
                }
            }
            if ZNS_DIE_MAP {
                w!(o, "  zone {zi:<3} die {}", zns_zone_die(zi));
            } else {
                w!(o, "  zone {zi:<3} any die");
            }
            if mapped == 0 {
                o.push_str("  no data\n");
                continue;
            }
            let home = if ZNS_DIE_MAP { on[zns_zone_die(zi)] } else { mapped };
            w!(o, "  {mapped} page(s):");
            for (d, n) in on.iter().enumerate().filter(|(_, n)| **n > 0) {
                w!(o, " die {d}={n}");
            }
            if ZNS_DIE_MAP && home < mapped {
                w!(o, "  ({} moved off its die by GC)", mapped - home);
            }
            o.push_str("\n");
        }
    }

    #[cfg(feature = "kv")]
    fn sh_kv(&self, o: &mut ShellOut) {
        let k = &self.nvme.kv;
        let lim = crate::kv::KV_LIMITS;
        w!(o, "backend: {}\n", crate::kv::KV_BACKEND);
        w!(o, "limits: keys of 1..{} bytes, values of 0..{} bytes, {}\n", lim.max_key_len, lim.max_value_len, match lim.max_keys { None => alloc::string::String::from("no key count limit"), Some(m) => alloc::format!("at most {m} keys") });
        let mut any = false;
        for g in self.kv_namespaces() {
            any = true;
            w!(o, "namespace {}: {} keys, {} of {} bytes used{}\n", g.nsid, k.len(g.nsid), k.bytes_used(g.nsid), g.cap, if k.mounted() { "" } else { ", store not opened yet" });
        }
        if !any {
            w!(o, "no key-value namespace (`ns create <bytes> kv` makes one)\n");
        }
        #[cfg(all(feature = "kv-nand", not(feature = "kv-stub")))]
        {
            let st = self.kv_log_stats();
            let ms = st.mount;
            w!(o, "log: {} of {} ring pages in use; last mount read {} pages, replayed {} records{}{}\n", st.pages_in_use, st.ring_pages, ms.pages_read, ms.records,
                if ms.truncated { ", stopped at a torn record" } else { "" }, if ms.aborted_snapshot { ", dropped an unfinished snapshot" } else { "" });
        }
    }

    fn sh_dma(&self, o: &mut ShellOut) {
        let s = self.dma.stats.borrow();
        w!(o, "backend {}\n", self.dma.copier_name());
        w!(o, "transfers {}  bytes {}  errors {}\n", s.xfers, s.bytes, s.errors);
    }

    #[cfg(feature = "sanitize")]
    async fn sh_sanitize(&self, a: &[&str], o: &mut ShellOut) {
        if a.first() == Some(&"start") {
            if a.get(1) != Some(&"confirm") {
                return o.push_str("this erases every namespace; run `sanitize start confirm`\n");
            }
            #[cfg(feature = "host")]
            {
                let st = self.sanitize_block_erase().await;
                w!(o, "block erase sanitize: {}\n", st);
            }
            #[cfg(not(feature = "host"))]
            o.push_str("starting a sanitize needs the host driver helpers (feature host)\n");
        }
        let sm = *self.nvme.smart.borrow();
        w!(o, "ever sanitized {}  global data erased {}  last CDW10 0x{:08x}\n", sm.san_ran, sm.gde, sm.san_cdw10);
        match self.sanitize_log().await {
            Ok(l) => w!(o, "progress 0x{:04x}  status 0x{:04x}  est. block erase {} s\n", l.sprog, l.sstat, l.tbee),
            Err(e) => w!(o, "sanitize log: {}\n", e),
        }
    }

    /// `panic`: the record of the last panic (`features/panicrec.rs`).
    fn sh_panic(&self, a: &[&str], o: &mut ShellOut) {
        match a.first().copied() {
            None => match self.panic_last() {
                Some(r) => w!(o, "{r}"),
                None => o.push_str("no panic record\n"),
            },
            Some("clear") => {
                self.panic_clear();
                o.push_str("panic record cleared (the flash sector is erased by the next NOR flush)\n");
            }
            Some(_) => o.push_str("usage: panic | panic clear\n"),
        }
    }

    /// `powerfail`: the power-fail signal and its configuration (`features/plp.rs`).
    async fn sh_powerfail(&self, a: &[&str], o: &mut ShellOut) {
        match a.first().copied() {
            None => {
                if self.plp_failed() {
                    o.push_str("the power-fail signal was already handled; I/O is refused until power is cycled\n");
                }
                let r = self.power_fail().await;
                if !r.plp {
                    o.push_str("power-fail signal: no hold-up hardware (`powerfail plp on` declares it): nothing was flushed, buffered writes are lost with the power\n");
                } else {
                    w!(o, "power-fail signal at {} us: write buffer drained in {} us, journal ({} TRIM records) in {} us, budget {} us: {}\n", r.at_ns / 1000, r.drain_ns / 1000, r.journal_records, r.meta_ns / 1000, r.budget_ns / 1000, if r.in_budget { "within the budget, clean shutdown" } else { "BUDGET EXCEEDED: the programs still running are torn when power goes" });
                }
                o.push_str("I/O is refused now; power-cycle to continue\n");
            }
            Some("status") => {
                w!(o, "power-fail protection: {}  hold-up budget {} us  signal handled: {}\n", if self.plp_enabled() { "present" } else { "absent" }, self.plp_budget_ns() / 1000, self.plp_failed());
                if let (Some(r), n) = self.plp_report() {
                    w!(o, "last signal ({} so far): plp {} drain {} us meta {} us records {} in budget {}\n", n, r.plp, r.drain_ns / 1000, r.meta_ns / 1000, r.journal_records, r.in_budget);
                }
                match self.ftl.try_get() {
                    Some(f) => {
                        let (m, u) = (f.meta_stats(), f.mount_stats());
                        w!(o, "metadata: checkpoint id {}  {} written  {} failed  programs since {}  journal pages {} ({} records, {} pending)  meta blocks {}\n", m.ckpt_id, m.checkpoints, m.checkpoint_failures, m.since_ckpt, m.journal_pages, m.journal_records, m.journal_pending, m.meta_blocks);
                        w!(o, "last mount: checkpoint {} (id {})  probed {} blocks  read {} meta pages  scanned {} data pages in {} blocks  torn {}  dropped {}  journal {} applied {}  incomplete checkpoints {}\n", u.used_checkpoint, u.ckpt_id, u.blocks_probed, u.meta_pages_read, u.data_pages_scanned, u.blocks_scanned, u.torn_pages, u.entries_dropped, u.journal_records, u.journal_applied, u.incomplete_checkpoints);
                    }
                    None => o.push_str("media busy (a flash operation is in flight): try again\n"),
                }
            }
            Some("plp") => match a.get(1).copied() {
                Some("on") => {
                    self.set_plp(true);
                    o.push_str("power-fail protection declared present\n");
                }
                Some("off") => {
                    self.set_plp(false);
                    o.push_str("power-fail protection declared absent\n");
                }
                _ => o.push_str("usage: powerfail plp on | off\n"),
            },
            Some("budget") => match a.get(1).and_then(|x| x.parse::<u64>().ok()) {
                Some(us) => {
                    self.set_plp_budget_ns(us * 1000);
                    w!(o, "hold-up budget {us} us\n");
                }
                None => o.push_str("usage: powerfail budget <microseconds>\n"),
            },
            // what the device can do to itself short of losing power (it cannot cut its own): reset with no shutdown notification
            Some("nssr") => match a.get(1).copied() {
                Some("confirm") => w!(o, "abrupt NVM subsystem reset (no shutdown notification): {:?}\n", self.ctrl_subsystem_reset().await),
                _ => o.push_str("usage: powerfail nssr confirm   (an abrupt NVM subsystem reset with no shutdown notification: not a real power loss)\n"),
            },
            _ => o.push_str("usage: powerfail | powerfail status | powerfail plp on|off | powerfail budget <us> | powerfail nssr confirm\n"),
        }
    }

    async fn sh_reset(&self, a: &[&str], o: &mut ShellOut) {
        match a.first().copied() {
            Some("ctrl") => w!(o, "controller reset: {:?}\n", self.ctrl_disable().await),
            Some("subsystem") => w!(o, "NVM subsystem reset: {:?}\n", self.ctrl_subsystem_reset().await),
            Some("stats") => {
                self.ftl.lock().await.stats_reset();
                *self.fw.stats.borrow_mut() = crate::fw::FwStats::default();
                *self.dma.stats.borrow_mut() = crate::dma_drv::DmaStats::default();
                o.push_str("FTL, host I/O and DMA counters cleared\n");
            }
            _ => o.push_str("usage: reset ctrl | subsystem | stats\n"),
        }
    }

    fn sh_inject(&self, a: &[&str], o: &mut ShellOut) {
        if self.inject_more(a, o) {
            return;
        }
        let n = |i: usize| a.get(i).and_then(|x| x.parse::<u32>().ok());
        match (a.first().copied(), n(1), n(2)) {
            (Some("read-error"), Some(ppn), Some(bits)) if (ppn as usize) < TOTAL_PAGES => {
                self.ftl.get().inject_read_errors(ppn, bits as u16);
                w!(o, "page {ppn}: {bits} extra bit errors until its block is erased\n");
            }
            (Some("program-fail"), Some(b), _) if (b as usize) < TOTAL_BLOCKS => {
                self.ftl.get().inject_program_fail(b as usize);
                w!(o, "block {b}: next program fails\n");
            }
            #[cfg(feature = "zns")]
            (Some("zone"), Some(z), _) if (z as usize) < ZNS_ZONES && matches!(a.get(2), Some(&"ro" | &"offline")) => {
                self.zns_inject_deferred(z as usize, a[2] == "ro");
                w!(o, "zone {z}: {}\n", if a[2] == "ro" { "read only" } else { "offline" });
            }
            #[cfg(feature = "pcie")]
            (Some("pcie"), _, _) => match a.get(1).and_then(|x| pcie_error_by_name(x)) {
                Some(e) => {
                    self.pcie_inject(e);
                    w!(o, "injected {:?}\n", e);
                }
                None => o.push_str("pcie errors: data-link surprise-down poisoned-tlp flow-control timeout completer-abort unexpected-completion overflow malformed ecrc unsupported receiver\n"),
            },
            _ => o.push_str("usage: inject read-error <ppn> <bits> | program-fail <block> | zone <n> ro|offline | pcie <error> | list | clear | delay <us> [n] | uncorrectable <lba> [n] | bitflip <lba> <bits>\n"),
        }
    }

    /// The computational command sets: programs, memory range sets, local memory, counters.
    #[cfg(feature = "cs")]
    fn sh_compute(&self, a: &[&str], o: &mut ShellOut) {
        if self.nvme.version < NvmeVersion::V2_0 {
            return o.push_str("not available before NVMe 2.0\n");
        }
        let cs = &self.nvme.cs;
        if a.first() == Some(&"queue") {
            let q = cs.parked.borrow();
            w!(o, "{} Execute command(s) parked for the engine, in run order{}\n", q.len(), if cs.hold.get() { " (engine held)" } else { "" });
            for p in q.iter() {
                let state = if p.aborted { "aborted" } else { "queued" };
                w!(o, "  cid {:<5} SQ {} class {} ctrl slot {} program {} {state}\n", p.sqe.cid, p.sqe.qid, p.class, p.cix, p.pind);
            }
            return;
        }
        w!(o, "engine: {}\n", crate::cs::compute::ENGINE_BACKEND);
        w!(o, "programs (index: kind, state):\n");
        for (i, p) in cs.programs.borrow().iter().enumerate() {
            if let Some(d) = crate::cs::device::REGISTRY.get(i) {
                w!(o, "  {i}: device-defined {}: {}{}\n", d.name, d.about, if p.active { " (active)" } else { "" });
                continue;
            }
            let kind = "downloadable";
            if p.peocc == 0 {
                w!(o, "  {i}: {kind}, empty\n");
            } else {
                w!(o, "  {i}: {kind}, type {:#04x}, {} B, {}{}\n", p.ptype, p.psize, if p.active { "active" } else { "inactive" }, if p.running > 0 { ", running" } else { "" });
            }
        }
        let sets = cs.sets.borrow();
        w!(o, "range sets: {}\n", sets.len());
        for s in sets.iter() {
            let bytes: u64 = s.ranges.iter().map(|r| u64::from(r.len)).sum();
            w!(o, "  {}: {} ranges, {} B\n", s.rsid, s.ranges.len(), bytes);
        }
        let t = cs.stats.get();
        w!(o, "executes {} ({} faulted)  steps {}\n", t.executes, t.faults, t.steps);
        w!(o, "local memory {} KiB, {} backend (shell `slm`)\n", self.slm_size() / 1024, self.slm_backend());
    }

    /// `slm [stats]`: the Subsystem Local Memory namespace (NSID 3): its backend, size and counters; the other forms (host builds) read
    /// and write it.
    #[cfg(feature = "cs")]
    async fn sh_slm(&self, a: &[&str], o: &mut ShellOut) {
        if self.nvme.version < NvmeVersion::V2_0 {
            return o.push_str("not available before NVMe 2.0\n");
        }
        match a {
            [] | ["stats"] => self.sh_slm_stats(o),
            #[cfg(feature = "host")]
            _ => self.sh_slm_cmd(a, o).await,
            #[cfg(not(feature = "host"))]
            _ => o.push_str("usage: slm [stats]\n"),
        }
    }

    /// `slm` / `slm stats`: the local memory's size, the backend that holds it, and its counters.
    #[cfg(feature = "cs")]
    fn sh_slm_stats(&self, o: &mut ShellOut) {
        let t = self.slm_stats();
        w!(o, "local memory (NSID 3): {} B ({} KiB), backend {}\n", self.slm_size(), self.slm_size() / 1024, self.slm_backend());
        w!(o, "{} reads, {} writes, {} fills, {} copies, {} B moved, {} backend faults\n", t.reads, t.writes, t.fills, t.copies, t.bytes, t.faults);
    }

    /// The NVM subsystem as the firmware sees it: which controllers exist, what they share, and which namespace is attached where.
    fn sh_topology(&self, o: &mut ShellOut) {
        use crate::subsystem::{CNTLIDS, DYNAMIC_SLOTS, MAX_CONTROLLERS};
        let sub = &self.sub;
        w!(o, "NVM subsystem: {} controller(s), this one is CNTLID {} (slot {})\n", sub.controller_count(), self.cntlid(), self.cix);
        let mut cols = alloc::vec::Vec::new();
        for ix in (0..MAX_CONTROLLERS).filter(|&i| sub.present(i)) {
            let kind = if ix < DYNAMIC_SLOTS { if ix == 0 { "primary" } else { "additional" } } else { "SR-IOV secondary" };
            w!(o, "  controller {}: slot {ix}, {kind}{}\n", CNTLIDS[ix], if ix == self.cix { "  <- this shell" } else { "" });
            cols.push(ix);
        }
        o.push_str("shared by all controllers:\n  media: FTL and NAND, ");
        w!(o, "{} logical blocks host-visible\n", LOGICAL_BLOCKS);
        o.push_str("  namespace table, security provider (Opal), uncorrectable-LBA set, metadata store");
        #[cfg(feature = "kv")]
        o.push_str(", key-value store");
        #[cfg(feature = "zns")]
        o.push_str(", zoned namespace");
        #[cfg(feature = "rsv")]
        o.push_str(", reservations");
        #[cfg(feature = "nswp")]
        o.push_str(", namespace write protection");
        o.push_str("\nper controller: registers, queues, features, AER, error / SMART logs, DMA engine and host memory, write cache, workers, transports\n");
        o.push_str("namespaces (A = attached to the controller, - = not; * = shareable):\n  nsid  size(blocks)  ");
        for &ix in &cols {
            w!(o, " c{}", CNTLIDS[ix]);
        }
        o.push_str("\n");
        for e in sub.ns.list().iter() {
            w!(o, "  {:>4}  {:>12}  ", e.nsid, e.nsze);
            for &ix in &cols {
                w!(o, "  {}", if e.on(ix) { 'A' } else { '-' });
            }
            w!(o, "{}\n", if e.shared { " *" } else { "" });
        }
        let (free, hole) = sub.ns.free();
        w!(o, "  free {free} blocks, largest hole {hole}\n");
        o.push_str("  ANA group:");
        for e in sub.ns.list().iter() {
            w!(o, " ns{}={}", e.nsid, self.ana_group_of(e.nsid));
        }
        o.push_str("  (`ana` shows the path states)\n");
        #[cfg(feature = "cs")]
        o.push_str("fixed namespaces: 2 compute, 3 subsystem local memory (per controller)\n");
        #[cfg(feature = "kv")]
        o.push_str("                  4 key-value\n");
        #[cfg(feature = "zns")]
        o.push_str("                  5 zoned\n");
    }

    fn sh_ana(&self, a: &[&str], o: &mut ShellOut) {
        use crate::ana::*;
        use crate::subsystem::{CNTLIDS, MAX_CONTROLLERS};
        if !a.is_empty() {
            let (Some(c), Some(g), Some(s)) = (a.first().and_then(|v| v.parse::<u16>().ok()), a.get(1).and_then(|v| v.parse::<u32>().ok()), a.get(2)) else {
                return o.push_str("usage: ana [<cntlid> <group> opt|nonopt|inacc|loss|change]\n");
            };
            let st = match *s {
                "opt" => ANA_OPTIMIZED,
                "nonopt" => ANA_NON_OPTIMIZED,
                "inacc" => ANA_INACCESSIBLE,
                "loss" => ANA_PERSISTENT_LOSS,
                "change" => ANA_CHANGE,
                _ => return o.push_str("state: opt, nonopt, inacc, loss or change\n"),
            };
            return match self.ana_set_state(c, g, st) {
                Ok(()) => w!(o, "controller {c} group {g}: {s}\n"),
                Err(e) => w!(o, "failed: {e}\n"),
            };
        }
        let name = |s: u8| match s {
            ANA_OPTIMIZED => "optimized",
            ANA_NON_OPTIMIZED => "non-optimized",
            ANA_INACCESSIBLE => "inaccessible",
            ANA_PERSISTENT_LOSS => "persistent-loss",
            ANA_CHANGE => "change",
            _ => "?",
        };
        w!(o, "group  namespaces");
        for ix in (0..MAX_CONTROLLERS).filter(|&i| self.sub.present(i)) {
            w!(o, "  c{}", CNTLIDS[ix]);
        }
        o.push_str("\n");
        for g in 1..=ANA_GROUPS as u32 {
            w!(o, "{g:>5}  ");
            let mut any = false;
            for nsid in 1..=num_namespaces(self.nvme.version) {
                if self.ana_group_of(nsid) == g && self.ns_active_csi(nsid).is_some() {
                    w!(o, "{nsid} ");
                    any = true;
                }
            }
            if !any {
                o.push_str("-");
            }
            for ix in (0..MAX_CONTROLLERS).filter(|&i| self.sub.present(i)) {
                w!(o, "  {}", name(self.sub.ana.state(ix, g)));
            }
            o.push_str("\n");
        }
    }

    fn sh_ftl(&self, o: &mut ShellOut) {
        let Some(ftl) = self.ftl.try_get() else { return o.push_str("media busy (a flash operation is in flight): try again\n") };
        let (media, nand) = ftl.backend();
        w!(o, "media: {media}\nNAND driver: {}\nGC policy: {}\n", nand.unwrap_or("none"), ftl.gc_info().0);
        let (lo, hi, avg) = ftl.erase_spread();
        w!(o, "free blocks {}  erase count min {} max {} avg {}  spare {}%  worn {}%\n", ftl.free_blocks(), lo, hi, avg, self.spare_pct(), self.pct_used());
    }

    /// A log page: decoded for 01 (errors), 02 (SMART) and 03 (firmware slots) when no byte count is given; otherwise a hex dump, read
    /// through the admin path into the host buffer and dumped in place.
    async fn sh_log(&self, a: &[&str], o: &mut ShellOut) {
        let Some(lid) = a.first().and_then(|v| u8::from_str_radix(v.trim_start_matches("0x"), 16).ok()) else { return o.push_str("usage: log <lid hex> [bytes]\n") };
        if a.len() == 1 {
            match lid {
                1 => return self.sh_errors(&[], o),
                2 => return self.sh_smart(o),
                3 => return self.sh_fw(&[], o).await,
                _ => {}
            }
        }
        let n = a.get(1).and_then(|v| v.parse::<usize>().ok()).unwrap_or(64).min(512);
        let len = n.max(4) / 4 * 4;
        let buf = self.admin_buf();
        self.host_fill(buf, len, 0);
        let c = self.admin(AdminCmd::get_log_page(lid, NSID_ALL, buf, len as u32, true, 0)).await;
        if !c.status.is_success() {
            return w!(o, "log {lid:#x}: {}\n", c.status);
        }
        self.host_with(buf, len, |s| {
            for (i, c) in s.chunks(16).enumerate() {
                w!(o, "{:04x}:", i * 16);
                for x in c {
                    w!(o, " {x:02x}");
                }
                o.push_str("\n");
            }
        });
    }

    /// The text log ring of `logring.rs`.
    #[cfg(feature = "log-text")]
    fn sh_dmesg(&self, a: &[&str], o: &mut ShellOut) {
        use crate::logring as lr;
        match a.first().copied() {
            Some("clear") => {
                lr::clear();
                o.push_str("log cleared\n");
            }
            Some("level") => match a.get(1).and_then(|l| lr::level_by_name(l)) {
                Some(l) => {
                    lr::set_level(l);
                    w!(o, "recording {} and above\n", lr::level_name(l));
                }
                None => w!(o, "level is {}; usage: dmesg level trace|debug|info|warn|error\n", lr::level_name(lr::level())),
            },
            x => {
                let n = x.and_then(|v| v.parse::<usize>().ok()).unwrap_or(20).min(25);
                lr::for_each_newest(n, |t, l, text| {
                    w!(o, "[{:>6}.{:06}] {:<5} {text}\n", t / 1_000_000_000, t / 1000 % 1_000_000, lr::level_name(l));
                });
                let (kept, lost) = lr::counts();
                w!(o, "{kept} lines kept, {lost} lost, recording {} and above\n", lr::level_name(lr::level()));
            }
        }
    }

    /// `tasks`: the supervised services (name, state, mode, ready).  Without an attached supervisor, says so.
    fn sh_tasks(&self, o: &mut ShellOut) {
        let nodes = self.supervisor_nodes();
        for n in nodes {
            w!(o, "{:<10} {} {:<9}  ready {}\n", n.name(), Pad(crate::supervisor::node_state(n), 9), n.mode().as_str(), if n.is_ready() { "yes" } else { "no" });
        }
        if nodes.is_empty() {
            o.push_str("no supervisor running\n");
        }
    }

    /// Interactive shell on `io` until the stream ends (Ctrl-D on an empty line, or EOF).
    pub async fn shell_run<IO: ShellIo>(&self, io: &mut IO) -> Result<(), IoError> {
        let mut line = [0u8; SHELL_LINE_MAX]; // printable ASCII only
        let mut len = 0usize;
        let mut out = ShellOut::new();
        let mut esc = 0u8; // 0 normal, 1 after ESC, 2 inside CSI
        let mut last_cr = false;
        let (mut hpos, mut saved, mut saved_len) = (0usize, [0u8; SHELL_LINE_MAX], 0usize); // history: 0 = the line being typed
        info!("shell session started");
        io.write_all(PRODUCT_NAME.as_bytes()).await?;
        io.write_all(b" shell, `help` lists commands\r\n").await?;
        io.write_all(PROMPT).await?;
        let mut b = [0u8; 16];
        loop {
            let n = io.read(&mut b).await?;
            if n == 0 {
                return Ok(());
            }
            for &c in &b[..n] {
                match esc {
                    1 => {
                        esc = if c == b'[' { 2 } else { 0 };
                        continue;
                    }
                    2 => {
                        if (0x40..=0x7E).contains(&c) {
                            esc = 0;
                            if c == b'A' || c == b'B' {
                                let want = if c == b'A' { hpos + 1 } else { hpos.saturating_sub(1) };
                                if want > self.ext_hist_len() || want == hpos {
                                    continue;
                                }
                                if hpos == 0 {
                                    saved[..len].copy_from_slice(&line[..len]);
                                    saved_len = len;
                                }
                                hpos = want;
                                len = if hpos == 0 {
                                    line[..saved_len].copy_from_slice(&saved[..saved_len]);
                                    saved_len
                                } else {
                                    self.ext_hist_get(hpos, &mut line).unwrap_or(0)
                                };
                                redraw(io, &line[..len]).await?;
                            }
                        }
                        continue;
                    }
                    _ => {}
                }
                match c {
                    0x1B => esc = 1,
                    b'\r' | b'\n' => {
                        if c == b'\n' && last_cr {
                            last_cr = false;
                            continue;
                        }
                        last_cr = c == b'\r';
                        io.write_all(b"\r\n").await?;
                        out.clear();
                        let text = core::str::from_utf8(&line[..len]).unwrap_or("");
                        {
                            self.ext_hist_push(text);
                            hpos = 0;
                        }
                        let (paged, text) = match text.strip_prefix("more ") {
                            Some(r) => (true, r),
                            None => (false, text),
                        };
                        self.shell_exec_into(text, &mut out).await;
                        len = 0;
                        write_out(io, out.as_str(), paged).await?;
                        if self.cut_due() {
                            io.write_all(b"power cut requested: ending the session\r\n").await?;
                            return Ok(());
                        }
                        io.write_all(PROMPT).await?;
                    }
                    b'\t' => {
                        last_cr = false;
                        let word = core::str::from_utf8(&line[..len]).unwrap_or("");
                        // a command name, or the first argument of a command that completes one (`features get|set` take a feature
                        // name after the subcommand: the "command" is everything before the word being completed)
                        let (cmd, start) = match word.rsplit_once(' ') {
                            None => ("", 0),
                            Some((c, _)) if !c.contains(' ') || FEATURE_ARG.contains(&c) => (c, c.len() + 1),
                            Some(_) => continue,
                        };
                        let (mut common, mut list) = ([0u8; 24], ShellOut::new());
                        let (clen, count) = if start == 0 { self.complete_cmd(word, &mut common, &mut list) } else { self.complete_arg(cmd, &word[start..], &mut common, &mut list) };
                        let clen = clen + start; // `common` holds the word being completed; positions in `line` start at `start`
                        if count == 0 {
                            io.write_all(b"\x07").await?;
                        } else if clen > len && clen <= SHELL_LINE_MAX {
                            let add = &common[len - start..clen - start];
                            line[len..clen].copy_from_slice(add);
                            io.write_all(add).await?;
                            len = clen;
                            if count == 1 && len < SHELL_LINE_MAX {
                                line[len] = b' ';
                                len += 1;
                                io.write_all(b" ").await?;
                            }
                        } else if count > 1 {
                            io.write_all(b"\r\n").await?;
                            write_out(io, list.as_str(), false).await?;
                            io.write_all(b"\r\n").await?;
                            redraw(io, &line[..len]).await?;
                        }
                    }
                    0x08 | 0x7F => {
                        last_cr = false;
                        if len > 0 {
                            len -= 1;
                            io.write_all(b"\x08 \x08").await?;
                        }
                    }
                    0x03 => {
                        len = 0;
                        {
                            hpos = 0;
                        }
                        io.write_all(b"^C\r\n").await?;
                        io.write_all(PROMPT).await?;
                    }
                    0x15 => {
                        while len > 0 {
                            len -= 1;
                            io.write_all(b"\x08 \x08").await?;
                        }
                    }
                    0x04 if len == 0 => {
                        io.write_all(b"\r\n").await?;
                        return Ok(());
                    }
                    0x20..=0x7E => {
                        last_cr = false;
                        if len < SHELL_LINE_MAX {
                            line[len] = c;
                            len += 1;
                            io.write_all(&[c]).await?;
                        } else {
                            io.write_all(b"\x07").await?;
                        }
                    }
                    _ => {}
                }
            }
        }
    }

    /// The shell as a task body: serve `io` forever (re-reading after an error is up to the caller).
    pub async fn shell_task<IO: ShellIo>(&self, mut io: IO) -> Infallible {
        loop {
            let _ = self.shell_run(&mut io).await;
            crate::time::sleep_ns(10_000_000).await; // stream ended or failed: poll again later
        }
    }
}

const PROMPT: &[u8] = b"ssd> ";
/// Commands per page of `help all`.
const HELP_PAGE: usize = 30;
/// Lines per page for `more`.
const PAGE_LINES: usize = 20;

/// Erase the line and draw the prompt and `line` again.
async fn redraw<IO: ShellIo>(io: &mut IO, line: &[u8]) -> Result<(), IoError> {
    io.write_all(b"\r\x1b[K").await?;
    io.write_all(PROMPT).await?;
    io.write_all(line).await
}

/// Write command output with CRLF line ends; `paged`: stop every [`PAGE_LINES`] lines until a key (`q` ends the output).
async fn write_out<IO: ShellIo>(io: &mut IO, text: &str, paged: bool) -> Result<(), IoError> {
    let mut lines = 0usize;
    for piece in text.split_inclusive('\n') {
        match piece.strip_suffix('\n') {
            Some(p) => {
                io.write_all(p.as_bytes()).await?;
                io.write_all(b"\r\n").await?;
                lines += 1;
            }
            None => io.write_all(piece.as_bytes()).await?,
        }
        if paged && lines.is_multiple_of(PAGE_LINES) && lines > 0 && piece.ends_with('\n') {
            io.write_all(b"--More-- (space: next page, q: stop)").await?;
            let mut k = [0u8; 1];
            let n = io.read(&mut k).await?;
            io.write_all(b"\r\x1b[K").await?;
            if n == 0 || k[0] == b'q' || k[0] == 3 {
                break;
            }
        }
    }
    Ok(())
}

// ---- simulated terminal --------------------------------------------------------------------------------------

#[cfg(feature = "host")]
use alloc::collections::VecDeque;
#[cfg(feature = "host")]
use alloc::rc::Rc;
#[cfg(feature = "host")]
use alloc::string::String;
#[cfg(feature = "host")]
use alloc::vec::Vec;
#[cfg(feature = "host")]
use embassy_sync::signal::Signal;

#[cfg(feature = "host")]
struct TermInner {
    input: VecDeque<u8>,
    output: Vec<u8>,
    closed: bool,
}

#[cfg(feature = "host")]
impl core::fmt::Debug for TermInner {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TermInner").finish_non_exhaustive()
    }
}

#[cfg(feature = "host")]
/// A terminal for tests: `type_str` feeds input, `output` collects what the shell wrote.  Clones share state.
#[derive(Clone)]
pub struct SimTerminal {
    inner: Rc<RefCell<TermInner>>,
    wake: Rc<Signal<crate::fw::Rm, ()>>,
}

#[cfg(feature = "host")]
impl core::fmt::Debug for SimTerminal {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SimTerminal").finish_non_exhaustive()
    }
}

#[cfg(feature = "host")]
impl Default for SimTerminal {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(feature = "host")]
impl SimTerminal {
    #[must_use]
    pub fn new() -> Self {
        SimTerminal { inner: Rc::new(RefCell::new(TermInner { input: VecDeque::new(), output: Vec::new(), closed: false })), wake: Rc::new(Signal::new()) }
    }

    pub fn type_str(&self, s: &str) {
        self.inner.borrow_mut().input.extend(s.bytes());
        self.wake.signal(());
    }

    pub fn type_bytes(&self, b: &[u8]) {
        self.inner.borrow_mut().input.extend(b.iter().copied());
        self.wake.signal(());
    }

    pub fn close(&self) {
        self.inner.borrow_mut().closed = true;
        self.wake.signal(());
    }

    #[must_use]
    pub fn output(&self) -> String {
        String::from_utf8_lossy(&self.inner.borrow().output).into_owned()
    }

    pub fn clear_output(&self) {
        self.inner.borrow_mut().output.clear();
    }
}

#[cfg(feature = "host")]
impl ShellIo for SimTerminal {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        loop {
            {
                let mut i = self.inner.borrow_mut();
                if !i.input.is_empty() {
                    let n = buf.len().min(i.input.len());
                    for (b, x) in buf.iter_mut().zip(i.input.drain(..n)) {
                        *b = x;
                    }
                    return Ok(n);
                }
                if i.closed {
                    return Ok(0);
                }
            }
            self.wake.wait().await;
        }
    }

    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError> {
        self.inner.borrow_mut().output.extend_from_slice(buf);
        Ok(())
    }
}

