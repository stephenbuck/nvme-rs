//! Text log ring (feature `log-text`): what the `info!` / `warn!` / ... macros of `log.rs` print, kept in RAM and shown by the shell's `dmesg`
//! (any console transport: UART, USB CDC, telnet).  Independent of `defmt`: with both features a message goes to both.
//!
//! * [`LOG_LINES`] lines of at most [`LOG_LINE_MAX`] bytes each (`config.rs`), a fixed static ring, no heap.  The oldest line is overwritten; the number of
//!   overwritten lines is counted (`dmesg` shows it).  Longer messages are cut.
//! * Lines below the threshold ([`level`], default [`INFO`]) are dropped **before** they are formatted, so `debug!` / `trace!` cost a comparison.
//! * The ring is one per program (log macros have no handle on a device), so on firmware there is one shared static.  It is not locked: log macros must be called
//!   from the executor thread (tasks), not from an interrupt handler or a second core.  A call that would re-enter the ring is dropped and counted.
//!   With `std` (host tests) the ring is thread local, so every test thread has its own.
//! * RAM: `LOG_LINES * (LOG_LINE_MAX + 16)` bytes.

use core::fmt::{self, Write};

use crate::config::{LOG_LINES, LOG_LINE_MAX};

pub const TRACE: u8 = 0;
pub const DEBUG: u8 = 1;
pub const INFO: u8 = 2;
pub const WARN: u8 = 3;
pub const ERROR: u8 = 4;

pub fn level_name(l: u8) -> &'static str {
    ["TRACE", "DEBUG", "INFO", "WARN", "ERROR"].get(l as usize).copied().unwrap_or("?")
}

pub fn level_by_name(s: &str) -> Option<u8> {
    (0..5u8).find(|&l| level_name(l).eq_ignore_ascii_case(s))
}

#[derive(Clone, Copy)]
struct Line {
    t_ns: u64,
    level: u8,
    n: u8,
    b: [u8; LOG_LINE_MAX],
}

struct Ring {
    lines: [Line; LOG_LINES],
    head: usize,
    len: usize,
    min_level: u8,
    /// Lines pushed out by newer ones (and lines dropped by the re-entrancy guard).
    lost: u32,
    busy: bool,
}

impl Ring {
    const fn new() -> Self {
        Ring { lines: [Line { t_ns: 0, level: 0, n: 0, b: [0; LOG_LINE_MAX] }; LOG_LINES], head: 0, len: 0, min_level: INFO, lost: 0, busy: false }
    }
}

struct Fixed<'a> {
    buf: &'a mut [u8],
    n: usize,
}

impl Write for Fixed<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let mut k = s.len().min(self.buf.len() - self.n);
        while !s.is_char_boundary(k) {
            k -= 1;
        }
        self.buf[self.n..self.n + k].copy_from_slice(&s.as_bytes()[..k]);
        self.n += k;
        Ok(())
    }
}

#[cfg(not(feature = "std"))]
mod store {
    use super::Ring;
    use core::cell::UnsafeCell;

    struct Global(UnsafeCell<Ring>);
    // SAFETY: documented in the module header: used from the single executor thread only (the rest of the crate is `!Send` as well).
    unsafe impl Sync for Global {}
    static RING: Global = Global(UnsafeCell::new(Ring::new()));

    pub fn with<R>(f: impl FnOnce(&mut Ring) -> R) -> R {
        // SAFETY: see above; re-entry is excluded by `Ring::busy`, which every caller of `with` checks.
        f(unsafe { &mut *RING.0.get() })
    }
}

#[cfg(feature = "std")]
mod store {
    use super::Ring;
    use std::cell::RefCell;

    std::thread_local! {
        static RING: RefCell<Ring> = const { RefCell::new(Ring::new()) };
    }

    pub fn with<R>(f: impl FnOnce(&mut Ring) -> R) -> R {
        RING.with(|r| f(&mut r.borrow_mut()))
    }
}

use store::with;

/// Record a message (called by the log macros).
pub fn push(level: u8, args: fmt::Arguments<'_>) {
    if with(|r| level < r.min_level) {
        return;
    }
    if with(|r| core::mem::replace(&mut r.busy, true)) {
        with(|r| r.lost += 1);
        return;
    }
    // format outside `with`: the arguments are plain values, they never log, but the busy flag guards it anyway
    let mut line = Line { t_ns: crate::time::now_ns(), level, n: 0, b: [0; LOG_LINE_MAX] };
    let mut w = Fixed { buf: &mut line.b, n: 0 };
    let _ = w.write_fmt(args);
    line.n = w.n as u8;
    with(|r| {
        let slot = (r.head + r.len) % LOG_LINES;
        if r.len == LOG_LINES {
            r.head = (r.head + 1) % LOG_LINES;
            r.lost += 1;
        } else {
            r.len += 1;
        }
        r.lines[slot] = line;
        r.busy = false;
    });
}

/// Lowest level recorded.
pub fn level() -> u8 {
    with(|r| r.min_level)
}

pub fn set_level(l: u8) {
    with(|r| r.min_level = l.min(ERROR));
}

pub fn clear() {
    with(|r| {
        r.head = 0;
        r.len = 0;
        r.lost = 0;
    });
}

/// `(lines kept, lines lost)`.
pub fn counts() -> (usize, u32) {
    with(|r| (r.len, r.lost))
}

/// Call `f(time_ns, level, text)` for the newest `n` lines, oldest of them first.
pub fn for_each_newest(n: usize, mut f: impl FnMut(u64, u8, &str)) {
    with(|r| {
        let n = n.min(r.len);
        for k in (r.len - n)..r.len {
            let l = &r.lines[(r.head + k) % LOG_LINES];
            f(l.t_ns, l.level, core::str::from_utf8(&l.b[..l.n as usize]).unwrap_or("?"));
        }
    });
}
