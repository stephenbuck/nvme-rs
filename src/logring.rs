//! Text log ring (feature `log-text`): what the `info!` / `warn!` / ... macros of `log.rs` print, kept in RAM and shown by the shell's `dmesg`
//! (any console transport: UART, USB CDC, telnet).  Independent of `defmt`: with both features a message goes to both.
//!
//! * [`LOG_LINES`] lines of at most [`LOG_LINE_MAX`] bytes each (`config.rs`), a fixed static ring, no heap.  The oldest line is overwritten; the number of
//!   overwritten lines is counted (`dmesg` shows it).  Longer messages are cut.
//! * Lines below the threshold ([`level`], default [`INFO`]) are dropped **before** they are formatted, so `debug!` / `trace!` cost a comparison.
//! * The ring is one per program (log macros have no handle on a device), so on firmware there is one shared static behind a critical-section mutex: every
//!   access is a short critical section, so a log macro is safe from a task, an interrupt handler or a second core.  A call that arrives while another
//!   message is being formatted (re-entry) is dropped and counted.
//!   With `std` (host tests) the ring is thread local, so every test thread has its own.
//! * RAM: `LOG_LINES * (LOG_LINE_MAX + 16)` bytes.

use core::fmt::{self, Write};

use crate::config::{LOG_LINES, LOG_LINE_MAX};

pub const TRACE: u8 = 0;
pub const DEBUG: u8 = 1;
pub const INFO: u8 = 2;
pub const WARN: u8 = 3;
pub const ERROR: u8 = 4;

#[must_use]
pub fn level_name(l: u8) -> &'static str {
    ["TRACE", "DEBUG", "INFO", "WARN", "ERROR"].get(l as usize).copied().unwrap_or("?")
}

#[must_use]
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
    /// Lines pushed out by newer ones (and lines dropped by the re-entrancy guard).
    lost: u32,
    busy: bool,
}

impl Ring {
    const fn new() -> Self {
        Ring { lines: [Line { t_ns: 0, level: 0, n: 0, b: [0; LOG_LINE_MAX] }; LOG_LINES], head: 0, len: 0, lost: 0, busy: false }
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
    use core::cell::RefCell;
    use embassy_sync::blocking_mutex::CriticalSectionMutex;

    use core::sync::atomic::{AtomicU8, Ordering::Relaxed};

    static RING: CriticalSectionMutex<RefCell<Ring>> = CriticalSectionMutex::new(RefCell::new(Ring::new()));
    /// Outside the ring's lock: a filtered message takes no critical section (a plain load: thumbv6m has those too).
    static MIN_LEVEL: AtomicU8 = AtomicU8::new(super::INFO);

    /// `f` runs in a critical section (interrupts off, the other core held off) and never logs, so the borrow is never contended.
    pub fn with<R>(f: impl FnOnce(&mut Ring) -> R) -> R {
        RING.lock(|r| f(&mut r.borrow_mut()))
    }
    pub fn min_level() -> u8 {
        MIN_LEVEL.load(Relaxed)
    }
    pub fn set_min_level(l: u8) {
        MIN_LEVEL.store(l, Relaxed);
    }
}

#[cfg(feature = "std")]
mod store {
    use super::Ring;
    use std::cell::RefCell;

    std::thread_local! {
        static RING: RefCell<Ring> = const { RefCell::new(Ring::new()) };
        static MIN_LEVEL: std::cell::Cell<u8> = const { std::cell::Cell::new(super::INFO) };
    }

    pub fn with<R>(f: impl FnOnce(&mut Ring) -> R) -> R {
        RING.with(|r| f(&mut r.borrow_mut()))
    }
    pub fn min_level() -> u8 {
        MIN_LEVEL.with(std::cell::Cell::get)
    }
    pub fn set_min_level(l: u8) {
        MIN_LEVEL.with(|m| m.set(l));
    }
}

use store::{min_level, set_min_level, with};

/// Record a message (called by the log macros).
pub fn push(level: u8, args: fmt::Arguments<'_>) {
    if level < min_level() {
        return;
    }
    // claim the ring for this message (a message logged while one is being formatted is counted as lost)
    let busy = with(|r| {
        let busy = core::mem::replace(&mut r.busy, true);
        r.lost += u32::from(busy);
        busy
    });
    if busy {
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
#[must_use]
pub fn level() -> u8 {
    min_level()
}

pub fn set_level(l: u8) {
    set_min_level(l.min(ERROR));
}

pub fn clear() {
    with(|r| {
        r.head = 0;
        r.len = 0;
        r.lost = 0;
    });
}

/// `(lines kept, lines lost)`.
#[must_use]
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
