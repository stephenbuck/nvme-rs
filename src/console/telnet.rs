//! Telnet console: the shell over a TCP byte stream.
//!
//! The library does not depend on a network stack.  [`TelnetStream`] is what it needs from one listening TCP socket (accept, read, write,
//! close; `embassy_net::tcp::TcpSocket` has exactly these), [`TelnetConsole`] speaks enough of the Telnet protocol (RFC 854 / 855) to make a
//! stock `telnet` client behave, and `Ssd::telnet_shell_task` serves one shell session per connection.  The board adapts its
//! `embassy-net` socket in `boards/template/src/main.rs`.  [`SimTelnet`] (feature `host`) is a simulated client for the tests.
//!
//! **No authentication and no encryption.**  Anyone who can reach the port has the whole shell, including its fault-injection and
//! destructive commands, and everything crosses the network in clear text.  Bind it to a management network only (docs/TELNET.md).
//!
//! Protocol handled:
//! * On connect the server offers `WILL ECHO`, `WILL SUPPRESS-GO-AHEAD` and asks `DO SUPPRESS-GO-AHEAD`: character-at-a-time mode with the server
//!   echoing (the shell's line editor does the echo).  The client's replies to these are accepted silently.
//! * Any other option the client offers (`WILL x`) is refused with `DONT x`, any it asks for (`DO x`) with `WONT x`.  `WONT` / `DONT` are never
//!   answered, so negotiations cannot loop.
//! * Sub-negotiations (`IAC SB ... IAC SE`, e.g. window size) are skipped.
//! * `IAC IAC` is the data byte FFh; in the output, FFh is doubled.  `IAC IP` / `IAC BRK` become Ctrl-C, `IAC EC` becomes DEL, `IAC EL` becomes Ctrl-U;
//!   other commands (NOP, AYT, GA, ...) are ignored.
//! * `CR NUL` and `CR LF` both end a line: the NUL is ignored by the shell, the LF is absorbed after a CR.
//! * Ctrl-D on an empty line ends the session; the task then closes the socket and accepts the next connection.

use alloc::vec::Vec;
use core::cell::Cell;
use core::convert::Infallible;

use crate::shell::{IoError, ShellIo};
use crate::system::Ssd;

/// One listening TCP socket, as the console needs it.
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait TelnetStream {
    /// Wait for a client.
    async fn accept(&mut self) -> Result<(), IoError>;
    /// Read at least one byte; `Ok(0)` means the peer closed.
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError>;
    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError>;
    /// Flush and close the connection (the next `accept` waits for a new one).
    async fn close(&mut self);
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TelnetStats {
    pub sessions: u32,
    /// Data bytes delivered to the shell / sent by it (protocol bytes not counted).
    pub rx_bytes: u64,
    pub tx_bytes: u64,
    /// Options the client offered or asked for that were refused.
    pub options_refused: u64,
    /// Telnet commands (IAC sequences other than IAC IAC) received.
    pub iac_commands: u64,
    pub accept_errors: u32,
}

#[derive(Debug)]
pub struct TelnetState {
    s: Cell<TelnetStats>,
    connected: Cell<bool>,
}

impl TelnetState {
    pub fn new() -> Self {
        TelnetState { s: Cell::new(TelnetStats::default()), connected: Cell::new(false) }
    }
    fn update(&self, f: impl FnOnce(&mut TelnetStats)) {
        let mut s = self.s.get();
        f(&mut s);
        self.s.set(s);
    }
}

impl Default for TelnetState {
    fn default() -> Self {
        Self::new()
    }
}

const IAC: u8 = 255;
const DONT: u8 = 254;
const DO: u8 = 253;
const WONT: u8 = 252;
const WILL: u8 = 251;
const SB: u8 = 250;
const SE: u8 = 240;
const OPT_ECHO: u8 = 1;
const OPT_SGA: u8 = 3;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Rx {
    Data,
    Iac,
    /// After IAC WILL / WONT / DO / DONT: the command byte.
    Opt(u8),
    /// Inside a sub-negotiation.
    Sb,
    /// Inside a sub-negotiation, after an IAC.
    SbIac,
}

const RAW: usize = 32;

/// The console over a [`TelnetStream`].
pub struct TelnetConsole<'a, T: TelnetStream> {
    ssd: &'a Ssd,
    io: &'a mut T,
    rx: Rx,
}

impl<T: TelnetStream> core::fmt::Debug for TelnetConsole<'_, T> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TelnetConsole").finish_non_exhaustive() // the drive and the stream: not printed
    }
}

impl<'a, T: TelnetStream> TelnetConsole<'a, T> {
    pub fn new(ssd: &'a Ssd, io: &'a mut T) -> Self {
        TelnetConsole { ssd, io, rx: Rx::Data }
    }

    /// Send the opening negotiation.  Call once, before `shell_run`.
    pub async fn start(&mut self) -> Result<(), IoError> {
        self.io.write_all(&[IAC, WILL, OPT_ECHO, IAC, WILL, OPT_SGA, IAC, DO, OPT_SGA]).await
    }

    /// Run `raw` through the protocol state machine.  Data goes to `out`, negotiation replies to `reply`; returns (data bytes, reply bytes).
    fn filter(&mut self, raw: &[u8], out: &mut [u8], reply: &mut [u8; RAW * 3]) -> (usize, usize) {
        let (mut o, mut r) = (0usize, 0usize);
        let mut cmds = 0u64;
        let mut refused = 0u64;
        for &c in raw {
            self.rx = match self.rx {
                Rx::Data => {
                    if c == IAC {
                        Rx::Iac
                    } else {
                        out[o] = c;
                        o += 1;
                        Rx::Data
                    }
                }
                Rx::Iac => match c {
                    IAC => {
                        out[o] = IAC;
                        o += 1;
                        Rx::Data
                    }
                    WILL | WONT | DO | DONT => {
                        cmds += 1;
                        Rx::Opt(c)
                    }
                    SB => {
                        cmds += 1;
                        Rx::Sb
                    }
                    243 | 244 => {
                        // BRK, IP: Ctrl-C
                        cmds += 1;
                        out[o] = 0x03;
                        o += 1;
                        Rx::Data
                    }
                    247 => {
                        // EC: erase character
                        cmds += 1;
                        out[o] = 0x7F;
                        o += 1;
                        Rx::Data
                    }
                    248 => {
                        // EL: erase line
                        cmds += 1;
                        out[o] = 0x15;
                        o += 1;
                        Rx::Data
                    }
                    _ => {
                        cmds += 1; // NOP, DM, AO, AYT, GA, a stray SE: ignored
                        Rx::Data
                    }
                },
                Rx::Opt(cmd) => {
                    let accepted = matches!((cmd, c), (DO | DONT, OPT_ECHO | OPT_SGA) | (WILL | WONT, OPT_SGA | OPT_ECHO));
                    match cmd {
                        DO if !accepted => {
                            reply[r..r + 3].copy_from_slice(&[IAC, WONT, c]);
                            r += 3;
                            refused += 1;
                        }
                        WILL if !accepted => {
                            reply[r..r + 3].copy_from_slice(&[IAC, DONT, c]);
                            r += 3;
                            refused += 1;
                        }
                        _ => {} // WONT / DONT are never answered; DO / WILL ECHO and SGA answer our own offers
                    }
                    Rx::Data
                }
                Rx::Sb => {
                    if c == IAC {
                        Rx::SbIac
                    } else {
                        Rx::Sb
                    }
                }
                Rx::SbIac => match c {
                    SE => Rx::Data,
                    IAC => Rx::Sb,
                    _ => Rx::Sb,
                },
            };
        }
        if cmds > 0 || refused > 0 {
            self.ssd.telnet.update(|s| {
                s.iac_commands += cmds;
                s.options_refused += refused;
            });
        }
        (o, r)
    }
}

impl<T: TelnetStream> ShellIo for TelnetConsole<'_, T> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        let mut raw = [0u8; RAW];
        let mut reply = [0u8; RAW * 3];
        loop {
            let want = buf.len().min(RAW);
            let n = self.io.read(&mut raw[..want]).await?;
            if n == 0 {
                return Ok(0);
            }
            let (o, r) = self.filter(&raw[..n], buf, &mut reply);
            if r > 0 {
                self.io.write_all(&reply[..r]).await?;
            }
            if o > 0 {
                self.ssd.telnet.update(|s| s.rx_bytes += o as u64);
                return Ok(o);
            }
        }
    }

    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError> {
        // double every FFh; send in pieces of a small stack buffer
        let mut tmp = [0u8; 64];
        let mut t = 0usize;
        for &b in buf {
            if t + 2 > tmp.len() {
                self.io.write_all(&tmp[..t]).await?;
                t = 0;
            }
            tmp[t] = b;
            t += 1;
            if b == IAC {
                tmp[t] = IAC;
                t += 1;
            }
        }
        if t > 0 {
            self.io.write_all(&tmp[..t]).await?;
        }
        self.ssd.telnet.update(|s| s.tx_bytes += buf.len() as u64);
        Ok(())
    }
}

impl Ssd {
    pub fn telnet_stats(&self) -> TelnetStats {
        self.telnet.s.get()
    }

    /// Serve the shell on `stream`: accept a client, run one session, close, repeat.  An infinite task body.
    pub async fn telnet_shell_task<T: TelnetStream>(&self, stream: &mut T) -> Infallible {
        loop {
            if stream.accept().await.is_err() {
                self.telnet.update(|s| s.accept_errors += 1);
                crate::time::sleep_ns(100_000_000).await;
                continue;
            }
            self.telnet.connected.set(true);
            self.telnet.update(|s| s.sessions += 1);
            {
                let mut io = TelnetConsole::new(self, stream);
                if io.start().await.is_ok() {
                    let _ = self.shell_run(&mut io).await;
                }
            }
            self.telnet.connected.set(false);
            stream.close().await;
        }
    }

    pub(crate) fn sh_telnet(&self, w: &mut impl core::fmt::Write) {
        let s = self.telnet_stats();
        let _ = writeln!(
            w,
            "{}  sessions {}  rx {} tx {} bytes  options refused {}  telnet commands {}  accept errors {}",
            if self.telnet.connected.get() { "client connected" } else { "no client" },
            s.sessions,
            s.rx_bytes,
            s.tx_bytes,
            s.options_refused,
            s.iac_commands,
            s.accept_errors
        );
    }
}

// ---- simulated client ---------------------------------------------------------------------------------------------

#[cfg(feature = "host")]
mod sim {
    use super::*;
    use alloc::collections::VecDeque;
    use alloc::rc::Rc;
    use core::cell::RefCell;
    use embassy_sync::signal::Signal;

    use crate::fw::Rm;

    #[derive(Default)]
    struct Inner {
        pending: bool, // a client is waiting to be accepted
        connected: bool,
        to_srv: VecDeque<u8>,
        from_srv: Vec<u8>,
        closed_by_client: bool,
        server_closes: u32,
    }

    /// A simulated telnet client and listening socket in one: `SimTelnet` is the server side handed to the firmware, the client side is its methods.
    #[derive(Clone)]
    pub struct SimTelnet {
        inner: Rc<RefCell<Inner>>,
        wake: Rc<Signal<Rm, ()>>,
    }

    impl core::fmt::Debug for SimTelnet {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            f.debug_struct("SimTelnet").finish_non_exhaustive()
        }
    }

    impl Default for SimTelnet {
        fn default() -> Self {
            Self::new()
        }
    }

    impl SimTelnet {
        pub fn new() -> Self {
            SimTelnet { inner: Rc::new(RefCell::new(Inner::default())), wake: Rc::new(Signal::new()) }
        }
        /// The client connects (it waits in the backlog until the server accepts).
        pub fn client_connect(&self) {
            let mut i = self.inner.borrow_mut();
            i.pending = true;
            i.closed_by_client = false;
            i.to_srv.clear();
            drop(i);
            self.wake.signal(());
        }
        /// The client sends raw bytes (protocol bytes included).
        pub fn client_send(&self, data: &[u8]) {
            self.inner.borrow_mut().to_srv.extend(data.iter().copied());
            self.wake.signal(());
        }
        /// The client closes its end: the server reads 0.
        pub fn client_close(&self) {
            self.inner.borrow_mut().closed_by_client = true;
            self.wake.signal(());
        }
        /// Everything the server sent since the last call, raw.
        pub fn client_take(&self) -> Vec<u8> {
            core::mem::take(&mut self.inner.borrow_mut().from_srv)
        }
        pub fn client_connected(&self) -> bool {
            self.inner.borrow().connected
        }
        /// How many times the server closed a connection.
        pub fn server_closes(&self) -> u32 {
            self.inner.borrow().server_closes
        }
    }

    impl TelnetStream for SimTelnet {
        async fn accept(&mut self) -> Result<(), IoError> {
            loop {
                {
                    let mut i = self.inner.borrow_mut();
                    if i.pending {
                        i.pending = false;
                        i.connected = true;
                        return Ok(());
                    }
                }
                self.wake.wait().await;
            }
        }
        async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
            loop {
                {
                    let mut i = self.inner.borrow_mut();
                    if !i.connected {
                        return Err(IoError);
                    }
                    if !i.to_srv.is_empty() {
                        let n = buf.len().min(i.to_srv.len());
                        for (b, x) in buf.iter_mut().zip(i.to_srv.drain(..n)) {
                            *b = x;
                        }
                        return Ok(n);
                    }
                    if i.closed_by_client {
                        return Ok(0);
                    }
                }
                self.wake.wait().await;
            }
        }
        async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError> {
            let mut i = self.inner.borrow_mut();
            if !i.connected {
                return Err(IoError);
            }
            i.from_srv.extend_from_slice(buf);
            Ok(())
        }
        async fn close(&mut self) {
            let mut i = self.inner.borrow_mut();
            i.connected = false;
            i.server_closes += 1;
        }
    }
}

#[cfg(feature = "host")]
pub use sim::SimTelnet;
