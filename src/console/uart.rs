//! A 16550-style UART and the glue that runs the shell on it.
//!
//! * Registers (`uart_reg_read` / `uart_reg_write`, byte offsets 0..7 as on a 16550): RBR / THR / DLL, IER / DLM,
//!   IIR / FCR, LCR, MCR, LSR, MSR, SCR.  16 byte FIFOs (FCR bit 0 enables them: otherwise one byte holding registers),
//!   RX trigger levels 1 / 4 / 8 / 14, loopback (MCR bit 4), the line status errors (overrun, framing) and
//!   the interrupt identification (IIR) for receive data, transmitter empty and line status.
//! * Timing: a character takes `start + data + parity + stop` bit times, the bit time being
//!   `16 * divisor / UART_CLK_HZ`.  Transmitted bytes leave on the wire one frame time apart, received bytes
//!   arrive one frame time apart, so a shell on 115200 baud really does take 87 microseconds per character.
//! * The wire: a terminal (the tests) calls `uart_wire_send` and reads `uart_wire_take`.  If the wire's baud rate is more than 3 %
//!   off, or its frame format differs from LCR, every received character is a framing error (data 00h).
//! * [`UartIo`] makes the UART a `ShellIo`; `uart_shell_task` serves the shell on it.  There is no interrupt controller
//!   in this model: IIR shows what would interrupt, and the shell waits for data by time.
//!
//! The register map and bit meanings are from memory of the 16550 datasheet.  Not modelled: modem control lines
//! (MSR reads 0 apart from loopback being ignored), break, 5-bit characters' 1.5 stop bits (2 are used), character
//! timeout interrupt, DMA / 16750 extras.

use alloc::collections::VecDeque;
use alloc::string::String;
use alloc::vec::Vec;
use core::cell::RefCell;
use core::convert::Infallible;

use embassy_sync::signal::Signal;

use crate::config::*;
use crate::fw::Rm;
use crate::shell::{IoError, ShellIo};
use crate::system::Ssd;
use crate::time::{now_ns, sleep_until_ns};

pub const UART_RBR: u8 = 0;
pub const UART_THR: u8 = 0;
pub const UART_DLL: u8 = 0;
pub const UART_IER: u8 = 1;
pub const UART_DLM: u8 = 1;
pub const UART_IIR: u8 = 2;
pub const UART_FCR: u8 = 2;
pub const UART_LCR: u8 = 3;
pub const UART_MCR: u8 = 4;
pub const UART_LSR: u8 = 5;
pub const UART_MSR: u8 = 6;
pub const UART_SCR: u8 = 7;

pub const LSR_DR: u8 = 1;
pub const LSR_OE: u8 = 2;
pub const LSR_PE: u8 = 4;
pub const LSR_FE: u8 = 8;
pub const LSR_THRE: u8 = 0x20;
pub const LSR_TEMT: u8 = 0x40;
pub const LSR_FIFO_ERR: u8 = 0x80;
pub const LCR_DLAB: u8 = 0x80;
pub const IER_RDA: u8 = 1;
pub const IER_THRE: u8 = 2;
pub const IER_LINE: u8 = 4;
pub const MCR_LOOP: u8 = 0x10;
/// IIR codes (bits 3:0); bit 0 set means nothing is pending.
pub const IIR_NONE: u8 = 1;
pub const IIR_LINE: u8 = 6;
pub const IIR_RDA: u8 = 4;
pub const IIR_THRE: u8 = 2;

/// Frame format of the other end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WireFormat {
    pub baud: u32,
    /// 5..=8
    pub data_bits: u8,
    pub parity: bool,
    /// 1 or 2
    pub stop_bits: u8,
}

impl WireFormat {
    #[must_use]
    pub const fn n81(baud: u32) -> Self {
        WireFormat { baud, data_bits: 8, parity: false, stop_bits: 1 }
    }
    fn frame_bits(&self) -> u64 {
        1 + u64::from(self.data_bits) + u64::from(self.parity) + u64::from(self.stop_bits)
    }
    fn frame_ns(&self) -> u64 {
        self.frame_bits() * 1_000_000_000 / u64::from(self.baud.max(1))
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct UartStats {
    pub tx_bytes: u64,
    pub rx_bytes: u64,
    pub overruns: u64,
    pub framing_errors: u64,
    /// Bytes written to THR with no room.
    pub tx_lost: u64,
}

struct U {
    ier: u8,
    lcr: u8,
    mcr: u8,
    scr: u8,
    fifo: bool,
    trig: usize,
    dll: u8,
    dlm: u8,
    rx: VecDeque<u8>,
    lsr_err: u8,
    /// Bytes on their way in: (arrival, value, framing error).
    rx_wire: VecDeque<(u64, u8, bool)>,
    rx_wire_free: u64,
    /// Bytes queued for transmission: (start, end, value).
    tx_q: VecDeque<(u64, u64, u8)>,
    tx_free: u64,
    wire_out: Vec<(u64, u8)>,
    thre_ack: bool,
    stats: UartStats,
}

impl U {
    fn divisor(&self) -> u64 {
        ((u64::from(self.dlm) << 8) | u64::from(self.dll)).max(1)
    }
    fn baud(&self) -> u64 {
        UART_CLK_HZ / (16 * self.divisor())
    }
    fn frame_bits(&self) -> u64 {
        let data = 5 + u64::from(self.lcr & 3);
        let stop = if self.lcr & 4 != 0 { 2 } else { 1 };
        1 + data + u64::from(self.lcr & 8 != 0) + stop
    }
    fn frame_ns(&self) -> u64 {
        self.frame_bits() * 16 * self.divisor() * 1_000_000_000 / UART_CLK_HZ
    }
    fn waiting(&self, now: u64) -> usize {
        self.tx_q.iter().filter(|e| e.0 > now).count()
    }
    fn capacity(&self) -> usize {
        if self.fifo {
            UART_FIFO_DEPTH
        } else {
            1
        }
    }
    /// Move everything that has happened by `now` into its place.
    fn sync(&mut self, now: u64) {
        while self.tx_q.front().is_some_and(|e| e.1 <= now) {
            let Some((_, end, b)) = self.tx_q.pop_front() else { break };
            self.stats.tx_bytes += 1;
            if self.mcr & MCR_LOOP != 0 {
                self.rx_wire.push_back((end, b, false));
            } else {
                self.wire_out.push((end, b));
            }
        }
        while self.rx_wire.front().is_some_and(|e| e.0 <= now) {
            let Some((_, b, fe)) = self.rx_wire.pop_front() else { break };
            if fe {
                self.stats.framing_errors += 1;
                self.lsr_err |= LSR_FE;
            }
            if self.rx.len() >= self.capacity() {
                self.stats.overruns += 1;
                self.lsr_err |= LSR_OE; // the new character is lost
            } else {
                self.stats.rx_bytes += 1;
                self.rx.push_back(if fe { 0 } else { b });
            }
        }
    }
    fn thre(&self, now: u64) -> bool {
        self.waiting(now) == 0
    }
    fn iir(&mut self, now: u64) -> u8 {
        let fifo_bits = if self.fifo { 0xC0 } else { 0 };
        let code = if self.ier & IER_LINE != 0 && self.lsr_err != 0 {
            IIR_LINE
        } else if self.ier & IER_RDA != 0 && self.rx.len() >= self.trig {
            IIR_RDA
        } else if self.ier & IER_THRE != 0 && self.thre(now) && !self.thre_ack {
            self.thre_ack = true; // reading IIR clears this interrupt
            IIR_THRE
        } else {
            IIR_NONE
        };
        fifo_bits | code
    }
    fn thr_write(&mut self, now: u64, b: u8) -> Result<(), u64> {
        self.sync(now);
        if self.waiting(now) >= self.capacity() {
            // wake when the oldest waiting character moves to the shift register
            return Err(self.tx_q.iter().map(|e| e.0).filter(|&s| s > now).min().unwrap_or(now + 1));
        }
        let start = now.max(self.tx_free);
        let end = start + self.frame_ns();
        self.tx_free = end;
        self.tx_q.push_back((start, end, b));
        self.thre_ack = false;
        Ok(())
    }
}

pub struct UartState {
    u: RefCell<U>,
    wake: Signal<Rm, ()>,
}

impl core::fmt::Debug for UartState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("UartState").finish_non_exhaustive()
    }
}

impl UartState {
    #[must_use]
    pub fn new() -> Self {
        UartState {
            u: RefCell::new(U {
                ier: 0,
                lcr: 0x03,
                mcr: 0,
                scr: 0,
                fifo: false,
                trig: 1,
                dll: 1, // 115200 baud
                dlm: 0,
                rx: VecDeque::new(),
                lsr_err: 0,
                rx_wire: VecDeque::new(),
                rx_wire_free: 0,
                tx_q: VecDeque::new(),
                tx_free: 0,
                wire_out: Vec::new(),
                thre_ack: false,
                stats: UartStats::default(),
            }),
            wake: Signal::new(),
        }
    }
}

impl Default for UartState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    // ---- registers --------------------------------------------------------------------------------------------

    pub fn uart_reg_read(&self, off: u8) -> u8 {
        let now = now_ns();
        let mut u = self.uart.u.borrow_mut();
        u.sync(now);
        let dlab = u.lcr & LCR_DLAB != 0;
        match off & 7 {
            UART_RBR if dlab => u.dll,
            UART_RBR => u.rx.pop_front().unwrap_or(0),
            UART_IER if dlab => u.dlm,
            UART_IER => u.ier,
            UART_IIR => u.iir(now),
            UART_LCR => u.lcr,
            UART_MCR => u.mcr,
            UART_LSR => {
                let mut v = u.lsr_err | (u8::from(!u.rx.is_empty()) * LSR_DR);
                if u.thre(now) {
                    v |= LSR_THRE;
                    if u.tx_free <= now {
                        v |= LSR_TEMT;
                    }
                }
                if u.lsr_err & (LSR_PE | LSR_FE) != 0 && u.fifo {
                    v |= LSR_FIFO_ERR;
                }
                u.lsr_err = 0; // error bits clear on read
                v
            }
            UART_MSR => 0,
            _ => u.scr,
        }
    }

    pub fn uart_reg_write(&self, off: u8, v: u8) {
        let now = now_ns();
        let mut u = self.uart.u.borrow_mut();
        u.sync(now);
        let dlab = u.lcr & LCR_DLAB != 0;
        match off & 7 {
            UART_THR if dlab => u.dll = v,
            UART_THR => {
                if u.thr_write(now, v).is_err() {
                    u.stats.tx_lost += 1;
                }
            }
            UART_IER if dlab => u.dlm = v,
            UART_IER => u.ier = v & 0x0F,
            UART_FCR => {
                u.fifo = v & 1 != 0;
                u.trig = [1, 4, 8, 14][(v >> 6) as usize & 3];
                if v & 2 != 0 {
                    u.rx.clear();
                    u.rx_wire.retain(|_| false);
                }
                if v & 4 != 0 {
                    u.tx_q.retain(|e| e.0 <= now); // characters already started finish
                    u.tx_free = u.tx_q.back().map_or(now, |e| e.1);
                }
            }
            UART_LCR => u.lcr = v,
            UART_MCR => u.mcr = v & 0x1F,
            UART_SCR => u.scr = v,
            _ => {}
        }
    }

    /// Program baud rate (via the divisor latch) and 8N1, enable and clear the FIFOs.
    pub fn uart_init(&self, baud: u32) {
        let div = (UART_CLK_HZ / (16 * u64::from(baud.max(1)))).clamp(1, 0xFFFF) as u16;
        self.uart_reg_write(UART_LCR, LCR_DLAB);
        self.uart_reg_write(UART_DLL, div as u8);
        self.uart_reg_write(UART_DLM, (div >> 8) as u8);
        self.uart_reg_write(UART_LCR, 0x03);
        self.uart_reg_write(UART_FCR, 0x07);
    }

    /// The baud rate the registers currently give.
    pub fn uart_baud(&self) -> u32 {
        self.uart.u.borrow().baud() as u32
    }

    pub fn uart_stats(&self) -> UartStats {
        let mut u = self.uart.u.borrow_mut();
        u.sync(now_ns());
        u.stats
    }

    // ---- the wire (terminal side) ----------------------------------------------------------------------------------

    /// The terminal sends `data` at 115200 8N1.
    pub fn uart_wire_send(&self, data: &[u8]) {
        self.uart_wire_send_with(data, WireFormat::n81(115_200));
    }

    /// The terminal sends `data` in `fmt`; the characters arrive back to back from now on.
    pub fn uart_wire_send_with(&self, data: &[u8], fmt: WireFormat) {
        let mut u = self.uart.u.borrow_mut();
        let ours_baud = u.baud() as i64;
        let off = (i64::from(fmt.baud) - ours_baud).abs() * 100 > ours_baud * 3;
        let same_format = fmt.data_bits == 5 + (u.lcr & 3) && fmt.parity == (u.lcr & 8 != 0) && fmt.stop_bits == if u.lcr & 4 != 0 { 2 } else { 1 };
        let bad = off || !same_format;
        let mut t = now_ns().max(u.rx_wire_free);
        for &b in data {
            t += fmt.frame_ns();
            u.rx_wire.push_back((t, b, bad));
        }
        u.rx_wire_free = t;
        drop(u);
        self.uart.wake.signal(());
    }

    /// Everything the UART has finished sending so far.
    pub fn uart_wire_take(&self) -> Vec<u8> {
        self.uart_wire_take_timed().into_iter().map(|x| x.1).collect()
    }

    /// The same with the time each character completed.
    pub fn uart_wire_take_timed(&self) -> Vec<(u64, u8)> {
        let mut u = self.uart.u.borrow_mut();
        u.sync(now_ns());
        core::mem::take(&mut u.wire_out)
    }

    pub fn uart_wire_text(&self) -> String {
        String::from_utf8_lossy(&self.uart_wire_take()).into_owned()
    }

    // ---- shell on the UART ---------------------------------------------------------------------------------------------

    pub fn uart_io(&self) -> UartIo<'_> {
        UartIo { ssd: self }
    }

    /// Serve the shell on the UART forever.
    pub async fn uart_shell_task(&self) -> Infallible {
        self.shell_task(self.uart_io()).await
    }

    pub(crate) fn sh_uart(&self, w: &mut impl core::fmt::Write) {
        let s = self.uart_stats();
        let u = self.uart.u.borrow();
        let _ = writeln!(
            w,
            "baud {}  {}{}{}  fifo {}  ier {:02x}  rx fifo {}  tx {} rx {} bytes, overruns {}, framing errors {}, tx lost {}",
            u.baud(),
            5 + (u.lcr & 3),
            if u.lcr & 8 != 0 { 'P' } else { 'N' },
            if u.lcr & 4 != 0 { 2 } else { 1 },
            if u.fifo { "on" } else { "off" },
            u.ier,
            u.rx.len(),
            s.tx_bytes,
            s.rx_bytes,
            s.overruns,
            s.framing_errors,
            s.tx_lost
        );
    }
}

/// The UART as a shell console.
#[derive(Debug)]
pub struct UartIo<'a> {
    ssd: &'a Ssd,
}

impl ShellIo for UartIo<'_> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        let s = self.ssd;
        loop {
            let (n, next) = {
                let mut u = s.uart.u.borrow_mut();
                u.sync(now_ns());
                let n = buf.len().min(u.rx.len());
                for (b, x) in buf.iter_mut().zip(u.rx.drain(..n)) {
                    *b = x;
                }
                (n, u.rx_wire.front().map(|e| e.0))
            };
            if n > 0 {
                return Ok(n);
            }
            match next {
                Some(t) => sleep_until_ns(t).await,
                None => s.uart.wake.wait().await,
            }
        }
    }

    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError> {
        for &b in buf {
            loop {
                let r = self.ssd.uart.u.borrow_mut().thr_write(now_ns(), b);
                match r {
                    Ok(()) => break,
                    Err(t) => sleep_until_ns(t).await,
                }
            }
        }
        Ok(())
    }
}
