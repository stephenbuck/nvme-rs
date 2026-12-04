//! USB CDC-ACM console: the shell over a packet pipe.
//!
//! The library does not depend on a USB stack.  [`UsbSerial`] is the small interface it needs from one (a packet-oriented bulk
//! pipe pair plus "is the host there"), [`UsbConsole`] turns it into a [`ShellIo`], and `Ssd::usb_shell_task` serves one shell session per
//! connection.  The board adapts its `embassy-usb` CDC-ACM class to `UsbSerial` in a few lines (`boards/template/src/main.rs`).
//! [`SimUsb`] (feature `host`) is a simulated host-side pipe for the tests.
//!
//! USB specifics handled here, because a byte stream over bulk endpoints is not quite a byte stream:
//! * **Packet size.**  Reads return one packet of at most `max_packet` bytes; the console keeps the part the shell did not take yet.
//!   Writes are cut into packets of at most `max_packet`.
//! * **Zero-length packets.**  A zero-length packet from the host is not end of stream and is skipped.  When a write ends exactly on a packet
//!   boundary the console sends a zero-length packet, so a host that waits for a short packet to complete its read does not stall.
//! * **Disconnect.**  A `read_packet` / `write_packet` error ends the session (the shell returns); the task then waits for the next connection
//!   and starts a new session with a fresh banner.

use core::cell::Cell;
use core::convert::Infallible;

use crate::shell::{IoError, ShellIo};
use crate::system::Ssd;

/// A CDC-ACM data pipe as the console needs it.  Same shape as `embassy_usb::class::cdc_acm::CdcAcmClass` (`wait_connection`,
/// `read_packet`, `write_packet`, `max_packet_size`).
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait UsbSerial {
    /// Bulk endpoint size: 64 at full speed, 512 at high speed.
    fn max_packet(&self) -> usize;
    /// Wait until the host has configured the device (and, if the adapter wants it, opened the terminal: DTR).
    async fn wait_connection(&mut self);
    /// Receive one packet (up to `max_packet` bytes, possibly zero length).  `Err` means the host went away.
    async fn read_packet(&mut self, buf: &mut [u8]) -> Result<usize, IoError>;
    /// Send one packet of at most `max_packet` bytes.  `Err` means the host went away.
    async fn write_packet(&mut self, data: &[u8]) -> Result<(), IoError>;
}

/// embassy-usb's CDC-ACM class is the console's pipe as it is (feature `embassy-usb`): `ssd.usb_shell_task::<_, 64>(&mut class)`.
#[cfg(feature = "embassy-usb")]
impl<'d, D: embassy_usb::driver::Driver<'d>> UsbSerial for embassy_usb::class::cdc_acm::CdcAcmClass<'d, D> {
    fn max_packet(&self) -> usize {
        self.max_packet_size() as usize
    }
    async fn wait_connection(&mut self) {
        embassy_usb::class::cdc_acm::CdcAcmClass::wait_connection(self).await;
    }
    async fn read_packet(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        embassy_usb::class::cdc_acm::CdcAcmClass::read_packet(self, buf).await.map_err(|_| IoError)
    }
    async fn write_packet(&mut self, data: &[u8]) -> Result<(), IoError> {
        embassy_usb::class::cdc_acm::CdcAcmClass::write_packet(self, data).await.map_err(|_| IoError)
    }
}

/// Counters, shown by the shell's `usb` command.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct UsbStats {
    pub sessions: u32,
    pub rx_bytes: u64,
    pub tx_bytes: u64,
    pub rx_packets: u64,
    pub tx_packets: u64,
    /// Zero-length packets sent to close a transfer that ended on a packet boundary.
    pub zlps_sent: u64,
    /// Zero-length packets received (ignored).
    pub zlps_received: u64,
    /// Sessions that ended with a transport error (the host went away).
    pub disconnects: u32,
}

#[derive(Debug)]
pub struct UsbState {
    s: Cell<UsbStats>,
    connected: Cell<bool>,
}

impl UsbState {
    #[must_use]
    pub fn new() -> Self {
        UsbState { s: Cell::new(UsbStats::default()), connected: Cell::new(false) }
    }
    fn update(&self, f: impl FnOnce(&mut UsbStats)) {
        let mut s = self.s.get();
        f(&mut s);
        self.s.set(s);
    }
}

impl Default for UsbState {
    fn default() -> Self {
        Self::new()
    }
}

/// The console over a [`UsbSerial`].  `MAXP` is the buffer for one received packet and must be at least the pipe's `max_packet`
/// (64 for full speed, 512 for high speed).
#[derive(Debug)]
pub struct UsbConsole<'a, T: UsbSerial, const MAXP: usize = 64> {
    ssd: &'a Ssd,
    dev: &'a mut T,
    rx: [u8; MAXP],
    rx_pos: usize,
    rx_len: usize,
}

impl<'a, T: UsbSerial, const MAXP: usize> UsbConsole<'a, T, MAXP> {
    pub fn new(ssd: &'a Ssd, dev: &'a mut T) -> Self {
        assert!(dev.max_packet() <= MAXP, "UsbConsole: MAXP is smaller than the endpoint's packet size");
        UsbConsole { ssd, dev, rx: [0; MAXP], rx_pos: 0, rx_len: 0 }
    }
}

impl<T: UsbSerial, const MAXP: usize> ShellIo for UsbConsole<'_, T, MAXP> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        loop {
            if self.rx_pos < self.rx_len {
                let n = buf.len().min(self.rx_len - self.rx_pos);
                buf[..n].copy_from_slice(&self.rx[self.rx_pos..self.rx_pos + n]);
                self.rx_pos += n;
                return Ok(n);
            }
            let n = self.dev.read_packet(&mut self.rx).await?;
            if n == 0 {
                self.ssd.usb.update(|s| s.zlps_received += 1);
                continue; // a zero-length packet ends a transfer, not the stream
            }
            self.ssd.usb.update(|s| {
                s.rx_bytes += n as u64;
                s.rx_packets += 1;
            });
            self.rx_pos = 0;
            self.rx_len = n;
        }
    }

    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError> {
        let maxp = self.dev.max_packet();
        for chunk in buf.chunks(maxp) {
            self.dev.write_packet(chunk).await?;
            self.ssd.usb.update(|s| {
                s.tx_bytes += chunk.len() as u64;
                s.tx_packets += 1;
            });
        }
        if !buf.is_empty() && buf.len().is_multiple_of(maxp) {
            self.dev.write_packet(&[]).await?;
            self.ssd.usb.update(|s| {
                s.tx_packets += 1;
                s.zlps_sent += 1;
            });
        }
        Ok(())
    }
}

impl Ssd {
    pub fn usb_stats(&self) -> UsbStats {
        self.usb.s.get()
    }

    /// Serve the shell on `dev`: wait for a connection, run a session, repeat.  An infinite task body.
    pub async fn usb_shell_task<T: UsbSerial, const MAXP: usize>(&self, dev: &mut T) -> Infallible {
        loop {
            dev.wait_connection().await;
            self.usb.connected.set(true);
            self.usb.update(|s| s.sessions += 1);
            let r = {
                let mut io = UsbConsole::<T, MAXP>::new(self, dev);
                self.shell_run(&mut io).await
            };
            self.usb.connected.set(false);
            if r.is_err() {
                self.usb.update(|s| s.disconnects += 1);
            }
            // a clean end (Ctrl-D) leaves the host connected: wait a moment before offering a new session
            crate::time::sleep_ns(10_000_000).await;
        }
    }

    pub(crate) fn sh_usb(&self, w: &mut impl core::fmt::Write) {
        let s = self.usb_stats();
        let _ = writeln!(
            w,
            "{}  sessions {}  disconnects {}  rx {} bytes / {} packets ({} zero-length)  tx {} bytes / {} packets ({} zero-length)",
            if self.usb.connected.get() { "connected" } else { "not connected" },
            s.sessions,
            s.disconnects,
            s.rx_bytes,
            s.rx_packets,
            s.zlps_received,
            s.tx_bytes,
            s.tx_packets,
            s.zlps_sent
        );
    }
}

// ---- simulated host side ---------------------------------------------------------------------------------------

#[cfg(feature = "host")]
mod sim {
    use super::*;
    use alloc::collections::VecDeque;
    use alloc::vec::Vec;
    use alloc::rc::Rc;
    use core::cell::RefCell;
    use embassy_sync::signal::Signal;

    use crate::fw::Rm;

    struct Inner {
        maxp: usize,
        connected: bool,
        to_dev: VecDeque<Vec<u8>>,
        from_dev: Vec<Vec<u8>>,
    }

    /// A simulated USB host and CDC-ACM pipe in one: [`SimUsb`] is the device side handed to the firmware, the host side is its methods.
    /// Cloning shares the pipe.
    #[derive(Clone)]
    pub struct SimUsb {
        inner: Rc<RefCell<Inner>>,
        wake: Rc<Signal<Rm, ()>>,
    }

impl core::fmt::Debug for SimUsb {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SimUsb").finish_non_exhaustive()
    }
}

    impl SimUsb {
        #[must_use]
        pub fn new(max_packet: usize) -> Self {
            SimUsb { inner: Rc::new(RefCell::new(Inner { maxp: max_packet, connected: false, to_dev: VecDeque::new(), from_dev: Vec::new() })), wake: Rc::new(Signal::new()) }
        }
        /// The host enumerates and configures the device.
        pub fn connect(&self) {
            self.inner.borrow_mut().connected = true;
            self.wake.signal(());
        }
        /// The host unplugs: pending data in both directions is dropped, blocked calls fail.
        pub fn disconnect(&self) {
            let mut i = self.inner.borrow_mut();
            i.connected = false;
            i.to_dev.clear();
            drop(i);
            self.wake.signal(());
        }
        #[must_use]
        pub fn is_connected(&self) -> bool {
            self.inner.borrow().connected
        }
        /// The host writes bytes: cut into packets of the endpoint size.
        pub fn host_send(&self, data: &[u8]) {
            let mut i = self.inner.borrow_mut();
            let maxp = i.maxp;
            for c in data.chunks(maxp) {
                i.to_dev.push_back(c.to_vec());
            }
            drop(i);
            self.wake.signal(());
        }
        /// The host sends one packet as given (including a zero-length one).
        pub fn host_send_packet(&self, p: &[u8]) {
            assert!(p.len() <= self.inner.borrow().maxp);
            self.inner.borrow_mut().to_dev.push_back(p.to_vec());
            self.wake.signal(());
        }
        /// Everything the device sent since the last call, packet by packet.
        pub fn host_take_packets(&self) -> Vec<Vec<u8>> {
            core::mem::take(&mut self.inner.borrow_mut().from_dev)
        }
        /// The same, as one string (zero-length packets contribute nothing).
        pub fn host_take_text(&self) -> alloc::string::String {
            let b: Vec<u8> = self.host_take_packets().concat();
            alloc::string::String::from_utf8_lossy(&b).into_owned()
        }
    }

    impl UsbSerial for SimUsb {
        fn max_packet(&self) -> usize {
            self.inner.borrow().maxp
        }
        async fn wait_connection(&mut self) {
            loop {
                if self.inner.borrow().connected {
                    return;
                }
                self.wake.wait().await;
            }
        }
        async fn read_packet(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
            loop {
                {
                    let mut i = self.inner.borrow_mut();
                    if !i.connected {
                        return Err(IoError);
                    }
                    if let Some(p) = i.to_dev.pop_front() {
                        assert!(buf.len() >= p.len(), "SimUsb: receive buffer smaller than the packet");
                        buf[..p.len()].copy_from_slice(&p);
                        return Ok(p.len());
                    }
                }
                self.wake.wait().await;
            }
        }
        async fn write_packet(&mut self, data: &[u8]) -> Result<(), IoError> {
            let mut i = self.inner.borrow_mut();
            if !i.connected {
                return Err(IoError);
            }
            assert!(data.len() <= i.maxp, "SimUsb: packet larger than the endpoint");
            i.from_dev.push(data.to_vec());
            Ok(())
        }
    }
}

#[cfg(feature = "host")]
pub use sim::SimUsb;
