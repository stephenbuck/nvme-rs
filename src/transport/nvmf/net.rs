//! A real TCP listener for the NVMe/TCP model (`tcp` + `std`): accepts sockets and moves their bytes in and out of
//! [`Ssd::tcp_send`] / [`Ssd::tcp_recv`], so the Linux `nvme-tcp` initiator (or any NVMe/TCP host) can connect.
//!
//! ```text
//! nvme connect -t tcp -a 127.0.0.1 -s 4420 -n nqn.2024-01.org.example:ssd-dma-fw
//! ```
//!
//! One thread, no extra tasks: [`TcpBridge::run`] is a future that polls the listener and every connection with
//! non-blocking sockets, and waits when nothing moved: for the controller's own output and at most `IDLE_US`, and on the
//! simulator's paced clock (`sim::run_realtime`, Linux) for a socket to be ready ([`sim::fd_ready`](crate::sim::fd_ready)).
//! Run it next to the firmware
//! (`select(ssd.firmware(), bridge.run())`) on a clock that follows wall time (the `nvmf-tcp-host` crate does; the crate's own `sim`
//! clock is virtual and races ahead while the loop waits for a socket).
//!
//! One association at a time (the `Ssd` model has one host association; the multi-controller `FabricsPort` is not bridged).
//! There is no discovery controller, so `nvme discover` does not work; connect with `-n` and the subsystem NQN.  No TLS, no digests
//! beyond what the host negotiates.

extern crate std;

use alloc::vec::Vec;
use embassy_time::Timer;
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream, ToSocketAddrs};

use crate::system::Ssd;

/// The longest idle wait.  On the simulator's paced clock (Linux) the sockets and the controller's output end it as soon as there is
/// something to do, so it is only a backstop; elsewhere it is how often an idle bridge looks.
const IDLE_US: u64 = if cfg!(all(feature = "sim", target_os = "linux")) { 2_000 } else { 200 };
const READ_CHUNK: usize = 16 * 1024;

struct Conn {
    sock: TcpStream,
    id: u16,
    /// Bytes the controller produced that the socket has not taken yet.
    out: Vec<u8>,
}

/// Counters of the bridge.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NetStats {
    pub accepted: u64,
    pub bytes_in: u64,
    pub bytes_out: u64,
    pub closed: u64,
}

pub struct TcpBridge<'a> {
    ssd: &'a Ssd,
    listener: TcpListener,
    conns: core::cell::RefCell<Vec<Conn>>,
    stats: core::cell::Cell<NetStats>,
    /// The read buffer, kept: a pass runs thousands of times a second.
    buf: core::cell::RefCell<Vec<u8>>,
}

impl<'a> core::fmt::Debug for TcpBridge<'a> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TcpBridge").finish_non_exhaustive()
    }
}

impl<'a> TcpBridge<'a> {
    /// Listen on `addr` (for example `"0.0.0.0:4420"`, or `"127.0.0.1:0"` for any free port).
    pub fn bind(ssd: &'a Ssd, addr: impl ToSocketAddrs) -> io::Result<Self> {
        let listener = TcpListener::bind(addr)?;
        listener.set_nonblocking(true)?;
        if let Ok(a) = listener.local_addr() {
            ssd.tcp_set_listen(&alloc::format!("{}", a.ip()), &alloc::format!("{}", a.port()));
        }
        Ok(TcpBridge { ssd, listener, conns: core::cell::RefCell::new(Vec::new()), stats: core::cell::Cell::new(NetStats::default()), buf: core::cell::RefCell::new(alloc::vec![0u8; READ_CHUNK]) })
    }

    pub fn local_addr(&self) -> io::Result<std::net::SocketAddr> {
        self.listener.local_addr()
    }

    pub fn stats(&self) -> NetStats {
        self.stats.get()
    }

    fn bump(&self, f: impl FnOnce(&mut NetStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
        self.ssd.tcp_set_net_stats([s.accepted, s.bytes_in, s.bytes_out, s.closed]);
    }

    /// Serve until the future is dropped.
    pub async fn run(&self) -> ! {
        loop {
            if !self.pass().await {
                self.idle().await;
            }
        }
    }

    /// Wait for something to do: the controller's own output (an AER completion), at most [`IDLE_US`], and on the simulator's paced
    /// clock (Linux) a socket that is ready ([`sim::fd_ready`](crate::sim::fd_ready)).
    async fn idle(&self) {
        let out = self.ssd.tcp_output();
        #[cfg(all(feature = "sim", target_os = "linux"))]
        {
            use std::os::fd::AsRawFd;
            let mut fds = alloc::vec![(self.listener.as_raw_fd(), libc::POLLIN)];
            for c in self.conns.borrow().iter() {
                fds.push((c.sock.as_raw_fd(), if c.out.is_empty() { libc::POLLIN } else { libc::POLLIN | libc::POLLOUT }));
            }
            embassy_futures::select::select3(Timer::after_micros(IDLE_US), crate::sim::fd_ready(&fds), out).await;
        }
        #[cfg(not(all(feature = "sim", target_os = "linux")))]
        embassy_futures::select::select(Timer::after_micros(IDLE_US), out).await;
    }

    /// One pass over the listener and the connections; true when any byte moved or a connection came or went.
    pub async fn pass(&self) -> bool {
        let mut moved = false;
        // new connections
        loop {
            match self.listener.accept() {
                Ok((sock, _)) => {
                    if sock.set_nonblocking(true).is_ok() {
                        let _ = sock.set_nodelay(true);
                        let Some(id) = self.ssd.tcp_accept() else {
                            // every connection slot is in use: refuse, as a listener with a full backlog would
                            let _ = sock.shutdown(std::net::Shutdown::Both);
                            continue;
                        };
                        self.conns.borrow_mut().push(Conn { sock, id, out: Vec::new() });
                        self.bump(|s| s.accepted += 1);
                        moved = true;
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }
        // each connection: socket -> controller, controller -> socket
        let n = self.conns.borrow().len();
        let mut dead: Vec<usize> = Vec::new();
        // taken out for the pass (it awaits the controller) and put back after
        let mut buf = core::mem::take(&mut *self.buf.borrow_mut());
        buf.resize(READ_CHUNK, 0);
        for i in 0..n {
            let (id, read) = {
                let mut cs = self.conns.borrow_mut();
                let c = &mut cs[i];
                (c.id, c.sock.read(&mut buf))
            };
            let mut gone = false;
            match read {
                Ok(0) => gone = true,
                Ok(k) => {
                    moved = true;
                    self.bump(|s| s.bytes_in += k as u64);
                    if self.ssd.tcp_send(id, &buf[..k]).await.is_err() {
                        gone = true;
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::Interrupted => {}
                Err(_) => gone = true,
            }
            if let Ok(bytes) = self.ssd.tcp_recv(id).await {
                if !bytes.is_empty() {
                    let out = &mut self.conns.borrow_mut()[i].out;
                    if out.is_empty() {
                        *out = bytes; // the usual case: take the controller's buffer instead of copying it
                    } else {
                        out.extend_from_slice(&bytes);
                    }
                }
            }
            // flush what the socket accepts
            {
                let mut cs = self.conns.borrow_mut();
                let c = &mut cs[i];
                while !c.out.is_empty() {
                    match c.sock.write(&c.out) {
                        Ok(0) => {
                            gone = true;
                            break;
                        }
                        Ok(k) => {
                            moved = true;
                            self.bump(|s| s.bytes_out += k as u64);
                            c.out.drain(..k);
                        }
                        Err(e) if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::Interrupted => break,
                        Err(_) => {
                            gone = true;
                            break;
                        }
                    }
                }
                // the controller closed it (termination request, association ended) and everything it said is sent
                if c.out.is_empty() && self.ssd.tcp_is_closed(id) {
                    gone = true;
                }
            }
            if gone {
                dead.push(i);
            }
        }
        for &i in dead.iter().rev() {
            let c = self.conns.borrow_mut().remove(i);
            let _ = self.ssd.tcp_close(c.id).await; // ends an I/O queue pair or the association, as a closed socket does
            let _ = c.sock.shutdown(std::net::Shutdown::Both);
            self.bump(|s| s.closed += 1);
            moved = true;
        }
        *self.buf.borrow_mut() = buf;
        moved
    }
}
