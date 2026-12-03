//! A real TCP listener for the NVMe/TCP model (`tcp` + `std`): accepts sockets and moves their bytes in and out of
//! [`Ssd::tcp_send`] / [`Ssd::tcp_recv`], so the Linux `nvme-tcp` initiator (or any NVMe/TCP host) can connect.
//!
//! ```text
//! nvme connect -t tcp -a 127.0.0.1 -s 4420 -n nqn.2024-01.org.example:ssd-dma-fw
//! ```
//!
//! One thread, no extra tasks: [`TcpBridge::run`] is a future that polls the listener and every connection with
//! non-blocking sockets, and sleeps a little (`IDLE_US`) when nothing moved.  On the simulator's paced clock (`sim::run_realtime`,
//! Linux) that sleep is a `ppoll` on the sockets, ended the moment one is ready ([`sim::set_idle_wait`](crate::sim::set_idle_wait)).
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

/// Sleep when a pass moved nothing.
const IDLE_US: u64 = 200;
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
        Ok(TcpBridge { ssd, listener, conns: core::cell::RefCell::new(Vec::new()), stats: core::cell::Cell::new(NetStats::default()) })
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
        #[cfg(all(feature = "sim", target_os = "linux"))]
        let wake = SocketWait::install();
        loop {
            let moved = self.pass().await;
            if !moved {
                #[cfg(all(feature = "sim", target_os = "linux"))]
                {
                    // on the simulator's paced clock: the idle sleep ends as soon as a socket has something (`sim::set_idle_wait`)
                    wake.arm(&self.listener, &self.conns.borrow());
                    embassy_futures::select::select(Timer::after_micros(IDLE_US), wake.ready.wait()).await;
                    wake.disarm();
                }
                #[cfg(not(all(feature = "sim", target_os = "linux")))]
                Timer::after_micros(IDLE_US).await;
            }
        }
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
        let mut buf = alloc::vec![0u8; READ_CHUNK];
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
                    self.conns.borrow_mut()[i].out.extend_from_slice(&bytes);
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
        moved
    }
}

/// The bridge's idle wait on the simulator's paced clock (`run_realtime`): while the bridge sleeps, the simulator waits in `ppoll` on the
/// listener and the connections instead of a plain sleep, and the bridge is woken the moment a socket is ready.  Without it a QD1 command
/// waited for a whole idle sleep plus the kernel's timer slack (about 260 us of 430).
#[cfg(all(feature = "sim", target_os = "linux"))]
struct SocketWait {
    fds: alloc::rc::Rc<core::cell::RefCell<Vec<libc::pollfd>>>,
    ready: alloc::rc::Rc<embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::NoopRawMutex, ()>>,
    /// The idle wait this one replaced, put back on drop.
    before: core::cell::Cell<Option<crate::sim::IdleWait>>,
}

#[cfg(all(feature = "sim", target_os = "linux"))]
impl SocketWait {
    fn install() -> Self {
        let fds = alloc::rc::Rc::new(core::cell::RefCell::new(Vec::new()));
        let ready = alloc::rc::Rc::new(embassy_sync::signal::Signal::new());
        let (f, r) = (fds.clone(), ready.clone());
        let before = crate::sim::set_idle_wait(Some(alloc::boxed::Box::new(move |us: u64| {
            let mut f: core::cell::RefMut<'_, Vec<libc::pollfd>> = f.borrow_mut();
            if f.is_empty() {
                std::thread::sleep(std::time::Duration::from_micros(us)); // the bridge is busy, not waiting: a plain sleep
                return false;
            }
            let ts = libc::timespec { tv_sec: 0, tv_nsec: libc::c_long::try_from(us.min(999_999) * 1000).unwrap_or(0) };
            // SAFETY: `f` is a live, exclusively borrowed array of `f.len()` pollfds; the timeout is a valid timespec; no signal mask.
            let n = unsafe { libc::ppoll(f.as_mut_ptr(), f.len() as libc::nfds_t, &ts, core::ptr::null()) };
            if n > 0 {
                r.signal(());
                return true;
            }
            false
        })));
        SocketWait { fds, ready, before: core::cell::Cell::new(before) }
    }

    /// Wait on the listener and every connection (and for room to write, where output is waiting).
    fn arm(&self, listener: &TcpListener, conns: &[Conn]) {
        use std::os::fd::AsRawFd;
        let mut f = self.fds.borrow_mut();
        f.clear();
        f.push(libc::pollfd { fd: listener.as_raw_fd(), events: libc::POLLIN, revents: 0 });
        for c in conns {
            let events = if c.out.is_empty() { libc::POLLIN } else { libc::POLLIN | libc::POLLOUT };
            f.push(libc::pollfd { fd: c.sock.as_raw_fd(), events, revents: 0 });
        }
        self.ready.reset();
    }

    /// Back to plain sleeps: the bridge is running a pass.
    fn disarm(&self) {
        self.fds.borrow_mut().clear();
    }
}

#[cfg(all(feature = "sim", target_os = "linux"))]
impl Drop for SocketWait {
    fn drop(&mut self) {
        crate::sim::set_idle_wait(self.before.take());
    }
}
