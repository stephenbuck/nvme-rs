//! A standalone NVMe/TCP target with a telnet console, for a real initiator on this machine or network.
//!
//! Run:  cargo run --release --features sim,tcp,telnet --bin nvmf-server -- --listen 127.0.0.1:4420 --telnet 127.0.0.1:2323
//!       nvme connect -t tcp -a 127.0.0.1 -s 4420 -n nqn.2024-01.org.example:ssd-dma-fw    (see `just fabrics`)
//!       telnet 127.0.0.1 2323                                                              (the shell: `fabrics`, `tcp conns`, ...)
//!
//! The firmware runs on the simulator's clock paced to wall time (`sim::run_realtime`).  The drive is in RAM; with `--dir DIR`
//! (feature `file-media`) it is kept in `DIR`.  The telnet console has NO authentication or encryption: bind it to loopback unless
//! the network is trusted.

use embassy_futures::select::select;
use embassy_time::Timer;
use ssd_dma_fw_embassy::console::shell::IoError;
use ssd_dma_fw_embassy::telnet::TelnetStream;
use ssd_dma_fw_embassy::transport::nvmf::net::TcpBridge;
use ssd_dma_fw_embassy::{sim, Ssd};
use std::io::{ErrorKind, Read, Write};
use std::net::{TcpListener, TcpStream};

/// A telnet listener on non-blocking sockets: waiting sleeps on the firmware's timer so the rest keeps running.
struct StdTelnet {
    listener: TcpListener,
    sock: Option<TcpStream>,
}

impl TelnetStream for StdTelnet {
    async fn accept(&mut self) -> Result<(), IoError> {
        loop {
            match self.listener.accept() {
                Ok((s, _)) => {
                    s.set_nonblocking(true).map_err(|_| IoError)?;
                    let _ = s.set_nodelay(true);
                    self.sock = Some(s);
                    return Ok(());
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => Timer::after_millis(5).await,
                Err(_) => return Err(IoError),
            }
        }
    }
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        loop {
            let Some(s) = self.sock.as_mut() else { return Ok(0) };
            match s.read(buf) {
                Ok(n) => return Ok(n),
                Err(e) if e.kind() == ErrorKind::WouldBlock => Timer::after_millis(2).await,
                Err(_) => return Err(IoError),
            }
        }
    }
    async fn write_all(&mut self, mut buf: &[u8]) -> Result<(), IoError> {
        while !buf.is_empty() {
            let Some(s) = self.sock.as_mut() else { return Err(IoError) };
            match s.write(buf) {
                Ok(0) => return Err(IoError),
                Ok(n) => buf = &buf[n..],
                Err(e) if e.kind() == ErrorKind::WouldBlock => Timer::after_millis(1).await,
                Err(_) => return Err(IoError),
            }
        }
        Ok(())
    }
    async fn close(&mut self) {
        if let Some(s) = self.sock.take() {
            let _ = s.shutdown(std::net::Shutdown::Both);
        }
    }
}

fn usage() -> ! {
    eprintln!("usage: nvmf-server [--listen ADDR:PORT] [--telnet ADDR:PORT] [--dir DRIVE_DIRECTORY]");
    std::process::exit(2);
}

fn main() {
    let (mut listen, mut telnet, mut dir) = ("127.0.0.1:4420".to_string(), "127.0.0.1:2323".to_string(), None::<String>);
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--listen" => listen = args.next().unwrap_or_else(|| usage()),
            "--telnet" => telnet = args.next().unwrap_or_else(|| usage()),
            "--dir" => dir = args.next(),
            _ => usage(),
        }
    }
    let ssd = match dir {
        None => Ssd::new_ram(),
        #[cfg(feature = "file-media")]
        Some(d) => {
            let f = ssd_dma_fw_embassy::file_drive::DriveFiles::in_dir(&d);
            match sim::run(ssd_dma_fw_embassy::file_drive::open_drive(&f, Default::default())) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("cannot open the drive: {e}");
                    std::process::exit(1);
                }
            }
        }
        #[cfg(not(feature = "file-media"))]
        Some(_) => {
            eprintln!("--dir needs the file-media feature");
            std::process::exit(2);
        }
    };
    let bridge = TcpBridge::bind(&ssd, listen.as_str()).unwrap_or_else(|e| {
        eprintln!("cannot listen on {listen}: {e}");
        std::process::exit(1);
    });
    let tl = TcpListener::bind(telnet.as_str()).unwrap_or_else(|e| {
        eprintln!("cannot listen on {telnet}: {e}");
        std::process::exit(1);
    });
    tl.set_nonblocking(true).unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(1);
    });
    eprintln!("NVMe/TCP on {}  console (telnet) on {}  - Ctrl-C stops", bridge.local_addr().map(|a| a.to_string()).unwrap_or(listen), telnet);
    eprintln!("key-value namespace (NSID 4): {}", ssd_dma_fw_embassy::kv::KV_BACKEND);
    let mut stream = StdTelnet { listener: tl, sock: None };
    sim::run_realtime(ssd.drive(async {
        select(bridge.run(), ssd.telnet_shell_task(&mut stream)).await;
    }));
}
