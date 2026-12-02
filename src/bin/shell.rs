//! Interactive emulator shell on stdin / stdout.
//!
//! Run:  cargo run --release --features sim --bin shell
//!       cargo run --release --features sim,file-media --bin shell -- --dir my-drive
//!
//! With `--dir DIR` (feature `file-media`) the drive lives in `DIR/flash.img` (the block namespace, the KV store and the zones) and `DIR/otp.bin` (the
//! fuses): it is created if missing and kept between runs.  Without it the drive is in RAM.
//!
//! On a terminal the line discipline is switched to raw (via `stty`) so the shell does its own echo and editing;
//! it is restored on exit.  Input can also be piped:  `printf 'status\nsmart\n' | cargo run ... --bin shell`.
//! Time is virtual: it advances while the firmware works, not while the shell waits for a key.

use ssd_dma_fw_embassy::console::shell::{IoError, ShellIo};
use ssd_dma_fw_embassy::{sim, Ssd};
use std::io::{IsTerminal, Read, Write};
use std::process::Command;

/// Counts heap allocations for the shell's `heap` command.
#[global_allocator]
static ALLOC: ssd_dma_fw_embassy::heapstat::Counting<std::alloc::System> = ssd_dma_fw_embassy::heapstat::Counting(std::alloc::System);

struct Stdio;

impl ShellIo for Stdio {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        std::io::stdin().read(buf).map_err(|_| IoError)
    }
    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError> {
        let mut o = std::io::stdout();
        o.write_all(buf).and_then(|_| o.flush()).map_err(|_| IoError)
    }
}

/// [`Stdio`] whose input comes from a reader thread, so a read waits on a (paced) timer instead of blocking the executor thread:
/// the other supervised services keep running between keystrokes.
#[cfg(feature = "supervisor")]
struct ThreadedStdio {
    rx: std::sync::mpsc::Receiver<Vec<u8>>,
    pending: Vec<u8>,
}

#[cfg(feature = "supervisor")]
impl ThreadedStdio {
    fn new() -> Self {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut buf = [0u8; 256];
            loop {
                match std::io::stdin().read(&mut buf) {
                    Ok(0) | Err(_) => break, // EOF: dropping `tx` ends the session
                    Ok(n) => {
                        if tx.send(buf[..n].to_vec()).is_err() {
                            break;
                        }
                    }
                }
            }
        });
        ThreadedStdio { rx, pending: Vec::new() }
    }
}

#[cfg(feature = "supervisor")]
impl ShellIo for ThreadedStdio {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        use std::sync::mpsc::TryRecvError;
        while self.pending.is_empty() {
            match self.rx.try_recv() {
                Ok(v) => self.pending = v,
                Err(TryRecvError::Empty) => embassy_time::Timer::after_millis(10).await,
                Err(TryRecvError::Disconnected) => return Ok(0),
            }
        }
        let n = buf.len().min(self.pending.len());
        buf[..n].copy_from_slice(&self.pending[..n]);
        self.pending.drain(..n);
        Ok(n)
    }
    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError> {
        Stdio.write_all(buf).await
    }
}

fn stty(args: &[&str]) {
    let _ = Command::new("stty").args(args).status();
}

/// Did the session end because of a requested power cut (`cut`)?
fn cut_requested(ssd: &Ssd) -> bool {
    ssd.cut_take()
}

fn main() {
    let tty = std::io::stdin().is_terminal();
    if tty {
        stty(&["-icanon", "-echo"]);
        println!("Emulated SSD shell. 'help' lists commands, Ctrl-D on an empty line exits.");
    }
    let mut dir: Option<String> = None;
    let mut supervised = false;
    let mut ram = false;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--dir" => dir = args.next(),
            "--supervised" => supervised = true,
            "--ram" => ram = true,
            _ => {
                eprintln!("usage: shell [--dir DRIVE_DIRECTORY | --ram] [--supervised]");
                std::process::exit(2);
            }
        }
    }
    if ram && dir.is_some() {
        eprintln!("--ram keeps the data in memory: it cannot be combined with --dir");
        std::process::exit(2);
    }
    if supervised && dir.is_some() {
        eprintln!("--supervised runs on a RAM drive: it cannot be combined with --dir");
        std::process::exit(2);
    }
    #[cfg(feature = "file-media")]
    let mut files = None;
    let ssd = match dir {
        None if ram => Ssd::new_ram(),
        None => Ssd::new(),
        #[cfg(feature = "file-media")]
        Some(d) => {
            let f = ssd_dma_fw_embassy::file_drive::DriveFiles::in_dir(&d);
            let r = sim::run(ssd_dma_fw_embassy::file_drive::open_drive(&f, Default::default()));
            files = Some(f);
            match r {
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
    #[cfg(all(feature = "file-media", feature = "nor-media"))]
    if let Some(files) = &files {
        let r = sim::run(ssd_dma_fw_embassy::file_drive::drive_files(&ssd, files, async {
            let _ = ssd.shell_run(&mut Stdio).await;
            if cut_requested(&ssd) {
                // a requested power cut: no shutdown notification, so the next start counts an unsafe shutdown
                println!("power cut: the drive files are left as they are; start the shell with the same --dir to recover");
            } else {
                let _ = ssd.nor_clean_shutdown().await; // the next start is not an unsafe shutdown
            }
        }));
        if let Err(e) = r {
            eprintln!("{e}");
        }
        if tty {
            stty(&["icanon", "echo"]);
        }
        println!();
        return;
    }
    if supervised {
        #[cfg(feature = "supervisor")]
        supervised::run(ssd);
        #[cfg(not(feature = "supervisor"))]
        eprintln!("--supervised needs the `supervisor` feature");
        if tty {
            stty(&["icanon", "echo"]);
        }
        println!();
        return;
    }
    // `cut` asks for a power cut: the session ends, the drive is power-cycled (flights in progress are torn, the write cache is lost) and a new session starts
    let mut ssd = ssd;
    loop {
        sim::run(ssd.drive(async {
            let _ = ssd.shell_run(&mut Stdio).await;
        }));
        if !cut_requested(&ssd) {
            break;
        }
        println!("power cut; power cycling the drive");
        ssd = ssd.power_cycle();
    }
    if tty {
        stty(&["icanon", "echo"]);
    }
    println!();
}

/// `--supervised`: the shell runs as a service of `embassy-supervisor`, next to the status LED (a recording pin) and, with `nor-media`,
/// the NOR service on a simulated flash.  `tasks` lists them; the session ends when the shell worker returns (Ctrl-D), and the
/// supervisor then tears the rest down in reverse dependency order (NOR writes its clean-shutdown marker).  `cut` (power cut) is
/// not available in this mode.
#[cfg(feature = "supervisor")]
mod supervised {
    use ssd_dma_fw_embassy::led::RecordingPin;
    use ssd_dma_fw_embassy::supervisor::*;
    use ssd_dma_fw_embassy::Ssd;

    use super::ThreadedStdio;

    #[cfg(feature = "nor-media")]
    use ssd_dma_fw_embassy::nor::SimNor;

    #[cfg(feature = "nor-media")]
    supervisor_graph! {
        node STATUS_LED = Terminate, task: status_led_worker(false),
            resources: [SSD: local shared &'static Ssd, STATUS_PIN: local RecordingPin];
        node NOR = Terminate, task: nor_worker, ack_timeout: 10000,
            resources: [SSD: local shared &'static Ssd, NOR_FLASH: local Option<SimNor<4>>];
        node SHELL = Terminate, deps: [NOR ready], task: shell_worker, slot_timeout: 10000,
            resources: [SSD: local shared &'static Ssd, TERM: local ThreadedStdio];
    }
    #[cfg(feature = "nor-media")]
    static NODES: [&TaskNode; 3] = [&STATUS_LED, &NOR, &SHELL];

    #[cfg(not(feature = "nor-media"))]
    supervisor_graph! {
        node STATUS_LED = Terminate, task: status_led_worker(false),
            resources: [SSD: local shared &'static Ssd, STATUS_PIN: local RecordingPin];
        node SHELL = Terminate, task: shell_worker,
            resources: [SSD: local shared &'static Ssd, TERM: local ThreadedStdio];
    }
    #[cfg(not(feature = "nor-media"))]
    static NODES: [&TaskNode; 2] = [&STATUS_LED, &SHELL];

    pub fn run(ssd: Ssd) {
        use embassy_time::Timer;
        use ssd_dma_fw_embassy::sim;
        let ssd: &'static Ssd = Box::leak(Box::new(ssd));
        sim::run_realtime(ssd.drive(async {
            // SAFETY: filled on this thread, which runs the one executor every node runs on (`sim::run`).
            unsafe {
                SSD.provide(ssd);
                STATUS_PIN.provide(RecordingPin::new());
                TERM.provide(ThreadedStdio::new());
                #[cfg(feature = "nor-media")]
                NOR_FLASH.provide(Some(SimNor::<4>::new(4 * 1024 * 1024 + 4096 * 8)));
            }
            ssd.attach_supervisor(&NODES);
            let sup = Supervisor::new(&GRAPH);
            if let Err(f) = sup.start(&sim::spawner()).await {
                eprintln!("supervisor: {f:?}");
                return;
            }
            while !SHELL.has_exited() {
                Timer::after_millis(20).await;
            }
            if let Err(f) = sup.teardown().await {
                eprintln!("supervisor teardown: {f:?}");
            }
        }));
    }
}
