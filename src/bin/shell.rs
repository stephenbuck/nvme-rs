//! Interactive emulator shell on stdin / stdout.
//!
//! Run:  cargo run --release --features sim --bin shell
//!       cargo run --release --features sim,file-media --bin shell -- --dir my-drive
//!
//! With `--dir DIR` (feature `file-media`) the drive lives in `DIR/flash.img` (the block namespace and the zones), `DIR/kv/` (the key-value store),
//! `DIR/otp.bin` (the fuses) and `DIR/nor.img`: it is created if missing and kept between runs.  Without it the drive is in RAM.
//!
//! On a terminal the line discipline is switched to raw (via `stty`) so the shell does its own echo and editing;
//! it is restored on exit.  Input can also be piped:  `printf 'status\nsmart\n' | cargo run ... --bin shell`.
//! Time is virtual: it advances while the firmware works, not while the shell waits for a key.
//!
//! The firmware services run under the supervisor (`supervisor.rs`, docs/SUPERVISOR.md), as on a board: the NOR persistence and the
//! shell are nodes (`tasks` lists them), and the shell starts once NOR is mounted.  NOR is always attached: with `--dir` it is the
//! drive's `nor.bin`, otherwise a simulated NOR in RAM that lives as long as the process, so SMART counters, the error log, saved
//! features and firmware slots survive a `cut`.  Ctrl-D tears the services down in reverse order (NOR writes its clean-shutdown
//! marker); `cut` drops the power instead (no marker: the next session counts an unsafe shutdown).

use nvme_rs::console::shell::{IoError, ShellIo};
use nvme_rs::nor::{NorError, NorFlash, SimNor};
use nvme_rs::supervisor::*;
use nvme_rs::{sim, Ssd};
use std::io::{IsTerminal, Read, Write};
use std::process::Command;

/// Counts heap allocations for the shell's `heap` command.
#[global_allocator]
static ALLOC: nvme_rs::heapstat::Counting<std::alloc::System> = nvme_rs::heapstat::Counting(std::alloc::System);

struct Stdio;

impl ShellIo for Stdio {
    /// One byte at a time (stdin is buffered underneath): a session that ends on a line (`cut`) must not take the next line's bytes
    /// with it, and with piped input one larger read would.
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, IoError> {
        let n = buf.len().min(1);
        std::io::stdin().read(&mut buf[..n]).map_err(|_| IoError)
    }
    async fn write_all(&mut self, buf: &[u8]) -> Result<(), IoError> {
        let mut o = std::io::stdout();
        o.write_all(buf).and_then(|_| o.flush()).map_err(|_| IoError)
    }
}

/// The NOR the drive keeps its state on: the drive directory's file, or a simulated chip in RAM.
enum Nor {
    Ram(SimNor<4>),
    #[cfg(all(feature = "file-media", feature = "nor-media"))]
    File(nvme_rs::file_nor::FileNor),
}

impl NorFlash for Nor {
    const WRITE_SIZE: usize = 4;
    const ERASE_SIZE: usize = 4096;
    fn capacity(&self) -> usize {
        match self {
            Nor::Ram(f) => f.capacity(),
            #[cfg(all(feature = "file-media", feature = "nor-media"))]
            Nor::File(f) => f.capacity(),
        }
    }
    fn name(&self) -> &'static str {
        match self {
            Nor::Ram(f) => f.name(),
            #[cfg(all(feature = "file-media", feature = "nor-media"))]
            Nor::File(f) => f.name(),
        }
    }
    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), NorError> {
        match self {
            Nor::Ram(f) => f.read(offset, bytes).await,
            #[cfg(all(feature = "file-media", feature = "nor-media"))]
            Nor::File(f) => f.read(offset, bytes).await,
        }
    }
    async fn erase(&mut self, from: u32, to: u32) -> Result<(), NorError> {
        match self {
            Nor::Ram(f) => f.erase(from, to).await,
            #[cfg(all(feature = "file-media", feature = "nor-media"))]
            Nor::File(f) => f.erase(from, to).await,
        }
    }
    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NorError> {
        match self {
            Nor::Ram(f) => f.write(offset, bytes).await,
            #[cfg(all(feature = "file-media", feature = "nor-media"))]
            Nor::File(f) => f.write(offset, bytes).await,
        }
    }
}

const _: () = assert!(<SimNor<4> as NorFlash>::WRITE_SIZE == 4 && <SimNor<4> as NorFlash>::ERASE_SIZE == 4096);
#[cfg(all(feature = "file-media", feature = "nor-media"))]
const _: () = assert!(
    <nvme_rs::file_nor::FileNor as NorFlash>::WRITE_SIZE == 4 && <nvme_rs::file_nor::FileNor as NorFlash>::ERASE_SIZE == 4096
);

supervisor_graph! {
    node NOR = Terminate, task: nor_worker, ack_timeout: 10000,
        resources: [SSD: local shared &'static Ssd, NOR_FLASH: local Option<Nor>];
    node SHELL = Terminate, deps: [NOR ready], task: shell_worker, slot_timeout: 10000,
        resources: [SSD: local shared &'static Ssd, TERM: local Stdio];
}
static NODES: [&TaskNode; 2] = [&NOR, &SHELL];

/// How a session ended.
enum End {
    /// Ctrl-D / EOF: the services were stopped in order.
    Quit,
    /// `cut`: the power went; nothing more was written.
    Cut,
}

/// One power-on of the drive: start the services, wait for the shell to end, stop the services.  The NOR flash is put back in its slot
/// by the NOR worker's stop, for the next session.  `None`: the supervisor could not start (or stop) the services.  Every session runs on the same executor: a stopped node's task stays parked in it
/// (resident), and the next `start` resumes it there.
async fn session(ssd: &'static Ssd) -> Option<End> {
    ssd.drive(async {
        // SAFETY: filled on this thread, which runs the one executor every node runs on (`sim::run`).
        unsafe {
            SSD.provide(ssd);
            TERM.provide(Stdio);
        }
        ssd.attach_supervisor(&NODES);
        let sup = Supervisor::new(&GRAPH);
        if let Err(f) = sup.start(&sim::spawner()).await {
            eprintln!("supervisor: {f:?}");
            return None;
        }
        while !SHELL.has_exited() {
            embassy_time::Timer::after_millis(20).await;
        }
        let cut = ssd.cut_take();
        if cut {
            ssd.nor_power_lost(); // a power loss: no final flush, no clean-shutdown marker
        }
        let r = sup.teardown().await;
        embassy_time::Timer::after_millis(1).await; // the workers finish after their acks and park: let them, so the next session resumes them
        ssd.attach_supervisor(&[]);
        match r {
            Err(f) => {
                eprintln!("supervisor teardown: {f:?}");
                None
            }
            Ok(()) if cut => Some(End::Cut),
            Ok(()) => Some(End::Quit),
        }
    })
    .await
}

fn stty(args: &[&str]) {
    let _ = Command::new("stty").args(args).status();
}

fn main() {
    let tty = std::io::stdin().is_terminal();
    if tty {
        stty(&["-icanon", "-echo"]);
        println!("Emulated SSD shell. 'help' lists commands, Ctrl-D on an empty line exits.");
    }
    let mut dir: Option<String> = None;
    let mut ram = false;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--dir" => dir = args.next(),
            "--ram" => ram = true,
            _ => {
                eprintln!("usage: shell [--dir DRIVE_DIRECTORY | --ram]");
                std::process::exit(2);
            }
        }
    }
    if ram && dir.is_some() {
        eprintln!("--ram keeps the data in memory: it cannot be combined with --dir");
        std::process::exit(2);
    }
    let in_files = dir.is_some();
    #[cfg_attr(not(all(feature = "file-media", feature = "nor-media")), allow(unused_mut))]
    let mut nor = Nor::Ram(SimNor::<4>::new(4 * 1024 * 1024 + 4096 * 8));
    let ssd = match dir {
        None if ram => Ssd::new_ram(),
        None => Ssd::new(),
        #[cfg(feature = "file-media")]
        Some(d) => {
            let f = nvme_rs::file_drive::DriveFiles::in_dir(&d);
            #[cfg(feature = "nor-media")]
            match nvme_rs::file_nor::FileNor::open_or_create(&f.nor) {
                Ok(n) => nor = Nor::File(n),
                Err(e) => {
                    eprintln!("{}: {e}", f.nor.display());
                    std::process::exit(1);
                }
            }
            match sim::run(nvme_rs::file_drive::open_drive(&f, Default::default())) {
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
    // SAFETY: the local slots are used only from this thread, which runs every session's executor.
    unsafe { NOR_FLASH.provide(Some(nor)) };
    // `cut` asks for a power cut: the session ends, the drive is power-cycled (flights in progress are torn) and a new session starts
    let mut ssd = Box::into_raw(Box::new(ssd));
    sim::run(async move {
        loop {
            // SAFETY: `ssd` stays allocated until the `Box::from_raw` below, which runs only after a clean teardown: the services are
            // then stopped (parked, holding no reference: the SSD slot is cleared next) and the supervisor's node list no longer holds it.
            // After a failed start or teardown some service may still hold the reference, so the drive is never freed then.
            let Some(end) = session(unsafe { &*ssd }).await else {
                break; // `ssd` is leaked on purpose: see above
            };
            // SAFETY: this thread runs the one executor every node runs on.
            unsafe { SSD.clear() };
            // SAFETY: the session ended with a clean teardown (see above); nothing refers to the drive any more.
            let owned = unsafe { Box::from_raw(ssd) };
            match end {
                End::Cut if in_files => {
                    // the drive files stay as the power cut left them
                    println!("power cut: the drive files are left as they are; start the shell with the same --dir to recover");
                    break;
                }
                End::Cut => {
                    println!("power cut; power cycling the drive");
                    ssd = Box::into_raw(Box::new(owned.power_cycle()));
                }
                End::Quit => break,
            }
        }
    });
    if tty {
        stty(&["icanon", "echo"]);
    }
    println!();
}
