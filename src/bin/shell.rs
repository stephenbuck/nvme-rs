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
        run_supervised(&ssd);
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

/// `--supervised`: the shell runs as a service of the supervisor, next to the status LED (a recording pin) and, with `nor-media`, the NOR service
/// on a simulated flash.  `tasks` lists them, `Ssd::supervisor_status` reports them; the session ends when the shell service returns (Ctrl-D),
/// and the supervisor then stops the rest in reverse order.  `cut` (power cut) is not available in this mode.
fn run_supervised(ssd: &Ssd) {
    use embassy_time::Timer;
    use ssd_dma_fw_embassy::supervisor::NodeState;
    let mut services = vec![ssd.service_status_led(ssd_dma_fw_embassy::led::RecordingPin::new(), false)];
    #[cfg(feature = "nor-media")]
    {
        services.push(ssd.service_nor(ssd_dma_fw_embassy::nor::SimNor::<4>::new(4 * 1024 * 1024 + 4096 * 8)));
        services.push(ssd.service_shell(Stdio, &["nor"]));
    }
    #[cfg(not(feature = "nor-media"))]
    services.push(ssd.service_shell(Stdio, &[]));
    let r = sim::run(ssd.drive_supervised(services, async {
        loop {
            Timer::after_millis(20).await;
            let up = ssd.supervisor_status().iter().any(|n| n.name == "shell" && matches!(n.state, NodeState::Starting | NodeState::Running));
            if !up {
                break;
            }
        }
    }));
    if let Err(e) = r {
        eprintln!("supervisor: {e:?}");
    }
}
