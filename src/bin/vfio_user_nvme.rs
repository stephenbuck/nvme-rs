//! The drive as a PCI NVMe device of a QEMU guest, over vfio-user (QEMU 10.1 or later).  Linux only.
//!
//! Run:  cargo run --release --features sim,vfio-user --bin vfio-user-nvme -- --socket /tmp/nvme.sock
//!       qemu-system-x86_64 -enable-kvm -m 2G \
//!         -object memory-backend-memfd,id=mem,size=2G,share=on -machine q35,memory-backend=mem \
//!         -device '{"driver":"vfio-user-pci","socket":{"type":"unix","path":"/tmp/nvme.sock"}}' ...
//!       (in the guest) nvme list
//!
//! Guest memory has to be shared (`memory-backend-memfd,share=on`): the server maps it to move data; memory it cannot map is out
//! of its reach and the commands touching it fail.  The firmware runs on the simulator's clock paced to wall time.  The drive is in
//! RAM; with `--dir DIR` (feature `file-media`) it is kept in `DIR`.  See docs/VFIO_USER.md.

use std::time::Duration;

use nvme_rs::pciem::PciemBridge;
use nvme_rs::vfio_user::VfioUserServer;
use nvme_rs::{sim, Ssd};

fn usage() -> ! {
    eprintln!("usage: vfio-user-nvme [--socket PATH] [--dir DRIVE_DIRECTORY]");
    std::process::exit(2);
}

fn main() {
    let (mut socket, mut dir) = ("/tmp/nvme-rs.sock".to_string(), None::<String>);
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--socket" => socket = args.next().unwrap_or_else(|| usage()),
            "--dir" => dir = args.next(),
            _ => usage(),
        }
    }
    let ssd = match dir {
        None => Ssd::new_ram(),
        #[cfg(feature = "file-media")]
        Some(d) => {
            let f = nvme_rs::file_drive::DriveFiles::in_dir(&d);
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
    let (server, dev) = VfioUserServer::start(&socket).unwrap_or_else(|e| {
        eprintln!("cannot listen on {socket}: {e}");
        std::process::exit(1);
    });
    let stats = dev.stats_handle();
    eprintln!("vfio-user NVMe device on {}  - start QEMU with -device vfio-user-pci (see --help in the source); Ctrl-C stops", server.path().display());
    // a line when something worth knowing changes: a client came or went, or guest memory could not be mapped
    std::thread::spawn(move || {
        let mut last = stats.get();
        loop {
            std::thread::sleep(Duration::from_millis(500));
            let s = stats.get();
            if s.dma_maps != last.dma_maps || s.connections != last.connections || s.unmapped != last.unmapped {
                eprintln!(
                    "clients served {}, guest memory regions mapped {}{}",
                    s.connections,
                    s.dma_maps - s.dma_unmaps.min(s.dma_maps),
                    if s.unmapped > 0 { "; some guest memory is NOT shared: use -object memory-backend-memfd,...,share=on" } else { "" }
                );
            }
            last = s;
        }
    });
    let bridge = PciemBridge::new(&ssd, dev);
    sim::run_realtime(ssd.drive(async {
        let _ = bridge.run().await;
    }));
}
