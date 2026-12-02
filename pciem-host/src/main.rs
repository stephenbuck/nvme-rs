//! Run the SSD firmware model as a PCIe NVMe function through PCIem.
//!
//! Usage:  sudo ./pciem-host [--dev /dev/pciem] [--vectors N]
//!
//! UNVERIFIED: written against PCIem's API reference without the kernel module available; see docs/PCIEM.md for the
//! guessed ioctl details (override with PCIEM_IOCTL_MAGIC / PCIEM_RESPONSE_NR).  Not built here.
//!
//! The firmware tasks and the PCIem bridge run together on one thread.  `block_on` polls in a loop (the bridge has no
//! wake-up from the kernel event ring, so it polls at 10 us .. 200 us); expect a busy core.  A production build would wait
//! on the PCIem eventfd instead.

use embassy_futures::{block_on, select::select};
use ssd_dma_fw_embassy::pciem::{LinuxPciem, PciemBridge};
use ssd_dma_fw_embassy::Ssd;

fn main() {
    let mut dev_path = String::from("/dev/pciem");
    let mut vectors: u16 = 8;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--dev" => dev_path = args.next().expect("--dev needs a path"),
            "--vectors" => vectors = args.next().and_then(|v| v.parse().ok()).expect("--vectors needs a number"),
            "-h" | "--help" => {
                println!("pciem-host [--dev /dev/pciem] [--vectors N]");
                return;
            }
            other => panic!("unknown argument {other}"),
        }
    }
    let ssd = Ssd::new();
    let id = ssd.pcie_cfg_read(0x00);
    let sub = ssd.pcie_cfg_read(0x2C);
    let dev = LinuxPciem::open(&dev_path, id as u16, (id >> 16) as u16, (sub as u16, (sub >> 16) as u16), vectors).unwrap_or_else(|e| {
        eprintln!("cannot set up {dev_path}: {e} (is the pciem module loaded? run scripts/pciem_launch.sh)");
        std::process::exit(1);
    });
    eprintln!("pciem-host: function created, serving (Ctrl-C to stop)");
    let bridge = PciemBridge::new(&ssd, dev);
    block_on(async {
        select(ssd.firmware(), bridge.run()).await;
    });
}
