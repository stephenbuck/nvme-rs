//! Which board the firmware is built for (docs/BOARDS.md).
//!
//! A board crate enables exactly one `target-*` feature of this crate; the core never names a chip or a register.  This module is the one place that
//! knows the list: it checks that at most one target is chosen, and describes the choice as plain constants the shell, the logs and the tests can print.
//! Everything else (media driver, console transport, host link, clock) is wired by the board crate through the traits the library already has
//! (`Media` / `NandDriver` / `BlockingNor`, `UsbSerial` / `ShellIo`, `PciemDevice`, embedded-hal `OutputPin` for LEDs, `dma_hw::DmaCopy`), so a new board adds a crate and a feature here, not a branch in the core.

#[cfg(any(
    all(feature = "target-sim", feature = "target-pciem-linux"),
    all(feature = "target-sim", feature = "target-rp2040"),
    all(feature = "target-sim", feature = "target-rp2350"),
    all(feature = "target-pciem-linux", feature = "target-rp2040"),
    all(feature = "target-pciem-linux", feature = "target-rp2350"),
    all(feature = "target-rp2040", feature = "target-rp2350"),
))]
compile_error!("choose at most one `target-*` feature (docs/BOARDS.md)");

/// The supported build targets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// No `target-*` feature: a library build (the test suite, a custom board crate).
    Library,
    /// In-process simulator, virtual time.
    Sim,
    /// PCIe NVMe function on a Linux host through PCIem, wall-clock time.
    PciemLinux,
    /// Raspberry Pi Pico (RP2040).
    Rp2040,
    /// Raspberry Pi Pico 2 (RP2350).
    Rp2350,
}

/// Where the drive's data lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MediaKind {
    /// RAM model (simulated NAND).
    Ram,
    /// The board's own NOR flash through `NorNand`.
    Nor,
}

/// How a host reaches the drive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HostLink {
    /// Only the in-process host API / shell.
    InProcess,
    /// A PCIe function (PCIem).
    Pcie,
    /// A serial console only: no NVMe host interface (the chip has no PCIe).
    ConsoleOnly,
}

/// Static facts about a target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Platform {
    pub target: Target,
    pub name: &'static str,
    /// The board in a few words: what it is, its RAM and flash (the shell's `board`).
    pub description: &'static str,
    pub media: MediaKind,
    pub host_link: HostLink,
    /// `true` when time is virtual (the simulator) rather than a hardware or OS clock.
    pub virtual_time: bool,
}

impl Platform {
    const fn new(target: Target, name: &'static str, description: &'static str, media: MediaKind, host_link: HostLink, virtual_time: bool) -> Self {
        Platform { target, name, description, media, host_link, virtual_time }
    }
}

impl MediaKind {
    pub const fn text(self) -> &'static str {
        match self {
            MediaKind::Ram => "RAM (simulated NAND)",
            MediaKind::Nor => "the board's NOR flash",
        }
    }
}

impl HostLink {
    pub const fn text(self) -> &'static str {
        match self {
            HostLink::InProcess => "in-process host API and shell",
            HostLink::Pcie => "PCIe function (PCIem)",
            HostLink::ConsoleOnly => "serial console only (no NVMe host interface)",
        }
    }
}

/// The target this build was configured for.
pub const TARGET: Target = if cfg!(feature = "target-sim") {
    Target::Sim
} else if cfg!(feature = "target-pciem-linux") {
    Target::PciemLinux
} else if cfg!(feature = "target-rp2040") {
    Target::Rp2040
} else if cfg!(feature = "target-rp2350") {
    Target::Rp2350
} else {
    Target::Library
};

/// Facts about [`TARGET`].
pub const PLATFORM: Platform = match TARGET {
    Target::Library => Platform::new(Target::Library, "library", "no target feature: a library build (tests, or a board crate wiring its own)", MediaKind::Ram, HostLink::InProcess, false),
    Target::Sim => Platform::new(Target::Sim, "sim", "in-process simulator on the host", MediaKind::Ram, HostLink::InProcess, true),
    Target::PciemLinux => Platform::new(Target::PciemLinux, "pciem-linux", "PCIe NVMe function on a Linux host (PCIem)", MediaKind::Ram, HostLink::Pcie, false),
    Target::Rp2040 => Platform::new(Target::Rp2040, "rp2040", "Raspberry Pi Pico (RP2040): 264 KiB SRAM, 2 MiB flash", MediaKind::Nor, HostLink::ConsoleOnly, false),
    Target::Rp2350 => Platform::new(Target::Rp2350, "rp2350", "Raspberry Pi Pico 2 (RP2350): 520 KiB SRAM, 4 MiB flash", MediaKind::Nor, HostLink::ConsoleOnly, false),
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn platform_matches_target() {
        assert_eq!(PLATFORM.target, TARGET);
        assert!(!PLATFORM.name.is_empty());
    }
}
