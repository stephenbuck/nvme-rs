//! Device-defined programs of the compute namespace: built-in functions that Execute Program runs directly, by program index, with no
//! Load Program (docs/COMPUTE.md).
//!
//! **The registry.**  [`REGISTRY`] lists them in program-index order: entry `i` is program index `i`, and its length is
//! `CP_DEVICE_PROGRAMS` (the downloadable slots follow).  Each program is a module of its own here exporting one [`DeviceProgram`]: to
//! add one, write the module (a `run` function over [`DeviceMem`]) and append it to `REGISTRY`.  Nothing else changes: the Program List
//! log, the shell (`compute`, `cs exec <name>`) and the slot table follow the registry.  Append only: an index, once given, is what hosts
//! call the program by.
//!
//! A program sees the Execute's memory ranges laid end to end ([`DeviceMem`]), the command parameters and the program data.  Its result is
//! the completion's result; a failed access to the memory fails the command.  It runs to completion: a program must bound its own work
//! (the step count reported is an estimate from the memory size).

use super::compute::{Mem, MemRange};
use super::slm::{SlmBackend, SlmFault, SlmMemory};

mod count_byte;
mod crc32;
mod fill;
mod sum32;

/// One device-defined program.
#[derive(Clone, Copy, Debug)]
pub struct DeviceProgram {
    /// Its name for the shell and the logs (lower case, no spaces).
    pub name: &'static str,
    /// One line on what it computes and what the parameters mean.
    pub about: &'static str,
    /// Run it.  `Err` only for a failed access to the memory.
    pub run: fn(mem: &mut DeviceMem<'_>, args: &DeviceArgs<'_>) -> Result<u64, SlmFault>,
}

/// The Execute command's parameters, as a device-defined program gets them.
#[derive(Clone, Copy, Debug)]
pub struct DeviceArgs<'a> {
    /// Command parameter 1 (CDW 12-13).
    pub p1: u64,
    /// Command parameter 2 (CDW 14-15).
    pub p2: u64,
    /// The program data (the data buffer after the memory range descriptors).
    pub pdata: &'a [u8],
}

/// Every device-defined program, in program-index order.  Append only.
pub const REGISTRY: &[DeviceProgram] = &[crc32::PROGRAM, count_byte::PROGRAM, fill::PROGRAM, sum32::PROGRAM];

/// The program index of the device-defined program `name`.
#[must_use]
pub fn index_of(name: &str) -> Option<usize> {
    REGISTRY.iter().position(|p| p.name == name)
}

/// Program index `i` is the registry entry named `name` (for the `DP_*` constants: checked at compile time).
#[must_use]
pub const fn is_at(i: usize, name: &str) -> bool {
    if i >= REGISTRY.len() {
        return false;
    }
    let (a, b) = (REGISTRY[i].name.as_bytes(), name.as_bytes());
    if a.len() != b.len() {
        return false;
    }
    let mut k = 0;
    while k < a.len() {
        if a[k] != b[k] {
            return false;
        }
        k += 1;
    }
    true
}

/// The memory a device-defined program works on: the Execute's ranges laid end to end, addressed from 0.  Byte access through
/// [`Mem`], and the bulk helpers below; it cannot reach past the ranges.
pub struct DeviceMem<'a> {
    slm: &'a mut SlmBackend,
    ranges: &'a [MemRange],
    total: u64,
}

impl<'a> DeviceMem<'a> {
    pub(crate) fn new(slm: &'a mut SlmBackend, ranges: &'a [MemRange]) -> Self {
        let total = ranges.iter().map(|r| u64::from(r.len)).sum();
        DeviceMem { slm, ranges, total }
    }

    fn locate(&self, off: u64) -> Option<usize> {
        let mut base = 0u64;
        for r in self.ranges {
            if off < base + u64::from(r.len) {
                return Some((r.sb + (off - base)) as usize);
            }
            base += u64::from(r.len);
        }
        None
    }

    /// `f` on the bytes of the ranges in order, a piece at a time (each piece a multiple of 4 bytes: the ranges are).
    ///
    /// # Errors
    /// The memory failed a read.
    pub fn for_each_piece(&self, mut f: impl FnMut(&[u8])) -> Result<(), SlmFault> {
        let mut buf = [0u8; 256];
        for r in self.ranges {
            let (mut at, end) = (r.sb as usize, (r.sb + u64::from(r.len)) as usize);
            while at < end {
                let n = (end - at).min(buf.len());
                self.slm.read(at, &mut buf[..n])?;
                f(&buf[..n]);
                at += n;
            }
        }
        Ok(())
    }

    /// Every byte of the ranges set to `byte`.
    ///
    /// # Errors
    /// The memory failed a write.
    pub fn fill(&mut self, byte: u8) -> Result<(), SlmFault> {
        self.ranges.iter().try_for_each(|r| self.slm.fill(r.sb as usize, r.len as usize, [byte; 4]))
    }
}

impl core::fmt::Debug for DeviceMem<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("DeviceMem").field("ranges", &self.ranges).field("total", &self.total).finish_non_exhaustive()
    }
}

impl Mem for DeviceMem<'_> {
    fn len(&self) -> u64 {
        self.total
    }
    fn load(&self, off: u64) -> Option<u8> {
        let i = self.locate(off)?;
        let mut b = [0u8];
        self.slm.read(i, &mut b).ok()?; // a backend fault is a failed access, as out of bounds is
        Some(b[0])
    }
    fn store(&mut self, off: u64, v: u8) -> bool {
        self.locate(off).is_some_and(|i| self.slm.write(i, &[v]).is_ok())
    }
}
