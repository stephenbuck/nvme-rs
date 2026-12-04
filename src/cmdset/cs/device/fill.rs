//! `fill`: every byte of the memory ranges set to the low byte of parameter 1; the result is the number of bytes filled.

use super::{DeviceArgs, DeviceMem, DeviceProgram};
use crate::cs::compute::Mem;
use crate::cs::slm::SlmFault;

pub const PROGRAM: DeviceProgram = DeviceProgram { name: "fill", about: "set every byte of the memory ranges to p1 (its low byte); returns the bytes filled", run };

fn run(mem: &mut DeviceMem<'_>, args: &DeviceArgs<'_>) -> Result<u64, SlmFault> {
    mem.fill(args.p1 as u8)?;
    Ok(mem.len())
}
