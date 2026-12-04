//! `count`: how many bytes of the memory ranges equal the low byte of parameter 1.

use super::{DeviceArgs, DeviceMem, DeviceProgram};
use crate::cs::slm::SlmFault;

pub const PROGRAM: DeviceProgram = DeviceProgram { name: "count", about: "bytes of the memory ranges equal to p1 (its low byte)", run };

fn run(mem: &mut DeviceMem<'_>, args: &DeviceArgs<'_>) -> Result<u64, SlmFault> {
    let mut n = 0u64;
    mem.for_each_piece(|p| n += p.iter().filter(|&&b| b == args.p1 as u8).count() as u64)?;
    Ok(n)
}
