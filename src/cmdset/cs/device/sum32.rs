//! `sum32`: the 64-bit wrapping sum of the memory ranges read as little-endian 32-bit words.

use super::{DeviceArgs, DeviceMem, DeviceProgram};
use crate::cs::slm::SlmFault;

pub const PROGRAM: DeviceProgram = DeviceProgram { name: "sum32", about: "sum of the memory ranges as little-endian 32-bit words (64-bit, wrapping)", run };

fn run(mem: &mut DeviceMem<'_>, _args: &DeviceArgs<'_>) -> Result<u64, SlmFault> {
    let mut sum = 0u64;
    mem.for_each_piece(|p| {
        for w in p.as_chunks::<4>().0 {
            sum = sum.wrapping_add(u64::from(u32::from_le_bytes(*w)));
        }
    })?;
    Ok(sum)
}
