//! `crc32`: CRC-32 of the memory ranges (IEEE 802.3: reflected, polynomial EDB88320h, init and final xor FFFFFFFFh).

use super::{DeviceArgs, DeviceMem, DeviceProgram};
use crate::cs::slm::SlmFault;

pub const PROGRAM: DeviceProgram = DeviceProgram { name: "crc32", about: "CRC-32 (IEEE 802.3) of the memory ranges", run };

fn run(mem: &mut DeviceMem<'_>, _args: &DeviceArgs<'_>) -> Result<u64, SlmFault> {
    let mut crc = !0u32;
    mem.for_each_piece(|p| {
        for &b in p {
            crc ^= u32::from(b);
            for _ in 0..8 {
                crc = if crc & 1 != 0 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
            }
        }
    })?;
    Ok(u64::from(!crc))
}
