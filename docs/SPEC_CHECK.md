# Constant cross-check

Opcodes, FIDs, LIDs, CNS values, CSIs, register offsets and status codes were compared with libnvme `src/nvme/types.h`
(Linux nvme-cli's header), compiled with gcc to dump the values.  This is a proxy for the NVMe specification, not the
specification itself; I could not read the PDFs.

Corrected: Track Send / Receive opcodes 0x3D / 0x3E; Failed / Missing Fused status 09h / 0Ah; Lockdown prohibited
(SCT 1, 23h); Key Value statuses are command specific (SCT 1).

Not in libnvme, kept from memory and unverified: Cross Controller Reset (0x38), computational storage opcodes, LIDs and
statuses (0x82-0x84 logs, SCT 1 8Ah-9Bh), Rate Limit feature CEh (vendor range), SCT 1 88h.

Open conflict: `LID_POWER_MEASUREMENT` is 0x19, which libnvme lists as Physical Interface Receiver Eye Opening
Measurement.  Not changed because the correct value could not be verified.

Not done: `#[repr(C)]` mirror structs with `offset_of!` assertions for wire structures.  Wire data is built by byte
offset (`put_u32(&mut b, 328, ...)`), not by `repr(C)` structs.
