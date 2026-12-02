# Vendor specific commands

`src/cmdset/vendor/real.rs`. Lets product code add its own admin commands, NVM I/O commands, log pages and features
without touching the standard dispatch. **Verified only against the stand-in crates in this sandbox; several
wire-format details below are from memory and need checking against the NVMe Base Specification.**

## Ranges

| Kind | Vendor range | Constant |
|---|---|---|
| Admin opcode | C0h-FFh | `VENDOR_ADMIN_MIN` |
| NVM I/O opcode | 80h-FFh | `VENDOR_IO_MIN` |
| Log page ID | C0h-FFh | `VENDOR_LOG_MIN` |
| Feature ID | C0h-FFh | `VENDOR_FEATURE_MIN` |

Registering outside the range returns `VendorError::NotVendorRange`; registering an id twice returns
`Duplicate`. An unregistered opcode in the vendor range is Invalid Opcode and counted in `VendorStats::unknown`.

## Data direction and length

Opcode bits 1:0 give the direction: 00 none, 01 host to controller, 10 controller to host, 11 both. The length
is `NDT` = CDW10, a **full dword count** (not 0's based); CDW11 (NDM) is unused; CDW12-15 are the handler's
(`VendorReq::cdw[12..16]`). Limits: 4096 bytes for admin, 64 KiB for I/O; more is Invalid Field. A no-data
opcode ignores NDT and the PRPs. PRP1/PRP2 and PRP lists work as for standard commands (a bad PRP is Data
Transfer Error and the handler does not run). On a handler error no data is DMAed to the host. When the host
asks for less than the handler returns, the data is cut; when more, the rest of the buffer is untouched.

## Handlers

Plain functions (`fn` pointers: a non-capturing closure coerces; state lives in a static or in the `Ssd`):
`fn(&Ssd, &VendorReq, &mut [u8]) -> VendorDone` (`VendorBufFn`).  Nothing in `vendor.rs` allocates: the registry is a set of fixed tables
(one slot per identifier in each vendor range), the host data arrives as a slice of controller DRAM (an admin command's PRP pool page, an I/O
command's staging buffer), and the reply is written into the copy area, `out`, which is as long as the transfer.  Handlers cannot await and
must not touch `Ssd::mem`.

```rust
ssd.vendor_register_admin_buf(0xD1, CE_CCC, |ssd, c, out| {
    out[..3].copy_from_slice(&[1, 2, 3]);
    VendorDone::ok().with_out(3).with_dw0(7).with_busy(50_000)   // 50 us of controller time
})?;
```

`VendorReq { opcode, nsid, cdw, data_in: &[u8] }`; `VendorDone { status, dw0: u64, out_len, busy_ns }`: `ok()`, `err(status)`, `with_out`, `with_dw0`,
`with_busy`.  The earlier closure form (`vendor_register_admin` / `_io` / `_log` with `VendorCmd` / `VendorResp`, `Rc<dyn Fn>`) was removed.
`busy_ns` is charged as simulated time. DW0 is 32 bit on admin and 64 bit (DW0-1) on I/O. I/O handlers take the
NSID rules of other commands (0, FFFFFFFFh or a valid NSID; otherwise Invalid Namespace) and are rejected
while a Sanitize runs. The `effects` argument is merged into the Commands Supported and Effects log
(CSUPP is always set). Features take an optional validator `fn(&Ssd, u32) -> Result<(), NvmeStatus>`.

Registrations are firmware code, so they live in RAM: `power_cycle` drops them and re-registers the built-ins.

## Built-ins (also usable as examples and for host-side tests)

| Opcode | Name | Behaviour |
|---|---|---|
| admin C0h | clear | zero the vendor counters (no data) |
| admin C2h | stats | 128-byte `VendorStatsPage` to host |
| admin C3h | loopback | data in, bitwise inverted data out |
| admin C4h | status echo | CDW12: SC bits 7:0, SCT 10:8, DNR bit 31; CDW13 becomes DW0 on success |
| admin C6h | banner | `VENDOR_BANNER` string |
| I/O 80h | nop | DW0 = CDW12 + 1 |
| I/O 83h | loopback | inverted data |
| I/O 84h | status echo | as admin |
| log C0h | stats | same page as admin C2h |
| feature C0h | debug level | 0-7 stored, 8+ Invalid Field; Save not supported |

Host API: `vendor_admin_cmd`, `vendor_io_cmd`, `vendor_stats`, `parse_vendor_stats`, `vendor_register_*_buf`, `vendor_register_feature`,
`vendor_unregister_admin/io`.  The three that move data (`vendor_admin_cmd`, `vendor_io_cmd`) return `Vec`s and exist only with feature `host`.

## Discovery

Identify Controller AVSCC (byte 264) and NVSCC (byte 530) bit 0 are set (standard vendor command format).
Vendor admin/I-O opcodes appear in the Commands Supported and Effects log, vendor log pages in Supported Log
Pages (2.0+), on every NVMe version personality including 1.4.

## Assumptions and gaps

- **From memory, unverified:** the NDT convention (CDW10 dword count, CDW11 unused), the AVSCC/NVSCC offsets and
  bit meaning, the vendor ranges per command class.
- Handlers are synchronous; no async handlers or handlers that wait on other commands.
- No vendor namespace management, no Abort of vendor commands in flight, no vendor Identify CNS values.
- Vendor feature values are not saved across `power_cycle` and Save is rejected.
- The built-ins are demonstration commands of this emulator, not any real device's interface.
