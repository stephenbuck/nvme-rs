# SMBus / I²C management binding

Source: `src/transport/mgmt/smbus.rs` (feature `smbus`, on by default).  Tests: `tests/smbus_tests.rs`.  Shell: `smbus`.

**Everything on the wire is written from memory of DMTF DSP0237 (MCTP over SMBus) and the NVMe Management Interface specification
(NVMe Basic Management Command) and has not been checked against them: the command code 0Fh, the frame layout, the PEC coverage, the
default addresses (MCTP 0x1D, basic management 0x6A), the length of the basic management block (6 data bytes) and the bit positions of
SFLGS / SWARN.  The constants are at the top of the file.  No BMC, `nvme-mi` tool or real I²C peripheral has been used.**

## What exists

| Part | Notes |
|---|---|
| MCTP over SMBus | A bus owner writes `[0Fh, count, src addr<<1\|1, MCTP packet, PEC]` to the drive's MCTP address; the frame is checked (command, count, source bit, PEC) and the packet goes to `mctp_deliver`.  Responses are sent by the drive as a bus **master** write to the last source address seen (`smbus_peer`).  Everything the MCTP / NVMe-MI endpoint does (control commands, NVMe-MI commands, admin tunnel) works unchanged. |
| NVMe-MI basic management command | SMBus block read at 0x6A, command code 0 (or none): `[6, SFLGS, SWARN, CTEMP, PDLU, 0, 0, PEC]`.  SFLGS: drive not ready (CSTS.RDY clear), port 0 link active (PCIe link up), reset not required / drive functional (no CSTS.CFS).  SWARN: critical warning bits 0-4, **inverted** (a clear bit means the condition exists).  CTEMP: C, 7Fh = 127 or more, C4h = -60 or less.  PDLU: percentage used.  Works with the controller disabled. |
| PEC | CRC-8, polynomial 07h, over the address byte(s) and the whole transfer. |
| Bus timing | `SMBUS_NS_PER_BYTE` = 90 us (100 kHz) per byte, charged in `smbus_serve`. |

## Bus access: Embassy

Embassy has **no portable I²C target (slave) trait**.  `embedded-hal-async` has only the controller side, and the HAL target drivers (e.g. `embassy-rp`
`i2c_slave::I2cSlave`) are chip-specific.  So the crate defines two small traits:

```rust
trait SmbusTarget     { async fn listen(&mut self, buf: &mut [u8]) -> Result<TargetEvent, SmbusError>;   // Write{addr,len} | WriteRead{addr,len}
                        async fn respond(&mut self, data: &[u8]) -> Result<(), SmbusError>; }
trait SmbusController { async fn write(&mut self, addr7: u8, data: &[u8]) -> Result<(), SmbusError>; }  // = embedded_hal_async::i2c::I2c::write
```

`ssd.smbus_serve(&mut target, &mut controller).await` runs the whole thing.  A board implements `SmbusTarget` over its HAL's target peripheral
(for `embassy-rp`, `listen` maps `Command::Write(n)` / `WriteRead(n)`, `respond` maps `respond_to_read`) and `SmbusController` over an `embedded_hal_async::i2c::I2c`.
**Not done**: those two adapters.  They are not in this crate because no Embassy HAL crate, and not even `embedded-hal-async`, could be built here (package installs are off),
so I did not add a dependency I could not compile.  Everything was tested with scripted bus doubles in the test file.  A target that answers two addresses
(MCTP and basic management) is assumed; some peripherals only offer one.

## Not modelled

* SMBus ARP (dynamic address assignment), host notify, alert response, bus timeouts / clock stretching, multi-master arbitration.
* Bus owner discovery: the first valid frame sets the peer; there is one peer.
* The basic management read of anything but command 0, and writes to it.
* MCTP SMBus-specific rules: packets on the wire are limited by the 32-byte SMBus block size in some profiles; the drive uses the configured MCTP MTU (64 by default).
* Failed transmissions are counted, not retried.
