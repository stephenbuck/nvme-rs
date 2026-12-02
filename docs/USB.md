# USB console (feature `usb`)

The shell (`docs/SHELL.md`) over a USB CDC-ACM serial port: `src/console/usb.rs`, tests in `tests/usb_tests.rs` (6 tests, against a simulated host).
Cargo feature `usb` (implies `shell`, **not** in the default set); without it the module, its `Ssd` state and the `usb` shell command are not compiled.
`uart` is an independent feature (`docs/UART.md`); a board can have either, both, or neither.

## Shape

The library does not depend on a USB stack.  What it needs from one CDC-ACM interface is the `UsbSerial` trait:

```rust
trait UsbSerial {
    fn max_packet(&self) -> usize;                                   // the bulk endpoint size: 64 full speed, 512 high speed
    async fn wait_connection(&mut self);                             // the host opened the port
    async fn read_packet(&mut self, buf: &mut [u8]) -> Result<usize, IoError>;   // Err: the host went away
    async fn write_packet(&mut self, data: &[u8]) -> Result<(), IoError>;
}
```

`UsbConsole<'_, T, MAXP>` turns packets into the byte stream `ShellIo` the shell wants: it keeps the unread part of a packet, ignores zero-length packets,
cuts every write into `max_packet` pieces and closes a transfer that ends exactly on a packet boundary with a zero-length packet (otherwise a host
reading until a short packet would wait for more).  `Ssd::usb_shell_task::<T, MAXP>(&mut dev)` is the infinite task body: wait for the host, run a session,
repeat; Ctrl-D on an empty line ends a session and a new one is offered after 10 ms; an unplug ends it with an error and counts a disconnect.
`MAXP` is the receive buffer size (`>= max_packet`, a const so no heap is needed).

`SimUsb` (feature `host`) is the host side for tests: `connect`, `disconnect`, `host_send` (cut into packets), `host_send_packet` (as given, even empty),
`host_take_packets`, `host_take_text`.

## Board side (not verified)

`boards/template/src/main.rs` has the adapter shape: a local newtype over `embassy_usb::class::cdc_acm::CdcAcmClass` implementing `UsbSerial`
(`wait_connection` = `wait_connection().await`, `read_packet` = `read_packet`, `write_packet` = `write_packet`, mapping `EndpointError::Disabled` to `IoError`).
A newtype is needed because the trait and the class are both foreign to the board crate's dependency graph (orphan rule); executor tasks cannot be generic,
so the board writes the task with its concrete type.  **No Embassy USB crate could be fetched in the environment this was written in: the adapter and the
`embassy-usb` device setup (descriptors, builder buffers, the USB device task) were not compiled.**  Only the library side, against `SimUsb`, is tested.

## Not covered

No line coding / control line state handling (baud rate and DTR are ignored), no CDC notifications, no multiple ports, no hot-plug detection other than the
endpoint errors, and no flow control beyond the endpoint NAK.
