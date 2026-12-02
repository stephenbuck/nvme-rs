# Telnet console (feature `telnet`)

The shell over a TCP byte stream: `src/console/telnet.rs`, tests in `tests/telnet_tests.rs` (9 tests, against a simulated client).
Cargo feature `telnet` (implies `shell`, **not** in the default set); without it the module, its `Ssd` state and the `telnet` shell command are not compiled.

> **There is no authentication and no encryption.**  Anyone who can reach the port has the whole shell, including the fault-injection and destructive commands
> (`sanitize start confirm`, `reset`, `inject`), and everything is sent in clear text.  Use it on a management network only (isolated interface, firewall, or a
> tunnel), or do not enable it.  Authentication / TLS are not implemented.

## Shape

The library does not depend on a network stack.  It needs one listening socket as `TelnetStream` (`accept`, `read`, `write_all`, `close`;
`embassy_net::tcp::TcpSocket` has the same operations).  `TelnetConsole` speaks enough of RFC 854 / 855 for a stock `telnet` client:

* On connect: `IAC WILL ECHO`, `IAC WILL SGA`, `IAC DO SGA` (character at a time, the server echoes: the shell's line editor does that).
* Any other option the client offers (`WILL x`) is refused with `DONT x`; any it asks for (`DO x`) with `WONT x`.  `WONT` / `DONT` are never answered, so no loops.
* Sub-negotiations (`IAC SB ... IAC SE`, window size and so on) are skipped, also when split across reads.
* `IAC IAC` is the data byte FFh; FFh is doubled in the output.  `IAC IP` / `IAC BRK` become Ctrl-C, `IAC EC` DEL, `IAC EL` Ctrl-U; NOP, AYT, GA and the like are ignored.
* `CR LF` and `CR NUL` both end a line.
* Ctrl-D on an empty line ends the session; the task then closes the socket and accepts the next client.  A client that hangs up (read of 0) ends it too.

`Ssd::telnet_shell_task(&mut stream)` is the infinite task body (one client at a time).  `Ssd::telnet_stats()` and the `telnet` shell command show sessions, bytes,
refused options and telnet commands seen.  `SimTelnet` (feature `host`) is the client for tests.

## Board side (not verified)

The board wraps its `embassy_net::tcp::TcpSocket` in a local newtype implementing `TelnetStream` (`accept(23)`, `read`, `write` looped until all is written, `close` +
`abort`), and spawns a task with the concrete type.  **`embassy-net` could not be fetched in the environment this was written in: neither the adapter nor the
network stack setup (device driver, `Stack`, addresses, DHCP) was compiled.**  Only the library side, against `SimTelnet`, is tested.

## Not covered

One client at a time (a second connection waits in the backlog), no idle timeout, no `LINEMODE`, no terminal type handling, no binary mode, no urgent data.
