# NVMe/TCP transport

Source: `src/transport/nvmf/nvmetcp.rs`.  Tests: `tests/nvmetcp_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

NVMe/TCP transport (feature `tcp`).

The "socket" is a byte stream per connection: the host side pushes bytes with [`Ssd::tcp_send`] and takes
the controller's bytes with [`Ssd::tcp_recv`].  Everything above the socket is modelled: PDU framing,
header / data digests (CRC32C), the Initialize Connection handshake, Fabrics Connect / Property Get /
Property Set / Disconnect, command capsules (in-capsule data, R2T + H2CData for host to controller data,
C2HData for controller to host data), and termination requests.  Layouts, field offsets and status codes are
from memory of the TCP transport binding and the Fabrics spec and are unverified.

**Mapping.**  A connection becomes the admin queue (qid 0) or an I/O queue (qid 1..) by its Fabrics Connect.
Admin commands run through the normal admin path; I/O commands go through the normal submission queue `qid`
(the Connect creates the queue pair).  Data goes through a 64 KiB bounce buffer in host memory per
connection, so the data pointer in the SQE (an SGL Data Block with subtype "offset" = in capsule, or the
Transport Data Block, type 5 subtype Ah) is only used for its length and kind.

**Simplifications.**  The admin Connect also enables the controller (the host's Property Set CC.EN = 1
afterwards is accepted and changes nothing); Property Set CC.EN = 0 resets the controller and drops every I/O
connection.  Commands are processed in arrival order and a connection handles one at a time apart from
writes waiting for H2CData.  The SUCCESS flag on C2HData is never used.  No PDU padding (CPDA / HPDA = 0).
In-band authentication (DH-HMAC-CHAP, NULL group only: `src/transport/nvmf/auth.rs`) and a discovery controller
(`src/transport/nvmf/discovery.rs`, what `nvme discover` talks to) are supported; TLS and fused commands are not.

## Running it as a server (`just`)

`src/bin/nvmf_server.rs` (`nvmf-server`, features `sim,tcp,telnet`) is a standalone target: a real NVMe/TCP listener plus a telnet console
for the shell. The firmware runs on the simulator clock paced to wall time (`sim::run_realtime`; tests keep the virtual clock).

| Recipe | What it does |
|---|---|
| `just fabrics [listen] [console]` | NVMe/TCP on `127.0.0.1:4420`, telnet console on `127.0.0.1:2323`, RAM drive |
| `just fabrics-lan` | the same on `0.0.0.0` (the console has no authentication or encryption: trusted networks only) |
| `just fabrics-dir [dir]` | the same with the drive kept in a directory (feature `file-media`) |
| `just fabrics-console [port]` | `telnet` to a running server; use `fabrics`, `tcp conns`, `fabrics auth ...` there |
| `just fabrics-discover [addr] [port]` | Linux `nvme discover`: the discovery log of a running server, one entry for its subsystem (nvme-cli, root, `nvme-tcp`) |
| `just fabrics-connect [addr] [port]` / `fabrics-disconnect` | Linux `nvme connect` / `disconnect` (nvme-cli, root, `nvme-tcp`) |

The server was smoke-tested here with the console and an Initialize Connection over loopback; no Linux `nvme connect` or `nvme discover` was run against it.

## Authentication (DH-HMAC-CHAP)

`fabrics auth host <hostnqn> <secret>` gives a host a secret (8-64 characters, plain bytes, never shown again); that host's connections
answer Connect with the "authentication required" flag (Connect DW0 bit 17) and refuse every command except Authentication Send / Receive
(status 191h) until the exchange succeeds. `fabrics auth require on` refuses hosts without a secret; `fabrics auth ctrl <secret>` lets a host
challenge the controller too (bidirectional); `fabrics auth del <hostnqn>`. A failed exchange ends the connection (`auth N ok / M failed`
in `fabrics`). Only SHA-256 and the NULL DH group; no key transform, no `DHHC-1:` secret strings, no TLS PSK derivation. Message layouts
and codes follow the Linux `nvme.h`; the response formula follows the Linux target; none of it was run against a real initiator.
Authentication is per connection (each I/O queue connection authenticates on its own).
