# Keep Alive (admin 18h) and the Keep Alive Timer feature (FID 0Fh)

Code: `src/features/keepalive.rs`. Tests: `tests/keepalive_tests.rs`.

| Piece | Behaviour |
|---|---|
| Identify Controller `KAS` (bytes 321:320) | 1 = KATO granularity 100 ms |
| Set Features FID 0Fh, CDW11 | KATO in ms, 0 = off. Rounded **up** to 100 ms; Get Features returns the rounded value. Not saveable. A non-zero value starts the timer when the command runs |
| Get Features FID 0Fh | SEL 0 current, 1 default (0), 2 saved (0), 3 capabilities (`0b10`: changeable, not saveable) |
| Keep Alive (opcode 18h) | restarts the timer. Counted at *submission*, so one queued behind a slow admin command still counts. With KATO = 0 it succeeds and does nothing |
| Timer expiry | `CSTS.CFS` = 1, a controller-initiated telemetry snapshot, a trace line (`keep alive timer expired`); all further commands are refused (`NotReady`) until the host resets the controller. A controller reset (CC.EN 1 -> 0) puts KATO back to 0 |
| Effects log | the command is in Commands Supported and Effects, the feature in Feature Identifiers Supported and Effects |

Expiry is evaluated **lazily**: on a register read and on every command submission. Nothing runs a timer task, so a
missed keep alive is noticed exactly when the host looks (CSTS read) or tries a command, never earlier. Counters are
`keep_alive_expirations()`, `keep_alive_received()`, `keep_alive_remaining_ns()`.

Not done: Traffic Based Keep Alive (`TBKAS` = 0, only the Keep Alive command restarts the timer), a saved KATO, a
KATO that survives a controller reset, and the fabrics-specific parts (Connect, association loss).

Unverified (from memory): that a Keep Alive with KATO = 0 succeeds rather than failing, the fatal-status reaction
on a PCIe controller (Keep Alive is a fabrics feature that PCIe controllers may implement), `KAS` byte offsets.
