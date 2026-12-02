# Reservations (cargo feature `rsv`, default on)

Source: `src/features/rsv.rs`, tests `tests/rsv_tests.rs`. Opcodes, fields and rules from memory, **unverified**.

- I/O commands: Reservation Register 0Dh, Report 0Eh, Acquire 11h, Release 15h (NVM and ZNS namespaces).
- Features: 81h Host Identifier, 82h Reservation Notification Mask, 83h Reservation Persistence. Log page 80h Reservation Notification; AEN type 6 / info 0.
- Identify: ONCS bit 5; namespace RESCAP = FFh. Status: Reservation Conflict.
- Hosts are told apart by 128-bit host identifier: the one bound to the command's queue with `rsv_bind_queue` (the `tcp` / `rdma` Connect binds the HOSTID of the connection to the queue it creates), else feature 81h of the same controller, else 0.
- Types 1-6 (WE, EA, WE-RO, EA-RO, WE-AR, EA-AR). Conflict rules for Write / Write Zeroes / Write Uncorrectable / Dataset Management / Copy destination / Zone Append (writes) and Read / Compare / Verify (reads); Flush never refused.
- Register (register / unregister / replace, IEKEY, CPTPL), Acquire (acquire / preempt / preempt-and-abort — abort is accepted and counted only), Release (release / clear), Report (normal and extended).
- Persistence: a controller reset keeps reservations; a power cycle drops those whose PTPL is 0; namespace delete / Format NVM drop them.
- `--no-default-features` removes it and RESCAP.

## Several controllers (shared namespaces)

Reservations are subsystem-wide, the rest is per controller.  All of this is from memory of the spec and untested against a real host or initiator.

- A registration is `(host id, controller id, key)`: a host registers through each controller it uses.  A Registrants-Only type admits a host only through a controller it registered through.  The reservation holder is a *host*: it holds through all controllers it is registered on.  Unregistering through one controller leaves the host's other registrations; the reservation ends when its holder has none left.
- Per controller: the host binding of its queues, the Host Identifier (81h) and Notification Mask (82h) features, and the Reservation Notification log (80h).  A controller reset clears only that controller's.
- Notifications go to the controllers of the affected registrants: registration preempted to the preempted registrations' controllers, reservation preempted to the previous holder's controllers (or to every other registrant when the type changed), reservation released to every other registrant.  This controller raises its event at once; another controller is woken and raises its own (so a parked Async Event Request there completes).
- The Reservation Report gives each registrant's real CNTLID.
- **Preempt and Abort** records the preempted hosts; a command of such a host on that namespace that started before the preempt completes with status 1Bh (Command Aborted due to Preempt and Abort, from memory), checked before dispatch and at completion.  Media effects of a write that was already running are **not** undone.  More than 32 aborts during one command makes it abort conservatively.
- Not done: a host's registrations are not removed when a controller disappears (an SR-IOV secondary going offline, a fabrics controller dropped).

Tests: `tests/rsv_multictrl_tests.rs` (two controllers, one shared namespace).
