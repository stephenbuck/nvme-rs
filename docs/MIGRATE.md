# Live migration

Source: `src/virtualization/migrate.rs`.  Tests: `tests/migrate_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

Live migration support: suspend / resume, controller state export and import, and tracking of user data changes.

A migration of a running controller (source) to another one (target) goes like this, driven by the host:

1. **Track Send** (start): from now on every successful Write, Write Zeroes, Write Uncorrectable, Dataset Management
deallocate and Copy (destination) is recorded as an LBA range.  Format NVM, Sanitize and Namespace Management
set the *full resync* flag instead.
2. The host copies the namespace data with ordinary reads from the source and writes to the target, then repeats:
**Track Receive** returns (and by default clears) the ranges changed meanwhile, and those are copied again.
3. **Migration Send, Suspend**: new I/O is refused (`NotReady`), commands in flight finish, the write cache is
drained.  The controller is *suspended*; admin commands still work.
4. The host copies the last changed ranges, then **Migration Receive, Get Controller State** returns the state blob.
5. On the target (suspended too): **Migration Send, Set Controller State** with that blob, then **Resume**.
Resume on the source is also possible (a failed migration).

## Commands (admin, all with the data buffer in PRP1)

| Opcode | Command | CDW10[7:0] SEL | CDW11 | CDW12 | Result |
|---|---|---|---|---|---|
| 41h | Migration Send | 0 Suspend, 1 Resume, 2 Set Controller State | state length in bytes (SEL 2) | | |
| 42h | Migration Receive | 0 Get Controller State | allocation length in bytes | | DW0 = full state length |
| 3Ah | Track Send | 0 Log User Data Changes | MOS, bits 7:0: 0 start, 1 stop | | |
| 3Bh | Track Receive | 0 Log User Data Changes | allocation length in bytes | bit 0: keep the list | DW0 = ranges |

Track Receive data: `u32` number of ranges returned, `u32` flags (bit 0 *overflow*: ranges were merged because
the list was full; bit 1 *full resync*: everything may have changed), then 16 byte entries
`{ nsid: u32, nlb: u32, slba: u64 }`.

## Controller state blob

`"NVMEMIG1"`, `u16` format version (1), `u16` reserved, `u32` controller VS, `u32` payload length, `u32` CRC-32C of the
payload, then the payload: feature values (arbitration, power state, temperature thresholds, volatile write cache,
queue counts, interrupt coalescing, asynchronous event configuration, write atomicity), Keep Alive timeout,
APST (enable, the table, the host's operational power state), the timestamp (its value *now* and its origin),
the I/O completion and submission queues (size, interrupt vector, priority, pairing) and the attached NVM namespaces
(NSID and size, only checked: the target must already have the same ones).

Not in the blob: namespace *contents* (copied by the host), the queue memory (the host owns it), pending
Asynchronous Event Requests and events, the error log, SMART counters, statistics, an open TCG session, Computational
Programs state, Key Value / Zoned state, vendor features.  Set Controller State needs the same controller `VS` and
no commands in flight.  Everything is validated before anything is changed.

**The command layouts, opcodes (3Ah / 3Bh / 41h / 42h) and the blob are this crate's own design** after the idea of
NVMe's live-migration commands (NVMe 2.1); the real ones use Controller Data Queues for the change log and a
different state format, none of which is implemented.
