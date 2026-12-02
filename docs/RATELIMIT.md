# Rate limiting

Source: `src/features/ratelimit.rs`.  Tests: `tests/ratelimit_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

I/O rate limiting (vendor feature FID CEh): caps on commands per second and bytes per second, per namespace and for
the whole controller.

* **Scope**: Set / Get Features with `NSID` = 0 or FFFFFFFFh sets the *controller-wide* limit; a specific NSID (an NVM
namespace that exists) sets that namespace's limit.  A command must satisfy **both** the controller-wide and its own
namespace's limit.
* **Data buffer** (16 bytes, both directions): `u32` commands per second, `u32` KiB per second, `u32` burst in
microseconds, `u32` reserved; 0 disables a limit.  Not saveable.  A controller reset clears every limit.
* **What is metered**: Read, Write, Compare, Verify, Write Zeroes, Write Uncorrectable, Trim and Copy count as one
command each; Read, Write, Compare and Verify also count their data in bytes (Copy, Write Zeroes and Trim carry no
host data, or no amount known up front, and cost one command only).  Flush, admin, Key Value, Zoned and
Computational commands are not limited.
* **Algorithm**: a virtual-scheduling token bucket (GCRA) per limit.  Each command is released at
`max(now, tat - burst)` where `tat` is the time the previous commands "paid up to"; it then advances `tat` by its
cost (`1 / rate` per command, `bytes / rate` for data).  So a sustained load gets exactly the configured rate,
and an idle device may pass a burst worth `burst` microseconds of that rate at once.  Throttling is a *delay before
the firmware looks at the command* (the command is already in the submission queue), so queue depth builds up
instead of commands being refused, and the added time shows in the command's latency.
* **Statistics** per scope: commands admitted, commands delayed, total delay.

This is a controller policy of this crate, not an NVMe feature.  Both buckets of a scope use the same `burst`.
Limits are not part of the live-migration state.
