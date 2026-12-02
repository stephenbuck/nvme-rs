# Timestamp feature (FID 0Eh)

`src/features/timestamp.rs`. The host sets the controller's wall clock; the controller keeps counting.

* **Set Features** (data buffer, 8 bytes): bytes 0-5 milliseconds (48 bits), the rest ignored. Not saveable
  (Feature Not Saveable).
* **Get Features** (data buffer, 8 bytes): the value *now* = set value + virtual time elapsed since the Set, wrapping at
  2^48 ms; byte 6: bit 0 SYNCH (always 0, the counter never stops), bits 3:1 TSORG (0 = counted from 0 since power-on /
  controller reset, 1 = set by the host). SEL 1 (default) returns 0 and origin 0; SEL 2 / 3 are Invalid Field.
* Before the host sets it the timestamp counts from 0 at power-on. A power cycle or a controller reset (`docs/REGISTERS.md`)
  takes it back there.
* ONCS bit 6 and the Feature Identifiers Supported and Effects log list it, in every revision.
* Host API: `set_timestamp(ms)`, `get_timestamp() -> Timestamp { ms, synch, host_set }`, `timestamp_now()`.

Gap: nothing else in the crate uses the timestamp (error log entries, SMART and the shell show no wall-clock time).

Tests: `tests/timestamp_tests.rs`.
