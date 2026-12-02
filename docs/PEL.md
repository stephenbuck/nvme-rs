# Persistent Event Log (feature `pel`)

Source: `src/features/pel.rs`. Get Log Page LID 0Dh, LSP in CDW10 bits 14:8; Identify Controller LPA bit 4.  The full table of
header fields and event layouts is in the module header of `src/features/pel.rs`.

- **Events** (24-byte header + data): SMART snapshot (01h, at power-on only), firmware commit (02h), timestamp change (03h),
  power-on / reset (04h), namespace change (06h: create, delete, attach, detach), format start / completion (07h, 08h),
  sanitize start / completion (09h, 0Ah), Set Feature (0Bh), thermal excursion (0Dh).  Not generated: hardware error (05h),
  telemetry created (0Ch), vendor specific.  Only successful commands leave events.
- **Reading**: LSP 1 establishes a context and freezes the log (header counts, length, events); LSP 0 reads the frozen log
  at any offset; LSP 2 releases (harmless without a context).  Reads over 4 KiB are assembled one pool page at a time
  while being DMAed out (no heap buffer).  `Ssd::pel_snapshot()` does the establish / read / release cycle.
- **Store**: 64 KiB.  Without a context a full store drops the oldest events and bumps the generation number; with a
  context the new events are lost and counted (`pel_lost`).
- **Persistence**: survives controller reset and `power_cycle` (a power-on event is added), the context does not.
  **Not stored in NOR flash**, so a loss of the whole controller state loses the log.
- Sanitize completion is written lazily (when the log is next read or another event arrives) but stamped with the time the
  sanitize ended.  Events carry the timestamp the command started with.

**Unverified**: all layouts, event numbers and field offsets are from memory of the specification; this crate's event data
layouts are its own.  Tests: `tests/pel_tests.rs`.
