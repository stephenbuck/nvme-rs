# Doorbell Buffer Config

Source: `src/features/dbbuf.rs`.  Tests: `tests/lbastatus_dbbuf_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

Doorbell Buffer Config (admin 7Ch): shadow doorbells and EventIdx.

The host gives the controller two page-aligned host-memory pages: the **shadow doorbell buffer** (PRP1) and the
**EventIdx buffer** (PRP2).  Both use the doorbell register layout with a stride of 8 bytes per queue pair: queue `y`'s
SQ tail at `8y`, its CQ head at `8y + 4` (queue 0 is the admin pair).

With the buffers configured the host writes every new SQ tail / CQ head into the shadow page and rings the real
doorbell only when `need_event(EventIdx, new, old)` says the controller asked for it,
`(u16)(new - event - 1) < (u16)(new - old)` (the same test Linux's `nvme_dbbuf_need_event` uses).  The controller
keeps the EventIdx entries up to date: after it fetches an SQ entry it sets that SQ's EventIdx to its new head (so a
controller that has caught up wants a real doorbell for the next command, and a busy one does not); after it posts a
completion it sets the CQ's EventIdx to the tail minus one (so the host rings when it has consumed the last entry).

On success the controller writes the current tails/heads of all queues into both pages (the spec has the host clear
them; the controller's values equal that for a fresh queue).  A controller reset disables the buffers.

**Modelling note**: commands reach the firmware through an in-memory channel rather than a real SQ ring, so a
skipped doorbell does not delay a command (a real controller would find it by polling the shadow tail).  What this
models faithfully is the shadow/EventIdx *memory contents* and the *count of real doorbell writes* the host would
have made (`DbBufStats`).  Real MMIO doorbell writes through `reg_write32` are unaffected.

Host API: `dbbuf_config`, `dbbuf_stats`.  The spec layout and OACS bit 8 are from memory and unverified.
