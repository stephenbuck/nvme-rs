# Host Memory Buffer (cargo feature `hmb`, default on)

Source: `src/hw/hmb.rs`, tests `tests/hmb_tests.rs`. Layouts from memory, **unverified**.

- Identify Controller: HMPRE = 64 KiB, HMMIN = 16 KiB (4 KiB units in the fields).
- Set Features FID 0Dh: CDW11 EHM / MR, CDW12 HSIZE (pages), CDW13/14 descriptor list address, CDW15 descriptor count (<= `MAX_DESCRIPTORS`).
  Descriptor = BADD u64, BSIZE u32 (pages), 4 reserved bytes; the sizes must add up to HSIZE.
- Errors: too small / zero or too many descriptors / unaligned / outside host memory / sizes mismatch -> Invalid Field;
  enabling with a *different* configuration while enabled -> Command Sequence Error (same configuration: no-op).
- Get Features returns EHM and, with a data pointer, the 16-byte HSIZE / HMDLLA / HMDLUA / HMDLEC structure.
- A controller reset takes the buffer away; the host sets it up again. With MR and the same layout the contents are kept.

## What the firmware does with it
A direct-mapped **map cache** of 8-byte slots (LBA+1 : u32, generation : u32) lives in the real host bytes, so tests can inspect it.
Writes update slots, reads look them up (hit / miss counted). Needs bus mastering when `pcie` is on (otherwise skipped, counted in `errors`).
The FTL keeps the whole map in controller DRAM, so the cache only **shadows** it: it never changes command latency.

API: `hmb_enable`, `hmb_disable`, `hmb_get`, `hmb_info`, `hmb_stats`, `hmb_slot`.
