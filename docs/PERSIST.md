# Persistent features (Set Features Save bit)

Source: `src/features/savefeat.rs` (+ `src/hw/nor.rs` for the flash copy), tests `tests/persist_tests.rs`, `tests/nor_tests.rs`. Field positions from memory, **unverified**.

- **Set Features** with CDW10 bit 31 (SV) stores the value; **Get Features** SEL 2 returns it, SEL 3 returns capabilities (bit 0 saveable, bit 1 namespace specific - never, bit 2 changeable). SEL 1 is still the default.
- **A saved value is what the feature has after every controller reset** (CC.EN 1 -> 0, NSSR, FLR) and after a power cycle. Nothing saved: the default.
- Works **without NOR flash** (kept in controller state that `Ssd::power_cycle` carries over, standing for some other non-volatile store). With NOR attached the structured values also go to flash and the mount overrides.
- Two mechanisms:
  - *Structured*: Arbitration, Power Management, Temperature Threshold, Volatile Write Cache, Interrupt Coalescing, Async Event Configuration, Software Progress Marker.
  - *Replayed Set Features commands*: Keep Alive Timer (the value after rounding), Host Controlled Thermal Management, Interrupt Vector Configuration (one entry per vector), Write Atomicity Normal, vendor features C0h-FFh (the on-set handler runs again at each reset; after a power cycle a vendor feature that is not registered yet is skipped, the entry waits).
- A command that fails (bad field, handler refuses) is not remembered. A later Save replaces the earlier one.
- **Not saveable** (Feature Not Saveable): Number of Queues, Timestamp, APST, Rate Limit, Host Memory Buffer and other features needing a host buffer or an async handler.

Note: the SEL 3 capability bits used to read `0b10` in the Keep Alive and Interrupt Vector handlers; per the (unverified) layout bit 1 is "namespace specific", so they now return bits 0 and 2.
