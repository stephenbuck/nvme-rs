# Timing calibration profiles

Cargo features `profile-970pro` and `profile-zn540` (mutually exclusive) replace four constants in `src/config.rs`.
Each turns on `timing-model`: without that feature every modelled delay is 0 (docs/TIMING_REMOVAL.md).
The numbers come from the published presets of the NVMeVirt project (GPL-2.0; only the figures are used, no code), recalled from memory.

| constant | default | profile-970pro | profile-zn540 |
|---|---|---|---|
| `T_READ_NS` | 50 000 | 35 760 | 50 000 |
| `T_PROG_NS` (per page) | 400 000 | 23 125 | 23 375 |
| `CHANNEL_MBPS` | 400 | 800 | 450 |
| `HOST_LINK_MBPS` | 3500 | 3360 | 3050 |

Caveats
- The profile program times are *amortised per 4 KiB page*; this model programs one page at a time, with no one-shot or multi-plane programs, so
  the figure stands in for a whole-wordline program divided by its pages.
- `OP_PERCENT`, geometry and queue sizes are unchanged.
- The test suite assumes the default timings; only the default set was run.
- Nothing here was measured against a real drive.
