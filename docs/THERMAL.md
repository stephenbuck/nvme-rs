# Thermal management

Source: `src/features/thermal.rs`.  Tests: `tests/thermal_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

Thermal management: Host Controlled Thermal Management (Set / Get Features 10h) and firmware throttling.

* **HCTM** (`FID 10h`, `CDW11` = TMT1 in 31:16, TMT2 in 15:0, kelvin, 0 = that level off).  Each non-zero value must be
within `MNTMT..=MXTMT` (Identify Controller bytes 324..327; HCTMA bit 0 at byte 322 says the feature exists) and, when
both are set, TMT1 < TMT2.  Not saveable; a controller reset clears it.
* **Levels**: the host level is 2 when the composite temperature is at or above TMT2, 1 at or above TMT1, else 0.  The
controller additionally throttles on its own at WCTEMP (level 1) and CCTEMP (level 2).  The throttle level is the
larger of the two.
* **Throttling** is a per-command penalty on the single firmware core, `PENALTY_NS[level]` (0, 25 us, 100 us), added to
each command's fetch time, so a throttled drive's IOPS drop and latency rises; large transfers are hit less than
small ones, which a real bandwidth throttle would not do.
* **Accounting** (SMART log, bytes 216..232): the number of times the host level rose to TMT1 and to TMT2 (a jump from
0 to 2 counts for both) and the total seconds spent at or above each.  Temperature is sampled when a command is
processed or the log is read, and the sample is taken to hold since the previous one, so a short excursion between
two samples is not seen.

All of this is a model of this crate's own; the SMART field offsets and Identify bytes are from memory and unverified.
