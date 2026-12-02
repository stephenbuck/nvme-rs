# Power states and Autonomous Power State Transition (FID 0Ch)

Code: `src/features/power.rs`. Tests: `tests/apst_tests.rs`.

## Power states

Identify Controller: `NPSS` = 3 (four states), `APSTA` = 1 (byte 265 bit 0), 32 byte descriptors from byte 2048.

| PS | kind | max power | entry / exit latency |
|---|---|---|---|
| 0 | operational | 9.00 W | - |
| 1 | operational, reduced | 6.00 W | - |
| 2 | non-operational | 0.90 W | 5 ms / 5 ms |
| 3 | non-operational, deep | 0.05 W | 50 ms / 100 ms |

*Power Management* (FID 02h) accepts 0..=3 (bits 7:5, the workload hint, are ignored). The value Get Features returns
is always what the host set. The state the controller is *really* in is `Ssd::power_state_now()`; `power_stats()` adds
the transition count, wake-ups, summed wake latency and per-state residency. PS1 does not throttle anything; the
relative read/write fields are filled in but nothing enforces them.

## APST

Set Features FID 0Ch: CDW11 bit 0 = enable, a 256 byte buffer with entry `n` (8 bytes) for power state `n`:
bits 7:3 ITPS (idle transition power state), bits 31:8 ITPT (idle time before the transition, ms), the rest reserved.
Get Features returns the table in the buffer and the enable bit in dword 0.

* **Idle** = no command outstanding. A parked Asynchronous Event Request does not count.
* After ITPT ms idle in state `n` the controller goes to ITPS; that state's entry runs from that instant, so
  tables chain (0 -> 2 -> 3). ITPS = 0 or ITPT = 0 means no transition.
* A command submitted in a **non-operational** state wakes the controller: it returns to the host's last operational
  state (PS0 if none) and the command waits the **exit latency** of the state it left (the wait overlaps the doorbell
  latency). An operational target (e.g. 0 -> 1) is left without any latency.
* Choosing a non-operational state with Power Management moves the controller there at once; a command wakes it to the
  last operational state chosen.
* Transitions are evaluated lazily and exactly (from when the state was entered); setting the table restarts the
  dwell timer from now. A controller reset turns APST off, clears the table and returns to PS0.

## Differences from the specification / gaps

* Stricter: ITPS must be 0 or numbered *higher* than the entry's own state (no loops); reserved bits must be zero.
* Entry latency is not modelled (transitions are instantaneous); only exit latency is.
* APST cannot be saved (`Feature Not Saveable`); the NOR feature store does not know it.
* Power state descriptors beyond the fields in `PowerStateDesc` (IDLP, IPS, APS, ACTP) are zero.
* No power state affects throughput, temperature or the NAND timing.
* Layouts (Identify bytes, descriptor offsets, table bit positions) are from memory, unverified.
