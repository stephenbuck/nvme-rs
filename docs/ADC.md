# ADC temperature sensing

`src/hw/adc.rs`. A sampling task reads an ADC channel, converts it to kelvin and feeds the NVMe temperature
reporting. **Verified only against the stand-in crates and the simulated ADC in this sandbox. No real Embassy HAL,
no board, no real sensor.** The `AdcChannel` impl for a real HAL (snippet in the module docs) is untested.

## Data path

```text
ADC channel --8 conversions--> drop min/max, average --> code_to_kelvin --> moving average (4)
   every 100 ms                                              |  rail / implausible -> fault logic
                                                             v
        Composite Temperature + Sensor 1 (SMART), over / under thresholds, Async Event,
        Warning / Critical Composite Temperature Time (SMART)
```

Without an ADC task nothing changes: the temperature is the old load model (35 C + 2 K per command in flight).
Priority is: `nvme_set_temperature` test override, then a fresh healthy ADC reading, then the load model.

## Sensors

| `TempSensor` | Equation |
|---|---|
| `DieDiode { vref_mv }` (RP2040 / RP2350 on-die diode) | `T[C] = 27 - (V - 0.706) / 0.001721`, `V = code * vref / codes` |
| `Ntc { r_fixed, r0, t0_mk, beta, ntc_low_side }` | Beta model `1/T = 1/T0 + ln(R/R0)/B`, divider orientation selectable |

`AdcConfig { sensor, codes, trim_mk }`: `codes` is 4096 for 12 bit, `trim_mk` is a one-point calibration offset.
`ln` is implemented in the crate (no libm in `no_std`). Constructors: `AdcConfig::rp2040_die(3300)`,
`AdcConfig::ntc_10k()`.

## Filtering and faults

- 8 conversions per update ([`ADC_OVERSAMPLE`]), lowest and highest dropped, 4 update moving average: a single
  glitching conversion does not move the result (tested).
- A code within 16 of either rail (shorted / open sensor), a temperature outside 200-450 K, or fewer than half
  the conversions succeeding is a bad update. Three bad updates in a row declare the sensor faulty: the reading is
  ignored (fallback to the load model), `adc_faulted()` is true, `AdcStats::fault_events` counts it. The first good
  update clears the fault and restarts the filter.
- A reading older than 1 s (the task stopped) is ignored the same way.
- A faulty sensor does **not** raise a critical warning: the SMART log then shows the load model value, which is
  a plausible-looking number. A real product should decide whether to fail safe (assert the temperature warning)
  or report the fault through a vendor log page.

## NVMe integration

- **Set / Get Features 04h**: TMPSEL 0 (composite) and 1 (sensor 1), THSEL 0 (over) and 1 (under). Both
  selectors read the same measurement. Defaults: over = WCTEMP (343 K), under = 0 (off). TMPSEL > 1 or THSEL > 1 is
  Invalid Field. Get takes the selectors from CDW11 (same bit positions as Set).
- **Critical Warning bit 1** asserts when any over threshold is exceeded or any under threshold is undershot, and
  clears only `TEMP_HYST_K` = 2 K inside both, so noise at the threshold does not make the bit (and the event)
  flap. The health check runs after every update, so the Async Event is raised without any I/O.
- **SMART log**: bytes 192-195 Warning Composite Temperature Time (WCTEMP <= T < CCTEMP) and 196-199 Critical
  Composite Temperature Time (T >= CCTEMP), in minutes, persistent across `power_cycle`. Only accumulated while
  the sampling task runs.

## Host / test API

`adc_temp_task(adc, cfg)`, `drive_with_adc(adc, cfg, body)`, `adc_temperature()`, `adc_faulted()`, `adc_stats()`;
`SimAdc` (shared handle: `set_kelvin`, `set_noise`, `set_stuck`, `set_fail`, `inject_once`, `reads`).

## Assumptions and gaps

- **From memory, unverified:** SMART byte offsets 192 / 196 and the time ranges of the two counters; that Get
  Features 04h takes TMPSEL / THSEL from CDW11; the minutes unit.
- `async fn` in the `AdcChannel` trait is not dyn compatible, so there is no ready made `#[embassy_executor::task]`
  (tasks cannot be generic); write one with your concrete channel type. `tasks::spawn_all` does not start it.
- One sensor only. No thermal throttling, no shutdown at CCTEMP, no Host Controlled Thermal Management.
- The sampling task is volatile: after `power_cycle` start it again on the new `Ssd`.
- The die-diode formula ignores the part to part offset (use `trim_mk`); the NTC model is Beta, not Steinhart-Hart.
