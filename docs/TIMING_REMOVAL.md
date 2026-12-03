# Removing the simulated timing model

The emulator used to model how fast a drive would be: NAND tR / tPROG / tBERS, die and channel busy timelines, DMA and link
bandwidth, firmware fetch and completion costs, compute / SLM / KV / ZNS engine costs, NOR program and erase times, transport
wire times, and spec-visible waits (CSTS.RDY time, controller reset, firmware activation, self-test pacing, link retrain, PMR
ready, boot partition read, OTP blow, thermal throttling penalty, read-recovery time, power-state exit latency).

That model is gone.  The virtual clock (`src/sim.rs`) stays, and so do the **functional timers**: keep-alive, the watchdog,
APST idle timers, interrupt coalescing, NOR flush deadlines, ADC sampling, LED blink, timestamps, the rate limiter and
background polling.  The UART keeps its frame timing: baud-rate mismatch detection is a function of it.

This page records what removing the model gained, measured on the same machine (8-thread Intel i7-8550U, Linux) with the same
commands before and after.

## How it was measured

| what | command |
|---|---|
| test suite | `cargo test --release --features sim --no-run`, then `/usr/bin/time -v cargo test --release --features sim --no-fail-fast` |
| simulated workloads, timer work, NVMe/TCP latency | `just bench-timing` (`src/bin/timing_bench.rs`) |
| RP2350 firmware size | `cargo build --release` in `boards/pico2`, then `arm-none-eabi-size` |

`sim::stats()` counts what the simulator does: **alarms** are timer registrations in the future, **jumps** are moves of the
virtual clock to the next alarm, **polls** are polls of the root future.  `workload::run` reports both the virtual speed (what
the model says the drive does) and the wall-clock speed (what the emulator itself does on the host).

## Baseline: the timing model (commit 5f22b7f)

### Test suite

| | |
|---|---|
| wall time | 51.8 s |
| CPU time | 49.9 s user + 25.5 s system |
| suites / tests | 113 / 1138, all pass |
| sum of in-binary test time | 49.1 s |

Slowest suites (seconds inside the test binary): `atomicity_tests` 8.24, `zns_persist_tests` 5.79, `identify_heap_tests` 5.32,
`kv_persist_tests` 3.95, `shell_ext_tests` 2.76 (since renamed `shell_command_tests`), `ssd_tests` 2.12, `led_tests` 1.93 (since removed), `powersafe_tests` 1.78, `watchdog_tests` 1.26,
`rot_tests` 1.19, `parallel_tests` 1.18, `nandctl_tests` 1.13.

### Simulated workloads

| workload | cmds | virtual IOPS | wall ms | wall IOPS | alarms/cmd | jumps/cmd | polls/cmd |
|---|---:|---:|---:|---:|---:|---:|---:|
| 4K random write QD1 | 20000 | 6745 | 290.0 | 68957 | 10.83 | 4.01 | 8.01 |
| 4K random write QD8 | 20000 | 6676 | 359.3 | 55669 | 65.38 | 3.86 | 7.84 |
| 4K random read QD1 | 20000 | 14433 | 336.0 | 59529 | 6.99 | 4.99 | 9.00 |
| 4K random read QD8 | 20000 | 51668 | 470.0 | 42549 | 67.98 | 4.74 | 8.77 |
| 64K sequential write QD4 | 4000 | 225 | 212.4 | 18829 | 34.65 | 4.13 | 8.13 |
| 64K sequential read QD4 | 4000 | 4094 | 875.0 | 4571 | 3370.49 | 27.00 | 61.00 |

### NVMe/TCP over loopback, QD1 4 KiB, real time

| media | op | p50 us | p99 us | IOPS |
|---|---|---:|---:|---:|
| RAM disk (`nvmf-server`) | write | 874 | 1445 | 1121 |
| RAM disk (`nvmf-server`) | read | 882 | 1510 | 1096 |
| NAND model | write | 877 | 1488 | 1111 |
| NAND model | read | 1034 | 1945 | 930 |

### RP2350 firmware (`boards/pico2`)

| text | data | bss |
|---:|---:|---:|
| 335840 | 0 | 103088 |

## Step 2: the model behind a feature, off

Every modelled delay was `config::model(ns)`: `ns` with the `timing-model` feature, 0 without it.  The `profile-970pro` and
`profile-zn540` features turn it on.  With the feature on, the build and all 1138 tests are as before.

Without it, 73 tests need the model (they measure modelled speed, or use modelled time to put a command in flight, to tear a
NAND operation at a cut, or to hold the compute engine busy); they are ignored without the feature until step 3 rewrites or
deletes them.  `led_tests` was deleted; `pi_tests` waited for a sanitize in a loop that never yielded and now sleeps 100 us per
check.

### Test suite

| | model | no model | change |
|---|---:|---:|---:|
| wall time | 51.8 s | 36.0 s | -31 % |
| CPU time (user + system) | 75.4 s | 52.7 s | -30 % |
| tests run | 1138 | 1061 (+73 ignored, `led_tests` gone) | |

Part of the drop is the tests that no longer run: `atomicity_tests` (8.2 s to 1.9 s) and `zns_persist_tests` (5.8 s to 2.5 s)
lost their time-offset power-cut sweeps.  Others got faster with the same tests: `identify_heap_tests` 5.3 s to 1.3 s.

### Simulated workloads, both builds, median of 3 interleaved runs

| workload | wall IOPS model | wall IOPS no model | change | alarms/cmd | jumps/cmd | polls/cmd |
|---|---:|---:|---:|---:|---:|---:|
| 4K random write QD1 | 61763 | 74770 | +21% | 10.83 / 3.85 | 4.01 / 0.00 | 8.01 / 6.00 |
| 4K random write QD8 | 48694 | 91157 | +87% | 65.38 / 1.36 | 3.86 / 0.00 | 7.84 / 2.13 |
| 4K random read QD1 | 52132 | 57964 | +11% | 6.99 / 0.00 | 4.99 / 0.00 | 9.00 / 7.00 |
| 4K random read QD8 | 38354 | 69380 | +81% | 67.98 / 0.00 | 4.74 / 0.00 | 8.77 / 2.13 |
| 64K sequential write QD4 | 16029 | 18624 | +16% | 34.65 / 1.89 | 4.13 / 0.00 | 8.13 / 2.13 |
| 64K sequential read QD4 | 4278 | 8519 | +99% | 3370.49 / 0.00 | 27.00 / 0.00 | 61.00 / 32.13 |

The virtual clock no longer moves during I/O (0 jumps per command), so virtual IOPS are meaningless without the model.
Single runs vary by about 20 %.  The remaining alarms on writes are the functional background timers (`BG_POLL_NS`).

### NVMe/TCP over loopback, QD1 4 KiB, real time

| media | op | p50 us | p99 us | IOPS |
|---|---|---:|---:|---:|
| RAM disk (`nvmf-server`) | write | 874 → 508 | 1445 → 726 | 1121 → 1935 (+73 %) |
| RAM disk (`nvmf-server`) | read | 882 → 522 | 1510 → 825 | 1096 → 1860 (+70 %) |
| NAND model | write | 877 → 517 | 1488 → 821 | 1111 → 1874 (+69 %) |
| NAND model | read | 1034 → 525 | 1945 → 834 | 930 → 1857 (+100 %) |

What is left of the 0.5 ms is the server's socket polling (`net.rs` sleeps 200 us when idle), not the model.

### RP2350 firmware (`boards/pico2`)

| | text | data | bss |
|---|---:|---:|---:|
| model | 335840 | 0 | 103088 |
| no model | 335308 (-532) | 0 | 103088 |

The constants are 0 but the code that uses them is still there: step 3 deletes it.

## Step 3: the model deleted

The media interface lost its times (no issue time in, no done time out), the firmware path its waits, the write cache became
state instead of time (and was then removed: a write is on the flash when it completes), power cuts tear by operation count, and
the compute engine is an arbitrated queue.  Then the rest went: `config::model`, every modelled-delay constant, the
`timing-model`, `profile-970pro` and `profile-zn540` features and `docs/PROFILES.md`.  What the host sees:

* waits that were deadlines (CSTS.RDY after enable and reset, PMR ready, boot partition read, link retrain, power-state exit,
  firmware activation, OTP programming) complete at once;
* vendor handlers have no busy time (`VendorDone::with_busy` is gone);
* Read Recovery Level and TLER are kept and reported and change nothing: an unrecoverable read fails at once;
* Performance Characteristics (Get Features 1Ch) reports 0 for the read, program and erase times and bandwidths; the Sanitize
  log's block-erase estimate is 1 s.

The 73 tests that needed the model were rewritten (a held media lock, `cs_hold_engine` or `self_test_hold` puts a command in
flight; cuts are counted in operations) or, where they only measured modelled speed, deleted.

### Test suite

| | model | step 2 | model deleted |
|---|---:|---:|---:|
| wall time | 51.8 s | 36.0 s | **18.9 s** (-64 %) |
| CPU time (user + system) | 75.4 s | 52.7 s | **27.7 s** (-63 %) |
| suites / tests | 113 / 1138 | 113 / 1061 (+73 ignored) | 113 / 1134, none ignored |

The suites grew in between (Opal persistence, power-fail sources, vfio-user, NOR partitions), so the last column runs more code
than the first, not less.

### Simulated workloads

| workload | wall IOPS model | step 2 | model deleted | change | polls/cmd |
|---|---:|---:|---:|---:|---:|
| 4K random write QD1 | 68957 | 74770 | 187442 | x2.7 | 8.01 → 3.00 |
| 4K random write QD8 | 55669 | 91157 | 206586 | x3.7 | 7.84 → 1.13 |
| 4K random read QD1 | 59529 | 57964 | 124809 | x2.1 | 9.00 → 4.00 |
| 4K random read QD8 | 42549 | 69380 | 131889 | x3.1 | 8.77 → 1.13 |
| 64K sequential write QD4 | 18829 | 18624 | 51464 | x2.7 | 8.13 → 1.13 |
| 64K sequential read QD4 | 4571 | 8519 | 24045 | x5.3 | 61.00 → 16.13 |

No alarms and no clock jumps per command any more (step 2 still had the background timers firing during writes).  Single
runs vary by about 20 %.

### NVMe/TCP over loopback, QD1 4 KiB, real time

| media | op | p50 us | p99 us | IOPS |
|---|---|---:|---:|---:|
| RAM disk (`nvmf-server`) | write | 874 → 455 | 1445 → 674 | 1121 → 2191 (+95 %) |
| RAM disk (`nvmf-server`) | read | 882 → 463 | 1510 → 616 | 1096 → 2278 (+108 %) |
| NAND | write | 877 → 455 | 1488 → 645 | 1111 → 2233 (+101 %) |
| NAND | read | 1034 → 482 | 1945 → 677 | 930 → 2065 (+122 %) |

The rest of the 0.45 ms was the server's socket polling, measured afterwards; see below.

### Afterwards: the bridge waits on its sockets

With the model gone, a QD1 command cost about 26 us of work and one idle sleep of the bridge.  The client sends its next command
about 20 us after a reply, so the bridge had always just started its 200 us sleep (about 260 us with the kernel's timer slack) and
saw the command only after it (`strace`; latency followed the sleep: p50 430 / 145 / 100 / 28 us for `IDLE_US` 200 / 50 / 10 / 0,
the last one a busy loop).  Now the simulator's paced sleep is a `ppoll` on the bridge's listener and connections, ended the moment
one is ready (`sim::fd_ready`, Linux); the clock moves on by the real time waited.  `just bench-timing net`, 3 runs:

| media | op | p50 us | p99 us | IOPS |
|---|---|---:|---:|---:|
| RAM disk (`nvmf-server`) | write | 423-488 → 37-45 | 581-756 → 91-105 | 2.1-2.6k → 20.7-26.3k |
| RAM disk (`nvmf-server`) | read | 419-495 → 40-41 | 532-945 → 78-98 | 2.1-2.4k → 22.9-23.7k |
| NAND | write | 451-490 → 32-39 | 584-666 → 91-108 | 2.1-2.3k → 24.7-27.1k |
| NAND | read | 432-487 → 43-59 | 579-653 → 106-112 | 2.1-2.3k → 18.8-20.1k |

CPU for the 8000 commands: 2.4-2.8 s → 0.43-0.46 s.

Then the bridge stopped polling for output the controller makes on its own (an AER completion): admin completions and queued PDUs
raise a signal it waits on (`Ssd::tcp_output`), so its idle timer is only a backstop, 2 ms instead of 200 us.  An idle `nvmf-server`
went from 1.5-1.7 s to 0.53 s of CPU in 10 s; QD1 latency stayed at 32-55 us.  `sim::fd_ready` takes any number of waiters: the
vfio-user bridge waits on an eventfd its socket thread rings with each doorbell, instead of polling every 200 us once idle.

### RP2350 firmware (`boards/pico2`)

The board gained services since the baseline (the supervisor, NOR partitions and backings, power fail, Opal persistence), so its
size against the baseline says little.  The last step on its own, same tree before and after:

| | text | data | bss |
|---|---:|---:|---:|
| before the last deletions | 359292 | 0 | 103692 |
| model deleted | 358660 (-632) | 0 | 103412 (-280) |

Most of the model's code went in the earlier step-3 commits, which also added the operation-count cuts and the compute queue.
