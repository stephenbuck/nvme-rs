# Device Self-test

`src/features/selftest.rs`: admin opcode 14h and the Device Self-test log (LID 06h). OACS bit 4, EDSTT (Identify bytes 316-317, minutes),
DSTO = 1 (one test at a time for the whole controller). Revisions 1.4 and 2.x.

| | |
|---|---|
| Start | CDW10 STC = 1 short, 2 extended; NSID FFFFFFFFh = controller, or an attached NVM namespace (others: Invalid Namespace). Other STC values: Invalid Field. |
| Busy | A test is running: status 1/1Dh *Device Self-test in Progress* (value from memory). A Sanitize is running: *Sanitize in Progress*. |
| Abort | STC = Fh. Nothing running: success, no log entry. |

**Short test** (about 10-15 ms of simulated time), three segments: (1) the temperature is below the critical temperature,
(2) NOR persistence works (a flush) when NOR is attached, (3) read-verify of `SELFTEST_SAMPLE` (16) evenly spread blocks of each namespace.
**Extended test**: segments 1 and 2, then a read-verify of every mapped block (and every block marked uncorrectable), throttled to
`SELFTEST_PER_LBA_NS` per block (10 us, so about 60 ms for the whole default namespace; EDSTT says 1 minute). Host I/O runs alongside.

A block fails when a read cannot return it (Write Uncorrectable marked it, or the ECC gave up): status 7 *completed, segment failed*, segment 3, the
failing NSID, the LBA relative to the namespace, SCT 2 / SC 81h. A hot sensor fails segment 1 (SC 06h), a NOR flush error segment 2.

**Aborts.** The Abort STC (status 1), controller reset (2), deletion of the namespace under test or of any namespace
for a controller-wide test (3), Format NVM (4), starting a Sanitize (1: the specification has no code for it). A power cycle ends the test without a record.

**Log page** (564 bytes): byte 0 current operation (0 / 1 / 2), byte 1 percent complete (6:0), then 20 entries of 28 bytes, newest first:
byte 0 status << 4 | test code, byte 1 segment, byte 2 valid bits (NSID, FLBA, SCT, SC), bytes 4-11 power-on hours, 12-15 NSID, 16-23 FLBA, 24 SCT, 25 SC.
Unused entries read `F0h`. Percent complete is 0 at the start, 5 after segment 1, 10 after segment 2, then rises with the scan (never 100: the
operation ends instead).

Host API: `self_test_start(extended, nsid)`, `self_test_abort()`, `self_test_log()`.

## Gaps
* The log is RAM only: **a power cycle clears the results** (a real drive keeps them in non-volatile storage).
* The tests check what this model can check: the sensor reading, NOR flush and media reads. There is no DRAM pattern test, no DMA loopback and no NAND program/erase test.
* Segment numbers, status codes and the *in progress* status value are from memory of the specification.
* No per-namespace concurrency (DSTO says one at a time), no vendor-specific test code (Eh/Fh other than abort).

Tests: `tests/selftest_tests.rs`.
