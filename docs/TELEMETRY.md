# Telemetry

`src/features/telemetry.rs`: Get Log Page 07h (Telemetry Host-Initiated) and 08h (Telemetry Controller-Initiated). LPA bit 3. Revisions 1.4 and 2.x.

Both pages are a 512 byte header and three data areas of 2, 3 and 2 blocks of 512 bytes (7 blocks + header = one 4 KiB admin transfer;
the log page offset works, so pieces can be read).

| Header field | |
|---|---|
| byte 0 | LID |
| bytes 8-9, 10-11, 12-13 | last block of data area 1, 2, 3 (cumulative: 2, 5, 7; all 0 = no data yet) |
| byte 382 | Host-Initiated Data Generation Number (bumped by every Create) |
| byte 383 | Controller-Initiated Data Available |
| byte 384 | Controller-Initiated Data Generation Number |
| bytes 385-511 | Reason Identifier (ASCII here) |

**Content is vendor specific.** Here it is ASCII `key=value` text padded with zeros: DA1 the summary (reason, time, timestamp, version,
temperature, critical warning, SMART counters, CC / CSTS, reset and doorbell counters), DA2 FTL erase spread, spare, features and the namespace table,
DA3 the newest lines of an event trace (async events, CC.EN, controller resets, shutdowns, Format, Sanitize, namespace changes, self-tests, snapshots). Text that does
not fit is cut (DA3 keeps the newest lines).

* **Host-initiated**: LSP bit 0 (CDW10 bit 8) at offset 0 = *Create Telemetry Host-Initiated Data*: new snapshot, new generation number. Without it the last snapshot is returned unchanged. Before the first Create the page has a header and no data.
* **Controller-initiated**: a snapshot is taken when a critical warning rises or CSTS.CFS is set (bad enable values). *Data Available* becomes 1, the generation number changes. Reading with RAE = 0 clears *Data Available* (the data stays). With AEC bit 10 set a **Telemetry Log Changed** notice (type 2, info 2, log 08h) is raised, masked until the log is read with RAE = 0.

## Gaps
* Snapshots and the trace are RAM only: a power cycle clears them.
* The text format is this crate's own; a host tool that expects a vendor's binary telemetry layout will not decode it. IEEE OUI (bytes 5-7) is 0.
* Only two capture triggers; no Telemetry Host-Initiated *feature* (it is not defined for 1.4 / 2.x here), no data area selection beyond the fixed three, no persistent controller-initiated snapshots across resets of the host driver.

Tests: `tests/telemetry_tests.rs`.
