# Host Behavior Support (feature `hbs`)

Source: `src/features/hbs.rs`. Set Features / Get Features FID 16h, a 512-byte data buffer.

| Byte(s) | Field |
|---|---|
| 0 | ACRE, advanced command retry enable (0/1) |
| 1 | ETDAS, extended telemetry data area 4 supported (0/1) |
| 2 | LBAFEE, LBA format extension enable (0/1) |
| 4-5 | HDISNS, host disable of non-supported namespaces |

Values above 1 for the single-byte flags, or non-zero bytes elsewhere that this model does not know, are Invalid Field.
Get Features returns the stored buffer.  The buffer is reset to zeros at controller reset.

**This is storage and validation only**: none of the host-selected behaviours change what the controller does
(no command retry delay, no extended telemetry, no LBA format extension, no namespace hiding).  Layout from memory,
unverified.  Tests: `tests/hbs_tests.rs`.
