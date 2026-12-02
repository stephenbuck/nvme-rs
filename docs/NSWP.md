# Namespace Write Protection (feature `nswp`)

Source: `src/features/nswp.rs`. Set Features / Get Features FID 84h.

- CDW11 bits 2:0 = write protection state (WPS): 0 no protection, 1 write protect, 2 write protect until power cycle,
  3 permanent write protect (cannot be changed back).
- Protected namespaces refuse Write, Write Zeroes, Dataset Management (deallocate), Compare-and-write style commands,
  Zone Append / zone management, KV Store / Delete, Copy, Format NVM, Sanitize that touches the namespace, namespace
  delete and anything else the firmware classifies as modifying (`nswp_denies`), with generic status 20h
  (`NAMESPACE_WRITE_PROTECTED`).  Reads, flush and admin reads still work.
- State survives controller reset and power cycle (WPS 2 reverts to 0 at power cycle); it is held in memory
  (`power_cycle` carries it), **not stored in NOR flash**.
- Identify Controller byte 531 (NWPC) = 7 (all three states); Identify Namespace byte 99 bit 0 (NSATTR) = protected.
- Effects log entries for FID 84h are reported as namespace-inventory-change capable.
- A Persistent Event Log "Set Feature" event is written for each change (see `docs/PEL.md`).

**Unverified**: FID, status code, byte offsets and state numbering are from memory of the specification.
Tests: `tests/nswp_tests.rs`.
