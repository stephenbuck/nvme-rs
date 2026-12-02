# Identify lists: CNS 16h to 1Ch

`src/features/idlists.rs` (module comment has the byte layouts), dispatch in `fill_identify` (`src/controller/admin.rs`), tests in
`tests/idlists_tests.rs`.  **CNS numbers, layouts and CTRATT bits are from memory of the NVMe specification and unverified**; the Domain
List and the I/O Command Set data structure are the least certain.

| CNS | Structure | Versions | What this controller returns |
|---|---|---|---|
| 16h | Namespace Granularity List | 1.4+ | one descriptor: size and capacity granularity = one block (4 KiB); CTRATT bit 6 |
| 17h | UUID List | 1.4+ | two vendor-specific UUIDs (`idlists::UUIDS`), UUID indexes 1 and 2; CTRATT bit 8 |
| 18h | Domain List | 2.0+ | one domain (id 1): total capacity, unallocated capacity (follows Namespace Management), max endurance group capacity; CDW11 bits 15:0 = first id |
| 19h | Endurance Group List | 2.0+ | one group (id 1); CDW11 bits 15:0 = first id |
| 1Ah | Allocated NSID list, one command set | 2.0+ | like 10h but only namespaces of the CSI in CDW11 bits 31:24; unknown CSI = Invalid Field |
| 1Bh | Command set specific Identify Namespace, allocated NSID | 2.0+ | like 05h, but the namespace need only be allocated (not attached); a managed NSID that is not allocated returns zeros; CSI mismatch = Invalid Field |
| 1Ch | I/O Command Set data structure | 2.0+ | 512 combination vectors; the first ones are the combinations FID 19h can choose (`combinations()`: every command set of the build, the same without compute and SLM when the build has them, NVM alone), the rest are zero |

On 1.4 the 2.0+ values are Invalid Field.

## Gaps

* The endurance group is a list entry plus the logs 09h and 16h (`docs/LOGPAGES.md`).  There are no FIDs 18h / 19h (Endurance Group Event
  Configuration, Predictable Latency), no Delete Endurance Group, and CTRATT bit 3 is **not** set.  Likewise the domain has no
  further structure (no domain-specific attributes beyond the three capacity fields, no Domain-dependent commands).
* The granularity is one block because Namespace Management takes any block count; the attributes dword is 0.
* FID 19h (I/O Command Set Profile) chooses among up to three combinations (`docs/COMPUTE.md` §7b); the choice takes effect at once and is reset by a controller reset.  CNSSID in CDW11 is ignored by 1Ch.
* 18h and 19h treat the CDW11 identifier as "first id returned, inclusive"; the specification may define it as exclusive.
* The UUIDs are not used anywhere else (no UUID Index dependent features, no UUID-selected log pages or vendor commands).
