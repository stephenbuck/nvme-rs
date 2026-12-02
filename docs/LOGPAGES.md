# Further log pages: 09h, 0Ah, 0Bh, 0Ch, 0Fh, 10h, 11h, 13h, 14h, 15h, 16h, 18h, 19h

`src/features/logpages.rs`, dispatched from `fill_log_page` (`src/controller/admin.rs`), tests in `tests/logpages_tests.rs`.  (0Eh LBA
Status Information is in `docs/LBASTATUS.md`.)

**Every page is written in place into the PRP pool page that Get Log Page DMAs from; none allocates** (`log_pages_stay_off_the_heap` counts
allocations on the firmware tasks while each page is read; an injected `vec!` makes it fail).  The one value that needs `&self` state first
(the SMART values for 09h / 10h) is read before the page is borrowed.

**LIDs, layouts and field offsets are from memory of the NVMe specification and unverified.**  The drive has one domain (id 1), one
endurance group (id 1), one NVM set (id 1), four ANA groups (ids 1-4, Optimized at start).  LSI = CDW11 bits 31:16, LSP = CDW10 bits 11:8.

| LID | Page | Versions | What it holds |
|---|---|---|---|
| 09h | Endurance Group Information (512 B) | 1.4+ | critical warning, spare, used (as SMART), endurance estimate (P/E limit x capacity), data units read / written, **media units written (flash page programs)**, host commands, media errors, error log entries, total and unallocated capacity.  LSI must be 1, else Invalid Field |
| 0Ah | Predictable Latency Per NVM Set (512 B) | 1.4+ | status 0 (no window; Predictable Latency Mode does not exist here) and the set id.  LSI must be 1 |
| 0Bh, 0Fh | Predictable Latency / Endurance Group Event Aggregate | 1.4+ | an empty list (count 0): no events are ever raised |
| 0Ch | Asymmetric Namespace Access | 1.4+ | change count, one entry per group that has namespaces (state per controller, `docs/ANA.md`) and, unless LSP bit 0 (return group descriptors only) is set, the NSIDs of the active namespaces |
| 10h | Media Unit Status | 2.0+ | one media unit per NAND channel: domain, group, set, capacity adjustment 100 %, spare and used (the same for every unit), one channel each |
| 11h | Supported Capacity Configuration List | 2.0+ | one configuration with one group and one set: capacity, spare (the over-provisioned flash).  LSI (domain) 0 or 1 |
| 13h | MI Commands Supported and Effects (1 KiB) | 2.0+, `mctp` | a dword per MI opcode 00h-0Ch: supported, and "controller capability change" for Configuration Set, VPD Write, Reset and Shutdown |
| 1Ah, 1Bh | Reachability Group / Association | 2.1+ | built from the ANA groups (one association); layouts guessed, see `docs/ANA.md` |
| 14h | Command and Feature Lockdown | 2.0+ | count, then 8-byte entries (scope, object, interface mask) of what the Lockdown command prohibited |
| 15h | Boot Partition | 2.0+ | LID, BPINFO (0) and two partition sizes (0): **there is no boot partition** |
| 16h | Rotational Media Information (512 B) | 2.1+ | the group id and zeros: flash has no spindles.  LSI must be 1 |
| 18h | Management Address List | 2.1+, `mctp` | the MCTP endpoint id once the bus owner has assigned one (none before) |
| 19h | Power Measurement | 2.1+ | per power state: maximum power (mW), a **modelled** power (the maximum while commands are in flight, a quarter of it when the current state is idle) and residency (ms) |

## Gaps

* Nothing here is measured or event driven: the event aggregates never fill, the ANA state changes only when set by hand (`docs/ANA.md`), no asynchronous event is raised for
  any of these pages, the power is a model.
* ANA is a log only: Identify Controller (ANACAP, ANATT, ANAGRPMAX, NANAGRPID) and Identify Namespace (ANAGRPID) do not mention it, so a
  host has no reason to read it.  The same for the endurance group (CTRATT bit 3 is not set; the group exists as the 19h Identify list and the 09h / 16h logs), NVM sets (no CNS 04h, CTRATT
  bit 1 not set) and Predictable Latency Mode (CTRATT bit 4 not set, no FIDs 13h / 14h).
* 15h and 16h report that there is nothing (no boot partition registers, no BPINFO / BPRSEL / BPMBL).
* Offsets of the lockdown log entries, the management address descriptors and the power measurement log are this crate's own reading and the
  least certain.
