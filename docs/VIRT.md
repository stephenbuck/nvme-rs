# Virtualization management

Source: `src/virtualization/virt.rs`.  Tests: `tests/virt_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

NVMe virtualization enhancements: a primary controller that manages secondary controllers and their resources.

**Model.**  The controller (CNTLID 0) is the *primary*.  The subsystem also has [`NSEC`] *secondary controllers*
(CNTLID 1..=NSEC, virtual functions).  Two kinds of resources are shared out:

| | total flexible | max per secondary | granularity | primary's private |
|---|---|---|---|---|
| VQ (queue) | 16 | 8 | 2 | 4 |
| VI (interrupt) | 8 | 4 | 1 | 5 |

What exists: Identify **Primary Controller Capabilities** (CNS 14h), Identify **Secondary Controller List**
(CNS 15h), the **Virtualization Management** command (admin 1Ch), the Controller List (CNS 13h) and Namespace
Controller List (CNS 12h) naming the secondaries, and **Namespace Attachment** to secondary controllers.

**Virtualization Management** (CDW10: ACT 3:0, RT 10:8 (0 = VQ, 1 = VI), CNTLID 31:16; CDW11: NR 15:0):

* ACT 1 *Primary Controller Flexible Allocation*: the primary takes NR flexible resources (replacing what it had).
* ACT 8 *Secondary Controller Assign*: the offline secondary `CNTLID` gets NR resources (replacing what it had; 0
releases them).  NR must be a multiple of the granularity and at most the per-secondary maximum, and fit what is
free.  DW0 returns the number assigned.
* ACT 9 *Secondary Controller Online*: needs at least 2 VQ (the admin queue pair and one I/O queue pair) and 1 VI
assigned, else *Invalid Secondary Controller State*.
* ACT 7 *Secondary Controller Offline*.  Assigned resources stay assigned while offline.

**Gaps (large).**  A secondary controller here is a **record**, not a controller: it has no registers, no queues and
executes no commands, so no host can actually use one.  The primary's own queue and vector limits are not derived
from what it was allocated.  Namespaces attached to a secondary only show up in the Identify lists.  A controller
reset of the primary does not touch the secondaries; a power cycle returns everything to the defaults (all offline,
nothing assigned).  Layouts and status codes (1Fh..22h) are from memory.
