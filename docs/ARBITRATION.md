# Arbitration and interrupt vector config

Source: `src/features/arb.rs`.  Tests: `tests/arb_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

Command arbitration across the I/O submission queues (Set Features 01h, CC.AMS).

Submitted commands wait in one FIFO per SQ.  When a firmware worker is free the arbiter picks the next SQ to take a
command from:

* **Round robin** (CC.AMS = 0): the queues take turns, each for up to `2^AB` commands per turn (`AB` = Arbitration
Burst, FID 01h bits 2:0; 7 = no limit, a queue is drained before the next gets a turn).  Queue priorities are
ignored.
* **Weighted round robin with urgent priority class** (CC.AMS = 1, advertised in CAP.AMS bit 17): SQs with priority
*urgent* (QPRIO 00b) are served first, strictly, round robin among themselves; the *high*, *medium* and *low*
classes (QPRIO 01b, 10b, 11b) then share what is left in the ratio `HPW+1 : MPW+1 : LPW+1` commands per round
(FID 01h bits 31:24, 23:16, 15:8), round robin with the same burst inside each class.

The admin queue is not arbitrated (it has its own task and is always served first).  Per queue order is always FIFO.
A controller reset or a change of CC.AMS restarts the arbiter state.  Not modelled: weighted classes that are empty
do not donate their unused credits; an empty class simply gives up the rest of its turn.

`arb_order` returns the sequence of queue ids commands were taken from (the last 8192 of them) and `arb_served`
the per-queue totals, so tests and the host can see what the arbiter did.


## Queue pairs

`MAX_IO_QUEUES` is 16 (QIDs 1..=16), each pair with its own priority class (QPRIO in Create I/O SQ).  MSI-X has `MAX_IO_QUEUES + 1` vectors (vector 0 for the
admin queue, one per I/O queue pair).  `create_io_queue_pairs(&[(qid, entries, prio)])` creates several pairs and reports the index of the first failure.
The shell command `queues` lists each SQ with its class, commands outstanding and commands served.  A secondary controller (SR-IOV) offers the I/O queue pairs
it was assigned (VQ resources minus the admin pair).  Tested: 16 pairs in four classes, urgent first, high / medium / low in the configured ratio, queue 17 refused.
