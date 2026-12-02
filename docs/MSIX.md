# MSI-X

Source: `src/features/msix.rs`.  Tests: `tests/msix_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

MSI-X: the PCIe interrupt capability of the controller (vector table, pending bit array, enable and function
mask), and the delivery of completion interrupts through it.

* [`NVEC`] = 16 vectors.  Admin completions use vector 0, I/O completions the vector their completion queue was
created with (`IV`); a queue created without interrupts (`IEN` = 0) never raises one.  A vector number
outside the table is counted in [`Ssd::msix_bad_vectors`] and dropped.
* **Message control**: `enable` (bit 15) and `function mask` (bit 14) as in the capability structure; the table size
is 16.  Everything is masked at power-on (every vector's mask bit resets to 1) and MSI-X is disabled.
* **Delivery**: while MSI-X is enabled an interrupt for vector `v` becomes a *message* (address, data, time),
recorded in a log the test host drains with [`Ssd::msix_take_messages`].  If the function mask or the vector's mask
bit is set, the **pending bit** is set instead (several interrupts while masked merge into one) and the message goes
out when both masks are clear.  Interrupt coalescing (Set Features 08h) still applies in front of it and now
produces **one message per vector per flush**.
* While MSI-X is **enabled** the NVMe `INTMS` / `INTMC` registers have no effect (the NVMe spec leaves them undefined
for MSI-X): completions are never held back by them.  With MSI-X disabled nothing changes: the old path
(`INTMS`, completions as interrupts) is as before and no message is produced.
* Completions are posted whether or not the interrupt is masked; only the *message* waits.
* The state belongs to the PCIe function: a **controller reset does not touch it**; a power cycle resets it.

No real interrupt reaches anything: "delivery" is the log.  The table, PBA and control register are Rust calls,
not a memory-mapped BAR region.
