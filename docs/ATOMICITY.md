# Write atomicity

* **Identify Controller**: AWUN = `AWUN_BLOCKS - 1` (16 blocks, one whole command), AWUPF = `AWUPF_BLOCKS - 1` (0: one
  block), ACWU = `MAX_XFER_BLOCKS - 1` (fused Compare and Write is supported, see below). **Identify Namespace**: NSFEAT bit 1 set, NAWUN / NAWUPF /
  NACWU the same, no atomic boundaries (NABSN / NABO / NABSPF = 0).
* **Write Atomicity Normal** (FID 0Ah, bit 0 = DN, not saveable, resets with the controller).
  * DN = 0 (default): a Write command is stored in one step without yielding. Other commands (reads, compares, ...) see all
    of it or none of it, and a power loss leaves all of it or none of it (the write is stored the moment the firmware
    commits it; before that it has no effect).
  * DN = 1: blocks of a multi-block Write are stored one at a time, yielding to the other tasks in between. A concurrent read can
    see some blocks new and some old, and a power loss in the middle leaves a prefix of the write. A one-block Write is
    never torn (hence AWUPF = 1 block).
* Applies to Write. Write Zeroes, Copy and Dataset Management are not split under DN = 1.

The tests cut the power at the k-th flash operation of the write (`Media::arm_cut`): that program is torn, the later ones are undone,
then the drive is power-cycled.  With DN = 0 mount drops the incomplete write group (all or nothing); with DN = 1 the blocks before the
cut stay.

Tests: `tests/atomicity_tests.rs`.

## Fused Compare and Write

`Ssd::compare_and_write(nsid, lba, n, cmp_addr, write_addr) -> (compare status, write status)` submits a Compare (FUSE = 1) and
a Write (FUSE = 2) back to back on I/O queue 1 (`submit_fused_half` submits single halves, for tests of malformed pairs).
Identify Controller: FUSES bit 0 (byte 522), ACWU (byte 532); Identify Namespace: NACWU (byte 44).  These are the crate's
reading of the layout, from memory.

* The dispatcher gives both halves to one worker.  The pair takes a lock (`fused_hold`) that holds other write-class commands
  (Write, Write Zeroes, Write Uncorrectable, Trim, Copy) off, waits for writes already past the lock check (`wr_active`) to
  finish, then runs the Compare and, only if it succeeded, the Write.  Reads are not held.
* Failed Compare: the Compare's own status (Compare Failure, SCT 2 / SC 85h) and the Write completes with Command Aborted
  due to Failed Fused Command (SC 0Ah) without running.  The same status goes to the Write when the Compare fails for any
  other reason (Access Denied, media error).
* A pair that is not a Compare followed by a Write of the same namespace, LBA and length: Invalid Field on the first half, Failed Fused
  Command on the second.  A first half with no second half behind it, or a second half with no first: Missing Fused Command (SC 0Bh).
* Opal locking applies to each half as to any command (the Compare needs read-unlocked, the Write write-unlocked).
* The PCIe (pciem) transport refuses commands with FUSE bits (Invalid Field); fabrics (TCP / RDMA) do not support fused commands.
* Power loss: the lock is released when the worker is dropped; the Write is as atomic as any single Write (see above).

Tested only in the simulator.  The tests show that dropping the lock or running the Write after a failed Compare is caught; **they
do not show that the drain of already running writes is needed**: in the simulator a write's data lands at one instant, so removing the
drain changes nothing the tests can see.  It is kept for the timing of a real media.
