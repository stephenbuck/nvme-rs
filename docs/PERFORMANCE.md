# Performance: where the NAND time goes

Measured in the simulator only (`tests/parallel_tests.rs`, `cargo test --release --features sim --test parallel_tests -- --nocapture`).  The NAND model has 2 channels x 2 dies, `T_READ` 50 us, `T_PROG` 400 us, `T_ERASE` 3 ms, 400 MB/s per channel.  The numbers say how well the *firmware and the model* keep the dies busy; they are not predictions for real flash, a real controller or a host.

## How time works here

`Nand::read/program/erase` do not suspend: they take the time an operation is issued and return when it finishes, keeping a "busy until" time per die and a booking schedule per channel.  So dies work in parallel when the FTL spreads writes over them, and the media lock (`MediaCell`) is never held across a real wait: there is no lock convoy in the simulator.  (A real asynchronous driver does suspend inside a media call; the lock would then serialise those calls, see `MEDIA.md`.)

## Changes made

* **Channel schedule.**  The channel used to be one "busy until" time.  A program queued behind a busy die booked its transfer far in the future and made the *other* die on the channel wait for it.  Each channel now keeps a fixed-size list of booked transfers and an operation takes the first gap that fits.  Effect on the 4 KiB figures: random read QD8 44.0k -> 53.4k IOPS, random write QD8 6.2k -> 6.8k IOPS.  Test: `a_queued_transfer_does_not_block_the_other_die_on_the_channel`.
* **Erase waits for what it depends on.**  A garbage-collection erase used to wait for the latest program on any die (`prog_done`).  It now waits for the relocated copies and for the programs that replaced pages of that block (`Blk::dep`).  The power-loss rule is unchanged (an old copy outlives its replacement); the erase just no longer waits for unrelated writes.  Throughput effect small; erase gaps fell by about a third.

## Figures (current)

| workload | result |
|---|---|
| 4K random read QD1 / QD8 / QD31 | 14.5k / 53.4k / 53.4k IOPS |
| 4K random write QD1 / QD8 / QD31 | 10.3k / 6.8k / 6.8k IOPS |
| 128K sequential read QD8 | 213 MB/s |
| 128K sequential write QD1 / QD8 | 20.8 / 13.2 MB/s |

Die ceiling for 4K writes is about 9.7k IOPS (4 dies, 410 us each).  The FTL alone reaches 96% of it; the FTL behind a model of the write buffer 8.7k IOPS.

## Tried and dropped

* **Send each write to the die that is free soonest** instead of round-robin: random write QD8 fell from 6.2k to 4.9k IOPS.  Reverted.
* A 4x larger write buffer and no checkpoints: no change.

## Open

* **Random write QD8 and QD31 stay about 30% below the die ceiling.**  The dies are busy about 75% of the time; the rest is a few hundred idle gaps of 2-5 ms that line up with garbage-collection runs, and erases (3 ms each).
* **128K sequential write gets slower with queue depth** (QD1 20.8, QD8 13.2 MB/s, against about 40 MB/s possible), with dies 36-57% busy.  Not explained yet.  Candidates: the write buffer (128 pages) is exactly QD8 x 16 pages, so a command waits for slots; the atomic multi-block path; interplay with background GC.
* **Not built:** multi-plane and cache program/read (would raise the die ceiling), program/erase suspend (reads would not wait behind a 3 ms erase), per-die queues in front of the FTL, firmware stages on several cores (see `MULTICORE.md`).
* Ideas from the DeepFlash and PipeSSD papers (short lock hold, order-by-queue instead of locks, sharded translation) matter on a multi-core target with a real, blocking media driver; the simulator cannot show them.
