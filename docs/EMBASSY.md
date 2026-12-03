# Embassy conversion: design notes

## 1. Task graph

```
 host code ──submit()──► SQ Channel ──► dispatcher ──► worker[0..8) ──► FTL ──► NAND model
     ▲                    (try_send)     (free-worker     │   ▲
     │                                    handshake)      │   └── DmaSystem::transfer(ch) ─► engine task[ch]
     └── Signal<Cqe> per command id ◄── complete() ───────┘        (FIFO lock, START/IRQ signals)
                                                  background task: GC / wear leveling / refresh
```
* `Ssd::firmware()` joins them all (`join4` of dispatcher, `join_array` of workers,
  `join_array` of DMA engines, bg task). On a real executor, `tasks::spawn_all`
  spawns the same functions as separate tasks.
* `Ssd::drive(body)` = `select(firmware(), body)`: run host code while the firmware
  runs. Dropping the firmware future is a **power loss**.
* Concurrency limit (8 commands) = number of worker tasks; the dispatcher takes a
  free worker *before* popping the SQ, so the SQ fills when all workers are busy.

## 2. Primitive mapping (and why)

| Need | Primitive | Note |
|---|---|---|
| SQ (many senders, one receiver) | `Channel<NoopRawMutex, Sqe, 32>` | host uses `try_send`, so a full SQ = `QueueFull` |
| Idle-worker list | `Channel<usize, 8>` | many producers, never blocks (capacity = workers) |
| Command hand-off | `Signal<Sqe>` per worker | exactly one waiter each |
| Completion "interrupt" | `Signal<Cqe>` per command id | no shared CQ; any task may wait |
| DMA START / IRQ lines | `Signal<()>` per channel | driver waits on IRQ, engine waits on START |
| DMA channel queue | `sync::FifoLock` | `embassy_sync::Mutex` keeps ONE waker, so several waiters ping-pong; ticket lock + `MultiWakerRegistration` is FIFO |
| Firmware CPU serialisation | `Cell<u64> busy_until` timeline | same trick as the NAND die timelines; no lock needed |
| Background kick | `Signal<()>` | coalesces like the old `bg_scheduled` flag |

Every primitive has at most one waiter per object except the FIFO lock, which is
designed for many. `NoopRawMutex` is used throughout (single executor, no ISR
access); switch the `Rm` alias in `fw.rs` to `CriticalSectionRawMutex` if you must
touch it from interrupts.

Shared data uses `RefCell`/`Cell`. **Rule: no borrow is held across an `.await`.**
Also beware of Rust's evaluation order: `a.borrow_mut().f(b.borrow())` panics.

## 3. Time

* The models compute completion instants in **ns** (die/bus busy-until, DMA chain
  time...). `time::sleep_until_ns` converts to `embassy-time` ticks.
* `embassy-time` runs at **1 MHz** (`tick-hz-1_000_000`, the RP2350 timer rate), so waits
  round **up** to a microsecond. Sub-µs terms (DMA descriptor 80 ns, completion
  0.8 µs, cache hit 0.5 µs, firmware fetch 1.5 µs) are quantised. Idle 4K read
  ≈ 69 µs (std port: 67.2 µs), cached write ≈ 6 µs (5.0 µs). The models' *internal*
  timelines stay in exact ns.
* `Timer::at` always yields once, even for past instants. Harmless.

## 4. Virtual-time driver (`sim.rs`)

`embassy-time` needs a driver. `sim.rs` implements `embassy_time_driver::Driver`
with a thread-local clock and alarm list, and `sim::run(fut)`:

1. poll the top-level future;
2. if a wake happened during the poll, poll again;
3. else advance the clock to the earliest alarm, wake it, repeat.
(Panics on deadlock.) `embassy_futures::join` polls every child on each wake, so
one waker for the whole simulation is enough. This is a *runner for one future*,
not an executor; on hardware use the real executor and chip time driver.
Thread-local state means `cargo test`'s parallel tests don't share a clock.

## 5. Running on an RP2350 (Pico 2)

`boards/pico2` is the worked example (docs/PICO2.md).

* **Memory.** The NAND model stores real data: 32 MiB with the defaults. The
  RP2350 has 520 KiB RAM. Use the `size-tiny` set (1 MiB of media) or shrink
  `config.rs` further (and `PAGE_SIZE`, `WRITE_BUF_SLOTS`, `HOST_MEM_SIZE`
  down accordingly), or back the model with the external QSPI flash (`NorNand`, as the board does). Provide a
  global allocator (`embedded-alloc`), as the crate uses `alloc`.
* **Time driver.** `embassy-rp` provides it; do not enable `sim`.
* **Real DMA.** Replace `DmaSystem::engine` with the DMA peripheral: keep
  `transfer()`'s driver half, and have the DMA interrupt handler `irq[ch].signal(())`.
  For memory-to-memory copies `embassy_rp::dma::copy` can do the data movement
  per descriptor (it is itself async, so `transfer()` could simply await it).
* **Host front end.** Expose `submit`/`wait` through USB-CDC, UART or a network
  stack (the earlier telnet server's `ADMIN` channel pattern fits well).
* **Spawn.** `tasks::spawn_all` (needs the `executor` feature plus your
  `platform-cortex-m`/`executor-thread` features of embassy-executor 0.10).

## 6. API details the crate depends on

The crate was first written against hand-written stand-ins for the Embassy crates (no network then).  It now builds and its
test suite passes against the real crates (embassy-sync 0.8, embassy-executor 0.10, embassy-time 0.5, embassy-futures 0.1,
embassy-time-driver 0.2, embassy-supervisor 0.15), and the RP2350 board builds, so the API shapes below are checked by the compiler.  They are
the places to look first when a future version of these crates changes:

1. `embassy_time_driver::Driver` (v0.2): methods `now()` and `schedule_wake(at, &Waker)`,
   and the `time_driver_impl!` macro form (`sim.rs`).
2. `embassy_sync::waitqueue::MultiWakerRegistration<N>` (`new`, `register`, `wake`) and
   `Signal::signaled()` (`sync.rs`, `fw.rs`); `Channel::{try_send, receive}` and
   `Signal::{signal, wait, reset}` with the `NoopRawMutex` type parameter.
3. `embassy_futures::join::{join, join5, join_array}` and `select::{select, Either}`
   signatures (`fw.rs`, `admin.rs`, `workload.rs`).
4. `#[embassy_executor::task(pool_size = N)]` and the 0.10 convention that task
   functions return `Result<SpawnToken, SpawnError>` (`tasks.rs`).
5. Whether `embassy-time` 0.5 needs an extra queue feature when no executor is
   used (it should not: the driver owns the alarm list).

## 7. Behavioural differences from the std port

* CQ ring and phase-bit protocol are gone (per-command signals).
* µs quantisation (§3); numbers shift by a few percent.
* Ordering among concurrently waiting DMA transfers is FIFO by arrival, not by
  ready time (as with the hardware queue); the std port was FIFO by submit time
  of each transfer — effectively identical.
* `quiesce()` replaces draining the event queue: it waits for no command in
  flight, background task idle and no pending kick.
