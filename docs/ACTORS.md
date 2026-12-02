# Investigation: an actor framework (ector)

Status: **investigation only; nothing adopted, nothing compiled.**  No crates.io access here, so ector was not built.  Facts are from [ector's `actor.rs` on docs.rs](https://docs.rs/crate/ector/latest/source/src/actor.rs) (the README page could not be fetched) and the search result list; re-check before deciding.

## What ector is

An actor layer over Embassy channels (from the Drogue IoT project):

* `trait Actor { type Message; async fn on_mount<M: Inbox<Self::Message>>(&mut self, me: DynamicAddress<Self::Message>, inbox: M) -> !; }`: an actor is a task body that loops on `inbox.next().await`.
* An `ActorContext<A, MUT = NoopRawMutex, const QUEUE_SIZE: usize = 1>` owns a `Channel<MUT, A::Message, QUEUE_SIZE>`; mounting spawns the actor on an executor and returns an `Address`.
* Addresses give `try_notify` / `notify` (fire and forget) and `request(msg) -> R` (a one-slot reply channel wrapped in `Request<M, R>`; the actor answers with `Request::reply(v)` or `Request::process(f)`).
* Mutex type and queue size are generic: `NoopRawMutex` works for the single-executor model used here.

## What the firmware already is

The design (`docs/EMBASSY.md`) is already an actor system built by hand:

| Existing | Actor equivalent |
|---|---|
| `dispatcher`, `worker[i]`, `dma engine[ch]`, `bg_task`, `admin_task`, `regs_task`, `selftest_task`, `shell_task` | actors |
| `admin_sq: Channel<AdminCmd, N>` + per-slot `admin_cpl: Signal<AdminCqe>` | mailbox + reply (a `request`) |
| `ctx_cmd: Signal<Sqe>` per worker, `free_ctx: Channel` | direct mailbox of capacity 1, plus a free-list handshake |
| per-cid `Signal<Cqe>` | reply channel |
| `Supervisor` (readiness, liveness, cancel) | not part of ector |

So adopting ector would mostly **re-spell** existing channels, not add capability.

## Fit and risks

* **Cancellation / power loss.**  `Ssd::drive` drops the firmware future on purpose (it is the power-loss model), and the supervisor cancels nodes (`run_cancellable`).  ector's `request` **panics the requester if a request is cancelled** (a drop bomb, per the source comment).  That clashes with tests that drop mid-command, so every `request` path would need care or a different reply primitive.  This is the main blocker.
* **Fixed-size, borrowed state.**  Tasks share one `&Ssd` with `RefCell`s; actors want to *own* their state and be reached only by messages.  Moving the FTL/NAND state behind messages would add a hop per page operation and change timing behaviour the models rely on (timeline `Cell`s, FIFO DMA lock).
* **Fan-out and priorities.**  The dispatcher takes a free worker before popping the SQ (back-pressure, arbitration `features/arb.rs`).  A single mailbox per actor loses that; it would have to be rebuilt on top.
* **Per-command completion.**  Completions are one `Signal` per command id so any task can wait; an actor `request` allocates a reply channel per call (static or on stack), larger per command than a `Signal`.
* **Spawn model.**  ector wants `'static` contexts and executor spawning; `Ssd::firmware()` joins futures without a spawner (the tests run without an executor, and `tasks.rs` is not even compiled in this workspace's `executor` build).
* **Code size / RAM.**  Not measured.

## Where it could help

1. **New leaf services with a message interface**: the PCIem bridge command engine, the shell, the UART front end, the watchdog feeder, `StatusLed`.  Each is a loop over an inbox already; an `Actor` impl gives a uniform address type and a `try_notify` for ISR-adjacent code.
2. **A host-facing facade** (`Address<HostMsg>`) in front of `submit`/`admin`, so a board binary can send commands from several tasks without sharing `&Ssd`.

## Recommendation

* Do **not** convert the core (dispatcher, workers, DMA, FTL).  It is already channel/Signal-based, and ector's cancel-panics-on-drop contradicts the power-loss testing.
* If wanted, pilot ector in `boards/template/` for the **board-side services** only (status LED, watchdog, shell on UART), where tasks are spawned on a real executor anyway.  That part is untestable here.
* Alternative with no new dependency: keep `Channel` + `Signal` and document the "actor" convention (`on_mount`-style `run(&self, inbox)` functions) in `EMBASSY.md`.
* Verify before any adoption: ector version and Embassy version compatibility (ector's last release listed is 0.9.0 per docs.rs), `async fn` in traits MSRV, behaviour of `request` under cancellation.

## Not done

Nothing added to `Cargo.toml`; no prototype built; no RAM/flash or latency numbers.
