# Investigation: a state-machine crate

Status: **investigation only, nothing adopted, nothing built.**  The workspace has no network access to crates.io, so no candidate crate was compiled here; crate facts below come from docs.rs / lib.rs pages read on 2026-11-26 and should be re-checked before a decision.

## Where the firmware has state machines today

| Machine | Where | Shape | Notes |
|---|---|---|---|
| Zone state (7 states, ZSA actions) | `cmdset/zns.rs` `ZoneState`, `zone_action`, `state_error` | enum + nested `match` | the most table-like: state x action -> state / error status; ~44 uses |
| Boot / swap / revert | `firmware/boot.rs` `BootState` | enum persisted as a byte | mirrors `embassy_boot::State`; transitions in methods |
| Supervisor node lifecycle | `controller/supervisor.rs` `NodeState` | enum (Stopped, Starting, Running, Paused, Exited, TimedOut) | transitions scattered in `start/stop/pause/...` |
| Flash block lifecycle | `hw/ftl.rs` `BlkState` | enum Free/Open/Full/Bad | plus `reloc`/`retire` flags that are really extra states |
| NVMe/TCP connection | `transport/nvmetcp.rs` `TcpConn` | **flags** (`ready`, `closed`, ...) | an implicit machine: init, connected, closed |
| Controller enable | `regs.rs` CC.EN / CSTS.RDY | register bits | implicit; PCIem bridge adds its own `enabled` flag |
| PCIe link / D-state, thermal, power state, selftest | `hw/pcie.rs`, `features/*` | enums / bits | mostly level-driven, not event-driven |

Two kinds exist: **explicit enums with transition tables** (zone, boot, supervisor, block) and **implicit flag machines** (TCP connection, controller enable, PCIem queue engine).

## Candidates (from the pages read)

| Crate | Style | no_std / no-alloc | Async | Notes |
|---|---|---|---|---|
| [`statig`](https://docs.rs/crate/statig/0.3.0) | hierarchical (superstates, entry/exit actions), optional macros | yes, no heap; machines in ROM | async handlers need `std` per the 0.3.0 page (newer 0.4.x not checked; its 0.4.0 docs.rs build had failed) | state-local storage; MSRV listed 1.65 |
| [`smlang`](https://docs.rs/crate/smlang/latest) | flat table DSL (`statemachine!`, Boost-SML style) | yes (`no_std` by design) | guards and actions may be `async` | guards return `Ok`/`Err`; events and states may carry data; Apache-2.0 / MIT |
| `rust-fsm`, `sfsm`, `typed-fsm`, `state-machines-macro` | various | claims vary; not read | not read | only seen in search results, not evaluated |

## Fit to this codebase

* **Zone state machine** is the one place a table helps: `zone_action` is a state x action matrix that today mixes transition logic with status-code choice and side effects (erase, open-count limits).  A flat DSL like smlang's expresses "from {Empty, Closed} on Open -> ExpOpen [guard: open resources]" directly, and the compiler rejects missing arms only if wildcards are not used.  Cost: the actions here need `&mut [Zone]`, the data buffer and error codes; they fit smlang's context + guard-returns-`Err` model, but the error must map to a specific NVMe status (guard `Err` type would be `NvmeStatus`).
* **Supervisor / boot / block**: small enough that the macro adds more than it removes.  `BootState` is persisted as a byte and must keep embassy-boot's numbering; a crate would not own that.
* **Hierarchy** (statig's selling point) has no real use here: nothing has superstates.  Closest case, the controller reset reaching every subsystem, is better done as an explicit reset call.
* **TCP connection and PCIem engine** would gain clarity from an explicit state enum, but that needs no crate: replace the bool flags by `enum ConnState { Fresh, Initialized, Connected, Closed }` with one `fn on(&mut self, ev)`.
* **Async actions**: the command paths are `async fn` on the model.  A machine whose actions await would have to run on the executor; smlang supports that, statig 0.3.0 only with `std`.  The bridge's `step()` model (poll, no blocking) argues for **synchronous** machines whose actions only compute, with awaits left outside.
* **Embedded cost**: both candidates are proc-macro based (build-time only); generated code is plain enums + `match`, no heap.  Not measured on the target.
* **Tooling**: neither adds `defmt` support by itself; state enums would need `#[derive(defmt::Format)]` as the existing ones have.

## Recommendation

1. Do **not** adopt a crate crate-wide.  Most machines are 3-6 states with few transitions; hand-written enums are clear and already tested (zns 40+ tests, boot, supervisor).
2. If one is tried, pilot **smlang on the zone machine** only, behind a feature, with the existing `zns_tests` as the oracle (they assert the exact status codes), and mutation-check the transition table.  Compare line count and readability before widening.
3. Independently of any crate, convert the flag-based machines (`TcpConn`, PCIem `enabled`) to explicit enums; that is cheap and removes impossible flag combinations.
4. Re-verify crate versions, MSRV, `no_std` + `async` status on crates.io before committing (not possible offline here).

## Not done

No crate was added to `Cargo.toml`, nothing was compiled against smlang or statig, and no benchmark or size measurement was made.
