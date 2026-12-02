# Investigation: an NVM subsystem with multiple controllers

Status: **implemented** (steps below); the original investigation follows.

## Implemented

* **Subsystem and controllers** (`subsystem.rs`): `Subsystem` holds the shared media, namespaces, reservations and so on; each `Ssd` is one controller with its own registers, queues,
  features, logs, DMA, host memory and firmware.  8 controller slots: 0..3 = primary (CNTLID 0) and further controllers (8, 9, 10), 4..7 = SR-IOV secondaries (CNTLID 1..=4).
* **Namespace attachment** per controller (`NsEntry` attach bits, NMIC shared / private, NS_IS_PRIVATE), Controller / Namespace Controller Lists, Namespace Attribute Changed events on every controller.
* **Dynamic fabrics controllers** (`transport/port.rs`, `FabricsPort`): Connect with CNTLID FFFFh takes the primary if it is free, else creates a controller; the response carries the CNTLID in DW0;
  I/O Connects are routed by CNTLID; a controller ends when all its connections close (Disconnect, Keep Alive Timer expiry, CC.EN = 0) and its CNTLID is reused; a fifth association gets Connect Controller Busy.
  TCP and RDMA.  KATO is per controller.
* **Real SR-IOV secondaries** (`virt.rs`): onlining a secondary builds a controller behind its VF BAR (`sriov_mem_read` / `sriov_mem_write` route VF BAR accesses); offline or VF disable
  ends it; assigned resources and namespace attachments stay; its I/O queue limit is the VQ resources assigned minus one; a Cross-Controller Reset resets it; a power cycle of the primary takes the secondaries with it.

**Limits.**  Each controller has its own host memory (a secondary does not share the primary's); `power_cycle` needs every other controller dropped (the port's, for dynamic ones; dropping one is the same as `detach`, which also removes its reservation registrations); the interrupt
vectors (VI) assigned to a secondary are recorded but not enforced; reservations are attributed by host identifier, not by CNTLID; ANA is modelled by hand-set states only (`ANA.md`); no per-controller reset beyond CC.EN / Cross-Controller Reset.
NSSR does not reset the other controllers.

---
  Spec facts are from memory (unchecked against the NVMe base specification); the QEMU description comes from the [QEMU multi-path patch series](https://lore.kernel.org/all/20210121220908.14247-1-minwoo.im.dev@gmail.com/T/) (as summarised by a fetch, not read in full).

## Concepts

* An **NVM subsystem** has one NQN, the media and namespaces, and 1..n **controllers**, each with its own CNTLID, registers, queues, features, AER state and error/SMART logs (SMART is per controller or per namespace depending on LPA).
* A namespace is **private** (attached to one controller) or **shared** (Identify Namespace NMIC bit 0; attached to several).  Identify Controller **CMIC** bit 1 says the subsystem has more than one controller; bit 0 says the controller is on a PCIe port (multi-port).
* **Controller models.**  PCIe: *static* controllers (fixed CNTLID, each its own PCIe function or port) plus optional SR-IOV virtual functions as secondaries.  Fabrics: *dynamic* controllers, created by Connect with CNTLID 0xFFFF (any) and a Host NQN / Host ID, destroyed with the association.
* **Discovery commands**: Identify Controller List (CNS 13h: all controllers), Namespace Controller List (CNS 12h: those attached to an NSID), Namespace Attachment (attach / detach with a controller list), Namespace Management (create / delete are subsystem-wide).
* **Multipath**: a host sees one namespace through several controllers (same NGUID / EUI64 / NSID, NMIC=1); **ANA** (Asymmetric Namespace Access, log page 0Ch, ANA groups, ANA change AEN) tells which paths are optimized, non-optimized, inaccessible.  Linux native multipath keys on the subsystem NQN + namespace identity.
* **Reservations** are per namespace but attributed to a controller / host: registrant ids are host-id based, with `CNTLID` in the Reservation Report.
* **Resets**: CC.EN / controller reset affects one controller; NVM Subsystem Reset (NSSR) resets all controllers; FLR resets one PCIe function.

## What the model has today

| Piece | State here |
|---|---|
| `Ssd` | **One struct = one controller + all the media** (`controller/system.rs`: FTL + NAND, namespace table `ns`, NOR, PEL, security (`opal`), reservations, telemetry live next to `regs`, `nvme` queues/features, `host`, `dma`, `fw` workers) |
| CNTLID | Always 0 (`controller/nvme.rs` Identify Controller, `ns.rs`: "Attach / Detach act on the one controller (CNTLID 0)") |
| Secondary controllers | `virtualization/virt.rs`: `NSEC` = 4 **records** with resource bookkeeping and an online flag; no registers, queues or command execution (stated in `VIRT.md` as the large gap). SR-IOV capability (`sriov.rs`) models the PCIe side |
| Controller List / Namespace Controller List | Implemented for CNTLID 0 plus the secondaries |
| NMIC | Accepted (value 0/1) in Namespace Management; stored nowhere meaningful because there is one controller |
| CMIC | Not set for multi-controller |
| Fabrics | TCP / RDMA: **one association** at a time (`has_assoc`), Connect accepted only with CNTLID 0 or 0xFFFF, queue ids map straight onto the model's single I/O queue table (`MAX_IO_QUEUES` 4) |
| Reservations (`rsv.rs`) | Registrants keyed by host id; a registrant's CNTLID field reported as 0; host id per queue (`qhost`) already separates "who", so the multi-host logic partly exists |
| NSSR | Resets the single controller |
| ANA | Groups, per-controller states, log 0Ch, gating, event (`ANA.md`); states are set by hand, never automatically |
| NVM sets, endurance groups | Not present |

## Architecture options

**A. Split `Ssd` into Subsystem + Controller(s).**  Subsystem owns FTL/NAND, namespace table, reservations, PEL, NOR, security, NQN; each Controller owns regs, admin/IO queues, features, AER, logs counters, DMA binding, interrupts.  Correct and general (also the right shape for dynamic fabrics controllers and real SR-IOV secondaries), but it is a **crate-wide refactor**: `Ssd` is used by ~every module and test (`ssd.admin(..)`, `ssd.reg_*`), the executor tasks borrow one `&Ssd`, and the FW workers / write cache / GC are shared.  Needs a decision on which parts are per controller (queues, workers' command context, features, AER, interrupt vectors, CMB/HMB, thermal AEN state) versus shared (data path workers, FTL, GC).

**B. Several `Ssd` front ends over shared media** (`Rc<SubsystemShared>` holding `ftl`, `ns`, `rsv`, ...), each `Ssd` keeping its own regs/queues.  Smaller change (move shared fields behind one `Rc`, route accesses through it), preserves the public `ssd.*` API per controller, tests unchanged for single-controller use.  Risk: data-path state is entangled (write cache slots, GC timing and FW CPU timeline `busy_until` are per `Ssd` but must be shared), so two controllers would run two independent FW schedulers over one NAND, breaking timing assumptions and the NAND die timelines unless those also move into the shared part.

**C. Multi-controller only at the fabrics edge**: one real controller, many fabrics associations multiplexed by queue id and host id, presented as separate CNTLIDs.  Cheapest, makes `nvme-cli connect` from several hosts plausible, but each "controller" would share one register file, features and AER state, so it is a lie that a multipath host would catch (per-controller CC/CSTS, queue-id spaces, AEN).  Not recommended beyond a demo.

Recommendation: **B first as a prototype**, with the shared part defined narrowly (media, namespace table, reservations, security, logs that are subsystem-wide) and the FW scheduler shared by reference; fall back to A if B's timing entanglement proves too deep.

## Work list (for B)

1. `Subsystem` struct (NQN, controller registry up to N, shared namespaces); CNTLID allocation (static ids for PCIe, dynamic for fabrics).
2. Namespace table: per-namespace attached-controller set (replaces "attached = CNTLID 0"); Attach / Detach honour the controller list; NMIC stored; Identify Namespace (shared flag), Namespace Controller List, Controller List return real data; Namespace Attribute Changed AEN raised on **each** affected controller.
3. Identify Controller: CNTLID, CMIC bit 1, shared SUBNQN, per-controller serial or the same (decide).
4. Reservations: attribute registrants to (host id, CNTLID); preempt / release events notify other controllers' hosts (Reservation Notification Log, AEN) per controller.
5. Fabrics: allow several associations (dynamic controllers), Connect with CNTLID 0xFFFF allocates, CNTLID ≠ 0xFFFF reconnects to an existing controller (keep-alive, KATO per controller), duplicate host + CNTLID checks, per-controller queue-id space (needs `MAX_IO_QUEUES` per controller).
6. PCIe: secondary controllers become real controllers (registers, queues) behind VF BARs; `pcie_mem_*` already takes an address, so VF BAR decode ([`Ssd::sriov_vf_bar_address`]) can route to the right controller.
7. Resets: per-controller reset (CC.EN, FLR) leaves the others and shared state alone; NSSR resets all; Format / Sanitize are subsystem-wide with AENs to all.
8. Optional: ANA log page and groups (all optimized by default), ANA change notices when a controller is taken offline.
9. Tests: two controllers see one namespace; write via one, read via the other; private vs shared attach; detach from one leaves the other; per-controller reset isolation; reservation conflict across controllers; fabrics connect twice with distinct host NQNs; shell commands for listing controllers.

## Risks and unknowns

* Entanglement of the FW scheduler, write cache and GC with a single `Ssd` (see B).
* Memory: queues and per-controller state multiply; with `MAX_IO_QUEUES` 4 and `QUEUE_DEPTH` 32 it is small, but heap use per controller is not yet bounded (see `HEAP.md`).
* Spec details to verify before building: CMIC/NMIC bit positions, Controller List format and ordering rules (strictly increasing CNTLIDs), Namespace Attachment error codes for controllers not in the subsystem, AEN behaviour per controller, reservation behaviour with several controllers of one host, what a dynamic-model controller must report in Identify Controller.
* Linux multipath behaviour with identical NGUIDs and NQN is only known from the QEMU series, not verified here.

## Not done

No code, no test, no spec check; nothing built.
