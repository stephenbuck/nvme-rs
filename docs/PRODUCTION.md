# Could this be a production SSD controller? (investigation)

Written from reading the repository and from general knowledge; no outside research was done and nothing was tested on hardware.  Spec and industry details are from memory.

**Short answer: not as it stands.**  The gap is mostly things that more firmware cannot supply (silicon, NAND qualification, compliance programs).

## What exists

A wide NVMe feature surface; an FTL with garbage collection, wear leveling, ECC-driven refresh and recovery by flash scan after a power cycle; several transports; all tested against a simulator.

## Gaps in the code

| Area | State | Needed |
|---|---|---|
| Power-loss safety | **Partly done, simulator only** (`POWER_SAFETY.md`): checkpointed map with journal and bounded mount, torn program / erase model, atomic write groups, a time-budget PLP sequence and cache policy. | Validation on real flash and a power-cut rig; an energy-based hold-up model; paired-page and retention effects; a real driver that reports torn pages. |
| NAND controller | **Partly done, simulated chip only** (`NANDCTL.md`): ONFI/Toggle-style channel driver, BCH engine (LDPC with `ecc-ldpc`, hard-decision), read-retry tables, erase suspend, multi-plane and cache operations, characterisation profile, bad-block table (`BBT.md`).  The chip is a simulator with invented vendor data.  `NorNand` stores media in NOR flash and is not a NAND substitute. | A driver for a real controller peripheral, soft-decision LDPC, real vendor characterisation, FTL support for multi-plane and cache operations, validation on silicon. |
| PCIe | Registers, queues and DMA are emulated. | Silicon or an FPGA with a PCIe device-mode core; MSI-X; PERST, FLR and link-state handling. |
| Performance | Dies and channels overlap in the model, and the FTL spreads writes over dies (`PERFORMANCE.md`); but the media lock admits one operation at a time (a real blocking driver would serialise), one boxed future per media call, one executor (multicore only sketched in `MULTICORE.md`). | Operation queues with several operations in flight, per-die scheduling, QoS and latency work, profiling on target. |
| Spec conformance | Register layouts, log pages and fields are from memory (`SPEC_CHECK.md` covers part). | Checking against the specifications; conformance tests. |
| Security | Opal, secure boot and firmware update are implemented from memory. | Independent review; TCG Opal test suite; a certification if sold as a self-encrypting drive. |
| Targets | `boards/template` and `boards/pico2` were never built.  The Pico 2 has 520 KiB of RAM and no PCIe. | A real target platform and bring-up. |

## Work outside the code

NVMe conformance and interoperability testing (UNH-IOL-style suites; Linux, Windows and ESXi drivers; SPDK; fio endurance runs), PCI-SIG compliance, regulatory EMC, NAND qualification, power-cut test rigs on real hardware, manufacturing tools and field telemetry.

## Realistic paths, easiest first

1. **NVMe-oF target** over TCP or RDMA backed by an existing NVMe or flash device.  The transport code exists; no PCIe or NAND silicon is needed.
2. **FPGA research or prototype drive**, for example a Cosmos+ OpenSSD-class board with the NAND and NVMe hardware in the fabric.  The firmware work: a real media driver, a journaled FTL and the performance pass.
3. **A product on custom controller silicon.**  A multi-year, multi-person effort in which the firmware is a small part.

Whichever path: first make the FTL metadata power-safe, then run the firmware against a real NAND driver.
