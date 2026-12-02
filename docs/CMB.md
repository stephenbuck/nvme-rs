# Controller Memory Buffer (cargo feature `cmb`, default on)

Source: `src/hw/cmb.rs`, tests `tests/cmb_tests.rs`. Register layouts from memory, **unverified**.

| Register | Value |
|---|---|
| CAP.CMBS | 1 |
| CMBLOC 38h | BIR 2 (BAR2), OFST 0 |
| CMBSZ 3Ch | SQS, CQS, RDS, WDS = 1, LISTS = 0, 4 KiB units, size `CMB_SIZE` |
| CMBMSC 50h | CRE, CMSE, CBA (host-assigned base) |
| CMBSTS 58h | CBAI (CMSE with an unusable CBA) |

- Enable: write CMBMSC with CRE + CBA + CMSE. Unusable CBA (zero, overlapping host memory or controller DRAM) sets CBAI and stays unmapped. A controller reset clears CMBMSC / CMBSTS; memory contents survive.
- Host access: BAR2 through `pcie_mem_read/write` (feature `pcie`) or `cmb_read/cmb_write`.
- Controller access: with CMSE the CMB is in the DMA address map. A PRP / contiguous data pointer inside it is a CMB data buffer (Read -> RDS, Write -> WDS; else Data Transfer Error).
  Such transfers skip the host link, run at `CMB_MBPS` and need no bus mastering. PRP lists and SGL segments must stay in host memory.
- Queues: Create I/O SQ/CQ with PRP1 in the mapped CMB is accepted and recorded (`cmb_queue_in_cmb`); queue entries still travel through host-API channels, so no latency change.

With the PCIem transport (`docs/PCIEM.md`) BAR2 is created and routed like BAR0 (`pciem::bars()`).
