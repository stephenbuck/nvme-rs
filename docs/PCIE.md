# PCIe function model (cargo feature `pcie`, default on)

Source: `src/hw/pcie.rs`, tests `tests/pcie_tests.rs`. Everything below is from memory of the PCIe / NVMe specs and **unverified**.

## What it is
What the host sees of the controller as a PCI Express endpoint: 4 KiB config space (type 0 header, class 010802h, BAR0 64-bit memory,
Power Management, MSI-X, PCI Express, SR-IOV and AER capabilities), BAR0 MMIO (registers at 0000h, doorbells 1000h, MSI-X table 2000h,
PBA 3000h), a link model and error injection. API: `pcie_cfg_read/write`, `pcie_mem_read/write`, `pcie_set_target_link` + `pcie_retrain`,
`pcie_inject`, `pcie_flr`.

## Behaviour worth knowing
- **Link**: trains to Gen3 x4 (capability Gen4 x4). Usable bandwidth = lanes x per-lane rate x MPS / (MPS + 26) is reported
  (`Ssd::pcie_bandwidth_mbps`); transfers take no modelled time and retraining is instant.
- **Bus mastering / D3hot**: a DMA chain touching host memory with bus master off, or in D3hot, ends in a bus error and the command completes
  with Data Transfer Error. The function starts enumerated (memory space + bus master on) because other tests never configure it.
- **Errors**: injected poisoned TLP / completion timeout / completer abort / UR fail the next host DMA; an unmasked *fatal* uncorrectable error sets `CSTS.CFS`.
- **FLR**: controller back to power-on state, MSI-X cleared, BAR0 / AER / link survive; SR-IOV untouched.

## Without the feature
`--no-default-features` removes the whole module; the register interface of `docs/REGISTERS.md` and the host API still work. CMB BAR2 access needs `pcie`.

## Not modelled
INTx, plain MSI, ASPM timing, Link Control 2, ATS / PASID, TLP-level flow control, surprise removal, hot reset.
