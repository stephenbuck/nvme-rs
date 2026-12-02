# SR-IOV capability

Source: `src/virtualization/sriov.rs`.  Tests: `tests/sriov_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

PCIe SR-IOV: the Single Root I/O Virtualization extended capability, tied to the secondary controllers.

The capability sits at config space offset 100h (extended capability ID 0010h, version 1, last in the list) and has
the standard layout (offsets from the capability start):

| off | register | here |
|---|---|---|
| 00h | header | ID 0010h, version 1, next 0 |
| 04h | SR-IOV Capabilities | 0 (no VF migration, no ARI preservation) |
| 08h | Control (16) / Status (16) | VF Enable (bit 0), VF MSE (bit 3), ARI Capable Hierarchy (bit 4) are writable |
| 0Ch | InitialVFs / TotalVFs | both [`NSEC`] |
| 10h | NumVFs (16) / Function Dependency Link (8) | NumVFs writable while VF Enable is 0 |
| 14h | First VF Offset / VF Stride | 1 / 1 |
| 18h | VF Device ID | 0x5F0A |
| 1Ch | Supported Page Sizes | 1 (4 KiB) |
| 20h | System Page Size | writable, must be 1 to enable VFs |
| 24h.. | VF BAR0..5 | BAR0/1 are one 64-bit memory BAR of [`VF_BAR_SIZE`] bytes; the others read 0 |

* **NumVFs** can be written only while VF Enable = 0 and only up to TotalVFs; other writes are ignored (the spec calls
them undefined).
* **VF Enable** is accepted only with NumVFs >= 1 and System Page Size = 1.  Setting it makes virtual functions 1..=NumVFs
exist: they are the secondary controllers with those identifiers, at routing ID `PF + FirstVFOffset + Stride * (n-1)`.
* An NVMe secondary controller can be brought **online** (Virtualization Management) only while its VF exists, and
clearing VF Enable forces every secondary offline (their resource assignments and namespace attachments remain).
A **controller reset** (CC.EN) does not touch SR-IOV; a power cycle clears it (function-level reset is not modelled).
* **VF BAR sizing** follows the usual protocol: writing all ones and reading back gives the size mask with the type
bits; after programming the base address, VF `n`'s BAR0 lies at `base + (n - 1) * VF_BAR_SIZE`
([`Ssd::sriov_vf_bar_address`]), and is only decoded when VF MSE is set.

Config space is modelled through [`Ssd::pci_ext_read`] / [`Ssd::pci_ext_write`] on dword aligned offsets (the byte
enables are not modelled: a 16-bit register shares its dword, and the write handler merges).  The capability
layout and the device ID are from memory of the PCIe base specification and are unverified.
