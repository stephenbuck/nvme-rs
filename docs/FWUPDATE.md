# NVMe firmware update (Firmware Image Download 11h, Firmware Commit 10h)

Source: `src/firmware/fwupdate.rs`, tests `tests/fw_tests.rs`. Available at every NVMe revision (1.4 to 2.4).

## Spec basis
Commit actions (CDW10 bits 5:3): 000b replace, 001b replace + activate at next reset, 010b activate existing slot at next
reset, 011b replace + activate immediately; 110b / 111b are boot-partition actions (not implemented → Invalid Field).
Slot 0 = controller chooses. Sources checked: the nvme-cli `fw-commit` manual
(https://man.archlinux.org/man/nvme-fw-commit.1.en.txt) for the actions, and Microsoft's NVMe status-code enum
(https://learn.microsoft.com/windows/win32/api/nvme/ne-nvme-nvme_status_command_specific_codes) for the order of the
SCT 1 codes; the numeric codes below were derived from that order plus my memory of the base spec, **not read from the spec text**:
06h Invalid Firmware Slot, 07h Invalid Firmware Image, 0Bh Activation Requires Conventional Reset, 10h Activation Requires
NVM Subsystem Reset, 11h Activation Requires Controller Level Reset, 12h Activation Requires Maximum Time Violation, 13h Activation
Prohibited, 14h Overlapping Range. Please verify them, and FWUG @319 / MTFA @270 / FRMW @260 in Identify Controller.

## Controller
- `FW_SLOTS` = 3 slots; slot 1 holds the factory image ("0.2.0") and is active at first boot. FRMW = 3 slots, activation
  without reset supported, slot 1 not read-only. OACS bit 2 set. FWUG = 1 (4 KiB), MTFA = 2 (200 ms).
- **Download**: one command carries at most 4 KiB (admin staging buffer; PRP2 works for unaligned buffers). Offset must be
  a multiple of 4 KiB, offset + size ≤ 1 MiB. Overlap with received data → Overlapping Range, except the identical range
  again (it replaces, so a bad chunk can be resent). A failed transfer leaves no trace.
- **Commit** validates the downloaded image (header, every byte of it received, CRC-32) → Invalid Firmware Image otherwise
  (the download area is kept so the missing or bad chunk can be fixed). A successful replace consumes the download area.
  Slot 0 chooses an empty non-running slot, else the lowest non-running one. A slot > 3 → Invalid Firmware Slot.
  Activate-existing on an empty slot or slot 0 → Invalid Firmware Slot.
- **Live activation** (011b) of an image without the "requires reset" flag: Firmware Activation Starting notice (AER type
  2, info 1, log page 03h; needs Async Event Config bit 9; masked until the log is read), new commands wait, in-flight
  ones drain, 100 ms pause (≤ MTFA), then the slot is active and Identify's FR changes. During Sanitize → Activation
  Prohibited. An image that cannot be activated live is stored, and the commit completes with DNR clear and a status for why
  (`Activation`, from the image flags; the strongest reset wins):

  | Image flag | Commit 011b status | Then |
  |---|---|---|
  | bit 2 requires Conventional Reset | 0Bh | pending: runs after the next reset |
  | bit 1 requires NVM Subsystem Reset | 10h | pending |
  | bit 0 requires Controller Level Reset | 11h | pending |
  | bit 3 activation exceeds MTFA | 12h | stored only (not pending): the host re-commits with 010b and resets |

  The 001b / 010b actions take any of them.  Every kind of pending image runs after a `power_cycle`, the only reset that activates
  firmware here (an NVM Subsystem Reset or a controller reset does not).  Exceeding MTFA is a property the image declares: the live
  activation itself always takes 100 ms.
- **Reset** = `Ssd::power_cycle()`: a pending slot becomes active; slots, the active and the pending slot persist; the
  download area is lost. Replacing the pending slot with a plain replace cancels its pending activation (my assumption).
- Firmware Slot Information log (LID 03h): AFI active (2:0) and next (6:4), FRS1..FRS7 revisions.
- Effects: Download = CSUPP, Commit = CSUPP | CCC.

## Image format (mine; real images are vendor specific)
`"SSDFWIMG"` | revision[8] | flags u32 (bit 0 requires controller reset, bit 1 NVM subsystem reset, bit 2 conventional reset, bit 3 exceeds MTFA) | payload length u32 | CRC-32(payload) u32 | payload.
`build_fw_image(rev, flags, payload)`, `parse_fw_image`.

## Host API
`fw_download(&image)`, `fw_download_chunk(off, &data)`, `fw_commit(slot, action)`, `fw_commit_raw(cdw10)`, `fw_slot_info()`.

## Signed images
With the `rot` feature and the secure boot fuse, Firmware Commit accepts only an image followed by a signature trailer from a key whose hash is in an unrevoked ROTPK fuse
and whose SVN is not below the fused minimum (`docs/OTP_ROT.md`).  The NOR file keeps the image **with its trailer** (slot record bytes 18..20 = trailer length; older
18-byte records mean none) and the root of trust is rebuilt from it at mount, so a signed update is still trusted after a restart from the backing files.  `ssd-sign` makes
signed images.  With the secure boot fuse the factory slot is read-only (Invalid Firmware Slot) and the controller never picks it.

## Not implemented / assumptions
Boot partitions (see BOOTPART.md); commit while a download is in progress from another host; a reset other than a power
cycle activating a pending image (the status says which reset the image needs; all of them wait for a power cycle); automatic rollback on a bad
image (there is no running-image failure model); downloads larger than 4 KiB per command; a separate controller reset
(only a power cycle activates a pending image); commands arriving while a download is partial are not affected.
