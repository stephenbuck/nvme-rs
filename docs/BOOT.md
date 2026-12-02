# Trial boot and revert (embassy-boot style)

`src/firmware/boot.rs`. **Not the `embassy-boot` crate.** It is a re-implementation, at slot level, of the state machine that
crate documents (`State::{Boot, Swap, Revert, DfuDetach}`, `FirmwareUpdater::{write_firmware, mark_updated,
mark_booted, get_state}`). `embassy-boot` swaps ACTIVE / DFU partitions page by page inside a bootloader binary;
here images sit in separate NOR slots, so there is nothing to copy. The STATE partition format is not
compatible, and nothing was compiled against the real crate (no network).

```text
 host: Firmware Download + Commit (replace and activate at reset, or activate slot at reset)
 reset -> boot_select():
     pending slot valid                 -> active = it, state = Swap (trial), previous slot remembered
     state was Swap, nothing pending    -> active = previous slot, state = Revert
     image to boot failed verification  -> previous slot, else any valid slot (counted as fallback)
 application: boot_mark_booted()        -> state = Boot
```

- The decision is stored in the NOR log and made durable before the controller serves commands, so a crash right
  after boot still reverts.
- A reverted image stays in its slot for analysis; the state stays `Revert` until the application confirms.
- An image whose CRC does not match what was committed never boots (it is dropped at mount).
- Without NOR attached there is no decision: a pending slot simply becomes active at power-up.
- NVMe side: the Firmware Slot log shows the active slot, `Firmware Commit` actions 0-3 work as before.

`BootUpdater` (from `ssd.boot_updater()`): `write_firmware(offset, data)` (offset multiple of 4096, data in dwords),
`mark_updated()` (commit with controller-chosen slot, activate at reset), `mark_booted()`, `get_state()`.

## Gaps

- No automatic confirmation timer or watchdog tie-in; the application (or `fw confirm` in the shell) must confirm.
- A second update queued while a trial is running replaces the trial's "previous" slot with the trial image.
- No signature or version check (rollback protection), no boot partitions unless the `bootpart` feature is on (commit actions 6 and 7, docs/BOOTPART.md; its images are not signed or measured).
- Live activation (commit action 3) is not a trial and is not reverted.
