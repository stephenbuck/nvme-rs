# NOR flash persistence

`src/hw/nor.rs`. State that must survive power loss is kept in a NOR flash behind a small async trait. **Tested only
against a simulated chip (`SimNor`) with timing and power-cut injection; no real flash driver, board or Embassy HAL
was used.**

## What is stored

| Data | Stored | When |
|---|---|---|
| SMART counters, temperature time | log record | 60 s after the first change, and on clean shutdown |
| Error log (last 32 entries + count) | log records | 100 ms after an error |
| Saved features (Set Features with SV=1) | log record | immediately; the command waits |
| Firmware slot table, active / next slot, boot record | log records | immediately on commit; the command waits |
| Firmware images (up to `FW_IMAGE_MAX` = 1 MiB each, 3 slots) | image slots | on commit, before the table says "present" |
| Clean shutdown marker | log record | cleared at boot, set by `nor_clean_shutdown` |
| Media key record (`KEY_KEYS`, feature `encryption`, docs/ENCRYPTION.md) | key log | at the next flush after a key changes |

The boot decision, the new power-cycle count and "not shut down cleanly" are made durable **before** the controller
serves its first command (`nor_boot`).

## Flash trait

`NorFlash` mirrors `embedded_storage_async::nor_flash::NorFlash` (`WRITE_SIZE`, `ERASE_SIZE`, `capacity`, async
`read` / `erase` / `write` with `u32` offsets). With feature `embedded-storage`, `EmbeddedNor<T>` wraps any
`embedded_storage_async` flash (what Embassy HAL flash drivers implement). **The adapter was compiled only against a
stand-in I wrote from memory of that crate's API**; check it against the real one. Assumes reads of any alignment.

## Record log

Ring of `NOR_LOG_SECTORS` (4) erase sectors, append-only records `magic | key | len | seq | crc32 | payload`, newest
valid record per key wins. Sector header carries a sequence number and CRC. When the current sector is full the live
set is written as a snapshot into an erased sector, then the oldest sector is erased, so one sector is always blank.
Mount scans everything and repairs: a sector that is neither blank nor has a valid header (torn erase / torn header)
is erased; a torn record at the tail of the current sector (bad CRC) forces a rotation. Records are padded to the
chip's program unit (tested with 1, 4, 8 and 32 byte units).

**Key log.**  With `encryption` the layout adds `NOR_KEY_SECTORS` (2) more sectors after the image slots, a second ring of the same
format that holds only the keys in `KEY_LOG_KEYS` (the media key record, up to about 1.9 KiB).  The record log's sectors and the image
slots stay where they were, so a NOR written without encryption mounts unchanged (the key log starts blank); the layout needs that much
more flash (`NorLayout::fit`).  A ring of two sectors rotates as the main one does: the full sector is snapshotted into the blank one,
then erased.

Limits: the whole live set of a ring must fit one erase sector (a put that would not fit returns `TooLarge`, nothing changes);
at 4 KiB sectors there is room for the roughly 3 KiB the firmware stores. Sequence numbers are u32 and not wrap-handled.

Tested: a power cut at **every** program / erase step of a workload with several rotations (also a key that was
written once and lives in the oldest sector), checking that the store mounts, no key goes back in time or holds
garbage, and it keeps working. A write that would need a 0 to 1 bit change is counted by the simulator
(`violations()`); the tests assert it never happens.

## Firmware images

Slot `n` occupies its own run of sectors after the log. `write_image` erases what it needs and programs the image; the
slot table record (size, revision, CRC-32) is written afterwards. At boot every slot's image is read back and checked
against the CRC and the header; a slot that fails is dropped (and counted in `NorStats::bad_images`). A power cut during
a commit therefore leaves the slot empty and the command returns Internal Error; the previous content of *that slot* is
lost (it was being replaced), the running slot is untouched. Reading 3 MiB at boot costs nothing in the simulator but
real time on a real chip.

## Saved features

With NOR attached, Set Features accepts SV=1 for Arbitration, Power Management, Temperature Threshold (per
sensor / over / under), Volatile Write Cache, Interrupt Coalescing and Async Event Configuration; Get Features SEL=2
returns the saved value; saved values are applied at boot. Number of Queues cannot be saved. Without NOR attached the
old behaviour stays (Feature Not Saveable).

## API

`drive_with_nor(flash, body)`, `nor_boot`, `nor_service`, `nor_flush`, `nor_clean_shutdown`, `nor_stats`,
`nor_attached`; `NorStore` (`mount`, `get`, `put`, `write_image`, `read_image`, `into_flash`); `SimNor<W>`
(`cut_power_after`, `restore_power`, `corrupt`, `erase_count`, `violations`).

## Gaps

- A sync waits for a running flush service. If the service is not running while NOR is attached, `nor_flush` and saved
  commands never complete (`drive_with_nor` and the supervisor service keep this consistent; `detach` on stop).
- No bad-block handling, no read-disturb or retention modelling, no encryption of images, no image signing.
- The wear numbers are the simulator's; an hour of load writes SMART once a minute (tested: log sectors erased at most 3
  times).
- Replacing a slot destroys its old image first (one image buffer in RAM, no A/B inside a slot).

## No heap in NOR processing

The store, the flush pass and the sync waiters allocate nothing once mounted (`tests/nor_heap_tests.rs`: Set Features save, SMART
flush, error log flush, namespace create / attach / detach / delete, 600 saves with rotation, Firmware Commit; all 0 after the
first commit).

* `NorStore` holds a key-ordered index (`Vec<Ent>`) and a packed value arena (capacity = one erase size), both reserved at mount,
  and a work buffer of one erase size for building records.  A put writes the record (and a snapshot on rotation) with the new
  value substituted; RAM is updated only after the flash write succeeded.
* Sync waiters are a fixed `[SyncSlot; 16]` with a drop guard.  Images queue in a `Vec` with capacity `FW_SLOTS`.
* The flush pass builds each value on the stack (`smart_into`, `features_into`, slot record, error entry, boot info, namespace table).
* Firmware Commit moves the downloaded image buffer into the NOR queue and takes it back afterwards (`recycle_image`); the coverage
  check no longer copies the received-ranges list.  The RoT slot's RAM copy of an image (`rot_commit`, a stand-in for the RoT's own
  store) reuses its buffer, so **the first image committed to a slot allocates once**, and so does a later image larger than any
  before it.
* Not covered: the host-side helpers (`ns_create` etc.), the mount itself, and a `Vec` in the user's flash driver.
