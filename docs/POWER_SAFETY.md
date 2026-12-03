# Power safety

What happens to the data when the power goes: how the flash model treats operations in flight, how the FTL keeps its metadata on flash, how mount stays bounded, what the power-fail protection (PLP) sequence does, and what is *not* covered.

**Tested only against the simulator** (`Nand`, the behavioural array, with power-cut injection).  No real flash, no real hold-up capacitor, no power-cut rig.  NAND behaviour that matters here (what a cut does to a page being programmed, paired-page effects, program order rules) is modelled from memory of how flash behaves, not from a datasheet.

## 1. What a power cut does to the flash model

`Nand::power_cut(t)` is called with the time of the cut (`Media::power_cycle` passes the current time).  The model remembers every program and erase it has accepted (`Flight`: die, start, end, page or block) and decides at the cut:

| operation at time `t` | result |
|---|---|
| program finished (`end <= t`) | the page is intact |
| program running (`start < t < end`) | **torn**: the data is random, the page's record is flagged (`Oob::torn`), a read returns *uncorrectable* |
| program queued behind another operation on the die, not started | **reverted**: the page is erased again and the block's next page moves back |
| erase running | the whole block is torn until it is erased again |
| erase not started | the block keeps its contents (a saved image of the block is restored) |

A torn page keeps its place in the block: the next page that may be programmed is the one after it.  The flight list is bounded (`64 * NUM_DIES`); erase images are preallocated (`2 * NUM_DIES`), so the model does not allocate while the firmware runs.

Not modelled: paired-page corruption (a cut during an upper-page program damaging the lower page), retention, read disturb caused by the cut, partial erase that looks erased but is weak.

## 2. FTL metadata on flash (`src/hw/ftl/meta.rs`)

Enabled by `config::FTL_META` (every size except `size-tiny`).  The geometry of `size-tiny` keeps the old behaviour: no metadata, a full scan of every page's out-of-band (OOB) record at mount, TRIM not persistent.

* **Meta blocks.**  A few blocks taken from the free pool (`Blk::meta`) are never garbage collected.  A meta page has a 32 byte header (magic `MTA1`, kind, checkpoint id, chunk index and count, entries, CRC-32, the sequence number the checkpoint starts at) and is recognised at mount by the OOB `lba` of a block's first page (`META_LBA`).
* **Checkpoint.**  The logical-to-physical map is written in chunks (`K_L2P`), then the erase counts (`K_PE`), then one **commit page** (`K_COMMIT`).  The commit page is programmed only after every chunk is durable *and* every data page the snapshot points to is durable (`prog_done`, the latest completion of any program issued).  The older checkpoint's blocks are erased only after the commit is durable, so at every instant at least one complete checkpoint exists.  A cut inside a checkpoint leaves an incomplete one that mount ignores.
* **Trigger.**  After `CKPT_INTERVAL_PAGES` page programs since the last one (1024; 128 for `size-psram`), at format, and when the TRIM journal overflows.  No checkpoint starts while an atomic write group is open (section 5).
* **TRIM journal.**  A TRIM updates the map in RAM and appends a record (`op`, `lba`, `seq`) to a one-page RAM buffer.  The buffer is written as a `K_JOURNAL` page (`JREC_PER_PAGE` = 254 records) by **Flush when there is no PLP**, by the shutdown path (`CC.SHN`), and by the power-fail sequence.  A TRIM that was not flushed may or may not be there after a cut; a flushed one always is.  Overflow of the buffer forces a checkpoint.
* **Ordering rule.**  Erasing a block and committing a checkpoint wait for `prog_done`: an old copy must outlive the new copy it is replaced by until the new one is on the flash.  This was a real bug found while writing the tests (garbage collection erased the source block before the relocated copies had finished programming).

## 3. Mount (`Ftl::mount`, `rebuild`)

1. Probe the first page of every block: meta block, data block, erased, bad.
2. Read the meta pages' headers; pick the newest checkpoint with a complete set of chunks and a commit page.
3. Load the map and the erase counts; drop entries that point into blocks whose erase count no longer matches the snapshot (the block was erased and reused since).
4. **Scan only the pages programmed since the checkpoint** (sequence number at or above the checkpoint's): each block is walked backwards from its last page until a page older than the checkpoint is met.  Torn pages are skipped.
5. Replay the journal of that checkpoint: a TRIM applies when the mapped page's sequence number is lower than the record's.
6. Rebuild the counters; the sequence counter restarts above the highest value seen.

**Bounded:** mount reads one page per block plus the checkpoint plus at most `CKPT_INTERVAL_PAGES` data pages, independent of how much data the drive holds (`mount_time_does_not_grow_with_the_data_on_the_drive`).  `Ftl::mount_stats()` reports probes, pages read, torn pages, groups dropped.  Without a checkpoint (a new drive, a cut during the first one) every programmed page is scanned.

## 4. Power-fail protection (`src/features/plp.rs`)

PLP is **off by default** (`Ssd::set_plp(true)` enables it); the hold-up budget is a *time* (`set_plp_budget_ns`, default 20 ms), not an energy model.

`Ssd::power_fail().await` (also the shell command `powerfail`) runs the sequence a hold-up capacitor would pay for:

1. Mark the controller failed: new commands are refused with an internal error.
2. Wait for writes already running (bounded by the deadline).  A write is on the flash when it completes: there is no write cache to drain.
3. `flush_meta`: write the pending TRIM journal.
4. If all of it finished inside the budget the shutdown counts as **clean**; otherwise the report says so and the tail is lost.

Without PLP, `power_fail` reports `plp = false` and flushes nothing: TRIMs not yet in the journal may come back, and the next boot counts an **unsafe shutdown** (SMART).

**Flush and FUA.**  There is no write cache: acknowledged writes are already on the flash.  Without PLP, Flush (and FUA) write the TRIM journal (`flush_meta`); with PLP they return at once, since the power-fail sequence writes it.

**Where the signal comes from** (`src/hw/power_fail.rs`).  A board runs `Ssd::power_fail_task(source)` as a task of its own: it waits on the source, runs `power_fail`, hands the report back to the source (`PowerFailSignal::held_up`, where a board whose rail can recover may reset the chip) and then does nothing more until power-up.  Sources:

| source | what it watches |
|---|---|
| `PinPowerFail` (feature `embedded-hal-async`) | the power-fail output of a supervisor chip or comparator on a GPIO (`active_low`, the usual `PFAIL#`, or `active_high`), with a debounce: a pulse shorter than it is counted as a glitch |
| `RailMonitor` | the supply rail through a resistor divider on an ADC channel (`RailConfig`, e.g. `usb_5v`), failing after `samples` readings in a row below `threshold_mv`; a failed conversion is counted, not taken as a failure |
| `SimPowerFail` (host builds) | a handle tests and the simulator `trigger`; it keeps the reports it was given |

Tests: `tests/power_fail_tests.rs`.

`Ssd::power_cycle` counts an unsafe shutdown only if the host did not shut down cleanly (`CC.SHN`) *and* the PLP sequence did not complete cleanly.

## 5. Multi-block writes (atomic write unit)

A write command of several blocks is all-or-nothing across a power cut unless Write Atomicity Normal has DN set.  The firmware holds the media for the whole command and tags each page's OOB with a **group** (id, index, count).  Mount applies a group only if every page of it is present and not torn; otherwise those pages are ignored and the previous mapping stays (`MountStats::group_pages_dropped`).

Limits: the old copies must still exist; garbage collection could erase an old copy while a group is half written (the window is one command long).  A driver that cannot store the tag (`NandDriver::tag_next_program` is a no-op by default; `NorNand` and the async array do not store it) gives no atomicity across a power cut.

## 6. Tests

`tests/powersafe_tests.rs` (12 tests): random workloads cut at many times with the invariants "acknowledged data survives, an unacknowledged write is either old or new but never garbage, a flushed TRIM stays"; cuts inside every checkpoint window; mount cost against drive fill; format without erase; the two flash-model cases; the PLP sequence with and without hold-up, with a too-short budget, and the shell command.  `tests/atomicity_tests.rs` sweeps cuts through a multi-block write.

## 7. Known limits

* TRIM is not durable until a flush, shutdown, journal page fill or checkpoint.  A cut before that may bring the data back.
* Hold-up is a time budget; nothing models capacitor energy, the load of the drain, or the cost of the checkpoint inside it.
* Paired-page corruption, retention loss and read disturb after a cut are not modelled.
* The retire and refresh flags of blocks are not persisted; after a mount the firmware rediscovers them.
* `size-tiny` has no metadata (full scan, TRIM not persistent).
* The KV store, NOR records and Opal state have their own persistence and are not covered by the PLP sequence.
* Checkpoints cost programs and erases (write amplification, wear): one checkpoint per `CKPT_INTERVAL_PAGES` pages, each about the size of the map; not tuned.
* Real flash needs a driver that reports torn pages the way the model does (a failed spare-area CRC or uncorrectable ECC on a freshly mounted page).
