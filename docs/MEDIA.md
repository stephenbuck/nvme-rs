# The `Media` trait: the seam between the controller and the flash

`src/hw/media.rs`.  Everything the controller does with flash goes through `trait Media`; outside `hw/` nothing names `Ftl` or `Nand` any more.
This is the behaviour-neutral first step of docs/MULTICORE.md (option B) and the place a real NAND driver plugs in.

## What it is

* **Data path:** `read`, `write`, `write_ruh` (FDP), `trim`, `peek`, `is_mapped`, `lookup`.
* **Maintenance:** `bg_needed`, `background` (one GC / wear-leveling / refresh step), `format_namespace`, `set_wl_params`.
* **State reported:** `free_blocks`, `erase_spread`, `valid_pages`, the FDP handle queries, and the counters (`stats`, `nand_stats`, and their resets).
* **Power:** `power_cycle(self: Box<Self>) -> AnyMedia`: the flash survives, volatile state is rebuilt and the mapping recovered from the flash.
* **Simulation hooks** (default bodies do nothing, so a hardware driver ignores them): `inject_read_errors`, `inject_program_fail`, `set_endurance`, and `arm_cut` / `cut_gone` (a power cut armed at the
  n-th program or erase: that operation is torn, the later ones are undone at the next power cycle).  The shell's `inject` commands and the tests use them.
* `Ssd` holds `Rc<MediaCell>` (a `RefCell<AnyMedia>` plus an async lock; see below).  `Ssd::new()` uses `media::model()` (the `Ftl` over the NAND model, the only place the default is chosen); **`Ssd::with_media(impl Into<AnyMedia>, ver)`** takes any other.
  `Ssd::power_cycle` calls `AnyMedia::power_cycle`, so a wrapper or driver survives it.

## `AnyMedia`: static dispatch for the built-in media

The controller does not hold a `Box<dyn Media>`.  It holds an enum of the media this crate provides, each variant behind the feature that builds it:

| variant | media | feature |
|---|---|---|
| `Model` | `Ftl<Nand>`, the simulated NAND array | always |
| `Ram` | `RamMedia` | always |
| `File` | `Ftl<Cached<FileNand>>` (`media::FileFtl`) | `file-media` |
| `Other` | `Box<dyn Media>`: a media the crate cannot name (a board's flash driver, `Ftl<NandCtl<..>>`, a test wrapper) | always |

`AnyMedia` has the trait's operations as its own methods, so callers need no import and, for the built-in variants, the async ones await the media's own futures with no box.
`Other` goes through the trait (one boxed future per call).  `From` converts each built-in media (`Ssd::with_media(RamMedia::new(), ..)`); `AnyMedia::other(m)` wraps anything else.
`AnyMedia` also implements `Media`, so a wrapper can hold one (`tests/media_tests.rs`).

## Asynchronous interface

* **`read`, `write`, `write_ruh`, `peek`, `background` and `format_namespace` are async.**  The trait's methods return `MFut<'a, T> = Pin<Box<dyn Future<Output = T> + 'a>>` (one box per call);
  `AnyMedia`'s methods do not box for the built-in media.  They return the result only: no completion time (the timing model is gone, `TIMING_REMOVAL.md`).
* **`MediaCell`** (`src/hw/media.rs`) holds the media.  `lock().await` returns a guard (released on drop, waking waiters), so one operation runs at a time; `try_get()` is for readers that must not wait
  (shell display commands print "media busy"), `get()` panics if an operation is in flight (tests, shell inject commands, `ns_identify_nvm`, `admin_set_fdp`, vendor stats: **these would panic with a driver that suspends mid-call**),
  `summary()` / `wear()` give the counters live or from the last time the media was free.
* **No `RefCell` borrow of `mem` is held across a media await.**  Each worker takes a bounce page from `fw.pages` (allocated at start) for media transfers; Simple Copy staging is serialised by `fw.copy_gate`; Opal cryptographic erases are queued
  and run after the data callback.
* The model's behaviour: the full suite passes with the asynchronous FTL (`tests/media_tests.rs` runs the same workload on the plain model and on a counting wrapper and compares).

## What it does not do yet (read before building on it)

1. **Asynchronous, but serialised.**  A real driver can now suspend inside a media call (see above), but the lock admits one operation at a time, so there is no die / channel parallelism and no operation queue; a request / completion form with several operations in flight is not built.
2. **Debug and bench code reaches through the trait too**, so any implementation must provide `stats()` / `nand_stats()` as `&FtlStats` / `&NandStats` (the model's counters).  A driver has to fill the same structs or those become a separate reporting trait.
3. **The wear model leaks into the trait** (`erase_spread`, `set_wl_params`, FDP die / handle arguments): they describe the model's `Ftl`, not NAND in general.  A real implementation may have to split the FTL (translation) from the NAND driver (physical operations) into two traits.  The seam is here, that split is not.
4. **Cost.**  The built-in media are dispatched by a `match` on `AnyMedia`; `Other` (the boards' NOR driver among them) still pays a virtual call and a boxed future per operation.  Not measured.
5. A stack-limit note: `Sqe` / `Cqe` / `Ssd` growth can still trip `migrate_tests` on a 2 MiB thread (docs/NVMCMD.md); this change did not alter `Ssd`'s size in a way that matters there (the suite passes), but it was not measured either.

## Tests

`tests/media_tests.rs` (4 tests): every data-path command (write, flush, read, Trim, Dataset Management) reaches the media with the expected counts; the wrapper changes nothing a host can see (data, `host_writes`, `page_progs`, `valid_pages` equal to the plain model's);
a power cycle goes through `Media::power_cycle` and the wrapper keeps counting; garbage collection and Format reach `background` / `format_namespace`.
Tested only against the simulated media and a forwarding wrapper: **no real NAND driver exists to test the trait against**, so whether the interface fits one is unproven (see points 1 and 3).


## Asynchronous drivers (feature `nand-async`)

`AsyncNandDriver` (`src/hw/nand_async.rs`) is the interface for a NAND controller that completes by interrupt or DMA: `read` / `program` / `erase` are `async`, plus `read_oob` and `block_state` so the cache can be rebuilt at mount.
`Cached<D>` wraps one: it owns the cache (OOB, bad flags, erase counts, next page, statistics), `attach(drv).await` rebuilds it from the flash, and it implements the (async) `NandDriver` the FTL takes, so the FTL awaits the driver and other tasks run meanwhile.

**Limits, stated plainly:** operations are serialised by the media lock (no die / channel parallelism); the sync accessors listed above panic if they run while an operation is in flight.  Tested only with the simulated array made to
complete after a few polls (`tests/nand_async_tests.rs`: FTL round trip with garbage collection, `peek`, remount through `attach`, poll counting).  No real controller driver exists here.
