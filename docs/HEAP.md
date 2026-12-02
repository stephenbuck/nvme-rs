# Investigation: `heapless` and fewer heap allocations

Status: **investigation only; nothing adopted, nothing compiled.**  No crates.io access here.  heapless facts are from its [0.9.3 `lib.rs` on docs.rs](https://docs.rs/crate/heapless/0.9.3/source/src/lib.rs); re-check versions and MSRV before use.  Counts below are `grep` counts over `src/` (they overcount tests/sim code and undercount indirect allocation such as `to_vec`).

## Where the heap is used

About 780 lines mention `Vec`, `vec!`, `Box`, `Rc`, `String`, `format!` or `VecDeque`.  By kind:

| Kind | Rough count | Examples | Nature |
|---|---|---|---|
| Functions returning `Vec<u8>` (encoders) | ~100 | Identify builders (`controller/nvme.rs`), Opal tokens (`cmdset/opal.rs`, 93 lines), MCTP packets (`transport/mctp.rs`), TCP PDUs (`nvmetcp.rs`), log pages (`telemetry.rs`), vendor/compute/KV payloads | **per-command temporaries**; sizes bounded by spec or config |
| `vec![0; N]` buffers | ~70 | page buffers (`ftl.rs`), bounce copies, `pciem.rs` | temporaries, N known at build time |
| Struct fields `Vec` / `VecDeque` / `BTreeMap` | ~130 | FTL tables, NOR sector table, supervisor nodes, TCP pending / aer lists, MCTP queues | **long-lived state**; size fixed by config or a small bounded set |
| `Rc` / `RefCell` sharing | ~50 | shell terminal, uart, pciem inner | mostly sim / front ends |
| `Box::pin` / `Box<dyn>` | ~12 | `pciem.rs` in-flight tasks, tests | dynamic task set |
| `String` / `format!` | ~33 | shell, logs, NQN handling | text |

Largest by size (all from compile-time constants): simulated NAND `data` (`TOTAL_PAGES * PAGE_SIZE` = 32 MiB with the current config) and simulated host memory (`HOST_MEM_SIZE` 4 MiB).  These are **models of hardware that does not live in RAM on a real board** (real NAND, a real host), so they leave the heap by being replaced, not optimised.  The firmware's own tables are small: `l2p: Vec<Option<u32>>` of `LOGICAL_BLOCKS` entries (about 8192 x 8 bytes = 64 KiB), `page_valid` (8 KiB), block table (`TOTAL_BLOCKS` = 128 entries).

Already heap-free: the shell command path, PRP/SGL walking (PageList, DescChain), the watchdog, the status LED (see `SHELL.md`, `PRP.md`, `SGL.md`, `WATCHDOG.md`).

## What heapless offers

* `Vec<T, N>`, `String<N>`, `Deque<T, N>`, `BinaryHeap`, `IndexMap` / `IndexSet`, `LinearMap`, `HistoryBuf`, `SortedLinkedList`: fixed capacity set by a const generic, inline storage, no reallocation; operations that could overflow return `Result` (`CapacityError`).
* `spsc::Queue` (needs only load/store atomics), `mpmc::MpMcQueue` and the `pool` module (lock-free `Box`, `Arc`, `Object` over a static pool; needs CAS / wide atomics or `portable-atomic`).
* Optional features: `serde`, `defmt` (the crate already uses defmt), `portable-atomic`, `zeroize`.

## Fit

* **Per-command encoders** (the biggest group): `heapless::Vec<u8, N>` with the spec maximum as N is a drop-in return type, but `push` and `extend_from_slice` become fallible, so every encoder gains `?` or `.ok()`.  For fixed layouts (Identify, log pages) a plain `[u8; N]` is simpler and cheaper than any container; that is what the PRP/SGL work did.
* **Long-lived tables**: `[T; N]` (or `Box<[T]>` allocated once) beats heapless::Vec when the length is a compile-time constant, as for the FTL tables.  heapless::Vec fits where the *count* varies up to a bound (supervisor nodes, TCP pending commands, MCTP reassembly queue, NOR sector bookkeeping).
* **Stack cost**: inline storage moves bytes from heap to stack or `static`.  A `Vec<u8, 4096>` in a future makes the future 4 KiB larger; the tests already hit a 2 MiB stack limit once (migrate test).  Large buffers belong in a pool or a `static`, not in async locals.
* **`Rc<RefCell<..>>`, `Box::pin`**: no heapless equivalent that removes the need; `pool::Box` could back them but requires atomics (Cortex-M0 lacks CAS; `portable-atomic` needed).  Best left for sim and front ends, or replaced by `StaticCell` / embassy task pools.
* **`String` / `format!`**: `heapless::String<N>` with `core::fmt::Write` removes `format!` (as `ShellOut` did).
* **Cost of a dependency**: another crate in the tree, `defmt` and `serde` features to keep consistent; the existing own types (`PageList`, `ShellOut`) show that small purpose-built buffers are also viable.

## Plan, in order of payoff per effort

1. **Decide the target.**  "No heap at all" (drop `alloc`, no allocator) is a large job: ~100 encoders, ~130 state fields, async tasks that box futures in `pciem.rs`.  "No allocation after init" is cheaper and gives most of the real-time benefit: allocate long-lived state once at boot (already so) and remove per-command allocation.
2. **Measure first.**  A counting `#[global_allocator]` in the tests (std, sim) can report allocations and bytes **per command type**; rank the encoders by frequency x size.  Not done here.
3. **Per-command hot path**: read/write/flush/identify/get-log-page.  Replace `Vec<u8>` page copies with caller-supplied `&mut [u8]` (the model already moves data between pooled pages) and Identify/log builders with `fn build_into(&mut [u8; 4096])`.
4. **Bounded collections** (TCP pending, AER lists, MCTP queues, supervisor nodes) to `heapless::Vec` / `Deque` with the existing limits (`QUEUE_DEPTH`, `MAX_IO_QUEUES`, ...).
5. **Static tables**: FTL `l2p` / `page_valid` / `blk` as arrays in a `StaticCell` (the model needs `Ssd` placed in a static anyway; see `tasks.rs`).
6. **Leave alone**: simulated NAND / host memory (sim-only), `Rc` in sim terminals, test code.
7. **Guard**: add a test feature with a counting allocator that fails any allocation after `Ssd::new()` on the paths already converted (a regression net like the PRP/SGL heap-free check).

## Risks

* Capacity overflow turns into runtime errors: each bound must map to an NVMe status (usually Invalid Field / Data Transfer Error) and be tested at the limit.
* Const-generic sizes spread through APIs; some public signatures (`-> Vec<u8>`) would change, breaking callers and tests.
* Stack growth and future size (see above) need checking on the real target; not measured here.
* `heapless` 0.8 -> 0.9 is a breaking change between minor series; pin the version.

## Not done

No crate added; no allocation counting; no conversion beyond what earlier work (shell, PRP/SGL, watchdog) already did.

## Update: Identify Namespace output

Identify Namespace (and the other namespace Identify structures: CNS 00h/02h/03h/10h/11h/12h/13h) is now built **in a PRP pool page of controller DRAM** and DMAed from there; nothing on that path allocates.  The `admin_identify` command already used a pool page; the remaining heap pieces were removed:

* `ns_name()` returns a stack `NsName` (no `format!`); `FwUpdState::active_rev()` returns a stack `FwRev`.
* The `Vec`-returning `build_identify_ns`, `build_identify_namespace` and `build_zns_nvm_identify` are gone; use `write_identify_ns` / `write_zns_nvm_identify` on a page.
* Controller lists (CNS 12h / 13h) use a fixed `CtrlIds`; the host-side `identify_namespace` / `identify_allocated_ns` parse in place (`host_with`), and `IdNs.lbafs` is a fixed `LbafList` (derefs to a slice).
* `tests/identify_heap_tests.rs` counts allocations with a per-thread counting allocator while the controller serves each Identify command (the simulator's own scheduler is excluded) and requires zero.  Putting a `Vec` into `ns_identify_nvm` makes it fail.
* Still allocating elsewhere: host-side helpers that return `Vec` (lists of NSIDs, descriptors), Namespace Management, the other builders listed above.

## Update: admin command output

Admin command output is assembled in a **PRP pool page** (`admin_page_begin` / `admin_page_with` / `admin_page_send`, or `admin_page_out` with a builder closure over a `PageW` writer) and DMAed from there; `admin_data_out(&[u8])` now also goes through a pool page instead of the fixed admin staging buffer.  Converted: Directive Receive, Get Features APST, Security Receive (info, Level 0 Discovery, ComPacket response), Migration Receive (state blob), Track Receive (dirty log), Supported Log Pages and Feature Effects (visitor functions `for_each_supported_lid` / `for_each_builtin_feature`).  Get Log Page and Identify already used pool pages.

`tests/identify_heap_tests.rs::admin_command_output_stays_off_the_heap` counts allocations for 11 log pages, 6 Get Features, Directive Receive, 2 Security Receive forms, Migration Receive and Track Receive, and requires zero; inserting a `Vec` into the migration or Level 0 builders makes it fail.

Not covered / still allocating: vendor log pages (`vendor_log` and vendor admin handlers return `Vec` by API), NVMe-MI Receive (response held as a `Vec`), the *input* side (see the next section), the migration dirty map (`BTreeMap` state), and the host-side helper methods.

## Update: admin command data input

Admin data the host sends is now read **in place from a PRP pool page**: `admin_data_in_with(prp1, prp2, len, |bytes| ..)` DMAs the host buffer (at most one page) into a pool page and runs the closure on the controller-DRAM bytes, with no `Vec` copy and no use of the old fixed admin staging buffer.  The closure must not touch `Ssd::mem` (it is borrowed) and cannot await; handlers parse into stack values and apply them afterwards.

Converted and measured at zero allocations: Set Features APST (validated, parsed to `[ApstEntry; 32]`), Timestamp, Host Behavior Support, Rate Limit, Host Identifier, Firmware Image Download (copied straight into the download image; a retransmit does not grow it), Namespace Attach (controller list parsed into a stack `CtrlIds`; lists that are empty, unsorted, out of range or longer than the controller count are Controller List Invalid), and Migration Set State (`Parsed` uses `SmallVec` fixed lists; a blob listing more than 16 queues or namespaces is refused, where before any count up to 255 was accepted).

Converted to read in place but **not** measured (they allocate for other reasons, below): Namespace Create (fields read out of the page), Security Send (ComPacket parsed as a view, `unwrap_compacket_ref`) and NVMe-MI Send (request data passed to `mi_command_parts` without assembling a request buffer).

`tests/identify_heap_tests.rs::admin_command_data_input_stays_off_the_heap` runs nine of these (APST, timestamp, HBS, rate limit, host id in both widths, fw download retransmit, NS attach, migration Set State) under the counting allocator, requires zero allocations and checks the command really parsed its data (success, or Namespace Already Attached for the repeated attach).  Injecting a `Vec` into the rate-limit, NS-attach and migration-parse paths each makes it fail.

**Still allocating on the input side** (state kept or API by design, not measured by that test): the first Firmware Download of a fragment (the image `Vec` grows), `opal_process` (the TPer builds its response `Vec`), NVMe-MI Send (the response `Vec` is kept until Receive; Security Send and MI Send are not in the zero-allocation test for that reason), Compute program download and memory-range sets (`s.image`, `Vec<MemRange>` are state), vendor admin commands (`VendorCmd.data_in: Vec<u8>` is public API, so `admin_data_in` remains as a copying wrapper for it), and Namespace Create's table update (`Vec` of entries).  The old admin staging region of device DRAM is no longer used for admin data; its place now holds the per-worker scratch pages (see the I/O section).

## Update: I/O paths

A command's trip through the firmware workers (`process` and the `do_*` handlers) now makes **no heap allocation** for Read, Write, Flush, Trim, Compare, Verify, Write Zeroes (both modes), Write Uncorrectable, Simple Copy, SGL transfers, PRP-list transfers, ZNS read / write / append / zone management, Subsystem Local Memory read / write / fill / copy, and KV Retrieve / Exist / Delete / List.  What had been allocating, and what replaced it:

* **Arbiter** (`arb_pop`): a `Vec` of queue ids on every dispatch (two more in weighted mode) became a membership predicate; the per-SQ FIFOs and the dispatch log are created with their final capacity (`QUEUE_DEPTH`, 8192), so pushing does not grow them.  This was the only allocation on a plain read or write.
* **Error log**: created with capacity 64 (it never holds more).
* **Write Zeroes** uses a static zero page; **Verify** and **Compare** read the media into a per-worker **scratch page** of controller DRAM (`SCRATCH_OFF`, one page per worker, in the place the unused admin staging buffer had).
* **Simple Copy** reads every source block into a 256 KiB **copy staging area** of controller DRAM (`COPY_OFF`, sized for `COPY_MAX_BLOCKS`) before writing, keeping the "sources first" semantics; the copy runs as one synchronous step with no await, so workers cannot use the area at the same time and no lock is needed.  The range list is a stack `SmallVec`.  Device DRAM grows by about 284 KiB.  `concurrent_copies_share_the_staging_area` runs two copies at once and checks both results.
* **KV**: the key is a stack slice; List builds its reply in place in the staging buffer.  **ZNS write / append** and **Memory Write** copy from the staging buffer straight into the zone / memory; **Memory Copy** copies range by range (destination is checked not to overlap a source).

`tests/identify_heap_tests.rs` asserts zero allocations on the firmware side with the counting allocator: `io_commands_stay_off_the_heap` (read / write 1, 8, 32 blocks, flush, trim), `io_workload_stays_off_the_heap` (a few hundred mixed commands on used and fresh LBAs, including PRP lists), `nvm_commands_stay_off_the_heap` (verify, write zeroes, write uncorrectable, compare, copy, ZNS read) and `command_sets_stay_off_the_heap` (KV, ZNS, SLM, SGL; the host helpers' own allocations are not counted, only those on a firmware worker's stack).  Injecting a `Vec` into the arbiter, Verify, KV Retrieve, ZNS write and Copy each makes it fail.

**Two causes were in the stand-in Embassy crates, not the firmware**: the stand-in `Channel` and `MultiWakerRegistration` kept wakers in a `Vec` and piled up duplicates; they now behave like the real ones (deduplicated, fixed array).  The measurement of the real crates is not done.

**Still allocating on the I/O side** (not measured): KV Store (the key and value are state: one allocation each), Execute Program (the interpreters, the eBPF trace, the range list and the parameter copy), vendor I/O (`VendorCmd.data_in: Vec<u8>` is public API), the FTL / GC / write-buffer bookkeeping when the mapping tables themselves grow (tests reuse LBAs and write fresh ones, but the tables are allocated at construction as far as the measurements show), the migration dirty log when tracking is on (`BTreeMap`), Reservation commands, Opal-locked I/O checks, and any path with NOR attached.  Allocation counts are for the simulated build with stand-in crates, with the default features plus `sim,pciem,defmt`; paths behind other cfgs were not run.  A zero count in the simulator says nothing about stack size, which grew: the per-worker futures carry a few more stack arrays.

## Update: Persistent Event Log

Logging an event (`pel_push`, used by power-on, SMART, thermal, Set Features, timestamp, firmware commit, format, sanitize and namespace-change events) no longer allocates: the event store is a `Vec` reserved at its full 64 KiB (`PEL_MAX_BYTES`) when the controller is built, so appending never grows it and dropping the oldest event on overflow only moves bytes.  Get Log Page 0Dh already assembled the log one pool page at a time; nothing on that path allocates either.  After a power cycle the saved events are copied back into a freshly reserved store.

`persistent_event_log_stays_off_the_heap` (tests/identify_heap_tests.rs) starts from an empty store, with no warm-up of the log, logs enough Set Features events to fill the store and overflow it twice, and reads the log (establish context, three reads, release) under the counting allocator: 0 allocations (it was 7, all growth of the store, before).  Putting a `Vec` in `pel_push` makes it fail.

Left alone: the 64 KiB is a heap allocation made once at construction, not a static array (a true no-heap build would make it a `[u8; 65536]` or a static buffer); and the power-cycle save (`into_persist`) clones the store, which is not an I/O or event path.  The host helpers (`pel_snapshot`, `parse_pel`) return `Vec`s by design.

## Update: feature processing (`src/features/`)

Everything the features area does while the controller runs now makes **no heap allocation** (measured with the counting allocator on the firmware side; host helper code and test scaffolding are not counted):

* **Get / Set Features**: all 256 feature ids, each read and written back, from a cold start and again warm (`feature_commands_stay_off_the_heap`).  The data-carrying ones were the admin input/output work above.
* **Telemetry / trace** (`telemetry.rs`): the trace is a ring of 64 fixed 120-byte lines written with `core::fmt` straight into the slot (`trace_fmt`; the five callers that used `format!` now pass `format_args!`); a snapshot is three fixed data areas plus a 96-byte reason, built in place with a truncating writer (text that does not fit is cut, as the page always did).  `NsState::free` (used by the namespace summary in the snapshot, by Namespace Create and by the shell) no longer clones and sorts the namespace table.
* **Self-test** (`selftest.rs`): the results list is reserved for its 20 entries (the insert that exceeded it was the growth), the namespace list is a stack `SmallVec`, and the media blocks are read into a PRP pool page instead of a `vec!` page.
* **Reservations** (`rsv.rs`): the registrant list is a fixed `SmallVec` of 32 (a 33rd is refused with Capacity Exceeded), per-namespace state is a table indexed by NSID, the preempt temporaries are on the stack, Reservation Report is written into the staging buffer without cloning the state, and the notification log is reserved.
* **Directives / streams** (`directive.rs`): per-namespace stream state is a table indexed by NSID, open streams are a bit mask, write counters a fixed array (previously three `BTreeMap`/`BTreeSet`, one insert on the first write of each stream).
* **Shadow doorbells** (`dbbuf.rs`): the command-id to queue map is a fixed table sized for every queue slot (it was a `BTreeMap` inserted and removed per command).  **MSI-X**: the message log is reserved at its 4096 limit and draining it keeps the reservation.  **Saved features**: the list is reserved (bounded well under its 64 entries by saveable features times vectors).
* **Event log**: the earlier section.  Arbiter, rate limit, timestamp, HBS, keep-alive, thermal, lockdown, NSWP, APST and the other features were already clean or are covered above.

`features_stay_off_the_heap` runs stream writes (each stream's first), shadow doorbells, MSI-X, reservation register / acquire / report / release, telemetry create and read, four short self-tests to completion and a Set Features with Save, and requires zero; putting a `Vec` into the trace, stream accounting, reservation acquire or self-test result handling makes it fail.  (The shadow-doorbell insert is on the host side of the model, so that path is covered only by the table itself, not by a failing mutation.)

Still allocating in `features/` (not measured, or by design): the rate limiter's per-namespace `BTreeMap` (a node is allocated the first time a namespace gets a limit), the NSWP per-namespace `BTreeMap` (same), the saved-features replay and the power-cycle save (they clone lists once per power cycle), the host-side helpers and parsers (`parse_*`, `get_apst`, `streams_status`, `msix_take_messages`, the builders in `power.rs` used by tests), Get LBA Status host side, and all of `power.rs`'s `Vec` builders when called by tests.  A static `Box` for the reservation table is allocated once when the controller is built.

## Update: namespace processing (`src/controller/ns.rs`)

Namespace Management (create, delete one / all), Namespace Attachment (attach, detach), the Changed Namespace List log, the allocated-namespace identifies and the namespace part of Identify Controller make **no heap allocation** on the firmware side (`namespace_processing_stays_off_the_heap`, from a cold start, counting only firmware task frames).

* **Table**: `NsTable` is a fixed array with one slot per managed NSID (NSID 1, then 6..8), so slot order is NSID order, lookup is an index and the table is `Copy` (a snapshot is a stack copy).  It replaces a `Vec` that was pushed and sorted on create, retained on delete and cloned by `list()`, `persist()` and `first_fit()`.
* **Free space / first fit**: both walk the namespaces in base order with a bit mask (`NsState::holes`), no clone, no sort.
* **Changed Namespace List**: a bit mask per slot; the log is written in ascending NSID order straight into the output page.
* **Delete**: the targets are an `NsTable` on the stack (it was `Vec<NsEntry>` / `vec![e]`).
* **Persist / restore**: `persist` is a copy; `write_bytes` writes the NOR record into a fixed array (`to_bytes` is a wrapper that makes the `Vec` the NOR record list wants); `from_bytes` fills a table and rejects more entries than slots, as well as the earlier checks (overlap, range, duplicate / unmanaged NSID).
* **Async events**: the pending-event list is reserved for its 16 entries at construction (a namespace change raising an event used to grow it).
* **Identify Controller** (reached by the capacity fields): the power state descriptors are written in place (`write_power_state_descriptors`) instead of through a `Vec`.

A `Vec` in `first_fit` or the create path makes the test fail.

Still allocating around namespaces (not changed): with a NOR attached, `ns_persist` waits for the NOR service, which builds its whole record list and a signal per sync (`nor_collect`, `nor_sync`); the host-side helpers (`ns_create`, `ns_attach_ids`, `identify_*`, `changed_ns_list`, `build_ctrl_list`, `parse_ctrl_list`, `build_ns_create_data`) and `ns_summary()` return or build `Vec` / `String`s (`ns_summary_to` writes into a caller's writer without one).  Format NVM with many namespaces was measured with the default table only.

## Update: vendor commands (`src/cmdset/vendor/real.rs`)

The built-in vendor admin commands (C0h clear, C2h statistics, C3h loopback, C4h status echo, C6h banner, C9h-CCh OTP and root-of-trust, CEh RoT status), the vendor I/O commands (80h, 83h, 84h), the vendor log page (C0h) and the vendor feature (C0h) make **no heap allocation** on the firmware side (`vendor_commands_stay_off_the_heap`; the first host command of a run, which grows the stand-in admin queue's storage, is excluded as warm-up).

* **One handler form**: `VendorBufFn` = `fn(&Ssd, &VendorReq, &mut [u8]) -> VendorDone`, registered with `vendor_register_admin_buf` / `_io_buf` / `_log_buf`.  The host data arrives as a slice of controller DRAM (an admin command's PRP pool page; an I/O command's staging buffer) and the handler writes its reply into the copy area, cut to the transfer length; the firmware copies it into the page (admin) or the staging buffer (I/O) and DMAs it.  Handlers cannot await and must not touch `Ssd::mem` (it is borrowed while they run).
* **The closure form was removed** (`vendor_register_admin` / `_io` / `_log`, `VendorCmd` / `VendorResp`, `Rc<dyn Fn>`), and with it the last heap use in `vendor.rs`: the registry is fixed tables indexed by opcode / identifier (`Tab<T, N, BASE>`), features take a `fn` validator.  The host helpers `vendor_admin_cmd` / `vendor_io_cmd` allocate by nature and exist only with feature `host`.
* **Built-ins** use it.  The statistics page is built into a 128 byte stack array; `rot_status_into` and `write_power_state_descriptors` style helpers write in place; the attestation key derivation message (`alias_key`) is a stack array.
* **Held resources**: an admin vendor command keeps one PRP pool page for its busy time (`busy_ns`) as well as its transfer.

A `Vec` in a built-in handler (checked on loopback) makes the test fail.

## Update: Identify and log builders (`src/controller/nvme.rs`), KV and ZNS

* `nvme.rs`: every function returning `Vec` / `String` (`build_*`, `parse_*`, `get_str`, `IdCtrl`, `supported_lids`, `builtin_feature_effects`) is behind feature `host`.  The firmware uses the `write_*` / `for_each_*` forms.  Two firmware callers that built a whole Identify page to read the PCI ids now use `PCI_VID` / `PCI_SSVID`; NOR restore of the error log uses `parse_error_log_each` (a callback).
* `kv.rs`: the store is a sorted table of `KV_MAX_KEYS` slots and a `KV_CAPACITY` byte arena, **allocated once at construction**; Store copies the value from the staging buffer into the arena (compacting when the end is reached), Retrieve and List copy back out.  No allocation per command.  The PRP pool is not used: its four pages are for transient transfers and the store is state.
* `zns.rs`: the zone table is a fixed array, zone data one boxed allocation at construction, Report Zones is written in place in the staging buffer.  The builders / parsers returning `Vec` are behind `host`.
* Page-sized `vec!` sites still in firmware code, and where a pool page can and cannot be used: `docs/PAGE_BUFFERS.md`.

## Update: NOR processing (`src/hw/nor.rs`)

See `docs/NOR.md`, "No heap in NOR processing".  Measured by `nor_processing_stays_off_the_heap`: the store (`put`, rotation, snapshot), the
flush pass, namespace persistence (it no longer builds a record list or a `Signal` per sync: fixed 16 sync slots), and Firmware Commit
make no allocation, except the first fill of a RoT slot's RAM copy.  `to_bytes` / `boot_collect` were replaced by `write_bytes` /
`boot_info_bytes` (stack buffers).

## Update: page buffers, FTL, PI metadata, uncorrectable marks

Measured with the counting allocator (zero allocations): garbage collection under random overwrites (more than 50 GC runs in the window) and the PI / metadata commands (Format with PI, write with and without host metadata, read, Verify, Write Zeroes, Write Uncorrectable, Trim).  Changed: FTL relocation page and `rebuild` scratch, `page_valid` bit set, uncorrectable marks as a bit set, PI metadata store as one boxed array (feature `pi`), Load Program / Memory Range Set Management from the pool page, `RangeSet` inline.  Details and the list of paths that **still allocate and are unmeasured** (Opal, MCTP, NVMe/TCP, Execute Program storage, console, NOR, RoT, migration, reservations): `PAGE_BUFFERS.md`, "Implemented".


## Asynchronous media (one box per media call)

`Media` is a trait object whose async methods return `Pin<Box<dyn Future>>`, so **each media operation (read, write, peek, background step, format) allocates one box**.  This is the one deliberate exception to "no heap allocation on the data path";
`tests/identify_heap_tests.rs` does not count allocations that come from `media::Media>::` frames.  Everything else stays allocation-free: the per-worker bounce pages (`fw.pages`) are allocated at start and only taken and given back.
Removing the box needs a generic (non-`dyn`) media type or a per-worker future slot; not done.

## Update: PRP page pool or an object pool? (survey, nothing converted)

`tests/alloc_survey_tests.rs` (run with `--nocapture`, prints `SURVEY` lines) counts allocations on the paths the earlier measurements did not cover.  Counting excludes the simulator's own timer queue and the media boxes (counted apart).  Measured against the simulator only:

| Path | Firmware allocations |
|---|---|
| Write / Read / Flush / Trim (1, 8, 32 blocks) | 0 (the media box count printed per command is approximate: the filter is by backtrace frame) |
| Execute, device program (CRC-32, fill) | 0 for the data: `Ssd::staging` is gone, the range descriptors and the program data are read in place from controller DRAM under one borrow (no await between the DMA and the end of the run) |
| Execute with a range set | 0 (the same path) |
| Parked Execute list (`Vec<Parked>`) | grows only on the first pushes; `Vec::remove` keeps the capacity |
| PMR BAR read, durable BAR write | 0 |
| PMR BAR write in lossy mode | 0: the undo log is a ring of `UNDO_MAX` entries of `UNDO_BYTES` bytes, allocated once with the region (a write longer than `UNDO_BYTES` takes one entry per chunk) |
| New shell commands (`lba`, `blocks`, `otp`, `rot`, `zrwa`, `streams`, `opal`, `nswp`, `pi`, `snap`, `diff`, `watch`) | 0 in the firmware; `virt` and `topology` allocate one host-side row list |

The harness's "firmware" attribution matches on task names that also appear in the `Join` type names, so a host helper polled inside the firmware future can be counted; the `ALLOC_BT=1` environment variable prints where each allocation comes from.  Check any non-zero row that way before acting on it.

**Does the PRP pool fit?**  The pool (`PRP_POOL_PAGES` = 8 pages of controller DRAM, FIFO, `acquire().await`) hands out whole 4 KiB pages that live for one command's DMA.  It fits transient page-sized buffers and nothing smaller.  Of the remaining allocators:

- `Ssd::staging` copies up to a worker staging buffer.  The Execute code only reads the copy (ranges, then program data).  A fix needs no pool: read from `mem.dev` under the borrow, or copy the (small) range descriptors into a `SmallVec` and take the program data by slice.  The borrow would have to be dropped before any `await`; that needs checking, not assumed.
- The PMR undo log is a fixed-limit list (`UNDO_MAX` = 256) of small entries.  A fixed array in `PmrState` (or a ring) removes the allocation; a pool adds nothing, since a page per entry would waste 4 KiB for a few bytes.
- `Vec<Parked>`: reserve `CP_MAX_PROGRAMS`-ish capacity at start, or use `SmallVec`/`heapless::Vec` with a bound, which also bounds the number of queued Executes (it is unbounded now, apart from queue depth).
- Media boxes: neither pool helps.  A future has a different size per media type; the options remain a generic media type or a per-worker slot for the future (as above).

**Object pool** (a fixed array of slots plus a free list) pays when the same object type is created and dropped on a hot path: the media future per worker, and the undo entries.  For these, a plain fixed array beats a general pool.  For everything else the existing "fixed capacity at start" pattern is enough.

Suggested order, if you want conversions: `staging` (one per Execute, easiest), PMR undo log, `Vec<Parked>` reserve, then the media future slot (the large one, and it changes the `Media` trait).  Not done in this pass.


## Update: `staging` and the PMR undo log converted

* **`Ssd::staging` removed.**  `do_execute` borrows `Ssd::mem` once after the data DMA and parses the range descriptors and hands the program data to the program as slices of the worker's staging buffer.  The borrow is held to the end of the run: there is no `await` after the DMA, the programs run on the SLM cell and on slices (they never touch `Ssd::mem`), and the guard is dropped before the completion is parked.
* **PMR undo log**: `UndoLog`, a ring of `UNDO_MAX` (256) `Undo { off, len, old: [u8; UNDO_BYTES] }` (64 bytes of old data per entry) in one boxed slice made with the region.  A lossy write of at most 64 bytes uses one entry (every BAR4 access does: at most 8 bytes); `pmr_write` of more takes `ceil(len / 64)` entries, so `pmr_unflushed()` and `lost_writes` count entries, not calls, for such writes.  When the ring is full the oldest entry becomes durable, as before.  A power cycle moves the ring with the region (`PmrPersist`) and allocates a fresh one for the controller that was taken apart (once per power cycle).  Tests: `tests/pmr_tests.rs`, `tests/alloc_survey_tests.rs`.
