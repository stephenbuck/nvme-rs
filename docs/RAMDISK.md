# RAM disk media

`RamMedia` (`src/hw/ram_media.rs`) is a `Media` that keeps logical blocks in memory: no FTL, no NAND model, no mapping table, no garbage collection, no wear, no bad blocks, no ECC.
Write amplification is exactly 1.  It exists as a fast test fixture, as a baseline that separates host-path cost from FTL cost, and as the media of a target that has RAM but no flash.

It replaces the **whole drive's** media, not one namespace: all namespaces of a subsystem are LBA ranges of one `Media` (see `NsEntry::base`).  A drive with one RAM namespace
and one flash namespace would need a per-namespace backing and a dispatch in every data path; it is not implemented.

## Create one

```rust
// the whole drive on RAM (the data is lost over a power cycle)
let ssd = Ssd::new_ram();

// options
let media = RamMedia::with_blocks(1 << 16)                       // capacity in 4 KiB blocks (default: the drive's LOGICAL_BLOCKS)
    .with_timing(RamTiming { read_ns: 2_000, write_ns: 5_000 })  // virtual latency (default 0)
    .persistent(true);                                           // keep the data over power_cycle (default: lose it, like DRAM)
let ssd = Ssd::with_media(media.boxed(), NvmeVersion::default());
```

From the shell binary: `cargo run --release --features sim --bin shell -- --ram`.

## Behavior

* Pages are allocated on first write; a trimmed or formatted page goes to a pool and the next write reuses it, so a steady workload allocates nothing after warm-up.
* A read of an unmapped or out-of-range block returns zeros (out of range also returns an error); a short write zero-fills the rest of the page.
* `free_blocks()` is the unwritten capacity in erase-block units, so the shell's and SMART's free-space figures stay meaningful.
* Not modelled: fault injection (`inject` commands do nothing), FDP (`fdp_mode` is `None`), die placement, wear (`wear`/`bad` report zeros).
* Tests: `tests/ram_media_tests.rs`.
