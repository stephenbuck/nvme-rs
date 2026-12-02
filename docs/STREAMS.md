# Streams: investigation (control plane exists; placement does not)

**Correction first**: an earlier list of mine said Streams was "only rejected".  That was wrong.  The Streams directive control plane is implemented
(`src/features/directive.rs`, `docs/DIRECTIVES.md`, tests in `tests/directive_tests.rs`).  What is missing is that **a stream id changes nothing about where
data goes**: the write is validated, the stream is "opened", `stream_writes` counts it, and the data is placed like any other host write.  So "implement streams"
means *making streams influence placement*.  Layouts below are from memory of the NVMe Base Specification and unverified.

## What is there

* Identify directive (supported / enabled bitmaps; Enable Directive for Streams), Streams Return Parameters, Get Status, Allocate Resources,
  Release Identifier / Resources.  MSL 16 streams in total, SWS 8 blocks, SGS 1.
* Writes with DTYPE 1: stream id checked against the namespace's allocation, stream opened, counted (`stream_check` in the write path, `fw.rs:451`).
* DTYPE 1 is rejected while FDP is enabled (the two directives are exclusive in this crate).

## What is missing, and what the FTL already offers

The FTL (`hw/ftl.rs`) already has what FDP needed: write points per `(handle, die)` (`wp_ruh`), `write_ruh(lba, .., ruh, first_die, ndies)`, per-block `ruh` tags,
and a GC that keeps a tagged block's data together when asked (`GcRuh`, persistent isolation).  A stream is the same idea with the host naming a stream id instead of a handle.

| Piece | Idea | Size |
|---|---|---|
| Map stream -> write point | stream id `1..=MSL` to a handle index; `MAX_RUH` is 4 today, so either raise it to `MSL` (16: the `wp_ruh` / `wp_gcr` arrays grow 4x, a few hundred bytes) or hash several streams onto 4 handles | small; the hash is a policy choice |
| Route the write | `stream_check` returns the stream; `fw.rs` write loop calls `write_ruh(.., handle, 0, NUM_DIES)` like it does for `fdp_place` (stream writes cover all dies) | ~30 lines |
| GC | choose per stream: relocate into the same stream (like persistent isolation) or into the normal GC stream.  The spec's intent is that GC does not mix streams | ~20 lines |
| Release | Release Identifier closes the stream's open blocks (`close_all_write_points` exists for FDP; needs a per-handle variant) and Release Resources frees all of the namespace's | ~30 lines |
| Resource accounting | NSSA / NSSO already tracked; SWS / SGS meaning: SWS is the preferred write size (the NAND page group), SGS the granularity - with 1 page = 1 block here, SWS could be `PAGES_PER_BLOCK` or one die-stripe, unchosen | small |
| Controller reset | Streams state is cleared by reset today; the write points must close too | small |
| Tests | stream writes land in different blocks; GC keeps streams apart (WAF check like `fdp_tests`); release closes; reset clears; FDP and Streams exclusive | ~8 tests |
| Docs / shell | `DIRECTIVES.md`, an `stats`/`ftl` line per stream | small |

Estimate **about 150 lines plus tests**, mostly reuse of the FDP plumbing; the new work is the per-stream bookkeeping and a decision on `MAX_RUH`.
Cargo feature: `directives` already gates the whole directive set; a separate `streams` feature is possible but not obviously worth it (the placement code is shared with `fdp`,
so the FTL part would need `any(fdp, streams)` cfg).

## Open questions

1. **MAX_RUH 4 or 16?**  Streams as the spec names them are up to MSL (16 here); mapping onto 4 write points is simpler but merges streams.
2. **Streams and FDP are mutually exclusive** in this model (the spec has them as separate directive types; a controller may support one).  Keep it that way?
3. **GC policy** for stream data (isolate like persistent FDP, or only open-block isolation).
4. **Namespace-wide vs per-namespace streams**: the stream id space is per namespace in the allocation, but the write points are global; two namespaces writing stream 1 would share a handle unless the mapping includes the namespace.
