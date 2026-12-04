# File-backed media (`FileNand`)

`src/hw/file_nand.rs`, feature `file-media` (needs `std`).  The drive's flash is an ordinary file on the host: the data survives the process, and a test can open, damage and reopen the "flash".

```rust
let nand = Cached::attach(FileNand::open_or_create("drive.img")?).await;
let ssd  = Ssd::with_media(Ftl::new(nand), NvmeVersion::default());  // AnyMedia::File
```

It is an `AsyncNandDriver` (stateless I/O, `nand_async.rs`) put under the FTL by `Cached`.  The FTL does the translation, garbage collection and wear leveling; its checkpoint and journal (`POWER_SAFETY.md`) are pages in the file, so `Ftl::mount` rebuilds its state from the file after a reopen.

**Tested only on a PC** (`tests/file_media_tests.rs`, 9 tests): reopen, programmed pages and erase counts persisting, wear-out, a damaged page, a foreign or other-geometry image, an FTL that survives a close and reopen, a torn page skipped at mount, the whole firmware on a file across `power_cycle`.  Not tried on another operating system, a network file system, or a very large image.

## Layout

| offset | content |
|---|---|
| 0 | header, 4096 B: magic `SSDFNAN1`, version, page size, spare size, pages per block, blocks, CRC-32 |
| 4096 | block table: 8 B per block (program / erase count, bad flag, check byte) |
| after the table | one slot per page: `PAGE_SIZE` data bytes and a 96 B spare: a 32 B record (magic, lba, sequence, write-group tag, metadata length, CRC-32 over the data, the record and the metadata) and up to 64 B of the host's metadata / protection information |

All zero bytes in a slot = an erased page (reads as ones).  A slot that is not zero but whose record does not check out is a **torn** page: `read` fails (`Uncorrectable`), `read_oob` says `torn`, mount skips it.  The geometry is `config.rs`; opening an image of another geometry is refused with a message naming both.  The image is sparse: an empty drive takes almost no disk.

## Behaviour

* **Sync policy** (`SyncPolicy`): `Never`, `OnErase` (default), `EveryOp`; `sync()` flushes now.  A crash of the process loses nothing the file already holds (the host cache has it); a crash of the *host* can lose or tear what was not synced.
* **No errors to correct**: the file does not flip bits; `corrected_bits` is 0.  Endurance is `PE_ENDURANCE` (`set_endurance`); a worn block becomes bad.
* **Power-cut model**: not simulated here (`power_cut` is a no-op through `Cached`).  A torn page can be made by writing into the image (`poke`).

## Limits

* One opener: nothing locks the file against a second process.
* A page program is one write; it is not atomic against a host crash (that is what the torn-page check is for).
* The multi-block write atomicity of `POWER_SAFETY.md` §5 needs the group tag in the record: it is stored, so a mount that finds an incomplete group drops it.  Untested against a real crash, only against damage made by hand.
* `Cached::attach` reads every slot's record: mounting a large image reads the whole file.
* A flat file with no FTL (a logical block at a fixed offset) is not built; it would be a simpler `Media` for a drive that needs no wear model.

## Other files of a drive directory

`DriveFiles::in_dir` names `flash.img`, `otp.bin`, `nor.img` and (feature `pmr`) `pmr.img`: the Persistent Memory Region, exactly `PMR_SIZE` bytes, written through when bytes become persistent (`docs/PMR.md`).  `ssd-dump pmr` reads it.

## Looking inside the files: `ssd-dump`

`cargo run --features file-media --bin ssd-dump -- <cmd> FILE` prints what is in a backing file as JSON (read-only; no firmware is started, so a damaged
file is still described and each part says whether its checks passed).  Errors are `{"error": ...}` with exit status 1; a bad command line exits 2.

| command | shows |
|---|---|
| `otp FILE [--secrets]` | fuse words, decoded lifecycle / config / locks, UID, RoT key hashes, counters, CRC.  The UDS is redacted unless `--secrets`. |
| `nor FILE [--no-values]` | every log sector (header state, records with key, length, sequence, CRC, value), the live value of each key (`lba_formats` decoded: each namespace slot's LBA format, metadata size, PI type and location), the firmware slot table and whether each image matches its CRC |
| `flash FILE [--blocks] [--pages] [--lba N] [--page PPN] [--data]` | header and geometry, bad / erase-count summary, erased / programmed / torn / stale page counts, LBAs with a page in the host, KV and zoned regions; per block, per page, per LBA (newest first) or one raw slot on request, with each page's metadata (hex, the PI read at either end of it, and the data's guard to compare); `--data` adds page contents as hex |
| `pmr FILE [--data]` | the Persistent Memory Region image: size and whether it is the expected 128 KiB, nonzero byte count, runs of nonzero bytes (gaps under 16 bytes merge; 64 listed at most); `--data` adds each run as hex |
| `dir DIR` | the files of a `shell --dir DIR` drive in one object (`pmr` is `{"absent": true}` when there is no `pmr.img`) |

The flash numbers describe pages, not the FTL's mapping: a trimmed LBA still has its old page until garbage collection erases it, and the FTL's journal is
not decoded.  Layouts are decoded from this firmware's own formats (`file_otp.rs`, `file_nor.rs`, `file_nand.rs`); the region split uses this build's `config.rs`
and is only given when the image has this build's geometry.
