# Example: a WebAssembly program in the computational storage drive

This example writes a small program in Rust, compiles it to WebAssembly, downloads it into the emulated drive and runs it there, next to
the data, with the NVMe computational storage commands.  The program counts the words in text that sits in the drive's own memory, and
only its 16 byte answer comes back to the host.

```
just example-csd-wasm                          # the sample text
just example-csd-wasm path/to/some.txt         # your own text (up to 64 KiB)
just example-csd-wasm some.txt other.wasm      # and another module
```

Needs the `wasm32-unknown-unknown` target (the recipe adds it with `rustup` when it is missing).  Without `just`:

```
rustup target add wasm32-unknown-unknown
cargo build --release --target wasm32-unknown-unknown --manifest-path examples/csd-wasm/program/Cargo.toml
cargo run --release --example csd-wasm --features sim,cs-wasm -- [program.wasm] [text file]   # "" for the default module
```

## What is here

| file | side | |
|---|---|---|
| `program/src/lib.rs` | drive | the word count, `#![no_std]`, built as a `cdylib` for `wasm32-unknown-unknown` (about 600 bytes) |
| `program/Cargo.toml` | drive | its own crate, detached from the nvme-rs workspace; size-optimised release profile, `panic = "abort"` |
| `run.rs` | host | starts the simulated drive and issues the commands below (the `csd-wasm` example of nvme-rs) |

## The two namespaces

A computational storage drive has two kinds of namespace besides its storage ones (docs/COMPUTE.md):

* **Subsystem Local Memory** (SLM, NSID 3 here): memory inside the drive.  The host fills it with Memory Write (or Memory Copy from
  storage), reads it with Memory Read; programs read and write it directly.
* **Compute** (NSID 2): the engine that runs programs.  Programs are downloaded with Load Program, switched on with Program
  Activation, and run with Execute Program over a list of SLM *memory ranges*.

## Step by step

What the runner prints, and the command behind each line:

```
1. the drive: local memory of 256 KiB, backend ram
2. Memory Write: 181 bytes of text at 0x0
3. Load Program: 612 byte module (612 padded) into slot 4 as type 0xf0 (WebAssembly)
4. Program Activation: slot 4 active
5. Execute Program: returned 33 (words)
6. Memory Read of the summary: 3 lines, 33 words, 181 bytes, longest word 13
   trace: [3, 33]
7. checked against the host's own count: they agree.  Engine: 1 executes, 0 faults, 13447 steps
```

1. **The drive.** `Ssd::new()` is the whole controller, firmware and media on the simulator.  `sim::run(ssd.drive(...))` runs the
   firmware alongside the host code.
2. **Memory Write** (`slm_write`) copies the text into the SLM at offset 0.  Memory commands move whole dwords, so the runner pads the
   text with spaces, which the count ignores.
3. **Load Program** (`cp_load_program`) downloads the module into program slot 4.  Slots 0 to 3 hold the drive's own *device-defined*
   programs (crc32, count, fill, sum32); downloadable ones start after them.  The Program Type is `F0h`, this drive's vendor-specific
   type for WebAssembly (NVMe defines eBPF, `01h`, but no WebAssembly type).  The drive validates the module now: an import it does not
   provide, or no `run` / `_start` entry point, fails the command with Invalid Program Data.  Load Program wants a multiple of 4 bytes,
   so `wasm::pad_image` adds a custom section if needed (this module happened to need none).
4. **Program Activation** (`cp_activate`): a loaded program cannot run until it is active.
5. **Execute Program** (`cp_execute`) names the program, one memory range (`0..64 KiB + 16`), and two 64-bit command parameters, which
   become `run(p1, p2)`: the length of the text, and where to put the summary.  The program's `i64` result comes back in the completion.
6. **Memory Read** (`slm_read`) fetches the 16 byte summary the program wrote.  The trace is the values the program passed to `trace`.
7. The runner counts the text itself and checks that both agree.  The engine counters show one Execute and how many interpreter steps
   it took.

## The program's view

The drive runs the module in [`wasmi`](https://github.com/wasmi-labs/wasmi), an interpreter, with a fresh instance for every Execute.
The program cannot see the drive's memory directly: it imports four functions from module `nvme` (docs/WASM.md):

| import | |
|---|---|
| `mem_len() -> i64` | bytes in the Execute's memory ranges, laid end to end |
| `mem_read(off, ptr, len) -> i32` | ranges → the module's own linear memory |
| `mem_write(off, ptr, len) -> i32` | the module's memory → ranges |
| `trace(v)` | one value for the host to see (at most 64) |

So the word count reads the text through a 4 KiB window, chunk by chunk, carrying a word that straddles two chunks across.  An access
outside the ranges, an endless loop (the step limit) or a panic (`unreachable`) fails the Execute and counts as a fault; the drive
carries on.

Things to try:

* Change what the program computes (a byte histogram into the summary area; a search that returns the first offset of `p1`), rebuild
  with `just example-csd-wasm`.
* Make it misbehave: write outside the ranges, or loop forever, and see the Execute fail and `faults` go up.
* Load it from the simulator shell instead.  A shell line holds 128 bytes, so the module is first staged in the local memory, 24 bytes
  per `slm write`, and `prog load` takes it from there.  This makes the script and runs it:

  ```
  W=examples/csd-wasm/program/target/wasm32-unknown-unknown/release/csd_wasm_wordcount.wasm
  {
    echo "slm write 0 48656c6c6f20776f726c642e"                  # "Hello world." at 0 (whole dwords)
    xxd -p -c24 $W | awk '{h=$0; while (length(h)%8) h=h "0"; printf "slm write %d %s\n", 4096+(NR-1)*24, h}'
    echo "compute prog load 4 wasm slm:4096:$(stat -c%s $W)"   # the image from local memory
    echo "compute prog activate 4"
    echo "compute run 4 0:12,64:16 12 12"     # ranges 0..12 and 64..80; p1 = 12 bytes of text, p2 = summary at 12 of the ranges
    echo "slm read 64 16"
  } | cargo run -q --release --features sim,cs-wasm --bin shell
  ```

  which ends with

  ```
  ssd> compute run 4 0:12,64:16 12 12
  program 4 returned 2 (0x2)
  ssd> slm read 64 16
  00040: 00 00 00 00 02 00 00 00 0c 00 00 00 06 00 00 00  ................
  ```

  (0 lines, 2 words, 12 bytes, longest word 6: "world.").  The two ranges are seen end to end, so offset 12 of the ranges is SLM
  offset 64.

## Limits

* Execute Program moves at most the SLM transfer limit of range list and program data per command, and a range is at most the SLM's
  size (256 KiB here).
* The interpreter is not fast: this run took about 13,000 steps for 181 bytes.  On the RP2350 board the same module runs, slower still.
* Programs are volatile: a controller reset forgets them, as the NVMe computational programs specification requires.
