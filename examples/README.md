# Examples

Worked, end-to-end examples: each directory builds something, runs it against the emulated drive, and explains every step.  They are
not part of the library or its tests; each says what it needs and has a `just` recipe.

| example | what it shows | run |
|---|---|---|
| [`csd-wasm`](csd-wasm/README.md) | computational storage: write a program in Rust, compile it to WebAssembly, download it to the drive, run it over data in the drive's own memory, read back the answer | `just example-csd-wasm` |
