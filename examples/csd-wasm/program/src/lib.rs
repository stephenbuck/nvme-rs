//! A word count, run by the drive: it reads text from the subsystem local memory through the `nvme` host functions the drive's
//! WebAssembly runtime provides (docs/WASM.md), writes a 16 byte summary back into the memory, and returns the number of words.
//!
//! `run(p1, p2)`: the Execute Program command's CPARAM1 and CPARAM2.
//! * `p1`: bytes of text, from offset 0 of the memory ranges (the ranges are seen end to end, as one buffer);
//! * `p2`: where in the ranges to write the summary: lines, words, bytes and the longest word, four little-endian u32.
//!
//! Build: `cargo build --release --target wasm32-unknown-unknown` (or `just example-csd-wasm`, which also runs it).

#![no_std]

// The drive's host functions (module "nvme").  Their signatures must match exactly: the drive refuses a module that imports anything
// else, or these with other types, when it is loaded.
#[link(wasm_import_module = "nvme")]
extern "C" {
    /// Bytes of the Execute's memory ranges.
    fn mem_len() -> i64;
    /// Copy `len` bytes at `off` of the ranges into this module's memory at `ptr`.
    fn mem_read(off: i64, ptr: i32, len: i32) -> i32;
    /// Copy `len` bytes at `ptr` of this module's memory to `off` of the ranges.
    fn mem_write(off: i64, ptr: i32, len: i32) -> i32;
    /// Add a value to the run's trace (the host sees up to 64).
    fn trace(v: i64);
}

/// The text is read through this window, a chunk at a time: the module's own memory need not hold all of it.
const CHUNK: usize = 4096;
static mut BUF: [u8; CHUNK] = [0; CHUNK];

#[no_mangle]
pub extern "C" fn run(p1: i64, p2: i64) -> i64 {
    // SAFETY: a WebAssembly instance runs on one thread, and only this function touches BUF.
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(BUF) };
    let len = p1.min(unsafe { mem_len() });
    let (mut lines, mut words, mut longest, mut cur) = (0u32, 0u32, 0u32, 0u32);
    let mut off = 0i64;
    while off < len {
        let n = (len - off).min(CHUNK as i64) as usize;
        unsafe { mem_read(off, buf.as_mut_ptr() as i32, n as i32) };
        // a word may continue from one chunk into the next: `cur` carries its length across
        for &b in &buf[..n] {
            if b == b'\n' {
                lines += 1;
            }
            if b.is_ascii_whitespace() {
                if cur > 0 {
                    words += 1;
                    longest = longest.max(cur);
                    cur = 0;
                }
            } else {
                cur += 1;
            }
        }
        off += n as i64;
    }
    if cur > 0 {
        words += 1;
        longest = longest.max(cur);
    }
    let mut out = [0u8; 16];
    for (i, v) in [lines, words, len as u32, longest].into_iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&v.to_le_bytes());
    }
    unsafe {
        mem_write(p2, out.as_ptr() as i32, 16);
        trace(i64::from(lines));
        trace(i64::from(words));
    }
    i64::from(words)
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    // a trap: the drive fails the Execute Program command
    core::arch::wasm32::unreachable()
}
