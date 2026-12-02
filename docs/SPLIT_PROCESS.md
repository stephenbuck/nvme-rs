# Splitting `admin_process` and `process`: investigation (nothing in the crate changed)

Question (CODE_SIZE.md, decision 3): are `admin_process` (~104 KB) and `process` (~50 KB) the largest code **and RAM** items, and does splitting them pay?
Answer in short: **the code-size half is real but splitting does not shrink it; the RAM half is wrong for `admin_process` and right for `process`, and the cause is one callee (`do_read`), not the size of the `match`.**

Method and limits: scratch copy of the current sources, probe binary `fwsize` (x86-64, `opt-level = "z"`, LTO, default features, stand-in Embassy crates, hosted `std` binary).  Future sizes come from `size_of` of each async fn's future type (no nightly flags).  x86-64 sizes, not Cortex-M: pointers are 8 bytes here, 4 on Thumb, so futures will be somewhat smaller there (not measured).

## 1. RAM: size of the futures

| future | bytes | note |
|---|---|---|
| `process` (I/O command, one per worker, 8 workers) | **23,392** | of which `do_read` 23,016 |
| `do_read` | 23,016 | a `JoinArray` of 16 `read_page` futures at 1,376 B each (plus bookkeeping) |
| `do_write` | 3,848 | |
| `do_ext`, `do_dsm`, `do_copy`, `do_compare` | 2,144 to 2,320 each | |
| `read_page` | 1,376 | one local 1,168 B array (known from earlier work) |
| `admin_process` (one instance) | **4,968** | every admin handler future is about 2.1 to 2.3 KB; they overlap, so the `match` costs the largest arm |
| `do_verify`, `do_write_zeroes` | 32 / 24 | |

* `admin_process` is **not** a RAM problem: 5 KB, one instance.  Splitting it cannot save RAM.
* `process` is 23 KB because `do_read` is.  The `match` arms (Write, Compare, Copy, Dsm, Trim, Flush...) overlap with `do_read` in the generated state machine, so splitting them out
  removes nothing: the future is as large as its largest arm.  Eight workers carry 8 x 23 KB = **187 KB of the 198 KB `firmware()` future**.
* So the largest RAM item in the firmware is the read fan-out, and it is a design choice (16 pages in flight per worker), not a structure problem.

## 2. Code size

`nm -S`: `admin_process::{closure#0}` **106,815 B**, `process::{closure#0}` **50,677 B**; the other 65 `admin_*` / `do_*` handlers appear as separate symbols for only about 16 KB in total.  The two poll functions are big
because LLVM inlines each handler's coroutine body into its single caller; the bytes are the handlers' own code (Identify, every log page, Set/Get Features, Format, Namespace Management, ...), not dispatch overhead.

Experiment: `#[inline(never)]` on all 65 `async fn admin_*` / `do_*` handlers.  Result: `admin_process` 106,815 -> 107,051 B, `process` 50,677 -> 49,584 B, whole image **+2,784 B (worse)**.  The attribute on an `async fn`
applies to the function that builds the future, not to the generated `poll`, so the bodies stay inlined and only call glue was added.  Reverted (scratch copy only).

Consequences:
* The sum of the handlers' code does not change by moving it between functions.  A split has two real effects on code: **nothing** if the poll bodies stay inlined, and a few hundred bytes of **extra** glue if they are made out-of-line.
* What would actually remove code is dropping handlers (features, already gated; CODE_SIZE.md section 2: the whole default feature set is 100 KB on x86-64) or de-duplicating the Set/Get Features arms (each is a 2-line guard + call; about 40 arms, mostly small).
* A real outline needs the handler future to be driven through a non-inlinable call: a `dyn Future` in caller-provided storage (union buffer, no heap) or `Box::pin` (heap, rejected by the no-heap goal).  Not tried; the saving would still be near zero for the reason above.

## 3. What a split is good for

* Compile time and readability: `admin_process` (127 lines, 44 awaits) and `process` (202 lines, 32 awaits) are already thin dispatchers; the bulk is in the handlers, which are separate functions.  There is little left to split.
* The one structural split that could matter is **cold opcodes out of `process`'s state** (Copy, Dsm, Compare, Ext): no RAM gain (overlap) and no code gain (see section 2).

## 4. Recommendation

1. **Do not split `admin_process` or `process`.**  No RAM or code payoff was found, and a split is a large behaviour-neutral diff over about 2,000 lines of `admin.rs`.
2. If RAM is the goal, attack `do_read`: (a) a window of 4 or 8 in-flight pages instead of 16 (a `JoinArray<4>` is about 5.5 KB, saving about 17 KB per worker, **140 KB** over 8 workers; cost: less NAND parallelism for large reads, to be measured against the existing latency tests),
   (b) shrink `read_page`'s 1,168 B local (build the descriptor chain in the worker's scratch page instead of on the stack), about 1 KB per page future, 16 KB per worker,
   (c) fewer workers (`SSD_NUM_CTX`), which `memory.x`'s notes already list as a lever.  (a) and (b) combine.
3. If code size is the goal: the product-profile question (CODE_SIZE.md decision 1) is worth more than any restructuring.

Not measured: Cortex-M sizes, throughput effect of a smaller read window, any change to `opt-level`.  Everything above is on the stand-in crates.
