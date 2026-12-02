# PRP page pool and page list

Source: `src/transport/dataptr/prp.rs`. Spec: NVMe Base Specification, "Physical Region Page Entry and List" (memory page size 4 KiB).

## What a command carries
`Sqe { host_addr, prp2, prp }`:
- `prp == true`: `host_addr` is **PRP1**, `prp2` is **PRP2**. Admin commands (`AdminCmd.prp1/prp2`) always use PRPs.
- `prp == false` (the default for `submit`, `read`, `write`, ...): `host_addr` is a contiguous buffer; nothing is
  fetched or decoded. This is the original model and costs no extra time, so every earlier timing result is unchanged.

PRP rules implemented: PRP1 may start at any dword-aligned offset in its page; PRP2 is unused if the data fits PRP1's
page, a data page (offset 0) if one more page is needed, otherwise a **PRP list**. A list pointer is qword aligned and
may sit anywhere in its page; the list runs to the page end and, if more entries are needed than fit, its **last entry
is a pointer to the next list page** (page aligned). List entries are page aligned.

## Resolve: `Ssd::prp_resolve(prp1, prp2, len) -> PageList`
Each list page is DMA-ed (H2D channel) into a page of the **PRP page pool** — `PRP_POOL_PAGES` (8) pages of controller
DRAM after the admin buffer — decoded (`PRP_LIST_SETUP_NS` + `PRP_ENTRY_NS` per entry) and returned to the pool. A walk
holds only one pool page at a time, so the pool cannot deadlock; with more concurrent walks than pages (there are 8
workers) the extra ones wait FIFO (`PrpStats::pool_waits`). Pages return to the pool on every exit path, errors included.

`PageList` is the result (inline storage, at most `PAGELIST_MAX_SEGS` = 32 segments after merging adjacent pages; a transfer that
needs more is refused with Invalid Field, so a heavily scattered 4 KiB-page list longer than 32 pages is not accepted;
the descriptor chain it produces is a `DescChain` of at most 48 descriptors held in per-channel driver memory;
list pages are decoded in place in the pool page, nothing is allocated; the host-side builders `prp_build*` still use `Vec`): ordered `(host address, length)` segments, adjacent pages merged. `descs_in` / `descs_out`
turn any byte range of it into a DMA descriptor chain, so a block that straddles two non-adjacent host pages (PRP1 with
an offset) becomes two descriptors. Read, Write, Zone Append, KV Store / Retrieve / List, SLM Mem*, Execute Program and
all admin data transfers go through it.

## Errors
| Condition | Status |
|---|---|
| PRP1 not dword aligned; data PRP / chain pointer / list entry with a page offset; list pointer not qword aligned | PRP Offset Invalid 13h |
| PRP1 null; a required PRP2 null; a null list entry or chain pointer | Invalid Field 02h |
| list page or data page outside every bus window | Data Transfer Error 04h |

A failed PRP never changes drive state (checked before the data moves).

## Host helpers
`host_alloc_pages(n)` (descending, never adjacent), `host_prp_buf(len, offset)`, `prp_build(pages, offset, len)`,
`prp_build_at(.., list_offset)` (a list near the page end forces chaining), `prp_write_data` / `prp_read_data`,
`submit_prp` / `execute_prp` (raw PRP1/PRP2, for malformed-PRP tests), `write_prp` / `read_prp`, `prp_stats()`,
`prp_pool_free()`.

## My assumptions / not implemented
- The spec text was not re-fetched in this session; the offset rules and status codes are from memory of the base spec.
  Please check them (qword alignment of list pointers and 13h in particular).
- No SGLs, no Metadata PRPs, no CMB-resident lists, no Host Memory Buffer. CC.MPS is fixed at 4 KiB.
- The walk is not capped: a command cannot ask for more than the transfer limit of its command set, but
  `prp_resolve` itself accepts any length (the tests walk 1100 pages with 3 chained list pages).
- Walk time is charged to the worker, not to the single firmware core timeline.
