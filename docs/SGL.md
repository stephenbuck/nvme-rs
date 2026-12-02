# Scatter Gather Lists

Source: `src/transport/dataptr/sgl.rs`.  Tests: `tests/sgl_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

Scatter Gather Lists (feature `sgl`): SGL1 data pointers for I/O commands, next to PRPs.

A 16-byte descriptor is `address u64, length u32, reserved[3], identifier u8` (type in 7:4, subtype in 3:0).
Types handled: 0 Data Block, 2 Segment, 3 Last Segment.  Bit Bucket (1) and Keyed Data Block (4) are
rejected as SGL Descriptor Type Invalid; Transport Data Block (5) is handled by the TCP transport itself.
Layouts and status codes are from memory of the spec and unverified.

The first descriptor (SGL1) lives in the submission entry, so it costs no fetch: the model carries it in
`Sqe::host_addr` (address) and `Sqe::prp2` (length in bits 31:0, identifier in bits 63:56) with `Sqe::sgl` set.
Segments are fetched through the PRP page pool like PRP lists (one pool page = up to 256 descriptors).

Rules: a Segment descriptor points at `length / 16` descriptors; the last descriptor of a Segment may be
another Segment or a Last Segment, every other one must be a Data Block; a Last Segment holds Data Blocks
only.  The Data Blocks must add up to at least the transfer length (extra length is ignored, as the
controller advertises in SGLS bit 18); fewer bytes is Data SGL Length Invalid.  Zero length Data Blocks are skipped.

## No heap in the controller path
Segment and descriptor pages are DMAed into a PRP pool page and decoded in place; the result is the same bounded `PageList`
(32 segments after merging) and `DescChain` (48 descriptors) as for PRP, and exceeding them is `SGL_DESCRIPTOR_COUNT_INVALID`.
`sgl_build` (host side model) still allocates.
