# Directive Send / Receive

Source: `src/features/directive.rs`.  Tests: `tests/directive_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

Directive Send (admin 19h) and Directive Receive (1Ah): the Identify and Streams directives.

**Common fields**: `CDW10` NUMD (dwords, 0's based; as Linux's `nvme_bytes_to_numd`), `CDW11` DOPER (7:0), DTYPE
(15:8), DSPEC (31:16), `CDW12` operation specific.

**Identify directive (DTYPE 00h)**, always enabled
* Receive DOPER 01h *Return Parameters*: 96 bytes, three 32-byte bitmaps (bit `n` = directive type `n`): supported
(bits 0 and 1), enabled, persistent across controller level reset (none).
* Send DOPER 01h *Enable Directive*: `CDW12` ENDIR (bit 0), target DTYPE (15:8).  Only Streams (01h) can be switched.
Enabled directives are cleared by a controller reset.

**Streams directive (DTYPE 01h)**, per NVM namespace (`NSID` must be an attached one)
* Receive DOPER 01h *Return Parameters* (32 bytes): MSL u16 (maximum streams limit, [`MSL`]), NSSA u16 (streams
allocated to all namespaces), NSSO u16 (streams open in all of them), 10 reserved, SWS u32 (stream write size in
blocks, [`SWS`]), SGS u16 (granularity, 1), NSA u16 (allocated to this namespace), NSO u16 (open in it), reserved.
* Receive DOPER 02h *Get Status*: OPENSC u16 then one u16 id per open stream (a stream is open from its first write).
* Receive DOPER 03h *Allocate Resources*: `CDW12` NSR (requested streams); completion dword 0 = streams allocated,
which is the request limited by what is left of MSL.  Fails with Command Sequence Error when the namespace already
holds resources, Invalid Field for NSR = 0.
* Send DOPER 01h *Release Identifier* (DSPEC = stream id) closes one stream; DOPER 02h *Release Resources* frees all.
* A **Write** whose CDW12 DTYPE (bits 23:20) is 1 carries its stream id in CDW13 bits 31:16 (0 = no stream);
ids 1..=NSA are valid and open the stream.  Any other DTYPE, a write with a stream while Streams is disabled, or an
unallocated id is Invalid Field.  **Streams do not change data placement in this emulator**; they are tracked and
counted (`stream_writes`).

All layouts are this crate's reading of the specification, from memory, and unverified.
