# NVMe over RDMA (cargo feature `rdma`, default on)

Source: `src/transport/nvmf/nvmerdma.rs` (shares `src/transport/nvmf/fabrics.rs` with TCP), tests `tests/nvmerdma_tests.rs`. Layouts, CM reject codes and status codes from memory, **unverified**.

- Fabric = reliable-connected queue pairs. Host side: `rdma_reg_mr` (regions with remote keys), `rdma_cm_connect` (CM private data: RECFMT, QID, HRQSIZE, HSQSIZE, CNTLID), `rdma_send`, `rdma_poll`.
- Receive credit: a SEND beyond CRQSIZE outstanding commands is a receiver-not-ready and kills the queue pair. Response credit on the host's receive queue (HRQSIZE).
- Data: in-capsule SGL data block, or keyed SGL data blocks (address, 24-bit length, rkey; subtype 0Fh = invalidate) moved with RDMA READ / WRITE after checking key, access flags and range; SEND with invalidate for the response.
- Fabrics Connect / Property Get / Property Set / Disconnect, queue pair teardown.
- A queue pair becomes the admin queue (qid 0) or an I/O queue by its Connect; data goes through a 64 KiB bounce buffer per queue pair; READ / WRITE are timed (`RDMA_OP_NS` + `RDMA_PS_PER_BYTE`, 100 Gb/s).
- Only one transport (TCP or RDMA) owns the controller association; the other answers Controller Busy.
- Bad key / range / access fails the command with Data Transfer Error (counted) without tearing down the queue pair.

Not modelled: SRQ, multiple SGL descriptors per command, authentication, real verbs.
