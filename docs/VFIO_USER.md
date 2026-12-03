# vfio-user: the drive in a QEMU guest

Source: `src/transport/vfio_user.rs`, binary `src/bin/vfio_user_nvme.rs`, test `tests/vfio_user_tests.rs`.  Feature `vfio-user` (Linux).

QEMU 10.1 and later has a vfio-user client: a guest PCI device whose config space, BARs, interrupts and DMA are served by another
process over a UNIX socket.  This crate serves it with the rust-vmm `vfio_user` crate; the guest's stock `nvme` driver binds to the device.

```sh
just vfio-user                       # or: cargo run --release --features sim,vfio-user --bin vfio-user-nvme -- --socket /tmp/nvme-rs.sock
qemu-system-x86_64 -enable-kvm -m 2G \
  -object memory-backend-memfd,id=mem,size=2G,share=on -machine q35,memory-backend=mem \
  -device '{"driver":"vfio-user-pci","socket":{"type":"unix","path":"/tmp/nvme-rs.sock"}}' \
  ...your guest disk and kernel...
# in the guest:  nvme list ; fio ...
```

Or both in one: `just qemu -drive file=guest.qcow2,if=virtio -nographic` builds and starts the server, waits for its socket, runs QEMU with
the options above (KVM when `/dev/kvm` is writable) and your arguments, and stops the server when QEMU exits.  `QEMU`, `QEMU_MEM` and
`NVME_RS_SOCK` override the binary, the guest memory (2G) and the socket.  It checks first that the QEMU has `vfio-user-pci` (10.1+).

**Guest memory must be shared** (`memory-backend-memfd,share=on`): the server maps it from the descriptors QEMU sends with DMA_MAP.  The
crate's server cannot ask the client to move data (DMA_READ / DMA_WRITE), so memory QEMU does not share is out of reach; the binary prints a
warning when that happens.

## How it works
The device logic is the PCIem transport's bridge (`src/transport/pciem.rs`): config space and BARs answered by the model, and the NVMe queue
engine (SQE fetch, PRP / SGL, CQE posting, interrupts).  `VfioUserDev` is its `PciemDevice`:

| vfio-user | bridge |
|---|---|
| region 7, config space (4 KiB) | `CfgRead` / `CfgWrite`, a dword at a time |
| regions 0 / 2 / 4: BAR0 (registers, doorbells), BAR2 (CMB), BAR4 (PMR) | `MmioRead` / `MmioWrite`, aligned pieces of at most 8 bytes |
| DMA_MAP / DMA_UNMAP with a file descriptor | the guest memory mapped into the process; DMA copies through it |
| SET_IRQS, MSI-X index (one eventfd per vector) | `inject_irq(v)` writes the vector's eventfd |
| DEVICE_RESET, client disconnect | a function level reset of the model |

The protocol server blocks, so it runs on a thread of its own and only queues accesses and keeps the tables; the bridge and the firmware run on
the executor, paced to wall time (`sim::run_realtime`).  A region read waits for the bridge's answer (5 s, then all ones); writes are acknowledged
when queued, in order.  QEMU emulates the MSI-X table itself (it finds the capability at 50h, table at BAR0 + 2000h), so the model's MSI-X table
is not used.  Clients are served one after the other; each new one finds a freshly reset function.

## Limits
* Every MMIO access is a socket round trip and the bridge polls its queue (10 us busy, 200 us idle), so a command costs tens of microseconds of
  transport.  BAR0 is not mmap-able by the client (no sparse areas) and Doorbell Buffer Config is answered Invalid Opcode by the bridge.
* The bridge's limits apply: admin data up to 4 KiB, I/O data up to the bounce size, CQ id = SQ id, no keyed SGLs, contiguous queues only.
* MSI-X only (no INTx, no MSI).
* **Tested in-process only**, with the crate's own client playing QEMU (config space, enable, Identify, an I/O queue pair, write and read back,
  reset, interrupts on two vectors).  Not yet run against QEMU and a Linux guest.
