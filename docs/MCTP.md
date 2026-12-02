# MCTP and NVMe-MI

Source: `src/transport/mgmt/mctp.rs`.  Tests: `tests/mctp_tests.rs`.

**Header layouts, command codes, status codes and structure layouts are written from memory of DMTF DSP0236 (MCTP base),
DSP0235 (NVMe-MI over MCTP) and the NVM Express Management Interface specification, and have not been checked against them.**
No BMC or `nvme-mi` tool has been tried against this.

## Transport

* The SMBus binding is in `docs/SMBUS.md`; the PCIe VDM binding is not modelled.  A bus owner hands packets to `Ssd::mctp_deliver(&[u8])` and takes the
  endpoint's packets from `Ssd::mctp_poll()`.  Each packet costs `MCTP_PKT_NS` (2 us), each NVMe-MI command `MCTP_MI_NS` (20 us).
* Packet: 4 byte header (version 1, destination EID, source EID, SOM / EOM / sequence / tag owner / tag), then up to *MTU*
  payload bytes (64 by default, 64..=1024 by Configuration Set).  The endpoint is a responder: it accepts request packets (TO = 1)
  for its EID or the null EID, reassembles by (source, tag), drops anything out of sequence, oversized, misaddressed or without a SOM,
  and counts those drops (`mctp.dropped`).  Messages are limited to 4224 bytes.  Responses use TO = 0, the request's tag, swapped addresses,
  and the configured MTU.
* Message types: 00h MCTP control, 04h NVMe-MI.  Others are ignored.
* **Control commands**: Set Endpoint ID (set / force; a plain set does not take over an EID that is already assigned; EIDs below 8 and FFh are invalid),
  Get Endpoint ID, Get Endpoint UUID, Get MCTP Version Support (control 1.3.1, NVMe-MI 1.2), Get Message Type Support.  Others: completion code 5.
  Not implemented: routing tables, EID resolution, vendor defined message support, discovery notify, bridging.
* Host (bus owner) helpers for tests and software: `mctp_request`, `mctp_control_request`, `mi_frame`, `mi_exchange`, `mi_cmd`, `mi_admin_cmd`.

## NVMe-MI

Messages carry the integrity-check bit and a CRC-32C (little endian, over the whole message); a message with a bad CRC or without IC is dropped and
counted (`mctp.crc_errors`).  Message header: type byte, NMP byte (response flag, NMIMT in bits 6:3), two reserved bytes.

* **MI commands** (NMIMT 1): Read NVMe-MI Data Structure (subsystem information, port information, controller list, controller information, optionally
  supported command list), NVM Subsystem Health Status Poll (status flags, critical warning, composite temperature in degrees C with the two's complement
  range below zero, percentage used, composite controller status from CSTS), Controller Health Status Poll, Configuration Get / Set (MCTP transmission
  unit size, health status change mask), VPD Read / Write (256 bytes, RAM), Reset (NVM subsystem reset only).
  Status codes: success, internal error, invalid opcode, invalid parameter, invalid command size, invalid input size.
* **Admin commands** (NMIMT 2): Identify, Get Log Page, Get / Set Features, Firmware Image Download / Commit, Format NVM, Sanitize, Security Send / Receive,
  Device Self-test, Namespace Management and vendor commands (C0h-FFh).  Create / Delete queue, Abort, Async Event Request and the rest are *invalid opcode*.
  The request is the SQE fields (NSID, DOFST, DLEN, CDW10-15) plus optional data; the response is the CQE DW0 and DW3 (status field) plus data
  (DLEN bytes, only when the command carried no data and succeeded).  Controller ID must be 0.
* **The path is out of band**: admin commands go through the admin queue task past the CC.EN gate, so they work while the controller is disabled
  or in reset, which the host's own admin path does not.

## Gaps

* No control primitives (pause, resume, abort, replay, get state), no asynchronous event messages, no PCIe command or Management Endpoint Buffer commands,
  no multiple concurrent commands per tag, no command slot (CSI) handling, no timeouts for partial messages.
* Only one controller (ID 0) and one port.  VPD is RAM only (lost at a power cycle), and VPD writes are not counted or limited.
* The EID is volatile; there is no bus owner discovery, no SMBus ARP or address assignment (bus-specific framing and PEC are in `smbus.rs`).
* NVMe admin passthrough shares the firmware's admin queue with the host: a long command delays the other side.
* Data structures beyond the fields listed above are zero filled.

## Additions

MI commands SES Receive (08h), SES Send (09h), Endpoint Buffer Read (0Ah) / Write (0Bh, 512 bytes) and Shutdown (0Ch);
admin NVMe-MI Send (1Dh) / Receive (1Eh) tunnel (CDW10/11 = MI dw0/dw1, CDW12 = MI opcode | NMIMT << 8, CDW13 = data
length; Receive returns the last response, dw0 = MI status | len << 8, else Command Sequence Error).  SES pages 0, 1, 2 with one
array device slot element (ident bit byte 2 bit 1, fault bit byte 3 bit 5).  Lockdown can prohibit MI opcodes
(`docs/LOCKDOWN.md`).  Response DW3 now carries the status in bits 31:16 (a shift bug was fixed).  Needs feature `mctp`.
