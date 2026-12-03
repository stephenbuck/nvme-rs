# Key Value command set (CSI 01h)

Implemented from **NVM Express Key Value Command Set Specification 1.0e**
(<https://nvmexpress.org/wp-content/uploads/NVM-Express-Key-Value-Command-Set-Specification-1.0e-2024.07.01-Ratified.pdf>).
Code: `src/cmdset/kv/real.rs` (the commands), `backend.rs` (the backend trait and the compile-time choice), `client.rs` (backends over a
`KvClient`, and the stub), `redb.rs` (the redb clients); tests: `tests/kv_tests.rs`, `tests/kv_persist_tests.rs`, `tests/kv_stub_tests.rs`.  Present from NVMe 2.0 on;
with `NvmeVersion::V1_4` NSID 4 does not exist and KV opcodes are Invalid Opcode.

## What exists
NSID 4, CSI 01h; Identify Namespace (CNS 05h/CSI 01h) with one KV format
(max key length, max value length and max keys = the backend's `KV_LIMITS`, see below), NSZE = the capacity in bytes of keys + values
(`KV_CAPACITY`, 1 MiB, for the factory namespace), NUSE = bytes in use, NOVG = 4 KiB, NGUID `SSDEMU-NS4` (`SSDEMU-4.<gen>` once re-created).

## Backends
The keys and values are kept by one backend, chosen at compile time (`cmdset/kv/backend.rs`; the shell's `kv` and `ns` name it):

| Cargo feature | Store | Survives a power cycle | Builds |
|---|---|---|---|
| `kv-redb-file` | [redb](https://www.redb.org) database in a host file per namespace, `<dir>/ns<nsid>.g<gen>.redb`; `<dir>` = the drive directory's `kv/` for a drive on files (`shell --dir`, `file_drive`), else `$SSD_KV_REDB_DIR`; both are kept. Otherwise a temp directory removed with the drive | yes | `std` (`sim` turns it on) |
| `kv-redb-mem` | a redb database per namespace on its `InMemoryBackend` | no (RAM) | `no_std` with `alloc` and atomic CAS (RP2350, not RP2040); host builds use redb's `std` |
| `kv-stub` | nothing: every command (and Identify of the store) answers **82h Namespace Not Ready** | - | everywhere |

**Limits.** Each backend declares `LIMITS` (longest key, longest value, most keys; 0 = no count limit) and the command set clamps them
to what a command can carry, `KV_MAX_KEY_LEN` (16, the spec's) and `KV_MAX_VALUE` (the staging run, 64 KiB): `kv::KV_LIMITS`.  A key
longer than 16 bytes is Invalid Field; within 16 but over the backend's limit, 86h Invalid Key Size; a value over the limit, 85h Invalid
Value Size; a new key past the key count, 81h Capacity Exceeded.  Identify Namespace's KV format 0 reports the three.  redb has no
limits of its own below a few GiB (16 B / 64 KiB / no count); the stub declares the ceilings.  The shell's `kv` prints them.

With more than one on, the first of stub, redb-mem, redb-file wins; with none, the stub.  The two redb backends and the stub are all
`ClientKv` over a `KvClient` (open / destroy a namespace generation's store, get / put / delete, ordered scan, a config byte): another
store is connected by implementing `KvClient` for it (`open` / `destroy` name the namespace: NSID and generation).

**One redb database per namespace.**  Each key-value namespace (NSID and generation) has its own database, `ns<nsid>.g<gen>`
(`ns4.g0` for the factory namespace), holding two tables: the keys -> values (named like the database) and `cfg` (EDNEK).  Deleting the
namespace closes and removes its database; creating it again makes a new, empty one; Format NVM / Sanitize empty its key table.  The
file backend holds only the open namespace's file open.  Each Store / Delete is one redb write transaction, committed before the command
completes.  redb is built `no_std` (its `std` feature off) unless our `std` is on: it then needs `panic = "abort"`, which host tests
cannot have.

## Standalone key-value server
`nvmf-server` serves the whole drive over NVMe/TCP, NSID 4 included, with the shell on a telnet console:

| Recipe | What |
|---|---|
| `just kv-server [redb-file\|redb-mem\|stub] [listen] [console]` | the server on one backend (default redb-file in a temp directory; 127.0.0.1:4420, console 2323) |
| `just kv-server-dir [dir]` | redb-file with the keys in `DIR/kv` and the drive (namespace table, settings) in `DIR`: both kept between runs |
| `just kv-console` | telnet to the console: `kv put` / `kv get` / `kv list` / `kv` (backend and limits) |
| `just test-kv [backend]`, `just test-kv-all` | the KV tests on one / every backend |
| `just check-kv` | each backend's build, and redb-mem as `no_std` for the RP2350 |

The server prints its backend at start.  The console has no authentication: keep it on loopback.

## Namespace Management
There is one key-value namespace, NSID 4, and Namespace Management can delete it (on its own, or with NSID FFFFFFFFh) and create it
again: Create with CSI 01h in CDW11, NSZE of the create data = the capacity in bytes of keys + values (NCAP 0 or equal, FLBAS / DPS /
NMIC 0), at most `KV_CAPACITY_MAX` (64 MiB; else NS Insufficient Capacity).  It takes no LBAs (the backend holds the data) and is
active as soon as it exists (no Namespace Attachment).  Create while it exists is NS ID Unavailable.  A new namespace starts empty with
EDNEK 0 (each creation is a new generation: a new redb database).  Its capacity and generation are in the namespace table, which NOR
keeps; a table record without them is read as the factory namespace.  Shell: `ns create <bytes> kv`.

| Command | Opcode | Behaviour |
|---|---|---|
| Store | 01h | VS = CDW10, SO = CDW11[15:8] (bit 8 only-if-exists -> 87h, bit 9 only-if-new -> 89h, bit 10 no-compress: accepted, nothing is compressed); atomic |
| Retrieve | 02h | HBS = CDW10; transfers min(HBS, size) from the start of the value; **DW0 = full value size**; missing key 87h |
| List | 06h | HBS = CDW10; CDW11 KL/key = start; returns NRK (u32) then (KL u16, key, pad to 4 B) per complete key that fits |
| Delete | 10h | atomic; missing key: success, or 87h when Key Value Configuration EDNEK = 1 |
| Exist | 14h | success / 87h, no data |

Key = CDW2 (bytes 0-3), CDW3 (4-7), CDW14 (8-11), CDW15 (12-15), little endian; KL = CDW11[7:0].
Keys of different length are different keys.  Feature **20h** (Key Value Configuration, NSID 4): bit 0 EDNEK,
persistent across power cycles.  Status codes (SCT 0): 81h Capacity Exceeded, 85h Invalid Value Size,
86h Invalid Key Size, 87h Key Does Not Exist, 89h Key Exists, 0Bh invalid namespace, 02h invalid field
(KL > 16, reserved bits).  Commands Supported and Effects for CSI 01h lists the five opcodes.

## Persistence and timing
Whether keys survive a power cycle is the backend's: the redb file does (the `Ssd` hands the directory to the next one, which reopens
the generation's database; the EDNEK setting is kept in it), RAM does not.  The store is opened by a firmware task when the controller
starts and again, as a no-op, before any KV command; `Ssd::kv_mounted()` tells whether it has been.  Format NVM of NSID 4 or
FFFFFFFFh and Sanitize delete every key (Format of NSID 1 does not touch them); Sanitize refuses KV commands while it runs.

One KV engine timeline: each command costs `KV_SETUP_NS` (5 us); Store and Retrieve add the host transfer of key + value at
`KV_BYTES_PER_US`, List a cost per key.  The backend's own work (redb's B-tree and file I/O) is not modelled, and none of it goes
through the FTL.  `KV_CAPACITY` shrinks for `size-psram` (256 KiB) and `size-tiny` (16 KiB).

## Assumptions (spec silent or unclear)
1. List returns the keys **after** the given key (exclusive), ascending byte order; KL = 0 starts at the beginning.
2. KL = 0 is Invalid Key Size for Store / Retrieve, Invalid Field for Delete / Exist; KL > 16 is Invalid Field.
3. Both store-option bits 8 and 9 set is Invalid Field; reserved command bits set is Invalid Field.
4. The specification text does not give SCT for 85h-89h clearly; implemented as generic status (SCT 0).
5. Key bytes beyond KL are ignored.  Format 0 only; compression not supported.

## Not implemented
Reservation Conflict (83h), Format In Progress as a visible status (Format holds
off I/O instead), more than one key-value namespace, attaching / detaching it,
multiple KV formats, SGL/PRP lists, fused operations, ANA / endurance groups.

## Limits
* The redb file is a host file outside the NAND model: power cuts in the simulator do not tear it (a Store either committed or did not
  run), and it gets no wear, garbage collection or media errors.
* `kv-redb-mem` keeps each namespace's database in RAM: its size is the namespace's data plus redb's B-tree overhead.
* Values and keys are not encrypted; TCG Opal does not cover the KV namespace.
