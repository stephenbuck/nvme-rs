# Key Value command set (CSI 01h)

Implemented from **NVM Express Key Value Command Set Specification 1.0e**
(<https://nvmexpress.org/wp-content/uploads/NVM-Express-Key-Value-Command-Set-Specification-1.0e-2024.07.01-Ratified.pdf>).
Code: `src/cmdset/kv/real.rs` (the commands), `backend.rs` (the backend trait and the compile-time choice), `client.rs` (backends over a
`KvClient`, and the stub), `redb.rs` (the redb clients), `nand.rs` (the log on the drive's flash); tests: `tests/kv_tests.rs`, `tests/kv_persist_tests.rs`, `tests/kv_stub_tests.rs`.  Present from NVMe 2.0 on;
with `NvmeVersion::V1_4` there is no key-value namespace and KV opcodes are Invalid Opcode.

## What exists
Key-value namespaces, CSI 01h, each at the NSID Namespace Management gave it (none on a new drive), each with its own keys,
capacity and EDNEK; Identify Namespace (CNS 05h/CSI 01h) with one KV format
(max key length, max value length and max keys = the backend's `KV_LIMITS`, see below), NSZE = the capacity in bytes of keys + values
as created (`KV_CAPACITY`, 1 MiB, is what the tests and `nvmf-server` use), NUSE = bytes in use, NOVG = 4 KiB, NGUID
`SSDEMU-<nsid>.<gen>` (a new one for each create).

## Backends
The keys and values are kept by one backend, chosen at compile time (`cmdset/kv/backend.rs`; the shell's `kv` and `ns` name it):

| Cargo feature | Store | Survives a power cycle | Builds |
|---|---|---|---|
| `kv-redb-file` | [redb](https://www.redb.org) database in a host file per namespace, `<dir>/ns<nsid>.g<gen>.redb`; `<dir>` = the drive directory's `kv/` for a drive on files (`shell --dir`, `file_drive`), else `$SSD_KV_REDB_DIR`; both are kept. Otherwise a temp directory removed with the drive | yes | `std` (`sim` turns it on) |
| `kv-nand` | a record log in hidden pages of the drive's own flash (see below) | yes | everywhere (`no_std`, no dependency) |
| `kv-stub` | nothing: every command (and Identify of the store) answers **82h Namespace Not Ready** | - | everywhere |

**Limits.** Each backend declares `LIMITS` (longest key, longest value, most keys; 0 = no count limit) and the command set clamps them
to what a command can carry, `KV_MAX_KEY_LEN` (16, the spec's) and `KV_MAX_VALUE` (the staging run, 64 KiB): `kv::KV_LIMITS`.  A key
longer than 16 bytes is Invalid Field; within 16 but over the backend's limit, 86h Invalid Key Size; a value over the limit, 85h Invalid
Value Size; a new key past the key count, 81h Capacity Exceeded.  Identify Namespace's KV format 0 reports the three.  redb has no
limits of its own below a few GiB (16 B / 64 KiB / no count); the stub declares the ceilings.  The shell's `kv` prints them.

With more than one on, the first of stub, nand, redb-file wins (so `--features sim,kv-nand` picks nand although `sim` turns on
redb-file); with none, the stub.  The redb backend and the stub are both `ClientKv` over a `KvClient` (open / destroy a namespace generation's store, get / put / delete, ordered scan, a config byte): another
store is connected by implementing `KvClient` for it (`open` / `destroy` name the namespace: NSID and generation).

**One redb database per namespace.**  Each key-value namespace (NSID and generation) has its own database, `ns<nsid>.g<gen>`
(`ns4.g1` for the first one created on a new drive), holding two tables: the keys -> values (named like the database) and `cfg` (EDNEK).  Deleting the
namespace closes and removes its database; creating it again makes a new, empty one; Format NVM / Sanitize empty its key table.  The
file backend holds only the open namespace's file open.  Each Store / Delete is one redb write transaction, committed before the command
completes.  redb is built `no_std` (its `std` feature off) unless our `std` is on: it then needs `panic = "abort"`, which host tests
cannot have.

**The log on the drive's NAND (`kv-nand`).**  The keys live where a real drive would keep them: on its flash, in `KV_LOG_PAGES` hidden
LBAs of the FTL (`KV_LBA_BASE..`, after the host-visible blocks and before the zoned namespace's; no host command reaches them, and Format
NVM of the block namespace leaves them alone).  Every key-value namespace keeps its keys in this one log: each record carries the
namespace's tag (its NSID and generation).  RAM holds only an index (namespace, key, value length, where the value is),
`KV_NAND_MAX_KEYS` slots for all of them (1024; 256 / 64 for `size-psram` / `size-tiny`).  Every Store, Delete and EDNEK change appends a
record (`type, klen, vlen, namespace tag, key, value`)
and completes when the page holding its end is programmed; a Retrieve reads the value from the log pages.  The pages are a ring, each
with a header (magic, CRC-32C, sequence, the oldest page to replay, the snapshot being written, bytes used).  Creating a namespace
appends a DROP of its tag (whatever an earlier namespace of that tag left) and its settings.
When the ring is nearly full each namespace's settings and live keys are written again as a snapshot on fresh pages, committed by its last page, and the old pages
are trimmed; Format / Sanitize / Delete of a namespace write one without its keys.  At power-up the newest valid page is found and
the log replayed from its snapshot: a record cut short by a power loss is dropped, a snapshot never committed is ignored, and the
records of a namespace the table no longer holds (deleted, or created anew) are not served and are left out of the next snapshot.
Limits: keys of 1-16 bytes, values to `KV_MAX_VALUE`, and all the namespaces together at most `KV_CAPACITY` bytes (the ring is sized
for a snapshot of that much, so `KV_CAPACITY_MAX` = `KV_CAPACITY` with this backend, and a create past the total is refused).  The
shell's `kv` shows the ring and what the last mount found.  Tests: `tests/kv_persist_tests.rs` (the cut sweeps count flash operations).

## Standalone key-value server
`nvmf-server` serves the whole drive over NVMe/TCP with the shell on a telnet console.  It creates a key-value namespace
(`KV_CAPACITY`) when the drive has none and prints its NSID:

| Recipe | What |
|---|---|
| `just kv-server [redb-file\|nand\|stub] [listen] [console]` | the server on one backend (default redb-file in a temp directory; 127.0.0.1:4420, console 2323) |
| `just kv-server-dir [dir]` | redb-file with the keys in `DIR/kv` and the drive (namespace table, settings) in `DIR`: both kept between runs |
| `just kv-console` | telnet to the console: `kv put` / `kv get` / `kv list` / `kv` (backend and limits) |
| `just test-kv [backend]`, `just test-kv-all` | the KV tests on one / every backend |
| `just check-kv` | each backend's build, and nand as `no_std` for the RP2350 |

The server prints its backend at start.  The console has no authentication: keep it on loopback.

## Namespace Management
A new drive has no key-value namespace.  Namespace Management creates one (or more) at the lowest free pool NSID (4..=16;
NSID 1 is only ever an NVM namespace) and deletes it (on its own, or with NSID FFFFFFFFh): Create with CSI 01h in CDW11, NSZE of the create data = the capacity in bytes of keys + values (NCAP 0 or equal, FLBAS / DPS /
NMIC 0), at most `KV_CAPACITY_MAX` (64 MiB; else NS Insufficient Capacity).  It takes no LBAs (the backend holds the data) and is
active as soon as it exists (no Namespace Attachment).  With the NAND log, which every key-value namespace shares, a
create that would take their capacities together past `KV_CAPACITY` is NS Insufficient Capacity.  A new namespace starts empty with
EDNEK 0 (each creation is a new generation: a new redb database, or a new record tag in the NAND log).  Host helpers address the
namespace `kv_select` chose (default: the lowest-numbered); shell `kv use <nsid>`.  Its NSID, capacity and generation are in the namespace table, which
NOR keeps; a table record of an older format is not read (the drive starts from the factory table).  Shell: `ns create <bytes> kv`.
With the `kv-stub` backend the create succeeds and the namespace answers Namespace Not Ready.

| Command | Opcode | Behaviour |
|---|---|---|
| Store | 01h | VS = CDW10, SO = CDW11[15:8] (bit 8 only-if-exists -> 87h, bit 9 only-if-new -> 89h, bit 10 no-compress: accepted, nothing is compressed); atomic |
| Retrieve | 02h | HBS = CDW10; transfers min(HBS, size) from the start of the value; **DW0 = full value size**; missing key 87h |
| List | 06h | HBS = CDW10; CDW11 KL/key = start (inclusive); returns NRK (u32) then (KL u16, key, pad to 4 B) per complete key that fits |
| Delete | 10h | atomic; missing key: success, or 87h when Key Value Configuration EDNEK = 1 |
| Exist | 14h | success / 87h, no data |

Key = CDW2 (bytes 0-3), CDW3 (4-7), CDW14 (8-11), CDW15 (12-15), little endian; KL = CDW11[7:0].
Keys of different length are different keys.  Feature **20h** (Key Value Configuration, the key-value NSID): bit 0 EDNEK,
persistent across power cycles.  Status codes (SCT 0): 81h Capacity Exceeded, 85h Invalid Value Size,
86h Invalid Key Size, 87h Key Does Not Exist, 89h Key Exists, 0Bh invalid namespace, 02h invalid field
(KL > 16, reserved bits).  Commands Supported and Effects for CSI 01h lists the five opcodes.

## Persistence
Whether keys survive a power cycle is the backend's: the redb file does (the `Ssd` hands the directory to the next one, which reopens
the generation's database; the EDNEK setting is kept in it), the NAND log does (it is replayed from the flash), RAM does not.  The store is opened by a firmware task when the controller
starts and again, as a no-op, before any KV command; `Ssd::kv_mounted()` tells whether it has been.  Format NVM of the key-value NSID or
FFFFFFFFh and Sanitize delete every key (Format of NSID 1 does not touch them); Sanitize refuses KV commands while it runs.

No time is modelled: a command completes when the backend has done its work (a Store or Delete is durable by then).  None of the
backend's work goes through the FTL.  `KV_CAPACITY` shrinks for `size-psram` (256 KiB) and `size-tiny` (16 KiB).

## Assumptions (spec silent or unclear)
1. List returns the keys from the given key on, the key itself first when it exists (KV 1.0e 3.2.2: "starting at the KV key specified"), in ascending byte order; KL = 0 starts at the beginning.  To page, start the next List at `kv_key_successor` of the last key returned.
2. KL = 0 is Invalid Key Size for Store / Retrieve, Invalid Field for Delete / Exist; KL > 16 is Invalid Field.
3. Both store-option bits 8 and 9 set is Invalid Field; reserved command bits set is Invalid Field.
4. 81h-89h are generic status values (SCT 0): KV 1.0e 3.1.2, "No command specific status values are defined".
5. Key bytes beyond KL are ignored.  Format 0 only; compression not supported.

Flush (00h) on the key-value namespace succeeds at once: every Store and Delete is durable when it completes.  Reservations (feature `rsv`) work on the key-value namespace
as on the NVM namespaces: Register / Report / Acquire / Release, Reservation Conflict (83h) on Store, Delete and Retrieve (not Exist or
List), RESCAP in Identify byte 27.  The KV Identify Controller (CNS 06h, CSI 01h) reports VER 1.0.0 (`KV_SPEC_VERSION`, KV 1.3 Figure 44).  A Set Features of FID 20h is a Set Feature event in the Persistent Event Log (feature `pel`).

## Not implemented
Format In Progress as a visible status (Format holds
off I/O instead), attaching / detaching it,
multiple KV formats, SGL/PRP lists, fused operations, ANA / endurance groups.

## Limits
* The redb file is a host file outside the NAND model: power cuts in the simulator do not tear it (a Store either committed or did not
  run), and it gets no wear, garbage collection or media errors.  `kv-nand` is the backend that lives on the modelled flash.
* `kv-nand` keeps a fixed index in RAM (`KV_NAND_MAX_KEYS` keys) and caps a namespace at `KV_CAPACITY`; a write error leaves it
  refusing writes until a Format or a power cycle.
* Values and keys are not encrypted; TCG Opal does not cover the KV namespace.
