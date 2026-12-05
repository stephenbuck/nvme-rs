# Cargo features

All of these are on by default.  Turn them off with `default-features = false` and name the ones you want.

| Feature | Covers | When off |
|---|---|---|
| `arb` | weighted round robin with urgent class, arbitration burst, dispatch log (`src/features/arb.rs`) | **compiled out**: plain round robin, one command per turn; CAP.AMS bit 17 clear, CC.AMS must be 0 |
| `vendor` | vendor opcodes C0h-FFh / 80h-FFh, log pages, features, incl. the OTP / RoT admin commands (`src/cmdset/vendor/real.rs`) | **compiled out**: stand-in returns Invalid Opcode / Field / Log Page |
| `cs-wasm` | the WebAssembly program type of Computational Storage (`docs/WASM.md`: the `wasmi` interpreter, a WASI subset); implies `cs` | the `wasmi` dependency is not built; Load Program of type F0h is Invalid Program Type; the Program Types log lists what is built |
| `cs-ebpf` | the eBPF program type of Computational Storage; implies `cs` | the interpreter is **compiled out**; only the 4 built-in device programs exist and Load Program is Invalid Program Type; the Program Types log lists what is built |
| `kv` | Key Value command set: one namespace created with Namespace Management, FID 20h, `src/cmdset/kv/real.rs` | module replaced by a stub; the namespace, feature id and commands do not exist |
| `cs` | Computational Storage: NSID 2 (Compute), NSID 3 (SLM), Load Program, Program Activation, Memory Range Set Management, program / range log pages, Execute Program (eBPF) | absent at run time (see below) |
| `zns` | Zoned Namespace: one namespace created with Namespace Management, Zone Append, Zone Management Send / Receive | absent at run time |
| `zns-die-map` | Zone-to-die mapping for the zoned namespace (implies `zns`; in `full`, `enterprise`) | zone blocks stripe over the dies like any other write |
| `tcg` | TCG Opal: Security Send / Receive, range locking on I/O | the commands are Invalid Opcode, I/O is never range locked, OACS bit 0 clear |
| `mctp` | MCTP / NVMe-MI endpoint and the admin NVMe-MI Send / Receive tunnel | packets are dropped, the tunnel is Invalid Opcode, OACS bit 6 clear |
| `smbus` | SMBus / I²C binding: MCTP over SMBus, NVMe-MI basic management read (`src/transport/mgmt/smbus.rs`) | the module is absent (compiled out) |
| `shell` | command shell (transport independent); the service supervisor is always built | the shell module is compiled out |
| `cmdtrace` | command records with phase times (`cmds`, `lastcmd`, `trace`; docs/SHELL.md); implies `shell` | the hooks in the I/O and admin paths compile to nothing, the record tables have no entries |
| `uart` | UART console (16550 model, shell on it); implies `shell` | module, state and `uart` command are compiled out |
| `log-text` (default, in `full` / `enterprise`) | the log macros also keep their lines in a RAM ring; shell `dmesg` (`docs/SHELL.md`) | the macros are as before (`defmt` or nothing) |
| `nor-media` | `NorNand`: the drive's media on a NOR flash (`docs/PICO2.md`) | the driver is absent |
| `nand-async` | `AsyncNandDriver` (interrupt / DMA completion) and the `BlockOn` adapter under the synchronous FTL; stalls the executor per NAND operation (`docs/MEDIA.md`) | the trait and adapter are absent |
| `bootpart` | NVMe Boot Partitions: BPINFO / BPRSEL / BPMBL, Firmware Commit CA 6 / 7, log page 15h (`docs/BOOTPART.md`); not in the profiles | CAP.BPS = 0, registers read 0, log 15h is zero |
| `planes-2`, `planes-4` | 2 or 4 planes per die: independent planes and lane write points in the FTL (`docs/PLANES.md`) | one plane |
| `size-tiny`, `size-psram` | small size sets of `config.rs` for RAM-poor boards (`docs/PICO2.md`) | the default full-size model |
| `telnet` | Telnet console over a TCP stream (`TelnetStream` + `TelnetConsole`); implies `shell`; no authentication | module, state and `telnet` command are compiled out |
| `usb` | USB CDC-ACM console (`UsbSerial` + `UsbConsole`); implies `shell` | module, state and `usb` command are compiled out |
| `sgl` | SGL data pointers for I/O (`src/transport/dataptr/sgl.rs`) | modules compiled out; Identify reports no SGL support |
| `tcp` | NVMe/TCP transport and Fabrics (`src/transport/nvmf/nvmetcp.rs`) | module compiled out; Identify has no fabrics fields |
| `pcie` | PCIe function model: config space, BAR0 MMIO, link, AER, FLR (`src/hw/pcie.rs`, `docs/PCIE.md`) | module compiled out; the register / doorbell API still works, no bus-master or link effects |
| `hmb` | Host Memory Buffer, FID 0Dh (`src/hw/hmb.rs`, `docs/HMB.md`) | module compiled out; HMPRE / HMMIN read 0 |
| `pmr` | Persistent Memory Region: PMR registers at E00h, BAR4, contents that survive power loss, file backing (`src/hw/pmr.rs`, `docs/PMR.md`) | module compiled out; CAP.PMRS clear |
| `cmb` | Controller Memory Buffer: CMB registers, BAR2, CMB data buffers (`src/hw/cmb.rs`, `docs/CMB.md`) | module compiled out; CAP.CMBS clear |
| `rdma` | NVMe over RDMA transport (`src/transport/nvmf/nvmerdma.rs`, `docs/RDMA.md`); shares `src/transport/nvmf/fabrics.rs` with `tcp` | module compiled out; Identify has fabrics fields only if `tcp` is on |
| `rsv` | Reservations: Register / Report / Acquire / Release, FIDs 81h-83h, log page 80h (`src/features/rsv.rs`, `docs/RSV.md`) | module compiled out; ONCS bit 5 and RESCAP clear |
| `encryption` | self-encrypting drive: AES-256-XTS on every block, per-range / per-namespace media keys wrapped at rest and sealed under the Opal passwords, PBKDF2 passwords (`src/crypto/{engine,keystore,sed}.rs`, `docs/ENCRYPTION.md`) | **compiled out**: data stored as written, Level 0 MediaEncryption clear, Opal passwords use the fixed-salt hash |
| `crypto-erase` | Sanitize Crypto Erase, Format NVM SES 2 as a key replacement (SANICAP bit 0, FNA bit 2); with `sanitize`, Sanitize Namespace (8Ch, 2.3+; Crypto Erase of one namespace, Sanitize Status log for a namespace target with NDE, MNSOIP 1, no media verification); implies `encryption` | SES 2 is handled as SES 1; Crypto Erase is Invalid Field |
| `cipher-null` (off by default) | null cipher backend instead of AES-256-XTS; implies `encryption` | AES-256-XTS |
| `opal-random`, `opal-mbr`, `opal-datastore`, `opal-sum`, `opal-sessions` | Opal Random method, MBR shadow, DataStore table, Single User Mode, session timeouts and ComID management (`src/cmdset/tcg/opal_ext.rs`, `docs/OPAL.md`); each implies `tcg` | that method, table or feature is absent |
| `otp` | OTP fuse array, lifecycle (`src/hw/otp.rs`, `docs/OTP_ROT.md`) | module and vendor opcodes C9h / CAh / CCh compiled out |
| `rot` | Root of trust: signed firmware, secure boot, anti-rollback, attestation (`src/crypto/rot.rs`); needs `otp` | firmware commit and boot do no verification |

| `nswp` | Namespace Write Protection, FID 84h (`src/features/nswp.rs`, `docs/NSWP.md`) | module compiled out; NWPC reads 0 |
| `hbs` | Host Behavior Support, FID 16h (`src/features/hbs.rs`, `docs/HBS.md`) | module compiled out; FID 16h is Invalid Field |
| `pel` | Persistent Event Log, LID 0Dh (`src/features/pel.rs`, `docs/PEL.md`) | module compiled out; LPA bit 4 clear |
| `defmt` (off by default) | `defmt` logging and `Format` derives (`src/log.rs`, `docs/PROBE_RS.md`) | log macros expand to nothing; verified only against a stand-in defmt |
| `pciem` (off by default; needs `std`, `tcp`) | PCIem host transport and bridge (`src/transport/pciem.rs`, `docs/PCIEM.md`) | module compiled out |

`sim`, `std`, `executor` and `embedded-storage` are unchanged.  The status LED (`docs/STATUSLED.md`) and persistent features (`docs/PERSIST.md`) are not feature gated.

**What "off" means.**  A feature is either *compiled out* (the code is not in the build) or only *switched off at run time* (the
capability is absent, the code stays linked).  Where code is compiled out, a **stand-in module** with the same names (doing nothing, or
returning Invalid Opcode / Invalid Field / Invalid Log Page) replaces it, so the controller code that calls into it needs no `cfg` at its call sites;
the stand-ins live next to the real code (`kv/stub.rs`, `zns/stub.rs`, `vendor/stub.rs`, `cs/compute_stub.rs`, `tcg/opal_stub.rs`,
`mgmt/mctp_stub.rs`, `features/keepalive_stub.rs`, `features/directive_stub.rs`, and short ones in `features/mod.rs`, `hw/mod.rs` and
`virtualization/mod.rs`).

| compiled out | switched off at run time only |
|---|---|
| `shell`, `uart`, `usb`, `telnet`, `sgl`, `tcp`, `rdma`, `smbus`, `kv`, `fdp`, `arb`, `vendor`, `cs`, `cs-ebpf`, `cs-wasm`, `zns`, `tcg`, `mctp`, `selftest`, `telemetry`, `lockdown`, `virt` (virtual functions, SR-IOV), `migration`, `sanitize` (handler, log page, shell command; the small busy-state check stays), `pciem`, `pcie`, `hmb`, `cmb`, `rsv`, `otp`, `rot`, `encryption`, `crypto-erase`, `opal-random`, `opal-mbr`, `opal-datastore`, `opal-sum`, `opal-sessions`, `nswp`, `hbs`, `pel`, `ratelimit`, `keepalive`, `directives`, `streams` (the Streams directive inside `directives`), `coalescing` (interrupt coalescing: completions are posted at once), `led` (activity and status LEDs) | the rest of the optional NVMe features (`nsmgmt`, `format`, `firmware`, `dbbuf`, `lbastatus`, `timestamp`, ...) |

Two shared helpers used to live inside a feature's module and were moved out so that feature can go: the DMA helpers (`dma_in`,
`dma_out`, the extra-namespace dispatcher `do_ext`) are in `src/cmdset/nvm/iohelp.rs`, and the controller id list type is
`subsystem::CtrlIds`.  `smbus` implies `mctp`; `cs-ebpf` and `cs-wasm` imply `cs`; `cmb` and `pmr` imply `pcie`; `rot` implies `otp`; `crypto-erase` and `cipher-null` imply `encryption`; the `opal-*` features imply `tcg`; `fused` implies `compare`;
`uart`, `usb`, `telnet` imply `shell`; `streams` implies `directives`; `tcp` and `rdma` imply `keepalive` (fabrics require Keep Alive); `pciem` implies `std`, `tcp`, `host`.  A sweep that builds the crate with each default feature off in turn shows no
other hard dependency (all 54 build), but a few features are useless without a partner (`virt` without `pcie` has no SR-IOV config space on the bus).

**Profiles.**  Features are additive, so a profile is a named list you enable with the defaults turned off:

```toml
nvme-rs = { version = "0.1", default-features = false, features = ["enterprise"] }
```

| profile | contents |
|---|---|
| `full` (= `default`) | everything above that is on by default |
| `enterprise` | `full` without the client features: `hmb`, `apst`, `hctm` |
| `minimal` | `pcie`, `timestamp`, `keepalive`, `format`, `firmware`, `dsm`, `write-zeroes`, `shell`, `uart`, `coalescing`, `led`: a PCIe SSD with trim, format, firmware update and a console; no fabrics, management, security, virtualization, computational, zoned or key-value |

Every profile builds (library and all tests; a test that needs a feature the profile lacks is skipped through `required-features`).  They were
checked to **compile**; the full test suite was run only with the default (`full`) features plus the console transports.

**Tests.**  The suite is written for the full configuration.  A test file that covers one feature declares it in `required-features`
in `Cargo.toml`, so it is skipped when that feature is off; the catch-all files (`admin_tests`, `fw_tests`, `identify_heap_tests`,
`keepalive_tests`, `logpages_tests`, `ns_tests`, `pcie_tests`, `persist_tests`, `regs_tests`, `shell_tests`) assume the full set of
namespaces, log pages and features and require `full`.  So `--no-default-features --features minimal,sim` (or `enterprise,sim`) compiles every
test target and runs the ones that fit; it was **not** run, only compiled.

## Optional NVMe features (Cargo switches, run-time off)

`nsmgmt` (Namespace Management / Attachment), `format`, `firmware` (download / commit), `sanitize`, `selftest`, `directives`, `streams`,
`dbbuf`, `virt`, `migration`, `lockdown`, `lbastatus`, `telemetry`, `timestamp`, `keepalive`, `hctm`, `apst`, `ratelimit`, `coalescing`, `led`,
`compare`, `write-uncorrectable`, `dsm`, `write-zeroes`, `verify`, `copy`, `fused` (needs `compare`), `errrec`, `idlists`,
`logpages` are all in `default`.  The miscellaneous feature IDs (11h, 13h-15h, 17h-1Ch, 1Fh) are always built and always on.  Switched off, each removes its opcodes
(Invalid Opcode), feature IDs (Invalid Field), log pages (Invalid Log Page), Identify CNS values, and its Identify Controller /
Namespace bits (OACS, ONCS, LPA, CTRATT, FUSES, SANICAP, NSFEAT, EDSTT, HCTMA, APSTA, KAS), and the entries in the Commands
Supported and Effects, Supported Log Pages and Feature Effects logs (`src/controller/optional.rs`).  The code stays compiled.

`fdp` (Flexible Data Placement, `docs/FDP.md`) is different: it is **compiled out** (module, state, write routing, namespace
create parsing).  FID numbers corrected from libnvme's table: Power Loss Signaling 1Bh, Performance Characteristics 1Ch,
FDP 1Dh, FDP Events 1Eh, Namespace Admin Label 1Fh.

## Error handling features: 03h, 05h, 12h

`src/features/errrec.rs` (the module comment has the layouts), tests in `tests/errrec_tests.rs`.  Layouts and values from memory, unverified.

* **03h LBA Range Type** (per namespace): Set takes a 4 KiB page of 64-byte entries (NUM in CDW11 bits 5:0); entries must be inside
  the namespace and not overlap; at most 64 per namespace.  Get returns them (default: one range, the whole namespace).  Advisory only.
* **05h Error Recovery** (per namespace): TLER (CDW11 bits 15:0, 100 ms units) and DULBE (bit 16).  With DULBE set, a Read of a
  deallocated or never written block completes with Deallocated or Unwritten Logical Block (SCT 2 / SC 87h).  NSFEAT bit 2 reports it.
  TLER is kept and reported but limits nothing: recovery takes no modelled time, so a read of an uncorrectable block fails at once.
* **12h Read Recovery Level**: RRL 0..=15 (default 15); one implicit NVM set, so set ids 0 and 1 are accepted.  CTRATT bit 2 reports it.
  Like TLER, the level is kept and changes nothing.
* All three are in the Feature Identifiers Supported and Effects log and are cleared at a controller reset (`ErrRecState::reset`;
  untested, there is no simple test entry for a controller reset).
