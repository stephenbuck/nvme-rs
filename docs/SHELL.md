# Shell

`src/console/shell.rs`. A line-based command shell over any `ShellIo` (shape of `embedded_io_async::Read` / `Write`:
`read` and `write_all`). **It is not the `embassy-shell` crate.** That crate exists (0.2, `Shell::add_command` with
boxed async handlers, `Shell::run(input, output)`, history, completion), but nothing could be compiled against it
here, so this is a small self-contained implementation. Sketch of forwarding to it: see the module docs (untested).

Editing: echo, backspace, Ctrl-U, Ctrl-C, Ctrl-D (on an empty line ends the session), CR / LF / CRLF; lines are cut at `SHELL_LINE_MAX` (128) with a bell.
Up / Down recall the last 8 lines, Tab completes the command name and, for `features get` / `features set`, the feature name and, for `read write verify fill trim bench lba cmp`, the id of an attached namespace (a second Tab lists the candidates); `help <name>` and `<name> -h` add an example line where there is one, `more <cmd>` pages output 20 lines at a time
(space: next page, `q`: stop); other escape sequences are still ignored.  Without it: no history, no completion.

## Running it

    cargo run --release --features sim --bin shell

starts an emulated drive and an interactive `ssd>` prompt on your terminal (`src/bin/shell.rs`).  Try `help`, `status`, `smart`,
`queues`, `gc`, `inject read-error 0 3`.  Ctrl-D on an empty line exits.  The terminal is put into raw mode with `stty` so the
shell does its own echo, and restored afterwards.  Piped input works too: `printf 'status\nsmart\n' | cargo run --release --features sim --bin shell`.
Time is virtual and only advances while firmware work runs; the drive has no host workload unless a command (such as `sanitize`)
creates one.  On real hardware, give `shell_run` a UART implementing `ShellIo`.

| Command | Shows / does |
|---|---|
| `help` | commands, including registered ones |
| `status` | uptime, firmware, boot state, health, temperature and its source, I/O counts, queues, NOR, power cycles |
| `version`, `uptime` | |
| `board` | the board the firmware runs on (build target and description), the clock (virtual or hardware), the host link, where the data lives, the size set, and the backends wired in: media, NAND driver, GC policy, DMA copy, NOR flash, compute engine.  Geometry and features are in `config` |
| `smart` | the SMART log in words |
| `temp` | composite, source (adc / model / override / sensor faulty), thresholds, ADC counters; `temp set <K>` / `temp set off` |
| `errors [n]` | newest error log entries |
| `fw` | slots, active / next, boot state; `fw confirm`, `fw activate <slot>`.  Replaces `fwslot` and `fwactivate` |
| `boot` | trial / revert state and counters |
| `nor` | the NOR flash backend (simulated, host file or the board's HAL flash) and the persistence counters; `nor flush`, `nor shutdown` |
| `queues` | the admin queue and each I/O SQ: entries, commands outstanding and tracked in flight, its CQ, and with `arb` its priority class and commands served; each CQ; commands in flight, the oldest one, PRP pool pages free.  Replaces `qd` |
| `features` | |
| `ftl` | the backends (media, NAND driver, GC policy), then free blocks, erase-count spread, spare and wear |
| `log <lid hex> [bytes]` | a log page: decoded for 01 (errors), 02 (SMART), 03 (firmware slots); any other page, or any page with a byte count, as a hex dump (up to 512 bytes).  Replaces `logpage` |
| `tasks` | supervised services: name, state, mode, readiness |
| `stats` | host reads / writes / flushes / trims, bytes, average and maximum latency per direction |
| `power` | current power state, APST transitions, wake-ups and the wake latency paid, time in each state |
| `pcie` | (feature `pcie`) link generation and width, bandwidth, first error, device status, MMIO / FLR / retrain counters |
| `fdp` | (feature `fdp`) disabled, or configuration, handles, isolation mode, invalid placement ids and per-handle pages written / blocks / pages left |
| `debug [args]` | developer hook: `sh_debug` forwards to the empty stub `debug_stub` in `console/shell.rs` (prints nothing); put temporary diagnostics there |
| `mem [mark \| reset]` | configured sizes of NAND, L2P, host RAM model, SLM (`cs`), ZNS data (`zns`) from `config.rs`; live use; the heap counters (allocations, frees, live and peak bytes, allocations since `mem mark`; `reset` clears the peak; needs the global allocator wrapped in `heapstat::Counting`, otherwise it says so) |
| `config` | the product name and model number (`PRODUCT_NAME`, `MODEL_NUMBER` in `config.rs`; the model number is Identify Controller MN), compile-time geometry (channels, dies, blocks, page size, over-provisioning), transfer and queue limits, and which Cargo features are on / off |
| `hmb` | (feature `hmb`) enabled or not, size, descriptors, cache slots, hit / miss / update / error counters |
| `rsv` | (feature `rsv`) `[nsid]` reservation counters and, per namespace, type, holder, generation, PTPL, registrant count |
| `gc [run]` | the GC policy, free blocks and thresholds and whether background GC is wanted; free / open / full / bad blocks per die (and the lanes with planes); the cheapest victim block; GC / wear levelling / retirement counters and write amplification. `gc run` does one background pass first |
| `aer` | async event requests waiting, events queued, masked event types |
| `zones` | (feature `zns`) which zones each zoned namespace holds, and zone state totals (zone numbers are the zone table's); `zones [n]` lists used zones or zone n; `zones changed` shows each controller's Changed Zone List (not cleared); `zones die` shows the die each zone is meant for, where its pages really are, and how many GC moved off the die |
| `kv` | (feature `kv`) the store backend, and per key-value namespace its key count and bytes used; the log state |
| `kv use <nsid>` | (features `kv`, `host`) the key-value namespace the `kv` commands below address (default: the lowest-numbered) |
| `kv put [-n\|-e] <key> <text...>` | (features `kv`, `host`) store text; `-n` only if the key is new, `-e` only if it exists |
| `kv putx [-n\|-e] <key> <hex>` | store bytes given in hex |
| `kv putp <key> <byte\|inc\|rand> <len>` | store a patterned value of `len` bytes |
| `kv get <key>` | show a value (text, or a hexdump of the first 128 bytes) and its size |
| `kv del <key>`, `kv exists <key>` | delete a key; test for it |
| `kv list [-k] [prefix] [from <n>]` | keys in order (40 per page) with each value's size and first 16 bytes, and the count; `-k` lists keys only; `from <n>` shows the next page |
| `kv fill <n> [len]` | store keys `k0000`.. with an incrementing pattern |
| `kv clear confirm` | delete every key of the namespace |

A key is up to 16 bytes of text, or `0x` and hex digits for binary keys.  Words after the key in `kv put` are rejoined with single spaces, and a text value is limited by the 128-byte command line; use `putp` for large values.
| `dma` | the DMA copy backend (`cpu (memcpy)` in the simulator, the board's DMA channel on hardware), engine transfers, bytes, errors |
| `sanitize` | ever sanitized, global data erased, last CDW10, Sanitize Status progress; `sanitize start confirm` runs a block erase (needs feature `host`; destroys data) |
| `panic` | the panic record found at boot (location, uptime, message, last log lines); `panic clear` erases it from flash (`docs/PANIC.md`) |
| `powerfail` | power-fail protection: no argument runs the sequence (refuse I/O, drain the write buffer, write the TRIM journal, report whether it fit the budget); `powerfail status`; `powerfail plp on\|off`; `powerfail budget <us>`; `powerfail nssr confirm`, an abrupt NVM subsystem reset with no shutdown notification (**not** a power loss: the device cannot cut its own power).  After the power-fail signal the controller refuses I/O until reset (`docs/POWER_SAFETY.md`) |
| `reset` | `reset ctrl` (CC.EN = 0), `reset subsystem` (NSSR), `reset stats` (FTL, host I/O and DMA counters) |
| `inject` | `read-error <ppn> <bits>`, `program-fail <block>`, `zone <n> ro\|offline` (`zns`), `pcie <error>` (`pcie`): emulator fault injection |
| `watchdog` | feeds, withheld feeds, commands in progress, stuck slot (`docs/WATCHDOG.md`) |

Extend with `ssd.shell_register(name, help, |ssd, args, out| out.push_str(..))` (synchronous; a plain `fn(&Ssd, &[&str], &mut ShellOut)`,
so a non-capturing closure; replaces a built-in of the same name; at most `SHELL_CMDS_MAX` = 16 commands, `false` when full).
`shell_exec(line)` returns the output in a fixed `ShellOut` buffer (derefs to `&str`; handy for logging); `shell_run(&mut io)` runs the
interactive session; `SimTerminal` is a scriptable terminal for tests.

## No heap
`shell.rs` allocates nothing: output goes to a `SHELL_OUT_MAX` (3072) byte buffer (more is cut and ends in `[truncated]`),
a command line is at most `SHELL_LINE_MAX` (128) bytes and `SHELL_WORDS_MAX` (8) words (else `line too long` / `too many words`),
and the command table is a fixed array.  Commands that read other modules use borrowing visitors (`nvme_err_each_newest`, `ns_summary_to`) instead of copying lists.  `SimTerminal` (the test terminal) still uses `Rc`/`Vec`.

`uart` shows the UART; the UART (`docs/UART.md`) is a ready-made `ShellIo` (`ssd.uart_io()`, `ssd.uart_shell_task()`), paced by the baud rate.

## Gaps

- Handlers are synchronous (built-ins that need the controller are async inside the crate).
- The shell has full control of the controller (`temp set`, `fw activate`, `nor shutdown`) and no authentication; do not
  expose it on an untrusted link.
- Output is buffered per command; no paging, no Ctrl-C cancel of a running command.

## Help and categories

`help` lists the commands by category, the categories in name order (controller, data, firmware, hardware, health, other, shell, system, test, trace; `other` holds registered commands outside every category) and the commands of each in name order (`help <category>` too); a command that is
not compiled in is left out.  `help <category>` lists one with descriptions, `help all [n]` every command in name order, 30 per page (the output buffer is 3 KiB),
`help <name>` or `<name> -h` one line.

## More commands (part of the `shell` feature)

One table (`COMMANDS`) and one dispatcher in `src/console/shell.rs` hold every built-in command; these are the ones with their own tests in `tests/shell_command_tests.rs`.  Destructive commands need the word `confirm` last.

| Command | |
|---|---|
| `regs` | CAP, VS, INTMS, CC, CSTS, AQA, ASQ, ACQ decoded |
| `identify ctrl [nvm\|kv\|zns\|compute\|slm]` / `ns [n]` / `kv` / `zns` / `compute` / `slm` / `list` | decoded Identify data. `ctrl` is Identify Controller; with a command set, that set's controller structure (CNS 06h: ZASL and version for zoned, the version for compute and SLM). `ns n` names the namespace's command set, shows the NVM structure (CNS 00h, with LBA formats) for NVM and zoned namespaces, and the command set's own structure (CNS 05h) for the others: KV formats and limits, zone size and resource limits, SLM size and Memory Copy limits, compute program limits. `kv`, `zns`, `compute` and `slm` are `ns` of those namespaces (4, 5, 2, 3). `list` gives each active namespace with its command set |
| `features get <fid\|name> [sel]`, `features set <fid\|name> <value> [save]` | Get / Set Features by number or name (`kato`, `timestamp`, `arbitration`, ...), data shown for features that return it. `save` sets the Save bit and flushes NOR, so the saved value is on flash at once |
| `save` | flush NOR |
| `cmds`, `lastcmd [n]`, `trace ...` | command log, see below |
| `read <nsid> <lba> [n]`, `hexdump [off] [len]` | read up to 16 blocks, show 64 bytes; dump the buffer |
| `write <nsid> <lba> <hexbyte\|inc\|rand> [n] confirm`, `fill ... confirm`, `trim <nsid> <lba> <n> confirm` | modify data |
| `verify <nsid> <lba> <n>` | Verify in chunks of 64, failing LBAs listed (first 8) |
| `bench <nsid> seq\|rand r\|w <secs> [confirm]` | queue depth 1, 4 KiB: IOPS, MB/s, average, p50 / p99 as power-of-two bucket bounds, max. Capped at 60 s and 200000 operations; the shell is busy meanwhile |
| `lat [reset]` | read / write average, p50, p90, p99, p99.9, max from the firmware histogram |
| `wear`, `scrub [pages]\|reset` | erase count distribution, the most worn and the three coldest blocks (with state), whether static wear levelling is due, its runs and pages moved; read pages (from a cursor) so blocks with many corrected bits are flagged for refresh |
| `inject list\|clear\|delay <us> [n]\|uncorrectable <lba> [n]\|bitflip <lba> <bits>` | added to the earlier `inject` forms |
| `selftest short\|ext\|abort`, `flr` | device self-test; function level reset |
| `ratelimit show [nsid]\|set <nsid> <iops> <kib_s> <burst_us>` | the vendor rate limiter (feature `ratelimit`) |
| `topology` | the NVM subsystem: controllers (id, slot, kind), what they share, per-controller namespace attachment matrix, free space |
| `ns wp`, `ns create <blocks> [shared] [group N]\|create <bytes> kv\|create zns [blocks]\|delete <n> confirm\|attach <n>\|detach <n>` | `wp`: each namespace's write protection and the commands refused (feature `nswp`); namespace management (feature `nsmgmt`); `shared` creates a shareable namespace, `group` sets its ANA group; `kv` creates a key-value namespace (at the lowest free pool NSID) holding `<bytes>` of keys + values; `zns` creates a zoned namespace of `[blocks]` (whole zones; default every zone) from the free zones |
| `lba <nsid> <lba>` | where one logical block lives: the FTL lba, then die (and channel), block within the die, page within the block (plane with multi-plane), global block and physical page; then that flash block's valid pages, state and erase count; or "not mapped", and the uncorrectable mark |
| `blocks [die]`, `blocks bad` | `bad`: the bad block list and spare; otherwise one line per die: `.` free, `O` open, `B` bad, a digit for a full block (valid pages in tenths: low digits are garbage-collection candidates) |
| `crypto otp`, `crypto rot` | fuse array (lifecycle, config bits, region locks, ROTPK hash prefixes, security version) and the root-of-trust boot record and counters (features `otp`, `rot`) |
| `zones zrwa`, `streams`, `pi`, `virt` | read-only views of ZNS random write areas, the Streams directive, protection information format, and SR-IOV resources (each needs its feature) |
| `pmr`, `pmr flush`, `pmr lossy on\|off` | Persistent Memory Region: enabled / ready / memory space, writes not yet persistent, counters; make everything persistent; choose whether a power loss takes back un-persisted writes (feature `pmr`) |
| `snap` \| `diff` | `snap` records the I/O and FTL counters, `diff` prints only what changed since (`snap clear` forgets all). `snap a` / `snap b` / `snap c` fill named slots; `diff x y` compares two of `snap`, `a`, `b`, `c`, `now` (y minus x) |
| `watch <n> <ms> <command...>` | runs a command n times (at most 20), ms apart (at most 10000) |
| `cmp <nsid> <lba> <n> <hexbyte\|inc\|zero>` | reads and compares with what `write ... <pattern> <n>` stores; the first differing byte (LBA, offset, read, expected) and the count |
| `opal locks` | every locking row that is a namespace's global row or has a range or a lock: the namespace it guards (rows 9–21 are the pool NSIDs 4–16, 30–31 NSIDs 2–3), read / write lock state and enable, lock on reset, and whether a transaction is open |
| `crypto` | the cryptographic backends in use (compile-time choices): media cipher engine, protocol and simulation random generators with their entropy source, hash / MAC / KDF, key wrap, password stretching, signatures, fabrics authentication, Opal; which security features are built; key and engine counters |
| `crypto keys` | (feature `encryption`) every media key slot (in RAM or wrapped, sealed under the Opal passwords or under the device key, generation), the Locking SP key, and the key map from media LBAs to slots |
| `crypto random [n]` | n (default 32) bytes from the protocol random generator |
| `crypto opal [locks\|mbr]`, `crypto otp`, `crypto rot` | Opal locking state (and its MBR shadow and Single User Mode), the fuse array, the root of trust |
| `crypto opal block-sid confirm` | (features `tcg`, `host`) block SID authentication until the next power cycle; `crypto opal` then shows it as BLOCKED |
| `crypto opal psid-revert <psid> confirm` | revert the whole drive with the PSID (erases every namespace, SID password back to MSID, Locking SP inactive) |
| `compute` | the engine's VM backend (the eBPF interpreter, or none without `cs-ebpf`), programs, range sets, counters |
| `compute queue` | the Execute completions queued on the compute engine, in posting order (and whether the engine is held): queue, arbitration class, controller, program, queued or aborted |
| `fabrics` | (feature `tcp`) subsystem and discovery NQN, the socket listener and its counters (when a bridge runs), transports, the open association (host NQN and id), NVMe/TCP counters |
| `fabrics reset\|allow any\|add <nqn>\|del <nqn>\|digest header\|data on\|off` | host allow-list and digest policy for new connections |
| `crypto auth host <nqn> <secret>\|del <nqn>\|ctrl <secret>\|none\|require on\|off` | DH-HMAC-CHAP secrets and policy (docs/NVMETCP.md); secrets are never printed |
| `tcp [conns]` | (features `tcp`, `host`) open NVMe/TCP connections: id, admin or I/O queue, digests, commands waiting for data |
| `tcp discover` | what `nvme discover` would list: the discovery log read over a loopback connection |
| `tcp stats` | PDU, byte, command, R2T, termination and digest-error counters |
| `tcp close <id\|all>` | close one connection or all (I/O connections first; closing the admin connection ends the association) |
| `tcp selftest confirm [hdgst] [ddgst]` | loopback session: handshake, admin Connect, Identify (checks the NQN), I/O Connect, write / read back / restore LBA 0.  Then reads the discovery log.  Deletes I/O queue pair 1 and needs no association to be open |
| `slm`, `slm stats` | (feature `cs`) the subsystem local memory (NSID 3): size, the backend that holds it, counters |
| `slm write <off> <hex>`, `slm read <off> <len>` | (features `cs`, `host`) write bytes to subsystem local memory; hexdump up to 256 bytes |
| `slm fill <off> <len>`, `slm copy <dst> <off:len>[,..]` | Memory Fill (zeros); Memory Copy (gather; enables the copy formats in Host Behavior Support first) |
| `slm bench read\|write\|fill\|copy <bytes> <secs> [confirm]` | Memory Read / Write / Fill / Copy commands of `bytes` (a dword multiple, at most 64 KiB) one at a time across the memory (a copy moves the lower half into the upper) for 1-60 s: commands per second, MB/s, latency spread, and the backend.  All but `read` change the memory and need `confirm` |
| `compute set new <off:len>[,..]`, `set del <id>`, `set list` | memory range sets |
| `compute run <prog> <off:len>[,..]\|set:<id> [p1] [p2]` | Execute a program; `prog` is a number or `crc32`, `count`, `fill`, `sum32`.  Device-defined programs must be active first |
| `compute prog list\|activate <n\|all>\|deactivate <n\|all>\|unload <n>` | program management |
| `compute prog load <n> sumbytes` / `ebpf <image>` / `wasm <image>` | load the built-in eBPF sample (sum of bytes), a raw eBPF image, or (feature `cs-wasm`) a WebAssembly module, inactive until activated.  `<image>` is hex on the line, or `slm:<off>:<len>`: read from the local memory, where `slm write`s staged it (a line holds 128 bytes; examples/csd-wasm) |
| `compute selftest` | fill local memory with a pattern, run the device programs (and the eBPF sample) and compare with host-computed results |
| `nand` | the media backend (the FTL, or another `Media`) and the NAND driver under it (simulated, file image, NOR, flash controller), the geometry, and (when there is NAND) the flash controller counters: page reads, programs, erases, ECC corrected pages and bits, read retries, uncorrectable pages, failed programs and erases, bad blocks (totals; the model keeps no per-die ECC counters or read levels).  Replaces `nandctl` |
| `ctl` | every controller of the subsystem: kind, attached namespaces, ANA state per group; queue counts of this one |
| `events` | queued asynchronous events (type, info, log page), requests waiting, masked types |
| `fault read\|prog <die> [n]` | `prog`: the next program of n open (else free) blocks of the die fails; `read`: n mapped pages of the die read with more bit errors than the ECC corrects (`erase`: not modelled) |
| `cut now \| after <n> writes \| in <ms> \| cancel \| status` | requests a power cut.  The shell cannot power-cycle the drive it runs on, so the *request* is checked when a command line ends (`n` counts completed write commands): the session then ends, and the owner takes it with `Ssd::cut_take()` and calls `power_cycle` (the `shell` binary does, for a RAM drive; with `--dir` it skips the clean shutdown instead).  Programs in flight at that moment are torn, the write cache is lost |
| `export [file]` | counters, difference since `snap` and namespaces as one JSON object (to a file with the `std` feature) |
| `expect [!]<text> : <command>` | runs the command, `PASS` if its output has (with `!`: lacks) the text, else `FAIL` and the output; `expect` shows the tally, `expect reset` clears it |
| `mem` | now also a `live use:` part: host RAM handed out, PRP pool, parked Execute completions, PMR writes not durable, commands tracked |
| `time`, `dumpstate` | |
| `echo`, `repeat <n> <cmd>` (n <= 50), `alias [name "cmd; cmd"]`, `unalias`, `run <alias>` | `;` separates commands (not inside double quotes); 4 aliases of 12-character names and 64-character bodies; an alias cannot hide a command; no alias inside an alias; `repeat` does not nest |

### Command log

Feature `cmdtrace` (implies `shell`; in `full`, `enterprise`, `minimal` and the RP2350 target).  Every I/O command (recorded when it starts and when it completes) and every admin command
(when it completes) is a record: kind, nsid, queue, command id, LBA / CDW10, blocks / CDW11, submit and completion time, status, and for I/O the **phase times**, in ns after submission:
`start` (a worker took it), `in` (its data is in controller memory: Write, Compare), `media` (programs done, or blocks read / checked: Read, Write, Compare, Verify), `out` (its data is
in host memory: Read).  `lastcmd`, `trace dump` and `cmds` show them as `[start +0.4 in +2.1 media +9.8 out +12.0]` (us).  The time from the last phase to the completion is the
completion path (interrupt coalescing, the `inject delay` fault, the timing model's completion wait).  Fixed arrays, no heap.

* **Off at run time:** `trace record off` stops every record (`cmds`, `lastcmd`, `trace`) and forgets what is in flight; each hook is then one flag test.  `trace record on` resumes.
* **Compiled out** (a build without `cmdtrace`): the hooks in the I/O and admin paths are empty inline functions that take no clock reading, and the tables have no entries (no RAM).
  `cmds`, `lastcmd` and `trace dump` show nothing; `trace record` says it is compiled out.
* Host API: `Ssd::cmd_log(n)` (the last `n` records, newest first), `CmdRec::phase_ns(CmdPhase)`.  Tests: `tests/cmdtrace_tests.rs` (with and without the feature).

* `cmds`: I/O commands in flight (32 slots; admin commands are serial and appear only when they complete).
* `lastcmd [n]`: the last 16 completions, always recorded.
* `trace on [err] [op=<name prefix>] [q=<n>] [ns=<n>]`: record matching completions into a second ring of 64; `trace off` (the ring is kept), `trace filter`, `trace dump [n<=30] [skip]` newest first, `trace clear`, `trace record [on|off]`.
  Off by default: the cost when off is one flag test per command.
* With the `defmt` feature each I/O completion is also a `defmt::trace!` line (queue, command id, LBA, blocks, latency, success).
* This is separate from the event trace behind telemetry data area 3 (`features/telemetry.rs`), which holds text lines about controller events.

### Not covered

No admin commands in the in-flight list; asynchronous event requests are not logged when they complete; `identify csi` is not implemented (I was not sure of the CNS layout); nothing here was run against real hardware.

## Text log and `dmesg` (cargo feature `log-text`, in `full` and `enterprise`)

`src/logring.rs`, tests `tests/logring_tests.rs`.  The log macros of `src/log.rs` (`trace! debug! info! warn! error!`) also write their line into a RAM ring, which the shell shows on any
transport (UART, USB CDC, telnet).  With `defmt` a message goes to both; without it the macros used to compile to nothing and now keep text.

* `dmesg [n]` the newest n (default 20, at most 25) lines, oldest first: `[  seconds.micros] LEVEL text`, then lines kept, lines lost, and the threshold.
  `dmesg level trace|debug|info|warn|error` sets the lowest recorded level (default `info`; admin commands log at `debug`); `dmesg clear`.  `dumpstate` ends with the last 4 lines.
* `LOG_LINES` (64) lines of `LOG_LINE_MAX` (96) bytes in `config.rs`: about 7 KiB of static RAM.  The oldest line is overwritten and counted as lost; longer messages are cut at a character boundary.
* Lines below the threshold are dropped before they are formatted, so `debug!` and `trace!` cost a comparison.
* **One ring per program.**  The macros have no device handle (several call sites are in sub-structs), so on firmware it is a static.  It is not locked: call the macros only from the executor
  thread, not from an interrupt handler or another core (a re-entrant call is dropped and counted as lost).  With `std` (host tests) it is thread local, one ring per test thread.
* It is a history for a person at a prompt.  It is **not pushed to the console**: a line appears when you run `dmesg`, not while you type.  A live follow mode would need `shell_run` to wait on the
  transport and the log together and redraw the prompt; that was left out because the cancel safety of the USB and telnet reads is not verified.
* Over telnet (no authentication) `dmesg` shows controller events to anyone who connects, as the rest of the shell does.

`tasks` lists the nodes of the supervisor graph the binary attached (`Ssd::attach_supervisor`, see `SUPERVISOR.md`).  The host shell runs NOR and the shell as nodes, and NOR is always attached (a simulated NOR in RAM, or `nor.bin` with `--dir`); a drive with no graph attached says "no supervisor running".
