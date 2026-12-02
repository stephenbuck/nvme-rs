# Encryption: investigation (nothing implemented)

Investigation only: no code changed.  Layouts, algorithm choices and spec behaviour are **from memory** of NVMe, TCG Storage (Opal), NIST SP 800-38E / IEEE 1619 (XTS),
NIST SP 800-88 and the NVMe/TCP transport spec; none were checked against the documents.  Nothing here was compiled.

## 1. What exists today

| Where | State |
|---|---|
| `docs/OPAL.md`, `cmdset/opal.rs` | Level 0 reports media encryption.  `GenKey` / `Revert` / `RevertSP` call `opal_erase`, which **trims the range's blocks** (`ftl.trim` per LBA, `unpoison`).  No key exists; "crypto erase" is a deallocate, so after it a read returns zeros, not garbage. |
| `controller/admin.rs`, `docs/NVME.md` | Format NVM SES 2 (crypto erase) is accepted and handled as SES 1.  `SANICAP` advertises Block Erase only; Crypto Erase and Overwrite are not implemented. |
| `hw/rot.rs` | Hand-written **SHA-256, HMAC-SHA-256, LMS / LM-OTS** (verified against vectors per the module doc), a UDS in OTP fuses, DICE-style CDI / alias key.  This is the only crypto in the crate.  **No AES, no RNG, no KDF beyond HMAC, no asymmetric crypto except LMS verification.** |
| `hw/nor.rs` | CRC-32 records only: no confidentiality, no authentication of what is stored (L2P journal, Opal state, firmware slots). |
| `transport/nvmetcp.rs`, `nvmerdma.rs` | No TLS, no DH-HMAC-CHAP (`docs/NVMETCP.md`: "Authentication, discovery, TLS ... not supported"). |
| `transport/mctp.rs` | No SPDM / secure messaging. |
| `Cargo.toml` | No crypto crate.  Package installs are off in this environment, so any crypto must be hand-written or wait for a network change. |

## 2. Five separable pieces

### A. Data-at-rest media encryption (the core piece)

**What it means for a drive:** every data page is encrypted on its way to NAND and decrypted on the way out, by an inline engine, with keys the host never sees.

**Why this crate fits unusually well.**  `PAGE_SIZE` is 4096 and is also the logical block size, so one LBA is exactly one NAND page and one XTS *data unit*.  Pages are
looked up through `Oob.lba`, so the tweak (the LBA) is known at both program and read time and **GC can copy ciphertext without decrypting**, because the tweak is the
logical address, not the physical one (a PPN tweak would force decrypt / re-encrypt on every GC move and wear-levelling move).  The cost of that choice is the usual
one: identical plaintext at the same LBA under the same key gives identical ciphertext, which XTS accepts.

| Design question | Options | Leaning |
|---|---|---|
| Cipher | AES-256-XTS (storage standard, what Opal drives use) / AES-256-CTR / ChaCha | XTS, tweak = LBA (64-bit LE) in the 128-bit tweak block, key 2 x 256 bits |
| Key granularity | one MEK for the drive / one per namespace / one per Opal locking range | **Per namespace plus one per locking range**: Opal GenKey on a range then really changes that range's key, and a namespace deletion destroys its key |
| Where the engine sits | between DMA and the page buffer in the write path, between page buffer and DMA in the read path | New `hw/crypto.rs` engine with throughput and setup time, serialised like the DMA engine (a `crypto` shell line next to `dma`) |
| Timing | model AES throughput (`CRYPTO_MBPS`, `CRYPTO_SETUP_NS`) as a pipeline stage | yes: otherwise encryption looks free; add per-direction counters |
| Key storage | keys wrapped by a KEK derived from the UDS (`HMAC(UDS,"MEK-WRAP" ..)`) and stored in NOR; plaintext keys only in RAM | reuses the `rot` machinery; without `otp` / `rot` fall back to a documented test key |
| Key generation | needs a random source | **gap**: the crate has no RNG.  Options: the existing `Nand` PRNG (not cryptographic, fine for an emulator, must be labelled), a DRBG built on HMAC-SHA-256 (HMAC_DRBG, small, uses existing primitives) seeded from a config seed or the host / UDS |
| Reads of unwritten / deallocated LBAs | must return zeros (DLFEAT) and must **not** be decrypted | the FTL already knows the LBA is unmapped; skip the engine |
| Write Zeroes / Trim / Format | unchanged logic; no engine involved | unchanged |

**Interactions that need a decision:**

* **Protection Information** (`cmdset/pi.rs`): PI is generated and checked on **plaintext** at the host boundary (checked after decrypt on read); the PI bytes in NAND metadata are stored as they are (the spec treats them as end-to-end protection, they are not encrypted by XTS).  Decision: leave PI in the clear in the out-of-band area.
* **Compute / SLM / eBPF** (`cmdset/compute.rs`, `ebpf.rs`): computational storage reads media into SLM.  These see plaintext (the engine is below the FTL read); that is the only sensible semantics for a self-encrypting drive, and worth saying in the docs.
* **Compare / Verify / Copy**: Compare and Copy read through the normal path; Verify without a data transfer should still run the read path (decrypt + ECC / PI) so an engine fault is detectable.
* **Bad-block / raw reads, `inject read-error`**: injected bit errors are on ciphertext, as on real media; the existing ECC model is unaffected.  A forced wrong key is a good *fault injection* (`inject key-fault <nsid>`).
* **ZNS / KV / FDP / Streams**: all go through the same page program path; encrypt at the lowest page-write function so none of them needs changes.  KV values are pages too.  Check that the KV index pages are not special-cased.
* **GC / wear levelling / refresh** copy ciphertext (tweak = LBA).  Tests must prove this by counting engine operations during GC (zero).
* **HMB** keeps part of the L2P in *host* memory: the mapping is metadata, not user data, and is not encrypted (a real drive may encrypt it; say so as a limit).
* **Persistence** (`PERSIST.md`): the L2P journal / checkpoint in NOR names LBAs and PPNs.  Not secret, but the *wrapped keys* must persist and survive power cycle, Format and Sanitize, and must be wiped by crypto erase.  Keep them in their own NOR key, written with the existing record format.
* **Multi-controller / SR-IOV**: the key store belongs to the subsystem, not to a controller, like namespaces.

**What this gives you:** a real crypto erase (below), Opal Level 0 `Media Encryption` that is true, per-range keys that make a locked range unreadable *even if the lock were bypassed*, and a place to attach secure-erase tests.

**Size:** engine + AES-256 + XTS (~300 lines, table-free S-box variant keeps `no_std` size small; constant-time is a goal on real hardware, not testable here), key store and wrap (~150), HMAC_DRBG (~80), hooks in write / read path (~60), Opal / Format / Sanitize / namespace-delete wiring (~120), shell + docs, ~25 tests.  Test vectors: AES-256 and XTS vectors from IEEE 1619 / NIST **from memory are unreliable**; a hand-typed vector that is wrong would pass a wrong implementation only if the implementation matched the same mistake, but I could not verify either.  Cross-check against a second implementation: this container has the `openssl` CLI and Python `cryptography` 50.0.1, so vectors can be generated and checked independently of memory (AES-256-XTS, AES-GCM, HKDF, PBKDF2 are all available there).

### B. Crypto erase and the commands that ask for it

| Command | Today | With A |
|---|---|---|
| Format NVM SES 2 | treated as SES 1 | Rotate the namespace key (new random MEK, old one overwritten), then deallocate.  FNA bit 2 (crypto erase applies to the whole subsystem when 0) and CRYPTO ERASE SUPPORTED in `FNA` bit 2 need correct values |
| Sanitize Crypto Erase (SANACT 4) | not advertised | rotate **all** keys, then deallocate everything; `SANICAP` bit 0 (Crypto Erase) set; the sanitize progress / log machinery already exists for Block Erase |
| Sanitize Overwrite (SANACT 3) | not advertised | independent of encryption: writes a pattern (OWPASS passes, invert) over every page.  Larger because the FTL abstraction hides physical pages: it would overwrite via the NAND directly, bypassing the FTL.  Separate decision |
| Opal GenKey / Revert / RevertSP | trim | rotate that range's key; trim is no longer needed for secrecy, keep it so reads return zeros like the existing tests expect.  **Decision**: spec-faithful behaviour after a crypto erase is that old data reads as *garbage*, not zeros; deallocating as well gives zeros, which is friendlier to tests |
| Namespace Management delete | deallocate | also destroy that namespace's key |
| `sanitize` shell command / `inject` | block erase only | `sanitize start confirm crypto` |

### C. Opal key management (what Opal adds on top of A)

Today the credential model (C_PIN, authorities) exists but no key material does.  Needed: the `K_AES_256` table rows per locking range (UID `0x0000080600000001`-style, from memory),
`GenKey` generating into them, `ActiveKeys` in the Locking table, and key *wrapping under a key derived from the Admin / User credential* so that a range is unreadable until the
authority authenticates (that is what makes Opal's lock a cryptographic one and not just a flag).  This is a medium step after A, and it depends on a PBKDF (PBKDF2-HMAC-SHA-256 is
small and reuses `hmac_sha256`).  **Not required for A or B.**

### D. NVMe/TCP and RDMA: transport security

| Piece | What it takes | Verdict |
|---|---|---|
| **DH-HMAC-CHAP** (in-band authentication, Authentication Send / Receive over fabrics) | HMAC (have), SHA-256 (have), optionally FFDHE groups (big-number modular exponentiation: ~300 lines, slow in an emulator but only at connect) or just the *null* DH group; challenge / response messages carried in `AUTH_*` capsules; failure status codes `AUTH_REQUIRED` 0x91 and the Connect error mapping | **Feasible without external crates**; the null-DH variant is small.  Test against a hand-written host initiator (stand-in) only |
| **TLS 1.3 PSK** (NVMe/TCP TLS) | a full TLS 1.3 record layer and handshake: AES-GCM, HKDF, SHA-256/384, PSK key schedule, X25519 only if not PSK-only | Large (~1500+ lines hand-written, plus AES-GCM).  PSK-only, single cipher suite (TLS_AES_128_GCM_SHA256), is the smallest honest subset.  Without rustls (not installable) this is a project of its own and **testing is only against my own initiator, so it proves self-consistency, not interoperability** |
| **RDMA** | InfiniBand / RoCE security is IPsec / fabric level, below this emulator's CM | Out of scope |
| **Secure channel for the host-side initiator** | the `host`-gated initiator code needs the matching side | follows from D |

### E. Firmware and persistence protection

* **NOR image confidentiality**: encrypt firmware slots and persisted state in NOR under a UDS-derived key (AES-GCM or XTS).  Needs A's cipher.  The firmware signature path (LMS, secure boot) already provides *authenticity*; this adds secrecy.
* **Authenticated persistence**: replace CRC-32 with an HMAC-SHA-256 tag (truncated) on NOR records, keyed by a UDS-derived key.  This is cheap with what exists and closes "someone rewrites the L2P journal" in the model.  Cost: 32-byte records tag; record format version bump; migration of existing images (the NOR format is tested; the version number already exists).
* **MCTP / SPDM**: SPDM 1.1+ session setup for MI over MCTP (measurements, certificates, key exchange).  Large; certificates and ECDSA / ECDH need asymmetric crypto the crate does not have (LMS is signature-only, hash-based).  **Not recommended** without crates.

## 3. Recommended order

1. **A + B together** (engine, per-namespace keys, wrapped key store, Format SES 2, Sanitize Crypto Erase, namespace delete, GC-copies-ciphertext proof).  Needs AES-256 and XTS written by hand, plus an HMAC_DRBG.
2. **E (authenticated NOR records)**: small, and builds on `rot.rs`.
3. **C (Opal per-range keys and credential wrapping)**: makes Opal's lock cryptographic.
4. **D (DH-HMAC-CHAP, null DH group)**: connect-time authentication.
5. **TLS 1.3 PSK and SPDM**: only if a crate becomes installable, otherwise deferred.

## 4. Risks and honesty notes

* **Hand-written crypto is for emulation, not for protecting anything.**  No constant-time guarantee is testable, there is no side-channel work, and the RNG is not a hardware TRNG.  Every doc and the shell `config` output should say "emulated encryption".
* **Test vectors are the main correctness risk.**  I cannot check AES / XTS / HKDF vectors against the standards here; the reliable check is a second implementation, and `openssl` and Python `cryptography` are installed here, so vectors will come from them rather than from memory.  `rot.rs` already says its SHA-256 / LMS vectors were checked; the same discipline applies.
* **Spec details** (FNA bit positions, SANACT code values, the DLFEAT read behaviour after crypto erase, Opal K_AES UIDs, Authentication Send / Receive opcodes 0x85 / 0x86 and the AUTH status codes) are from memory; the libnvme constant dump used for `SPEC_CHECK.md` was checked for part of this: **confirmed** SANACT Block Erase 2, Overwrite 3, Crypto Erase 4, Format SES 2 = Crypto Erase, FNA bit 2 = crypto erase supported (bit 0 format-all, bit 1 secure-erase-all, bit 3 NSID FFFFFFFFh).  Not yet checked: SANICAP bit positions, the auth opcodes and status codes; the TCG items cannot be checked that way.
* **Performance**: XTS on 4 KiB pages in software inside the emulator is slow per page; benchmarks (`demo`) would be dominated by it unless the engine is a *timing model with a fast implementation* (AES-NI is not usable in `no_std` portable code).  Option: engine feature `crypto` (default on) with a `crypto-model` mode that models time but stores plaintext, so large benchmark runs stay quick.
* **Feature gating**: follow the existing pattern: Cargo feature `crypto` (A, B, E), with `opal` using it when both are on; `tcp` auth under `nvmeauth`; absent means today's behaviour exactly.

## 5. Decisions needed before any code

1. Scope of first step: A + B only, or A + B + E?
2. Key granularity: per namespace plus per Opal range (recommended), or one drive key?
3. After a crypto erase, should reads return zeros (current Opal tests, friendlier) or ciphertext-decrypted-with-wrong-key garbage (spec-faithful, harder to assert on)?  Or zeros by default with a config switch?
4. Real XTS on every page, or a timing-only model by default with real crypto behind a flag (benchmarks vs. fidelity)?
5. PI bytes: in the clear (recommended) or inside the encrypted data unit?
6. Is hand-written AES acceptable given it is emulator-only, or wait for a network change to use RustCrypto (`aes`, `xts-mode`, `sha2`, `hkdf`) behind the same engine trait?
