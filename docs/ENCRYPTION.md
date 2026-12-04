# Encryption: the self-encrypting drive

With feature `encryption` every user data block is stored encrypted under AES-256-XTS, with one media key per Opal locking row (per
namespace without `tcg`), wrapped at rest, sealed under the Opal passwords when a range locks, and replaced by a cryptographic erase.
The cryptography is RustCrypto's (`aes`, `aes-kw`, `sha2`, `hmac`, `pbkdf2`, `chacha20`, `zeroize`, `subtle`).  This is an
emulator: there is no side-channel work, no hardware key isolation, and on a board without a TRNG the entropy is the clock (`crypto`
in the shell says which).

## Features

Every piece is its own Cargo feature; all but `cipher-null` are in `full` (the default).

| Feature | Covers | When off |
|---|---|---|
| `encryption` | the cipher path (`hw/media.rs` `SealedMedia`), the engine (`crypto/engine.rs`), the key store (`crypto/keystore.rs`), the key map and Opal glue (`crypto/sed.rs`), the key record in NOR, PBKDF2 password hashing with a per-drive salt | data is stored as written; Level 0 MediaEncryption is clear; Opal passwords use the old fixed-salt hash |
| `crypto-erase` (implies `encryption`) | Sanitize Crypto Erase (SANACT 4, SANICAP bit 0), Format NVM SES 2 as a real key replacement, FNA bit 2 | SES 2 is handled as SES 1; Sanitize Crypto Erase is Invalid Field |
| `cipher-null` (implies `encryption`) | the null backend instead of AES-256-XTS: keys are kept and counted, data is stored as written | AES-256-XTS |
| `opal-random`, `opal-mbr`, `opal-datastore`, `opal-sum`, `opal-sessions` (each implies `tcg`) | Opal additions, see `docs/OPAL.md` | the method / table / feature is absent |

## Backends are chosen at compile time

| Job | Backend | Where |
|---|---|---|
| media cipher | `CipherBackend` enum: `Soft(SoftXts)` (AES-256-XTS) or, with `cipher-null`, `Null(NullCipher)`.  `CipherBackend::default()` picks one; `each_cipher!` dispatches without a vtable.  A hardware engine is one more variant implementing `CipherEngine` (`load_key`, `clear_key`, `encrypt`, `decrypt` per slot, tweak = media LBA). | `crypto/engine.rs` |
| protocol random | `SecretRng`: ChaCha20, keyed from the operating system (`getrandom`) on `std`, from the board's TRNG once `seed_entropy` is called, else from the clock; the source is the `Entropy` enum | `crypto/rng.rs` |
| simulation random | `SimRng`: ChaCha8 from a `u64` seed, reproducible (workloads, fault injection) | `crypto/rng.rs` |
| key wrap | AES-256 Key Wrap (RFC 3394), 40-byte wrapped keys | `crypto/keystore.rs` |
| hash / MAC / KDF | SHA-256, HMAC-SHA-256, PBKDF2-HMAC-SHA-256 | `crypto/sha256.rs`, `keystore.rs`, `cmdset/tcg/opal.rs` |

The shell command `crypto` prints this table for the running build; `crypto keys` lists the slots and the key map.

## Keys

* **Slots.**  32 slots (`KEY_SLOTS`).  With `tcg` slot *n* is Opal locking row *n* (0 = the global range); without it slot *n* is
  namespace *n*.  Slot 31 (`DRIVE_SLOT`) covers what no range or namespace claims: unallocated blocks, KV and ZNS.
* **Key map.**  A list of extents over media LBAs, Opal ranges first, then NVM namespaces (NSID 1 and the dynamic 6..8); everything
  else uses the drive slot.  When the map changes (a range is redefined, a namespace is created or deleted), `crypt_move` re-encrypts
  every block whose slot changed; a block whose old key is not available (sealed) is deallocated instead.
* **Media key.**  A random 32-byte seed per slot; the XTS key is `HMAC(seed, "nvme-rs media key: data") || HMAC(seed, "...: tweak")`.
* **At rest.**  Seeds are wrapped (AES-KW) under the device KEK, derived from a random device secret.  A slot whose range locks on
  power-on with read or write locking enabled is **sealed**: wrapped instead under the Locking SP key (LSK), and the LSK is wrapped
  per Locking SP authority under that authority's password KEK.  The record lives in NOR (`KEY_KEYS` = 0x0041), in its own log
  (`NOR_KEY_SECTORS` = 2 sectors after the firmware image slots, docs/NOR.md), so it never competes with the error log and the Opal
  record for the main log's one-sector live set:
  `"KS\x02" | root (u8) | device secret (32 bytes, or 40 wrapped) | epoch | (slot, flags, generation, wrapped)* | (authority, wrapped LSK)*`.
  Flags: bit 0 sealed, bit 1 pending (below).  Authorities are numbered Admin1 = 0, User *n* = *n*.
* **Fuse root.**  With feature `otp` and a programmed UDS, the device secret is itself wrapped under
  `HMAC(UDS, "nvme-rs key store root")` (root = 1): the NOR and the flash together are no longer enough, the fuses are needed too, and
  a record moved to another drive does not load.  With no UDS (root = 0) the secret is stored as is.  Programming the UDS rewrites the
  record under the root at the next NOR flush.
* **Passwords.**  `dk = PBKDF2(pin, salt || per-drive random salt, 10 000)`; the stored verifier is `HMAC(dk, "...verifier")` and the
  KEK is `HMAC(dk, "...key-encryption key")`, so the stored record never holds anything that unwraps a key.  Compares are constant
  time (`subtle`).
* **Life cycle.**  Keys are created at first start (and written to NOR before data is encrypted with them).  A power cycle reloads only
  unsealed keys; a sealed range stays unreadable (Access Denied by Opal, and undecryptable underneath) until an authority of the
  Locking SP authenticates, which opens the LSK and brings the sealed keys back.  When the session ends, keys of ranges that are
  read-locked leave RAM.
* **Erase.**  A new key for the slot (generation + 1) and the old one forgotten; the blocks are also deallocated, so a read returns
  zeros.  Erasing a sealed slot while the LSK is closed (Format or Sanitize outside an Opal session) keeps it sealed: the new key is
  wrapped under the device key and marked **pending**, is not loaded at power on, and moves under the LSK at the next authentication.  Triggers: Opal `GenKey`, `Revert` / `RevertSP` (every key, and a new device secret), Format NVM SES 2, Sanitize Crypto
  Erase, namespace delete (without `tcg`).

## The data path

`MediaCell` holds a `SealedMedia`: the media plus the `Crypt` (engine, key store, key map).  Its `read`, `write`, `write_ruh`,
`write_die` and `peek` encrypt or decrypt one 4 KiB data unit per block with the slot's key and tweak = media LBA; a read of an
unmapped block is not decrypted (it reads zeros).  A block whose key is not in RAM fails with `FtlError::Locked`: Access Denied to the
host (and to the KV commands), not a media error.  Garbage collection, wear levelling and the L2P journal work under it on ciphertext,
so moving a block never needs its key (`CipherStats` counts engine work; `encryption_tests` checks GC does none).

## Not done

* **Transport security**: DH-HMAC-CHAP (SHA-256, NULL DH group) exists (`crypto/auth.rs`, `crypto auth` in the shell); TLS for
  NVMe/TCP does not.
* **NOR protection**: records are CRC-32, not authenticated, and not encrypted (the key record holds only wrapped keys).
* **SPDM** over MCTP.

## Tests

`tests/encryption_tests.rs`: ciphertext on the media and plaintext to the host, an AES-256-XTS known-answer vector from an independent
implementation (Python `cryptography`, in `engine.rs`), keys across `power_cycle` and across a restart from the NOR log, a sealed range,
GenKey / Revert / Format SES 2 / Sanitize Crypto Erase, the `crypto` shell command, the Opal additions, the record bound to the fuses,
and (without `tcg`) a key per namespace that namespace delete erases.  `just test-sed` runs them in the three shapes: with Opal, without
it (`sed_bare`), and on the null cipher, plus the `crypto::` unit tests.  `nor_heap_tests` and `identify_heap_tests` check that the
cipher path, a namespace change (key map, re-encryption) and the key record's flush make no heap allocation.
