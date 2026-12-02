# OTP fuses and root of trust (cargo features `otp`, `rot`; `rot` needs `otp`; default on)

Sources: `src/hw/otp.rs`, `src/hw/rot.rs`, vendor opcodes in `src/cmdset/vendor/real.rs`; tests `tests/otp_tests.rs`, `tests/rot_tests.rs`.
Geometry, lifecycle names and vendor opcodes are **my own**; the LMS code is written from memory of RFC 8554 and is checked against RFC 8554 Appendix F test case 2 (see below); the other test cases could not be fetched.

## OTP (`otp`)
64 words x 32 bits. Fuses only go 0 -> 1. Survives reset, power cycle, Format and Sanitize. Map: lifecycle (thermometer), configuration (secure boot, debug lock,
rollback protection, key revocation), region locks, two ROTPK hashes, device UID, UDS (never readable), unary security version, OEM data.
Lifecycle Blank -> Manufacturing -> Provisioned (needs UID + UDS) -> Secured (needs ROTPK 0; identity and keys frozen) -> Rma (terminal).
Programming takes `OTP_BLOW_NS` per word. Vendor admin: C9h program (in), CAh read (out), CCh lifecycle (none).

## Root of trust (`rot`)
- Signed images: payload + `"SSDSIG01"` | SVN | LMS public key (56 B) | LMS/LM-OTS signature (SHA-256, H = 5, w = 8). The key is trusted only if its hash matches an unrevoked ROTPK fuse.
- Secure boot (fuse): Firmware Commit rejects unsigned / untrusted / old-SVN images (Firmware Image Invalid, download area cleared). `rot_boot` (run by every `power_cycle`) verifies the slot about to run, falls back to other slots, then to the factory image (golden). If nothing verifies, CC.EN = 1 yields CSTS.CFS and the controller never becomes ready.
- Anti-rollback (fuse): a good boot with a higher SVN blows the SVN fuses up to it.
- Measured boot and attestation: SHA-256 of the running image; DICE-style `CDI = HMAC(UDS, "CDI" | fw hash | lifecycle | rotpk hash)`, alias key `HMAC(CDI, "ALIAS")`. `rot_attest(nonce)` returns a 160-byte MACed report (vendor admin CBh); `verify_attestation` recomputes it with the UDS. A MAC rather than a signature - no private key on the device.
- Debug lock fuse: the shell accepts only `help`. Vendor admin CEh returns RoT status.

## Making and checking signed images (`ssd-sign`, host tool)
`cargo run --features rot,std --bin ssd-sign -- <cmd>`: `keygen KEYFILE` (random seed, mode 0600, never overwrites), `pubkey KEYFILE` (public key, its SHA-256 and the 8 OTP words for
`W_ROTPK0` / `W_ROTPK1`), `sign KEYFILE IN OUT --svn N --rev REV [--requires-reset] [--image]`, `verify IMAGE [--rotpk-hash H] [--min-svn N]`; JSON output.  LMS is stateful: the key
file holds the number of one-time keys spent (32 per key) and `sign` records the spent key before it writes the output.  A key file that is copied or restored from a backup can
sign twice with the same one-time key, which breaks the key; the tool cannot detect it.  Keep the seed secret.
`sign` also keeps `KEYFILE.ledger` (one line per signature, synced before the key file is updated) and takes `KEYFILE.lock` while it runs.  The spent count is the larger of the key
file's and the ledger's, so a key file restored from a backup or left behind by a crash cannot make it reuse a one-time key while the ledger is kept beside it; the lock keeps two signers
off one key.  A lock left by a crash is removed by hand.  Copying the key to another machine still defeats all of this.
**Factory slot.** With the secure boot fuse the slot that holds the factory image is read-only for Firmware Commit (Invalid Firmware Slot; the controller's own choice skips it): it is the golden
image the boot ROM falls back to and has no copy.  A device whose factory image was replaced before the fuse was blown has no golden image.
**Anti-rollback range.** The unary SVN is two fuse words: about 64 distinct minimum versions over the life of the part.
**LMS check:** `lms_matches_the_rfc_8554_test_case_2` rebuilds the H5 / W8 key of RFC 8554 Appendix F test case 2 from its seed and identifier (the public key must come out identical), signs the RFC's message with q = 4, and compares the SHA-256 of the signature with the published value (taken from Botan's `pubkey/lms.vec`; the RFC itself and its signature hex could not be fetched, and an independent Python implementation of the RFC gives the same hash); it then verifies, and flips bytes of message, signature and key.  The signer's randomizer C is the RFC's Appendix A derivation, so the signature is the RFC's byte for byte.  **Not verified:** the RFC's test case 1 (two-level HSS) and the other parameter sets, which this firmware does not implement (only H5 / W8); the public key and signature hex of the RFC were not read from the RFC itself.
Boot partition images (`bootpart`) need the same signature once the secure boot fuse is blown; they are not measured or rolled back.
The NOR image keeps the signature trailer, so a restart from files (`file-media`) still has what secure boot verifies.

Not implemented: SPDM, Caliptra, real DICE certificates, key ceremony tooling.
