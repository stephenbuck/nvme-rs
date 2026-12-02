//! `ssd-sign`: make and check signed firmware images (host tool, feature `rot`).
//!
//! ```text
//! ssd-sign keygen KEYFILE [--seed HEX64]        new LMS key (32 one-time keys); refuses to overwrite
//! ssd-sign pubkey KEYFILE                       the public key, its SHA-256 (what the ROTPK fuses hold) and the OTP words to program
//! ssd-sign sign   KEYFILE IN OUT --svn N [--rev REV] [--requires-reset] [--image]
//!                                               IN is a payload (or, with --image, a firmware image of `fwupdate.rs`); OUT is image + signature
//! ssd-sign verify IMAGE [--rotpk-hash HEX64] [--min-svn N]
//! ```
//!
//! LMS is a *stateful* hash-based scheme: every signature spends one of 32 one-time keys, and signing twice with the same one breaks the key.  The key
//! file therefore holds the seed, the key id and the number of keys spent; `sign` writes the new count to the file (and syncs it) **before** it writes the
//! output, so a crash loses a key rather than reusing it.  `KEYFILE.ledger` lists every signature (appended and synced even before that) and the number of
//! spent keys is the larger of the two counts: a key file restored from a backup, or left behind by a crash, cannot make the tool reuse a key while the
//! ledger is kept beside it.  `KEYFILE.lock` keeps two signers off one key.  Still: do not copy the key file to sign from two places (each copy has its own
//! ledger), and keep the ledger with the key.  The seed is the private key: the file is created with mode 0600.  Output is JSON on stdout; errors are `{"error": ...}` with exit status 1.
//!
//! The signature covers the image and the SVN (`src/hw/rot.rs`); the scheme is written from memory of RFC 8554 and matches RFC 8554 Appendix F test case 2 (`tests/rot_tests.rs`, docs/OTP_ROT.md); the other vectors were not available.

use ssd_dma_fw_embassy::fwupdate::{build_fw_image, parse_fw_image};
use ssd_dma_fw_embassy::rot::lms::LmsKey;
use ssd_dma_fw_embassy::rot::{lms_verify, sha256, LMS_PUBKEY_LEN, LMS_SIG_LEN, TRAILER_LEN};
use std::io::{Read, Write};

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

fn unhex(s: &str) -> Result<Vec<u8>, String> {
    if s.len() % 2 != 0 {
        return Err("odd number of hex digits".into());
    }
    (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).map_err(|_| "not hex".to_string())).collect()
}

fn fail(e: impl std::fmt::Display) -> ! {
    println!("{{\n  \"error\": {:?}\n}}", e.to_string());
    std::process::exit(1)
}

struct KeyFile {
    seed: [u8; 32],
    id: [u8; 16],
    used: u32,
}

impl KeyFile {
    fn read(path: &str) -> Result<KeyFile, String> {
        let t = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
        let mut m = std::collections::HashMap::new();
        for l in t.lines() {
            if let Some((k, v)) = l.split_once('=') {
                m.insert(k.trim().to_string(), v.trim().to_string());
            }
        }
        let g = |k: &str| m.get(k).cloned().ok_or(format!("{path}: no `{k}`"));
        if g("format")? != "ssd-lms-key-1" {
            return Err(format!("{path}: not a key file of this tool"));
        }
        let seed: [u8; 32] = unhex(&g("seed")?)?.try_into().map_err(|_| "seed is not 32 bytes".to_string())?;
        let id: [u8; 16] = unhex(&g("id")?)?.try_into().map_err(|_| "id is not 16 bytes".to_string())?;
        let used = g("used")?.parse().map_err(|_| "used is not a number".to_string())?;
        Ok(KeyFile { seed, id, used })
    }

    /// Replace the file atomically (write a temporary file, sync it, rename).
    fn write(&self, path: &str, create_new: bool) -> Result<(), String> {
        let text = format!("format=ssd-lms-key-1\nseed={}\nid={}\nused={}\n", hex(&self.seed), hex(&self.id), self.used);
        let tmp = format!("{path}.tmp");
        let mut o = std::fs::OpenOptions::new();
        o.write(true).create(true).truncate(true);
        #[cfg(unix)]
        std::os::unix::fs::OpenOptionsExt::mode(&mut o, 0o600);
        if create_new && std::path::Path::new(path).exists() {
            return Err(format!("{path} exists: a key is never overwritten"));
        }
        let mut f = o.open(&tmp).map_err(|e| format!("{tmp}: {e}"))?;
        f.write_all(text.as_bytes()).and_then(|_| f.sync_all()).map_err(|e| format!("{tmp}: {e}"))?;
        std::fs::rename(&tmp, path).map_err(|e| format!("{path}: {e}"))
    }

    fn key(&self) -> LmsKey {
        LmsKey::new(self.seed, self.id).with_used(self.used)
    }
}

/// `KEYFILE.ledger`: one line per signature (`index svn image-sha256`), appended and synced **before** the key file's count is updated.  The number of
/// spent keys is the larger of the two counts, so a key file restored from an older backup (or one that a crash left behind the ledger) cannot make the tool
/// reuse a one-time key as long as the ledger is kept next to it.
fn ledger_count(path: &str) -> u32 {
    std::fs::read_to_string(format!("{path}.ledger")).map(|t| t.lines().filter(|l| !l.trim().is_empty()).count() as u32).unwrap_or(0)
}

fn ledger_append(path: &str, line: &str) -> Result<(), String> {
    let lp = format!("{path}.ledger");
    let mut o = std::fs::OpenOptions::new();
    o.append(true).create(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut o, 0o600);
    let mut f = o.open(&lp).map_err(|e| format!("{lp}: {e}"))?;
    f.write_all(format!("{line}\n").as_bytes()).and_then(|_| f.sync_all()).map_err(|e| format!("{lp}: {e}"))
}

/// Only one signer at a time: `KEYFILE.lock` is created exclusively and removed when the guard is dropped.  A lock left by a crash has to be removed by hand
/// (after checking that no signing is running), which is the point: two signers on one key would reuse a one-time key.
struct Lock(String);

impl Lock {
    fn take(path: &str) -> Result<Lock, String> {
        let lp = format!("{path}.lock");
        match std::fs::OpenOptions::new().write(true).create_new(true).open(&lp) {
            Ok(mut f) => {
                let _ = writeln!(f, "{}", std::process::id());
                Ok(Lock(lp))
            }
            Err(e) => Err(format!("{lp}: {e} (another signing is running, or a crash left the lock: remove it only if none is)")),
        }
    }
}

impl Drop for Lock {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

fn usage() -> ! {
    eprintln!(
        "usage: ssd-sign keygen KEYFILE [--seed HEX64]\n       ssd-sign pubkey KEYFILE\n       ssd-sign sign KEYFILE IN OUT --svn N [--rev REV] [--requires-reset] [--image]\n       ssd-sign verify IMAGE [--rotpk-hash HEX64] [--min-svn N]"
    );
    std::process::exit(2)
}

fn otp_words(h: &[u8; 32]) -> String {
    h.chunks(4).map(|c| format!("\"0x{:08x}\"", u32::from_le_bytes(c.try_into().unwrap()))).collect::<Vec<_>>().join(", ")
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let opt = |name: &str| a.iter().position(|x| x == name).map(|i| a.get(i + 1).cloned().unwrap_or_else(|| usage()));
    let flag = |name: &str| a.iter().any(|x| x == name);
    let pos: Vec<&String> = {
        let mut v = Vec::new();
        let mut skip = false;
        for x in a.iter().skip(1) {
            if skip {
                skip = false;
            } else if matches!(x.as_str(), "--seed" | "--svn" | "--rev" | "--rotpk-hash" | "--min-svn") {
                skip = true;
            } else if !x.starts_with("--") {
                v.push(x);
            }
        }
        v
    };
    match a.first().map(|s| s.as_str()) {
        Some("keygen") => {
            let path = pos.first().unwrap_or_else(|| usage());
            let mut seed = [0u8; 32];
            match opt("--seed") {
                Some(s) => seed = unhex(&s).ok().and_then(|v| v.try_into().ok()).unwrap_or_else(|| fail("--seed needs 64 hex digits")),
                None => {
                    let mut id = [0u8; 16];
                    std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(&mut seed).and_then(|_| f.read_exact(&mut id))).unwrap_or_else(|e| fail(format!("no random source ({e}): give --seed")));
                    let k = KeyFile { seed, id, used: 0 };
                    k.write(path, true).unwrap_or_else(|e| fail(e));
                    println!("{{\n  \"key_file\": {path:?},\n  \"signatures\": 32\n}}");
                    return;
                }
            }
            // a given seed: the id is derived from it, so the same seed is the same key
            let id: [u8; 16] = sha256(&[&seed[..], b"id"].concat())[..16].try_into().unwrap();
            KeyFile { seed, id, used: 0 }.write(path, true).unwrap_or_else(|e| fail(e));
            println!("{{\n  \"key_file\": {path:?},\n  \"signatures\": 32\n}}");
        }
        Some("pubkey") => {
            let kp = pos.first().unwrap_or_else(|| usage());
            let mut kf = KeyFile::read(kp).unwrap_or_else(|e| fail(e));
            kf.used = kf.used.max(ledger_count(kp));
            let k = kf.key();
            let p = k.public_key();
            let h = sha256(&p);
            println!(
                "{{\n  \"public_key\": \"{}\",\n  \"rotpk_hash\": \"{}\",\n  \"otp_words\": [{}],\n  \"otp_note\": \"program these 8 words, in order, at W_ROTPK0 (word 4) or W_ROTPK1 (word 12)\",\n  \"signatures_left\": {}\n}}",
                hex(&p),
                hex(&h),
                otp_words(&h),
                k.remaining()
            );
        }
        Some("sign") => {
            let (kp, inp, out) = match (pos.first(), pos.get(1), pos.get(2)) {
                (Some(k), Some(i), Some(o)) => (k.as_str(), i.as_str(), o.as_str()),
                _ => usage(),
            };
            let svn: u32 = opt("--svn").and_then(|s| s.parse().ok()).unwrap_or_else(|| fail("--svn N is required"));
            let data = std::fs::read(inp).unwrap_or_else(|e| fail(format!("{inp}: {e}")));
            let image = if flag("--image") {
                parse_fw_image(&data).unwrap_or_else(|| fail(format!("{inp} is not a firmware image")));
                data
            } else {
                let rev = opt("--rev").unwrap_or_else(|| fail("--rev REV (at most 8 characters) is required for a payload"));
                if rev.len() > 8 || rev.is_empty() {
                    fail("a revision is 1 to 8 characters");
                }
                build_fw_image(&rev, flag("--requires-reset") as u32, &data)
            };
            let _lock = Lock::take(kp).unwrap_or_else(|e| fail(e));
            let mut kf = KeyFile::read(kp).unwrap_or_else(|e| fail(e));
            let from_ledger = ledger_count(kp);
            let behind = from_ledger > kf.used;
            kf.used = kf.used.max(from_ledger); // the ledger knows of signatures the key file does not (restored backup, crash)
            let mut key = kf.key();
            let index = key.used();
            if key.remaining() == 0 {
                fail("the key is used up: make a new one and program it into the other ROTPK fuse");
            }
            let signed = key.sign_image(&image, svn).unwrap_or_else(|| fail("signing failed"));
            ledger_append(kp, &format!("{index} {svn} {}", hex(&sha256(&image)))).unwrap_or_else(|e| fail(e)); // first the ledger,
            kf.used = key.used();
            kf.write(kp, false).unwrap_or_else(|e| fail(e)); // the spent key is recorded before the signature leaves this program
            let mut f = std::fs::File::create(out).unwrap_or_else(|e| fail(format!("{out}: {e}")));
            f.write_all(&signed).and_then(|_| f.sync_all()).unwrap_or_else(|e| fail(format!("{out}: {e}")));
            println!(
                "{{\n  \"output\": {out:?},\n  \"bytes\": {},\n  \"image_sha256\": \"{}\",\n  \"svn\": {svn},\n  \"one_time_key_index\": {index},\n  \"key_file_was_behind_the_ledger\": {behind},\n  \"signatures_left\": {}\n}}",
                signed.len(),
                hex(&sha256(&image)),
                key.remaining()
            );
        }
        Some("verify") => {
            let path = pos.first().unwrap_or_else(|| usage());
            let b = std::fs::read(path).unwrap_or_else(|e| fail(format!("{path}: {e}")));
            let info = parse_fw_image(&b).unwrap_or_else(|| fail("not a firmware image"));
            let size = info.size as usize;
            let t = &b[size..];
            if t.len() != TRAILER_LEN || &t[..8] != b"SSDSIG01" {
                fail("no signature trailer of this format after the image");
            }
            let svn = u32::from_le_bytes(t[8..12].try_into().unwrap());
            let pk = &t[12..12 + LMS_PUBKEY_LEN];
            let sig = &t[12 + LMS_PUBKEY_LEN..];
            debug_assert_eq!(sig.len(), LMS_SIG_LEN);
            let mut m = b[..size].to_vec();
            m.extend_from_slice(&svn.to_le_bytes());
            let sig_ok = lms_verify(pk, &m, sig);
            let kh = sha256(pk);
            let trusted = opt("--rotpk-hash").map(|h| unhex(&h).map(|v| v == kh).unwrap_or(false));
            let svn_ok = opt("--min-svn").and_then(|s| s.parse::<u32>().ok()).map(|m| svn >= m);
            let j = |o: Option<bool>| o.map_or("null".to_string(), |b| b.to_string());
            println!(
                "{{\n  \"revision\": {:?},\n  \"svn\": {svn},\n  \"signature_valid\": {sig_ok},\n  \"rotpk_hash\": \"{}\",\n  \"key_trusted\": {},\n  \"svn_ok\": {}\n}}",
                String::from_utf8_lossy(&b[8..16]).trim_end_matches(['\0', ' ']),
                hex(&kh),
                j(trusted),
                j(svn_ok)
            );
            if !sig_ok || trusted == Some(false) || svn_ok == Some(false) {
                std::process::exit(1);
            }
        }
        _ => usage(),
    }
}
