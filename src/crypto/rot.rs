//! Root of trust (feature `rot`, needs `otp`): secure boot, anti-rollback, measured boot and attestation.
//!
//! The root of trust is the fuse array ([`crate::otp`]) plus this code, which stands for the boot ROM.
//!
//! ## Signed images
//! A firmware image (see [`crate::fwupdate`]) may carry a signature trailer after its payload:
//! `"SSDSIG01"` | SVN u32 | LMS public key (56 bytes) | LMS signature ([`LMS_SIG_LEN`] bytes).  The signature
//! covers the image bytes followed by the SVN.  The scheme is LMS with LM-OTS (hash based, SHA-256, H = 5, w = 8)
//! as in RFC 8554 / NIST SP 800-208, which is what ROMs verify; it is written from memory of the RFC and reproduces
//! RFC 8554 Appendix F test case 2 byte for byte (`tests/rot_tests.rs`); the other test cases were not available.  A signing key signs 32 images at most ([`lms::LmsKey`]).  The public key
//! travels with the image and is trusted only if its SHA-256 matches an unrevoked ROTPK hash fuse.
//!
//! ## Secure boot (fuse `CFG_SECURE_BOOT`)
//! * **Firmware Commit** refuses (Firmware Image Invalid) an image without a valid signature, with a key that is
//!   not trusted, or whose SVN is below the fused minimum.  Whatever is committed is also kept, signature and all,
//!   in the root of trust's own store (modelled as secure flash that survives power cycles).
//! * **Boot** ([`Ssd::rot_boot`], run by every [`Ssd::power_cycle`]) verifies the image of the slot that is about
//!   to run.  If it fails the other slots are tried in order; the factory image (slot content of size 0, which has
//!   no copy anywhere) is the golden image and counts as trusted.  If nothing verifies the boot fails: the
//!   controller never becomes ready (CC.EN = 1 sets CSTS.CFS).
//! * **Anti-rollback** (fuse `CFG_ROLLBACK`): a successful boot of an image with a higher SVN blows the SVN fuses
//!   up to it.
//! * Without the secure boot fuse images are measured but not verified.
//!
//! ## Measurement and attestation
//! The boot measures the running image (SHA-256 of its bytes; for the factory image, of its revision string).
//! From the UDS fuses a DICE style chain is derived: `CDI = HMAC(UDS, "CDI" | fw hash | lifecycle | rotpk hash)`,
//! `alias key = HMAC(CDI, "ALIAS")`.  [`Ssd::rot_attest`] returns a 160 byte report over a caller nonce, MACed with
//! the alias key; whoever knows the UDS (the manufacturer) recomputes the key with [`verify_attestation`].  A MAC
//! instead of a signature keeps the device free of a private key it would have to protect and use up.
//!
//! ## Debug lock
//! With `CFG_DEBUG_LOCK` blown the shell accepts only `help`.
//!
//! The vendor opcodes are mine; layouts are not from any standard (SPDM / DICE / Caliptra are not implemented).

use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::fwupdate::parse_fw_image;
use crate::otp::*;
use crate::system::Ssd;
use crate::util::bytes::get_array;

pub use crate::crypto::sha256::{hmac_sha256, sha256, Sha256};

// ---- LMS / LM-OTS (SHA-256, h = 5, w = 8) --------------------------------------------------------------

pub const LMS_H: usize = 5;
pub const LMS_TYPE: u32 = 5; // LMS_SHA256_M32_H5
pub const LMOTS_TYPE: u32 = 4; // LMOTS_SHA256_N32_W8
const P: usize = 34;
const D_PBLC: u16 = 0x8080;
const D_MESG: u16 = 0x8181;
const D_LEAF: u16 = 0x8282;
const D_INTR: u16 = 0x8383;
pub const LMS_PUBKEY_LEN: usize = 56;
pub const LMOTS_SIG_LEN: usize = 4 + 32 + P * 32;
pub const LMS_SIG_LEN: usize = 4 + LMOTS_SIG_LEN + 4 + LMS_H * 32;

fn hash_parts(parts: &[&[u8]]) -> [u8; 32] {
    let mut h = Sha256::new();
    for p in parts {
        h.update(p);
    }
    h.finalize()
}

/// The 34 base-256 digits of `Q || checksum`.
fn coefs(q: &[u8; 32]) -> [u8; P] {
    let mut c = [0u8; P];
    c[..32].copy_from_slice(q);
    let ck: u32 = q.iter().map(|&b| 255 - u32::from(b)).sum();
    c[32] = (ck >> 8) as u8;
    c[33] = ck as u8;
    c
}

fn chain(id: &[u8; 16], q: u32, i: usize, from: usize, to: usize, start: [u8; 32]) -> [u8; 32] {
    let mut t = start;
    for j in from..to {
        t = hash_parts(&[id, &q.to_be_bytes(), &(i as u16).to_be_bytes(), &[j as u8], &t]);
    }
    t
}


/// Verify an LMS signature over `msg` with the 56 byte public key.
#[must_use]
pub fn lms_verify(pubkey: &[u8], msg: &[u8], sig: &[u8]) -> bool {
    lms_verify_parts(pubkey, &[msg], sig)
}

/// [`lms_verify`] over the concatenation of `msg` (so a caller need not build the joined message).
fn lms_verify_parts(pubkey: &[u8], msg: &[&[u8]], sig: &[u8]) -> bool {
    if pubkey.len() != LMS_PUBKEY_LEN || sig.len() != LMS_SIG_LEN {
        return false;
    }
    let be = |b: &[u8]| u32::from_be_bytes(get_array(b, 0));
    if be(&pubkey[0..]) != LMS_TYPE || be(&pubkey[4..]) != LMOTS_TYPE {
        return false;
    }
    let id: [u8; 16] = get_array(pubkey, 8);
    let root = &pubkey[24..56];
    let q = be(sig);
    if q >= 1 << LMS_H || be(&sig[4..]) != LMOTS_TYPE {
        return false;
    }
    let c = &sig[8..40];
    let y = &sig[40..40 + P * 32];
    if be(&sig[4 + LMOTS_SIG_LEN..]) != LMS_TYPE {
        return false;
    }
    let path = &sig[4 + LMOTS_SIG_LEN + 4..];
    // K candidate from the one-time signature
    let mut qs = Sha256::new();
    for p in [&id[..], &q.to_be_bytes(), &D_MESG.to_be_bytes(), c].into_iter().chain(msg.iter().copied()) {
        qs.update(p);
    }
    let qh = qs.finalize();
    let a = coefs(&qh);
    let mut kh = Sha256::new();
    kh.update(&id);
    kh.update(&q.to_be_bytes());
    kh.update(&D_PBLC.to_be_bytes());
    for (i, &ai) in a.iter().enumerate() {
        let z = chain(&id, q, i, ai as usize, 255, get_array(y, i * 32));
        kh.update(&z);
    }
    let kc = kh.finalize();
    // up the tree
    let mut node = (1u32 << LMS_H) + q;
    let mut tmp = hash_parts(&[&id, &node.to_be_bytes(), &D_LEAF.to_be_bytes(), &kc]);
    for i in 0..LMS_H {
        let sib = &path[i * 32..i * 32 + 32];
        let parent = node >> 1;
        tmp = if node & 1 == 1 {
            hash_parts(&[&id, &parent.to_be_bytes(), &D_INTR.to_be_bytes(), sib, &tmp])
        } else {
            hash_parts(&[&id, &parent.to_be_bytes(), &D_INTR.to_be_bytes(), &tmp, sib])
        };
        node = parent;
    }
    tmp[..] == *root
}

/// Signing side (host tooling: the device never signs).
pub mod lms {
    use super::*;

    pub struct LmsKey {
        seed: [u8; 32],
        id: [u8; 16],
        /// Tree nodes 1 ..= 2^(h+1) - 1 (index 0 unused).
        tree: Vec<[u8; 32]>,
        next: u32,
    }

impl core::fmt::Debug for LmsKey {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("LmsKey").finish_non_exhaustive()
    }
}

    fn x(seed: &[u8; 32], id: &[u8; 16], q: u32, i: usize) -> [u8; 32] {
        hash_parts(&[id, &q.to_be_bytes(), &(i as u16).to_be_bytes(), &[0xFF], seed])
    }

    fn leaf_k(seed: &[u8; 32], id: &[u8; 16], q: u32) -> [u8; 32] {
        let mut kh = Sha256::new();
        kh.update(id);
        kh.update(&q.to_be_bytes());
        kh.update(&D_PBLC.to_be_bytes());
        for i in 0..P {
            kh.update(&chain(id, q, i, 0, 255, x(seed, id, q, i)));
        }
        kh.finalize()
    }

    impl LmsKey {
        /// Derive a key (and its whole tree) from a seed and key identifier.
        #[must_use]
        pub fn new(seed: [u8; 32], id: [u8; 16]) -> Self {
            let n = 1usize << LMS_H;
            let mut tree = vec![[0u8; 32]; 2 * n];
            for q in 0..n {
                let k = leaf_k(&seed, &id, q as u32);
                let r = (n + q) as u32;
                tree[n + q] = hash_parts(&[&id, &r.to_be_bytes(), &D_LEAF.to_be_bytes(), &k]);
            }
            for r in (1..n).rev() {
                tree[r] = hash_parts(&[&id, &(r as u32).to_be_bytes(), &D_INTR.to_be_bytes(), &tree[2 * r], &tree[2 * r + 1]]);
            }
            LmsKey { seed, id, tree, next: 0 }
        }

        #[must_use]
        pub fn public_key(&self) -> [u8; LMS_PUBKEY_LEN] {
            let mut p = [0u8; LMS_PUBKEY_LEN];
            p[0..4].copy_from_slice(&LMS_TYPE.to_be_bytes());
            p[4..8].copy_from_slice(&LMOTS_TYPE.to_be_bytes());
            p[8..24].copy_from_slice(&self.id);
            p[24..56].copy_from_slice(&self.tree[1]);
            p
        }

        /// Resume a key whose first `used` one-time keys have been spent (the signing tool keeps this count in its key file).
        #[must_use]
        pub fn with_used(mut self, used: u32) -> Self {
            self.next = used.min(1 << LMS_H);
            self
        }

        /// One-time keys spent so far.
        #[must_use]
        pub fn used(&self) -> u32 {
            self.next
        }

        /// Signatures left.
        #[must_use]
        pub fn remaining(&self) -> u32 {
            (1 << LMS_H) - self.next
        }

        /// Sign with the next one-time key; `None` when all 32 are used.
        pub fn sign(&mut self, msg: &[u8]) -> Option<Vec<u8>> {
            if self.next >= 1 << LMS_H {
                return None;
            }
            let q = self.next;
            self.next += 1;
            // RFC 8554 Appendix A: C = H(I || u32str(q) || u16str(0xFFFD) || u8str(0xFF) || SEED)
            let c = hash_parts(&[&self.id, &q.to_be_bytes(), &0xFFFDu16.to_be_bytes(), &[0xFF], &self.seed]);
            let qh = hash_parts(&[&self.id, &q.to_be_bytes(), &D_MESG.to_be_bytes(), &c, msg]);
            let a = coefs(&qh);
            let mut s = Vec::with_capacity(LMS_SIG_LEN);
            s.extend_from_slice(&q.to_be_bytes());
            s.extend_from_slice(&LMOTS_TYPE.to_be_bytes());
            s.extend_from_slice(&c);
            for (i, &ai) in a.iter().enumerate() {
                s.extend_from_slice(&chain(&self.id, q, i, 0, ai as usize, x(&self.seed, &self.id, q, i)));
            }
            s.extend_from_slice(&LMS_TYPE.to_be_bytes());
            let mut node = (1usize << LMS_H) + q as usize;
            for _ in 0..LMS_H {
                s.extend_from_slice(&self.tree[node ^ 1]);
                node >>= 1;
            }
            debug_assert_eq!(s.len(), LMS_SIG_LEN);
            Some(s)
        }

        /// Sign a firmware image (the bytes of a [`crate::fwupdate::build_fw_image`]): the image followed by the
        /// signature trailer.
        pub fn sign_image(&mut self, image: &[u8], svn: u32) -> Option<Vec<u8>> {
            let size = parse_fw_image(image)?.size as usize;
            let mut m = image[..size].to_vec();
            m.extend_from_slice(&svn.to_le_bytes());
            let sig = self.sign(&m)?;
            let mut out = image[..size].to_vec();
            out.extend_from_slice(SIG_MAGIC);
            out.extend_from_slice(&svn.to_le_bytes());
            out.extend_from_slice(&self.public_key());
            out.extend_from_slice(&sig);
            Some(out)
        }
    }
}

// ---- signed images -----------------------------------------------------------------------------------------

pub const SIG_MAGIC: &[u8; 8] = b"SSDSIG01";
pub const TRAILER_LEN: usize = 8 + 4 + LMS_PUBKEY_LEN + LMS_SIG_LEN;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum RotError {
    /// Not a firmware image.
    BadImage,
    /// No (complete) signature trailer.
    Unsigned,
    /// The public key hash matches no unrevoked ROTPK fuse.
    UntrustedKey,
    BadSignature,
    /// SVN below the fused minimum.
    Rollback { svn: u32, min: u32 },
    /// The device has no UDS yet (lifecycle below Provisioned).
    NotProvisioned,
    /// No image could be verified at boot.
    BootFailed,
}

impl core::fmt::Display for RotError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            RotError::BadImage => f.write_str("not a firmware image"),
            RotError::Unsigned => f.write_str("firmware image has no signature"),
            RotError::UntrustedKey => f.write_str("signing key matches no unrevoked fused key"),
            RotError::BadSignature => f.write_str("firmware signature does not verify"),
            RotError::Rollback { svn, min } => write!(f, "firmware security version {svn} below the fused minimum {min}"),
            RotError::NotProvisioned => f.write_str("device secret not provisioned"),
            RotError::BootFailed => f.write_str("no firmware image could be verified"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for RotError {}

/// What a verified image is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ImageInfo {
    pub svn: u32,
    /// SHA-256 of the image bytes (header and payload).
    pub digest: [u8; 32],
    /// SHA-256 of the signing public key.
    pub key_hash: [u8; 32],
    /// ROTPK slot that vouched for the key.
    pub slot: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootStatus {
    /// Not run yet.
    Unknown,
    /// Secure boot fuse off: nothing verified, the image is only measured.
    Unsecured,
    /// The slot that was to run verified.
    Verified,
    /// Another slot ran because the intended one failed.
    FellBack,
    /// Nothing verified; the controller cannot be enabled.
    Failed,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootRecord {
    pub status: BootStatus,
    /// Slot (1-based) that runs, 0 if none.
    pub slot: u8,
    pub svn: u32,
    pub fw_hash: [u8; 32],
    pub key_hash: [u8; 32],
    /// The golden factory image runs.
    pub golden: bool,
}

impl BootRecord {
    const fn none() -> Self {
        BootRecord { status: BootStatus::Unknown, slot: 0, svn: 0, fw_hash: [0; 32], key_hash: [0; 32], golden: false }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RotStats {
    pub boots: u64,
    pub verifications: u64,
    pub failures: u64,
    pub commit_rejects: u64,
    pub fallbacks: u64,
    pub svn_burns: u64,
    pub attestations: u64,
}

pub struct RotState {
    images: RefCell<[Option<Vec<u8>>; FW_SLOTS]>,
    boot: Cell<BootRecord>,
    stats: Cell<RotStats>,
}

impl core::fmt::Debug for RotState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RotState").finish_non_exhaustive()
    }
}

pub struct RotPersist {
    images: [Option<Vec<u8>>; FW_SLOTS],
    stats: RotStats,
}

impl core::fmt::Debug for RotPersist {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RotPersist").finish_non_exhaustive()
    }
}

impl RotState {
    #[must_use]
    pub fn new() -> Self {
        RotState { images: RefCell::new(core::array::from_fn(|_| None)), boot: Cell::new(BootRecord::none()), stats: Cell::new(RotStats::default()) }
    }
    pub fn into_persist(self) -> RotPersist {
        RotPersist { images: self.images.into_inner(), stats: self.stats.get() }
    }
    pub fn restore(&self, p: RotPersist) {
        *self.images.borrow_mut() = p.images;
        self.stats.set(p.stats);
    }
    fn bump(&self, f: impl FnOnce(&mut RotStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }
    pub(crate) fn boot_failed(&self) -> bool {
        self.boot.get().status == BootStatus::Failed
    }
}

impl Default for RotState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// Verify a signed image against the fuses: format, signing key, signature, rollback.
    pub fn rot_verify_image(&self, bytes: &[u8]) -> Result<ImageInfo, RotError> {
        let o = &self.nvme.otp;
        let size = parse_fw_image(bytes).ok_or(RotError::BadImage)?.size as usize;
        let t = bytes.get(size..).unwrap_or(&[]);
        if t.len() < TRAILER_LEN || &t[..8] != SIG_MAGIC {
            return Err(RotError::Unsigned);
        }
        let svn = crate::util::bytes::get_u32(t, 8);
        let pubkey = &t[12..12 + LMS_PUBKEY_LEN];
        let sig = &t[12 + LMS_PUBKEY_LEN..TRAILER_LEN];
        let key_hash = sha256(pubkey);
        let cfg = o.config();
        let slot = (0..2u8)
            .find(|&s| cfg & (if s == 0 { CFG_REVOKE0 } else { CFG_REVOKE1 }) == 0 && o.region_nonzero(if s == 0 { W_ROTPK0 } else { W_ROTPK1 }, 8) && o.rotpk_hash(s as usize) == key_hash)
            .ok_or(RotError::UntrustedKey)?;
        if !lms_verify_parts(pubkey, &[&bytes[..size], &svn.to_le_bytes()], sig) {
            return Err(RotError::BadSignature);
        }
        let min = o.min_svn();
        if svn < min {
            return Err(RotError::Rollback { svn, min });
        }
        Ok(ImageInfo { svn, digest: sha256(&bytes[..size]), key_hash, slot })
    }

    /// Is the secure boot fuse blown?  Then the factory image's slot is read-only: it is the golden image the boot ROM falls back to, and it has no copy.
    pub(crate) fn rot_secure(&self) -> bool {
        self.secure_boot()
    }

    fn secure_boot(&self) -> bool {
        self.nvme.otp.config() & CFG_SECURE_BOOT != 0
    }

    /// Firmware Commit hook: with secure boot the image has to verify.  On success the bytes are kept in the
    /// root of trust's store for `slot` (1-based).  `dl` is the download area, `size` the image size without
    /// the trailer.
    pub(crate) fn rot_commit(&self, slot: u8, dl: &[u8], size: usize) -> Result<usize, RotError> {
        let has_trailer = dl.len() >= size + TRAILER_LEN && &dl[size..size + 8] == SIG_MAGIC;
        let end = if has_trailer { size + TRAILER_LEN } else { size };
        if self.secure_boot() {
            if let Err(e) = self.rot_verify_image(&dl[..end]) {
                self.nvme.rot.bump(|s| s.commit_rejects += 1);
                return Err(e);
            }
            self.nvme.rot.bump(|s| s.verifications += 1);
        }
        // reuse the slot's buffer: once a slot has held an image of this size, re-committing does not allocate
        let mut imgs = self.nvme.rot.images.borrow_mut();
        let ent = &mut imgs[slot as usize - 1];
        match ent {
            Some(v) => {
                v.clear();
                v.extend_from_slice(&dl[..end]);
            }
            None => *ent = Some(dl[..end].to_vec()),
        }
        Ok(end)
    }

    /// Mount from the NOR: the image of `slot` (1-based) with its signature trailer, as it was committed.  Without it the root of trust would have
    /// nothing to verify after a restart and every committed slot would fail secure boot.
    pub(crate) fn rot_restore_image(&self, slot: u8, bytes: Vec<u8>) {
        self.nvme.rot.images.borrow_mut()[slot as usize - 1] = Some(bytes);
    }

    /// Boot partition images (`bootpart`): with secure boot the data must be a firmware image in the format of [`crate::fwupdate`] followed by a
    /// signature trailer, verified like any other image.  Without the fuse anything is accepted.
    #[cfg(feature = "bootpart")]
    pub(crate) fn rot_check_opaque(&self, img: &[u8]) -> Result<(), RotError> {
        if !self.secure_boot() {
            return Ok(());
        }
        match self.rot_verify_image(img) {
            Ok(_) => {
                self.nvme.rot.bump(|s| s.verifications += 1);
                Ok(())
            }
            Err(e) => {
                self.nvme.rot.bump(|s| s.commit_rejects += 1);
                Err(e)
            }
        }
    }

    /// Slot content for tests: simulate flash corruption of a stored image.
    pub fn rot_corrupt_slot(&self, slot: u8, at: usize) -> bool {
        match self.nvme.rot.images.borrow_mut().get_mut(slot as usize - 1).and_then(|s| s.as_mut()) {
            Some(b) if at < b.len() => {
                b[at] ^= 1;
                true
            }
            _ => false,
        }
    }

    fn rot_slot_check(&self, slot: u8) -> Result<(BootRecord, bool), RotError> {
        let s = self.nvme.fwu.snapshot().0;
        let img = s[slot as usize - 1].ok_or(RotError::BadImage)?;
        let imgs = self.nvme.rot.images.borrow(); // read in place: the stored image is not cloned
        let stored = imgs[slot as usize - 1].as_deref();
        let mk = |status, svn, fw_hash, key_hash, golden| BootRecord { status, slot, svn, fw_hash, key_hash, golden };
        match stored {
            Some(b) => {
                if self.secure_boot() {
                    self.nvme.rot.bump(|s| s.verifications += 1);
                    let i = self.rot_verify_image(b)?;
                    Ok((mk(BootStatus::Verified, i.svn, i.digest, i.key_hash, false), true))
                } else {
                    let size = parse_fw_image(b).ok_or(RotError::BadImage)?.size as usize;
                    Ok((mk(BootStatus::Unsecured, 0, sha256(&b[..size]), [0; 32], false), false))
                }
            }
            None if img.size == 0 => {
                // the factory image: golden, measured by its revision
                let mut h = Sha256::new();
                h.update(b"factory");
                h.update(&img.rev);
                Ok((mk(if self.secure_boot() { BootStatus::Verified } else { BootStatus::Unsecured }, 0, h.finalize(), [0; 32], true), false))
            }
            None => {
                // committed before the root of trust kept copies (cannot happen here): unverifiable
                if self.secure_boot() {
                    Err(RotError::Unsigned)
                } else {
                    Ok((mk(BootStatus::Unsecured, 0, sha256(&img.rev), [0; 32], false), false))
                }
            }
        }
    }

    /// The boot ROM: verify the slot that is about to run (falling back to the others), measure it, and apply
    /// anti-rollback.  Called by [`Ssd::power_cycle`] after the firmware slots are restored.
    pub fn rot_boot(&self) {
        let rot = &self.nvme.rot;
        rot.bump(|s| s.boots += 1);
        let active = self.nvme.fwu.snapshot().1;
        // the active slot first, then the others in order
        let mut order = [0u8; FW_SLOTS];
        for (o, s) in order.iter_mut().zip(core::iter::once(active).chain((1..=FW_SLOTS as u8).filter(|&s| s != active))) {
            *o = s;
        }
        let mut chosen = None;
        for (n, &slot) in order.iter().enumerate() {
            match self.rot_slot_check(slot) {
                Ok((mut r, _)) => {
                    if n > 0 {
                        r.status = BootStatus::FellBack;
                        rot.bump(|s| s.fallbacks += 1);
                    }
                    chosen = Some(r);
                    break;
                }
                Err(_) => rot.bump(|s| s.failures += 1),
            }
        }
        match chosen {
            Some(r) => {
                if r.slot != active {
                    self.nvme.fwu.set_active(r.slot);
                }
                if self.nvme.otp.config() & CFG_ROLLBACK != 0 && r.status != BootStatus::Unsecured {
                    // raise the fused minimum to this image's SVN
                    while self.nvme.otp.min_svn() < r.svn {
                        let w = if self.nvme.otp.word(W_SVN) != u32::MAX { W_SVN } else { W_SVN + 1 };
                        let cur = self.nvme.otp.word(w);
                        if self.nvme.otp.program(w, cur.wrapping_shl(1) | 1).is_err() {
                            break;
                        }
                        rot.bump(|s| s.svn_burns += 1);
                    }
                }
                rot.boot.set(r);
            }
            None => {
                rot.boot.set(BootRecord { status: BootStatus::Failed, ..BootRecord::none() });
                self.regs_boot_failed();
            }
        }
    }

    /// Result of the last boot.
    pub fn rot_boot_record(&self) -> BootRecord {
        self.nvme.rot.boot.get()
    }

    pub fn rot_stats(&self) -> RotStats {
        self.nvme.rot.stats.get()
    }

    /// Did the root of trust refuse to boot (the controller cannot be enabled)?
    pub(crate) fn rot_boot_failed(&self) -> bool {
        self.nvme.rot.boot_failed()
    }

    /// Attestation report over `nonce` (see the module documentation for the layout).
    pub fn rot_attest(&self, nonce: &[u8; 32]) -> Result<[u8; ATTEST_LEN], RotError> {
        let o = &self.nvme.otp;
        let lc = o.lifecycle();
        if lc < Lifecycle::Provisioned {
            return Err(RotError::NotProvisioned);
        }
        let b = self.nvme.rot.boot.get();
        if b.status == BootStatus::Failed {
            return Err(RotError::BootFailed);
        }
        self.nvme.rot.bump(|s| s.attestations += 1);
        let cfg = o.config();
        let mut r = [0u8; ATTEST_LEN];
        r[0..4].copy_from_slice(b"RTAT");
        r[4..6].copy_from_slice(&1u16.to_le_bytes());
        r[6] = lc.to_u8();
        r[7] = u8::from(cfg & CFG_SECURE_BOOT != 0)
            | u8::from(cfg & CFG_DEBUG_LOCK != 0) << 1
            | u8::from(cfg & CFG_ROLLBACK != 0) << 2
            | u8::from(b.status == BootStatus::FellBack) << 3
            | u8::from(b.golden) << 4;
        r[8..12].copy_from_slice(&b.svn.to_le_bytes());
        r[12..16].copy_from_slice(&o.min_svn().to_le_bytes());
        r[16..32].copy_from_slice(&o.uid());
        r[32..64].copy_from_slice(&b.fw_hash);
        r[64..96].copy_from_slice(&b.key_hash);
        r[96..128].copy_from_slice(nonce);
        let key = alias_key(&o.uds(), &b.fw_hash, lc.to_u8(), &b.key_hash);
        let tag = hmac_sha256(&key, &r[..128]);
        r[128..160].copy_from_slice(&tag);
        Ok(r)
    }
}

pub const ATTEST_LEN: usize = 160;

impl Ssd {
    /// Vendor admin CEh: `0` lifecycle u8 | `1` boot status u8 (0 unknown, 1 unsecured, 2 verified, 3 fell back,
    /// 4 failed) | `2` slot u8 | `3` flags u8 (bit 0 golden) | `4` min SVN u32 | `8` SVN u32 | `12` config word u32 |
    /// `16` firmware hash (32).
    pub fn rot_status_page(&self) -> [u8; 48] {
        let mut p = [0u8; 48];
        self.rot_status_into(&mut p);
        p
    }

    /// [`rot_status_page`](Self::rot_status_page) into `p` (no heap).
    pub fn rot_status_into(&self, p: &mut [u8; 48]) {
        let b = self.nvme.rot.boot.get();
        p[0] = self.nvme.otp.lifecycle().to_u8();
        p[1] = match b.status {
            BootStatus::Unknown => 0,
            BootStatus::Unsecured => 1,
            BootStatus::Verified => 2,
            BootStatus::FellBack => 3,
            BootStatus::Failed => 4,
        };
        p[2] = b.slot;
        p[3] = u8::from(b.golden);
        p[4..8].copy_from_slice(&self.nvme.otp.min_svn().to_le_bytes());
        p[8..12].copy_from_slice(&b.svn.to_le_bytes());
        p[12..16].copy_from_slice(&self.nvme.otp.config().to_le_bytes());
        p[16..48].copy_from_slice(&b.fw_hash);
    }
}

fn alias_key(uds: &[u8; 32], fw_hash: &[u8; 32], lifecycle: u8, key_hash: &[u8; 32]) -> [u8; 32] {
    let mut m = [0u8; 3 + 32 + 1 + 32]; // "CDI" | firmware hash | lifecycle | key hash (no heap)
    m[..3].copy_from_slice(b"CDI");
    m[3..35].copy_from_slice(fw_hash);
    m[35] = lifecycle;
    m[36..].copy_from_slice(key_hash);
    let cdi = hmac_sha256(uds, &m);
    hmac_sha256(&cdi, b"ALIAS")
}

/// Fields of an attestation report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attestation {
    pub lifecycle: Lifecycle,
    pub secure_boot: bool,
    pub debug_locked: bool,
    pub rollback_protection: bool,
    pub fell_back: bool,
    pub golden: bool,
    pub svn: u32,
    pub min_svn: u32,
    pub uid: [u8; 16],
    pub fw_hash: [u8; 32],
    pub key_hash: [u8; 32],
    pub nonce: [u8; 32],
}

/// The verifier (who knows the device's UDS): check the MAC of `report` and decode it.  `None` if it does not verify.
#[must_use]
pub fn verify_attestation(uds: &[u8; 32], report: &[u8]) -> Option<Attestation> {
    if report.len() != ATTEST_LEN || &report[0..4] != b"RTAT" || report[4..6] != 1u16.to_le_bytes() {
        return None;
    }
    let a = |o: usize| -> [u8; 32] { get_array(report, o) };
    let (fw_hash, key_hash) = (a(32), a(64));
    let key = alias_key(uds, &fw_hash, report[6], &key_hash);
    let tag = hmac_sha256(&key, &report[..128]);
    // constant time compare
    let diff = tag.iter().zip(&report[128..160]).fold(0u8, |d, (x, y)| d | (x ^ y));
    if diff != 0 {
        return None;
    }
    let lifecycle = match report[6] {
        0 => Lifecycle::Blank,
        1 => Lifecycle::Manufacturing,
        2 => Lifecycle::Provisioned,
        3 => Lifecycle::Secured,
        4 => Lifecycle::Rma,
        _ => return None,
    };
    let f = report[7];
    Some(Attestation {
        lifecycle,
        secure_boot: f & 1 != 0,
        debug_locked: f & 2 != 0,
        rollback_protection: f & 4 != 0,
        fell_back: f & 8 != 0,
        golden: f & 16 != 0,
        svn: crate::util::bytes::get_u32(report, 8),
        min_svn: crate::util::bytes::get_u32(report, 12),
        uid: get_array(report, 16),
        fw_hash,
        key_hash,
        nonce: a(96),
    })
}
