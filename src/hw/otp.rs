//! One-time-programmable memory (feature `otp`): the controller's fuse array.
//!
//! [`OTP_WORDS`] words of 32 bits.  A fuse can be blown (0 to 1) and never cleared.  The array survives every
//! reset, power cycle, Format and Sanitize (it is not media state), and is only changed through
//! [`Ssd::otp_program`] / [`Ssd::otp_advance_lifecycle`] (the manufacturing interface, also reachable with the
//! vendor admin commands C9h / CAh / CCh).  Programming completes at once.
//!
//! ## Map
//! | words | what | notes |
//! |---|---|---|
//! | 0 | lifecycle | thermometer coded (below); only [`Ssd::otp_advance_lifecycle`] changes it |
//! | 1 | configuration | secure boot, debug lock, rollback protection, key revocation |
//! | 2 | region locks | one bit per region (below); a locked region cannot be programmed any more |
//! | 4-11 | ROTPK hash 0 | SHA-256 of the LMS public key of the firmware signer |
//! | 12-19 | ROTPK hash 1 | second key for rotation |
//! | 20-23 | device UID | 128 bit, readable |
//! | 24-31 | UDS | 256 bit unique device secret: never readable through the interface, only by the RoT |
//! | 32-33 | security version | 64 fuses, the minimum accepted image SVN is the number of blown fuses (unary) |
//! | 34-63 | OEM data | free |
//!
//! ## Lifecycle
//! `Blank` (no bit) -> `Manufacturing` (bit 0) -> `Provisioned` (bit 1, needs UID and UDS) -> `Secured` (bit 2,
//! needs ROTPK 0) -> `Rma` (bit 3, terminal; from any state after Blank).  In `Secured` the identity and the key
//! regions are frozen (as if locked) and only the SVN counter, the key revocation fuses, the OEM region (unless
//! locked) and the move to `Rma` can still be programmed; in `Rma` nothing can.
//!
//! The geometry, the lifecycle names and the vendor opcodes are my own; real fuse maps are SoC specific.

use core::cell::{Cell, RefCell};

use crate::system::Ssd;

pub const OTP_WORDS: usize = 64;

pub const W_LIFECYCLE: usize = 0;
pub const W_CONFIG: usize = 1;
pub const W_LOCKS: usize = 2;
pub const W_ROTPK0: usize = 4;
pub const W_ROTPK1: usize = 12;
pub const W_UID: usize = 20;
pub const W_UDS: usize = 24;
pub const W_SVN: usize = 32;
pub const W_OEM: usize = 34;

pub const LC_MFG: u32 = 1;
pub const LC_PROV: u32 = 2;
pub const LC_SECURED: u32 = 4;
pub const LC_RMA: u32 = 8;

pub const CFG_SECURE_BOOT: u32 = 1;
pub const CFG_DEBUG_LOCK: u32 = 2;
pub const CFG_ROLLBACK: u32 = 4;
/// Revocation of ROTPK slot 0 / 1.
pub const CFG_REVOKE0: u32 = 1 << 8;
pub const CFG_REVOKE1: u32 = 1 << 9;
const CFG_MASK: u32 = CFG_SECURE_BOOT | CFG_DEBUG_LOCK | CFG_ROLLBACK | CFG_REVOKE0 | CFG_REVOKE1;

/// Region lock bits (word 2).
pub const LOCK_CONFIG: u32 = 1;
pub const LOCK_ROTPK0: u32 = 2;
pub const LOCK_ROTPK1: u32 = 4;
pub const LOCK_UID: u32 = 8;
pub const LOCK_UDS: u32 = 16;
pub const LOCK_OEM: u32 = 32;
const LOCK_MASK: u32 = 0x3F;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Lifecycle {
    Blank,
    Manufacturing,
    Provisioned,
    Secured,
    Rma,
}

impl Lifecycle {
    #[must_use]
    pub fn from_word(w: u32) -> Self {
        if w & LC_RMA != 0 {
            Lifecycle::Rma
        } else if w & LC_SECURED != 0 {
            Lifecycle::Secured
        } else if w & LC_PROV != 0 {
            Lifecycle::Provisioned
        } else if w & LC_MFG != 0 {
            Lifecycle::Manufacturing
        } else {
            Lifecycle::Blank
        }
    }
    #[must_use]
    pub fn to_u8(self) -> u8 {
        self as u8
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum OtpError {
    OutOfRange,
    /// The region (or the whole array, in this lifecycle state) cannot be programmed any more.
    Locked,
    /// `otp_program_exact` would have needed to clear a blown fuse.
    WouldClearBit,
    /// The word cannot be written this way (lifecycle word, reserved bits) or the value is not allowed.
    Denied,
    /// The UDS is never readable.
    Secret,
    /// The lifecycle step is not allowed (order or prerequisites).
    BadTransition,
    /// The backing store could not take the change; the fuses are as they were.
    Backing,
}

impl core::fmt::Display for OtpError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            OtpError::OutOfRange => f.write_str("fuse word out of range"),
            OtpError::Locked => f.write_str("fuse region locked"),
            OtpError::WouldClearBit => f.write_str("would clear a blown fuse"),
            OtpError::Denied => f.write_str("fuse word cannot be written this way"),
            OtpError::Secret => f.write_str("the device secret is never readable"),
            OtpError::BadTransition => f.write_str("lifecycle transition not allowed"),
            OtpError::Backing => f.write_str("fuse backing store failed; fuses unchanged"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for OtpError {}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OtpStats {
    pub programs: u64,
    pub bits_blown: u64,
    pub rejected: u64,
}

#[cfg(any(feature = "file-media", feature = "nor-media"))]
impl OtpStats {
    /// The fuse words and the statistics as the backings store them: the words, then `programs`, `bits_blown`, `rejected`, little-endian.
    pub(crate) const STORED_LEN: usize = 4 * OTP_WORDS + 24;

    pub(crate) fn encode(w: &[u32; OTP_WORDS], stats: &OtpStats, out: &mut alloc::vec::Vec<u8>) {
        for x in w {
            out.extend_from_slice(&x.to_le_bytes());
        }
        for v in [stats.programs, stats.bits_blown, stats.rejected] {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }

    /// Read back what [`OtpStats::encode`] wrote (`b` holds at least [`OtpStats::STORED_LEN`] bytes).
    pub(crate) fn decode(b: &[u8]) -> ([u32; OTP_WORDS], OtpStats) {
        let w = core::array::from_fn(|i| crate::util::bytes::get_u32(b, 4 * i));
        let g = |k: usize| crate::util::bytes::get_u64(b, 4 * OTP_WORDS + 8 * k);
        (w, OtpStats { programs: g(0), bits_blown: g(1), rejected: g(2) })
    }
}

#[cfg(any(feature = "file-media", feature = "nor-media"))]
/// Would storing `new` over `old` clear a blown fuse (which a backing must refuse)?
pub(crate) fn clears_a_fuse(old: &[u32; OTP_WORDS], new: &[u32; OTP_WORDS]) -> bool {
    old.iter().zip(new).any(|(o, n)| o & !n != 0)
}

/// Where the fuse array is kept when it must outlive the process (a file on the host: `hw/file_otp.rs`).  The array is written through after every
/// change; a backing that cannot store makes the programming fail (and the fuses stay as they were).
pub trait OtpBacking {
    /// The stored array, or `None` when the backing is new and empty (a blank chip).
    fn load(&mut self) -> Result<Option<([u32; OTP_WORDS], OtpStats)>, BackingError>;
    /// Replace the stored array.  An implementation must refuse to clear a fuse that is blown in what it holds.
    fn store(&mut self, w: &[u32; OTP_WORDS], stats: &OtpStats) -> Result<(), BackingError>;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum BackingError {
    Io,
    /// What is stored does not check out (wrong magic, size or CRC): it is not treated as a blank chip.
    Corrupt,
    /// The store would have cleared a blown fuse.
    WouldClear,
}

impl core::fmt::Display for BackingError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            BackingError::Io => f.write_str("fuse backing store I/O failed"),
            BackingError::Corrupt => f.write_str("fuse backing store corrupt"),
            BackingError::WouldClear => f.write_str("backing store would clear a blown fuse"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for BackingError {}

pub struct OtpState {
    w: RefCell<[u32; OTP_WORDS]>,
    stats: Cell<OtpStats>,
    backing: RefCell<Option<alloc::boxed::Box<dyn OtpBacking>>>,
}

impl core::fmt::Debug for OtpState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("OtpState").finish_non_exhaustive()
    }
}

/// What survives a power cycle: all of it (and the backing, which is attached to the next controller; its contents are read again).
pub struct OtpPersist {
    w: [u32; OTP_WORDS],
    stats: OtpStats,
    backing: Option<alloc::boxed::Box<dyn OtpBacking>>,
}

impl core::fmt::Debug for OtpPersist {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("OtpPersist").finish_non_exhaustive()
    }
}

impl OtpState {
    #[must_use]
    pub fn new() -> Self {
        OtpState { w: RefCell::new([0; OTP_WORDS]), stats: Cell::new(OtpStats::default()), backing: RefCell::new(None) }
    }
    pub fn into_persist(self) -> OtpPersist {
        OtpPersist { w: self.w.into_inner(), stats: self.stats.get(), backing: self.backing.into_inner() }
    }
    pub fn restore(&self, p: OtpPersist) {
        *self.w.borrow_mut() = p.w;
        self.stats.set(p.stats);
        *self.backing.borrow_mut() = p.backing;
        // a backing is the truth: read it again, as a chip reads its fuses at power-up
        if self.backing.borrow().is_some() {
            let _ = self.load_backing();
        }
    }
    /// Attach a backing: its contents replace the array (a new, empty backing is filled with the current array).
    pub fn attach(&self, mut b: alloc::boxed::Box<dyn OtpBacking>) -> Result<(), BackingError> {
        match b.load()? {
            Some((w, st)) => {
                *self.w.borrow_mut() = w;
                self.stats.set(st);
            }
            None => b.store(&self.w.borrow(), &self.stats.get())?,
        }
        *self.backing.borrow_mut() = Some(b);
        Ok(())
    }
    fn load_backing(&self) -> Result<(), BackingError> {
        let mut g = self.backing.borrow_mut();
        if let Some(b) = g.as_mut() {
            if let Some((w, st)) = b.load()? {
                *self.w.borrow_mut() = w;
                self.stats.set(st);
            }
        }
        Ok(())
    }
    /// Write the array through to the backing; on failure put the previous values back.
    fn write_through(&self, old_w: [u32; OTP_WORDS], old_stats: OtpStats) -> Result<(), OtpError> {
        let mut g = self.backing.borrow_mut();
        if let Some(b) = g.as_mut() {
            if b.store(&self.w.borrow(), &self.stats.get()).is_err() {
                *self.w.borrow_mut() = old_w;
                self.stats.set(old_stats);
                return Err(OtpError::Backing);
            }
        }
        Ok(())
    }
    pub(crate) fn word(&self, i: usize) -> u32 {
        self.w.borrow()[i]
    }
    pub(crate) fn lifecycle(&self) -> Lifecycle {
        Lifecycle::from_word(self.word(W_LIFECYCLE))
    }
    pub(crate) fn config(&self) -> u32 {
        self.word(W_CONFIG)
    }
    /// Minimum acceptable image security version: the number of blown SVN fuses.
    pub(crate) fn min_svn(&self) -> u32 {
        self.word(W_SVN).count_ones() + self.word(W_SVN + 1).count_ones()
    }
    #[cfg_attr(not(feature = "rot"), allow(dead_code))]
    pub(crate) fn rotpk_hash(&self, slot: usize) -> [u8; 32] {
        let base = if slot == 0 { W_ROTPK0 } else { W_ROTPK1 };
        let mut h = [0u8; 32];
        for i in 0..8 {
            h[i * 4..i * 4 + 4].copy_from_slice(&self.word(base + i).to_le_bytes());
        }
        h
    }
    #[cfg_attr(not(feature = "rot"), allow(dead_code))]
    pub(crate) fn uid(&self) -> [u8; 16] {
        let mut h = [0u8; 16];
        for i in 0..4 {
            h[i * 4..i * 4 + 4].copy_from_slice(&self.word(W_UID + i).to_le_bytes());
        }
        h
    }
    /// The UDS, for the root of trust only.
    #[cfg_attr(not(feature = "rot"), allow(dead_code))]
    pub(crate) fn uds(&self) -> [u8; 32] {
        let mut h = [0u8; 32];
        for i in 0..8 {
            h[i * 4..i * 4 + 4].copy_from_slice(&self.word(W_UDS + i).to_le_bytes());
        }
        h
    }
    pub(crate) fn region_nonzero(&self, base: usize, n: usize) -> bool {
        (0..n).any(|i| self.word(base + i) != 0)
    }
    pub fn stats(&self) -> OtpStats {
        self.stats.get()
    }

    fn region(i: usize) -> Option<u32> {
        match i {
            W_CONFIG => Some(LOCK_CONFIG),
            4..=11 => Some(LOCK_ROTPK0),
            12..=19 => Some(LOCK_ROTPK1),
            20..=23 => Some(LOCK_UID),
            24..=31 => Some(LOCK_UDS),
            34..=63 => Some(LOCK_OEM),
            _ => None,
        }
    }

    fn reject<T>(&self, e: OtpError) -> Result<T, OtpError> {
        let mut s = self.stats.get();
        s.rejected += 1;
        self.stats.set(s);
        Err(e)
    }

    /// Blow the fuses in `mask` of word `i`.  Returns the new value.
    pub(crate) fn program(&self, i: usize, mask: u32) -> Result<u32, OtpError> {
        if i >= OTP_WORDS {
            return self.reject(OtpError::OutOfRange);
        }
        let lc = self.lifecycle();
        if lc == Lifecycle::Rma || i == W_LIFECYCLE {
            return self.reject(if i == W_LIFECYCLE { OtpError::Denied } else { OtpError::Locked });
        }
        let locks = self.word(W_LOCKS);
        let cur = self.word(i);
        let mut mask = mask;
        match i {
            W_LOCKS => {
                if mask & !LOCK_MASK != 0 {
                    return self.reject(OtpError::Denied);
                }
            }
            3 => return self.reject(OtpError::Denied), // reserved
            W_SVN | 33 => {
                // the counter must stay unary: the blown fuses are the low bits
                let v = cur | mask;
                if v & v.wrapping_add(1) != 0 && v != u32::MAX {
                    return self.reject(OtpError::Denied);
                }
                if i == 33 && self.word(W_SVN) != u32::MAX && mask != 0 {
                    return self.reject(OtpError::Denied);
                }
            }
            _ => {
                let r = Self::region(i).expect("every other word is in a region");
                if locks & r != 0 {
                    return self.reject(OtpError::Locked);
                }
                if lc == Lifecycle::Secured && r != LOCK_OEM && r != LOCK_CONFIG {
                    return self.reject(OtpError::Locked); // identity and keys are frozen
                }
                if i == W_CONFIG {
                    if mask & !CFG_MASK != 0 {
                        return self.reject(OtpError::Denied);
                    }
                    // once secured only the revocation fuses can still be blown
                    if lc == Lifecycle::Secured && mask & !(CFG_REVOKE0 | CFG_REVOKE1) != 0 {
                        return self.reject(OtpError::Locked);
                    }
                    // a key can only be revoked while the other one is usable
                    let v = cur | mask;
                    if v & CFG_REVOKE0 != 0 && v & CFG_REVOKE1 != 0 {
                        return self.reject(OtpError::Denied);
                    }
                }
            }
        }
        mask &= !cur;
        let v = cur | mask;
        let (old_w, old_s) = (*self.w.borrow(), self.stats.get());
        self.w.borrow_mut()[i] = v;
        let mut s = self.stats.get();
        s.programs += 1;
        s.bits_blown += u64::from(mask.count_ones());
        self.stats.set(s);
        self.write_through(old_w, old_s)?;
        Ok(v)
    }

    #[cfg(feature = "vendor")] // used by the vendor OTP commands only
    pub(crate) fn advance_pub(&self, to: Lifecycle) -> Result<(), OtpError> {
        self.advance(to)
    }

    fn advance(&self, to: Lifecycle) -> Result<(), OtpError> {
        let cur = self.lifecycle();
        let bit = match to {
            Lifecycle::Manufacturing => LC_MFG,
            Lifecycle::Provisioned => LC_PROV,
            Lifecycle::Secured => LC_SECURED,
            Lifecycle::Rma => LC_RMA,
            Lifecycle::Blank => return self.reject(OtpError::BadTransition),
        };
        let ok = match to {
            Lifecycle::Manufacturing => cur == Lifecycle::Blank,
            Lifecycle::Provisioned => cur == Lifecycle::Manufacturing && self.region_nonzero(W_UID, 4) && self.region_nonzero(W_UDS, 8),
            Lifecycle::Secured => {
                cur == Lifecycle::Provisioned
                    && self.region_nonzero(W_ROTPK0, 8)
                    // a revoked or missing key cannot be the only one
                    && self.config() & CFG_REVOKE0 == 0
            }
            Lifecycle::Rma => cur >= Lifecycle::Manufacturing && cur != Lifecycle::Rma,
            Lifecycle::Blank => false,
        };
        if !ok {
            return self.reject(OtpError::BadTransition);
        }
        let (old_w, old_s) = (*self.w.borrow(), self.stats.get());
        {
            let mut w = self.w.borrow_mut();
            w[W_LIFECYCLE] |= bit;
            if to == Lifecycle::Secured {
                // securing locks the identity and key regions for good
                w[W_LOCKS] |= LOCK_ROTPK0 | LOCK_UID | LOCK_UDS;
            }
        }
        let mut s = self.stats.get();
        s.programs += 1;
        s.bits_blown += 1;
        self.stats.set(s);
        self.write_through(old_w, old_s)
    }
}

impl Default for OtpState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// Keep the fuses in `backing` from now on (a file: `hw/file_otp.rs`): what it holds replaces the array, a new one is filled with the array as it is.
    pub fn otp_attach_backing(&self, backing: alloc::boxed::Box<dyn OtpBacking>) -> Result<(), BackingError> {
        self.nvme.otp.attach(backing)
    }

    /// Read a fuse word.  The UDS words are never readable.
    pub fn otp_read(&self, word: usize) -> Result<u32, OtpError> {
        if word >= OTP_WORDS {
            return Err(OtpError::OutOfRange);
        }
        if (W_UDS..W_UDS + 8).contains(&word) {
            return Err(OtpError::Secret);
        }
        Ok(self.nvme.otp.word(word))
    }

    /// Blow the fuses in `mask` (already blown ones stay blown).
    pub async fn otp_program(&self, word: usize, mask: u32) -> Result<u32, OtpError> {
        let v = self.nvme.otp.program(word, mask)?;
        Ok(v)
    }

    /// Program `value` into the word: it must contain every fuse that is already blown.
    pub async fn otp_program_exact(&self, word: usize, value: u32) -> Result<u32, OtpError> {
        if word >= OTP_WORDS {
            return Err(OtpError::OutOfRange);
        }
        let cur = self.nvme.otp.word(word);
        if value & cur != cur {
            return Err(OtpError::WouldClearBit);
        }
        self.otp_program(word, value & !cur).await
    }

    /// Move to the next lifecycle state (see the module documentation for the prerequisites).
    pub async fn otp_advance_lifecycle(&self, to: Lifecycle) -> Result<(), OtpError> {
        self.nvme.otp.advance(to)?;
        Ok(())
    }

    pub fn otp_lifecycle(&self) -> Lifecycle {
        self.nvme.otp.lifecycle()
    }

    /// Minimum image security version (the number of blown SVN fuses).
    pub fn otp_min_svn(&self) -> u32 {
        self.nvme.otp.min_svn()
    }

    pub fn otp_stats(&self) -> OtpStats {
        self.nvme.otp.stats()
    }

    /// Debug interfaces (the shell) are off once the debug-lock fuse is blown.
    pub fn debug_allowed(&self) -> bool {
        self.nvme.otp.config() & CFG_DEBUG_LOCK == 0
    }
}
