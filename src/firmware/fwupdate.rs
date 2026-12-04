//! Firmware update: Firmware Image Download (admin 11h), Firmware Commit (admin 10h),
//! firmware slots, activation, and the Firmware Slot Information log (LID 03h).
//!
//! ## Model
//! * [`FW_SLOTS`] firmware slots, each empty or holding an image.  Slot 1 starts with the
//!   factory image; one slot is *active* (running) and at most one is *pending* (the
//!   next one, activated at the next reset).
//! * **Download** copies portions of an image into a RAM download area ([`FW_IMAGE_MAX`]).
//!   The offset must be a multiple of the update granularity (FWUG, 4 KiB); one command
//!   carries at most 4 KiB.  A portion that overlaps earlier data is rejected with
//!   Overlapping Range, except an exact retransmission of the same range, which replaces it.
//! * **Commit** validates the downloaded image (header, coverage, CRC-32) and then
//!   acts per Commit Action: 000b replace the slot; 001b replace and activate at the next
//!   reset; 010b activate an existing slot at the next reset; 011b replace and activate
//!   now.  Slot 0 lets the controller choose.  Boot partition actions (110b / 111b) are not
//!   implemented.
//! * **Live activation** (011b) of an image that needs no reset: a Firmware Activation
//!   Starting notice event (if enabled, AEC bit 9), then new commands are held, in-flight
//!   ones drain and the new slot becomes active (well within MTFA).  An image flagged "requires reset" is stored, made pending, and the
//!   commit completes with Firmware Activation Requires Controller Level Reset (11h).
//! * A *reset* is [`Ssd::power_cycle`]: the pending slot becomes active, the download area
//!   is lost; slots, the active and the pending slot persist.
//!
//! ## Image format (my own; real images are vendor specific)
//! `"SSDFWIMG"` | revision (8 ASCII) | flags u32 (bit 0 = requires reset) | payload length u32 |
//! CRC-32 of the payload u32 | payload.  [`build_fw_image`] makes one.

#[cfg(feature = "host")]
use alloc::string::String;
#[cfg(feature = "host")]
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::sleep_ns;

pub const IMG_MAGIC: &[u8; 8] = b"SSDFWIMG";
pub const IMG_HEADER_LEN: usize = 32;
/// Image flag: activation needs a Controller Level Reset (it cannot be activated by Commit Action 011b).
pub const IMG_FLAG_REQUIRES_RESET: u32 = 1;
/// Image flag: activation needs an NVM Subsystem Reset.
pub const IMG_FLAG_REQUIRES_NSSR: u32 = 1 << 1;
/// Image flag: activation needs a Conventional Reset (a power cycle or PERST#).
pub const IMG_FLAG_REQUIRES_CONVENTIONAL_RESET: u32 = 1 << 2;
/// Image flag: activating it without a reset would take longer than MTFA (Identify Controller), so Commit Action 011b refuses.
pub const IMG_FLAG_EXCEEDS_MTFA: u32 = 1 << 3;

/// How an image may be activated, from its flags (the strongest reset wins).  The value is what the NOR slot record keeps (0 and 1 are
/// the old "requires reset" byte).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Activation {
    /// Commit Action 011b activates it at once.
    #[default]
    Live = 0,
    /// It needs a Controller Level Reset (status 11h on 011b).
    ControllerReset = 1,
    /// It needs an NVM Subsystem Reset (status 10h on 011b).
    SubsystemReset = 2,
    /// It needs a Conventional Reset (status 0Bh on 011b).
    ConventionalReset = 3,
    /// Live activation would exceed MTFA (status 12h on 011b): it is stored but neither activated nor made pending.
    ExceedsMtfa = 4,
}

impl Activation {
    /// From the image header's flags.
    #[must_use]
    pub fn from_flags(flags: u32) -> Self {
        if flags & IMG_FLAG_REQUIRES_CONVENTIONAL_RESET != 0 {
            Activation::ConventionalReset
        } else if flags & IMG_FLAG_REQUIRES_NSSR != 0 {
            Activation::SubsystemReset
        } else if flags & IMG_FLAG_REQUIRES_RESET != 0 {
            Activation::ControllerReset
        } else if flags & IMG_FLAG_EXCEEDS_MTFA != 0 {
            Activation::ExceedsMtfa
        } else {
            Activation::Live
        }
    }

    /// From the NOR slot record's byte (an unknown value reads as needing a conventional reset, the safe side).
    #[must_use]
    pub fn from_code(b: u8) -> Self {
        match b {
            0 => Activation::Live,
            1 => Activation::ControllerReset,
            2 => Activation::SubsystemReset,
            4 => Activation::ExceedsMtfa,
            _ => Activation::ConventionalReset,
        }
    }

    /// Does the image need a reset of some kind to run (it cannot be activated by Commit Action 011b)?
    #[must_use]
    pub fn needs_reset(self) -> bool {
        self != Activation::Live
    }

    /// A short word for the shell and the dump tool.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Activation::Live => "live",
            Activation::ControllerReset => "controller reset",
            Activation::SubsystemReset => "subsystem reset",
            Activation::ConventionalReset => "conventional reset",
            Activation::ExceedsMtfa => "exceeds MTFA",
        }
    }
}

/// Commit actions (CDW10 bits 5:3).
pub const CA_REPLACE: u8 = 0;
pub const CA_REPLACE_ACTIVATE_AT_RESET: u8 = 1;
pub const CA_ACTIVATE_AT_RESET: u8 = 2;
pub const CA_REPLACE_ACTIVATE_NOW: u8 = 3;

pub use crate::util::crc::crc32;

/// Build a firmware image with revision string `rev` (at most 8 characters).
#[cfg(feature = "host")]
#[must_use]
pub fn build_fw_image(rev: &str, flags: u32, payload: &[u8]) -> Vec<u8> {
    let mut b = vec![0u8; IMG_HEADER_LEN];
    b[0..8].copy_from_slice(IMG_MAGIC);
    put_str(&mut b, 8, 8, rev.as_bytes());
    put_u32(&mut b, 16, flags);
    put_u32(&mut b, 20, payload.len() as u32);
    put_u32(&mut b, 24, crc32(payload));
    b.extend_from_slice(payload);
    b
}

/// What the controller keeps of an image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotImage {
    pub rev: [u8; 8],
    /// How the image may be activated (its header flags).
    pub activation: Activation,
    /// Total image size in bytes (header + payload); 0 for the factory image.
    pub size: u32,
}

/// Validate the image at the start of `bytes` (which may be longer: padding is ignored).
#[must_use]
pub fn parse_fw_image(bytes: &[u8]) -> Option<SlotImage> {
    if bytes.len() < IMG_HEADER_LEN || &bytes[0..8] != IMG_MAGIC {
        return None;
    }
    let plen = get_u32(bytes, 20) as usize;
    let total = IMG_HEADER_LEN.checked_add(plen)?;
    if total > bytes.len() || crc32(&bytes[IMG_HEADER_LEN..total]) != get_u32(bytes, 24) {
        return None;
    }
    let mut rev = [b' '; 8];
    rev.copy_from_slice(&bytes[8..16]);
    Some(SlotImage { rev, activation: Activation::from_flags(get_u32(bytes, 16)), size: total as u32 })
}

/// A firmware revision with trailing spaces / NULs removed, on the stack (at most 8 bytes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FwRev {
    b: [u8; 8],
    n: u8,
}

impl core::ops::Deref for FwRev {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        &self.b[..self.n as usize]
    }
}

fn trim(rev: &[u8; 8]) -> FwRev {
    let mut n = 8;
    while n > 0 && matches!(rev[n - 1], b' ' | 0) {
        n -= 1;
    }
    FwRev { b: *rev, n: n as u8 }
}

// ---- Firmware Slot Information log (LID 03h) --------------------------------------------------

/// AFI: active slot in bits 2:0, slot to be activated at the next reset in bits 6:4; FRS1..7 at 8, 16, ...
#[cfg(feature = "host")]
#[must_use]
pub fn build_fw_slot_log_for(active: u8, next: u8, slots: &[Option<SlotImage>]) -> Vec<u8> {
    let mut b = vec![0u8; 512];
    write_fw_slot_log_for(active, next, slots, &mut b);
    b
}

/// Firmware Slot Information into `out` (zero filled, at least 512 bytes); returns its length.
pub fn write_fw_slot_log_for(active: u8, next: u8, slots: &[Option<SlotImage>], out: &mut [u8]) -> usize {
    let b = &mut out[..512];
    b[0] = (active & 7) | ((next & 7) << 4);
    for (i, s) in slots.iter().enumerate().take(7) {
        if let Some(s) = s {
            b[8 + i * 8..16 + i * 8].copy_from_slice(&s.rev);
        }
    }
    512
}

#[cfg(feature = "host")]
/// Parsed Firmware Slot Information log.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FwSlotLog {
    pub active: u8,
    /// 0 = none.
    pub next: u8,
    /// Revision of slots 1..=7 (`None` = empty).
    pub revs: Vec<Option<String>>,
}

#[cfg(feature = "host")]
#[must_use]
pub fn parse_fw_slot_log(b: &[u8]) -> FwSlotLog {
    FwSlotLog {
        active: b[0] & 7,
        next: (b[0] >> 4) & 7,
        revs: (0..7).map(|i| if b[8 + i * 8..16 + i * 8].iter().all(|&c| c == 0) { None } else { Some(get_str(b, 8 + i * 8, 8)) }).collect(),
    }
}

// ---- controller state ---------------------------------------------------------------------------------

/// What survives a power cycle.
#[derive(Debug)]
pub struct FwPersist {
    slots: [Option<SlotImage>; FW_SLOTS],
    active: u8,
    next: u8,
}

impl FwPersist {
    pub(crate) fn new(slots: [Option<SlotImage>; FW_SLOTS], active: u8, next: u8) -> Self {
        FwPersist { slots, active, next }
    }

    pub(crate) fn into_parts(self) -> ([Option<SlotImage>; FW_SLOTS], u8, u8) {
        (self.slots, self.active, self.next)
    }
}

#[derive(Debug)]
pub struct FwUpdState {
    slots: RefCell<[Option<SlotImage>; FW_SLOTS]>,
    active: Cell<u8>, // 1-based
    next: Cell<u8>,   // 0 = none
    dl: RefCell<Vec<u8>>,
    got: RefCell<Vec<(usize, usize)>>, // received byte ranges [start, end)
    activating: Cell<bool>,
    commits: Cell<u32>,
    activations: Cell<u32>,
}

impl Default for FwUpdState {
    fn default() -> Self {
        Self::new()
    }
}

impl FwUpdState {
    /// Factory state: slot 1 holds the factory image and is active.
    #[must_use]
    pub fn new() -> Self {
        let mut rev = [b' '; 8];
        rev[..FIRMWARE.len()].copy_from_slice(FIRMWARE);
        let mut slots = [None; FW_SLOTS];
        slots[0] = Some(SlotImage { rev, activation: Activation::Live, size: 0 });
        Self::with(slots, 1, 0)
    }

    fn with(slots: [Option<SlotImage>; FW_SLOTS], active: u8, next: u8) -> Self {
        FwUpdState {
            slots: RefCell::new(slots),
            active: Cell::new(active),
            next: Cell::new(next),
            dl: RefCell::new(Vec::new()),
            got: RefCell::new(Vec::new()),
            activating: Cell::new(false),
            commits: Cell::new(0),
            activations: Cell::new(0),
        }
    }

    /// Slots, active slot and pending slot, without consuming the state.
    /// A written image's buffer returns as the download area when that is empty (so the next download does not allocate).
    pub(crate) fn recycle_image(&self, mut v: Vec<u8>) {
        let mut dl = self.dl.borrow_mut();
        if dl.capacity() == 0 {
            v.clear();
            *dl = v;
        }
    }

    pub(crate) fn snapshot(&self) -> ([Option<SlotImage>; FW_SLOTS], u8, u8) {
        (*self.slots.borrow(), self.active.get(), self.next.get())
    }

    pub fn into_persist(self) -> FwPersist {
        FwPersist { slots: self.slots.into_inner(), active: self.active.get(), next: self.next.get() }
    }

    /// Boot: a pending slot becomes the running one.
    pub fn restore(&self, p: FwPersist) {
        let mut active = p.active;
        if p.next != 0 && p.slots[p.next as usize - 1].is_some() {
            active = p.next;
        }
        *self.slots.borrow_mut() = p.slots;
        self.active.set(active);
        self.next.set(0);
    }

    /// The root of trust moves the running slot (1-based) after a failed verification.
    #[cfg(feature = "rot")]
    pub(crate) fn set_active(&self, slot: u8) {
        self.active.set(slot);
        self.next.set(0);
    }

    pub(crate) fn activating(&self) -> bool {
        self.activating.get()
    }

    /// Revision of the running firmware (Identify Controller FR).
    pub fn active_rev(&self) -> FwRev {
        // the active slot always holds an image; a blank revision is only the fallback
        let slots = self.slots.borrow();
        match slots[self.active.get() as usize - 1] {
            Some(s) => trim(&s.rev),
            None => trim(&[b' '; 8]),
        }
    }

    pub(crate) fn slot_log_into(&self, out: &mut [u8]) -> usize {
        write_fw_slot_log_for(self.active.get(), self.next.get(), &*self.slots.borrow(), out)
    }

    /// Commits accepted and live activations done since boot.
    pub fn counters(&self) -> (u32, u32) {
        (self.commits.get(), self.activations.get())
    }

    /// The downloaded bytes as one opaque image (a boot partition image): they must cover one contiguous range from offset 0 and fit `max`.  The download
    /// buffer is cleared.
    #[cfg(feature = "bootpart")]
    pub(crate) fn take_raw_download(&self, max: usize) -> Option<alloc::vec::Vec<u8>> {
        let end = {
            let r = self.got.borrow();
            let mut at = 0usize;
            while let Some(e) = r.iter().filter(|&&(s, e)| s <= at && e > at).map(|&(_, e)| e).max() {
                at = e;
            }
            // anything received beyond a gap is not part of the image
            if r.iter().any(|&(s, _)| s > at) {
                0
            } else {
                at
            }
        };
        if end == 0 || end > max {
            // refused: the host has to download again (as for a rejected controller image)
            self.dl.borrow_mut().clear();
            self.got.borrow_mut().clear();
            return None;
        }
        let mut img = core::mem::take(&mut *self.dl.borrow_mut());
        img.truncate(end);
        self.got.borrow_mut().clear();
        Some(img)
    }

    /// The downloaded image, if the bytes received so far cover a whole valid image.
    fn downloaded_image(&self) -> Option<SlotImage> {
        let dl = self.dl.borrow();
        // coverage of [0, HEADER) first, then of the full image
        let covered = |upto: usize| {
            // extend the covered prefix by any received range that touches it (no copy of the list, no allocation)
            let r = self.got.borrow();
            let mut at = 0usize;
            while at < upto {
                match r.iter().filter(|&&(s, e)| s <= at && e > at).map(|&(_, e)| e).max() {
                    Some(e) => at = e,
                    None => return false,
                }
            }
            true
        };
        if !covered(IMG_HEADER_LEN) {
            return None;
        }
        let total = IMG_HEADER_LEN.checked_add(get_u32(&dl, 20) as usize)?;
        if total > FW_IMAGE_MAX || !covered(total) {
            return None;
        }
        parse_fw_image(&dl[..total])
    }
}

// ---- admin commands -------------------------------------------------------------------------------------------

const FWUG_BYTES: usize = FW_FWUG as usize * 4096;

/// A Firmware Commit status that still means the image was stored in its slot (only its activation is refused or deferred).
fn committed_but_not_active(s: NvmeStatus) -> bool {
    [NvmeStatus::FW_ACT_REQUIRES_CONVENTIONAL_RESET, NvmeStatus::FW_ACT_REQUIRES_NSSR, NvmeStatus::FW_ACT_REQUIRES_CTRL_RESET, NvmeStatus::FW_ACT_MAX_TIME_VIOLATION].contains(&s)
}

impl Ssd {
    /// Firmware Image Download.
    pub(crate) async fn admin_fw_download(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let len = (u64::from(cmd.cdw10) + 1) * 4;
        let off = u64::from(cmd.cdw11) * 4;
        if len > ADMIN_BUF_SIZE as u64 || off % FWUG_BYTES as u64 != 0 || off + len > FW_IMAGE_MAX as u64 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let (off, len) = (off as usize, len as usize);
        let fw = &self.nvme.fwu;
        {
            // exact retransmission replaces; any other overlap is an error
            let got = fw.got.borrow();
            if got.iter().any(|&(s, e)| (s, e) != (off, off + len) && s < off + len && off < e) {
                return (NvmeStatus::OVERLAPPING_RANGE, 0);
            }
        }
        // copied straight from the pool page into the download image (the image Vec is state, grown in place)
        let r = self
            .admin_data_in_with(cmd.prp1, cmd.prp2, len, |data| {
                let mut dl = fw.dl.borrow_mut();
                if dl.len() < off + len {
                    dl.resize(off + len, 0);
                }
                dl[off..off + len].copy_from_slice(data);
                let mut got = fw.got.borrow_mut();
                if !got.contains(&(off, off + len)) {
                    got.push((off, off + len));
                }
            })
            .await;
        if let Err(s) = r {
            return (s, 0);
        }
        (NvmeStatus::SUCCESS, 0)
    }

    /// Firmware Commit.
    pub(crate) async fn admin_fw_commit(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let r = self.admin_fw_commit_inner(cmd).await;
        // with NOR attached the command completes only when image and slot table are durable
        if self.nor.attached()
            && (r.0 == NvmeStatus::SUCCESS || committed_but_not_active(r.0))
            && self.nor_sync().await.is_err()
        {
            return (NvmeStatus::INTERNAL_ERROR, 0);
        }
        r
    }

    async fn admin_fw_commit_inner(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let fs = (cmd.cdw10 & 7) as u8;
        let ca = ((cmd.cdw10 >> 3) & 7) as u8;
        #[cfg(feature = "bootpart")]
        if ca == crate::bootpart::CA_REPLACE_BOOT || ca == crate::bootpart::CA_ACTIVATE_BOOT {
            if cmd.cdw10 & 0x7FFF_FFC0 != 0 {
                return (NvmeStatus::INVALID_FIELD, 0); // reserved bits
            }
            return self.bp_commit(ca, fs, (cmd.cdw10 >> 31) as u8);
        }
        if cmd.cdw10 & 0xFFFF_FFC0 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0); // boot partition id and reserved bits
        }
        let fw = &self.nvme.fwu;
        match ca {
            CA_ACTIVATE_AT_RESET => {
                if fs == 0 || fs as usize > FW_SLOTS || fw.slots.borrow()[fs as usize - 1].is_none() {
                    return (NvmeStatus::FW_INVALID_SLOT, 0);
                }
                fw.next.set(fs);
                (NvmeStatus::SUCCESS, 0)
            }
            CA_REPLACE | CA_REPLACE_ACTIVATE_AT_RESET | CA_REPLACE_ACTIVATE_NOW => {
                if fs as usize > FW_SLOTS {
                    return (NvmeStatus::FW_INVALID_SLOT, 0);
                }
                let Some(img) = fw.downloaded_image() else {
                    return (NvmeStatus::FW_INVALID_IMAGE, 0);
                };
                if ca == CA_REPLACE_ACTIVATE_NOW && self.nvme.sanitize_active() {
                    return (NvmeStatus::FW_ACTIVATION_PROHIBITED, 0);
                }
                // with secure boot the slot that holds the factory image is read-only (FRMW bit 0 semantics): it is what the boot ROM falls back to
                let locked = |i: usize| -> bool {
                    #[cfg(feature = "rot")]
                    {
                        self.rot_secure() && matches!(fw.slots.borrow()[i - 1], Some(s) if s.size == 0)
                    }
                    #[cfg(not(feature = "rot"))]
                    {
                        let _ = i;
                        false
                    }
                };
                let slot = if fs != 0 {
                    if locked(fs as usize) {
                        return (NvmeStatus::FW_INVALID_SLOT, 0);
                    }
                    fs
                } else {
                    // controller's choice: an empty slot that is not running, else the lowest non-running one (never a locked one)
                    let s = fw.slots.borrow();
                    let act = fw.active.get() as usize;
                    match (1..=FW_SLOTS)
                        .find(|&i| i != act && !locked(i) && s[i - 1].is_none())
                        .or_else(|| (1..=FW_SLOTS).find(|&i| i != act && !locked(i)))
                    {
                        Some(i) => i as u8,
                        None => return (NvmeStatus::FW_INVALID_SLOT, 0),
                    }
                };
                #[allow(unused_mut, unused_assignments)] // (only the NOR and the root of trust read and change it)
                let mut stored = img.size as usize; // what goes to the NOR: the image and, if it has one, its signature trailer
                #[cfg(feature = "rot")]
                let verdict = self.rot_commit(slot, &fw.dl.borrow(), img.size as usize); // (the borrow ends here)
                #[cfg(feature = "rot")]
                match verdict {
                    Ok(end) => stored = end,
                    Err(_) => {
                        fw.dl.borrow_mut().clear(); // the host has to download again
                        fw.got.borrow_mut().clear();
                        return (NvmeStatus::FW_INVALID_IMAGE, 0); // secure boot: unsigned, untrusted, bad signature or rolled back
                    }
                }
                if self.nor.attached() {
                    // the downloaded image itself goes to the flush task (no copy); the buffer comes back to `dl` afterwards
                    let mut bytes = core::mem::take(&mut *fw.dl.borrow_mut());
                    bytes.truncate(stored);
                    self.nor.queue_image(slot, bytes, (stored - img.size as usize) as u16);
                }
                fw.slots.borrow_mut()[slot as usize - 1] = Some(img);
                if fw.next.get() == slot {
                    fw.next.set(0); // the image that was pending is gone
                }
                fw.dl.borrow_mut().clear();
                fw.got.borrow_mut().clear();
                fw.commits.set(fw.commits.get() + 1);
                match ca {
                    CA_REPLACE => (NvmeStatus::SUCCESS, 0),
                    CA_REPLACE_ACTIVATE_AT_RESET => {
                        fw.next.set(slot);
                        (NvmeStatus::SUCCESS, 0)
                    }
                    // 011b with an image that cannot run at once: stored; pending at the next reset, unless only its time is the problem
                    _ if img.activation == Activation::ExceedsMtfa => (NvmeStatus::FW_ACT_MAX_TIME_VIOLATION, 0),
                    _ if img.activation.needs_reset() => {
                        fw.next.set(slot);
                        (match img.activation {
                            Activation::ConventionalReset => NvmeStatus::FW_ACT_REQUIRES_CONVENTIONAL_RESET,
                            Activation::SubsystemReset => NvmeStatus::FW_ACT_REQUIRES_NSSR,
                            _ => NvmeStatus::FW_ACT_REQUIRES_CTRL_RESET,
                        }, 0)
                    }
                    _ => {
                        self.fw_activate_now(slot).await;
                        (NvmeStatus::SUCCESS, 0)
                    }
                }
            }
            _ => (NvmeStatus::INVALID_FIELD, 0), // reserved, or boot partition actions (not implemented)
        }
    }

    /// Activate `slot` without a reset: notice event, hold new commands, drain, pause, switch.
    async fn fw_activate_now(&self, slot: u8) {
        let fw = &self.nvme.fwu;
        if self.nvme.features.borrow().async_event_config & AEC_FW_ACTIVATION_NOTICE != 0 {
            self.raise_event(AET_NOTICE, AEI_NOTICE_FW_ACTIVATION, LID_FW_SLOT);
        }
        fw.activating.set(true);
        while self.fw.inflight.get() > 0 {
            sleep_ns(1000).await;
        }
        fw.active.set(slot);
        info!("firmware slot {} activated", slot);
        if fw.next.get() == slot {
            fw.next.set(0);
        }
        fw.activations.set(fw.activations.get() + 1);
        fw.activating.set(false);
    }

    pub(crate) fn fw_slot_into(&self, out: &mut [u8]) -> usize {
        self.nvme.fwu.slot_log_into(out)
    }

    // ---- host API ----------------------------------------------------------------------------------------------

    /// One Firmware Image Download command: `data` (multiple of 4 bytes, at most 4096) at byte `offset`.
    pub async fn fw_download_chunk(&self, offset: usize, data: &[u8]) -> Result<(), NvmeStatus> {
        assert!(!data.is_empty() && data.len().is_multiple_of(4) && offset.is_multiple_of(4));
        let buf = self.admin_buf();
        self.host_copy_in(buf, data);
        let c = self
            .admin(AdminCmd {
                opcode: OP_FW_DOWNLOAD,
                prp1: buf,
                cdw10: (data.len() / 4 - 1) as u32,
                cdw11: (offset / 4) as u32,
                ..Default::default()
            })
            .await;
        if c.status.is_success() { Ok(()) } else { Err(c.status) }
    }

    /// Download a whole image in 4 KiB commands (the last one zero padded to a dword).
    pub async fn fw_download(&self, image: &[u8]) -> Result<(), NvmeStatus> {
        for (i, chunk) in image.chunks(4096).enumerate() {
            let mut c = chunk.to_vec();
            c.resize(chunk.len().next_multiple_of(4), 0); // zero padded to a dword
            self.fw_download_chunk(i * 4096, &c).await?;
        }
        Ok(())
    }

    /// Firmware Commit with slot `fs` (0 = controller's choice) and commit action `ca`; returns the status.
    pub async fn fw_commit(&self, fs: u8, ca: u8) -> NvmeStatus {
        self.admin(AdminCmd { opcode: OP_FW_COMMIT, cdw10: (u32::from(fs) & 7) | ((u32::from(ca) & 7) << 3), ..Default::default() })
            .await
            .status
    }

    #[cfg(feature = "host")]
    /// Commit with a raw CDW10 (for malformed requests).
    pub async fn fw_commit_raw(&self, cdw10: u32) -> NvmeStatus {
        self.admin(AdminCmd { opcode: OP_FW_COMMIT, cdw10, ..Default::default() }).await.status
    }

    #[cfg(feature = "host")]
    /// The Firmware Slot Information log.
    pub async fn fw_slot_info(&self) -> Result<FwSlotLog, NvmeStatus> {
        Ok(parse_fw_slot_log(&self.get_log_page(LID_FW_SLOT, 512, true).await?))
    }
}
