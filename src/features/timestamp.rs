//! Timestamp feature (FID 0Eh): the host tells the controller the wall-clock time in milliseconds, and the
//! controller keeps counting from there.
//!
//! * **Set Features** carries an 8 byte data buffer: bytes 0..=5 = milliseconds since the epoch the host
//!   uses (48 bits), bytes 6..=7 reserved.  Not saveable.
//! * **Get Features** returns the same 8 bytes in the data buffer: the value **now** (the set value plus the
//!   time elapsed since), and in byte 6 the attributes: bit 0 `SYNCH` (1 = the counter may have stopped since it
//!   was set; this controller never stops it, so always 0) and bits 3:1 `TSORG` (0 = the counter started at 0 at
//!   power-on / controller reset, 1 = set by the host).
//! * Before the host sets it the timestamp counts from 0 at power-on.  A power cycle (and, with the controller
//!   registers, a controller reset) takes it back to that state.
//! * ONCS bit 6 advertises it; it is listed in the Feature Identifiers Supported and Effects log (2.0+).
//!
//! Host API: [`Ssd::set_timestamp`], [`Ssd::get_timestamp`], [`Ssd::timestamp_now`] (the firmware's own view).

use core::cell::Cell;

use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;

/// FID 0Eh.
pub const FID_TIMESTAMP: u8 = 0x0E;
const TS_MASK: u64 = (1 << 48) - 1;

/// Timestamp as returned by Get Features.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timestamp {
    pub ms: u64,
    /// The counter may have stopped since it was set.
    pub synch: bool,
    /// Set by the host (`false`: counting from 0 since power-on / reset).
    pub host_set: bool,
}

#[derive(Debug)]
pub struct TsState {
    base_ms: Cell<u64>,
    set_at_ns: Cell<u64>,
    host_set: Cell<bool>,
}

impl TsState {
    #[must_use]
    pub fn new() -> Self {
        TsState { base_ms: Cell::new(0), set_at_ns: Cell::new(0), host_set: Cell::new(false) }
    }

    pub(crate) fn set(&self, ms: u64) {
        self.base_ms.set(ms & TS_MASK);
        self.set_at_ns.set(now_ns());
        self.host_set.set(true);
    }

    /// Take over a value from another controller (live migration).
    #[cfg(feature = "migration")]
    pub(crate) fn restore(&self, ms: u64, host_set: bool) {
        self.base_ms.set(ms & TS_MASK);
        self.set_at_ns.set(now_ns());
        self.host_set.set(host_set);
    }

    /// Back to "counting from 0 since now" (controller reset).
    pub(crate) fn reset(&self) {
        self.base_ms.set(0);
        self.set_at_ns.set(now_ns());
        self.host_set.set(false);
    }

    pub(crate) fn now_ms(&self) -> u64 {
        (self.base_ms.get() + (now_ns() - self.set_at_ns.get()) / 1_000_000) & TS_MASK
    }

    /// The timestamp as it read at virtual time `ns` (at or after the last set).
    #[allow(dead_code)] // not called in every feature set
    pub(crate) fn ms_at(&self, ns: u64) -> u64 {
        (self.base_ms.get() + ns.saturating_sub(self.set_at_ns.get()) / 1_000_000) & TS_MASK
    }

    pub(crate) fn host_set(&self) -> bool {
        self.host_set.get()
    }
}

impl Default for TsState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// Set Features, FID 0Eh: the data buffer holds the new timestamp.
    pub(crate) async fn admin_set_timestamp(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let rd = |d: &[u8]| d[..6].iter().enumerate().fold(0u64, |v, (i, b)| v | u64::from(*b) << (8 * i));
        match self.admin_data_in_with(cmd.prp1, cmd.prp2, 8, rd).await {
            Ok(v) => {
                self.nvme.ts.set(v);
                (NvmeStatus::SUCCESS, 0)
            }
            Err(s) => (s, 0),
        }
    }

    /// Get Features, FID 0Eh: current (SEL 0) or default (SEL 1: 0, origin reset).
    pub(crate) async fn admin_get_timestamp(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let sel = (cmd.cdw10 >> 8) & 7;
        let (ms, host) = match sel {
            0 => (self.nvme.ts.now_ms(), self.nvme.ts.host_set()),
            1 => (0, false),
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        let mut d = [0u8; 8];
        for (i, b) in d[..6].iter_mut().enumerate() {
            *b = (ms >> (8 * i)) as u8;
        }
        d[6] = u8::from(host) << 1; // SYNCH = 0, TSORG
        match self.admin_data_out(cmd.prp1, cmd.prp2, &d).await {
            Ok(()) => (NvmeStatus::SUCCESS, 0),
            Err(s) => (s, 0),
        }
    }

    #[cfg(feature = "host")]
    /// Tell the controller the time (milliseconds, 48 bit).
    pub async fn set_timestamp(&self, ms: u64) -> NvmeStatus {
        let buf = self.admin_buf();
        let mut d = [0u8; 8];
        for (i, b) in d[..6].iter_mut().enumerate() {
            *b = (ms >> (8 * i)) as u8;
        }
        self.host_copy_in(buf, &d);
        let cmd = AdminCmd { prp1: buf, ..AdminCmd::set_features(FID_TIMESTAMP, 0, false) };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    /// Read the controller's timestamp.
    pub async fn get_timestamp(&self) -> Result<Timestamp, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, 8, 0);
        let c = self.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_TIMESTAMP, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let d = self.host_copy_out(buf, 8);
        let mut ms = 0u64;
        for (i, b) in d[..6].iter().enumerate() {
            ms |= u64::from(*b) << (8 * i);
        }
        Ok(Timestamp { ms, synch: d[6] & 1 != 0, host_set: (d[6] >> 1) & 7 == 1 })
    }

    /// The firmware's own view of the timestamp (milliseconds), for stamping logs.
    pub fn timestamp_now(&self) -> u64 {
        self.nvme.ts.now_ms()
    }

    /// The timestamp at virtual time `ns`.
    #[cfg(feature = "pel")]
    pub(crate) fn timestamp_at(&self, ns: u64) -> u64 {
        self.nvme.ts.ms_at(ns)
    }
}
