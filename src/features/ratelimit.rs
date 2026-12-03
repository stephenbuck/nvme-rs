//! I/O rate limiting (vendor feature FID CEh): caps on commands per second and bytes per second, per namespace and for
//! the whole controller.
//!
//! * **Scope**: Set / Get Features with `NSID` = 0 or FFFFFFFFh sets the *controller-wide* limit; a specific NSID (an NVM
//!   namespace that exists) sets that namespace's limit.  A command must satisfy **both** the controller-wide and its own
//!   namespace's limit.
//! * **Data buffer** (16 bytes, both directions): `u32` commands per second, `u32` KiB per second, `u32` burst in
//!   microseconds, `u32` reserved; 0 disables a limit.  Not saveable.  A controller reset clears every limit.
//! * **What is metered**: Read, Write, Compare, Verify, Write Zeroes, Write Uncorrectable, Trim and Copy count as one
//!   command each; Read, Write, Compare and Verify also count their data in bytes (Copy, Write Zeroes and Trim carry no
//!   host data, or no amount known up front, and cost one command only).  Flush, admin, Key Value, Zoned and
//!   Computational commands are not limited.
//! * **Algorithm**: a virtual-scheduling token bucket (GCRA) per limit.  Each command is released at
//!   `max(now, tat - burst)` where `tat` is the time the previous commands "paid up to"; it then advances `tat` by its
//!   cost (`1 / rate` per command, `bytes / rate` for data).  So a sustained load gets exactly the configured rate,
//!   and an idle device may pass a burst worth `burst` microseconds of that rate at once.  Throttling is a *delay before
//!   the firmware looks at the command* (the command is already in the submission queue), so queue depth builds up
//!   instead of commands being refused, and the added time shows in the command's latency.
//! * **Statistics** per scope: commands admitted, commands delayed, total delay.
//!
//! This is a controller policy of this crate, not an NVMe feature.  Both buckets of a scope use the same `burst`.
//! Limits are not part of the live-migration state.

use alloc::collections::BTreeMap;
use core::cell::{Cell, RefCell};

use crate::nvme::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_until_ns};
use crate::types::{Op, Sqe};

/// The feature identifier.
pub const FID_RATE_LIMIT: u8 = 0xCE;
pub const RATE_BYTES: usize = 16;
/// Longest burst accepted (10 s).
pub const BURST_MAX_US: u32 = 10_000_000;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RateLimit {
    /// Commands per second (0 = unlimited).
    pub iops: u32,
    /// KiB per second (0 = unlimited).
    pub kib_s: u32,
    /// Burst allowance in microseconds.
    pub burst_us: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RateStats {
    pub admitted: u64,
    pub delayed: u64,
    pub delay_ns: u64,
}

#[derive(Clone, Copy, Default)]
struct Bucket {
    tat: u64,
}

#[derive(Clone, Copy, Default)]
struct Scope {
    lim: RateLimit,
    ops: Bucket,
    bytes: Bucket,
    stats: RateStats,
}

impl Scope {
    fn active(&self) -> bool {
        self.lim.iops != 0 || self.lim.kib_s != 0
    }
    fn tau(&self) -> u64 {
        u64::from(self.lim.burst_us) * 1000
    }
    /// Earliest time a command of `bytes` bytes may go (not changing anything).
    fn release(&self, now: u64, bytes: u64) -> u64 {
        let mut r = now;
        if self.lim.iops != 0 {
            r = r.max(self.ops.tat.saturating_sub(self.tau()));
        }
        if self.lim.kib_s != 0 && bytes != 0 {
            r = r.max(self.bytes.tat.saturating_sub(self.tau()));
        }
        r
    }
    fn pay(&mut self, at: u64, bytes: u64) {
        if self.lim.iops != 0 {
            self.ops.tat = self.ops.tat.max(at) + 1_000_000_000 / u64::from(self.lim.iops);
        }
        if self.lim.kib_s != 0 && bytes != 0 {
            // bytes / (KiB/s * 1024) seconds
            self.bytes.tat = self.bytes.tat.max(at) + bytes * 1_000_000_000 / (u64::from(self.lim.kib_s) * 1024);
        }
    }
}

pub struct RateState {
    global: Cell<Scope>,
    ns: RefCell<BTreeMap<u32, Scope>>,
}

impl core::fmt::Debug for RateState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RateState").finish_non_exhaustive()
    }
}

impl RateState {
    #[must_use]
    pub fn new() -> Self {
        RateState { global: Cell::new(Scope::default()), ns: RefCell::new(BTreeMap::new()) }
    }

    pub(crate) fn reset(&self) {
        self.global.set(Scope::default());
        self.ns.borrow_mut().clear();
    }

    fn set(&self, nsid: u32, lim: RateLimit) {
        let now = now_ns();
        let fresh = |old: Scope| Scope { lim, ops: Bucket { tat: now }, bytes: Bucket { tat: now }, stats: old.stats };
        if nsid == 0 {
            self.global.set(fresh(self.global.get()));
        } else {
            let mut m = self.ns.borrow_mut();
            let old = m.get(&nsid).copied().unwrap_or_default();
            m.insert(nsid, fresh(old));
        }
    }

    fn get(&self, nsid: u32) -> Scope {
        if nsid == 0 {
            self.global.get()
        } else {
            self.ns.borrow().get(&nsid).copied().unwrap_or_default()
        }
    }

    /// Time the command may start; the buckets are charged.
    fn admit(&self, nsid: u32, bytes: u64) -> u64 {
        let now = now_ns();
        let mut g = self.global.get();
        let mut m = self.ns.borrow_mut();
        let mut n = m.get(&nsid).copied().unwrap_or_default();
        let mut r = now;
        if g.active() {
            r = r.max(g.release(now, bytes));
        }
        if n.active() {
            r = r.max(n.release(now, bytes));
        }
        for s in [&mut g, &mut n] {
            if s.active() {
                s.pay(r, bytes);
                s.stats.admitted += 1;
                if r > now {
                    s.stats.delayed += 1;
                    s.stats.delay_ns += r - now;
                }
            }
        }
        self.global.set(g);
        if n.active() || m.contains_key(&nsid) {
            m.insert(nsid, n);
        }
        r
    }
}

impl Default for RateState {
    fn default() -> Self {
        Self::new()
    }
}

/// (counts as a command, bytes of data) for an I/O command.
fn cost(sqe: &Sqe) -> Option<u64> {
    match sqe.op {
        Op::Read | Op::Write | Op::Compare | Op::Verify => Some(u64::from(sqe.nblocks) * crate::config::PAGE_SIZE as u64),
        Op::WriteZeroes | Op::WriteUncorrectable | Op::Trim | Op::Dsm | Op::Copy => Some(0),
        _ => None,
    }
}

impl Ssd {
    /// Hold a command back until its namespace's and the controller's limits allow it.
    pub(crate) async fn rate_admit(&self, sqe: &Sqe) {
        let Some(bytes) = cost(sqe) else { return };
        let t = self.nvme.rate.admit(sqe.nsid, bytes);
        if t > now_ns() {
            sleep_until_ns(t).await;
        }
    }

    pub(crate) async fn admin_set_rate_limit(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let nsid = if cmd.nsid == NSID_ALL { 0 } else { cmd.nsid };
        if nsid != 0 && self.ns_io(nsid).is_none() {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        let w = match self
            .admin_data_in_with(cmd.prp1, cmd.prp2, RATE_BYTES, |d| {
                let u = |o: usize| u32::from_le_bytes([d[o], d[o + 1], d[o + 2], d[o + 3]]);
                [u(0), u(4), u(8), u(12)]
            })
            .await
        {
            Ok(w) => w,
            Err(s) => return (s, 0),
        };
        if w[3] != 0 || w[2] > BURST_MAX_US {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        self.nvme.rate.set(nsid, RateLimit { iops: w[0], kib_s: w[1], burst_us: w[2] });
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) async fn admin_get_rate_limit(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let sel = (cmd.cdw10 >> 8) & 7;
        let nsid = if cmd.nsid == NSID_ALL { 0 } else { cmd.nsid };
        if nsid != 0 && self.ns_io(nsid).is_none() {
            return (NvmeStatus::INVALID_NAMESPACE, 0);
        }
        let l = match sel {
            0 => self.nvme.rate.get(nsid).lim,
            1 | 2 => RateLimit::default(),
            3 => return (NvmeStatus::SUCCESS, 0b10),
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        let mut b = [0u8; RATE_BYTES];
        b[0..4].copy_from_slice(&l.iops.to_le_bytes());
        b[4..8].copy_from_slice(&l.kib_s.to_le_bytes());
        b[8..12].copy_from_slice(&l.burst_us.to_le_bytes());
        match self.admin_data_out(cmd.prp1, cmd.prp2, &b).await {
            Ok(()) => (NvmeStatus::SUCCESS, l.iops),
            Err(s) => (s, 0),
        }
    }

    // ---- host API ------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    /// Set the limit for `nsid` (0 = the whole controller).
    pub async fn set_rate_limit(&self, nsid: u32, l: RateLimit) -> NvmeStatus {
        let buf = self.admin_buf();
        let mut b = [0u8; RATE_BYTES];
        b[0..4].copy_from_slice(&l.iops.to_le_bytes());
        b[4..8].copy_from_slice(&l.kib_s.to_le_bytes());
        b[8..12].copy_from_slice(&l.burst_us.to_le_bytes());
        self.host_copy_in(buf, &b);
        let cmd = AdminCmd { nsid, prp1: buf, ..AdminCmd::set_features(FID_RATE_LIMIT, 0, false) };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_rate_limit(&self, nsid: u32) -> Result<RateLimit, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, RATE_BYTES, 0);
        let c = self.admin(AdminCmd { nsid, prp1: buf, ..AdminCmd::get_features(FID_RATE_LIMIT, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let d = self.host_copy_out(buf, RATE_BYTES);
        let u = |o: usize| u32::from_le_bytes([d[o], d[o + 1], d[o + 2], d[o + 3]]);
        Ok(RateLimit { iops: u(0), kib_s: u(4), burst_us: u(8) })
    }

    /// Counters of `nsid`'s scope (0 = controller-wide).
    pub fn rate_stats(&self, nsid: u32) -> RateStats {
        self.nvme.rate.get(nsid).stats
    }
}
