//! Power states and Autonomous Power State Transition (APST, FID 0Ch).
//!
//! **Power states.**  The controller has [`NPSS`] + 1 = 4 states, described in the Identify Controller power state
//! descriptors (bytes 2048..):
//!
//! | PS | kind | max power | entry / exit latency |
//! |---|---|---|---|
//! | 0 | operational | 9.00 W | - |
//! | 1 | operational, reduced | 6.00 W | - |
//! | 2 | non-operational (idle) | 0.90 W | 5 ms / 5 ms |
//! | 3 | non-operational (deep) | 0.05 W | 50 ms / 100 ms |
//!
//! The *Power Management* feature (FID 02h) is the host's choice and is only ever changed by the host.  The
//! *actual* state is what the controller is in, observable here through [`Ssd::power_state_now`] and
//! [`Ssd::power_stats`] (a real host cannot see it, apart from the latencies).  PS1 does not slow anything down
//! in this model: relative read/write throughput fields are filled in, nothing enforces them.
//!
//! **APST** (feature 0Ch).  Set Features carries a 256 byte table, entry `n` (8 bytes, little endian) for power
//! state `n`: bits 7:3 *Idle Transition Power State* (ITPS), bits 31:8 *Idle Time Prior to Transition* (ITPT,
//! milliseconds); CDW11 bit 0 enables the whole mechanism.  While the controller is **idle** (no command
//! outstanding apart from parked Asynchronous Event Requests) and in state `n` for ITPT ms, it moves to ITPS;
//! the new state's own entry then runs from that moment, so states chain (0 -> 2 -> 3).  Entries with ITPS = 0 or
//! ITPT = 0 do nothing.
//!
//! * A **command submitted** while in a non-operational state wakes the controller: it goes back to the host's
//!   operational state (the last operational one set with Power Management, PS0 if none) and the command waits the
//!   **exit latency** of the state it was in before the firmware looks at it.
//! * The transition time is *entry* latency in the spec; here a transition is instantaneous (only exit latency is
//!   modelled).
//! * Stricter than the specification: ITPS must be 0 or a state *higher in number* than the entry's own, so a table
//!   can never loop.  Reserved bits must be zero.  APST is **not saveable** (the NOR feature store knows only the
//!   older features).  A controller reset turns APST off and returns to PS0.
//! * Idle time is evaluated lazily (when a command arrives or somebody asks), exactly, from the moment the state was
//!   entered.  Setting the table or a power state restarts the dwell timer from now.
//!
//! The Identify bytes and descriptor layout are from memory of the specification.

#[cfg(feature = "host")]
use alloc::vec;
#[cfg(feature = "host")]
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::nvme::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_until_ns};

/// FID 0Ch.
pub const FID_APST: u8 = 0x0C;
/// Highest power state number.
pub const NPSS: u8 = 3;
pub const PS_COUNT: usize = NPSS as usize + 1;
pub const APST_ENTRIES: usize = 32;
pub const APST_BYTES: usize = APST_ENTRIES * 8;

/// One power state descriptor (the fields this controller fills in).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PowerStateDesc {
    /// Maximum power in centiwatts.
    pub mp_cw: u16,
    pub nops: bool,
    pub enlat_us: u32,
    pub exlat_us: u32,
    pub rrt: u8,
    pub rrl: u8,
    pub rwt: u8,
    pub rwl: u8,
}

pub const POWER_STATES: [PowerStateDesc; PS_COUNT] = [
    PowerStateDesc { mp_cw: 900, nops: false, enlat_us: 0, exlat_us: 0, rrt: 0, rrl: 0, rwt: 0, rwl: 0 },
    PowerStateDesc { mp_cw: 600, nops: false, enlat_us: 0, exlat_us: 0, rrt: 1, rrl: 1, rwt: 1, rwl: 1 },
    PowerStateDesc { mp_cw: 90, nops: true, enlat_us: 5_000, exlat_us: 5_000, rrt: 2, rrl: 2, rwt: 2, rwl: 2 },
    PowerStateDesc { mp_cw: 5, nops: true, enlat_us: 50_000, exlat_us: 100_000, rrt: 3, rrl: 3, rwt: 3, rwl: 3 },
];

/// The 32 byte descriptors for Identify Controller bytes 2048.. (`PS_COUNT` of them).
#[cfg(feature = "host")]
#[must_use]
pub fn build_power_state_descriptors() -> Vec<u8> {
    let mut b = vec![0u8; 32 * PS_COUNT];
    write_power_state_descriptors(&mut b);
    b
}

/// [`build_power_state_descriptors`] into the zeroed `b` (at least `32 * PS_COUNT` bytes); no heap.
pub fn write_power_state_descriptors(b: &mut [u8]) {
    for (i, p) in POWER_STATES.iter().enumerate() {
        let d = &mut b[i * 32..(i + 1) * 32];
        d[0..2].copy_from_slice(&p.mp_cw.to_le_bytes());
        d[3] = u8::from(p.nops) << 1; // MXPS = 0 (centiwatts), NOPS
        d[4..8].copy_from_slice(&p.enlat_us.to_le_bytes());
        d[8..12].copy_from_slice(&p.exlat_us.to_le_bytes());
        d[12] = p.rrt;
        d[13] = p.rrl;
        d[14] = p.rwt;
        d[15] = p.rwl;
    }
}

#[must_use]
pub fn parse_power_state_descriptor(d: &[u8]) -> PowerStateDesc {
    PowerStateDesc {
        mp_cw: u16::from_le_bytes([d[0], d[1]]),
        nops: d[3] & 2 != 0,
        enlat_us: u32::from_le_bytes([d[4], d[5], d[6], d[7]]),
        exlat_us: u32::from_le_bytes([d[8], d[9], d[10], d[11]]),
        rrt: d[12],
        rrl: d[13],
        rwt: d[14],
        rwl: d[15],
    }
}

/// One APST table entry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ApstEntry {
    /// Idle Transition Power State (0 = none).
    pub itps: u8,
    /// Idle Time Prior to Transition, ms (24 bit).
    pub itpt_ms: u32,
}

#[cfg(feature = "host")]
#[must_use]
pub fn build_apst_table(entries: &[ApstEntry]) -> Vec<u8> {
    let mut b = vec![0u8; APST_BYTES];
    write_apst_table(entries, &mut b);
    b
}

/// The APST data structure into the zeroed buffer `b` (at least `APST_BYTES`): no heap.
pub fn write_apst_table(entries: &[ApstEntry], b: &mut [u8]) {
    for (i, e) in entries.iter().take(APST_ENTRIES).enumerate() {
        let v = ((u32::from(e.itps) & 0x1F) << 3) | ((e.itpt_ms & 0xFF_FFFF) << 8);
        b[i * 8..i * 8 + 4].copy_from_slice(&v.to_le_bytes());
    }
}

/// The APST table out of `b` as an array (no heap).
#[must_use]
pub fn parse_apst_array(b: &[u8]) -> [ApstEntry; APST_ENTRIES] {
    let mut t = [ApstEntry::default(); APST_ENTRIES];
    for (i, e) in t.iter_mut().enumerate() {
        let v = get_u32(b, i * 8);
        *e = ApstEntry { itps: ((v >> 3) & 0x1F) as u8, itpt_ms: v >> 8 };
    }
    t
}

#[cfg(feature = "host")]
#[must_use]
pub fn parse_apst_table(b: &[u8]) -> Vec<ApstEntry> {
    (0..APST_ENTRIES)
        .map(|i| {
            let v = u32::from_le_bytes([b[i * 8], b[i * 8 + 1], b[i * 8 + 2], b[i * 8 + 3]]);
            ApstEntry { itps: ((v >> 3) & 0x1F) as u8, itpt_ms: v >> 8 }
        })
        .collect()
}

/// What the controller did with its power since power-on.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PowerStats {
    pub state: u8,
    /// Autonomous transitions (APST), not counting wake-ups.
    pub transitions: u32,
    /// Commands that arrived in a non-operational state.
    pub wakeups: u32,
    /// Sum of the exit latencies paid (microseconds).
    pub wake_latency_us: u64,
    /// Time spent in each state, nanoseconds.
    pub residency_ns: [u64; PS_COUNT],
}

#[derive(Debug)]
pub struct PowerState {
    apste: Cell<bool>,
    table: RefCell<[ApstEntry; APST_ENTRIES]>,
    cur: Cell<u8>,
    /// Last operational state the host chose (what a wake-up returns to).
    op_ps: Cell<u8>,
    /// When the current state was entered (the APST dwell timer).
    since: Cell<u64>,
    /// Residency accounted up to here.
    acct_at: Cell<u64>,
    idle: Cell<bool>,
    awake_at: Cell<u64>,
    transitions: Cell<u32>,
    wakeups: Cell<u32>,
    wake_us: Cell<u64>,
    residency: Cell<[u64; PS_COUNT]>,
}

impl PowerState {
    #[must_use]
    pub fn new() -> Self {
        PowerState {
            apste: Cell::new(false),
            table: RefCell::new([ApstEntry::default(); APST_ENTRIES]),
            cur: Cell::new(0),
            op_ps: Cell::new(0),
            since: Cell::new(0),
            acct_at: Cell::new(0),
            idle: Cell::new(true),
            awake_at: Cell::new(0),
            transitions: Cell::new(0),
            wakeups: Cell::new(0),
            wake_us: Cell::new(0),
            residency: Cell::new([0; PS_COUNT]),
        }
    }

    /// Controller reset: PS0, APST off, table cleared.
    pub(crate) fn reset(&self) {
        let now = now_ns();
        self.acct(now);
        self.apste.set(false);
        *self.table.borrow_mut() = [ApstEntry::default(); APST_ENTRIES];
        self.cur.set(0);
        self.op_ps.set(0);
        self.since.set(now);
        self.awake_at.set(0);
    }

    fn acct(&self, upto: u64) {
        let mut r = self.residency.get();
        let from = self.acct_at.get();
        if upto > from {
            r[self.cur.get() as usize] += upto - from;
            self.acct_at.set(upto);
        }
        self.residency.set(r);
    }

    /// Bring the state up to `now`: run the APST transitions that fell due while idle.
    fn settle(&self, now: u64) {
        if self.apste.get() && self.idle.get() {
            loop {
                let e = self.table.borrow()[self.cur.get() as usize];
                if e.itps == 0 || e.itpt_ms == 0 {
                    break;
                }
                let at = self.since.get() + u64::from(e.itpt_ms) * 1_000_000;
                if at > now {
                    break;
                }
                self.acct(at);
                self.cur.set(e.itps);
                self.since.set(at);
                self.transitions.set(self.transitions.get() + 1);
            }
        }
        self.acct(now);
    }

    fn enter(&self, now: u64, ps: u8) {
        self.settle(now);
        self.acct(now);
        self.cur.set(ps);
        self.since.set(now);
    }
}

impl Default for PowerState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// The host set the Power Management feature.
    pub(crate) fn ps_host_set(&self, ps: u8) {
        let p = &self.nvme.ps;
        let now = now_ns();
        if !POWER_STATES[ps as usize].nops {
            p.op_ps.set(ps);
        }
        p.enter(now, ps);
    }

    /// A command was accepted: stop the idle clock and, from a non-operational state, start the wake-up.
    pub(crate) fn ps_on_submit(&self) {
        let p = &self.nvme.ps;
        let now = now_ns();
        p.settle(now);
        if !p.idle.get() {
            return;
        }
        p.idle.set(false);
        let cur = p.cur.get();
        let d = POWER_STATES[cur as usize];
        if d.nops {
            p.wakeups.set(p.wakeups.get() + 1);
            p.wake_us.set(p.wake_us.get() + u64::from(d.exlat_us));
        }
        if cur != p.op_ps.get() {
            p.enter(now, p.op_ps.get());
        } else {
            p.since.set(now);
        }
    }

    /// A command finished (or was reaped): if nothing is left outstanding the idle clock starts.
    pub(crate) fn ps_check_idle(&self) {
        let p = &self.nvme.ps;
        let admin = self.nvme.admin_outstanding.get().saturating_sub(self.aer_outstanding());
        if admin + self.host.outstanding() == 0 && !p.idle.get() {
            let now = now_ns();
            p.acct(now);
            p.idle.set(true);
            p.since.set(now);
        }
    }

    /// Firmware side: wait until the controller is out of its non-operational state.
    pub(crate) async fn ps_wait_awake(&self) {
        let t = self.nvme.ps.awake_at.get();
        if t > now_ns() {
            sleep_until_ns(t).await;
        }
    }

    /// (KATO ms, APST enabled, table, operational power state) for the migration state.
    #[cfg(feature = "migration")]
    pub(crate) fn keepalive_and_power_snapshot(&self) -> (u32, bool, [ApstEntry; APST_ENTRIES], u8) {
        let p = &self.nvme.ps;
        (self.nvme.ka.kato_ms(), p.apste.get(), *p.table.borrow(), p.op_ps.get())
    }

    /// Install what the snapshot above produced (the timers restart from now).
    #[cfg(feature = "migration")]
    pub(crate) fn restore_keepalive_and_power(&self, kato_ms: u32, apste: bool, table: &[ApstEntry], op_ps: u8, host_ps: u8) {
        self.nvme.ka.set_kato(kato_ms);
        let p = &self.nvme.ps;
        let now = now_ns();
        p.settle(now);
        p.table.borrow_mut().copy_from_slice(table);
        p.apste.set(apste);
        p.op_ps.set(op_ps);
        p.enter(now, host_ps);
    }

    // ---- host API ------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    /// Set the Power Management feature.
    pub async fn set_power_state(&self, ps: u8) -> NvmeStatus {
        self.set_feature(FID_POWER_MGMT, u32::from(ps)).await.status
    }

    /// The state the controller is in right now.
    pub fn power_state_now(&self) -> u8 {
        let p = &self.nvme.ps;
        p.settle(now_ns());
        p.cur.get()
    }

    pub fn power_stats(&self) -> PowerStats {
        let p = &self.nvme.ps;
        p.settle(now_ns());
        PowerStats {
            state: p.cur.get(),
            transitions: p.transitions.get(),
            wakeups: p.wakeups.get(),
            wake_latency_us: p.wake_us.get(),
            residency_ns: p.residency.get(),
        }
    }

    #[cfg(feature = "host")]
    /// Enable or disable APST and set the table (entry `n` for power state `n`; missing entries are zero).
    pub async fn set_apst(&self, enable: bool, entries: &[ApstEntry]) -> NvmeStatus {
        let buf = self.admin_buf();
        self.host_copy_in(buf, &build_apst_table(entries));
        let cmd = AdminCmd { prp1: buf, cdw11: u32::from(enable), ..AdminCmd::set_features(FID_APST, 0, false) };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_apst(&self) -> Result<(bool, Vec<ApstEntry>), NvmeStatus> {
        self.get_apst_sel(0).await
    }

    #[cfg(feature = "host")]
    pub async fn get_apst_sel(&self, sel: u8) -> Result<(bool, Vec<ApstEntry>), NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, APST_BYTES, 0);
        let c = self.admin(AdminCmd { prp1: buf, ..AdminCmd::get_features(FID_APST, sel) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok((c.dw0 & 1 != 0, parse_apst_table(&self.host_copy_out(buf, APST_BYTES))))
    }
}

impl Ssd {
    pub(crate) async fn admin_set_apst_cmd(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        if cmd.cdw11 & !1 != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        // validate before anything changes (the table is parsed straight out of the pool page)
        let parsed = self
            .admin_data_in_with(cmd.prp1, cmd.prp2, APST_BYTES, |d| {
                for n in 0..APST_ENTRIES {
                    let e = &d[n * 8..n * 8 + 8];
                    let v = u32::from_le_bytes([e[0], e[1], e[2], e[3]]);
                    let itps = ((v >> 3) & 0x1F) as u8;
                    if v & 7 != 0 || e[4..8].iter().any(|&b| b != 0) {
                        return Err(NvmeStatus::INVALID_FIELD); // reserved bits
                    }
                    if itps != 0 && (itps > NPSS || itps as usize <= n) {
                        return Err(NvmeStatus::INVALID_FIELD);
                    }
                }
                Ok(parse_apst_array(d))
            })
            .await;
        let t = match parsed {
            Ok(Ok(t)) => t,
            Ok(Err(s)) | Err(s) => return (s, 0),
        };
        let p = &self.nvme.ps;
        let now = now_ns();
        p.settle(now);
        let mut tab = p.table.borrow_mut();
        tab.copy_from_slice(&t);
        drop(tab);
        p.apste.set(cmd.cdw11 & 1 != 0);
        p.since.set(now); // the dwell timer restarts
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) async fn admin_get_apst_cmd(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let sel = (cmd.cdw10 >> 8) & 7;
        let p = &self.nvme.ps;
        let (en, t): (bool, [ApstEntry; APST_ENTRIES]) = match sel {
            0 => (p.apste.get(), *p.table.borrow()),
            1 | 2 => (false, [ApstEntry::default(); APST_ENTRIES]),
            3 => return (NvmeStatus::SUCCESS, 0b10), // changeable, not saveable
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        let r = self
            .admin_page_out(cmd.prp1, cmd.prp2, |w| {
                w.skip(APST_BYTES);
                write_apst_table(&t, w.raw());
                Ok(())
            })
            .await;
        match r {
            Ok(()) => (NvmeStatus::SUCCESS, u32::from(en)),
            Err(s) => (s, 0),
        }
    }
}
