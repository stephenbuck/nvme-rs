//! Thermal management: Host Controlled Thermal Management (Set / Get Features 10h) and firmware throttling.
//!
//! * **HCTM** (`FID 10h`, `CDW11` = TMT1 in 31:16, TMT2 in 15:0, kelvin, 0 = that level off).  Each non-zero value must be
//!   within `MNTMT..=MXTMT` (Identify Controller bytes 324..327; HCTMA bit 0 at byte 322 says the feature exists) and, when
//!   both are set, TMT1 < TMT2.  Not saveable; a controller reset clears it.
//! * **Levels**: the host level is 2 when the composite temperature is at or above TMT2, 1 at or above TMT1, else 0.  The
//!   controller additionally throttles on its own at WCTEMP (level 1) and CCTEMP (level 2).  The throttle level is the
//!   larger of the two.
//! * **Throttling** is a per-command penalty on the single firmware core, `PENALTY_NS[level]` (0, 25 us, 100 us), added to
//!   each command's fetch time, so a throttled drive's IOPS drop and latency rises; large transfers are hit less than
//!   small ones, which a real bandwidth throttle would not do.
//! * **Accounting** (SMART log, bytes 216..232): the number of times the host level rose to TMT1 and to TMT2 (a jump from
//!   0 to 2 counts for both) and the total seconds spent at or above each.  Temperature is sampled when a command is
//!   processed or the log is read, and the sample is taken to hold since the previous one, so a short excursion between
//!   two samples is not seen.
//!
//! All of this is a model of this crate's own; the SMART field offsets and Identify bytes are from memory and unverified.

use core::cell::Cell;

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;

pub const FID_HCTM: u8 = 0x10;
pub const MNTMT: u16 = 273;
pub const MXTMT: u16 = 393;
pub const PENALTY_NS: [u64; 3] = [0, crate::config::model(25_000), crate::config::model(100_000)];

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ThermalStats {
    /// Host controlled level now (0, 1, 2) and the throttle level in force.
    pub host_level: u8,
    pub throttle_level: u8,
    pub tmt1_count: u32,
    pub tmt2_count: u32,
    pub tmt1_ns: u64,
    pub tmt2_ns: u64,
    /// Commands that paid a penalty, by throttle level (index 0 unused).
    pub throttled: [u64; 3],
}

pub struct ThermalState {
    last_ns: Cell<u64>,
    stats: Cell<ThermalStats>,
}

impl ThermalState {
    pub fn new() -> Self {
        ThermalState { last_ns: Cell::new(0), stats: Cell::new(ThermalStats::default()) }
    }
    pub(crate) fn reset(&self) {
        self.last_ns.set(now_ns());
        let s = self.stats.get();
        self.stats.set(ThermalStats { tmt1_count: s.tmt1_count, tmt2_count: s.tmt2_count, tmt1_ns: s.tmt1_ns, tmt2_ns: s.tmt2_ns, throttled: s.throttled, ..Default::default() });
    }
}

impl Default for ThermalState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    fn host_level_for(&self, t: u16) -> u8 {
        let h = self.nvme.features.borrow().hctm;
        let (t1, t2) = ((h >> 16) as u16, (h & 0xFFFF) as u16);
        if t2 != 0 && t >= t2 {
            2
        } else if t1 != 0 && t >= t1 {
            1
        } else {
            0
        }
    }

    /// Sample the temperature now: account the time since the last sample at the previous level, count transitions.
    pub(crate) fn thermal_tick(&self) -> ThermalStats {
        let th = &self.nvme.thermal;
        let now = now_ns();
        let dt = now.saturating_sub(th.last_ns.replace(now));
        let t = self.temperature_k();
        let mut s = th.stats.get();
        if s.host_level >= 1 {
            s.tmt1_ns += dt;
        }
        if s.host_level == 2 {
            s.tmt2_ns += dt;
        }
        let new = self.host_level_for(t);
        if new >= 1 && s.host_level == 0 {
            s.tmt1_count += 1;
        }
        if new == 2 && s.host_level < 2 {
            s.tmt2_count += 1;
        }
        s.host_level = new;
        let auto = if t >= TEMP_CRIT_K {
            2
        } else if t >= TEMP_WARN_K {
            1
        } else {
            0
        };
        s.throttle_level = new.max(auto);
        th.stats.set(s);
        s
    }

    /// Per-command throttle penalty (ns) for a command about to be fetched.
    pub(crate) fn thermal_penalty_ns(&self) -> u64 {
        let s = self.thermal_tick();
        if s.throttle_level == 0 {
            return 0;
        }
        let mut s = s;
        s.throttled[s.throttle_level as usize] += 1;
        self.nvme.thermal.stats.set(s);
        PENALTY_NS[s.throttle_level as usize]
    }

    pub(crate) fn admin_set_hctm(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let (t1, t2) = ((cmd.cdw11 >> 16) as u16, (cmd.cdw11 & 0xFFFF) as u16);
        let in_range = |t: u16| t == 0 || (MNTMT..=MXTMT).contains(&t);
        if !in_range(t1) || !in_range(t2) || (t1 != 0 && t2 != 0 && t1 >= t2) {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        self.thermal_tick(); // account up to now with the old thresholds
        self.nvme.features.borrow_mut().hctm = cmd.cdw11;
        self.thermal_tick(); // and see whether the new ones change the level
        (NvmeStatus::SUCCESS, 0)
    }

    /// Thermal accounting as of now.
    pub fn thermal_stats(&self) -> ThermalStats {
        self.thermal_tick()
    }

    #[cfg(feature = "host")]
    /// Set the host thermal management temperatures (kelvin, 0 = off).
    pub async fn set_hctm(&self, tmt1: u16, tmt2: u16) -> NvmeStatus {
        self.set_feature(FID_HCTM, (tmt1 as u32) << 16 | tmt2 as u32).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_hctm(&self) -> Result<(u16, u16), NvmeStatus> {
        let c = self.get_feature(FID_HCTM).await;
        if c.status.is_success() { Ok(((c.dw0 >> 16) as u16, c.dw0 as u16)) } else { Err(c.status) }
    }
}
