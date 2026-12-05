//! Power Measurement (Base 2.3 section 8.1.19.1): Feature 25h starts and stops the collection of interval power measurements,
//! log page 25h reports them (the average, the maximum, a histogram in 250 mW bins).
//!
//! * The state is global to the NVM subsystem and survives controller resets and power cycles (Figure 297).  A power cycle while
//!   measuring makes the set non-contiguous (NCPDF).
//! * The power is **estimated** (EPF = 1): each power state's maximum power (Identify Controller power state descriptors),
//!   weighted by the time the controller spent in it.  Measurements are taken lazily, one per whole second elapsed, whenever the
//!   feature or the log is used; a second's value is the residency-weighted average over the seconds taken together.
//! * Only power measurement type 0h (NVM subsystem total power) exists; a Stop Measurement Time of any length is accepted (MSMT 0).
//! * Identify Controller: CTRATT bit 21 (PMS) and IPMSR (bytes 393:392) = 1 second (100 × 10 ms).

use core::cell::Cell;

use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;

pub const FID_POWER_MEASUREMENT: u8 = 0x25;
/// Identify Controller CTRATT bit 21: Power Measurement Support.
pub const CTRATT_PMS: u32 = 1 << 21;
/// Identify Controller IPMSR: Sample Rate Scale 5h (10 ms) in bits 15:8, value 100: one second.
pub const IPMSR: u16 = 5 << 8 | 100;
/// Power Histogram Bin Size in milliwatts (fixed by the specification).
pub const BIN_MW: u32 = 250;
/// Number of Power Histogram Descriptors Supported: 0 to 9.75 W, above the highest power state (9 W).
pub const NPHDS: usize = 40;
/// Power Histogram Descriptor Size.
pub const PHDS: usize = 8;
/// Power Scale 10b: 0.01 W.
const SCALE_CW: u32 = 2 << 16;
const SEC: u64 = 1_000_000_000;

/// What the Power Measurement log reports, and the collection cursor.
#[derive(Clone, Copy, Debug)]
pub struct PwrMeas {
    pme: bool,
    pmgn: u8,
    /// PME has been set at least once (since manufacture).
    ever: bool,
    ncpdf: bool,
    pmc: u32,
    sum_mw: u64,
    max_mw: u32,
    max_ns: u64,
    hist: [u32; NPHDS],
    over: u32,
    /// Virtual time collection stops at (0: no stop time).
    stop_at: u64,
    /// When PME last went from 1 to 0.
    stopped_ns: u64,
    /// Measurements are taken up to here.
    cursor: u64,
    /// The controller's power state residency at `cursor`.
    snap: [u64; crate::power::PS_COUNT],
}

impl Default for PwrMeas {
    fn default() -> Self {
        PwrMeas { pme: false, pmgn: 0, ever: false, ncpdf: false, pmc: 0, sum_mw: 0, max_mw: 0, max_ns: 0, hist: [0; NPHDS], over: 0, stop_at: 0, stopped_ns: 0, cursor: 0, snap: [0; crate::power::PS_COUNT] }
    }
}

/// The subsystem's Power Measurement state.
#[derive(Debug, Default)]
pub struct PwrMeasState(Cell<PwrMeas>);

impl PwrMeasState {
    /// For a power cycle.
    pub(crate) fn persist(&self) -> PwrMeas {
        self.0.get()
    }

    /// After a power cycle: the record is kept; a collection in progress goes on, but the set is no longer contiguous.
    pub(crate) fn restore(&self, mut p: PwrMeas, residency: [u64; crate::power::PS_COUNT]) {
        if p.pme {
            p.ncpdf = true;
            p.cursor = now_ns();
            p.snap = residency;
            p.stop_at = 0; // the timer does not survive the power loss either
        }
        self.0.set(p);
    }
}

impl Ssd {
    /// Take the whole seconds elapsed since the last measurement, and stop at the stop time.
    fn pm_catch_up(&self) -> PwrMeas {
        let mut p = self.sub.pwr.0.get();
        if !p.pme {
            return p;
        }
        let now = now_ns();
        let end = if p.stop_at != 0 { now.min(p.stop_at) } else { now };
        let n = end.saturating_sub(p.cursor) / SEC;
        if n > 0 {
            let res = self.power_stats().residency_ns;
            let (mut t, mut e) = (0u128, 0u128);
            for (i, d) in crate::power::POWER_STATES.iter().enumerate() {
                let dt = u128::from(res[i].saturating_sub(p.snap[i]));
                t += dt;
                e += dt * u128::from(d.mp_cw) * 10;
            }
            let cur = crate::power::POWER_STATES[usize::from(self.power_stats().state).min(crate::power::PS_COUNT - 1)].mp_cw;
            let mw = e.checked_div(t).map_or(u32::from(cur) * 10, |v| v as u32);
            p.pmc = p.pmc.saturating_add(n.min(u64::from(u32::MAX)) as u32);
            p.sum_mw += u64::from(mw) * n;
            if mw > p.max_mw || p.max_ns == 0 {
                p.max_mw = mw;
                p.max_ns = p.cursor + SEC;
            }
            match p.hist.get_mut((mw / BIN_MW) as usize) {
                Some(h) => *h = h.saturating_add(n as u32),
                None => p.over = p.over.saturating_add(n as u32),
            }
            p.cursor += n * SEC;
            p.snap = res;
        }
        if p.stop_at != 0 && now >= p.stop_at {
            p.pme = false;
            p.stopped_ns = p.stop_at;
            p.stop_at = 0;
        }
        self.sub.pwr.0.set(p);
        p
    }

    /// Set Features 25h: ACT (CDW11 3:0) 0 stop, 1 start; PMTS (7:4) must be 0h; SMT (31:16) minutes, 0 none.
    pub(crate) fn pm_set(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let mut p = self.pm_catch_up();
        let now = now_ns();
        match cmd.cdw11 & 0xF {
            0 => {
                if p.pme {
                    p.pme = false;
                    p.stop_at = 0;
                    p.stopped_ns = now;
                }
            }
            1 => {
                if cmd.cdw11 >> 4 & 0xF != 0 {
                    return (NvmeStatus::INVALID_FIELD, 0); // only NVM subsystem total power
                }
                let smt = u64::from(cmd.cdw11 >> 16);
                p = PwrMeas {
                    pme: true,
                    pmgn: p.pmgn.wrapping_add(1),
                    ever: true,
                    stopped_ns: p.stopped_ns,
                    cursor: now,
                    snap: self.power_stats().residency_ns,
                    stop_at: if smt == 0 { 0 } else { now + smt * 60 * SEC },
                    ..PwrMeas::default()
                };
            }
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        }
        self.sub.pwr.0.set(p);
        (NvmeStatus::SUCCESS, 0)
    }

    /// Get Features 25h (Figure 456): SMTR (31:16), PMGN (15:8), PME (0).  The default and saved values are 0; it is changeable.
    pub(crate) fn pm_get(&self, sel: u8) -> (NvmeStatus, u32) {
        match sel {
            0 => {
                let p = self.pm_catch_up();
                (NvmeStatus::SUCCESS, u32::from(smtr(&p)) << 16 | u32::from(p.pmgn) << 8 | u32::from(p.pme))
            }
            1 | 2 => (NvmeStatus::SUCCESS, 0),
            3 => (NvmeStatus::SUCCESS, 0b100),
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    /// Log page 25h (Figure 297).
    pub(crate) fn write_power_measurement(&self, o: &mut [u8]) -> usize {
        let p = self.pm_catch_up();
        let nphd = if p.pmc == 0 { 0 } else { p.hist.iter().rposition(|&c| c != 0).map_or(0, |i| i + 1) };
        let ts = |ns: u64| self.nvme.ts.ms_at(ns) & ((1 << 48) - 1);
        o[0] = 0; // VER
        o[1] = p.pmgn;
        // PMA: PMT 0h (total power), PHDO, EPF (estimated), NCPDF, PME
        let pma = u16::from(p.over != 0 && p.pmc != 0) << 4 | 1 << 2 | u16::from(p.ncpdf && p.pmc != 0) << 1 | u16::from(p.pme);
        put_u16(o, 2, pma);
        let sze = 64 + nphd * PHDS;
        put_u32(o, 4, sze as u32);
        put_u32(o, 8, p.pmc);
        put_u16(o, 12, nphd as u16);
        put_u16(o, 14, smtr(&p));
        if p.ever && !p.pme && p.stopped_ns != 0 {
            put_u64(o, 16, ts(p.stopped_ns)); // SMTS
        }
        put_u16(o, 24, PHDS as u16);
        put_u16(o, 26, BIN_MW as u16);
        put_u16(o, 28, NPHDS as u16);
        put_u16(o, 30, 0); // VSS
        if p.over != 0 && p.pmc != 0 {
            put_u32(o, 32, p.over); // PHDOC
        }
        if p.pmc != 0 {
            put_u32(o, 40, SCALE_CW | (p.sum_mw / u64::from(p.pmc) / 10) as u32); // AIPWR
            put_u32(o, 44, SCALE_CW | (p.max_mw / 10)); // MIPWR
            // MIPWRT stays 0: MIPWRTS is clear
        }
        o[56] = 255; // IPWRPE: not reported
        for (i, &c) in p.hist.iter().take(nphd).enumerate() {
            put_u32(o, 64 + PHDS * i, c);
            put_u32(o, 64 + PHDS * i + 4, SCALE_CW | (i as u32 * BIN_MW / 10));
        }
        sze
    }
}

/// Stop Measurement Time Remaining in minutes (rounded up), 0 when not measuring or no stop time.
fn smtr(p: &PwrMeas) -> u16 {
    if !p.pme || p.stop_at == 0 {
        return 0;
    }
    (p.stop_at.saturating_sub(now_ns()).div_ceil(60 * SEC)).min(0xFFFF) as u16
}
