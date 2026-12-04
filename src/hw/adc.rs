//! Temperature sensing with an ADC.
//!
//! [`Ssd::adc_temp_task`] samples an [`AdcChannel`] every [`ADC_SAMPLE_NS`], turns the codes into kelvin and
//! feeds the NVMe temperature reporting:
//!
//! * per update: [`ADC_OVERSAMPLE`] conversions, the lowest and highest dropped (spike rejection), the rest
//!   averaged; a moving average over [`ADC_SMOOTH`] updates on top;
//! * the result is the Composite Temperature and Temperature Sensor 1 in the SMART log, is compared with the
//!   over / under temperature thresholds (Set Features 04h) and can raise the temperature Async Event;
//! * the SMART *Warning Composite Temperature Time* and *Critical Composite Temperature Time* counters
//!   accumulate while the temperature is in their range;
//! * a sensor that reads at a rail (short / open), is implausible, or fails to convert
//!   [`ADC_FAULT_LIMIT`] updates in a row is declared faulty and ignored: the temperature falls back to the
//!   load model (as when no ADC task runs) until good readings return.  A reading older than
//!   [`ADC_STALE_NS`] is ignored the same way.
//!
//! Two sensors are modelled ([`TempSensor`]): the RP2350 on-die diode and an NTC thermistor
//! (Beta equation) in a resistor divider.
//!
//! The trait matches the shape of Embassy HAL ADCs (`embassy_rp::adc::Adc::read(&mut channel).await`);
//! with a real HAL (untested here: no network, no board):
//!
//! ```ignore
//! struct DieTemp { adc: embassy_rp::adc::Adc<'static, embassy_rp::adc::Async>, ch: embassy_rp::adc::Channel<'static> }
//! impl AdcChannel for DieTemp {
//!     async fn read(&mut self) -> Result<u16, AdcError> {
//!         self.adc.read(&mut self.ch).await.map_err(|_| AdcError)
//!     }
//! }
//! // ch = Channel::new_temp_sensor(p.ADC_TEMP_SENSOR);
//! // spawn a #[embassy_executor::task] that calls ssd.adc_temp_task(DieTemp{..}, AdcConfig::rp2350_die(3300)).await
//! // (executor tasks cannot be generic, so write the task with your concrete channel type)
//! ```

#[cfg(feature = "host")]
use alloc::rc::Rc;
use core::cell::{Cell, RefCell};
use core::convert::Infallible;
#[cfg(feature = "host")]
use core::future::Future;

#[cfg(feature = "host")]
use embassy_futures::select::{select, Either};

use crate::config::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns};

/// A conversion failed (HAL error, timeout).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdcError;

impl core::fmt::Display for AdcError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("ADC conversion failed")
    }
}

#[cfg(feature = "std")]
impl std::error::Error for AdcError {}

/// One ADC input.  `read` returns a raw code, `0..codes`.
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait AdcChannel {
    async fn read(&mut self) -> Result<u16, AdcError>;
}

/// What is connected to the ADC.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TempSensor {
    /// RP2350 on-die diode: `T[C] = 27 - (V - 0.706) / 0.001721`.
    DieDiode { vref_mv: u32 },
    /// NTC thermistor with a fixed resistor, Beta model `1/T = 1/T0 + ln(R/R0)/B`.
    /// `ntc_low_side`: the thermistor is between the ADC pin and ground (fixed resistor to Vref);
    /// otherwise the thermistor is on the Vref side.
    Ntc { r_fixed_ohm: u32, r0_ohm: u32, t0_mk: u32, beta: u32, ntc_low_side: bool },
}

/// Sensor, ADC resolution and calibration trim.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdcConfig {
    pub sensor: TempSensor,
    /// Number of codes (4096 for a 12 bit ADC).
    pub codes: u32,
    /// Added to every reading, millikelvin (one point calibration).
    pub trim_mk: i32,
}

impl AdcConfig {
    /// The RP2350's on-die sensor (ADC channel 4) on its 12-bit ADC.
    #[must_use]
    pub fn rp2350_die(vref_mv: u32) -> Self {
        AdcConfig { sensor: TempSensor::DieDiode { vref_mv }, codes: 4096, trim_mk: 0 }
    }

    /// 10 k NTC (B = 3950, 25 C) against a 10 k resistor, thermistor on the low side.
    #[must_use]
    pub fn ntc_10k() -> Self {
        AdcConfig {
            sensor: TempSensor::Ntc { r_fixed_ohm: 10_000, r0_ohm: 10_000, t0_mk: 298_150, beta: 3950, ntc_low_side: true },
            codes: 4096,
            trim_mk: 0,
        }
    }

    /// Code (fractional, after averaging) to kelvin; `None` when the code is at a rail (the sensor is
    /// shorted or open) or the result is not a plausible temperature.
    #[must_use]
    pub fn code_to_kelvin(&self, code: f64) -> Option<f64> {
        let codes = f64::from(self.codes);
        let m = f64::from(ADC_RAIL_MARGIN);
        if code < m || code > codes - 1.0 - m {
            return None;
        }
        let k = self.formula(code);
        if (ADC_TEMP_MIN_K..=ADC_TEMP_MAX_K).contains(&k) {
            Some(k)
        } else {
            None
        }
    }

    /// Inverse of [`code_to_kelvin`](Self::code_to_kelvin) (bisection; both sensors are monotonic).
    #[must_use]
    pub fn kelvin_to_code(&self, k: f64) -> f64 {
        let (mut lo, mut hi) = (f64::from(ADC_RAIL_MARGIN), f64::from(self.codes) - 1.0 - f64::from(ADC_RAIL_MARGIN));
        let f = |c: f64| self.formula(c);
        let rising = f(hi) > f(lo);
        for _ in 0..50 {
            let mid = (lo + hi) / 2.0;
            if (f(mid) < k) == rising {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (lo + hi) / 2.0
    }

    /// The sensor equation, without the rail and plausibility checks.
    fn formula(&self, code: f64) -> f64 {
        let codes = f64::from(self.codes);
        let k = match self.sensor {
            TempSensor::DieDiode { vref_mv } => {
                let v = code * f64::from(vref_mv) / 1000.0 / codes;
                273.15 + 27.0 - (v - 0.706) / 0.001721
            }
            TempSensor::Ntc { r_fixed_ohm, r0_ohm, t0_mk, beta, ntc_low_side } => {
                let rf = f64::from(r_fixed_ohm);
                let r = if ntc_low_side { rf * code / (codes - code) } else { rf * (codes - code) / code };
                1.0 / (1.0 / (f64::from(t0_mk) / 1000.0) + ln(r / f64::from(r0_ohm)) / f64::from(beta))
            }
        };
        k + f64::from(self.trim_mk) / 1000.0
    }
}

/// Natural logarithm (no libm in `no_std`): exponent split plus an atanh series.
pub(crate) fn ln(x: f64) -> f64 {
    if x <= 0.0 {
        return f64::NEG_INFINITY;
    }
    let bits = x.to_bits();
    let mut e = ((bits >> 52) & 0x7FF) as i64 - 1023;
    let mut m = f64::from_bits((bits & 0x000F_FFFF_FFFF_FFFF) | (1023u64 << 52)); // [1, 2)
    if m > core::f64::consts::SQRT_2 {
        m /= 2.0;
        e += 1;
    }
    let s = (m - 1.0) / (m + 1.0);
    let s2 = s * s;
    let mut term = s;
    let mut sum = 0.0;
    let mut k = 1.0;
    for _ in 0..8 {
        sum += term / k;
        term *= s2;
        k += 2.0;
    }
    e as f64 * core::f64::consts::LN_2 + 2.0 * sum
}

/// Counters of the sensing task.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AdcStats {
    /// Temperature updates produced.
    pub updates: u64,
    /// Conversions that failed.
    pub read_errors: u64,
    /// Updates discarded because the code was at a rail.
    pub rail_faults: u64,
    /// Updates discarded as implausible or for too few good conversions.
    pub bad_updates: u64,
    /// Times the sensor was declared faulty.
    pub fault_events: u64,
    /// Last averaged code, rounded.
    pub last_code: u16,
}

struct Inner {
    window: [f64; ADC_SMOOTH],
    filled: usize,
    next: usize,
    /// Last published temperature and when.
    last: Option<(u16, u64)>,
    bad_run: u32,
    faulted: bool,
    stats: AdcStats,
}

/// Firmware side state of the temperature sensing.
pub struct AdcState {
    inner: RefCell<Inner>,
    running: Cell<bool>,
}

impl core::fmt::Debug for AdcState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("AdcState").finish_non_exhaustive()
    }
}

impl Default for AdcState {
    fn default() -> Self {
        Self::new()
    }
}

impl AdcState {
    #[must_use]
    pub fn new() -> Self {
        AdcState {
            inner: RefCell::new(Inner {
                window: [0.0; ADC_SMOOTH],
                filled: 0,
                next: 0,
                last: None,
                bad_run: 0,
                faulted: false,
                stats: AdcStats::default(),
            }),
            running: Cell::new(false),
        }
    }

    /// The filtered temperature, when there is a recent one and the sensor is healthy.
    pub(crate) fn fresh_k(&self) -> Option<u16> {
        let i = self.inner.borrow();
        match i.last {
            Some((k, t)) if !i.faulted && now_ns().saturating_sub(t) <= ADC_STALE_NS => Some(k),
            _ => None,
        }
    }

    fn good(&self, code: u16, k: f64) {
        let mut i = self.inner.borrow_mut();
        let n = i.next;
        i.window[n] = k;
        i.next = (n + 1) % ADC_SMOOTH;
        i.filled = (i.filled + 1).min(ADC_SMOOTH);
        let avg = i.window[..i.filled].iter().sum::<f64>() / i.filled as f64;
        i.last = Some(((avg + 0.5) as u16, now_ns()));
        i.bad_run = 0;
        i.faulted = false;
        i.stats.updates += 1;
        i.stats.last_code = code;
    }

    fn bad(&self, rail: bool) {
        let mut i = self.inner.borrow_mut();
        if rail {
            i.stats.rail_faults += 1;
        } else {
            i.stats.bad_updates += 1;
        }
        i.bad_run += 1;
        if i.bad_run >= ADC_FAULT_LIMIT && !i.faulted {
            i.faulted = true;
            i.filled = 0; // restart the filter when good readings return
            i.next = 0;
            i.stats.fault_events += 1;
        }
    }

    fn read_error(&self) {
        self.inner.borrow_mut().stats.read_errors += 1;
    }
}

impl Ssd {
    /// Sample `adc` forever and publish the temperature.
    pub async fn adc_temp_task<A: AdcChannel>(&self, mut adc: A, cfg: AdcConfig) -> Infallible {
        self.adc_loop(&mut adc, cfg).await
    }

    /// [`adc_temp_task`](Self::adc_temp_task) on a borrowed channel (so a supervisor can get it back).
    pub async fn adc_loop<A: AdcChannel>(&self, adc: &mut A, cfg: AdcConfig) -> Infallible {
        self.adc.running.set(true);
        let mut prev = now_ns();
        loop {
            let t0 = now_ns();
            let mut codes = [0u16; ADC_OVERSAMPLE];
            let mut n = 0;
            for _ in 0..ADC_OVERSAMPLE {
                match adc.read().await {
                    Ok(c) => {
                        codes[n] = c;
                        n += 1;
                    }
                    Err(_) => self.adc.read_error(),
                }
            }
            if n < ADC_OVERSAMPLE / 2 {
                self.adc.bad(false);
            } else {
                let c = &mut codes[..n];
                c.sort_unstable();
                let kept = if n >= 4 { &c[1..n - 1] } else { &c[..] }; // drop the extremes
                let avg = kept.iter().map(|&v| f64::from(v)).sum::<f64>() / kept.len() as f64;
                match cfg.code_to_kelvin(avg) {
                    Some(k) => self.adc.good((avg + 0.5) as u16, k),
                    None => {
                        let codes_f = f64::from(cfg.codes);
                        let rail = avg < f64::from(ADC_RAIL_MARGIN) || avg > codes_f - 1.0 - f64::from(ADC_RAIL_MARGIN);
                        self.adc.bad(rail);
                    }
                }
            }
            // time spent warm / hot, then re-evaluate the warnings (no I/O needed to notice)
            let dt = t0 - prev;
            prev = t0;
            self.account_temperature_time(dt);
            self.nvme_health_check();
            let used = now_ns() - t0;
            sleep_ns(ADC_SAMPLE_NS.saturating_sub(used)).await;
        }
    }

    #[cfg(feature = "host")]
    /// [`drive`](Ssd::drive) with the temperature sensing running alongside.
    pub async fn drive_with_adc<A: AdcChannel, F: Future>(&self, adc: A, cfg: AdcConfig, body: F) -> F::Output {
        self.drive(async {
            match select(self.adc_temp_task(adc, cfg), body).await {
                Either::First(never) => match never {},
                Either::Second(v) => v,
            }
        })
        .await
    }

    /// The filtered ADC temperature (kelvin), `None` without a recent healthy reading.
    pub fn adc_temperature(&self) -> Option<u16> {
        self.adc.fresh_k()
    }

    /// Whether the sensor is currently declared faulty.
    pub fn adc_faulted(&self) -> bool {
        self.adc.inner.borrow().faulted
    }

    pub fn adc_stats(&self) -> AdcStats {
        self.adc.inner.borrow().stats
    }
}

// ---- simulated ADC ------------------------------------------------------------------------------------------

#[cfg(feature = "host")]
struct SimInner {
    cfg: AdcConfig,
    kelvin: f64,
    noise: u32,
    stuck: Option<u16>,
    fail: bool,
    once: Option<u16>,
    /// The noise's random stream (reproducible).
    rng: crate::crypto::rng::SimRng,
    reads: u64,
}

#[cfg(feature = "host")]
impl core::fmt::Debug for SimInner {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SimInner").finish_non_exhaustive()
    }
}

#[cfg(feature = "host")]
/// An ADC channel for tests and simulation.  Clones share state, so a test keeps one to change the
/// "physical" temperature and inject faults while the task owns another.
#[derive(Clone, Debug)]
pub struct SimAdc(Rc<RefCell<SimInner>>);

#[cfg(feature = "host")]
impl SimAdc {
    #[must_use]
    pub fn new(cfg: AdcConfig, kelvin: f64) -> Self {
        SimAdc(Rc::new(RefCell::new(SimInner { cfg, kelvin, noise: 0, stuck: None, fail: false, once: None, rng: crate::crypto::rng::SimRng::new(0x1234_5678), reads: 0 })))
    }

    pub fn set_kelvin(&self, k: f64) {
        self.0.borrow_mut().kelvin = k;
    }

    /// Peak noise in codes (uniform, deterministic).
    pub fn set_noise(&self, codes: u32) {
        self.0.borrow_mut().noise = codes;
    }

    /// Return this code regardless of the temperature (0 or the top code = shorted / open sensor).
    pub fn set_stuck(&self, code: Option<u16>) {
        self.0.borrow_mut().stuck = code;
    }

    /// Make conversions fail.
    pub fn set_fail(&self, fail: bool) {
        self.0.borrow_mut().fail = fail;
    }

    /// The next conversion returns `code` (a glitch).
    pub fn inject_once(&self, code: u16) {
        self.0.borrow_mut().once = Some(code);
    }

    #[must_use]
    pub fn reads(&self) -> u64 {
        self.0.borrow().reads
    }
}

#[cfg(feature = "host")]
impl AdcChannel for SimAdc {
    async fn read(&mut self) -> Result<u16, AdcError> {
        let mut s = self.0.borrow_mut();
        s.reads += 1;
        if s.fail {
            return Err(AdcError);
        }
        if let Some(c) = s.once.take() {
            return Ok(c);
        }
        if let Some(c) = s.stuck {
            return Ok(c);
        }
        let peak = s.noise;
        let noise = if peak == 0 { 0.0 } else { s.rng.below(2 * u64::from(peak) + 1) as f64 - f64::from(peak) };
        let code = s.cfg.kelvin_to_code(s.kelvin) + noise;
        Ok((code + 0.5).max(0.0).min(f64::from(s.cfg.codes) - 1.0) as u16)
    }
}
