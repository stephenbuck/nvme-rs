//! ADC temperature sensing: sensor conversions, filtering, SMART / threshold / event integration,
//! fault handling, temperature time counters.
//!
//! Run:  cargo test --release --features sim --test adc_tests

use std::future::Future;

use embassy_time::Timer;
use ssd_dma_fw_embassy::adc::*;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{sim, AdminCmd, Ssd};

fn run<R>(ssd: &Ssd, adc: &SimAdc, cfg: AdcConfig, body: impl Future<Output = R>) -> R {
    sim::run(ssd.drive_with_adc(adc.clone(), cfg, body))
}

fn die() -> AdcConfig {
    AdcConfig::rp2040_die(3300)
}

/// Async event DW0: type | info << 8 | log page << 16.
fn event_dw0(etype: u8, info: u8, lid: u8) -> u32 {
    etype as u32 | ((info as u32) << 8) | ((lid as u32) << 16)
}

async fn wait_ms(ms: u64) {
    Timer::after_millis(ms).await;
}

// ---- conversions -----------------------------------------------------------------------------------------

#[test]
fn conversions() {
    // die diode: 0.706 V = 27 C
    let d = die();
    let code = 0.706 / 3.3 * 4096.0;
    assert!((d.code_to_kelvin(code).unwrap() - 300.15).abs() < 0.01);
    // 1.721 mV per degree: about 2.14 codes per kelvin, hotter = lower code
    assert!(d.code_to_kelvin(code - 2.14).unwrap() > 301.1);
    // NTC 10 k at 25 C: half scale on both divider orientations
    let n = AdcConfig::ntc_10k();
    assert!((n.code_to_kelvin(2048.0).unwrap() - 298.15).abs() < 0.01);
    let high = AdcConfig { sensor: TempSensor::Ntc { r_fixed_ohm: 10_000, r0_ohm: 10_000, t0_mk: 298_150, beta: 3950, ntc_low_side: false }, ..n };
    assert!((high.code_to_kelvin(2048.0).unwrap() - 298.15).abs() < 0.01);
    assert!(n.code_to_kelvin(2500.0).unwrap() < 298.15 && high.code_to_kelvin(2500.0).unwrap() > 298.15); // opposite slopes
    // Beta model at 50 C: R = 10k * exp(3950 (1/323.15 - 1/298.15)) = 3.588 k
    let code50 = 4096.0 * 3588.0 / (3588.0 + 10_000.0);
    assert!((n.code_to_kelvin(code50).unwrap() - 323.15).abs() < 0.3);
    // reference points computed independently (python): exercises ln over several decades
    for (code, k) in [(3156.994, 273.15), (267.075, 373.15), (3741.014, 253.15)] {
        let got = n.code_to_kelvin(code).unwrap();
        assert!((got - k).abs() < 0.01, "{code}: {got} vs {k}");
    }
    // trim
    let t = AdcConfig { trim_mk: -1500, ..n };
    assert!((t.code_to_kelvin(2048.0).unwrap() - 296.65).abs() < 0.01);
    // rails and implausible values
    for c in [0.0, 5.0, 4095.0, 4085.0] {
        assert_eq!(n.code_to_kelvin(c), None);
        assert_eq!(d.code_to_kelvin(c), None);
    }
    assert_eq!(n.code_to_kelvin(20.0), None); // a few ohms: far above 450 K
    // inverse, over the useful range, both sensors, both slopes
    for cfg in [d, n, high] {
        for k in (250..=400).step_by(5) {
            let c = cfg.kelvin_to_code(k as f64);
            if let Some(back) = cfg.code_to_kelvin(c) {
                assert!((back - k as f64).abs() < 1e-6, "{cfg:?} {k}");
            } else {
                assert!(!(270..=380).contains(&k), "{cfg:?}: {k} K should be inside the range");
            }
        }
    }
}

// ---- end to end -----------------------------------------------------------------------------------------

#[test]
fn follows_the_sensor() {
    let ssd = Ssd::new();
    let adc = SimAdc::new(die(), 320.0);
    run(&ssd, &adc, die(), async {
        // before the first update there is nothing measured: the load model applies
        assert_eq!(ssd.adc_temperature(), None);
        let s = ssd.smart_log(true).await.unwrap();
        assert!((TEMP_BASE_K..=TEMP_BASE_K + 20).contains(&s.temperature_k));

        wait_ms(500).await;
        let t = ssd.adc_temperature().unwrap();
        assert!((319..=321).contains(&t), "{t}");
        let s = ssd.smart_log(true).await.unwrap();
        assert_eq!(s.temperature_k, t);
        let raw = ssd.get_log_page(LID_SMART, 512, true).await.unwrap();
        assert_eq!(u16::from_le_bytes([raw[200], raw[201]]), t); // sensor 1 = composite
        assert!(ssd.adc_stats().updates >= 4);

        // a change shows up within the smoothing window
        adc.set_kelvin(340.0);
        wait_ms(800).await;
        assert!((339..=341).contains(&ssd.adc_temperature().unwrap()));
        // the measurement is not the load model: commands in flight do not change it
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(0, 1, hb).await, ssd_dma_fw_embassy::Status::Success);
        assert!((339..=341).contains(&ssd.smart_log(true).await.unwrap().temperature_k));
        // the test override still wins, and releasing it returns to the measurement
        ssd.nvme_set_temperature(Some(300));
        assert_eq!(ssd.smart_log(true).await.unwrap().temperature_k, 300);
        ssd.nvme_set_temperature(None);
        assert!((339..=341).contains(&ssd.smart_log(true).await.unwrap().temperature_k));
    });
    // sampling cadence: 8 conversions per 100 ms update
    let updates = ssd.adc_stats().updates;
    assert!((13..=15).contains(&updates), "{updates}");
    let reads = adc.reads();
    assert!(reads >= updates * ADC_OVERSAMPLE as u64 && reads <= (updates + 1) * ADC_OVERSAMPLE as u64, "{reads}");
}

#[test]
fn ntc_end_to_end() {
    let ssd = Ssd::new();
    let cfg = AdcConfig::ntc_10k();
    let adc = SimAdc::new(cfg, 300.0);
    run(&ssd, &adc, cfg, async {
        wait_ms(600).await;
        let t = ssd.adc_temperature().unwrap();
        assert!((299..=301).contains(&t), "{t}");
    });
}

#[test]
fn noise_and_spikes_are_filtered() {
    let ssd = Ssd::new();
    // spikes: one wild conversion per update does not move the result (the extremes are dropped)
    let adc = SimAdc::new(die(), 330.0);
    run(&ssd, &adc, die(), async {
        wait_ms(500).await;
        let clean = ssd.adc_temperature().unwrap();
        let mut seen = Vec::new();
        for i in 0..20 {
            adc.inject_once(if i % 2 == 0 { 30 } else { 4000 });
            wait_ms(100).await;
            seen.push(ssd.adc_temperature().unwrap());
        }
        assert!(seen.iter().all(|&t| t == clean), "{clean} {seen:?}");
    });
    // noise of +-20 codes (about +-9 K per conversion) is averaged down
    let ssd = Ssd::new();
    let adc = SimAdc::new(die(), 330.0);
    adc.set_noise(20);
    run(&ssd, &adc, die(), async {
        wait_ms(1000).await;
        let mut lo = 999;
        let mut hi = 0;
        for _ in 0..30 {
            wait_ms(100).await;
            let t = ssd.adc_temperature().unwrap();
            lo = lo.min(t);
            hi = hi.max(t);
        }
        assert!(lo >= 327 && hi <= 333, "{lo}..{hi}");
    });
}

// ---- thresholds and events ----------------------------------------------------------------------------

#[test]
fn warning_event_without_any_io() {
    let ssd = Ssd::new();
    let adc = SimAdc::new(die(), 310.0);
    run(&ssd, &adc, die(), async {
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, CW_TEMPERATURE as u32).await.status.is_success());
        let aer = ssd.async_event_request().unwrap();
        wait_ms(500).await;
        assert_eq!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        assert_eq!(ssd.aer_outstanding(), 1);

        // overheating: the sampling task notices on its own
        adc.set_kelvin(350.0);
        let ev = ssd.admin_wait(aer).await;
        assert_eq!(ev.dw0, event_dw0(AET_SMART, AEI_SMART_TEMPERATURE, LID_SMART));
        assert_ne!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        assert!(ssd.smart_log(false).await.unwrap().critical_warning & CW_TEMPERATURE != 0);

        // hysteresis: 1 K inside the threshold the warning stays, 3 K inside it clears
        let thr = TEMP_WARN_K as f64;
        adc.set_kelvin(thr - 1.0);
        wait_ms(1000).await;
        assert_ne!(ssd.critical_warning() & CW_TEMPERATURE, 0, "flapping");
        adc.set_kelvin(thr - 3.0);
        wait_ms(1000).await;
        assert_eq!(ssd.critical_warning() & CW_TEMPERATURE, 0);
    });
}

#[test]
fn noise_at_the_threshold_raises_one_event_not_many() {
    let ssd = Ssd::new();
    let adc = SimAdc::new(die(), TEMP_WARN_K as f64 + 0.3);
    adc.set_noise(2); // +-1 K per conversion
    run(&ssd, &adc, die(), async {
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, CW_TEMPERATURE as u32).await.status.is_success());
        let a1 = ssd.async_event_request().unwrap();
        let a2 = ssd.async_event_request().unwrap();
        wait_ms(1000).await;
        // sitting on the threshold with noise: warning asserted once, never clears, exactly one event
        // (SMART events are masked until the log is read, so a second cannot be delivered anyway;
        //  the point is that the warning bit does not toggle)
        let mut toggles = 0;
        let mut last = ssd.critical_warning() & CW_TEMPERATURE;
        for _ in 0..100 {
            wait_ms(50).await;
            let now = ssd.critical_warning() & CW_TEMPERATURE;
            if now != last {
                toggles += 1;
            }
            last = now;
        }
        assert!(toggles <= 1, "{toggles}");
        let _ = ssd.admin_wait(a1).await;
        assert_eq!(ssd.aer_outstanding(), 1);
        let _ = a2;
    });
}

#[test]
fn per_sensor_over_and_under_thresholds() {
    let ssd = Ssd::new();
    let adc = SimAdc::new(die(), 300.0);
    run(&ssd, &adc, die(), async {
        wait_ms(500).await;
        let ssd = &ssd;
        let set = |v: u32| ssd.set_feature(FID_TEMP_THRESHOLD, v);
        let get = |tmpsel: u32, thsel: u32| {
            let mut c = AdminCmd::get_features(FID_TEMP_THRESHOLD, 0);
            c.cdw11 = (tmpsel << 16) | (thsel << 20);
            ssd.admin(c)
        };
        // defaults: over = WCTEMP on both, under = 0
        for s in 0..2 {
            assert_eq!(get(s, 0).await.dw0, TEMP_WARN_K as u32);
            assert_eq!(get(s, 1).await.dw0, 0);
        }
        // sensor 1's over threshold alone trips the warning; composite's is unchanged
        assert!(set(310 | (1 << 16)).await.status.is_success());
        assert_eq!(get(0, 0).await.dw0, TEMP_WARN_K as u32);
        assert_eq!(get(1, 0).await.dw0, 310);
        assert_eq!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        adc.set_kelvin(315.0);
        wait_ms(800).await;
        assert_ne!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        adc.set_kelvin(300.0);
        assert!(set(TEMP_WARN_K as u32 | (1 << 16)).await.status.is_success());
        wait_ms(800).await;
        assert_eq!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        // under-temperature: composite
        assert!(set(290 | (1 << 20)).await.status.is_success());
        assert_eq!(get(0, 1).await.dw0, 290);
        assert_eq!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        adc.set_kelvin(285.0);
        wait_ms(800).await;
        assert_ne!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        adc.set_kelvin(293.0);
        wait_ms(800).await;
        assert_eq!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        // invalid selectors
        assert_eq!(set(300 | (2 << 16)).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(set(300 | (2 << 20)).await.status, NvmeStatus::INVALID_FIELD);
        let mut c = AdminCmd::get_features(FID_TEMP_THRESHOLD, 0);
        c.cdw11 = 3 << 16;
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_FIELD);
        // SEL = default
        let mut c = AdminCmd::get_features(FID_TEMP_THRESHOLD, 1);
        c.cdw11 = (1 << 16) | (1 << 20);
        assert_eq!(ssd.admin(c).await.dw0, 0);
    });
}

// ---- faults -----------------------------------------------------------------------------------------------------

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn faulty_sensor_falls_back_and_recovers() {
    let ssd = Ssd::new();
    let adc = SimAdc::new(die(), 330.0);
    run(&ssd, &adc, die(), async {
        wait_ms(500).await;
        assert!(ssd.adc_temperature().is_some() && !ssd.adc_faulted());

        // shorted to ground: two bad updates are tolerated, the third declares the fault
        adc.set_stuck(Some(0)); // the update that is just starting already sees it
        wait_ms(150).await; // two bad updates so far
        assert!(!ssd.adc_faulted());
        assert!(ssd.adc_temperature().is_some()); // still the last good value
        wait_ms(150).await;
        assert!(ssd.adc_faulted());
        assert_eq!(ssd.adc_temperature(), None);
        let s = ssd.smart_log(true).await.unwrap();
        assert!((TEMP_BASE_K..=TEMP_BASE_K + 20).contains(&s.temperature_k), "model fallback, got {}", s.temperature_k);
        let st = ssd.adc_stats();
        assert!(st.rail_faults >= 3);
        assert_eq!(st.fault_events, 1);

        // open circuit (top rail) is the same
        adc.set_stuck(Some(4095));
        wait_ms(500).await;
        assert!(ssd.adc_faulted());
        assert_eq!(ssd.adc_stats().fault_events, 1); // still the same fault

        // repaired: the filter restarts from the first good reading
        adc.set_stuck(None);
        wait_ms(300).await;
        assert!(!ssd.adc_faulted());
        let t = ssd.adc_temperature().unwrap();
        assert!((329..=331).contains(&t), "{t}");
    });
}

#[test]
fn conversion_errors_and_implausible_readings() {
    let ssd = Ssd::new();
    let adc = SimAdc::new(die(), 330.0);
    run(&ssd, &adc, die(), async {
        wait_ms(300).await;
        // every conversion fails
        adc.set_fail(true);
        wait_ms(500).await;
        assert!(ssd.adc_faulted());
        let st = ssd.adc_stats();
        assert!(st.read_errors >= 3 * ADC_OVERSAMPLE as u64);
        assert!(st.bad_updates >= 3);
        adc.set_fail(false);
        wait_ms(300).await;
        assert!(!ssd.adc_faulted());
    });
    // a code that is mid-range for the ADC but not a temperature for this sensor
    let ssd = Ssd::new();
    let cfg = AdcConfig::ntc_10k();
    let adc = SimAdc::new(cfg, 300.0);
    run(&ssd, &adc, cfg, async {
        wait_ms(300).await;
        adc.set_stuck(Some(20)); // a few ohms: ~497 K
        wait_ms(500).await;
        assert!(ssd.adc_faulted());
        assert!(ssd.adc_stats().bad_updates >= 3);
    });
}

#[test]
fn stale_reading_is_not_used() {
    let ssd = Ssd::new();
    let adc = SimAdc::new(die(), 340.0);
    run(&ssd, &adc, die(), async {
        wait_ms(500).await;
        assert!(ssd.adc_temperature().is_some());
    });
    // the sampling task is gone (dropped with the drive future): after ADC_STALE_NS the value expires
    sim::run(ssd.drive(async {
        Timer::after_millis(500).await;
        assert!(ssd.adc_temperature().is_some());
        Timer::after_millis(700).await;
        assert_eq!(ssd.adc_temperature(), None);
        let s = ssd.smart_log(true).await.unwrap();
        assert!((TEMP_BASE_K..=TEMP_BASE_K + 20).contains(&s.temperature_k));
    }));
}

// ---- SMART temperature time ------------------------------------------------------------------------------------

#[test]
fn temperature_time_counters() {
    let ssd = Ssd::new();
    let adc = SimAdc::new(die(), 310.0);
    let before = run(&ssd, &adc, die(), async {
        Timer::after_millis(120000).await;
        let s = ssd.smart_log(true).await.unwrap();
        assert_eq!((s.warn_temp_min, s.crit_temp_min), (0, 0));

        // warning range: WCTEMP <= T < CCTEMP
        adc.set_kelvin(TEMP_WARN_K as f64 + 5.0);
        Timer::after_millis(180000).await;
        let s = ssd.smart_log(true).await.unwrap();
        assert!((2..=3).contains(&s.warn_temp_min), "{}", s.warn_temp_min);
        assert_eq!(s.crit_temp_min, 0);

        // critical range
        adc.set_kelvin(TEMP_CRIT_K as f64 + 5.0);
        Timer::after_millis(120000).await;
        let s = ssd.smart_log(true).await.unwrap();
        assert!((1..=2).contains(&s.crit_temp_min), "{}", s.crit_temp_min);
        assert!((2..=4).contains(&s.warn_temp_min));

        // cool again: counters stop
        adc.set_kelvin(300.0);
        Timer::after_millis(2000).await; // let the filter settle
        let a = ssd.smart_log(true).await.unwrap();
        Timer::after_millis(180000).await;
        let b = ssd.smart_log(true).await.unwrap();
        assert_eq!((a.warn_temp_min, a.crit_temp_min), (b.warn_temp_min, b.crit_temp_min));
        (b.warn_temp_min, b.crit_temp_min)
    });
    // the counters are SMART data: they survive a power cycle
    let ssd = ssd.power_cycle();
    sim::run(ssd.drive(async {
        let s = ssd.smart_log(true).await.unwrap();
        assert_eq!((s.warn_temp_min, s.crit_temp_min), (before.0, before.1));
        assert!(s.warn_temp_min >= 2);
    }));
}
