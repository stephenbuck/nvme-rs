//! The power-fail signal sources (`hw/power_fail.rs`): the task that waits on one and runs the hold-up sequence, the simulated line, the
//! ADC rail monitor and the debounced GPIO.
//!
//! Run:  cargo test --release --features sim --test power_fail_tests

use std::cell::Cell;
use std::convert::Infallible;
use std::rc::Rc;

use embassy_futures::select::{select, Either};
use embassy_time::Timer;
use nvme_rs::adc::{AdcChannel, AdcError};
use nvme_rs::config::PAGE_SIZE;
use nvme_rs::power_fail::*;
use nvme_rs::{sim, Ssd, Status};

async fn write_pages(ssd: &Ssd, n: u64, seed: u8) {
    let buf = ssd.host_alloc(PAGE_SIZE);
    for lba in 0..n {
        ssd.host_fill(buf, PAGE_SIZE, seed.wrapping_add(lba as u8));
        assert_eq!(ssd.write(lba, 1, buf).await, Status::Success);
    }
}

/// Run `body` next to the power-fail task on `src`.
async fn with_task<S: PowerFailSignal, R>(ssd: &Ssd, src: S, body: impl core::future::Future<Output = R>) -> R {
    match select(ssd.power_fail_task(src), body).await {
        Either::First(never) => match never {},
        Either::Second(r) => r,
    }
}

#[test]
fn the_simulated_line_runs_the_hold_up_sequence() {
    let ssd = Ssd::new();
    ssd.set_plp(true);
    let line = SimPowerFail::new();
    let l2 = line.clone();
    sim::run(ssd.drive(with_task(&ssd, line.clone(), async {
        assert!(ssd.power_fail_stats().armed);
        write_pages(&ssd, 16, 0x30).await;
        Timer::after_millis(5).await;
        assert!(!ssd.plp_failed(), "nothing before the signal");
        l2.trigger();
        while l2.reports().is_empty() {
            Timer::after_micros(100).await;
        }
        let buf = ssd.host_alloc(PAGE_SIZE);
        assert_ne!(ssd.write(20, 1, buf).await, Status::Success, "I/O is refused after the signal");
    })));
    let r = line.reports();
    assert_eq!(r.len(), 1);
    assert!(r[0].plp && r[0].in_budget, "{:?}", r[0]);
    assert!(ssd.power_fail_stats().signalled);
    let ssd = ssd.power_cycle();
    sim::run(ssd.drive(async {
        assert_eq!(ssd.smart_log(false).await.unwrap().unsafe_shutdowns, 0, "the hold-up flush was a clean shutdown");
        let buf = ssd.host_alloc(PAGE_SIZE);
        for lba in 0..16u64 {
            assert_eq!(ssd.read(lba, 1, buf).await, Status::Success);
            assert_eq!(ssd.host_copy_out(buf, 1)[0], 0x30u8.wrapping_add(lba as u8));
        }
    }));
}

#[test]
fn without_hold_up_hardware_the_signal_only_stops_io() {
    let ssd = Ssd::new();
    let line = SimPowerFail::new();
    line.trigger(); // already failing when the task starts
    let l2 = line.clone();
    sim::run(ssd.drive(with_task(&ssd, line, async {
        while l2.reports().is_empty() {
            Timer::after_micros(100).await;
        }
    })));
    assert!(ssd.plp_failed());
    let (r, n) = ssd.plp_report();
    assert_eq!(n, 1);
    assert!(!r.unwrap().plp);
}

// ---- the rail monitor --------------------------------------------------------------------------------------------------------------------

/// An ADC input that plays a trace of rail voltages (mV) through the 30k/10k divider of `RailConfig::usb_5v`, one per read; `None` is a
/// failed conversion.  Holds the last value.
struct Trace {
    mv: Vec<Option<u32>>,
    at: Rc<Cell<usize>>,
}

impl AdcChannel for Trace {
    async fn read(&mut self) -> Result<u16, AdcError> {
        let i = self.at.get();
        self.at.set(i + 1);
        let v = self.mv[i.min(self.mv.len() - 1)].ok_or(AdcError)?;
        Ok((v as u64 * 4096 / 4 / 3300) as u16) // rail / 4 at the pin
    }
}

fn rail(mv: Vec<Option<u32>>) -> (RailMonitor<Trace>, Rc<Cell<usize>>) {
    let at = Rc::new(Cell::new(0));
    (RailMonitor::new(Trace { mv, at: at.clone() }, RailConfig::usb_5v()), at)
}

#[test]
fn the_rail_monitor_needs_several_low_samples_in_a_row() {
    let c = RailConfig::usb_5v();
    assert!((4990..=5010).contains(&c.code_to_mv((5000u64 * 4096 / 4 / 3300) as u16)));
    let ok = Some(5000);
    let low = Some(4200);
    // a dip of two samples, a failed conversion in the middle of a dip (which does not reset the count), then a real drop
    let (mut m, at) = rail(vec![ok, ok, low, low, ok, ok, low, None, low, ok, ok, low, low, low, ok]);
    sim::run(async {
        let t0 = embassy_time::Instant::now();
        m.wait_fail().await;
        let us = t0.elapsed().as_micros();
        assert_eq!(at.get(), 14, "fails at the third low sample of the last drop");
        assert!(us >= 13 * 50, "sampled every 50 us ({us} us)");
    });
    let r = m.readings();
    assert!(r.last_mv.unwrap() < 4500 && r.min_mv.unwrap() < 4500, "{r:?}");
    assert_eq!(r.errors, 1);
}

#[test]
fn a_rail_that_holds_never_signals() {
    let (m, _) = rail(vec![Some(4800)]);
    let fired = sim::run(async {
        let mut m = m;
        matches!(select(m.wait_fail(), Timer::after_millis(50)).await, Either::First(()))
    });
    assert!(!fired);
}

#[test]
fn the_rail_monitor_drives_the_task() {
    let ssd = Ssd::new();
    ssd.set_plp(true);
    let (m, _) = rail(vec![Some(5000), Some(5000), Some(5000), Some(3000)]);
    let r = sim::run(ssd.drive(with_task(&ssd, m, async {
        while !ssd.plp_failed() {
            Timer::after_micros(20).await;
        }
        while ssd.plp_report().0.is_none() {
            Timer::after_micros(20).await;
        }
        ssd.plp_report()
    })));
    assert_eq!(r.1, 1);
    assert!(r.0.unwrap().plp);
}

// ---- a GPIO ------------------------------------------------------------------------------------------------------------------------------

/// A pin whose level follows a script of (time in us, level) changes.
#[derive(Clone)]
struct ScriptPin(Rc<Vec<(u64, bool)>>);

impl ScriptPin {
    fn level(&self) -> bool {
        let now = embassy_time::Instant::now().as_micros();
        self.0.iter().take_while(|(t, _)| *t <= now).last().map_or(true, |&(_, l)| l)
    }
    async fn until(&self, want: bool) -> Result<(), Infallible> {
        while self.level() != want {
            Timer::after_micros(5).await;
        }
        Ok(())
    }
}

impl embedded_hal::digital::ErrorType for ScriptPin {
    type Error = Infallible;
}

impl embedded_hal_async::digital::Wait for ScriptPin {
    async fn wait_for_high(&mut self) -> Result<(), Infallible> {
        self.until(true).await
    }
    async fn wait_for_low(&mut self) -> Result<(), Infallible> {
        self.until(false).await
    }
    async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> {
        self.until(false).await?;
        self.until(true).await
    }
    async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> {
        self.until(true).await?;
        self.until(false).await
    }
    async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> {
        let l = self.level();
        self.until(!l).await
    }
}

#[test]
fn the_pin_ignores_pulses_shorter_than_the_debounce() {
    // PFAIL# (active low): a 50 us glitch at 1 ms, a 150 us one at 2 ms, then low for good at 3 ms; debounce 200 us
    let pin = ScriptPin(Rc::new(vec![(1000, false), (1050, true), (2000, false), (2150, true), (3000, false)]));
    let (t, glitches) = sim::run(async {
        let mut p = PinPowerFail::active_low(pin, 200_000);
        p.wait_fail().await;
        (embassy_time::Instant::now().as_micros(), p.stats())
    });
    assert!((3200..3300).contains(&t), "signalled once the line stayed low for the debounce: {t} us");
    assert_eq!(glitches, PinStats { glitches: 2, errors: 0 });
}

#[test]
fn an_active_high_pin_without_debounce_signals_at_once() {
    let pin = ScriptPin(Rc::new(vec![(0, false), (700, true)]));
    let t = sim::run(async {
        let mut p = PinPowerFail::active_high(pin, 0);
        p.wait_fail().await;
        embassy_time::Instant::now().as_micros()
    });
    assert!((700..720).contains(&t), "{t} us");
}
