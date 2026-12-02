//! Supervisor: graph validation, ordered start / reverse stop, readiness, stop timeouts, pause / resume,
//! restart, and the firmware services (NOR, ADC, LED, shell) under supervision.
//!
//! Run:  cargo test --release --features sim --test supervisor_tests

use std::cell::{Cell, RefCell};
use std::future::pending;
use std::rc::Rc;

use embassy_time::{Instant, Timer};
use ssd_dma_fw_embassy::adc::*;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::led::RecordingPin;
use ssd_dma_fw_embassy::nor::*;
#[cfg(feature = "shell")]
use ssd_dma_fw_embassy::shell::SimTerminal;
use ssd_dma_fw_embassy::supervisor::*;
use ssd_dma_fw_embassy::{sim, Ssd};

type Log = Rc<RefCell<Vec<String>>>;

/// A service that logs its start and stop and otherwise waits to be stopped.
fn node<'a>(name: &'static str, mode: Mode, deps: &[&'static str], log: &Log) -> Service<'a> {
    let log = log.clone();
    Service::new(name, mode, deps, move |ctl| {
        let log = log.clone();
        Box::pin(async move {
            log.borrow_mut().push(format!("start {name}"));
            let _ = ctl.run_cancellable(pending::<()>()).await;
            log.borrow_mut().push(format!("stop {name}"));
        })
    })
}

fn state(ssd: &Ssd, n: &str) -> NodeState {
    ssd.supervisor_status().iter().find(|s| s.name == n).unwrap().state
}

#[test]
fn graph_validation_and_order() {
    let ssd = Ssd::new();
    let log: Log = Default::default();
    fn mk<'a>(ssd: &'a Ssd, s: Vec<Service<'a>>) -> Option<GraphError> {
        Supervisor::new(ssd, s).err()
    }
    assert_eq!(mk(&ssd, vec![node("a", Mode::Terminate, &[], &log), node("a", Mode::Terminate, &[], &log)]), Some(GraphError::Duplicate("a")));
    assert_eq!(mk(&ssd, vec![node("a", Mode::Terminate, &["zz"], &log)]), Some(GraphError::UnknownDep { node: "a", dep: "zz" }));
    assert_eq!(mk(&ssd, vec![node("a", Mode::Terminate, &["b"], &log), node("b", Mode::Terminate, &["a"], &log)]), Some(GraphError::Cycle));
    assert_eq!(mk(&ssd, vec![node("a", Mode::Terminate, &["a"], &log)]), Some(GraphError::Cycle));
    // dependencies first, otherwise declaration order
    let s = Supervisor::new(
        &ssd,
        vec![
            node("c", Mode::Terminate, &["b"], &log),
            node("x", Mode::Terminate, &[], &log),
            node("b", Mode::Terminate, &["a"], &log),
            node("a", Mode::Terminate, &[], &log),
        ],
    )
    .unwrap();
    assert_eq!(s.order(), vec!["x", "a", "b", "c"]);
}

#[test]
fn start_in_order_stop_in_reverse() {
    let ssd = Ssd::new();
    let log: Log = Default::default();
    let sup = Supervisor::new(&ssd, vec![node("a", Mode::Terminate, &[], &log), node("b", Mode::Terminate, &["a"], &log), node("c", Mode::Terminate, &["b"], &log)]).unwrap();
    sim::run(ssd.drive(sup.run(async {
        Timer::after_millis(10).await;
        log.borrow_mut().push("body".into());
        assert!(ssd.supervisor_status().iter().all(|s| s.state == NodeState::Running && s.starts == 1));
    })));
    assert_eq!(*log.borrow(), ["start a", "start b", "start c", "body", "stop c", "stop b", "stop a"]);
    assert!(ssd.supervisor_status().iter().all(|s| s.state == NodeState::Stopped));
}

#[test]
fn dependents_wait_for_readiness() {
    let ssd = Ssd::new();
    let log: Log = Default::default();
    let l2 = log.clone();
    let slow = Service::new("slow", Mode::Terminate, &[], move |ctl| {
        let l = l2.clone();
        Box::pin(async move {
            Timer::after_millis(50).await;
            l.borrow_mut().push(format!("ready at {} ms", (Instant::now().as_micros() / 1000)));
            ctl.mark_ready();
            let _ = ctl.run_cancellable(pending::<()>()).await;
        })
    })
    .wait_ready();
    let l3 = log.clone();
    let dep = Service::new("dep", Mode::Terminate, &["slow"], move |ctl| {
        let l = l3.clone();
        Box::pin(async move {
            l.borrow_mut().push(format!("dep starts at {} ms", (Instant::now().as_micros() / 1000)));
            let _ = ctl.run_cancellable(pending::<()>()).await;
        })
    });
    let sup = Supervisor::new(&ssd, vec![slow, dep]).unwrap();
    sim::run(ssd.drive(sup.run(async { Timer::after_millis(5).await })));
    let l = log.borrow();
    assert_eq!(l.len(), 2, "{l:?}");
    assert!(l[0].starts_with("ready at 5"), "{l:?}");
    assert!(l[1].starts_with("dep starts at 5"), "{l:?}"); // not before the 50 ms mark
}

#[test]
fn on_demand_restart_and_dependents_stop_first() {
    let ssd = Ssd::new();
    let log: Log = Default::default();
    let sup = Supervisor::new(&ssd, vec![node("a", Mode::Terminate, &[], &log), node("od", Mode::OnDemand, &["a"], &log), node("b", Mode::Terminate, &["a"], &log)]).unwrap();
    sim::run(ssd.drive(sup.run(async {
        Timer::after_millis(5).await;
        assert_eq!(state(&ssd, "od"), NodeState::Stopped);
        assert_eq!(sup.stop_node("od").await, Err(ControlError::NotRunning));
        sup.start_node("od").await.unwrap();
        Timer::after_millis(1).await;
        assert_eq!(state(&ssd, "od"), NodeState::Running);
        assert_eq!(sup.start_node("od").await, Err(ControlError::AlreadyRunning));
        assert_eq!(sup.start_node("nope").await, Err(ControlError::UnknownNode));
        // stopping "a" takes its dependents (od, b) down first, in reverse start order
        log.borrow_mut().clear();
        sup.stop_node("a").await.unwrap();
        assert_eq!(*log.borrow(), ["stop b", "stop od", "stop a"]);
        // a dependency that is down cannot be started over
        assert_eq!(sup.start_node("b").await, Err(ControlError::DependencyDown("a")));
        sup.start_node("a").await.unwrap();
        sup.start_node("b").await.unwrap();
        let st = ssd.supervisor_status();
        assert_eq!(st.iter().find(|s| s.name == "a").unwrap().starts, 2); // restarted from scratch
        assert_eq!(st.iter().find(|s| s.name == "b").unwrap().starts, 2);
    })));
}

#[test]
fn a_service_that_never_acknowledges_is_dropped() {
    let ssd = Ssd::new();
    let log: Log = Default::default();
    let stuck = Service::new("stuck", Mode::Terminate, &[], |_ctl| {
        Box::pin(async move {
            loop {
                Timer::after_millis(10).await; // never looks at the shutdown signal
            }
        })
    });
    let sup = Supervisor::new(&ssd, vec![node("a", Mode::Terminate, &[], &log), stuck, node("b", Mode::Terminate, &["a"], &log)]).unwrap();
    let t = Instant::now();
    sim::run(ssd.drive(sup.run(async { Timer::after_millis(20).await })));
    let took = Instant::now().as_micros() - t.as_micros();
    assert_eq!(state(&ssd, "stuck"), NodeState::TimedOut);
    // the others were still stopped properly, and the whole teardown took about one timeout, not forever
    assert_eq!(state(&ssd, "a"), NodeState::Stopped);
    assert_eq!(state(&ssd, "b"), NodeState::Stopped);
    assert!(log.borrow().contains(&"stop a".to_string()));
    assert!((SUP_STOP_TIMEOUT_NS / 1000..2 * SUP_STOP_TIMEOUT_NS / 1000 + 100_000).contains(&took), "{took} us");
}

#[test]
fn pause_mode_keeps_state_across_stop_and_resume() {
    let ssd = Ssd::new();
    let ticks = Rc::new(Cell::new(0u32));
    let t2 = ticks.clone();
    let counter = Service::new("counter", Mode::Pause, &[], move |ctl| {
        let t = t2.clone();
        Box::pin(async move {
            loop {
                let r = ctl
                    .run_cancellable(async {
                        loop {
                            Timer::after_millis(1).await;
                            t.set(t.get() + 1);
                        }
                    })
                    .await;
                if r.is_err() {
                    ctl.ack_paused();
                    ctl.wait_resume().await;
                }
            }
        })
    });
    let sup = Supervisor::new(&ssd, vec![counter]).unwrap();
    sim::run(ssd.drive(sup.run(async {
        Timer::after_millis(10).await;
        sup.stop_node("counter").await.unwrap();
        assert_eq!(state(&ssd, "counter"), NodeState::Paused);
        let at = ticks.get();
        assert!(at >= 8);
        Timer::after_millis(20).await;
        assert_eq!(ticks.get(), at, "paused service kept running");
        sup.start_node("counter").await.unwrap(); // resume
        Timer::after_millis(10).await;
        assert!(ticks.get() >= at + 8);
        assert_eq!(ssd.supervisor_status()[0].starts, 1, "resumed in place, not respawned");
    })));
}

#[test]
fn a_service_that_returns_is_marked_exited() {
    let ssd = Ssd::new();
    let once = Service::new("once", Mode::Terminate, &[], |_c| Box::pin(async move { Timer::after_millis(3).await }));
    let sup = Supervisor::new(&ssd, vec![once]).unwrap();
    sim::run(ssd.drive(sup.run(async {
        Timer::after_millis(10).await;
        assert_eq!(state(&ssd, "once"), NodeState::Exited);
    })));
}

// ---- the firmware services ------------------------------------------------------------------------------------

#[cfg(feature = "shell")]
#[test]
fn firmware_services_under_supervision() {
    let flash = SimNor::<4>::new(4 * 1024 * 1024 + 4096 * 8);
    let cfg = AdcConfig::rp2040_die(3300);
    let adc = SimAdc::new(cfg, 345.0); // warning range
    let pin = RecordingPin::new();
    let term = SimTerminal::new();
    let ssd = Ssd::new();
    let services = vec![
        ssd.service_nor(flash.clone()),
        ssd.service_adc(adc.clone(), cfg, &["nor"]),
        ssd.service_led(pin.clone(), false),
        ssd.service_shell(term.clone(), &["nor"]),
    ];
    let hb = ssd.host_alloc(PAGE_SIZE);
    let out = sim::run(ssd.drive_supervised(services, async {
        for l in 0..5 {
            assert_eq!(ssd.write(l, 1, hb).await, ssd_dma_fw_embassy::Status::Success);
        }
        Timer::after_millis(150_000).await; // 2.5 minutes hot
        term.type_str("tasks\rstatus\rtemp\r");
        Timer::after_millis(100).await;
        term.output()
    }))
    .unwrap();
    for n in ["nor", "adc", "led", "shell"] {
        assert!(out.contains(n), "tasks lacks {n}:\n{out}");
    }
    assert!(out.contains("deps [nor]"), "{out}");
    assert!(out.contains("(adc)"), "status should show the ADC as the temperature source:\n{out}");
    assert!(out.contains("nor           attached"), "{out}");
    // everything is stopped, the flash was handed back, the LED is off, NOR is detached
    assert!(ssd.supervisor_status().iter().all(|s| s.state == NodeState::Stopped), "{:?}", ssd.supervisor_status());
    assert!(!pin.level());
    assert!(!ssd.nor_attached());
    assert!(pin.edges().len() >= 2, "the LED blinked while commands ran");

    // The stop wrote the clean marker and the final state: the next boot is not an unsafe shutdown and has
    // the counters and the temperature time of the previous run.
    let ssd2: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    sim::run(ssd2.drive_with_nor(flash.clone(), async {
        let s = ssd2.smart_log(true).await.unwrap();
        assert_eq!(s.host_write_cmds, 5);
        assert_eq!(s.unsafe_shutdowns, 0, "orderly stop must count as a clean shutdown");
        assert_eq!(s.power_cycles, 2);
        assert!((1..=3).contains(&s.warn_temp_min), "{}", s.warn_temp_min);
    }))
    .unwrap();
}

#[cfg(feature = "shell")]
#[test]
fn stopping_nor_takes_its_dependents_first_and_it_can_be_started_again() {
    let flash = SimNor::<4>::new(4 * 1024 * 1024 + 4096 * 8);
    let ssd = Ssd::new();
    let term = SimTerminal::new();
    let sup = Supervisor::new(&ssd, vec![ssd.service_nor(flash.clone()), ssd.service_shell(term.clone(), &["nor"])]).unwrap();
    sim::run(ssd.drive(sup.run(async {
        Timer::after_millis(10).await;
        assert!(ssd.nor_attached());
        sup.stop_node("nor").await.unwrap(); // shell goes first
        assert_eq!(state(&ssd, "shell"), NodeState::Stopped);
        assert_eq!(state(&ssd, "nor"), NodeState::Stopped);
        assert!(!ssd.nor_attached());
        sup.start_node("nor").await.unwrap(); // the flash came back with the stop
        assert!(ssd.nor_attached());
        assert_eq!(state(&ssd, "nor"), NodeState::Running);
        assert_eq!(ssd.smart_log(true).await.unwrap().power_cycles, 2); // it re-mounted what the first run left
    })));
}

#[test]
fn a_dropped_service_stops_running() {
    let ssd = Ssd::new();
    let n = Rc::new(Cell::new(0u32));
    let n2 = n.clone();
    let stuck = Service::new("stuck", Mode::Terminate, &[], move |_ctl| {
        let n = n2.clone();
        Box::pin(async move {
            loop {
                Timer::after_millis(10).await;
                n.set(n.get() + 1);
            }
        })
    });
    let sup = Supervisor::new(&ssd, vec![stuck]).unwrap();
    sim::run(ssd.drive(sup.run(async {
        Timer::after_millis(50).await;
        sup.stop_node("stuck").await.unwrap();
        assert_eq!(state(&ssd, "stuck"), NodeState::TimedOut);
        let at = n.get();
        assert!(at >= 4);
        Timer::after_millis(200).await;
        assert_eq!(n.get(), at, "the timed out service is still being polled");
    })));
}
