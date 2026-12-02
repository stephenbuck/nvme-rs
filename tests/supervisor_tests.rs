//! The firmware services (NOR, ADC, LED, shell) under `embassy-supervisor`: dependency-ordered bring-up with readiness, the shell's
//! `tasks`, stopping NOR (its dependents first) and starting it again, and a teardown that leaves a clean shutdown behind.
//!
//! The graph's state is static, so this binary runs one scenario (one `#[test]`), in steps.
//!
//! Run:  cargo test --release --features sim --test supervisor_tests

use embassy_time::Timer;
use ssd_dma_fw_embassy::adc::*;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::led::RecordingPin;
use ssd_dma_fw_embassy::nor::*;
use ssd_dma_fw_embassy::shell::SimTerminal;
use ssd_dma_fw_embassy::supervisor::*;
use ssd_dma_fw_embassy::{sim, Ssd, Status};

fn cfg() -> AdcConfig {
    AdcConfig::rp2040_die(3300)
}

supervisor_graph! {
    node NOR = Terminate, task: nor_worker, ack_timeout: 10000,
        resources: [SSD: local shared &'static Ssd, NOR_FLASH: local Option<SimNor<4>>];
    node ADC = Terminate, deps: [NOR ready], task: adc_worker(cfg()), slot_timeout: 10000,
        resources: [SSD: local shared &'static Ssd, ADC_CH: local SimAdc];
    node LED = Terminate, task: led_worker(false),
        resources: [SSD: local shared &'static Ssd, LED_PIN: local RecordingPin];
    node SHELL = Terminate, deps: [NOR ready], task: shell_worker, slot_timeout: 10000,
        resources: [SSD: local shared &'static Ssd, TERM: local SimTerminal];
}
static NODES: [&TaskNode; 4] = [&NOR, &ADC, &LED, &SHELL];

fn state(n: &TaskNode) -> NodeState {
    node_state(n)
}

#[test]
fn firmware_services_under_supervision() {
    let flash = SimNor::<4>::new(4 * 1024 * 1024 + 4096 * 8);
    let adc = SimAdc::new(cfg(), 345.0); // warning range
    let pin = RecordingPin::new();
    let term = SimTerminal::new();
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    let hb = ssd.host_alloc(PAGE_SIZE);
    let out = sim::run(ssd.drive(async {
        // SAFETY: filled on this thread, which runs the executor every node runs on (`sim::run`).
        unsafe {
            SSD.provide(ssd);
            NOR_FLASH.provide(Some(flash.clone()));
            ADC_CH.provide(adc.clone());
            LED_PIN.provide(pin.clone());
            TERM.provide(term.clone());
        }
        ssd.attach_supervisor(&NODES);
        let sup = Supervisor::new(&GRAPH);
        sup.start(&sim::spawner()).await.expect("start");
        assert!(ssd.nor_attached(), "the dependents waited for NOR to be ready");
        Timer::after_millis(1).await; // the workers' first poll
        for n in NODES {
            assert!(n.is_running(), "{} is up", n.name());
            assert_eq!(state(n), NodeState::Running, "{} is ready", n.name());
        }

        for l in 0..5 {
            assert_eq!(ssd.write(l, 1, hb).await, Status::Success);
        }
        Timer::after_millis(150_000).await; // 2.5 minutes hot
        term.type_str("tasks\rstatus\rtemp\r");
        Timer::after_millis(100).await;
        let out = term.output();

        // stopping NOR takes its dependents (ADC, shell) down first; the flash comes back with the stop
        sup.deactivate(&NOR).await.expect("stop NOR");
        assert_eq!(state(&ADC), NodeState::Stopped);
        assert_eq!(state(&SHELL), NodeState::Stopped);
        assert_eq!(state(&NOR), NodeState::Stopped);
        assert_eq!(state(&LED), NodeState::Running, "LED does not depend on NOR");
        assert!(!ssd.nor_attached());
        sup.activate(&NOR, &sim::spawner()).await.expect("start NOR");
        assert!(ssd.nor_attached(), "re-mounted from the flash the stop put back");
        assert_eq!(ssd.smart_log(true).await.unwrap().power_cycles, 2, "it re-mounted what the first mount left");

        sup.teardown().await.expect("teardown");
        out
    }));
    for n in ["nor", "adc", "led", "shell"] {
        assert!(out.contains(n), "tasks lacks {n}:\n{out}");
    }
    assert!(out.contains("(adc)"), "status should show the ADC as the temperature source:\n{out}");
    assert!(out.contains("nor           attached"), "{out}");
    // everything is stopped, the LED is off, NOR is detached
    for n in NODES {
        assert_eq!(state(n), NodeState::Stopped, "{}", n.name());
    }
    assert!(!pin.level());
    assert!(!ssd.nor_attached());
    assert!(pin.edges().len() >= 2, "the LED blinked while commands ran");

    // The teardown wrote the clean marker and the final state: the next boot is not an unsafe shutdown and has the counters
    // and the temperature time of the previous run.
    let ssd2: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    sim::run(ssd2.drive_with_nor(flash.clone(), async {
        let s = ssd2.smart_log(true).await.unwrap();
        assert_eq!(s.host_write_cmds, 5);
        assert_eq!(s.unsafe_shutdowns, 0, "orderly stop must count as a clean shutdown");
        assert_eq!(s.power_cycles, 3, "two mounts in the first run, one now");
        assert!((1..=3).contains(&s.warn_temp_min), "{}", s.warn_temp_min);
    }))
    .unwrap();
}
