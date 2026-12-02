//! Controller registers: CAP, VS, INTMS / INTMC, CC, CSTS, NSSR, AQA / ASQ / ACQ and the doorbells.
//!
//! Run:  cargo test --release --features sim --test regs_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::{sim, HostError, Op, Ssd, Status};

mod common;
use common::run;

/// A controller in the power-on state, brought up the way a driver does.
async fn bring_up(ssd: &Ssd) {
    ssd.hold_in_reset();
    let asq = ssd.host_alloc(8 * 64);
    let acq = ssd.host_alloc(8 * 16);
    ssd.ctrl_enable(8, asq, acq).await.unwrap();
    ssd.create_io_queue_pair(1, QUEUE_DEPTH as u16).await.unwrap();
}

fn csts(ssd: &Ssd) -> u32 {
    ssd.reg_read32(REG_CSTS)
}

#[test]
fn cap_and_vs_describe_the_controller() {
    for v in NvmeVersion::ALL {
        let ssd = Ssd::with_version(v);
        let cap = ssd.reg_read64(REG_CAP);
        assert_eq!(cap & 0xFFFF, QUEUE_DEPTH as u64 - 1, "MQES");
        assert_ne!(cap & (1 << 16), 0, "CQR");
        assert_eq!((cap >> 24) & 0xFF, 1, "TO: 500 ms");
        assert_eq!((cap >> 32) & 0xF, 0, "DSTRD");
        assert_ne!(cap & (1 << 36), 0, "NSSRS");
        assert_ne!(cap & (1 << 37), 0, "CSS: NVM command set");
        assert_eq!(cap & (1 << 43) != 0, v >= NvmeVersion::V2_0, "CSS: I/O command sets only from 2.0 ({v:?})");
        assert_eq!((cap >> 48) & 0xFF, 0, "MPSMIN / MPSMAX = 4 KiB");
        assert_eq!(ssd.reg_read32(0) as u64, cap & 0xFFFF_FFFF);
        assert_eq!(ssd.reg_read32(4) as u64, cap >> 32);
        let vs = ssd.reg_read32(REG_VS);
        let id = sim::run(ssd.drive(async { ssd.identify_controller().await.unwrap() }));
        assert_eq!(vs, id.ver, "{v:?}: VS and Identify VER agree");
    }
}

#[test]
fn a_new_controller_is_already_enabled_and_ready() {
    let ssd = Ssd::new();
    assert_eq!(ssd.reg_read32(REG_CC) & CC_EN, CC_EN);
    assert_eq!(csts(&ssd) & CSTS_RDY, CSTS_RDY);
    assert_eq!((ssd.reg_read32(REG_CC) >> 16) & 0xF, 6, "IOSQES");
    assert_eq!((ssd.reg_read32(REG_CC) >> 20) & 0xF, 4, "IOCQES");
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn enable_takes_time_and_unlocks_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.hold_in_reset();
        assert_eq!(csts(&ssd) & CSTS_RDY, 0);
        assert_eq!(ssd.reg_read32(REG_CC) & CC_EN, 0);
        // not enabled: nothing is accepted
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.submit(Op::Read, 0, 1, hb).err(), Some(HostError::NotReady));
        assert!(matches!(ssd.admin_submit(AdminCmd::identify(CNS_CONTROLLER, 0, 0)), Err(HostError::NotReady)));
        assert_eq!(ssd.get_feature(FID_ARBITRATION).await.status, NvmeStatus::INTERNAL_ERROR);

        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        let t0 = embassy_time::Instant::now();
        ssd.reg_write32(REG_AQA, 7 | (7 << 16));
        ssd.reg_write64(REG_ASQ, asq);
        ssd.reg_write64(REG_ACQ, acq);
        ssd.reg_write32(REG_CC, CC_EN | (6 << 4) | (6 << 16) | (4 << 20));
        assert_eq!(csts(&ssd) & CSTS_RDY, 0, "RDY rises later");
        assert!(ssd.admin_submit(AdminCmd::identify(CNS_CONTROLLER, 0, 0)).is_err(), "not ready yet");
        ssd.ctrl_enable(8, asq, acq).await.ok(); // (a second enable while enabled changes nothing)
        while csts(&ssd) & CSTS_RDY == 0 {
            embassy_time::Timer::after_micros(500).await;
        }
        let dt = (embassy_time::Instant::now().as_micros() - t0.as_micros()) * 1000;
        assert!((CTRL_READY_NS..CTRL_READY_NS + 3_000_000).contains(&dt), "ready after {dt} ns");
        assert!(ssd.identify_controller().await.is_ok());
        // AQA / ASQ / ACQ read back, and are read only while enabled
        assert_eq!(ssd.reg_read32(REG_AQA), 7 | (7 << 16));
        assert_eq!(ssd.reg_read64(REG_ASQ), asq);
        assert_eq!(ssd.reg_read64(REG_ACQ), acq);
        ssd.reg_write32(REG_AQA, 3);
        ssd.reg_write64(REG_ASQ, 0x1000);
        assert_eq!(ssd.reg_read32(REG_AQA), 7 | (7 << 16));
        assert_eq!(ssd.reg_read64(REG_ASQ), asq);
    });
}

#[test]
fn bad_enable_values_set_the_fatal_status() {
    let good = |ssd: &Ssd| (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
    // (what is wrong, CC, AQA, ASQ delta, ACQ delta)
    let cases: [(&str, u32, u32, i64, i64); 7] = [
        ("CSS reserved", CC_EN | (3 << 4), 7 | (7 << 16), 0, 0),
        ("MPS 8 KiB", CC_EN | (1 << 7), 7 | (7 << 16), 0, 0),
        ("AMS", CC_EN | (2 << 11), 7 | (7 << 16), 0, 0),
        ("one entry admin SQ", CC_EN, (7 << 16), 0, 0),
        ("one entry admin CQ", CC_EN, 7, 0, 0),
        ("ASQ not aligned", CC_EN, 7 | (7 << 16), 64, 0),
        ("ACQ not host memory", CC_EN, 7 | (7 << 16), 0, 1 << 40),
    ];
    for (what, cc, aqa, d_asq, d_acq) in cases {
        let ssd = Ssd::new();
        run(&ssd, async {
            ssd.hold_in_reset();
            let (asq, acq) = good(&ssd);
            ssd.reg_write32(REG_AQA, aqa);
            ssd.reg_write64(REG_ASQ, (asq as i64 + d_asq) as u64);
            ssd.reg_write64(REG_ACQ, (acq as i64 + d_acq) as u64);
            ssd.reg_write32(REG_CC, cc);
            assert_eq!(csts(&ssd) & CSTS_CFS, CSTS_CFS, "{what}");
            embassy_time::Timer::after_millis(50).await;
            assert_eq!(csts(&ssd) & CSTS_RDY, 0, "{what}: never ready");
            // a reset clears it, and the controller can be brought up properly
            assert_eq!(ssd.ctrl_disable().await, Ok(()), "{what}");
            assert_eq!(csts(&ssd) & CSTS_CFS, 0);
            ssd.ctrl_enable(8, asq, acq).await.unwrap();
            assert!(ssd.identify_controller().await.is_ok());
        });
    }
    // the same through the helper
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.hold_in_reset();
        assert_eq!(ssd.ctrl_enable(8, 0, 0).await, Err(RegError::Fatal));
    });
}

#[test]
fn css_zero_hides_the_other_command_sets_from_2_0() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5], "every command set with CSS = 6");
        ssd.ctrl_disable().await.unwrap();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.reg_write32(REG_AQA, 7 | (7 << 16));
        ssd.reg_write64(REG_ASQ, asq);
        ssd.reg_write64(REG_ACQ, acq);
        ssd.reg_write32(REG_CC, CC_EN | (6 << 16) | (4 << 20)); // CSS = NVM command set only
        while csts(&ssd) & CSTS_RDY == 0 {
            embassy_time::Timer::after_millis(1).await;
        }
        assert!(ssd.identify_namespace(1).await.is_ok());
        assert!(ssd.identify_namespace(4).await.is_err(), "KV namespace is not active with CSS = 0");
        assert!(ssd.identify_namespace(2).await.is_err());
        let list = ssd.identify_ns_list(0).await.unwrap();
        assert_eq!(list, vec![1]);
    });
}

#[test]
fn queue_entry_sizes_must_match() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.hold_in_reset();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.reg_write32(REG_AQA, 7 | (7 << 16));
        ssd.reg_write64(REG_ASQ, asq);
        ssd.reg_write64(REG_ACQ, acq);
        ssd.reg_write32(REG_CC, CC_EN | (6 << 4) | (5 << 16) | (4 << 20)); // IOSQES 32 B: not supported
        while csts(&ssd) & CSTS_RDY == 0 {
            embassy_time::Timer::after_millis(1).await;
        }
        assert_eq!(ssd.create_io_queue_pair(1, 16).await, Err(NvmeStatus::INVALID_FIELD));
        ssd.ctrl_disable().await.unwrap();
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.create_io_queue_pair(1, 16).await, Ok(()));
    });
}

#[test]
fn disable_is_a_controller_reset() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x3C);
        assert_eq!(ssd.write(5, 1, hb).await, Status::Success);
        ssd.quiesce().await;
        // state a reset takes away
        assert!(ssd.set_feature(FID_IRQ_COALESCING, 0x0105).await.status.is_success());
        ssd.vendor_register_feature(0xC7, 11, None).unwrap();
        assert!(ssd.set_feature(0xC7, 99).await.status.is_success());
        let ev = ssd.async_event_request().unwrap(); // parked
        ssd.reg_write32(REG_INTMS, 0b10);

        let resets = ssd.regs.resets();
        let t0 = embassy_time::Instant::now();
        assert_eq!(ssd.ctrl_disable().await, Ok(()));
        assert_eq!(ssd.regs.resets(), resets + 1);
        assert!((embassy_time::Instant::now().as_micros() - t0.as_micros()) * 1000 >= CTRL_RESET_NS);
        assert_eq!(csts(&ssd) & CSTS_RDY, 0);
        assert_eq!(ssd.reg_read32(REG_INTMS), 0, "interrupt masks cleared");
        // the parked Asynchronous Event Request was aborted
        assert_eq!(ssd.admin_wait(ev).await.status, NvmeStatus::ABORT_REQUESTED);
        // commands are refused while disabled
        assert_eq!(ssd.submit(Op::Read, 5, 1, hb).err(), Some(HostError::NotReady));

        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        // I/O queues are gone until the host creates them again
        assert_eq!(ssd.submit(Op::Read, 5, 1, hb).err(), Some(HostError::NoSuchQueue));
        ssd.create_io_queue_pair(1, QUEUE_DEPTH as u16).await.unwrap();
        // features are back to their defaults (also the vendor one) ...
        assert_eq!(ssd.get_feature(FID_IRQ_COALESCING).await.dw0, 0);
        assert_eq!(ssd.get_feature(0xC7).await.dw0, 11);
        // ... and the data is still there
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.read(5, 1, hb).await, Status::Success);
        assert_eq!(ssd.host_copy_out(hb, 1)[0], 0x3C);
    });
}

#[test]
fn reset_waits_for_running_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(16 * PAGE_SIZE);
        ssd.host_fill(hb, 16 * PAGE_SIZE, 0x77);
        let t = ssd.submit(Op::Write, 0, 16, hb).unwrap();
        ssd.reg_write32(REG_CC, ssd.reg_read32(REG_CC) & !CC_EN);
        // the write finishes normally, the reset comes after it
        assert_eq!(ssd.wait(t).await.status, Status::Success);
        while csts(&ssd) & CSTS_RDY != 0 {
            embassy_time::Timer::after_millis(1).await;
        }
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        ssd.create_io_queue_pair(1, QUEUE_DEPTH as u16).await.unwrap();
        ssd.host_fill(hb, 16 * PAGE_SIZE, 0);
        assert_eq!(ssd.read(0, 16, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, 16 * PAGE_SIZE).iter().all(|&b| b == 0x77));
    });
}

#[test]
fn shutdown_is_clean_and_ends_with_shst_complete() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 0x11);
        assert_eq!(ssd.write(9, 1, hb).await, Status::Success);
        assert_eq!((csts(&ssd) >> 2) & 3, 0);
        assert_eq!(ssd.ctrl_shutdown(true).await, Ok(()));
        assert_eq!((csts(&ssd) >> 2) & 3, 2, "SHST: complete");
        assert_eq!(ssd.submit(Op::Read, 9, 1, hb).err(), Some(HostError::NotReady));
        // the host may bring the controller back with a reset
        assert_eq!(ssd.ctrl_disable().await, Ok(()));
        assert_eq!((csts(&ssd) >> 2) & 3, 0);
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap(); // running again: no longer "cleanly shut down"
    });
    // a power cycle after a clean shutdown is not an unsafe shutdown ...
    let ssd2 = Ssd::new();
    run(&ssd2, async { assert_eq!(ssd2.ctrl_shutdown(false).await, Ok(())) });
    let (a, b) = (ssd, ssd2);
    let a = a.power_cycle();
    let b = b.power_cycle();
    let unsafe_of = |s: &Ssd| run(s, async { s.smart_log(true).await.unwrap().unsafe_shutdowns });
    assert_eq!(unsafe_of(&a), 1, "shut down, then running again, then power loss");
    assert_eq!(unsafe_of(&b), 0, "shutdown then power loss: clean");
}

#[test]
fn shutdown_flushes_the_write_cache() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.host_fill(hb, PAGE_SIZE, 0x66);
        assert_eq!(ssd.write(33, 1, hb).await, Status::Success);
        let t0 = embassy_time::Instant::now();
        ssd.reg_write32(REG_CC, ssd.reg_read32(REG_CC) | CC_SHN_NORMAL);
        while (csts(&ssd) >> 2) & 3 != 2 {
            embassy_time::Timer::after_micros(10).await; // finer than ctrl_shutdown's 1 ms poll
        }
        let us = embassy_time::Instant::now().as_micros() - t0.as_micros();
        assert!(us * 1000 >= T_PROG_NS, "shutdown completed after {us} us: it did not wait for the NAND program");
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.read(33, 1, hb).await, Status::Success);
        assert_eq!(ssd.host_copy_out(hb, 1)[0], 0x66);
    });
}

#[test]
fn subsystem_reset_through_nssr() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.reg_write32(REG_NSSR, 0x1234_5678); // not the magic value
        assert_eq!(csts(&ssd) & CSTS_NSSRO, 0);
        assert_eq!(ssd.reg_read32(REG_CC) & CC_EN, CC_EN);
        assert_eq!(ssd.ctrl_subsystem_reset().await, Ok(()));
        assert_eq!(csts(&ssd) & CSTS_NSSRO, CSTS_NSSRO, "NSSRO");
        assert_eq!(ssd.reg_read32(REG_CC) & CC_EN, 0, "CC cleared");
        ssd.reg_write32(REG_CSTS, CSTS_NSSRO); // write 1 to clear
        assert_eq!(csts(&ssd) & CSTS_NSSRO, 0);
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert!(ssd.identify_controller().await.is_ok());
    });
}

#[test]
fn interrupt_mask_holds_completions_of_that_vector() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.reg_write32(REG_INTMS, 1 << 1); // queue pair 1 uses vector 1
        assert_eq!(ssd.reg_read32(REG_INTMS), 2);
        assert_eq!(ssd.reg_read32(REG_INTMC), 2);
        let t = ssd.submit(Op::Read, 0, 1, hb).unwrap();
        embassy_time::Timer::after_millis(5).await;
        let w = embassy_futures::select::select(ssd.wait(t), embassy_time::Timer::after_millis(5)).await;
        assert!(matches!(w, embassy_futures::select::Either::Second(_)), "completion is held while masked");
        // masking another vector does not matter, clearing releases it
        ssd.reg_write32(REG_INTMS, 1 << 5);
        ssd.reg_write32(REG_INTMC, 1 << 1);
        assert_eq!(ssd.reg_read32(REG_INTMS), 1 << 5);
        let w = embassy_futures::select::select(ssd.wait(t), embassy_time::Timer::after_millis(5)).await;
        assert!(matches!(w, embassy_futures::select::Either::First(c) if c.status == Status::Success));
    });
}

#[test]
fn clearing_one_mask_leaves_the_other_vectors_held() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.create_io_queue_pair(2, 16).await.unwrap(); // vector 2
        let hb = ssd.host_alloc(2 * PAGE_SIZE);
        ssd.reg_write32(REG_INTMS, (1 << 1) | (1 << 2));
        let t1 = ssd.submit_on(1, Op::Read, 0, 1, hb).unwrap();
        let t2 = ssd.submit_on(2, Op::Read, 1, 1, hb + PAGE_SIZE as u64).unwrap();
        embassy_time::Timer::after_millis(5).await;
        ssd.reg_write32(REG_INTMC, 1 << 1);
        let a = embassy_futures::select::select(ssd.wait(t1), embassy_time::Timer::after_millis(5)).await;
        assert!(matches!(a, embassy_futures::select::Either::First(_)), "vector 1 released");
        let b = embassy_futures::select::select(ssd.wait(t2), embassy_time::Timer::after_millis(5)).await;
        assert!(matches!(b, embassy_futures::select::Either::Second(_)), "vector 2 still masked");
        ssd.reg_write32(REG_INTMC, 1 << 2);
        let b = embassy_futures::select::select(ssd.wait(t2), embassy_time::Timer::after_millis(5)).await;
        assert!(matches!(b, embassy_futures::select::Either::First(_)));
    });
}

#[test]
fn admin_completions_are_not_masked() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.reg_write32(REG_INTMS, 0xFFFF_FFFF);
        assert!(ssd.identify_controller().await.is_ok());
    });
}

#[test]
fn doorbells_are_checked() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let ev = ssd.async_event_request().unwrap();
        // SQ 1 tail and CQ 1 head in range: nothing happens
        ssd.reg_write32(REG_DOORBELL + 8, 3);
        ssd.reg_write32(REG_DOORBELL + 12, 3);
        ssd.reg_write32(REG_DOORBELL, 2); // admin SQ tail
        assert_eq!(ssd.regs.bad_doorbells(), 0);
        // CQ 3 does not exist
        ssd.reg_write32(REG_DOORBELL + 8 * 3 + 4, 0);
        assert_eq!(ssd.regs.bad_doorbells(), 1);
        let c = ssd.admin_wait(ev).await;
        assert_eq!(c.dw0 & 0xFF, AET_ERROR as u32);
        assert_eq!((c.dw0 >> 8) & 0xFF, 0, "Invalid Doorbell Register");
        assert_eq!((c.dw0 >> 16) & 0xFF, LID_ERROR as u32);
        // value beyond the queue size
        let _ = ssd.error_log(false).await; // reading the log re-arms the event
        let ev = ssd.async_event_request().unwrap();
        ssd.reg_write32(REG_DOORBELL + 8, QUEUE_DEPTH as u32);
        assert_eq!(ssd.regs.bad_doorbells(), 2);
        let c = ssd.admin_wait(ev).await;
        assert_eq!((c.dw0 >> 8) & 0xFF, 1, "Invalid Doorbell Write Value");
        // admin queue: AQA says 8 entries
        ssd.reg_write32(REG_DOORBELL, 8);
        assert_eq!(ssd.regs.bad_doorbells(), 3);
    });
}

#[test]
fn odd_accesses_are_harmless() {
    let ssd = Ssd::new();
    for off in [0x38, 0x3C, 0x40, 0x44, 0x48, 0x4C, 0x50, 0x54, 0xE00, 0xFFC] {
        if cfg!(feature = "cmb") && matches!(off, 0x38 | 0x3C | 0x50 | 0x54) {
            continue; // the CMB registers (tests/cmb_tests.rs)
        }
        if cfg!(feature = "pmr") && off == 0xE00 {
            continue; // PMRCAP (tests/pmr_tests.rs)
        }
        if cfg!(feature = "bootpart") && (0x40..=0x4C).contains(&off) {
            // BPINFO reads BPSZ = 1; the rest are zero at power-on (tests/bootpart_tests.rs)
            assert_eq!(ssd.reg_read32(off), if off == 0x40 { 1 } else { 0 }, "{off:#x}");
            continue;
        }
        assert_eq!(ssd.reg_read32(off), 0, "{off:#x}: CMB / boot partition / PMR are not implemented");
    }
    assert_eq!(ssd.reg_read32(REG_CC + 1), 0, "unaligned");
    ssd.reg_write32(REG_VS, 0xFFFF_FFFF); // read only
    ssd.reg_write64(REG_CAP, 0);
    assert_ne!(ssd.reg_read64(REG_CAP), 0);
    let _ = bring_up;
}

#[test]
fn queue_entry_sizes_are_checked_per_queue_type() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for (iosqes, iocqes) in [(5u32, 4u32), (6, 5)] {
            ssd.hold_in_reset();
            let asq = ssd.host_alloc(8 * 64);
            let acq = ssd.host_alloc(8 * 16);
            ssd.reg_write32(REG_AQA, 7 | (7 << 16));
            ssd.reg_write64(REG_ASQ, asq);
            ssd.reg_write64(REG_ACQ, acq);
            ssd.reg_write32(REG_CC, CC_EN | (6 << 4) | (iosqes << 16) | (iocqes << 20));
            while csts(&ssd) & CSTS_RDY == 0 {
                embassy_time::Timer::after_millis(1).await;
            }
            let cq = ssd.host_alloc(16 * 16);
            let sq = ssd.host_alloc(16 * 64);
            let c = ssd.admin(AdminCmd::create_io_cq(1, 16, cq, true, 1)).await.status;
            assert_eq!(c.is_success(), iocqes == 4, "CQ with IOCQES {iocqes}");
            if c.is_success() {
                let s = ssd.admin(AdminCmd::create_io_sq(1, 16, sq, 1, 0)).await.status;
                assert_eq!(s, NvmeStatus::INVALID_FIELD, "SQ with IOSQES {iosqes}");
            } else {
                assert_eq!(c, NvmeStatus::INVALID_FIELD);
            }
        }
    });
}

#[test]
fn cc_writes_during_a_reset_are_ignored_and_a_reset_restarts_the_timestamp() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_timestamp(5_000_000).await.is_success());
        let cc = ssd.reg_read32(REG_CC);
        ssd.reg_write32(REG_CC, cc & !CC_EN);
        ssd.reg_write32(REG_CC, cc); // enable again, too early: the reset is still running
        while csts(&ssd) & CSTS_RDY != 0 {
            embassy_time::Timer::after_millis(1).await;
        }
        embassy_time::Timer::after_millis(50).await;
        assert_eq!(ssd.reg_read32(REG_CC) & CC_EN, 0, "the early write was dropped");
        assert_eq!(csts(&ssd) & CSTS_RDY, 0);
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        let t = ssd.get_timestamp().await.unwrap();
        assert!(!t.host_set && t.ms < 1_000, "the timestamp counts from 0 after a reset: {t:?}");
    });
}
