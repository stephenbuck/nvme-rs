//! MSI-X: vector table, pending bits, masks, and delivery of completion interrupts.
//!
//! Run:  cargo test --release --features sim --test msix_tests


use embassy_time::Timer;
use ssd_dma_fw_embassy::msix::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::{Op, Ssd, Status};

mod common;
use common::run;

async fn rd(ssd: &Ssd, lba: u64) {
    let hb = ssd.host_alloc(4096);
    assert_eq!(ssd.read(lba, 1, hb).await, Status::Success);
}

/// Table with vector `v` -> address `0xFEE0_0000 + v * 16`, data `0x40 + v`, all unmasked, MSI-X on.
fn setup(ssd: &Ssd) {
    for v in 0..NVEC {
        assert!(ssd.msix_table_write(v, 0xFEE0_0000 + v as u64 * 16, 0x40 + v as u32, false));
    }
    ssd.msix_set_enable(true);
}

#[test]
fn power_on_state_is_disabled_with_every_vector_masked() {
    let ssd = Ssd::new();
    assert_eq!(ssd.msix_control(), (false, false, NVEC));
    for v in 0..NVEC {
        assert_eq!(ssd.msix_table_read(v), Some(MsixEntry { addr: 0, data: 0, masked: true }));
    }
    assert_eq!(ssd.msix_table_read(NVEC), None);
    assert!(!ssd.msix_table_write(NVEC, 1, 2, false));
    assert_eq!(ssd.msix_pba(), 0);
    run(&ssd, async {
        rd(&ssd, 0).await; // I/O works without it and produces no message
        assert!(ssd.msix_take_messages().is_empty());
    });
}

#[test]
fn an_io_completion_becomes_a_message_for_its_vector() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        rd(&ssd, 0).await; // the default queue pair 1 uses vector 1
        let m = ssd.msix_take_messages();
        assert_eq!(m.len(), 1);
        assert_eq!((m[0].vector, m[0].addr, m[0].data), (1, 0xFEE0_0010, 0x41));
        assert!(ssd.msix_take_messages().is_empty(), "drained");
        assert_eq!(ssd.msix_sent(1), 1);
        assert_eq!(ssd.msix_pba(), 0);
    });
}

#[test]
fn admin_completions_use_vector_zero() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        let m = ssd.msix_take_messages();
        assert_eq!(m.iter().map(|x| (x.vector, x.data)).collect::<Vec<_>>(), vec![(0, 0x40)]);
    });
}

#[test]
fn nothing_is_sent_while_disabled_and_enabling_does_not_replay() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for v in 0..NVEC {
            ssd.msix_table_write(v, 0x1000, 7, false);
        }
        rd(&ssd, 0).await;
        assert!(ssd.msix_take_messages().is_empty());
        ssd.msix_set_enable(true);
        assert!(ssd.msix_take_messages().is_empty());
        assert_eq!(ssd.msix_pba(), 0, "disabled: nothing went pending either");
        rd(&ssd, 0).await;
        assert_eq!(ssd.msix_take_messages().len(), 1);
        // disabling again stops them
        ssd.msix_set_enable(false);
        rd(&ssd, 0).await;
        assert!(ssd.msix_take_messages().is_empty());
    });
}

#[test]
fn a_masked_vector_sets_its_pending_bit_and_sends_once_when_unmasked() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        ssd.msix_table_write(1, 0xFEE0_0010, 0x41, true); // mask vector 1
        for l in 0..3 {
            rd(&ssd, l).await; // the completions themselves are posted
        }
        assert!(ssd.msix_take_messages().is_empty());
        assert_eq!(ssd.msix_pba(), 1 << 1, "one pending bit however many interrupts");
        ssd.msix_table_write(1, 0xFEE0_0010, 0x41, false);
        let m = ssd.msix_take_messages();
        assert_eq!(m.len(), 1, "merged into one message");
        assert_eq!((m[0].vector, m[0].data), (1, 0x41));
        assert_eq!(ssd.msix_pba(), 0);
        // a message uses the address and data in the table at the time it goes out
        ssd.msix_table_write(1, 0xAAAA_0000, 0x99, true);
        rd(&ssd, 0).await;
        ssd.msix_table_write(1, 0xBBBB_0000, 0x77, false);
        let m = ssd.msix_take_messages();
        assert_eq!((m[0].addr, m[0].data), (0xBBBB_0000, 0x77));
    });
}

#[test]
fn the_function_mask_holds_every_vector() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        ssd.msix_set_function_mask(true);
        assert_eq!(ssd.msix_control(), (true, true, NVEC));
        rd(&ssd, 0).await;
        assert!(ssd.get_feature(FID_ARBITRATION).await.status.is_success());
        assert!(ssd.msix_take_messages().is_empty());
        assert_eq!(ssd.msix_pba(), 0b11, "vectors 0 and 1");
        ssd.msix_set_function_mask(false);
        let mut v: Vec<u16> = ssd.msix_take_messages().iter().map(|m| m.vector).collect();
        v.sort();
        assert_eq!(v, vec![0, 1]);
        assert_eq!(ssd.msix_pba(), 0);
    });
}

#[test]
fn a_masked_vector_stays_pending_under_a_function_unmask() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        ssd.msix_set_function_mask(true);
        ssd.msix_table_write(1, 0x10, 1, true);
        rd(&ssd, 0).await;
        ssd.msix_set_function_mask(false);
        assert!(ssd.msix_take_messages().is_empty(), "the vector's own mask is still set");
        assert_eq!(ssd.msix_pba(), 1 << 1);
    });
}

#[test]
fn enabling_with_everything_masked_leaves_interrupts_pending() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.msix_set_enable(true); // the table is all masked
        rd(&ssd, 0).await;
        assert!(ssd.msix_take_messages().is_empty());
        assert_eq!(ssd.msix_pba(), 1 << 1);
    });
}

#[test]
fn coalescing_gives_one_message_per_vector_per_flush() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        // aggregation time 1 ms (10 x 100 us), threshold 16 commands
        assert!(ssd.set_feature(FID_IRQ_COALESCING, (10 << 8) | 15).await.status.is_success());
        ssd.msix_take_messages();
        let hb = ssd.host_alloc(4096 * 5);
        let tickets: Vec<_> = (0..5u64).map(|i| ssd.submit(Op::Read, i, 1, hb + i * 4096).unwrap()).collect();
        for t in tickets {
            assert_eq!(ssd.wait(t).await.status, Status::Success);
        }
        let m = ssd.msix_take_messages();
        let on1 = m.iter().filter(|x| x.vector == 1).count();
        assert_eq!(on1, 1, "five completions, one interrupt: {m:?}");
    });
}

#[test]
fn without_coalescing_every_completion_interrupts() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        let hb = ssd.host_alloc(4096 * 4);
        let tickets: Vec<_> = (0..4u64).map(|i| ssd.submit(Op::Read, i, 1, hb + i * 4096).unwrap()).collect();
        for t in tickets {
            ssd.wait(t).await;
        }
        assert_eq!(ssd.msix_take_messages().iter().filter(|x| x.vector == 1).count(), 4);
    });
}

#[test]
fn a_queue_without_interrupts_sends_none_and_other_queues_use_their_own_vector() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        // queue pair 2: completion queue created with IEN = 0
        let cq = ssd.host_alloc(16 * 16);
        let sq = ssd.host_alloc(16 * 64);
        assert!(ssd.admin(AdminCmd::create_io_cq(2, 16, cq, false, 2)).await.status.is_success());
        assert!(ssd.admin(AdminCmd::create_io_sq(2, 16, sq, 2, 0)).await.status.is_success());
        // queue pair 3 with vector 7
        let cq3 = ssd.host_alloc(16 * 16);
        let sq3 = ssd.host_alloc(16 * 64);
        assert!(ssd.admin(AdminCmd::create_io_cq(3, 16, cq3, true, 7)).await.status.is_success());
        assert!(ssd.admin(AdminCmd::create_io_sq(3, 16, sq3, 3, 0)).await.status.is_success());
        ssd.msix_take_messages();
        let hb = ssd.host_alloc(4096);
        let t = ssd.submit_on(2, Op::Read, 0, 1, hb).unwrap();
        assert_eq!(ssd.wait(t).await.status, Status::Success);
        assert!(ssd.msix_take_messages().is_empty(), "IEN = 0");
        assert_eq!(ssd.msix_pba(), 0);
        let t = ssd.submit_on(3, Op::Read, 0, 1, hb).unwrap();
        assert_eq!(ssd.wait(t).await.status, Status::Success);
        let m = ssd.msix_take_messages();
        assert_eq!(m.iter().map(|x| (x.vector, x.data)).collect::<Vec<_>>(), vec![(7, 0x47)]);
    });
}

#[test]
fn intms_is_ignored_while_msix_is_enabled_and_enabling_releases_what_it_held() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // INTMS holds the completion of vector 1 back (the old behaviour)
        ssd.reg_write32(REG_INTMS, 1 << 1);
        let hb = ssd.host_alloc(4096);
        let t = ssd.submit(Op::Read, 0, 1, hb).unwrap();
        Timer::after_millis(2).await;
        assert!(!ssd.is_complete(t), "held by INTMS");
        // switching to MSI-X releases it (and with the table masked it goes pending)
        ssd.msix_set_enable(true);
        assert_eq!(ssd.wait(t).await.status, Status::Success);
        // from now on INTMS does nothing
        setup(&ssd);
        ssd.msix_take_messages();
        rd(&ssd, 1).await;
        assert_eq!(ssd.msix_take_messages().len(), 1);
    });
}

#[test]
fn a_controller_reset_does_not_touch_msix_but_a_power_cycle_does() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        ssd.msix_set_function_mask(true);
        ssd.ctrl_disable().await.ok();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.msix_control(), (true, true, NVEC));
        assert_eq!(ssd.msix_table_read(3).unwrap().data, 0x43);
    });
    let ssd = ssd.power_cycle();
    assert_eq!(ssd.msix_control(), (false, false, NVEC));
    assert!(ssd.msix_table_read(3).unwrap().masked);
}

#[test]
fn messages_carry_the_time_they_were_sent() {
    let ssd = Ssd::new();
    run(&ssd, async {
        setup(&ssd);
        Timer::after_millis(5).await;
        let t0 = ssd_dma_fw_embassy::time::now_ns();
        rd(&ssd, 0).await;
        let m = ssd.msix_take_messages();
        assert!(m[0].at_ns >= t0 && m[0].at_ns <= ssd_dma_fw_embassy::time::now_ns());
    });
}

// ---- Interrupt Vector Configuration (FID 09h) -------------------------------------------------------

#[test]
fn coalescing_can_be_disabled_per_vector() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // aggregation time 1 ms (TIME = 10 x 100 us), threshold 32 completions: a lone read waits for the timer
        assert!(ssd.set_feature(FID_IRQ_COALESCING, 31 | 10 << 8).await.status.is_success());
        let hb = ssd.host_alloc(4096);
        let slow = ssd.execute(Op::Read, 0, 1, hb).await.latency_ns;
        assert!(slow >= 1_000_000, "coalesced: {slow}");
        for iv in 0..NVEC as u16 {
            assert_eq!(ssd.get_irq_vector_config(iv).await, Ok(false));
            assert!(ssd.set_irq_vector_config(iv, true).await.is_success());
            assert_eq!(ssd.get_irq_vector_config(iv).await, Ok(true));
        }
        let fast = ssd.execute(Op::Read, 1, 1, hb).await.latency_ns;
        assert!(fast < 500_000, "not coalesced: {fast}");
        for iv in 0..NVEC as u16 {
            assert!(ssd.set_irq_vector_config(iv, false).await.is_success());
        }
        assert!(ssd.execute(Op::Read, 2, 1, hb).await.latency_ns >= 1_000_000);
    });
}

#[test]
fn vector_config_argument_checks() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.set_irq_vector_config(NVEC as u16, true).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.get_irq_vector_config(NVEC as u16).await, Err(NvmeStatus::INVALID_FIELD));
        let save = AdminCmd { cdw11: (NVEC as u32) | (1 << 16), ..AdminCmd::set_features(FID_IRQ_VECTOR_CONFIG, 0, true) };
        assert_eq!(ssd.admin(save).await.status, NvmeStatus::INVALID_FIELD); // a bad vector is not saved either
        let junk = AdminCmd { cdw11: 1 << 20, ..AdminCmd::set_features(FID_IRQ_VECTOR_CONFIG, 0, false) };
        assert_eq!(ssd.admin(junk).await.status, NvmeStatus::INVALID_FIELD);
        // a reset puts coalescing back on every vector
        assert!(ssd.set_irq_vector_config(3, true).await.is_success());
        ssd.ctrl_disable().await.unwrap();
        let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.get_irq_vector_config(3).await, Ok(false));
    });
}
