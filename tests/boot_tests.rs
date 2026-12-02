//! embassy-boot style trial boot / revert on NOR image slots.
//!
//! Run:  cargo test --release --features sim --test boot_tests

use std::future::Future;

use ssd_dma_fw_embassy::boot::*;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::fwupdate::*;
use ssd_dma_fw_embassy::nor::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{sim, Ssd};

fn flash() -> SimNor {
    SimNor::new(4 * 1024 * 1024 + 4096 * 8)
}

/// One boot of the controller from `f`.
fn boot<R, B: Future<Output = R>>(f: &SimNor, body: impl FnOnce(&'static Ssd) -> B) -> R {
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    sim::run(ssd.drive_with_nor(f.clone(), body(ssd))).expect("mount")
}

fn img(rev: &str, n: usize) -> Vec<u8> {
    build_fw_image(rev, 0, &(0..n).map(|i| (i as u8).wrapping_add(rev.as_bytes()[1])).collect::<Vec<_>>())
}

async fn rev(ssd: &Ssd) -> String {
    let l = ssd.fw_slot_info().await.unwrap();
    l.revs[l.active as usize - 1].clone().unwrap().trim().to_string()
}

async fn update(ssd: &Ssd, r: &str) {
    let im = img(r, 9000);
    let mut u = ssd.boot_updater();
    u.write_firmware(0, &im[..(im.len() / 4 * 4)]).await.unwrap();
}

#[test]
fn factory_boot_then_trial_then_confirm() {
    let f = flash();
    boot(&f, |ssd| async move {
        assert_eq!(ssd.boot_state(), BootState::Boot);
        assert_eq!(rev(ssd).await, std::str::from_utf8(FIRMWARE).unwrap());
        // download + commit "replace and activate at reset": nothing changes until the reset
        let im = img("v2", 9000);
        let mut u = ssd.boot_updater();
        u.write_firmware(0, &pad4(&im)).await.unwrap();
        u.mark_updated().await.unwrap();
        assert_eq!(rev(ssd).await, std::str::from_utf8(FIRMWARE).unwrap());
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 2);
    });
    // reset: the new image runs, on trial
    boot(&f, |ssd| async move {
        let i = ssd.boot_info();
        assert_eq!((i.state, i.trial, i.prev, i.swaps), (BootState::Swap, 2, 1, 1));
        assert_eq!(rev(ssd).await, "v2");
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 0);
        // the application is healthy
        ssd.boot_updater().mark_booted().await.unwrap();
        assert_eq!(ssd.boot_updater().get_state(), BootState::Boot);
    });
    // and it stays
    boot(&f, |ssd| async move {
        assert_eq!(ssd.boot_state(), BootState::Boot);
        assert_eq!(rev(ssd).await, "v2");
        assert_eq!(ssd.boot_info().reverts, 0);
    });
}

fn pad4(b: &[u8]) -> Vec<u8> {
    let mut v = b.to_vec();
    while v.len() % 4 != 0 {
        v.push(0);
    }
    v
}

#[test]
fn unconfirmed_trial_is_reverted() {
    let f = flash();
    boot(&f, |ssd| async move {
        let mut u = ssd.boot_updater();
        u.write_firmware(0, &pad4(&img("v2", 9000))).await.unwrap();
        u.mark_updated().await.unwrap();
    });
    boot(&f, |ssd| async move {
        assert_eq!(rev(ssd).await, "v2");
        assert_eq!(ssd.boot_state(), BootState::Swap);
        // ... crashes before confirming
    });
    boot(&f, |ssd| async move {
        let i = ssd.boot_info();
        assert_eq!((i.state, i.reverts, i.trial), (BootState::Revert, 1, 0));
        assert_eq!(rev(ssd).await, std::str::from_utf8(FIRMWARE).unwrap());
        // the rejected image is still in its slot for analysis
        assert!(ssd.fw_slot_info().await.unwrap().revs[1].is_some());
    });
    // resets in Revert state change nothing, until the application says all is well
    boot(&f, |ssd| async move {
        assert_eq!(ssd.boot_state(), BootState::Revert);
        assert_eq!(ssd.boot_info().reverts, 1);
        ssd.boot_mark_booted().await.unwrap();
    });
    boot(&f, |ssd| async move {
        assert_eq!(ssd.boot_state(), BootState::Boot);
        assert_eq!(rev(ssd).await, std::str::from_utf8(FIRMWARE).unwrap());
    });
}

#[test]
fn chain_of_updates_reverts_to_the_last_confirmed() {
    let f = flash();
    for r in ["v2", "v3"] {
        boot(&f, |ssd| async move {
            if ssd.boot_state() == BootState::Swap {
                ssd.boot_mark_booted().await.unwrap();
            }
            update(ssd, r).await;
            ssd.boot_updater().mark_updated().await.unwrap();
        });
    }
    boot(&f, |ssd| async move {
        assert_eq!(rev(ssd).await, "v3");
        let i = ssd.boot_info();
        assert_eq!((i.state, i.prev), (BootState::Swap, 2)); // v2 was confirmed before v3 was started
        assert_eq!(i.swaps, 2);
    });
    boot(&f, |ssd| async move {
        assert_eq!(rev(ssd).await, "v2");
        assert_eq!(ssd.boot_state(), BootState::Revert);
    });
}

#[test]
fn commit_action_2_activates_an_existing_slot_as_a_trial() {
    let f = flash();
    boot(&f, |ssd| async move {
        update(ssd, "v2").await;
        assert_eq!(ssd.fw_commit(2, 0).await, NvmeStatus::SUCCESS); // replace slot 2 only
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 0);
        assert_eq!(ssd.fw_commit(2, 2).await, NvmeStatus::SUCCESS); // activate slot 2 at reset
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 2);
    });
    boot(&f, |ssd| async move {
        assert_eq!((rev(ssd).await.as_str(), ssd.boot_state()), ("v2", BootState::Swap));
    });
}

#[test]
fn corrupt_images_never_boot() {
    // 1) a pending image that is damaged on the chip is not started
    let f = flash();
    boot(&f, |ssd| async move {
        update(ssd, "v2").await;
        ssd.boot_updater().mark_updated().await.unwrap();
    });
    f.corrupt(NOR_LOG_SECTORS * 4096 + FW_IMAGE_MAX + 5000, 0x80);
    boot(&f, |ssd| async move {
        assert_eq!(rev(ssd).await, std::str::from_utf8(FIRMWARE).unwrap());
        let i = ssd.boot_info();
        assert_eq!((i.state, i.swaps, i.reverts), (BootState::Boot, 0, 0));
        assert_eq!(ssd.nor_stats().bad_images, 1);
        assert_eq!(ssd.fw_slot_info().await.unwrap().next, 0);
    });

    // 2) the trial image is fine at first, then damaged: the next reset falls back to the previous slot
    let f = flash();
    boot(&f, |ssd| async move {
        update(ssd, "v2").await;
        ssd.boot_updater().mark_updated().await.unwrap();
    });
    boot(&f, |ssd| async move {
        assert_eq!(rev(ssd).await, "v2");
    });
    f.corrupt(NOR_LOG_SECTORS * 4096 + FW_IMAGE_MAX + 100, 0x02);
    boot(&f, |ssd| async move {
        assert_eq!(rev(ssd).await, std::str::from_utf8(FIRMWARE).unwrap());
        let i = ssd.boot_info();
        assert_eq!(i.state, BootState::Revert);
        assert!(i.reverts >= 1 || i.fallbacks >= 1);
    });
}

#[test]
fn interrupted_update_leaves_the_running_image_alone() {
    let f = flash();
    boot(&f, |ssd| {
        let f = f.clone();
        async move {
            update(ssd, "v2").await;
            f.cut_power_after(5);
            assert!(ssd.boot_updater().mark_updated().await.is_err());
        }
    });
    f.restore_power();
    boot(&f, |ssd| async move {
        assert_eq!(rev(ssd).await, std::str::from_utf8(FIRMWARE).unwrap());
        assert_eq!(ssd.boot_info().swaps, 0);
        assert_eq!(ssd.boot_state(), BootState::Boot);
        // the slot is free again and the update can be redone
        update(ssd, "v2").await;
        ssd.boot_updater().mark_updated().await.unwrap();
    });
    boot(&f, |ssd| async move {
        assert_eq!(rev(ssd).await, "v2");
    });
}

#[test]
fn updater_checks_and_no_nor_behaviour() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let mut u = ssd.boot_updater();
        assert_eq!(u.write_firmware(100, &[0u8; 8]).await, Err(NvmeStatus::INVALID_FIELD)); // offset granularity
        assert_eq!(u.write_firmware(0, &[0u8; 6]).await, Err(NvmeStatus::INVALID_FIELD)); // dwords
        assert_eq!(u.mark_updated().await, Err(NvmeStatus::FW_INVALID_IMAGE)); // nothing downloaded
        // without NOR there is no bootloader decision: a pending slot just becomes active at power-up
        u.write_firmware(0, &pad4(&img("v2", 5000))).await.unwrap();
        u.mark_updated().await.unwrap();
    }));
    let ssd = ssd.power_cycle();
    sim::run(ssd.drive(async {
        assert_eq!(rev(&ssd).await, "v2");
        assert_eq!(ssd.boot_state(), BootState::Boot);
    }));
}
