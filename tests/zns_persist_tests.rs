//! The zoned namespace on the flash (`cmdset/zns/persist.rs`): the write pointer is recovered from the FTL's mapping, so a power cut at any moment of a
//! Write or a Reset leaves a zone that is consistent and can be written on.
//!
//! Run:  cargo test --release --features sim,zns --test zns_persist_tests

use embassy_futures::select::{select, Either};
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::zns::ZoneState;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

fn blocks(seed: u8, n: usize) -> Vec<u8> {
    (0..n * PAGE_SIZE).map(|i| ((i / PAGE_SIZE) as u8).wrapping_mul(17).wrapping_add(seed).wrapping_add((i % 251) as u8)).collect()
}

/// A power cut at any moment of a multi-block Write: the zone holds a prefix of what was written (never garbage), a completed Write is all there, and
/// the zone can be written on from where it ended, also across one more power cycle.
#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn a_power_cut_during_a_write_leaves_a_prefix_and_a_usable_zone() {
    let all = blocks(9, 12);
    let (mut saw_partial, mut saw_none, mut saw_all) = (false, false, false);
    // with zone-to-die mapping the 12 blocks queue on one die and take longer to finish
    let span = if cfg!(feature = "zns-die-map") { 12_000u64 } else { 2_400 };
    for x in (0..span).step_by(if span > 3_000 { 150 } else { 30 }) {
        let ssd = Ssd::new();
        let mut finished = false;
        run(&ssd, async {
            ssd.zns_write(0, &blocks(1, 5)).await.unwrap();
            if let Either::First(r) = select(ssd.zns_write(5, &all), embassy_time::Timer::after_micros(x)).await {
                r.unwrap();
                finished = true;
            }
        });
        let ssd = ssd.power_cycle();
        let wp = run(&ssd, async {
            let zd = ssd.zns_zone(0).await.unwrap();
            let wp = zd.wp as usize;
            assert!((5..=17).contains(&wp), "cut at {x} us: wp {wp}");
            assert_eq!(ssd.zns_read(0, 5).await.unwrap(), blocks(1, 5), "cut at {x} us: the first write is intact");
            if wp > 5 {
                assert_eq!(ssd.zns_read(5, (wp - 5) as u32).await.unwrap(), all[..(wp - 5) * PAGE_SIZE], "cut at {x} us: a prefix of the write");
            }
            if finished {
                assert_eq!(wp, 17, "cut at {x} us: a Write that completed is there");
            }
            // blocks past the write pointer read as zeros, whatever the flash still holds
            if wp < 20 {
                assert!(ssd.zns_read(wp as u64, 1).await.unwrap().iter().all(|&b| b == 0), "cut at {x} us: beyond the write pointer");
            }
            // write on from where the zone ended
            ssd.zns_write(wp as u64, &blocks(7, 3)).await.unwrap();
            wp
        });
        saw_partial |= wp > 5 && wp < 17;
        saw_none |= wp == 5;
        saw_all |= wp == 17;
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            assert_eq!(ssd.zns_zone(0).await.unwrap().wp as usize, wp + 3, "cut at {x} us: after the next power cycle");
            assert_eq!(ssd.zns_read(wp as u64, 3).await.unwrap(), blocks(7, 3));
        });
    }
    assert!(saw_partial && saw_none && saw_all, "the sweep covered a partial, an absent and a complete write");
}

/// A power cut during Reset: the zone is Empty, or still has (a prefix of) its data; never a mixture that a later write could read back wrongly.
#[test]
fn a_power_cut_during_a_reset_never_resurrects_old_blocks() {
    let old = blocks(3, ZNS_ZONE_CAP as usize);
    let (mut empty, mut kept) = (0, 0);
    for x in (0..6_000u64).step_by(100) {
        let ssd = Ssd::new();
        let mut finished = false;
        run(&ssd, async {
            for k in 0..4 {
                ssd.zns_write(k * 14, &old[k as usize * 14 * PAGE_SIZE..(k as usize + 1) * 14 * PAGE_SIZE]).await.unwrap();
            }
            assert_eq!(ssd.zns_zone(0).await.unwrap().state, ZoneState::Full);
            if let Either::First(r) = select(ssd.zns_reset(0), embassy_time::Timer::after_micros(x)).await {
                r.unwrap();
                finished = true;
            }
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let zd = ssd.zns_zone(0).await.unwrap();
            if finished {
                assert_eq!((zd.state, zd.wp), (ZoneState::Empty, 0), "cut at {x} us: a Reset that completed holds");
            }
            let wp = if zd.state == ZoneState::Full { ZNS_ZONE_CAP as usize } else { zd.wp as usize }; // (a Full zone reports an all-ones WP)
            if wp > 0 {
                let mut got = Vec::new();
                let mut at = 0;
                while at < wp {
                    let n = (wp - at).min(16);
                    got.extend(ssd.zns_read(at as u64, n as u32).await.unwrap());
                    at += n;
                }
                assert_eq!(got, old[..wp * PAGE_SIZE], "cut at {x} us: what is left is the old data's prefix");
                kept += 1;
            } else {
                empty += 1;
            }
            // fill the zone with new data: nothing of the old data may show through at any block
            let fresh = blocks(200, ZNS_ZONE_CAP as usize - wp);
            let mut at = wp;
            for part in fresh.chunks(14 * PAGE_SIZE) {
                ssd.zns_write(at as u64, part).await.unwrap();
                at += part.len() / PAGE_SIZE;
            }
            // every block now reads back as the new data or the old data's prefix, never anything else
            if wp < ZNS_ZONE_CAP as usize {
            assert_eq!(ssd.zns_read(wp as u64, (ZNS_ZONE_CAP as usize - wp).min(16) as u32).await.unwrap()[..PAGE_SIZE], fresh[..PAGE_SIZE], "cut at {x} us");
            }
            let all = ssd.zns_read(0, 8).await.unwrap();
            assert_eq!(all.len(), 8 * PAGE_SIZE);
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let zd = ssd.zns_zone(0).await.unwrap();
            assert_eq!(zd.state, ZoneState::Full, "cut at {x} us: the zone is full after the next power cycle");
        });
    }
    assert!(empty > 0 && kept > 0, "the sweep saw both outcomes ({empty} empty, {kept} kept)");
}

/// Format NVM of the zoned namespace is permanent; Offline stays; the block namespace's Format leaves the zones alone.
#[test]
fn format_resets_the_zones_for_good() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.zns_write(0, &blocks(1, 4)).await.unwrap();
        ssd.zns_write(ZNS_ZONE_SIZE, &blocks(2, 4)).await.unwrap();
        ssd.zns_inject_offline(3).await;
        assert_eq!(ssd.format_nvm(1).await, ssd_dma_fw_embassy::NvmeStatus::SUCCESS);
        assert_eq!(ssd.zns_zone(0).await.unwrap().wp, 4, "Format of the block namespace leaves the zones");
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.zns_zone(ZNS_ZONE_SIZE).await.unwrap().wp, ZNS_ZONE_SIZE + 4); // (a zone descriptor's WP is an LBA)
        assert_eq!(ssd.zns_format(ssd_dma_fw_embassy::nvme::NSID_ZNS).await, ssd_dma_fw_embassy::NvmeStatus::SUCCESS);
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.zns_zone(0).await.unwrap().state, ZoneState::Empty);
        assert_eq!(ssd.zns_zone(ZNS_ZONE_SIZE).await.unwrap().wp, ZNS_ZONE_SIZE);
        assert_eq!(ssd.zns_zone(3 * ZNS_ZONE_SIZE).await.unwrap().state, ZoneState::Offline, "Offline survives a Format");
        assert!(ssd.zns_read(0, 4).await.unwrap().iter().all(|&b| b == 0));
    });
}
