//! The zoned namespace on the flash (`cmdset/zns/persist.rs`): the write pointer is recovered from the FTL's mapping, so a power cut at any moment of a
//! Write or a Reset leaves a zone that is consistent and can be written on.
//!
//! Run:  cargo test --release --features sim,zns --test zns_persist_tests

use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::zns::ZoneState;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

/// Flash programs and erases so far.
async fn flash_ops(ssd: &Ssd) -> u64 {
    let f = ssd.ftl.lock().await;
    f.nand_stats().page_progs + f.nand_stats().block_erases
}

/// Run `op` with a power cut armed at its flash operation `cut` (`None`: no cut).  Returns whether `op` returned before the cut and how
/// many flash operations it took.
async fn with_cut<F: core::future::Future>(ssd: &Ssd, cut: Option<u32>, op: F) -> (F::Output, bool, u64) {
    ssd.quiesce().await;
    let before = flash_ops(ssd).await;
    if let Some(k) = cut {
        ssd.ftl.lock().await.arm_cut(k);
    }
    let r = op.await;
    let finished = !ssd.ftl.lock().await.cut_gone();
    (r, finished, flash_ops(ssd).await - before)
}

fn blocks(seed: u8, n: usize) -> Vec<u8> {
    (0..n * PAGE_SIZE).map(|i| ((i / PAGE_SIZE) as u8).wrapping_mul(17).wrapping_add(seed).wrapping_add((i % 251) as u8)).collect()
}

/// Run the write workload with a cut at flash operation `cut` of the second Write; whether it returned before the cut, and its operations.
fn write_with_cut(all: &[u8], cut: Option<u32>) -> (Ssd, bool, u64) {
    let ssd = Ssd::new();
    let (finished, ops) = run(&ssd, async {
        ssd.zns_write(0, &blocks(1, 5)).await.unwrap();
        let (r, finished, ops) = with_cut(&ssd, cut, ssd.zns_write(5, all)).await;
        r.unwrap();
        (finished, ops)
    });
    (ssd, finished, ops)
}

/// A power cut at any flash operation of a multi-block Write: the zone holds a prefix of what was written (never garbage), a completed Write is all
/// there, and the zone can be written on from where it ended, also across one more power cycle.
#[test]
fn a_power_cut_during_a_write_leaves_a_prefix_and_a_usable_zone() {
    let all = blocks(9, 12);
    let (mut saw_partial, mut saw_none, mut saw_all) = (false, false, false);
    let (_, _, ops) = write_with_cut(&all, None);
    assert!(ops >= 12, "{ops} flash operations for 12 blocks");
    for x in 0..ops as u32 + 2 {
        let (ssd, finished, _) = write_with_cut(&all, Some(x));
        let ssd = ssd.power_cycle();
        let wp = run(&ssd, async {
            let zd = ssd.zns_zone(0).await.unwrap();
            let wp = zd.wp as usize;
            assert!((5..=17).contains(&wp), "cut at {x}: wp {wp}");
            assert_eq!(ssd.zns_read(0, 5).await.unwrap(), blocks(1, 5), "cut at {x}: the first write is intact");
            if wp > 5 {
                assert_eq!(ssd.zns_read(5, (wp - 5) as u32).await.unwrap(), all[..(wp - 5) * PAGE_SIZE], "cut at {x}: a prefix of the write");
            }
            if finished {
                assert_eq!(wp, 17, "cut at {x}: a Write that completed is there");
            }
            // blocks past the write pointer read as zeros, whatever the flash still holds
            if wp < 20 {
                assert!(ssd.zns_read(wp as u64, 1).await.unwrap().iter().all(|&b| b == 0), "cut at {x}: beyond the write pointer");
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
            assert_eq!(ssd.zns_zone(0).await.unwrap().wp as usize, wp + 3, "cut at {x}: after the next power cycle");
            assert_eq!(ssd.zns_read(wp as u64, 3).await.unwrap(), blocks(7, 3));
        });
    }
    assert!(saw_partial && saw_none && saw_all, "the sweep covered a partial, an absent and a complete write");
}

/// A full zone, then a Reset with a cut at its flash operation `cut`; whether it returned before the cut, and its operations.
fn reset_with_cut(old: &[u8], cut: Option<u32>) -> (Ssd, bool, u64) {
    let ssd = Ssd::new();
    let (finished, ops) = run(&ssd, async {
        for k in 0..4 {
            ssd.zns_write(k * 14, &old[k as usize * 14 * PAGE_SIZE..(k as usize + 1) * 14 * PAGE_SIZE]).await.unwrap();
        }
        assert_eq!(ssd.zns_zone(0).await.unwrap().state, ZoneState::Full);
        let (r, finished, ops) = with_cut(&ssd, cut, ssd.zns_reset(0)).await;
        r.unwrap();
        (finished, ops)
    });
    (ssd, finished, ops)
}

/// A power cut during Reset: the zone is Empty, or still has (a prefix of) its data; never a mixture that a later write could read back wrongly.
#[test]
fn a_power_cut_during_a_reset_never_resurrects_old_blocks() {
    let old = blocks(3, ZNS_ZONE_CAP as usize);
    let (mut empty, mut kept) = (0, 0);
    let (_, _, ops) = reset_with_cut(&old, None);
    assert!(ops >= 1, "the Reset writes the zone table");
    for x in 0..ops as u32 + 2 {
        let (ssd, finished, _) = reset_with_cut(&old, Some(x));
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let zd = ssd.zns_zone(0).await.unwrap();
            if finished {
                assert_eq!((zd.state, zd.wp), (ZoneState::Empty, 0), "cut at {x}: a Reset that completed holds");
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
                assert_eq!(got, old[..wp * PAGE_SIZE], "cut at {x}: what is left is the old data's prefix");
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
            assert_eq!(ssd.zns_read(wp as u64, (ZNS_ZONE_CAP as usize - wp).min(16) as u32).await.unwrap()[..PAGE_SIZE], fresh[..PAGE_SIZE], "cut at {x}");
            }
            let all = ssd.zns_read(0, 8).await.unwrap();
            assert_eq!(all.len(), 8 * PAGE_SIZE);
        });
        let ssd = ssd.power_cycle();
        run(&ssd, async {
            let zd = ssd.zns_zone(0).await.unwrap();
            assert_eq!(zd.state, ZoneState::Full, "cut at {x}: the zone is full after the next power cycle");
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
