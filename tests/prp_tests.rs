//! PRP data pointers: page list, list page pool, PRP1/PRP2/chained lists, errors,
//! and use by the NVM, ZNS, KV and admin data paths.
//!
//! Run:  cargo test --release --features sim --test prp_tests


use ssd_dma_fw_embassy::config::*;
#[cfg(all(feature = "kv", feature = "zns"))]
use ssd_dma_fw_embassy::kv::kv_cdw;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::prp::*;
use ssd_dma_fw_embassy::{AdminCmd, NvmeVersion, Op, Ssd, Status};

mod common;
use common::run;

fn pat(len: usize, seed: u8) -> Vec<u8> {
    (0..len).map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed).wrapping_add((i >> 8) as u8)).collect()
}

const P: u64 = PAGE_SIZE as u64;

fn entries(ssd: &Ssd, at: u64, n: usize) -> Vec<u64> {
    ssd.host_copy_out(at, n * 8).chunks(8).map(|c| u64::from_le_bytes(c.try_into().unwrap())).collect()
}

// ---- PageList --------------------------------------------------------------------------------------

#[test]
fn page_list_coalesces_and_slices() {
    let mut l = PageList::new();
    assert!(l.is_empty());
    l.push(0x1000, 0x800);
    l.push(0x1800, 0x800); // adjacent: merges
    l.push(0x2000, 0x1000); // still adjacent
    l.push(0x9000, 0x1000); // gap: new segment
    l.push(0x5000, 0); // empty pushes vanish
    assert_eq!(l.segments(), &[(0x1000, 0x2000), (0x9000, 0x1000)]);
    assert_eq!(l.len(), 0x3000);

    // slices cut across segment boundaries
    assert_eq!(l.range(0, 0x3000).collect::<Vec<_>>(), vec![(0x1000, 0x2000), (0x9000, 0x1000)]);
    assert_eq!(l.range(0x1800, 0x1000).collect::<Vec<_>>(), vec![(0x2800, 0x800), (0x9000, 0x800)]);
    assert_eq!(l.range(0x2000, 0x100).collect::<Vec<_>>(), vec![(0x9000, 0x100)]);
    assert_eq!(l.range(0x10, 0x20).collect::<Vec<_>>(), vec![(0x1010, 0x20)]);
    assert_eq!(l.range(0x300, 0).count(), 0);

    // DMA chains: staging buffer addresses advance, host addresses follow the segments
    let d = l.descs_in(0x1800, 0x1000, 0x8000_0000);
    let v: Vec<_> = d.iter().map(|d| (d.src, d.dst, d.len)).collect();
    assert_eq!(v, vec![(0x2800, 0x8000_0000, 0x800), (0x9000, 0x8000_0800, 0x800)]);
    let d = l.descs_out(0x1800, 0x1000, 0x8000_0000);
    let v: Vec<_> = d.iter().map(|d| (d.src, d.dst, d.len)).collect();
    assert_eq!(v, vec![(0x8000_0000, 0x2800, 0x800), (0x8000_0800, 0x9000, 0x800)]);
}

// ---- host-side PRP construction --------------------------------------------------------------------------

#[test]
fn builder_layouts() {
    let ssd = Ssd::new();
    // one page: PRP2 unused
    let b = ssd.host_prp_buf(PAGE_SIZE, 0);
    assert_eq!((b.prp1, b.prp2, b.list_pages.len()), (b.pages[0], 0, 0));
    let b = ssd.host_prp_buf(100, 2048);
    assert_eq!((b.prp1, b.prp2), (b.pages[0] + 2048, 0));
    // two pages: PRP2 is the second data page, no list
    let b = ssd.host_prp_buf(PAGE_SIZE, 512);
    assert_eq!(b.pages.len(), 2);
    assert_eq!((b.prp1, b.prp2, b.list_pages.len()), (b.pages[0] + 512, b.pages[1], 0));
    // three or more: PRP2 is a list
    let b = ssd.host_prp_buf(3 * PAGE_SIZE, 0);
    assert_eq!(b.list_pages, vec![b.prp2]);
    assert_eq!(entries(&ssd, b.prp2, 2), vec![b.pages[1], b.pages[2]]);
    // the pages really are scattered
    assert!(b.pages.windows(2).all(|w| w[1] + P != w[0] && w[0] + P != w[1] || w[0] == w[1] + P));
    assert!(b.pages[0] > b.pages[1]);

    // a list placed near the end of its page chains: 2 entries fit, the last one is the chain pointer
    let pages = ssd.host_alloc_pages(17);
    let b = ssd.prp_build_at(&pages, 64, 16 * PAGE_SIZE, PAGE_SIZE - 16);
    assert_eq!(b.prp1, pages[0] + 64);
    assert_eq!(b.list_pages.len(), 2);
    assert_eq!(b.prp2, b.list_pages[0]);
    assert_eq!(b.prp2 % P, P - 16);
    assert_eq!(entries(&ssd, b.prp2, 2), vec![pages[1], b.list_pages[1]]);
    assert_eq!(entries(&ssd, b.list_pages[1], 15), pages[2..].to_vec());

    // scatter / gather of data through the buffer
    let b = ssd.host_prp_buf(10_000, 100);
    let d = pat(10_000, 3);
    ssd.prp_write_data(&b, &d);
    assert_eq!(ssd.prp_read_data(&b), d);
    assert_eq!(ssd.host_copy_out(b.pages[0] + 100, 4), d[..4]);
    assert_eq!(ssd.host_copy_out(b.pages[1], 4), d[PAGE_SIZE - 100..PAGE_SIZE - 96]);
}

// ---- NVM Read / Write -----------------------------------------------------------------------------------------

#[test]
fn io_round_trip_with_any_buffer_shape() {
    let ssd = Ssd::new();
    let flat = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, async {
        let mut lba = 0u64;
        let mut want_fetches = 0u64;
        for &n in &[1u32, 2, 3, 8, 16] {
            for &off in &[0usize, 4, 2048, 4092] {
                let len = n as usize * PAGE_SIZE;
                let data = pat(len, (n as u8) ^ (off as u8));
                // write from a scattered PRP buffer, read back into a flat buffer
                let wb = ssd.host_prp_buf(len, off);
                ssd.prp_write_data(&wb, &data);
                if wb.pages.len() >= 3 {
                    want_fetches += 1;
                }
                assert_eq!(ssd.write_prp(lba, n, &wb).await, Status::Success, "write n={n} off={off}");
                assert_eq!(ssd.read(lba, n, flat).await, Status::Success);
                assert_eq!(ssd.host_copy_out(flat, len), data, "write n={n} off={off}");
                // read into a scattered buffer with a different offset
                let rb = ssd.host_prp_buf(len, (off + 8) % PAGE_SIZE);
                if rb.pages.len() >= 3 {
                    want_fetches += 1;
                }
                assert_eq!(ssd.read_prp(lba, n, &rb).await, Status::Success);
                assert_eq!(ssd.prp_read_data(&rb), data, "read n={n} off={off}");
                lba += 16;
            }
        }
        let st = ssd.prp_stats();
        assert_eq!(st.list_fetches, want_fetches);
        assert_eq!(st.walks, 2 * 5 * 4);
        assert_eq!((st.errors, st.chain_hops), (0, 0));
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES);
    });
}

#[test]
fn contiguous_prp_buffers_coalesce_and_flat_buffers_need_no_walk() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // 16 contiguous pages described by PRPs: resolves to a single segment
        let base = ssd.host_alloc(16 * PAGE_SIZE);
        let pages: Vec<u64> = (0..16).map(|i| base + i * P).collect();
        let b = ssd.prp_build(&pages, 0, 16 * PAGE_SIZE);
        let pl = ssd.prp_resolve(b.prp1, b.prp2, 16 * PAGE_SIZE).await.unwrap();
        assert_eq!(pl.segments(), &[(base, 16 * PAGE_SIZE as u32)]);
        // flat commands do not touch the PRP engine at all
        let before = ssd.prp_stats();
        let hb = ssd.host_alloc(4 * PAGE_SIZE);
        ssd.host_fill(hb, 4 * PAGE_SIZE, 0x5A);
        assert_eq!(ssd.write(0, 4, hb).await, Status::Success);
        assert_eq!(ssd.read(0, 4, hb).await, Status::Success);
        assert_eq!(ssd.prp_stats(), before);
    });
}

#[test]
fn chained_lists() {
    let ssd = Ssd::new();
    let flat = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, async {
        // list with room for 2 entries: 1 data entry + chain pointer, 15 entries in the next page
        let len = 16 * PAGE_SIZE;
        let data = pat(len, 9);
        let pages = ssd.host_alloc_pages(17);
        let wb = ssd.prp_build_at(&pages, 64, len, PAGE_SIZE - 16);
        ssd.prp_write_data(&wb, &data);
        assert_eq!(ssd.write_prp(0, 16, &wb).await, Status::Success);
        assert_eq!(ssd.read(0, 16, flat).await, Status::Success);
        assert_eq!(ssd.host_copy_out(flat, len), data);
        let st = ssd.prp_stats();
        assert_eq!((st.list_fetches, st.chain_hops, st.entries), (2, 1, 2 + 15));

        // list at the last qword of its page: that entry can only be the chain pointer
        let pages = ssd.host_alloc_pages(16);
        let rb = ssd.prp_build_at(&pages, 0, len, PAGE_SIZE - 8);
        assert_eq!(rb.list_pages.len(), 2);
        let before = ssd.prp_stats();
        assert_eq!(ssd.read_prp(0, 16, &rb).await, Status::Success);
        assert_eq!(ssd.prp_read_data(&rb), data);
        let st = ssd.prp_stats();
        assert_eq!((st.list_fetches - before.list_fetches, st.chain_hops - before.chain_hops), (2, 1));
        assert_eq!(st.entries - before.entries, 1 + 15);
    });
}

#[test]
fn very_long_lists_chain_through_full_pages() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // 960 contiguous pages (host memory is 4 MiB; they coalesce into one segment, so the bounded page list holds
        // them); PRP1 takes the first, the lists hold the other 959: 511 + 448 data entries plus 1 chain pointer
        let base = ssd.host_alloc(960 * PAGE_SIZE);
        let pages: Vec<u64> = (0..960u64).map(|i| base + i * PAGE_SIZE as u64).collect();
        let len = 960 * PAGE_SIZE;
        let b = ssd.prp_build(&pages, 0, len);
        assert_eq!(b.list_pages.len(), 2); // 511 + 448 data entries, 1 chain pointer
        let pl = ssd.prp_resolve(b.prp1, b.prp2, len).await.unwrap();
        assert_eq!(pl.len(), len);
        assert_eq!(pl.segments(), &[(base, len as u32)]);
        let st = ssd.prp_stats();
        assert_eq!((st.list_fetches, st.chain_hops, st.entries), (2, 1, 512 + 448));
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES);

        // a length that ends mid-page: the last segment is short
        let b = ssd.prp_build(&pages[..5], 0, 4 * PAGE_SIZE + 123);
        let pl = ssd.prp_resolve(b.prp1, b.prp2, 4 * PAGE_SIZE + 123).await.unwrap();
        assert_eq!(pl.segments(), &[(base, (4 * PAGE_SIZE + 123) as u32)]); // contiguous: one short segment
        assert_eq!(pl.len(), 4 * PAGE_SIZE + 123);
    });
}

// ---- errors ------------------------------------------------------------------------------------------------

#[test]
fn bad_prps() {
    let ssd = Ssd::new();
    let flat = ssd.host_alloc(4 * PAGE_SIZE);
    run(&ssd, async {
        let old = pat(3 * PAGE_SIZE, 1);
        ssd.host_copy_in(flat, &old);
        assert_eq!(ssd.write(0, 3, flat).await, Status::Success);

        let go = |op: Op, lba: u64, n: u32, p1: u64, p2: u64| {
            let ssd = &ssd;
            async move { ssd.execute_prp(1, op, NSID, lba, n, [0; 16], p1, p2).await.unwrap().status.to_nvme() }
        };
        let b2 = ssd.host_prp_buf(2 * PAGE_SIZE, 0); // two pages, PRP2 = data page
        let b3 = ssd.host_prp_buf(3 * PAGE_SIZE, 0); // PRP2 = list
        let pg = ssd.host_alloc_pages(3);

        // PRP1 is not dword aligned
        assert_eq!(go(Op::Write, 0, 1, pg[0] + 2, 0).await, NvmeStatus::PRP_OFFSET_INVALID);
        // PRP1 null
        assert_eq!(go(Op::Write, 0, 1, 0, 0).await, NvmeStatus::INVALID_FIELD);
        // PRP2 needed but zero
        assert_eq!(go(Op::Write, 0, 2, b2.prp1, 0).await, NvmeStatus::INVALID_FIELD);
        // PRP2 is a data page and has an offset
        assert_eq!(go(Op::Write, 0, 2, b2.prp1, b2.prp2 + 8).await, NvmeStatus::PRP_OFFSET_INVALID);
        // PRP2 is a list pointer that is not qword aligned
        assert_eq!(go(Op::Write, 0, 3, b3.prp1, b3.prp2 + 4).await, NvmeStatus::PRP_OFFSET_INVALID);
        // ... even when the bytes there would decode to valid entries
        let lp = ssd.host_alloc(PAGE_SIZE) + 4;
        let mut e = b3.pages[1].to_le_bytes().to_vec();
        e.extend(b3.pages[2].to_le_bytes());
        ssd.host_copy_in(lp, &e);
        assert_eq!(go(Op::Write, 0, 3, b3.prp1, lp).await, NvmeStatus::PRP_OFFSET_INVALID);
        // a list entry with a page offset
        ssd.host_copy_in(b3.prp2, &(b3.pages[1] + 8).to_le_bytes());
        assert_eq!(go(Op::Write, 0, 3, b3.prp1, b3.prp2).await, NvmeStatus::PRP_OFFSET_INVALID);
        // a null list entry
        ssd.host_copy_in(b3.prp2, &0u64.to_le_bytes());
        assert_eq!(go(Op::Write, 0, 3, b3.prp1, b3.prp2).await, NvmeStatus::INVALID_FIELD);

        // chain pointers: misaligned, null, then repaired
        let pages = ssd.host_alloc_pages(4);
        let bc = ssd.prp_build_at(&pages, 0, 4 * PAGE_SIZE, PAGE_SIZE - 16); // [p1, chain], [p2, p3]
        assert_eq!(bc.list_pages.len(), 2);
        let chain_at = bc.list_pages[0] + 8;
        let next = bc.list_pages[1];
        ssd.host_copy_in(chain_at, &(next + 8).to_le_bytes());
        assert_eq!(go(Op::Write, 0, 4, bc.prp1, bc.prp2).await, NvmeStatus::PRP_OFFSET_INVALID);
        ssd.host_copy_in(chain_at, &0u64.to_le_bytes());
        assert_eq!(go(Op::Write, 0, 4, bc.prp1, bc.prp2).await, NvmeStatus::INVALID_FIELD);

        // the list page itself is outside every bus window
        assert_eq!(go(Op::Write, 0, 3, b3.prp1, 0x1000).await, NvmeStatus::DATA_TRANSFER_ERROR);
        assert_eq!(ssd.prp_stats().errors, 11);
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES); // failed walks returned their pool pages

        // the walk is fine but a data page is unmapped: bus error during the transfer
        let b4 = ssd.host_prp_buf(3 * PAGE_SIZE, 0);
        ssd.host_copy_in(b4.prp2, &0x2000u64.to_le_bytes());
        assert_eq!(go(Op::Write, 0, 3, b4.prp1, b4.prp2).await, NvmeStatus::DATA_TRANSFER_ERROR);
        assert_eq!(go(Op::Write, 0, 1, 0x3000, 0).await, NvmeStatus::DATA_TRANSFER_ERROR);
        assert_eq!(go(Op::Read, 0, 1, 0x3000, 0).await, NvmeStatus::DATA_TRANSFER_ERROR);
        // none of the failed commands changed the drive
        assert_eq!(ssd.read(0, 3, flat).await, Status::Success);
        assert_eq!(ssd.host_copy_out(flat, 3 * PAGE_SIZE), old);

        // a repaired chain pointer works
        ssd.host_copy_in(chain_at, &next.to_le_bytes());
        assert_eq!(go(Op::Write, 64, 4, bc.prp1, bc.prp2).await, NvmeStatus::SUCCESS);
        let st = ssd.prp_stats();
        assert_eq!((st.errors, st.chain_hops), (11, 1));
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES);
        // errors go to the error log with the right status
        let log = ssd.error_log(true).await.unwrap();
        assert!(log.iter().any(|e| e.status_field == NvmeStatus::PRP_OFFSET_INVALID.field()));
    });
}

// ---- page pool ------------------------------------------------------------------------------------------------

#[test]
fn pool_is_shared_and_contention_is_counted() {
    let ssd = Ssd::new();
    let flat = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, async {
        // more concurrent walks than free pool pages: SSD_NUM_CTX workers share what the test leaves of the pool
        let left = (SSD_NUM_CTX / 2).max(1);
        let mut held = Vec::new();
        for _ in 0..PRP_POOL_PAGES - left {
            held.push(ssd.prp_pool_take().await);
        }
        let len = 16 * PAGE_SIZE;
        let mut bufs = Vec::new();
        let mut tickets = Vec::new();
        for i in 0..SSD_NUM_CTX {
            let b = ssd.host_prp_buf(len, 0);
            ssd.prp_write_data(&b, &pat(len, i as u8));
            tickets.push(ssd.submit_prp(1, Op::Write, NSID, i as u64 * 16, 16, [0; 16], b.prp1, b.prp2).unwrap());
            bufs.push(b);
        }
        for t in tickets {
            assert_eq!(ssd.wait(t).await.status, Status::Success);
        }
        let st = ssd.prp_stats();
        assert_eq!(st.list_fetches, SSD_NUM_CTX as u64);
        assert_eq!(st.pool_max_in_use as usize, PRP_POOL_PAGES);
        assert!(st.pool_waits > 0, "{st:?}");
        assert_eq!(ssd.prp_pool_free(), left);
        drop(held);
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES);
        for i in 0..SSD_NUM_CTX {
            assert_eq!(ssd.read(i as u64 * 16, 16, flat).await, Status::Success);
            assert_eq!(ssd.host_copy_out(flat, len), pat(len, i as u8), "buffer {i}");
        }
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn walks_cost_time_only_when_a_list_is_fetched() {
    let ssd = Ssd::new();
    let flat = ssd.host_alloc(16 * PAGE_SIZE);
    run(&ssd, async {
        ssd.host_fill(flat, 16 * PAGE_SIZE, 0x33);
        assert_eq!(ssd.write(0, 16, flat).await, Status::Success);
        embassy_time::Timer::after_millis(20).await;
        let lat = |n: u32, b: Option<PrpBuf>| {
            let ssd = &ssd;
            async move {
                embassy_time::Timer::after_millis(20).await;
                let c = match b {
                    None => ssd.execute(Op::Read, 0, n, flat).await,
                    Some(b) => ssd.execute_prp(1, Op::Read, NSID, 0, n, [0; 16], b.prp1, b.prp2).await.unwrap(),
                };
                assert_eq!(c.status, Status::Success);
                c.latency_ns
            }
        };
        // 1 block: PRP1 only; no list fetch, same latency as a flat buffer
        let flat1 = lat(1, None).await;
        let prp1 = lat(1, Some(ssd.host_prp_buf(PAGE_SIZE, 0))).await;
        assert_eq!(flat1, prp1);
        assert_eq!(ssd.prp_stats().list_fetches, 0);
        // 8 blocks: a list page is fetched before the data moves
        let f8 = lat(8, None).await;
        let p8 = lat(8, Some(ssd.host_prp_buf(8 * PAGE_SIZE, 0))).await;
        assert_eq!(ssd.prp_stats().list_fetches, 1);
        assert!(p8 > f8 + PRP_LIST_SETUP_NS, "list read {p8} ns vs flat {f8} ns");
        assert!(p8 < f8 + 5_000, "list read {p8} ns vs flat {f8} ns");
    });
}

// ---- other command sets and admin -----------------------------------------------------------------------------------

#[cfg(all(feature = "kv", feature = "zns"))]
#[test]
fn zns_and_kv_data_through_prps() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // ZNS write: 3 blocks, 512 bytes into the first page (4 pages -> list)
        let data = pat(3 * PAGE_SIZE, 7);
        let wb = ssd.host_prp_buf(data.len(), 512);
        ssd.prp_write_data(&wb, &data);
        let c = ssd.execute_prp(1, Op::Write, NSID_ZNS, 0, 3, [0; 16], wb.prp1, wb.prp2).await.unwrap();
        assert_eq!(c.status, Status::Success);
        assert_eq!(ssd.zns_read(0, 3).await.unwrap(), data);
        // ZNS read into a scattered buffer
        let rb = ssd.host_prp_buf(3 * PAGE_SIZE, 0);
        let c = ssd.execute_prp(1, Op::Read, NSID_ZNS, 0, 3, [0; 16], rb.prp1, rb.prp2).await.unwrap();
        assert_eq!(c.status, Status::Success);
        assert_eq!(ssd.prp_read_data(&rb), data);
        // Zone Append: the assigned address comes back in the completion
        let zs = 3 * ZNS_ZONE_SIZE;
        let ab = ssd.host_prp_buf(4 * PAGE_SIZE, 0);
        let d4 = pat(4 * PAGE_SIZE, 11);
        ssd.prp_write_data(&ab, &d4);
        let mut cdw = [0u32; 16];
        cdw[10] = zs as u32;
        cdw[12] = 3;
        let c = ssd.execute_prp(1, Op::ZoneAppend, NSID_ZNS, 0, 0, cdw, ab.prp1, ab.prp2).await.unwrap();
        assert_eq!((c.status, c.result), (Status::Success, zs));
        assert_eq!(ssd.zns_read(zs, 4).await.unwrap(), d4);
        // a bad PRP in a ZNS command is a PRP error and does not touch the zone
        let c = ssd.execute_prp(1, Op::Write, NSID_ZNS, 3, 2, [0; 16], wb.prp1, 0).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.zns_zone(0).await.unwrap().wp, 3);

        // KV store of a 20000 byte value from a scattered buffer (start 100 bytes into a page), then retrieve it into one
        let value = pat(20_000, 5);
        let sb = ssd.host_prp_buf(value.len(), 100);
        ssd.prp_write_data(&sb, &value);
        let c = ssd
            .execute_prp(1, Op::KvStore, NSID_KV, 0, 0, kv_cdw(b"prp-key", value.len() as u32, 0), sb.prp1, sb.prp2)
            .await
            .unwrap();
        assert_eq!(c.status, Status::Success);
        assert_eq!(ssd.kv_retrieve(b"prp-key").await.unwrap(), value);
        let gb = ssd.host_prp_buf(value.len(), 0);
        let c = ssd
            .execute_prp(1, Op::KvRetrieve, NSID_KV, 0, 0, kv_cdw(b"prp-key", value.len() as u32, 0), gb.prp1, gb.prp2)
            .await
            .unwrap();
        assert_eq!((c.status, c.result), (Status::Success, value.len() as u64));
        assert_eq!(ssd.prp_read_data(&gb), value);
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES);
    });
}

#[test]
fn admin_data_through_prps() {
    let ssd = Ssd::new();
    let plain = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        let c = ssd.admin(AdminCmd::identify(CNS_CONTROLLER, 0, plain)).await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        let want = ssd.host_copy_out(plain, PAGE_SIZE);
        // PRP1 points half way into a page: the second half goes to PRP2's page
        let pages = ssd.host_alloc_pages(2);
        let c = ssd
            .admin(AdminCmd { prp2: pages[1], ..AdminCmd::identify(CNS_CONTROLLER, 0, pages[0] + 2048) })
            .await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        let mut got = ssd.host_copy_out(pages[0] + 2048, 2048);
        got.extend(ssd.host_copy_out(pages[1], 2048));
        assert_eq!(got, want);
        // ... and without PRP2 that is an error
        let c = ssd.admin(AdminCmd::identify(CNS_CONTROLLER, 0, pages[0] + 2048)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        let c = ssd.admin(AdminCmd { prp2: pages[1] + 4, ..AdminCmd::identify(CNS_CONTROLLER, 0, pages[0] + 2048) }).await;
        assert_eq!(c.status, NvmeStatus::PRP_OFFSET_INVALID);
        // a short log page fits in PRP1 whatever its offset
        let c = ssd.admin(AdminCmd::get_log_page(LID_SMART, NSID_ALL, pages[0] + 3584, 512, false, 0)).await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        assert_eq!(ssd.host_copy_out(pages[0] + 3584, 1)[0], 0); // critical warning
    });
}

#[test]
fn works_in_every_nvme_version() {
    for v in [NvmeVersion::V1_4, NvmeVersion::V2_0, NvmeVersion::V2_4] {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let data = pat(5 * PAGE_SIZE, 2);
            let wb = ssd.host_prp_buf(data.len(), 8);
            ssd.prp_write_data(&wb, &data);
            assert_eq!(ssd.write_prp(0, 5, &wb).await, Status::Success, "{}", v.name());
            let rb = ssd.host_prp_buf(data.len(), 0);
            assert_eq!(ssd.read_prp(0, 5, &rb).await, Status::Success);
            assert_eq!(ssd.prp_read_data(&rb), data);
        });
    }
}

// ---- no heap: bounded page lists and descriptor chains -------------------------------------------------------

#[test]
fn page_list_storage_is_bounded_and_flags_overflow() {
    let mut l = PageList::new();
    for i in 0..PAGELIST_MAX_SEGS as u64 {
        l.push(0x10_0000 + i * 0x2000, 0x1000); // never adjacent
    }
    assert!(!l.overflowed());
    assert_eq!(l.segments().len(), PAGELIST_MAX_SEGS);
    l.push(0x9000_0000, 0x1000);
    assert!(l.overflowed());
    assert_eq!(l.segments().len(), PAGELIST_MAX_SEGS, "the extra segment was not stored");
    // a push that merges into the last segment still works when the list is full
    let mut m = PageList::new();
    for i in 0..PAGELIST_MAX_SEGS as u64 {
        m.push(0x10_0000 + i * 0x2000, 0x1000);
    }
    m.push(0x10_0000 + (PAGELIST_MAX_SEGS as u64 - 1) * 0x2000 + 0x1000, 0x1000);
    assert!(!m.overflowed());
    assert_eq!(m.segments().last().unwrap().1, 0x2000);
    assert_eq!(PageList::new(), PageList::new());
    assert_ne!(l, m);
}

#[test]
fn a_prp_buffer_with_too_many_pieces_is_refused_and_the_pool_is_whole_again() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let n = PAGELIST_MAX_SEGS + 1;
        let b = ssd.host_prp_buf(n * PAGE_SIZE, 0); // scattered: one segment per page
        let r = ssd.prp_resolve(b.prp1, b.prp2, n * PAGE_SIZE).await;
        assert_eq!(r, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES, "the list page was given back");
        // exactly the limit works
        let b = ssd.host_prp_buf(PAGELIST_MAX_SEGS * PAGE_SIZE, 0);
        let pl = ssd.prp_resolve(b.prp1, b.prp2, PAGELIST_MAX_SEGS * PAGE_SIZE).await.unwrap();
        assert_eq!(pl.segments().len(), PAGELIST_MAX_SEGS);
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES);
    });
}

#[test]
fn nvm_commands_stage_in_runs_of_the_staging_pool_sized_to_their_data() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.stage_pool_free(), NVM_STAGE_POOL_PAGES);
        // one-block writes on every worker: each takes one staging page, not a full-size run
        let mut tickets = Vec::new();
        for i in 0..SSD_NUM_CTX {
            let b = ssd.host_prp_buf(PAGE_SIZE, 0);
            ssd.prp_write_data(&b, &pat(PAGE_SIZE, i as u8));
            tickets.push(ssd.submit_prp(1, Op::Write, NSID, i as u64, 1, [0; 16], b.prp1, b.prp2).unwrap());
        }
        for t in tickets {
            assert_eq!(ssd.wait(t).await.status, Status::Success);
        }
        let (_, most) = ssd.stage_pool_stats();
        assert!(most <= SSD_NUM_CTX, "{most} pages for {SSD_NUM_CTX} one-block writes");
        // a full-size read takes NVM_STAGE_MAX_PAGES adjacent pages, and its data comes back intact
        let len = NVM_STAGE_MAX_PAGES * PAGE_SIZE;
        let w = ssd.host_prp_buf(len, 0);
        ssd.prp_write_data(&w, &pat(len, 0x77));
        let t = ssd.submit_prp(1, Op::Write, NSID, 64, NVM_STAGE_MAX_PAGES as u32, [0; 16], w.prp1, w.prp2).unwrap();
        assert_eq!(ssd.wait(t).await.status, Status::Success);
        let r = ssd.host_prp_buf(len, 0);
        let t = ssd.submit_prp(1, Op::Read, NSID, 64, NVM_STAGE_MAX_PAGES as u32, [0; 16], r.prp1, r.prp2).unwrap();
        assert_eq!(ssd.wait(t).await.status, Status::Success);
        assert_eq!(ssd.prp_read_data(&r), pat(len, 0x77));
        assert!(ssd.stage_pool_stats().1 >= NVM_STAGE_MAX_PAGES);
        assert_eq!(ssd.stage_pool_free(), NVM_STAGE_POOL_PAGES, "every run went back");
    });
}
