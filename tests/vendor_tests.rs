//! Vendor specific commands: registration, admin / I/O dispatch, data directions, PRPs,
//! vendor log pages and features, discovery, built-ins.
//!
//! Run:  cargo test --release --features sim --test vendor_tests

use std::cell::RefCell;

use embassy_futures::join::join;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::vendor::*;
use ssd_dma_fw_embassy::{AdminCmd, NvmeVersion, Op, Ssd, Status};

mod common;
use common::run;

fn pat(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(13).wrapping_add(seed)).collect()
}

fn inv(d: &[u8]) -> Vec<u8> {
    d.iter().map(|b| !b).collect()
}

// ---- discovery ------------------------------------------------------------------------------------

#[test]
fn discovery() {
    for v in [NvmeVersion::V1_4, NvmeVersion::V2_4] {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let id = ssd.identify_controller().await.unwrap();
            assert_eq!((id.avscc, id.nvscc), (1, 1));
            let (adm, io) = ssd.commands_effects().await.unwrap();
            let ops: Vec<u8> = adm.iter().map(|a| a.0).filter(|&o| o >= 0xC0).collect();
            assert_eq!(ops, vec![0xC0, 0xC2, 0xC3, 0xC4, 0xC6, 0xC9, 0xCA, 0xCB, 0xCC, 0xCE], "{}", v.name());
            let ops: Vec<u8> = io.iter().map(|a| a.0).filter(|&o| o >= 0x80).collect();
            assert_eq!(ops, vec![0x80, 0x83, 0x84]);
            if v >= NvmeVersion::V2_0 {
                assert!(ssd.supported_log_pages().await.unwrap().contains(&VND_LOG_STATS));
            }
        });
    }
}

// ---- built-in admin commands ---------------------------------------------------------------------------

#[test]
fn builtin_admin_commands() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        // banner: controller to host
        let (b, _) = ssd.vendor_admin_cmd(VND_ADMIN_BANNER, 0, [0; 4], &[], 64).await.unwrap();
        assert_eq!(&b[..VENDOR_BANNER.len()], VENDOR_BANNER);
        // loopback: both directions, small and a full admin buffer
        for n in [4usize, 100, 1000, 4096] {
            let d = pat(n, n as u8);
            let (o, _) = ssd.vendor_admin_cmd(VND_ADMIN_LOOPBACK, 0, [0; 4], &d, n).await.unwrap();
            assert_eq!(o, inv(&d), "n={n}");
        }
        // status echo: an arbitrary status, or DW0 on success
        let st = ssd.vendor_admin_cmd(VND_ADMIN_STATUS_ECHO, 0, [0x42 | (1 << 8) | (1 << 31), 0, 0, 0], &[], 0).await;
        assert_eq!(st.unwrap_err(), NvmeStatus { sct: 1, sc: 0x42, dnr: true });
        let st = ssd.vendor_admin_cmd(VND_ADMIN_STATUS_ECHO, 0, [0x5, 0, 0, 0], &[], 0).await;
        assert_eq!(st.unwrap_err(), NvmeStatus { sct: 0, sc: 0x5, dnr: false });
        let (_, dw0) = ssd.vendor_admin_cmd(VND_ADMIN_STATUS_ECHO, 0, [0, 0xDEAD_BEEF, 0, 0], &[], 0).await.unwrap();
        assert_eq!(dw0, 0xDEAD_BEEF);

        // internal statistics follow the real counters
        ssd.host_fill(hb, PAGE_SIZE, 1);
        for l in 0..5 {
            assert_eq!(ssd.write(l, 1, hb).await, Status::Success);
        }
        for l in 0..3 {
            assert_eq!(ssd.read(l, 1, hb).await, Status::Success);
        }
        let (raw, _) = ssd.vendor_admin_cmd(VND_ADMIN_STATS, 0, [0; 4], &[], 128).await.unwrap();
        let s = parse_vendor_stats(&raw);
        assert_eq!((s.version, s.writes, s.reads), (1, 5, 3));
        assert_eq!(s.ftl_host_writes, 5);
        assert!(s.vendor_admin_calls >= 7);
        // clear counters (no data)
        ssd.vendor_admin_cmd(VND_ADMIN_CLEAR, 0, [0; 4], &[], 0).await.unwrap();
        assert_eq!(ssd.vendor_stats(), VendorStats { admin_calls: 1, ..Default::default() });
        // the log page is the same structure
        let s2 = parse_vendor_stats(&ssd.get_log_page(VND_LOG_STATS, 128, true).await.unwrap());
        assert_eq!((s2.writes, s2.reads), (5, 3));
    });
}

#[test]
fn admin_validation_and_prps() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // unregistered vendor opcode, and a standard-range unknown one
        assert_eq!(ssd.vendor_admin_cmd(0xC8, 0, [0; 4], &[], 0).await.unwrap_err(), NvmeStatus::INVALID_OPCODE);
        assert_eq!(ssd.vendor_admin_cmd(0x7F, 0, [0; 4], &[], 0).await.unwrap_err(), NvmeStatus::INVALID_OPCODE);
        assert_eq!(ssd.vendor_stats().unknown, 1); // only the vendor-range one counts
        // more data than one admin command can move
        let buf = ssd.host_alloc(2 * PAGE_SIZE);
        let c = ssd.admin(AdminCmd { opcode: VND_ADMIN_LOOPBACK, prp1: buf, cdw10: 1025, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        // a no-data opcode ignores NDT and PRPs
        let c = ssd.admin(AdminCmd { opcode: VND_ADMIN_CLEAR, prp1: 0, cdw10: 50_000, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        // bad PRP of a data command: Data Transfer Error, handler not run
        let before = ssd.vendor_stats().admin_calls;
        let c = ssd.admin(AdminCmd { opcode: VND_ADMIN_LOOPBACK, prp1: 0x1000, cdw10: 4, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::DATA_TRANSFER_ERROR);
        assert_eq!(ssd.vendor_stats().admin_calls, before);

        // PRP1 half way into a page, PRP2 the next page
        let pages = ssd.host_alloc_pages(2);
        let d = pat(4096, 9);
        ssd.host_copy_in(pages[0] + 2048, &d[..2048]);
        ssd.host_copy_in(pages[1], &d[2048..]);
        let c = ssd
            .admin(AdminCmd { opcode: VND_ADMIN_LOOPBACK, prp1: pages[0] + 2048, prp2: pages[1], cdw10: 1024, ..Default::default() })
            .await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        let mut out = ssd.host_copy_out(pages[0] + 2048, 2048);
        out.extend(ssd.host_copy_out(pages[1], 2048));
        assert_eq!(out, inv(&d));
    });
}

// ---- custom admin handlers -------------------------------------------------------------------------------

#[test]
fn custom_admin_handlers() {
    let ssd = Ssd::new();
    thread_local! {
        static SEEN: RefCell<Vec<(u8, u32, [u32; 16])>> = const { RefCell::new(Vec::new()) };
    }
    // D1: host to controller, sums the bytes, takes 50 us (handlers are plain functions: state lives in a static)
    ssd.vendor_register_admin_buf(0xD1, 0, |_, c, _| {
        SEEN.with(|s| s.borrow_mut().push((c.opcode, c.nsid, c.cdw)));
        let sum: u64 = c.data_in.iter().map(|&b| b as u64).sum();
        VendorDone::ok().with_dw0(sum).with_busy(50_000)
    })
    .unwrap();
    // D2: controller to host, always offers 100 bytes; reads controller state
    ssd.vendor_register_admin_buf(0xD2, CE_CCC, |ssd, _, o| {
        let n = o.len().min(100);
        for (i, b) in o[..n].iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(13).wrapping_add(1);
        }
        o[0] = ssd.fw.stats.borrow().writes as u8;
        VendorDone::ok().with_out(n)
    })
    .unwrap();
    // D3: fails after producing data; the data must not reach the host
    ssd.vendor_register_admin_buf(0xD3, 0, |_, _, o| {
        o.fill(0xEE);
        VendorDone::err(NvmeStatus::INVALID_FIELD).with_out(o.len())
    })
    .unwrap();
    // registration rules
    assert_eq!(ssd.vendor_register_admin_buf(0xD1, 0, |_, _, _| VendorDone::ok()), Err(VendorError::Duplicate));
    assert_eq!(ssd.vendor_register_admin_buf(0xBF, 0, |_, _, _| VendorDone::ok()), Err(VendorError::NotVendorRange));
    assert_eq!(ssd.vendor_register_admin_buf(OP_FORMAT_NVM, 0, |_, _, _| VendorDone::ok()), Err(VendorError::NotVendorRange));
    run(&ssd, async {
        let d = pat(1000, 3);
        let t0 = embassy_time::Instant::now();
        let (_, dw0) = ssd.vendor_admin_cmd(0xD1, 5, [1, 2, 3, 4], &d, 0).await.unwrap();
        let took = embassy_time::Instant::now().as_micros() - t0.as_micros();
        assert_eq!(dw0 as u64, d.iter().map(|&b| b as u64).sum::<u64>());
        assert!(took >= 50, "handler time not charged: {took} us");
        SEEN.with(|s| {
            let s = s.borrow();
            assert_eq!(s.len(), 1);
            assert_eq!((s[0].0, s[0].1), (0xD1, 5));
            assert_eq!(&s[0].2[10..16], &[250, 0, 1, 2, 3, 4]); // NDT, NDM, vendor dwords
        });
        // a short read gets the first bytes, a long one gets the 100 the handler has and the rest stays untouched
        let (o, _) = ssd.vendor_admin_cmd(0xD2, 0, [0; 4], &[], 40).await.unwrap();
        assert_eq!(o, pat(100, 1)[..40].iter().enumerate().map(|(i, &b)| if i == 0 { 0 } else { b }).collect::<Vec<_>>());
        let buf = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(buf, 400, 0x77);
        let c = ssd.admin(AdminCmd { opcode: 0xD2, prp1: buf, cdw10: 100, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        let o = ssd.host_copy_out(buf, 400);
        assert_eq!(&o[1..100], &pat(100, 1)[1..100]);
        assert!(o[100..].iter().all(|&b| b == 0x77));
        // an error status is returned and no data moves
        let buf = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(buf, 64, 0x11);
        let c = ssd.admin(AdminCmd { opcode: 0xD3, prp1: buf, cdw10: 16, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        assert!(ssd.host_copy_out(buf, 64).iter().all(|&b| b == 0x11));
        // advertised with the effects given at registration
        let (adm, _) = ssd.commands_effects().await.unwrap();
        let e = |op: u8| adm.iter().find(|x| x.0 == op).map(|x| x.1);
        assert_eq!(e(0xD1), Some(CE_CSUPP));
        assert_eq!(e(0xD2), Some(CE_CSUPP | CE_CCC));
        // unregister
        assert!(ssd.vendor_unregister_admin(0xD1));
        assert!(!ssd.vendor_unregister_admin(0xD1));
        assert_eq!(ssd.vendor_admin_cmd(0xD1, 0, [0; 4], &d, 0).await.unwrap_err(), NvmeStatus::INVALID_OPCODE);
    });
    // registrations are firmware code in RAM: a power cycle loses them, keeps the built-ins
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        assert_eq!(ssd.vendor_admin_cmd(0xD2, 0, [0; 4], &[], 4).await.unwrap_err(), NvmeStatus::INVALID_OPCODE);
        assert!(ssd.vendor_admin_cmd(VND_ADMIN_BANNER, 0, [0; 4], &[], 8).await.is_ok());
    });
}

// ---- vendor I/O --------------------------------------------------------------------------------------------

#[test]
fn builtin_vendor_io() {
    for v in [NvmeVersion::V1_4, NvmeVersion::V2_4] {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            let (_, dw0) = ssd.vendor_io_cmd(VND_IO_NOP, NSID, [41, 0, 0, 0], &[], 0).await.unwrap();
            assert_eq!(dw0, 42);
            for n in [4usize, 4096, 4100 / 4 * 4, 65_536] {
                let d = pat(n, 5);
                let (o, _) = ssd.vendor_io_cmd(VND_IO_LOOPBACK, NSID, [0; 4], &d, n).await.unwrap();
                assert_eq!(o, inv(&d), "{} n={n}", v.name());
            }
            // namespace rules
            for ns in [0u32, NSID, NSID_ALL] {
                assert!(ssd.vendor_io_cmd(VND_IO_NOP, ns, [0; 4], &[], 0).await.is_ok(), "nsid {ns:#x}");
            }
            assert_eq!(ssd.vendor_io_cmd(VND_IO_NOP, 9, [0; 4], &[], 0).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
            // unregistered; echo of an arbitrary status; bigger than a command may move
            assert_eq!(ssd.vendor_io_cmd(0x90, NSID, [0; 4], &[], 0).await.unwrap_err(), NvmeStatus::INVALID_OPCODE);
            let e = ssd.vendor_io_cmd(VND_IO_STATUS_ECHO, NSID, [0x37 | (2 << 8), 0, 0, 0], &[], 0).await.unwrap_err();
            assert_eq!(e, NvmeStatus { sct: 2, sc: 0x37, dnr: false });
            let mut cdw = [0u32; 16];
            cdw[0] = VND_IO_LOOPBACK as u32;
            cdw[10] = (MAX_XFER_BLOCKS * PAGE_SIZE / 4 + 1) as u32;
            let buf = ssd.host_alloc(17 * PAGE_SIZE);
            let c = ssd.execute_cmd(1, Op::VendorIo, NSID, cdw, buf).await.unwrap();
            assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_FIELD);
            // the failed status is in the error log
            let log = ssd.error_log(true).await.unwrap();
            assert!(log.iter().any(|x| x.status_field == NvmeStatus { sct: 2, sc: 0x37, dnr: false }.field()));
        });
    }
}

#[test]
fn vendor_io_with_prps_and_concurrency() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // scattered, offset buffer with a PRP list: 20000 bytes (5 pages from offset 100)
        let d = pat(20_000, 8);
        let b = ssd.host_prp_buf(d.len(), 100);
        ssd.prp_write_data(&b, &d);
        let mut cdw = [0u32; 16];
        cdw[0] = VND_IO_LOOPBACK as u32;
        cdw[10] = 5000;
        let c = ssd.execute_prp(1, Op::VendorIo, NSID, 0, 0, cdw, b.prp1, b.prp2).await.unwrap();
        assert_eq!(c.status, Status::Success);
        assert_eq!(ssd.prp_read_data(&b), inv(&d));
        assert_eq!(ssd.prp_stats().list_fetches, 2); // once going in, once going out

        // several at once, each with its own data
        let bufs: Vec<_> = (0..6u8).map(|_| ssd.host_prp_buf(8192, 0)).collect();
        for (i, b) in bufs.iter().enumerate() {
            ssd.prp_write_data(b, &pat(8192, i as u8));
        }
        let mut tickets = Vec::new();
        for b in &bufs {
            let mut cdw = [0u32; 16];
            cdw[0] = VND_IO_LOOPBACK as u32;
            cdw[10] = 2048;
            tickets.push(ssd.submit_prp(1, Op::VendorIo, NSID, 0, 0, cdw, b.prp1, b.prp2).unwrap());
        }
        for t in tickets {
            assert_eq!(ssd.wait(t).await.status, Status::Success);
        }
        for (i, b) in bufs.iter().enumerate() {
            assert_eq!(ssd.prp_read_data(b), inv(&pat(8192, i as u8)), "buffer {i}");
        }
        // mixed with normal I/O
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 9);
        let (a, b2) = join(ssd.write(3, 1, hb), ssd.vendor_io_cmd(VND_IO_NOP, NSID, [1, 0, 0, 0], &[], 0)).await;
        assert_eq!(a, Status::Success);
        assert_eq!(b2.unwrap().1, 2);
    });
}

#[test]
fn custom_io_handler_and_sanitize() {
    let ssd = Ssd::new();
    // 0xA5: bidirectional, returns the LBA-sized sum header + data reversed, charges 20 us
    ssd.vendor_register_io_buf(0xA3, CE_LBCC, |_, c, o| {
        let n = c.data_in.len().min(o.len());
        for (i, b) in o.iter_mut().enumerate().take(n) {
            *b = c.data_in[n - 1 - i];
        }
        VendorDone::ok().with_out(n).with_dw0(c.cdw[12] as u64 | (c.cdw[13] as u64) << 32).with_busy(20_000)
    })
    .unwrap();
    assert_eq!(ssd.vendor_register_io_buf(0x7F, 0, |_, _, _| VendorDone::ok()), Err(VendorError::NotVendorRange));
    assert_eq!(ssd.vendor_register_io_buf(0xA3, 0, |_, _, _| VendorDone::ok()), Err(VendorError::Duplicate));
    run(&ssd, async {
        let d = pat(300, 2);
        let t0 = embassy_time::Instant::now();
        let (o, dw) = ssd.vendor_io_cmd(0xA3, NSID, [7, 9, 0, 0], &d, 300).await.unwrap();
        assert!(embassy_time::Instant::now().as_micros() - t0.as_micros() >= 20);
        assert_eq!(o, d.iter().rev().copied().collect::<Vec<_>>());
        assert_eq!(dw, 7 | 9u64 << 32); // 64-bit result in CQE DW0-1
        let (_, io) = ssd.commands_effects().await.unwrap();
        assert_eq!(io.iter().find(|e| e.0 == 0xA3).unwrap().1, CE_CSUPP | CE_LBCC);
        // a sanitize rejects vendor I/O like any media command
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.vendor_io_cmd(0xA3, NSID, [0; 4], &d, 300).await.unwrap_err(), NvmeStatus::SANITIZE_IN_PROGRESS);
        // statistics
        let s = ssd.vendor_stats();
        assert_eq!(s.io_calls, 1);
        assert_eq!((s.bytes_in, s.bytes_out), (300, 300));
        assert!(ssd.vendor_unregister_io(0xA3));
    });
}

// ---- vendor log pages and features ------------------------------------------------------------------------------

#[test]
fn vendor_log_pages() {
    let ssd = Ssd::new();
    ssd.vendor_register_log_buf(0xC1, |_, p| {
        for (i, b) in p[..700].iter_mut().enumerate() {
            *b = (i % 251) as u8;
        }
        700
    })
    .unwrap();
    assert_eq!(ssd.vendor_register_log_buf(0xC1, |_, _| 0), Err(VendorError::Duplicate));
    assert_eq!(ssd.vendor_register_log_buf(0xBF, |_, _| 0), Err(VendorError::NotVendorRange));
    run(&ssd, async {
        let want: Vec<u8> = (0..700u32).map(|i| (i % 251) as u8).collect();
        assert_eq!(ssd.get_log_page(0xC1, 700, true).await.unwrap(), want);
        assert_eq!(ssd.get_log_page(0xC1, 64, true).await.unwrap(), want[..64]);
        assert_eq!(ssd.get_log_page_at(0xC1, 100, 600, true).await.unwrap(), want[600..700]);
        assert_eq!(ssd.get_log_page(0xC5, 64, true).await.unwrap_err(), NvmeStatus::INVALID_LOG_PAGE); // not registered
        assert!(ssd.supported_log_pages().await.unwrap().contains(&0xC1));
    });
}

#[test]
fn vendor_features() {
    let ssd = Ssd::new();
    thread_local! {
        static LOG: RefCell<Vec<u32>> = const { RefCell::new(Vec::new()) };
    }
    ssd.vendor_register_feature(
        0xC8,
        10,
        Some(|_, v| {
            LOG.with(|l| l.borrow_mut().push(v));
            if v % 2 == 1 { Err(NvmeStatus::INVALID_FIELD) } else { Ok(()) }
        }),
    )
    .unwrap();
    assert_eq!(ssd.vendor_register_feature(0xC8, 0, None), Err(VendorError::Duplicate));
    assert_eq!(ssd.vendor_register_feature(0x7F, 0, None), Err(VendorError::NotVendorRange));
    run(&ssd, async {
        // built-in debug level: default 0, 0-7 accepted
        assert_eq!(ssd.get_feature(VND_FEAT_DEBUG_LEVEL).await.dw0, 0);
        assert!(ssd.set_feature(VND_FEAT_DEBUG_LEVEL, 5).await.status.is_success());
        assert_eq!(ssd.get_feature(VND_FEAT_DEBUG_LEVEL).await.dw0, 5);
        assert_eq!(ssd.set_feature(VND_FEAT_DEBUG_LEVEL, 8).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.get_feature(VND_FEAT_DEBUG_LEVEL).await.dw0, 5); // rejected: unchanged
        // SEL = 1: the default
        let c = ssd.admin(AdminCmd::get_features(VND_FEAT_DEBUG_LEVEL, 1)).await;
        assert_eq!(c.dw0, 0);
        // Save works (persist_tests); unregistered identifiers do not exist
        let c = ssd.admin(AdminCmd::set_features(VND_FEAT_DEBUG_LEVEL, 1, true)).await;
        assert!(c.status.is_success());
        assert_eq!(ssd.get_feature(0xC5).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.set_feature(0xC5, 1).await.status, NvmeStatus::INVALID_FIELD);
        // custom feature with its validator
        assert_eq!(ssd.get_feature(0xC8).await.dw0, 10);
        assert!(ssd.set_feature(0xC8, 20).await.status.is_success());
        assert_eq!(ssd.set_feature(0xC8, 21).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.get_feature(0xC8).await.dw0, 20);
        assert_eq!(LOG.with(|l| l.borrow().clone()), vec![20, 21]);
    });
}

// ---- heap-free handlers ----------------------------------------------------------------------------------

#[test]
fn buffer_handlers_get_the_input_and_fill_the_reply() {
    let ssd = Ssd::new();
    // admin: reply is the input reversed (in a buffer cut to the transfer length), DW0 = sum of the input, busy 30 us
    ssd.vendor_register_admin_buf(0xD7, 0, |_, c, out| {
        let n = c.data_in.len().min(out.len());
        for (i, b) in out.iter_mut().enumerate().take(n) {
            *b = c.data_in[n - 1 - i];
        }
        VendorDone::ok().with_out(n).with_dw0(c.data_in.iter().map(|&b| b as u64).sum()).with_busy(30_000)
    })
    .unwrap();
    ssd.vendor_register_io_buf(0xB7, CE_LBCC, |_, c, out| {
        let n = c.data_in.len().min(out.len());
        out[..n].copy_from_slice(c.data_in);
        out[..n].reverse();
        VendorDone::ok().with_out(n).with_dw0(c.cdw[12] as u64 | 1 << 40)
    })
    .unwrap();
    ssd.vendor_register_log_buf(0xC7, |_, page| {
        page[..4].copy_from_slice(b"BUFL");
        4
    })
    .unwrap();
    assert_eq!(ssd.vendor_register_admin_buf(0xD7, 0, |_, _, _| VendorDone::ok()), Err(VendorError::Duplicate));
    assert_eq!(ssd.vendor_register_admin_buf(0x10, 0, |_, _, _| VendorDone::ok()), Err(VendorError::NotVendorRange));
    let d = pat(100, 5);
    let (out, dw0) = run(&ssd, async {
        let t0 = ssd_dma_fw_embassy::time::now_ns();
        let r = ssd.vendor_admin_cmd(0xD7, 0, [0; 4], &d, 100).await.unwrap();
        assert!(ssd_dma_fw_embassy::time::now_ns() - t0 >= 30_000);
        r
    });
    let mut rev = d.clone();
    rev.reverse();
    assert_eq!(out, rev);
    assert_eq!(dw0 as u64, d.iter().map(|&b| b as u64).sum::<u64>());
    // I/O, 3 pages, then a size that is not a whole page
    for n in [12288usize, 100] {
        let d = pat(n, 9);
        let (out, res) = run(&ssd, async { ssd.vendor_io_cmd(0xB7, 1, [7, 0, 0, 0], &d, n).await.unwrap() });
        let mut rev = d.clone();
        rev.reverse();
        assert_eq!(out, rev, "n={n}");
        assert_eq!(res, 7 | 1 << 40);
    }
    let log = run(&ssd, async { ssd.get_log_page(0xC7, 16, false).await.unwrap() });
    assert_eq!(&log[..4], b"BUFL");
}
