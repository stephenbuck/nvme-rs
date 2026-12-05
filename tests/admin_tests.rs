//! NVMe admin command tests: Identify, Get Log Page, Set/Get Features, I/O
//! queue management, Abort, Asynchronous Events, Format NVM, interrupt
//! coalescing, SMART accounting, power-cycle semantics, wire formats.
//!
//! Run:  cargo test --release --features sim --test admin_tests


use embassy_futures::join::join;
use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::{HostError, Op, Ssd, Status};

/// The controller implements NVMe Base Specification 2.4.
const VER_2_4: u32 = 0x0002_0400;

// ---- helpers ---------------------------------------------------------------

/// Run host-side `body` with the firmware tasks running alongside.
mod common;
use common::run;

fn page(base: u64, i: usize) -> u64 {
    base + (i * PAGE_SIZE) as u64
}

/// Write `n` pages of `byte` starting at `lba`.
async fn write_fill(ssd: &Ssd, lba: u64, n: u32, byte: u8, hb: u64) -> Status {
    ssd.host_fill(hb, n as usize * PAGE_SIZE, byte);
    ssd.write(lba, n, hb).await
}

fn le_u16(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn le_u32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
fn le_u64(b: &[u8], o: usize) -> u64 {
    let mut a = [0u8; 8];
    a.copy_from_slice(&b[o..o + 8]);
    u64::from_le_bytes(a)
}

/// Async event DW0: type | info << 8 | log page << 16.
fn event_dw0(etype: u8, info: u8, lid: u8) -> u32 {
    etype as u32 | ((info as u32) << 8) | ((lid as u32) << 16)
}

/// Make `lba` uncorrectable (needs the data to be on NAND already).
fn inject_uncorrectable(ssd: &Ssd, lba: u32) {
    let ppn = ssd.ftl.borrow().lookup(lba).unwrap();
    ssd.ftl.borrow_mut().inject_read_errors(ppn, 100);
}

// ---- wire formats (no firmware needed) ------------------------------------------

#[test]
fn status_field_encoding() {
    assert_eq!(NvmeStatus::SUCCESS.field(), 0);
    assert!(NvmeStatus::SUCCESS.is_success());
    // DNR(15) | SCT(11:9) | SC(8:1)
    assert_eq!(NvmeStatus::INVALID_FIELD.field(), 0x8000 | (0x02 << 1));
    assert_eq!(NvmeStatus::UNRECOVERED_READ.field(), 0x8000 | (2 << 9) | (0x81 << 1));
    assert_eq!(NvmeStatus::INVALID_QID.field(), 0x8000 | (1 << 9) | (0x01 << 1));
    assert!(!std::hint::black_box(NvmeStatus::ABORT_REQUESTED).dnr); // retryable
    assert_eq!(Status::MediaError.to_nvme(), NvmeStatus::UNRECOVERED_READ);
    assert_eq!(Status::DmaError.to_nvme(), NvmeStatus::DATA_TRANSFER_ERROR);
    assert_eq!(Status::NoSpace.to_nvme(), NvmeStatus::CAPACITY_EXCEEDED);
    assert_eq!(Status::Success.to_nvme(), NvmeStatus::SUCCESS);
}

#[test]
fn identify_wire_format() {
    let c = build_identify_controller(NvmeVersion::V2_4);
    assert_eq!(c.len(), 4096);
    assert_eq!(&c[4..10], b"SSDEMU"); // SN at 4
    assert_eq!(&c[24..30], b"Embass"); // MN at 24
    assert_eq!(&c[64..69], b"0.2.0"); // FR at 64
    assert_eq!(c[77], 4); // MDTS
    assert_eq!(le_u32(&c, 80), VER_2_4); // VER 2.4.0
    assert_eq!(c[111], 1); // CNTRLTYPE: I/O controller
    assert_eq!(c[261], if cfg!(feature = "pel") { 0x1E } else { 0x0E }); // LPA: commands & effects log, LPO, telemetry, (persistent event log)
    assert_eq!(le_u32(&c, 328), if cfg!(feature = "crypto-erase") { 0x3 } else { 0x2 }); // SANICAP: block erase (and crypto erase)
    assert_eq!(c[259], AERL);
    assert_eq!(c[262], ELPE);
    assert_eq!(c[512], 0x66); // SQES: 64-byte entries
    assert_eq!(c[513], 0x44); // CQES: 16-byte entries
    assert_eq!(le_u16(&c, 514), (QUEUE_DEPTH - 1) as u16); // MAXCMD
    assert_eq!(le_u32(&c, 516), 16); // NN: NVM + Compute + SLM + KV + ZNS namespaces + 11 creatable NSIDs
    assert_eq!(c[525], 1); // VWC

    let mut n = [0u8; 4096];
    write_identify_ns(NvmeVersion::V2_0, LOGICAL_BLOCKS as u64, LOGICAL_BLOCKS as u64, 7, b"SSDEMU-NS1", true, &mut n);
    assert_eq!(le_u64(&n, 0), LOGICAL_BLOCKS as u64); // NSZE
    assert_eq!(le_u64(&n, 8), LOGICAL_BLOCKS as u64); // NCAP
    assert_eq!(le_u64(&n, 16), 7); // NUSE
    assert_eq!(n[130], 12); // LBAF0.LBADS = 2^12
    assert_eq!(n[33] & 1, 1); // DLFEAT: deallocated reads zero

    let l = build_ns_list(NvmeVersion::V1_4, 0);
    assert_eq!(le_u32(&l, 0), 1);
    assert_eq!(le_u32(&l, 4), 0);
    assert_eq!(parse_ns_list(&build_ns_list(NvmeVersion::V1_4, 1)), Vec::<u32>::new());
    assert_eq!(parse_ns_list(&build_ns_list(NvmeVersion::V2_4, 0)), vec![1, 2, 3, 4, 5]);
    assert_eq!(parse_ns_list(&build_ns_list(NvmeVersion::V2_4, 1)), vec![2, 3, 4, 5]);
}

#[test]
fn smart_and_error_log_wire_format() {
    let s = SmartInfo {
        critical_warning: 0x05,
        temperature_k: 310,
        available_spare: 99,
        spare_threshold: 10,
        percentage_used: 3,
        data_units_read: 11,
        data_units_written: 22,
        host_read_cmds: 33,
        host_write_cmds: 44,
        power_cycles: 5,
        power_on_hours: 6,
        unsafe_shutdowns: 7,
        media_errors: 8,
        error_log_entries: 9,
        ..Default::default()
    };
    let b = build_smart_log(&s);
    assert_eq!(b.len(), 512);
    assert_eq!(b[0], 0x05);
    assert_eq!(le_u16(&b, 1), 310);
    assert_eq!((b[3], b[4], b[5]), (99, 10, 3));
    assert_eq!(le_u64(&b, 32), 11);
    assert_eq!(le_u64(&b, 48), 22);
    assert_eq!(le_u64(&b, 64), 33);
    assert_eq!(le_u64(&b, 80), 44);
    assert_eq!(le_u64(&b, 112), 5);
    assert_eq!(le_u64(&b, 176), 9);
    let p = parse_smart_log(&b);
    assert_eq!(p.media_errors, 8);
    assert_eq!(p.unsafe_shutdowns, 7);
    assert_eq!(p.power_on_hours, 6);

    let entries = [
        ErrorLogEntry { error_count: 2, sqid: 1, cid: 9, status_field: 0x8502, lba: 777, nsid: 1 },
        ErrorLogEntry { error_count: 1, sqid: 1, cid: 3, status_field: 0x8004, lba: 5, nsid: 1 },
    ];
    let e = build_error_log(&entries);
    assert_eq!(e.len(), (ELPE as usize + 1) * 64);
    assert_eq!(le_u64(&e, 0), 2); // newest first
    assert_eq!(le_u16(&e, 8), 1); // SQID
    assert_eq!(le_u16(&e, 10), 9); // CID
    assert_eq!(le_u16(&e, 12), 0x8502); // status
    assert_eq!(le_u64(&e, 16), 777); // LBA
    assert_eq!(le_u32(&e, 24), 1); // NSID
    assert_eq!(le_u64(&e, 64), 1); // second entry
    assert_eq!(parse_error_log(&e), entries.to_vec());
}

// ---- Identify -----------------------------------------------------------------------

#[test]
fn identify_controller() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let id = ssd.identify_controller().await.unwrap();
        assert!(!id.sn.is_empty());
        assert_eq!(id.sn, "SSDEMU0000000001");
        assert_eq!(id.mn, "Embassy NVMe SSD Emulator");
        assert_eq!(id.fr, "0.2.0");
        assert_eq!(id.ver, VER_2_4);
        assert_eq!(id.cntrltype, CNTRLTYPE_IO);
        assert_eq!(id.sanicap, SANICAP_BES | if cfg!(feature = "crypto-erase") { SANICAP_CES } else { 0 });
        assert_eq!(id.lpa & 0x6, 0x6);
        assert_eq!(1usize << id.mdts, MAX_XFER_BLOCKS); // MDTS in 4 KiB units
        assert_eq!(id.oacs & 0x2, 0x2); // Format NVM supported
        assert_eq!(id.oacs & 0x1, 0x1); // Security Send / Receive supported
        assert_eq!(id.aerl, AERL);
        assert_eq!(id.elpe, ELPE);
        assert_eq!(id.wctemp, TEMP_WARN_K);
        assert_eq!(id.cctemp, TEMP_CRIT_K);
        assert_eq!((id.sqes, id.cqes), (0x66, 0x44));
        assert_eq!(id.maxcmd as usize, QUEUE_DEPTH - 1);
        assert_eq!(id.nn, 16);
        assert_eq!(id.oncs & 0x4, 0x4); // Dataset Management
        assert_eq!(id.vwc, 1);
    });
}

#[test]
fn identify_namespace_and_list() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        let ns = ssd.identify_namespace(NSID).await.unwrap();
        assert_eq!(ns.nsze, LOGICAL_BLOCKS as u64);
        assert_eq!(ns.ncap, LOGICAL_BLOCKS as u64);
        assert_eq!(ns.nuse, 0);
        assert_eq!(ns.lbads, 12);
        assert_eq!(ns.nlbaf as usize, nvme_rs::pi::LBAF_COUNT - 1);
        assert_eq!(ns.dlfeat & 1, 1);

        assert_eq!(write_fill(&ssd, 0, 8, 0xA5, hb).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success); // NUSE counts pages mapped on flash
        ssd.quiesce().await;
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nuse, 8); // NUSE tracks valid pages
        assert_eq!(ssd.trim(0, 3).await, Status::Success);
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nuse, 5);

        assert_eq!(ssd.identify_namespace(2).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE); // not an NVM namespace
        assert_eq!(ssd.identify_namespace(17).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        assert_eq!(ssd.identify_ns_list(1).await.unwrap(), vec![2, 3, 4, 5]);
        assert!(ssd.identify_ns_list(5).await.unwrap().is_empty());
    });
}

#[test]
fn identify_bad_requests() {
    let ssd = Ssd::new();
    let buf = ssd.host_alloc(4096);
    run(&ssd, async {
        // unknown CNS
        let c = ssd.admin(AdminCmd::identify(0x30, 0, buf)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        // unknown opcode
        let c = ssd.admin(AdminCmd { opcode: 0x7F, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_OPCODE);
        // data buffer outside every bus window -> DMA bus error
        let c = ssd.admin(AdminCmd::identify(CNS_CONTROLLER, 0, 0x1000)).await;
        assert_eq!(c.status, NvmeStatus::DATA_TRANSFER_ERROR);
        assert!(ssd.dma.stats.borrow().errors >= 1);
        // the controller is still healthy
        assert!(ssd.identify_controller().await.is_ok());
    });
}

#[test]
fn error_log_records_failed_admin_commands() {
    let ssd = Ssd::new();
    let buf = ssd.host_alloc(4096);
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        // an unknown CNS: an entry on SQ 0 with the command's id and namespace, no LBA
        let c = ssd.admin(AdminCmd::identify(0x30, 7, buf)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        let log = ssd.error_log(false).await.unwrap();
        assert_eq!(log.len(), 1);
        assert_eq!((log[0].error_count, log[0].sqid, log[0].cid, log[0].lba, log[0].nsid), (1, 0, c.cid, 0, 7));
        assert_eq!(log[0].status_field, NvmeStatus::INVALID_FIELD.field());

        // an unknown opcode, then a failed I/O: one sequence of error counts, newest first
        let c2 = ssd.admin(AdminCmd { opcode: 0x7F, ..Default::default() }).await;
        assert_eq!(c2.status, NvmeStatus::INVALID_OPCODE);
        assert_eq!(ssd.execute_on(1, Op::Read, LOGICAL_BLOCKS as u64, 1, hb).await.unwrap().status, Status::InvalidField);
        let log = ssd.error_log(false).await.unwrap();
        assert_eq!(log.iter().map(|e| (e.error_count, e.sqid)).collect::<Vec<_>>(), [(3, 1), (2, 0), (1, 0)]);
        assert_eq!((log[1].cid, log[1].status_field), (c2.cid, NvmeStatus::INVALID_OPCODE.field()));

        // a successful admin command adds nothing, and SMART counts every entry
        assert!(ssd.identify_controller().await.is_ok());
        assert_eq!(ssd.error_log(false).await.unwrap().len(), 3);
        assert_eq!(ssd.smart_log(false).await.unwrap().error_log_entries, 3);
    });
}

// ---- Get Log Page ----------------------------------------------------------------------

#[test]
fn smart_log_counters() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(2 * PAGE_SIZE);
    run(&ssd, async {
        for i in 0..5u64 {
            assert_eq!(ssd.write(i * 2, 2, hb).await, Status::Success);
        }
        for i in 0..3u64 {
            assert_eq!(ssd.read(i, 1, hb).await, Status::Success);
        }
        let s = ssd.smart_log(false).await.unwrap();
        assert_eq!(s.host_write_cmds, 5);
        assert_eq!(s.host_read_cmds, 3);
        assert_eq!(s.data_units_written, 1); // 80 x 512 B = 41 kB -> 1 unit (rounded up)
        assert_eq!(s.data_units_read, 1);
        assert_eq!(s.power_cycles, 1);
        assert_eq!(s.unsafe_shutdowns, 0);
        assert_eq!(s.media_errors, 0);
        assert_eq!(s.available_spare, 100);
        assert_eq!(s.spare_threshold, SPARE_THRESHOLD_PCT);
        assert_eq!(s.percentage_used, 0);
        assert_eq!(s.critical_warning, 0);
        assert!(s.temperature_k >= TEMP_BASE_K && s.temperature_k <= TEMP_BASE_K + 20);
    });
}

#[test]
fn error_log_records_failures() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        assert!(ssd.error_log(false).await.unwrap().is_empty());

        // 1) invalid field: LBA out of range
        let bad_lba = LOGICAL_BLOCKS as u64;
        let c = ssd.execute_on(1, Op::Read, bad_lba, 1, hb).await.unwrap();
        assert_eq!(c.status, Status::InvalidField);
        let log = ssd.error_log(false).await.unwrap();
        assert_eq!(log.len(), 1);
        assert_eq!(log[0].error_count, 1);
        assert_eq!(log[0].sqid, 1);
        assert_eq!(log[0].cid, c.cid);
        assert_eq!(log[0].lba, bad_lba);
        assert_eq!(log[0].nsid, NSID);
        assert_eq!(log[0].status_field, NvmeStatus::INVALID_FIELD.field());

        // 2) uncorrectable media error, newest entry first
        assert_eq!(write_fill(&ssd, 0, 8, 0x11, hb).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        inject_uncorrectable(&ssd, 3);
        assert_eq!(ssd.read(3, 1, hb).await, Status::MediaError);
        let log = ssd.error_log(false).await.unwrap();
        assert_eq!(log.len(), 2);
        assert_eq!(log[0].error_count, 2);
        assert_eq!(log[0].lba, 3);
        assert_eq!(log[0].status_field, NvmeStatus::UNRECOVERED_READ.field());
        assert_eq!(log[1].error_count, 1);

        let s = ssd.smart_log(false).await.unwrap();
        assert_eq!(s.media_errors, 1);
        assert_eq!(s.error_log_entries, 2);
        assert_ne!(s.critical_warning & CW_RELIABILITY, 0);

        // 3) log page offset: only the second (older) entry
        let part = ssd.get_log_page_at(LID_ERROR, 64, 64, true).await.unwrap();
        let e = parse_error_log(&part);
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].error_count, 1);
    });
}

#[test]
fn log_page_validation_and_fw_slot() {
    let ssd = Ssd::new();
    let buf = ssd.host_alloc(4096);
    run(&ssd, async {
        let c = ssd.admin(AdminCmd::get_log_page(0x7E, NSID_ALL, buf, 512, true, 0)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_LOG_PAGE);
        let c = ssd.admin(AdminCmd::get_log_page(LID_SMART, NSID_ALL, buf, 512, true, 2)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD); // offset not dword aligned
        let c = ssd.admin(AdminCmd::get_log_page(LID_SMART, NSID_ALL, buf, 512, true, 512)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD); // offset past the end
        let c = ssd.admin(AdminCmd::get_log_page(LID_SMART, 17, buf, 512, true, 0)).await;
        assert_eq!(c.status, NvmeStatus::INVALID_NAMESPACE);
        let c = ssd.admin(AdminCmd::get_log_page(LID_SMART, NSID_ALL, 0x10, 512, true, 0)).await;
        assert_eq!(c.status, NvmeStatus::DATA_TRANSFER_ERROR);

        // short read: only the first 64 bytes of the SMART page
        let b = ssd.get_log_page(LID_SMART, 64, true).await.unwrap();
        assert_eq!(b.len(), 64);
        assert_eq!(b[3], 100); // available spare

        let fw = ssd.get_log_page(LID_FW_SLOT, 512, true).await.unwrap();
        assert_eq!(fw[0], 1); // active slot 1
        assert_eq!(&fw[8..13], b"0.2.0"); // FRS1
    });
}

// ---- Features ------------------------------------------------------------------------------

#[test]
fn features_get_set() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // defaults
        assert_eq!(ssd.get_feature(FID_TEMP_THRESHOLD).await.dw0, TEMP_WARN_K as u32);
        assert_eq!(ssd.get_feature(FID_VOLATILE_WC).await.dw0, 1);
        let nq = (MAX_IO_QUEUES as u32 - 1) | ((MAX_IO_QUEUES as u32 - 1) << 16);
        assert_eq!(ssd.get_feature(FID_NUM_QUEUES).await.dw0, nq);

        // set + get round trip
        assert!(ssd.set_feature(FID_ARBITRATION, 0x0001_2345).await.status.is_success());
        assert_eq!(ssd.get_feature(FID_ARBITRATION).await.dw0, 0x0001_2345);
        assert!(ssd.set_feature(FID_TEMP_THRESHOLD, 350).await.status.is_success());
        assert_eq!(ssd.get_feature(FID_TEMP_THRESHOLD).await.dw0, 350);
        // SEL=1 reports the default
        let d = ssd.admin(AdminCmd::get_features(FID_TEMP_THRESHOLD, 1)).await;
        assert_eq!(d.dw0, TEMP_WARN_K as u32);

        // rejections
        assert_eq!(ssd.set_feature(0x7E, 1).await.status, NvmeStatus::INVALID_FIELD); // unknown FID
        assert_eq!(ssd.get_feature(0x7E).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.set_feature(FID_POWER_MGMT, 4).await.status, NvmeStatus::INVALID_FIELD); // four power states, 0..3
        assert_eq!(ssd.set_feature(FID_TEMP_THRESHOLD, 350 | (2 << 16)).await.status, NvmeStatus::INVALID_FIELD); // TMPSEL 2: no such sensor
        let c = ssd.admin(AdminCmd::set_features(FID_NUM_QUEUES, 0, true)).await;
        assert_eq!(c.status, NvmeStatus::FEATURE_NOT_SAVEABLE);
        let c = ssd.admin(AdminCmd::get_features(FID_ARBITRATION, 3)).await;
        assert_eq!(c.dw0, 0b101); // SEL=capabilities: saveable, changeable

        // Number of Queues: request is clamped to what the controller has
        assert_eq!(ssd.set_feature(FID_NUM_QUEUES, 0xFFFE | (0xFFFE << 16)).await.dw0, nq);
        assert_eq!(ssd.set_feature(FID_NUM_QUEUES, 0xFFFF).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.set_feature(FID_NUM_QUEUES, 1 | (1 << 16)).await.dw0, 1 | (1 << 16));
        assert_eq!(ssd.get_feature(FID_NUM_QUEUES).await.dw0, 1 | (1 << 16));
    });
}

#[test]
fn volatile_write_cache_feature() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        // the feature is kept and reported; writes work either way (and land on the media before they complete)
        assert_eq!(ssd.get_feature(FID_VOLATILE_WC).await.dw0 & 1, 1, "on by default");
        assert_eq!(write_fill(&ssd, 0, 1, 1, hb).await, Status::Success);
        assert!(ssd.set_feature(FID_VOLATILE_WC, 0).await.status.is_success());
        assert_eq!(ssd.get_feature(FID_VOLATILE_WC).await.dw0 & 1, 0);
        assert_eq!(write_fill(&ssd, 1, 1, 2, hb).await, Status::Success);
        assert!(ssd.set_feature(FID_VOLATILE_WC, 1).await.status.is_success());
        assert_eq!(write_fill(&ssd, 2, 1, 3, hb).await, Status::Success);
        assert_eq!(ssd.get_feature(FID_VOLATILE_WC).await.dw0 & 1, 1);
    });
}

// ---- I/O queue management ------------------------------------------------------------------------

#[test]
fn io_queue_create_delete() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    let mem = ssd.host_alloc(4096);
    run(&ssd, async {
        // queue 2 does not exist yet
        assert_eq!(ssd.submit_on(2, Op::Read, 0, 1, hb).unwrap_err(), HostError::NoSuchQueue);
        assert_eq!(ssd.submit_on(0, Op::Read, 0, 1, hb).unwrap_err(), HostError::NoSuchQueue);
        assert_eq!(ssd.submit_on(99, Op::Read, 0, 1, hb).unwrap_err(), HostError::NoSuchQueue);

        // validation
        let st = |c: AdminCqe| c.status;
        assert_eq!(st(ssd.admin(AdminCmd::create_io_cq(0, 8, mem, true, 0)).await), NvmeStatus::INVALID_QID);
        let too_big = MAX_IO_QUEUES as u16 + 1;
        assert_eq!(st(ssd.admin(AdminCmd::create_io_cq(too_big, 8, mem, true, 1)).await), NvmeStatus::INVALID_QID);
        assert_eq!(st(ssd.admin(AdminCmd::create_io_cq(1, 8, mem, true, 1)).await), NvmeStatus::INVALID_QID); // exists
        assert_eq!(st(ssd.admin(AdminCmd::create_io_cq(2, 1, mem, true, 2)).await), NvmeStatus::INVALID_QSIZE);
        let big = QUEUE_DEPTH as u16 + 1;
        assert_eq!(st(ssd.admin(AdminCmd::create_io_cq(2, big, mem, true, 2)).await), NvmeStatus::INVALID_QSIZE);
        assert_eq!(st(ssd.admin(AdminCmd::create_io_cq(2, 8, 0x10, true, 2)).await), NvmeStatus::INVALID_FIELD); // bad memory
        assert_eq!(st(ssd.admin(AdminCmd::create_io_sq(2, 8, mem, 2, 0)).await), NvmeStatus::CQ_INVALID); // no CQ 2 yet

        // create pair 2 (8 entries), use it
        ssd.create_io_queue_pair(2, 8).await.unwrap();
        let c = ssd.execute_on(2, Op::Write, 0, 1, hb).await.unwrap();
        assert_eq!(c.status, Status::Success);

        // per-queue depth: 8 entries -> 7 outstanding commands
        let mut tickets = Vec::new();
        let mut full = 0;
        for i in 0..10u64 {
            match ssd.submit_on(2, Op::Read, i, 1, hb) {
                Ok(t) => tickets.push(t),
                Err(HostError::QueueFull) => full += 1,
                Err(e) => panic!("{:?}", e),
            }
        }
        assert_eq!(tickets.len(), 7);
        assert_eq!(full, 3);
        for t in tickets {
            assert_eq!(ssd.wait(t).await.status, Status::Success);
        }

        // a CQ cannot be deleted while an SQ is attached
        assert_eq!(st(ssd.admin(AdminCmd::delete_io_cq(2)).await), NvmeStatus::INVALID_QUEUE_DELETION);

        // deleting an SQ drains its outstanding commands first
        let t: Vec<_> = (0..4u64).map(|i| ssd.submit_on(2, Op::Read, i, 1, hb).unwrap()).collect();
        assert_eq!(st(ssd.admin(AdminCmd::delete_io_sq(2)).await), NvmeStatus::SUCCESS);
        for t in t {
            assert_eq!(ssd.wait(t).await.status, Status::Success); // none was lost
        }
        assert_eq!(ssd.submit_on(2, Op::Read, 0, 1, hb).unwrap_err(), HostError::NoSuchQueue);
        assert_eq!(st(ssd.admin(AdminCmd::delete_io_sq(2)).await), NvmeStatus::INVALID_QID); // already gone
        assert_eq!(st(ssd.admin(AdminCmd::delete_io_cq(2)).await), NvmeStatus::SUCCESS);
        assert_eq!(st(ssd.admin(AdminCmd::delete_io_cq(2)).await), NvmeStatus::INVALID_QID);
    });
}

#[test]
fn default_queue_pair_can_be_recreated() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        assert_eq!(write_fill(&ssd, 7, 1, 0x42, hb).await, Status::Success);
        ssd.delete_io_queue_pair(1).await.unwrap();
        // no queue left: the convenience API rejects locally
        assert_eq!(ssd.read(7, 1, hb).await, Status::InvalidField);
        ssd.create_io_queue_pair(1, 16).await.unwrap();
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.read(7, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x42)); // data survived
    });
}

#[test]
fn queue_count_respects_set_features() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // allocate one SQ and one CQ only
        assert!(ssd.set_feature(FID_NUM_QUEUES, 0).await.status.is_success());
        assert_eq!(ssd.create_io_queue_pair(2, 8).await.unwrap_err(), NvmeStatus::INVALID_QID);
        // raise the limit again
        assert!(ssd.set_feature(FID_NUM_QUEUES, 3 | (3 << 16)).await.status.is_success());
        ssd.create_io_queue_pair(2, 8).await.unwrap();
    });
}

// ---- Abort / Async events ---------------------------------------------------------------------------

#[test]
fn abort_async_event_request() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let t = ssd.async_event_request().unwrap();
        // the abort is processed after the AER (admin commands run in order)
        let c = ssd.abort(0, t.0).await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        assert_eq!(c.dw0, 0); // aborted
        let a = ssd.admin_wait(t).await;
        assert_eq!(a.status, NvmeStatus::ABORT_REQUESTED);
        assert_eq!(ssd.aer_outstanding(), 0);

        // nothing to abort
        let c = ssd.abort(0, 5).await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        assert_eq!(c.dw0, 1); // "command not aborted"
        let c = ssd.abort(1, 5).await; // I/O queue commands cannot be aborted here
        assert_eq!(c.dw0, 1);
    });
}

#[test]
fn async_event_request_limit() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let parked: Vec<_> = (0..=AERL as usize).map(|_| ssd.async_event_request().unwrap()).collect();
        let extra = ssd.async_event_request().unwrap();
        let c = ssd.admin_wait(extra).await;
        assert_eq!(c.status, NvmeStatus::AER_LIMIT);
        assert_eq!(ssd.aer_outstanding(), AERL as usize + 1);
        drop(parked);
    });
}

#[test]
fn async_event_media_error_and_masking() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        assert_eq!(write_fill(&ssd, 0, 8, 0x33, hb).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;

        let aer1 = ssd.async_event_request().unwrap();
        let aer2 = ssd.async_event_request().unwrap();
        // enable events for spare, temperature and reliability warnings
        let cfg = (CW_SPARE | CW_TEMPERATURE | CW_RELIABILITY) as u32;
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, cfg).await.status.is_success());
        assert_eq!(ssd.aer_outstanding(), 2);

        // 1) a media error asserts the reliability warning -> first AER completes
        inject_uncorrectable(&ssd, 3);
        assert_eq!(ssd.read(3, 1, hb).await, Status::MediaError);
        let ev = ssd.admin_wait(aer1).await;
        assert_eq!(ev.status, NvmeStatus::SUCCESS);
        assert_eq!(ev.dw0, event_dw0(AET_SMART, AEI_SMART_RELIABILITY, LID_SMART));
        assert_eq!(ssd.aer_outstanding(), 1);

        // 2) SMART events are masked until the log page is read: a temperature
        //    excursion now must NOT complete the second AER
        ssd.nvme_set_temperature(Some(TEMP_CRIT_K));
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, cfg).await.status.is_success()); // re-evaluates health
        assert_ne!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        assert_eq!(ssd.aer_outstanding(), 1);

        // 3) reading the log (without RAE) re-arms the event type and shows both warnings
        let s = ssd.smart_log(false).await.unwrap();
        assert_eq!(s.critical_warning, CW_TEMPERATURE | CW_RELIABILITY);
        assert_eq!(s.temperature_k, TEMP_CRIT_K);

        // 4) temperature drops, then rises again -> the second AER completes
        ssd.nvme_set_temperature(None);
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, cfg).await.status.is_success());
        assert_eq!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        ssd.nvme_set_temperature(Some(TEMP_CRIT_K));
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, cfg).await.status.is_success());
        let ev = ssd.admin_wait(aer2).await;
        assert_eq!(ev.dw0, event_dw0(AET_SMART, AEI_SMART_TEMPERATURE, LID_SMART));
        assert_eq!(ssd.aer_outstanding(), 0);
    });
}

#[test]
fn async_event_queued_until_requested() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, CW_TEMPERATURE as u32).await.status.is_success());
        ssd.nvme_set_temperature(Some(TEMP_CRIT_K));
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, CW_TEMPERATURE as u32).await.status.is_success());
        assert_eq!(ssd.aer_outstanding(), 0); // nobody was waiting: the event is held

        // the next AER completes immediately with the held event
        let t = ssd.async_event_request().unwrap();
        let ev = ssd.admin_wait(t).await;
        assert_eq!(ev.dw0, event_dw0(AET_SMART, AEI_SMART_TEMPERATURE, LID_SMART));
        assert_eq!(ssd.aer_outstanding(), 0);
    });
}

#[test]
fn events_only_when_enabled() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let t = ssd.async_event_request().unwrap();
        // async event config is 0: the warning bit is set but no event is raised
        ssd.nvme_set_temperature(Some(TEMP_CRIT_K));
        assert!(ssd.set_feature(FID_ARBITRATION, 0).await.status.is_success()); // any command re-checks health
        assert_ne!(ssd.critical_warning() & CW_TEMPERATURE, 0);
        assert_eq!(ssd.aer_outstanding(), 1);
        let _ = t;
    });
}

#[test]
fn spare_exhaustion_raises_event() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    ssd.ftl.borrow_mut().set_endurance(3); // wear the drive out quickly
    run(&ssd, async {
        let aer = ssd.async_event_request().unwrap();
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, CW_SPARE as u32).await.status.is_success());
        let mut x = 0x2545F4914F6CDD1Du64;
        let mut nospace = 0;
        let mut k = 0u32;
        while k < 60_000 && nospace < 5 {
            x ^= x >> 12;
            x ^= x << 25;
            x ^= x >> 27;
            let lba = (x.wrapping_mul(2685821657736338717) >> 32) % 3000;
            if write_fill(&ssd, lba, 1, k as u8, hb).await == Status::NoSpace {
                nospace += 1;
            }
            k += 1;
        }
        ssd.quiesce().await;
        assert!(nospace > 0);

        let ev = ssd.admin_wait(aer).await; // already completed during the wear-out
        assert_eq!(ev.dw0, event_dw0(AET_SMART, AEI_SMART_SPARE, LID_SMART));
        let s = ssd.smart_log(false).await.unwrap();
        println!("end of life: available spare = {}%, critical warning = {:#04x}", s.available_spare, s.critical_warning);
        assert!(s.available_spare < SPARE_THRESHOLD_PCT);
        assert_ne!(s.critical_warning & CW_SPARE, 0);
    });
}

// ---- interrupt coalescing -------------------------------------------------------------------------------

#[cfg(feature = "coalescing")]
#[test]
fn interrupt_coalescing() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        assert_eq!(write_fill(&ssd, 0, 8, 0x5A, hb).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;

        // aggregate 4 completions (THR = 3, 0's based) or 1 ms (TIME = 10 x 100 us)
        let v = 3 | (10 << 8);
        assert!(ssd.set_feature(FID_IRQ_COALESCING, v).await.status.is_success());

        // a lone completion waits for the aggregation time
        assert_eq!(ssd.read(0, 1, hb).await, Status::Success);
        let alone = ssd.host_last_latency_ns();

        // four concurrent completions trip the threshold and go out together, early
        let t: Vec<_> = (0..4u64).map(|i| ssd.submit(Op::Read, i, 1, page(hb, i as usize)).unwrap()).collect();
        let mut worst = 0;
        for t in t {
            let c = ssd.wait(t).await;
            assert_eq!(c.status, Status::Success);
            worst = worst.max(c.latency_ns);
        }
        println!(
            "coalescing: lone completion = {:.0} us, 4 aggregated = {:.0} us worst",
            alone as f64 / 1e3,
            worst as f64 / 1e3
        );
        assert!(alone >= 1_000_000, "a lone completion waits out the aggregation time");
        assert!(worst < 500_000);

        // disabled again: back to the plain read latency
        assert!(ssd.set_feature(FID_IRQ_COALESCING, 0).await.status.is_success());
        assert_eq!(ssd.read(0, 1, hb).await, Status::Success);
        assert!(ssd.host_last_latency_ns() < 100_000);
    });
}

// ---- Format NVM ---------------------------------------------------------------------------------------------

#[test]
fn format_nvm() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        for l in (0..96u64).step_by(8) {
            assert_eq!(write_fill(&ssd, l, 8, 0xC3, hb).await, Status::Success);
        }
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nuse, 96);

        // validation leaves the data alone
        assert_eq!(ssd.admin(AdminCmd::format_nvm(NSID, nvme_rs::pi::LBAF_COUNT as u8, 0)).await.status, NvmeStatus::INVALID_FORMAT);
        assert_eq!(ssd.admin(AdminCmd::format_nvm(2, 0, 0)).await.status, NvmeStatus::INVALID_NAMESPACE); // compute: CP 1.2 section 4.1.2
        assert_eq!(ssd.admin(AdminCmd::format_nvm(NSID, 0, 3)).await.status, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nuse, 96);

        // SES = 0: unmap only, no physical erase
        let erases0 = ssd.ftl.borrow().nand_stats().block_erases;
        assert_eq!(ssd.format_nvm(0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.ftl.borrow().valid_pages(), 0);
        assert_eq!(ssd.ftl.borrow().nand_stats().block_erases, erases0);
        ssd.host_fill(hb, PAGE_SIZE, 0xFF);
        assert_eq!(ssd.read(5, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0)); // deallocated reads zero

        // SES = 1: user data erase returns every used block to the free pool
        assert_eq!(write_fill(&ssd, 0, 8, 0x77, hb).await, Status::Success);
        let c = ssd.admin(AdminCmd::format_nvm(NSID, 0, 1)).await;
        assert_eq!(c.status, NvmeStatus::SUCCESS);
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nuse, 0);
        let bad = ssd.ftl.borrow().nand_stats().bad_blocks as usize;
        let meta = ssd.ftl.borrow().meta_stats().meta_blocks as usize; // the checkpoint's blocks are not free
        assert_eq!(ssd.ftl.borrow().free_blocks(), TOTAL_BLOCKS - bad - meta);
        assert!(ssd.ftl.borrow().nand_stats().block_erases > erases0);

        // the drive is fully usable afterwards
        assert_eq!(write_fill(&ssd, 10, 1, 0x99, hb).await, Status::Success);
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.read(10, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x99));
    });
}

#[test]
fn format_waits_for_inflight_io() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.host_fill(hb, PAGE_SIZE, 0x21);
        let t: Vec<_> = (0..6u64).map(|i| ssd.submit(Op::Write, i, 1, hb).unwrap()).collect();
        assert_eq!(ssd.format_nvm(1).await, NvmeStatus::SUCCESS);
        for t in t {
            assert_eq!(ssd.wait(t).await.status, Status::Success); // nothing was dropped or failed
        }
        assert_eq!(write_fill(&ssd, 50, 1, 0x44, hb).await, Status::Success);
        assert_eq!(ssd.read(50, 1, hb).await, Status::Success);
    });
}

// ---- queues, concurrency, power cycle ----------------------------------------------------------------------------

#[test]
fn admin_queue_depth_and_concurrency() {
    let ssd = Ssd::new();
    let b = ssd.host_alloc(4096);
    let mut tickets = Vec::new();
    let mut full = 0;
    for _ in 0..10 {
        match ssd.admin_submit(AdminCmd::identify(CNS_CONTROLLER, 0, b)) {
            Ok(t) => tickets.push(t),
            Err(HostError::QueueFull) => full += 1,
            Err(e) => panic!("{:?}", e),
        }
    }
    assert_eq!(tickets.len(), ADMIN_QUEUE_DEPTH - 1);
    assert_eq!(full, 10 - tickets.len());
    run(&ssd, async {
        for t in tickets {
            assert!(ssd.admin_wait(t).await.status.is_success());
        }
        // ids are recycled: many more admin commands than the queue depth
        for _ in 0..50 {
            assert!(ssd.identify_controller().await.is_ok());
        }
    });
}

#[test]
fn admin_concurrent_with_io() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    let bufs: Vec<u64> = (0..3).map(|_| ssd.host_alloc(4096)).collect();
    run(&ssd, async {
        let io = async {
            for i in 0..200u64 {
                assert_eq!(ssd.write(i, 1, hb).await, Status::Success);
            }
        };
        let adm = async {
            let tickets: Vec<_> = bufs
                .iter()
                .map(|&b| ssd.admin_submit(AdminCmd::identify(CNS_CONTROLLER, 0, b)).unwrap())
                .collect();
            for t in tickets {
                assert!(ssd.admin_wait(t).await.status.is_success());
            }
            for &b in &bufs {
                assert_eq!(parse_identify_controller(&ssd.host_copy_out(b, 4096)).nn, 16);
            }
            let s = ssd.smart_log(true).await.unwrap(); // mid-stream: some writes counted
            assert!(s.host_write_cmds <= 200);
        };
        join(io, adm).await;
        assert_eq!(ssd.smart_log(true).await.unwrap().host_write_cmds, 200);
    });
}

#[test]
fn power_cycle_resets_controller_state_keeps_smart() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        #[cfg(feature = "coalescing")]
        assert!(ssd.set_feature(FID_IRQ_COALESCING, 3 | (10 << 8)).await.status.is_success());
        ssd.create_io_queue_pair(2, 8).await.unwrap();
        assert_eq!(write_fill(&ssd, 0, 1, 0x61, hb).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
    });

    let ssd = ssd.power_cycle(); // controller RAM lost, NAND + SMART kept
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        // volatile controller state is back to defaults
        assert_eq!(ssd.get_feature(FID_IRQ_COALESCING).await.dw0, 0);
        assert_eq!(ssd.submit_on(2, Op::Read, 0, 1, hb).unwrap_err(), HostError::NoSuchQueue);
        // SMART counters persisted and recorded the (unclean) power cycle
        let s = ssd.smart_log(false).await.unwrap();
        assert_eq!(s.power_cycles, 2);
        assert_eq!(s.unsafe_shutdowns, 1);
        assert_eq!(s.host_write_cmds, 1);
        // user data survived
        assert_eq!(ssd.read(0, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x61));
    });
}

// ---- NVMe 2.x discovery logs -------------------------------------------------------------------------

#[test]
fn supported_log_pages() {
    let b = build_supported_log_pages(NvmeVersion::V2_4);
    assert_eq!(b.len(), 1024);
    assert_eq!(le_u32(&b, 4 * LID_SANITIZE as usize), 1); // LSUPP
    assert_eq!(le_u32(&b, 4 * 0x04), 1); // Changed Namespace List
    assert_eq!(le_u32(&b, 4 * 0x06), 1); // Device Self-test
    assert_eq!(le_u32(&b, 4 * 0x1F), 0);
    assert_eq!(le_u32(&b, 4 * 0x12), 1); // Feature Identifiers Supported and Effects

    let ssd = Ssd::new();
    run(&ssd, async {
        let lids = ssd.supported_log_pages().await.unwrap();
        let mut want = vec![0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x0D, 0x0E, 0x12, 0x80, 0x81, 0x82, 0x83, 0x84, 0xC0]; // + persistent event log, LBA status information (0Eh), reservation notification, vendor C0h
            if cfg!(feature = "zns") {
                want.push(0xBF); // Changed Zone List
            }
            if cfg!(feature = "cs") {
                want.push(0xE5); // Host Addressable Namespace List (vendor specific range)
            }
            want.push(LID_CHANGED_ALLOC_NS);
            if cfg!(all(feature = "sanitize", feature = "crypto-erase")) {
                want.push(LID_SANITIZE_NS_LIST);
            }
            nvme_rs::logpages::for_each_ext_lid(NvmeVersion::V2_4, &mut |l| want.push(l)); // + endurance group, predictable latency, ANA, media units, lockdown, ... (logpages_tests)
            want.sort();
            assert_eq!(lids, want);
        // everything advertised can actually be read
        for lid in lids {
            if lid == 0x0D || matches!(lid, 0x09 | 0x0A | 0x16 | 0x20..=0x23) {
                continue; // Persistent Event Log needs an established context: see pel_tests; 09h, 0Ah and 16h need a log specific identifier: see logpages_tests
            }
            let len = if lid == LID_CMD_EFFECTS { 4096 } else { 512 };
            assert!(ssd.get_log_page(lid, len, true).await.is_ok(), "LID {lid:#x}");
        }
        // and a LID that is not advertised is rejected
        assert_eq!(ssd.get_log_page(0x1F, 512, true).await.unwrap_err(), NvmeStatus::INVALID_LOG_PAGE);
    });
}

#[test]
fn commands_supported_and_effects() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (admin, io) = ssd.commands_effects().await.unwrap();
        let ops: Vec<u8> = admin.iter().map(|a| a.0).collect();
        assert_eq!(ops, vec![0x00, 0x01, 0x02, 0x04, 0x05, 0x06, 0x08, 0x09, 0x0A, 0x0C, 0x0D, 0x10, 0x11, 0x14, 0x15, 0x18, 0x19, 0x1A, 0x1C, 0x1D, 0x1E, 0x24, 0x38, 0x3D, 0x3E, 0x41, 0x42, 0x7C, 0x80, 0x81, 0x82, 0x84, 0x85, 0x86, 0x88, 0x89, 0x8C, 0xC0, 0xC2, 0xC3, 0xC4, 0xC6, 0xC9, 0xCA, 0xCB, 0xCC, 0xCE]);
        let eff = |v: &Vec<(u8, u32)>, op: u8| v.iter().find(|e| e.0 == op).unwrap().1;
        assert_ne!(eff(&admin, OP_FORMAT_NVM) & CE_LBCC, 0); // format changes block content
        assert_ne!(eff(&admin, OP_SANITIZE) & CE_LBCC, 0);
        assert_eq!((eff(&admin, OP_SANITIZE) >> 16) & 7, 2); // exclusive controller-wide
        assert_eq!(eff(&admin, OP_IDENTIFY), CE_CSUPP); // no side effects
        assert_eq!(io.iter().map(|e| e.0).collect::<Vec<_>>(), vec![0x00, 0x01, 0x02, 0x04, 0x05, 0x08, 0x09, 0x0C, 0x0D, 0x0E, 0x11, 0x12, 0x15, 0x19, 0x1D, 0x80, 0x83, 0x84]); // + reservations, built-in vendor I/O
        assert_ne!(eff(&io, 0x01) & CE_LBCC, 0); // write
        assert_eq!(eff(&io, 0x02), CE_CSUPP); // read
        // an opcode that is not listed must really be rejected
        let c = ssd.admin(AdminCmd { opcode: 0x7F, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_OPCODE);
    });
}

// ---- Sanitize --------------------------------------------------------------------------------------------

#[test]
fn sanitize_wire_format() {
    let l = SanitizeLog {
        sprog: 0x8000,
        sstat: SSTAT_IN_PROGRESS | SSTAT_GDE,
        scdw10: 0x202,
        toeo: 1,
        tbee: 2,
        tcee: 3,
        toend: 4,
        tbend: 5,
        tcend: 6,
        mnsoip: 1,
        stnsid: 7,
    };
    let b = build_sanitize_log(&l);
    assert_eq!(b.len(), 512);
    assert_eq!((le_u32(&b, 40), le_u32(&b, 44)), (1, 7)); // MNSOIP, STNSID
    assert_eq!(le_u16(&b, 0), 0x8000); // SPROG
    assert_eq!(le_u16(&b, 2), 0x0102); // SSTAT
    assert_eq!(le_u32(&b, 4), 0x202); // SCDW10
    assert_eq!(le_u32(&b, 12), 2); // TBEE
    assert_eq!(le_u32(&b, 28), 6); // TCEND
    assert_eq!(parse_sanitize_log(&b), l);
    assert_eq!(l.status(), SSTAT_IN_PROGRESS);
    assert!(l.global_data_erased());

    let c = AdminCmd::sanitize(SANACT_BLOCK_ERASE, true, true);
    assert_eq!(c.opcode, 0x84);
    assert_eq!(c.cdw10, 2 | (1 << 3) | (1 << 9));
    assert_eq!(NvmeStatus::SANITIZE_IN_PROGRESS.field(), 0x1D << 1);
    assert_eq!(Status::SanitizeInProgress.to_nvme(), NvmeStatus::SANITIZE_IN_PROGRESS);
}

#[test]
fn sanitize_block_erase() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        // never sanitized; fresh drive has had no host data written
        let l = ssd.sanitize_log().await.unwrap();
        assert_eq!(l.status(), SSTAT_NEVER);
        assert!(l.global_data_erased());
        assert!(l.tbee >= 1 && l.tbee != SAN_NO_ESTIMATE);
        assert_eq!(l.toeo, SAN_NO_ESTIMATE); // overwrite not supported

        for lba in (0..64u64).step_by(8) {
            assert_eq!(write_fill(&ssd, lba, 8, 0xD4, hb).await, Status::Success);
        }
        assert!(!ssd.sanitize_log().await.unwrap().global_data_erased()); // host data present
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;
        let erases = ssd.ftl.borrow().nand_stats().block_erases;

        // 1) unsupported actions and bad fields
        // (Exit Failure Mode is a successful no-op from 2.0: see `sanitize_exit_failure_by_version`.)
        // (Crypto Erase is supported with `crypto-erase`: tests/encryption_tests.rs)
        let unsupported: &[u8] = if cfg!(feature = "crypto-erase") { &[SANACT_OVERWRITE, 0, 6] } else { &[SANACT_OVERWRITE, SANACT_CRYPTO_ERASE, 0, 6] };
        for &act in unsupported {
            let c = ssd.admin(AdminCmd::sanitize(act, false, false)).await;
            assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "SANACT {act}");
        }
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nuse, 64); // nothing was touched

        // 2) start: the command completes at once, the operation keeps running
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        let l = ssd.sanitize_log().await.unwrap();
        assert_eq!(l.status(), SSTAT_IN_PROGRESS);
        assert!(l.sprog < 0xFFFF);
        assert_eq!(l.scdw10 & 7, SANACT_BLOCK_ERASE as u32);
        assert!(l.global_data_erased());
        assert!(ssd.ftl.borrow().nand_stats().block_erases > erases);

        // 3) while it runs: media commands, Format and a second Sanitize are bounced
        ssd.host_fill(hb, PAGE_SIZE, 0xEE);
        assert_eq!(ssd.read(0, 1, hb).await, Status::SanitizeInProgress);
        assert_eq!(ssd.write(0, 1, hb).await, Status::SanitizeInProgress);
        assert_eq!(ssd.flush().await, Status::SanitizeInProgress);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0xEE)); // buffer untouched
        assert_eq!(ssd.format_nvm(1).await, NvmeStatus::SANITIZE_IN_PROGRESS);
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SANITIZE_IN_PROGRESS);
        // ... but queries still work, and bounced commands are not errors
        assert!(ssd.identify_controller().await.is_ok());
        assert!(ssd.smart_log(true).await.unwrap().host_read_cmds <= 100);
        // (the log holds only step 1's refused actions, which are admin errors)
        let log = ssd.error_log(true).await.unwrap();
        assert_eq!(log.len(), unsupported.len());
        assert!(log.iter().all(|e| e.sqid == 0 && e.status_field == NvmeStatus::INVALID_FIELD.field()));

        // 4) progress is monotonic and finishes
        let mut last = 0u16;
        let mut polls = 0;
        loop {
            let l = ssd.sanitize_log().await.unwrap();
            if l.status() != SSTAT_IN_PROGRESS {
                break;
            }
            assert!(l.sprog >= last);
            last = l.sprog;
            embassy_time::Timer::after_millis(5).await;
            polls += 1;
            assert!(polls < 10_000, "sanitize never finished");
        }
        let l = ssd.sanitize_log().await.unwrap();
        assert_eq!(l.status(), SSTAT_COMPLETED);
        assert_eq!(l.sprog, 0xFFFF);
        assert!(l.global_data_erased());

        // 5) data is gone, the drive works, and the first write clears GDE
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nuse, 0);
        ssd.host_fill(hb, PAGE_SIZE, 0xFF);
        assert_eq!(ssd.read(5, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0)); // reads as zeros
        assert_eq!(write_fill(&ssd, 9, 1, 0x3C, hb).await, Status::Success);
        assert!(!ssd.sanitize_log().await.unwrap().global_data_erased());
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.read(9, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x3C));
    });
}

#[test]
fn sanitize_waits_for_inflight_io() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        // data on flash, so reads take a full NAND read (~70 us) and stay in flight
        assert_eq!(write_fill(&ssd, 0, 8, 0x21, hb).await, Status::Success);
        assert_eq!(ssd.flush().await, Status::Success);
        ssd.quiesce().await;

        let t: Vec<_> = (0..4u64).map(|i| ssd.submit(Op::Read, i, 1, page(hb, i as usize)).unwrap()).collect();
        embassy_time::Timer::after_micros(20).await; // let the first commands get going
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);

        let mut st = Vec::new();
        for t in t {
            st.push(ssd.wait(t).await.status);
        }
        // A command already executing is allowed to finish (the sanitize waited for
        // it); one that had not been picked up yet is bounced.  Never anything else.
        assert_eq!(st[0], Status::Success, "{:?}", st);
        assert!(st.iter().all(|s| *s == Status::Success || *s == Status::SanitizeInProgress), "{:?}", st);
        assert_eq!(ssd.sanitize_log().await.unwrap().status(), SSTAT_IN_PROGRESS);
    });
}

#[test]
fn sanitize_state_survives_power_cycle() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        while ssd.sanitize_log().await.unwrap().status() == SSTAT_IN_PROGRESS {
            embassy_time::Timer::after_millis(5).await;
        }
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let l = ssd.sanitize_log().await.unwrap();
        assert_eq!(l.status(), SSTAT_COMPLETED); // history is kept in non-volatile state
        assert!(l.global_data_erased());
    });
}

// ---- NVMe revision 1.4 ... 2.4 -------------------------------------------------------------------------------

fn fresh(v: NvmeVersion) -> Ssd {
    Ssd::with_version(v)
}

#[test]
fn version_register_values() {
    let vs: Vec<u32> = NvmeVersion::ALL.iter().map(|v| v.vs()).collect();
    assert_eq!(vs, vec![0x0001_0400, 0x0002_0000, 0x0002_0100, 0x0002_0200, 0x0002_0300, 0x0002_0400]);
    for v in NvmeVersion::ALL {
        assert_eq!(NvmeVersion::from_vs(v.vs()), Some(v));
        // MJR.MNR.TER in the name matches the register
        let name = format!("{}.{}", v.vs() >> 16, (v.vs() >> 8) & 0xFF);
        assert_eq!(v.name(), name);
    }
    assert_eq!(NvmeVersion::from_vs(0x0001_0300), None);
    assert!(NvmeVersion::V1_4 < NvmeVersion::V2_0 && NvmeVersion::V2_3 < NvmeVersion::V2_4);
    assert_eq!(NvmeVersion::default(), NvmeVersion::V2_4);
    assert_eq!(Ssd::new().nvme_version(), NvmeVersion::V2_4);
}

/// The whole admin + I/O surface works at every revision.
#[test]
fn every_version_boots_and_works() {
    for v in NvmeVersion::ALL {
        let ssd = common::with_kv_zns(fresh(v));
        assert_eq!(ssd.nvme_version(), v);
        let hb = ssd.host_alloc(8 * PAGE_SIZE);
        run(&ssd, async {
            let id = ssd.identify_controller().await.unwrap();
            assert_eq!(id.ver, v.vs(), "{}", v.name());
            assert_eq!(id.cntrltype, CNTRLTYPE_IO);
            assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nsze, LOGICAL_BLOCKS as u64);
            assert_eq!(
                ssd.identify_ns_list(0).await.unwrap(),
                if v >= NvmeVersion::V2_0 { vec![1, 2, 3, 4, 5] } else { vec![1] }
            );

            assert_eq!(write_fill(&ssd, 0, 8, 0x5A, hb).await, Status::Success);
            assert_eq!(ssd.flush().await, Status::Success);
            ssd.host_fill(hb, 8 * PAGE_SIZE, 0);
            assert_eq!(ssd.read(0, 8, hb).await, Status::Success);
            assert!(ssd.host_copy_out(hb, 8 * PAGE_SIZE).iter().all(|&b| b == 0x5A));

            assert!(ssd.set_feature(FID_VOLATILE_WC, 1).await.status.is_success());
            ssd.create_io_queue_pair(2, 8).await.unwrap();
            ssd.delete_io_queue_pair(2).await.unwrap();
            let s = ssd.smart_log(false).await.unwrap();
            assert_eq!(s.host_write_cmds, 1);
            assert!(ssd.error_log(false).await.unwrap().is_empty());
            assert!(ssd.get_log_page(LID_FW_SLOT, 512, true).await.is_ok());
            assert!(ssd.commands_effects().await.is_ok());
            assert_eq!(ssd.format_nvm(1).await, NvmeStatus::SUCCESS);
            assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
            while ssd.sanitize_log().await.unwrap().status() == SSTAT_IN_PROGRESS {
                embassy_time::Timer::after_millis(10).await;
            }
            assert_eq!(ssd.sanitize_log().await.unwrap().status(), SSTAT_COMPLETED);
            assert_eq!(write_fill(&ssd, 3, 1, 0x77, hb).await, Status::Success);
        });
    }
}

#[test]
fn supported_log_pages_by_version() {
    for v in NvmeVersion::ALL {
        let ssd = fresh(v);
        let buf = ssd.host_alloc(4096);
        run(&ssd, async {
            let c = ssd.admin(AdminCmd::get_log_page(LID_SUPPORTED, NSID_ALL, buf, 1024, true, 0)).await;
            if v >= NvmeVersion::V2_0 {
                assert!(c.status.is_success(), "{}", v.name());
                let lids = ssd.supported_log_pages().await.unwrap();
                let mut want = [supported_lids(v), vec![0xC0]].concat(); // + the built-in vendor log
                want.sort(); // the log lists LIDs in ascending order
                assert_eq!(lids, want);
                assert_eq!(lids[0], LID_SUPPORTED);
                assert_eq!(lids.len(), want.len());
            } else {
                // 1.4 has no Supported Log Pages log: the LID is simply invalid
                assert_eq!(c.status, NvmeStatus::INVALID_LOG_PAGE, "{}", v.name());
                assert_eq!(supported_lids(v), vec![0x01, 0x02, 0x03, 0x05, 0x06, 0x07, 0x08, 0x0E, 0x09, 0x0A, 0x0B, 0x0C, 0x0F, 0x80, 0x81, 0x0D]);
            }
            // every page the controller claims (or that exists at all) is readable
            for lid in supported_lids(v) {
                if (lid == LID_SUPPORTED && v < NvmeVersion::V2_0) || lid == 0x0D || matches!(lid, 0x09 | 0x0A | 0x16 | 0x20..=0x23) {
                    continue; // (0Dh needs an established context: see pel_tests; 09h, 0Ah, 16h a log specific identifier: see logpages_tests)
                }
                let len = if lid == LID_CMD_EFFECTS { 4096 } else { 512 };
                assert!(ssd.get_log_page(lid, len, true).await.is_ok(), "{} LID {:#x}", v.name(), lid);
            }
        });
    }
}

#[test]
fn identify_cns_by_version() {
    for v in NvmeVersion::ALL {
        let ssd = fresh(v);
        let buf = ssd.host_alloc(4096);
        run(&ssd, async {
            let modern = v >= NvmeVersion::V2_0;
            let ask = |cns: u8, nsid: u32, csi: u8| ssd.admin(AdminCmd::identify_csi(cns, nsid, buf, csi));
            for cns in [CNS_NVM_NAMESPACE, CNS_NS_INDEPENDENT] {
                let c = ask(cns, NSID, 0).await;
                if modern {
                    assert!(c.status.is_success(), "{} CNS {:#x}", v.name(), cns);
                    assert_eq!(ask(cns, 17, 0).await.status, NvmeStatus::INVALID_NAMESPACE);
                } else {
                    assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "{} CNS {:#x}", v.name(), cns);
                }
            }
            let c = ask(CNS_NVM_CONTROLLER, 0, 0).await;
            assert_eq!(c.status.is_success(), modern, "{}", v.name());
            if modern {
                // the CSI must be validated: only the NVM command set (0) exists
                assert_eq!(ask(CNS_NVM_NAMESPACE, NSID, 2).await.status, NvmeStatus::INVALID_FIELD); // ZNS
                assert_eq!(ask(CNS_NVM_CONTROLLER, 0, 5).await.status, NvmeStatus::INVALID_FIELD);
            }
            // namespace descriptor list: every revision, valid NSID only
            assert!(ask(CNS_NS_DESCRIPTORS, NSID, 0).await.status.is_success());
            assert_eq!(ask(CNS_NS_DESCRIPTORS, 17, 0).await.status, NvmeStatus::INVALID_NAMESPACE);
            // anything else stays invalid
            assert_eq!(ask(0x1D, NSID, 0).await.status, NvmeStatus::INVALID_FIELD);
        });
    }
}

#[test]
fn ns_descriptors_by_version() {
    for v in NvmeVersion::ALL {
        let ssd = fresh(v);
        run(&ssd, async {
            let d = ssd.identify_ns_descriptors(NSID).await.unwrap();
            let ng = ssd.host_copy_out(ssd.host_alloc(16), 16); // just exercising the helper
            assert_eq!(ng.len(), 16);
            assert_eq!(d[0].0, NIDT_NGUID);
            assert_eq!(d[0].1.len(), 16);
            if v >= NvmeVersion::V2_0 {
                // the Command Set Identifier descriptor is mandatory from 2.0
                assert_eq!(d.len(), 2, "{}", v.name());
                assert_eq!(d[1], (NIDT_CSI, vec![0]));
            } else {
                assert_eq!(d.len(), 1, "{}", v.name());
            }
            // and the NGUID matches Identify Namespace byte for byte
            let mut b = [0u8; 4096];
            write_identify_ns(NvmeVersion::V2_0, LOGICAL_BLOCKS as u64, LOGICAL_BLOCKS as u64, 0, b"SSDEMU-NS1", true, &mut b);
            assert_eq!(&b[104..120], &d[0].1[..]);
        });
    }
}

#[test]
fn sanitize_exit_failure_by_version() {
    for v in NvmeVersion::ALL {
        let ssd = fresh(v);
        run(&ssd, async {
            let c = ssd.admin(AdminCmd::sanitize(SANACT_EXIT_FAILURE, false, false)).await;
            if v >= NvmeVersion::V2_0 {
                // nothing running and nothing failed: succeeds, does nothing (ECN003)
                assert_eq!(c.status, NvmeStatus::SUCCESS, "{}", v.name());
                assert_eq!(ssd.sanitize_log().await.unwrap().status(), SSTAT_NEVER);
            } else {
                assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "{}", v.name());
            }
            // while a sanitize runs it is rejected at every revision
            assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
            let c = ssd.admin(AdminCmd::sanitize(SANACT_EXIT_FAILURE, false, false)).await;
            assert_eq!(c.status, NvmeStatus::SANITIZE_IN_PROGRESS);
        });
    }
}

#[test]
fn flush_during_sanitize_by_version() {
    for v in NvmeVersion::ALL {
        for vwc in [true, false] {
            let ssd = fresh(v);
            run(&ssd, async {
                assert!(ssd.set_feature(FID_VOLATILE_WC, vwc as u32).await.status.is_success());
                assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
                let st = ssd.flush().await;
                // ECN007 (2.0+): Flush succeeds during a sanitize when there is no
                // volatile write cache to flush; otherwise it is rejected.
                let expect = if v >= NvmeVersion::V2_0 && !vwc { Status::Success } else { Status::SanitizeInProgress };
                assert_eq!(st, expect, "{} vwc={}", v.name(), vwc);
                // media access is rejected whatever the revision
                let hb = ssd.host_alloc(PAGE_SIZE);
                assert_eq!(ssd.read(0, 1, hb).await, Status::SanitizeInProgress);
            });
        }
    }
}

#[test]
fn version_survives_power_cycle() {
    for v in [NvmeVersion::V1_4, NvmeVersion::V2_1] {
        let ssd = fresh(v).power_cycle();
        assert_eq!(ssd.nvme_version(), v);
        run(&ssd, async {
            assert_eq!(ssd.identify_controller().await.unwrap().ver, v.vs());
        });
    }
}

// ---- Feature Identifiers Supported and Effects (log page 12h, 2.0+) -----------------------------------

#[test]
fn feature_effects_log_lists_what_get_features_accepts() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let fx = ssd.feature_effects().await.unwrap();
        let fids: Vec<u8> = fx.iter().map(|e| e.0).collect();
        let mut want = vec![0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F, 0x20, 0x25, 0x80, 0x81, 0x82, 0x83, 0x84, 0xC0, 0xCE];
        want.retain(|&f| f != 0x25 || cfg!(feature = "pwrmeas"));
        if cfg!(feature = "bootpart") {
            want.push(0x85);
            want.sort();
        }
        assert_eq!(fids, want); // + LBA range type (03h), error recovery (05h), read recovery level (12h), host memory buffer, reservations, rate limit, + write atomicity, timestamp, keep alive timer, KV config + vendor debug level, + host behavior (16h), namespace write protection (84h)
        for (fid, e) in &fx {
            assert_eq!(*e, FE_FSUPP, "FID {fid:#x}: no capability, inventory or UUID effects");
        }
        // the log and Get Features agree for every identifier
        for fid in 0..=255u8 {
            let mut cmd = AdminCmd::get_features(fid, 0);
            if fid == FID_KV_CONFIG {
                cmd.nsid = common::KV_NSID;
            }
            if fid == 0x83 || fid == 0x84 {
                cmd.nsid = NSID; // Reservation Persistence and Write Protection are per namespace
            }
            if fid == 0x03 || fid == 0x05 {
                cmd.nsid = NSID; // LBA Range Type and Error Recovery are per namespace
                cmd.prp1 = ssd.admin_host_buf(); // the range list comes back in a data buffer
            }
            if fid == 0x0E || fid == 0x0C || fid == 0xCE || fid == 0x81 || fid == 0x16 {
                cmd.prp1 = ssd.admin_host_buf(); // Timestamp returns its value in a data buffer
            }
            if fid == 0x1D {
                cmd.cdw11 = 1 << 16; // endurance group 1
            }
            if fid == 0x13 || fid == 0x14 || fid == 0x18 {
                cmd.cdw11 = 1; // NVM Set Identifier
            }
            if matches!(fid, 0x1F | 0x1C) {
                cmd.nsid = NSID; // namespace admin label, performance characteristics, FDP configuration
                cmd.prp1 = ssd.admin_host_buf();
            }
            let ok = ssd.admin(cmd).await.status.is_success();
            assert_eq!(ok, fids.contains(&fid), "FID {fid:#x}: Get Features {}", if ok { "works" } else { "fails" });
        }
    });
}

#[test]
fn feature_effects_include_registered_vendor_features() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(!ssd.feature_effects().await.unwrap().iter().any(|e| e.0 == 0xC5));
        ssd.vendor_register_feature(0xC5, 3, None).unwrap();
        let fx = ssd.feature_effects().await.unwrap();
        assert_eq!(fx.iter().find(|e| e.0 == 0xC5).map(|e| e.1), Some(FE_FSUPP));
        assert!(ssd.admin(AdminCmd::get_features(0xC5, 0)).await.status.is_success());
    });
}

#[test]
fn feature_effects_only_from_2_0() {
    let ssd = Ssd::with_version(NvmeVersion::V1_4);
    run(&ssd, async {
        assert!(ssd.feature_effects().await.is_err());
        let lids = ssd.supported_log_pages().await;
        assert!(lids.map_or(true, |l| !l.contains(&0x12)));
        // and the KV feature does not exist there
        assert!(!ssd.admin(AdminCmd::get_features(FID_KV_CONFIG, 0)).await.status.is_success());
    });
}

#[test]
fn feature_effects_page_lists_kv_config_only_from_2_0() {
    let old = build_feature_effects(NvmeVersion::V1_4);
    let new = build_feature_effects(NvmeVersion::V2_0);
    let at = |b: &[u8]| u32::from_le_bytes(b[FID_KV_CONFIG as usize * 4..][..4].try_into().unwrap());
    assert_eq!(at(&old), 0);
    assert_ne!(at(&new), 0);
}

#[test]
fn software_progress_marker_is_a_saved_counter_byte() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.get_feature(0x80).await.dw0, 0);
        assert!(ssd.set_feature(0x80, 0x1_07).await.status.is_success());
        assert_eq!(ssd.get_feature(0x80).await.dw0, 7, "only the low byte (PBSLC) is kept");
        let c = ssd.admin(AdminCmd::get_features(0x80, 1)).await;
        assert_eq!(c.dw0, 0, "the default is 0");
    });
}

#[test]
fn smart_log_is_built_in_a_pool_page_and_honours_offsets() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let free = ssd.prp_pool_free();
        let full = ssd.get_log_page(LID_SMART, 512, false).await.unwrap();
        assert_eq!(full.len(), 512);
        assert_eq!(parse_smart_log(&full).available_spare, 100);
        assert_eq!(ssd.prp_pool_free(), free, "the pool page went back");
        // a slice from the middle, and a read that runs past the end of the page
        let mid = ssd.get_log_page_at(LID_SMART, 64, 32, false).await.unwrap();
        assert_eq!(mid[..], full[32..96]);
        let tail = ssd.get_log_page_at(LID_SMART, 4096, 500, false).await.unwrap();
        assert_eq!(tail[..12], full[500..512]);
        assert!(tail[12..].iter().all(|&b| b == 0));
        // unaligned or out of range offsets are refused, and the page is still returned
        assert!(ssd.get_log_page_at(LID_SMART, 4, 2, false).await.is_err());
        assert!(ssd.get_log_page_at(LID_SMART, 4, 512, false).await.is_err());
        assert_eq!(ssd.prp_pool_free(), free);
    });
}

#[test]
fn identify_is_built_in_a_pool_page_and_returns_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let free = ssd.prp_pool_free();
        let id = ssd.identify_controller().await.unwrap();
        assert!(!id.sn.is_empty());
        assert_eq!(ssd.prp_pool_free(), free, "the pool page went back");
        let ns = ssd.identify_namespace(NSID).await.unwrap();
        assert!(ns.nsze > 0);
        let list = ssd.identify_ns_list(0).await.unwrap();
        assert_eq!(list[0], NSID);
        assert_eq!(ssd.prp_pool_free(), free);
        // an invalid CNS and an unknown namespace fail without leaking the page
        assert!(!ssd.admin(AdminCmd::identify(0xEE, 0, ssd.host_alloc(4096))).await.status.is_success());
        assert!(ssd.identify_namespace(0x7FFF_FFF0).await.is_err());
        assert_eq!(ssd.prp_pool_free(), free);
    });
}

/// NVM Command Set 1.2: Copy limits, granularity hints and NVMCAP in Identify Namespace (Figure 114); the read and large-deallocate
/// hints in the NVM specific Identify Namespace (Figure 118); VER in the NVM specific Identify Controller (Figure 120).
#[test]
fn nvm_identify_reports_copy_limits_granularity_hints_and_version() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = ssd.identify_csi(0x00, NSID, 0).await.unwrap();
        assert_eq!(b[24] & 0xB0, 0xB0, "NSFEAT: OPTPERF 11b, OPTRPERF");
        let nsze = le_u64(&b, 0);
        assert_eq!(u128::from_le_bytes(b[48..64].try_into().unwrap()), u128::from(nsze) * PAGE_SIZE as u128, "NVMCAP");
        assert_eq!((le_u16(&b, 64), le_u16(&b, 66), le_u16(&b, 68), le_u16(&b, 70)), (0, 0, 0, 0), "NPWG, NPWA, NPDG, NPDA: one block");
        assert_eq!(le_u16(&b, 72) as usize + 1, MAX_XFER_BLOCKS, "NOWS");
        if cfg!(feature = "copy") {
            assert_eq!(u64::from(le_u16(&b, 74)), nvme_rs::nvmcmd::COPY_MAX_BLOCKS, "MSSRL");
            assert_eq!(u64::from(le_u32(&b, 76)), nvme_rs::nvmcmd::COPY_MAX_BLOCKS, "MCL");
            assert_eq!(b[80] as usize + 1, nvme_rs::nvmcmd::COPY_MAX_RANGES, "MSRC");
        }
        let c = ssd.identify_csi(CNS_NVM_NAMESPACE, NSID, CSI_NVM).await.unwrap();
        assert_eq!((le_u32(&c, 268), le_u32(&c, 284)) , (PAGES_PER_BLOCK as u32, PAGES_PER_BLOCK as u32), "NPDGL, NPDAL: an erase block");
        assert_eq!(le_u32(&c, 280) as usize + 1, MAX_XFER_BLOCKS, "NORS");
        let ctl = ssd.identify_csi(CNS_NVM_CONTROLLER, 0, CSI_NVM).await.unwrap();
        assert_eq!(le_u32(&ctl, 20), NVM_SPEC_VERSION, "VER");
    });
}
