//! Zoned Namespace command set (CSI 02h) tests: wire formats, discovery, zone
//! state machine, resource limits (active / open, implicit close), Zone Append,
//! Report Zones, Read Only / Offline zones, persistence, timing, concurrency.
//!
//! Run:  cargo test --release --features sim --test zns_tests


use embassy_futures::join::join;
use nvme_rs::config::*;
use nvme_rs::nvme::*;
use nvme_rs::zns::*;
use nvme_rs::{AdminCmd, Op, Ssd, Status};

mod common;
use common::run;

fn blk(byte: u8, n: usize) -> Vec<u8> {
    vec![byte; n * PAGE_SIZE]
}

fn z(i: u64) -> u64 {
    i * ZNS_ZONE_SIZE
}

async fn state(ssd: &Ssd, zone: u64) -> ZoneState {
    ssd.zns_zone(z(zone)).await.unwrap().state
}

const E_BOUNDARY: NvmeStatus = NvmeStatus::ZONE_BOUNDARY_ERROR;

// ---- wire formats -----------------------------------------------------------------------------

#[test]
fn wire_formats() {
    let b = build_zns_identify_namespace();
    assert_eq!(b.len(), 4096);
    assert_eq!(&b[4..8], &(ZNS_MAX_ACTIVE as u32 - 1).to_le_bytes()); // MAR, 0's based
    assert_eq!(&b[8..12], &(ZNS_MAX_OPEN as u32 - 1).to_le_bytes()); // MOR
    assert_eq!(&b[2816..2824], &ZNS_ZONE_SIZE.to_le_bytes()); // LBAFE0.ZSZE
    assert_eq!(b[2824], 0); // ZDES
    let id = parse_zns_identify_namespace(&b);
    assert_eq!((id.zoc, id.ozcs, id.zsze, id.zdes), (0, 2, ZNS_ZONE_SIZE, 0));

    let c = build_zns_identify_controller();
    assert_eq!(c[0], ZNS_ZASL_LOG2);
    assert_eq!(&c[32..36], &0x0001_0200u32.to_le_bytes());
    assert_eq!(parse_zns_identify_controller(&c), (3, 0x0001_0200));

    let mut n = [0u8; 4096];
    write_zns_nvm_identify(NvmeVersion::V2_0, b"SSDEMU-NS5", 7, ZNS_ZONES as u32, &mut n);
    assert_eq!(&n[0..8], &NSZE_BLOCKS.to_le_bytes());
    assert_eq!(&n[8..16], &(ZNS_ZONES as u64 * ZNS_ZONE_CAP).to_le_bytes());
    assert_eq!(&n[16..24], &7u64.to_le_bytes());

    // zone descriptor: ZT, ZS<<4, ZA, ZAI, ZCAP @8, ZSLBA @16, WP @24
    let d = ZoneDesc { zt: 2, state: ZoneState::ExpOpen, za: 0, zai: 0, zcap: 56, zslba: 128, wp: 130 };
    let r = build_zone_report(1, &[d]);
    assert_eq!(r.len(), 128);
    assert_eq!(&r[0..8], &1u64.to_le_bytes());
    assert_eq!((r[64], r[65]), (2, 0x30));
    assert_eq!(&r[72..80], &56u64.to_le_bytes());
    assert_eq!(&r[80..88], &128u64.to_le_bytes());
    assert_eq!(&r[88..96], &130u64.to_le_bytes());
    assert_eq!(parse_zone_report(&r), (1, vec![d]));

    // zone state encodings
    for (s, c) in [
        (ZoneState::Empty, 1),
        (ZoneState::ImpOpen, 2),
        (ZoneState::ExpOpen, 3),
        (ZoneState::Closed, 4),
        (ZoneState::ReadOnly, 0xD),
        (ZoneState::Full, 0xE),
        (ZoneState::Offline, 0xF),
    ] {
        assert_eq!(s.code(), c);
        assert_eq!(ZoneState::from_code(c), Some(s));
    }
    assert_eq!(ZoneState::from_code(5), None);
    assert_eq!(zsend_cdw13(ZSA_RESET, true), 0x104);
}

// ---- discovery -------------------------------------------------------------------------------------

#[test]
fn discovery() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        assert_eq!(ssd.identify_io_ns_list(CSI_ZNS, 0).await.unwrap(), vec![5]);
        assert_eq!(ssd.identify_ns_descriptors(common::ZNS_NSID).await.unwrap()[1], (NIDT_CSI, vec![CSI_ZNS]));

        // Identify Namespace (NVM structure) of the zoned namespace
        let n = ssd.identify_namespace(common::ZNS_NSID).await.unwrap();
        assert_eq!(n.nsze, NSZE_BLOCKS);
        assert_eq!(n.ncap, ZNS_ZONES as u64 * ZNS_ZONE_CAP);
        assert_eq!(n.nuse, 0);
        ssd.zns_write(0, &blk(1, 3)).await.unwrap();
        assert_eq!(ssd.identify_namespace(common::ZNS_NSID).await.unwrap().nuse, 3);
        // command set specific structures
        let id = ssd.zns_identify_namespace().await.unwrap();
        assert_eq!((id.mar, id.mor, id.zsze), (5, 3, 64));
        assert_eq!(ssd.zns_identify_controller().await.unwrap(), (ZNS_ZASL_LOG2, 0x0001_0200));
        assert_eq!(
            ssd.identify_csi(CNS_NVM_NAMESPACE, common::ZNS_NSID, CSI_NVM).await.unwrap_err(),
            NvmeStatus::INVALID_FIELD
        );

        let (_, io) = ssd.commands_effects_csi(CSI_ZNS).await.unwrap();
        assert_eq!(io.iter().map(|e| e.0).collect::<Vec<_>>(), vec![0x00, 0x01, 0x02, 0x79, 0x7A, 0x7D]);
        let eff = |op: u8| io.iter().find(|e| e.0 == op).unwrap().1;
        assert_ne!(eff(IO_ZONE_APPEND) & CE_LBCC, 0);
        assert_eq!(eff(IO_ZONE_MGMT_RECV) & CE_LBCC, 0);
    });
}

#[test]
fn no_zones_before_nvme_2_0() {
    let ssd = common::with_kv_zns(Ssd::with_version(NvmeVersion::V1_4));
    run(&ssd, async {
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1]);
        assert_eq!(ssd.zns_write(0, &blk(1, 1)).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.zns_read(0, 1).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        // what the controller says to the zone commands themselves (the helpers stop before sending: there is no zoned namespace)
        assert_eq!(ssd.zns_open(0).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        for op in [nvme_rs::Op::ZoneAppend, nvme_rs::Op::ZoneSend, nvme_rs::Op::ZoneRecv] {
            let c = ssd.execute_cmd(1, op, common::ZNS_NSID, [0; 16], 0).await.unwrap();
            assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_OPCODE, "{op:?}");
        }
        assert_eq!(ssd.zns_format(common::ZNS_NSID).await, NvmeStatus::INVALID_NAMESPACE);
    });
    for v in [NvmeVersion::V2_0, NvmeVersion::V2_2, NvmeVersion::V2_4] {
        let ssd = common::with_kv_zns(Ssd::with_version(v));
        run(&ssd, async {
            assert_eq!(ssd.zns_append(0, &blk(9, 2)).await.unwrap(), 0, "{}", v.name());
            assert_eq!(ssd.zns_read(0, 2).await.unwrap(), blk(9, 2));
        });
    }
}

// ---- writes, reads, zone boundaries ---------------------------------------------------------------

#[test]
fn write_read_and_boundaries() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let d = ssd.zns_zone(0).await.unwrap();
        assert_eq!((d.zt, d.state, d.zcap, d.zslba, d.wp), (2, ZoneState::Empty, ZNS_ZONE_CAP, 0, 0));

        ssd.zns_write(0, &blk(1, 4)).await.unwrap();
        let d = ssd.zns_zone(0).await.unwrap();
        assert_eq!((d.state, d.wp), (ZoneState::ImpOpen, 4));
        assert_eq!(ssd.zns_read(0, 4).await.unwrap(), blk(1, 4));
        assert_eq!(ssd.zns_read(4, 2).await.unwrap(), blk(0, 2)); // never written: zeros
        // writes must be at the write pointer
        assert_eq!(ssd.zns_write(8, &blk(2, 1)).await.unwrap_err(), NvmeStatus::ZONE_INVALID_WRITE);
        assert_eq!(ssd.zns_write(0, &blk(2, 1)).await.unwrap_err(), NvmeStatus::ZONE_INVALID_WRITE);
        assert_eq!(ssd.zns_zone(0).await.unwrap().wp, 4); // unchanged
        ssd.zns_write(4, &blk(3, 2)).await.unwrap();
        assert_eq!(ssd.zns_read(0, 6).await.unwrap()[4 * PAGE_SIZE..], blk(3, 2)[..]);

        // up to the zone capacity, which is smaller than the zone size
        ssd.zns_write(6, &blk(4, 16)).await.unwrap();
        ssd.zns_write(22, &blk(5, 16)).await.unwrap();
        ssd.zns_write(38, &blk(6, 12)).await.unwrap(); // wp 50
        assert_eq!(ssd.zns_write(50, &blk(7, 8)).await.unwrap_err(), E_BOUNDARY); // 58 > capacity 56
        assert_eq!(ssd.zns_zone(0).await.unwrap().wp, 50);
        ssd.zns_write(50, &blk(7, 6)).await.unwrap();
        let d = ssd.zns_zone(0).await.unwrap();
        assert_eq!(d.state, ZoneState::Full);
        assert_eq!(d.wp, u64::MAX); // no valid write pointer in a Full zone
        assert_eq!(ssd.zns_write(56, &blk(8, 1)).await.unwrap_err(), NvmeStatus::ZONE_IS_FULL);
        assert_eq!(ssd.zns_write(0, &blk(8, 1)).await.unwrap_err(), NvmeStatus::ZONE_IS_FULL);
        assert_eq!(ssd.zns_read(56, 8).await.unwrap(), blk(0, 8)); // capacity..size reads zeros
        assert_eq!(ssd.zns_read(50, 6).await.unwrap(), blk(7, 6));

        // boundaries
        assert_eq!(ssd.zns_read(60, 8).await.unwrap_err(), E_BOUNDARY); // crosses into zone 1
        assert_eq!(ssd.zns_write(127, &blk(1, 2)).await.unwrap_err(), E_BOUNDARY); // zone 1 -> 2
        assert_eq!(ssd.zns_write(NSZE_BLOCKS, &blk(1, 1)).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE);
        assert_eq!(ssd.zns_read(NSZE_BLOCKS - 1, 2).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE);
        // an SLBA so large that SLBA + NLB passes 2^64 is out of range too (the check does not wrap)
        assert_eq!(ssd.zns_read(u64::MAX, 2).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE);
        assert_eq!(ssd.zns_write(u64::MAX, &blk(1, 1)).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE);
        assert_eq!(ssd.zns_read(0, 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        // a different zone is unaffected, the NVM namespace too
        ssd.zns_write(z(1), &blk(9, 1)).await.unwrap();
        assert_eq!(state(&ssd, 1).await, ZoneState::ImpOpen);
        assert!(ssd.zns_flush().await.is_ok());
    });
}

#[test]
fn zone_state_transitions() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let z3 = z(3);
        ssd.zns_open(z3).await.unwrap();
        assert_eq!(state(&ssd, 3).await, ZoneState::ExpOpen);
        ssd.zns_open(z3).await.unwrap(); // already open
        ssd.zns_close(z3).await.unwrap();
        assert_eq!(state(&ssd, 3).await, ZoneState::Closed);
        ssd.zns_close(z3).await.unwrap(); // already closed
        ssd.zns_open(z3).await.unwrap();
        ssd.zns_write(z3, &blk(1, 2)).await.unwrap(); // explicitly opened zones stay so
        let d = ssd.zns_zone(z3).await.unwrap();
        assert_eq!((d.state, d.wp), (ZoneState::ExpOpen, z3 + 2));
        ssd.zns_close(z3).await.unwrap();
        ssd.zns_write(z3 + 2, &blk(2, 1)).await.unwrap(); // a write opens a closed zone implicitly
        assert_eq!(state(&ssd, 3).await, ZoneState::ImpOpen);
        ssd.zns_open(z3).await.unwrap(); // implicit -> explicit
        assert_eq!(state(&ssd, 3).await, ZoneState::ExpOpen);

        ssd.zns_finish(z3).await.unwrap();
        assert_eq!(state(&ssd, 3).await, ZoneState::Full);
        ssd.zns_finish(z3).await.unwrap(); // already full
        assert_eq!(ssd.zns_read(z3, 3).await.unwrap()[2 * PAGE_SIZE..], blk(2, 1)[..]);
        assert_eq!(ssd.zns_read(z3 + 3, 2).await.unwrap(), blk(0, 2)); // finished: unwritten part reads zeros
        assert_eq!(ssd.zns_open(z3).await.unwrap_err(), NvmeStatus::INVALID_ZONE_STATE_TRANSITION);
        assert_eq!(ssd.zns_close(z3).await.unwrap_err(), NvmeStatus::INVALID_ZONE_STATE_TRANSITION);

        ssd.zns_reset(z3).await.unwrap();
        let d = ssd.zns_zone(z3).await.unwrap();
        assert_eq!((d.state, d.wp), (ZoneState::Empty, z3));
        assert_eq!(ssd.zns_read(z3, 3).await.unwrap(), blk(0, 3)); // data erased
        ssd.zns_reset(z3).await.unwrap(); // already empty
        assert_eq!(ssd.zns_close(z3).await.unwrap_err(), NvmeStatus::INVALID_ZONE_STATE_TRANSITION);
        ssd.zns_finish(z3).await.unwrap(); // Empty -> Full
        assert_eq!(state(&ssd, 3).await, ZoneState::Full);
        ssd.zns_reset(z3).await.unwrap();
        ssd.zns_write(z3, &blk(7, 1)).await.unwrap(); // and it can be written again
        assert_eq!(ssd.zns_read(z3, 1).await.unwrap(), blk(7, 1));

        // Offline Zone only applies to Read Only zones
        assert_eq!(ssd.zns_offline(z3).await.unwrap_err(), NvmeStatus::INVALID_ZONE_STATE_TRANSITION);
    });
}

#[test]
fn zone_management_send_validation() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert_eq!(ssd.zns_open(1).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // not a zone start
        assert_eq!(ssd.zns_open(z(1) + 63).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.zns_open(NSZE_BLOCKS).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE);
        for zsa in [0u8, 6, 0x0F, ZSA_SET_ZDE, 0x20] {
            assert_eq!(ssd.zns_send(0, zsa).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "ZSA {zsa:#x}");
        }
        // ZRWA allocate bit only with Open of one zone; Flush ZRWA needs a ZRWA; reserved bits
        assert_eq!(ssd.zns_send_raw(0, ZSA_CLOSE as u32 | ZSA_ZRWAA).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.zns_send_raw(0, zsend_cdw13(ZSA_OPEN, true) | ZSA_ZRWAA).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.zns_send(ZNS_ZRWAFG, ZSA_FLUSH_ZRWA).await.unwrap_err(), NvmeStatus::INVALID_ZONE_STATE_TRANSITION);
        assert_eq!(ssd.zns_send_raw(0, ZSA_OPEN as u32 | (1 << 24)).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        // Data Lifetime (bits 23:16) is accepted
        ssd.zns_send_raw(0, ZSA_OPEN as u32 | (5 << 16)).await.unwrap();
        // Select All ignores SLBA, even an invalid one
        ssd.zns_send_raw(123_456, zsend_cdw13(ZSA_CLOSE, true)).await.unwrap();
        assert_eq!(state(&ssd, 0).await, ZoneState::Closed);
        // Extended Report Zones needs descriptor extensions, which there are none of
        assert_eq!(ssd.zns_report_raw(0, 1, 256).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
    });
}

// ---- resources ---------------------------------------------------------------------------------------

#[test]
fn open_and_active_limits_explicit() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        for i in 0..ZNS_MAX_OPEN as u64 {
            ssd.zns_open(z(i)).await.unwrap();
        }
        // all open resources are held by explicitly open zones: nothing to close implicitly
        assert_eq!(ssd.zns_open(z(4)).await.unwrap_err(), NvmeStatus::TOO_MANY_OPEN_ZONES);
        assert_eq!(ssd.zns_write(z(4), &blk(1, 1)).await.unwrap_err(), NvmeStatus::TOO_MANY_OPEN_ZONES);
        assert_eq!(state(&ssd, 4).await, ZoneState::Empty); // nothing happened
        // closing frees an open resource but the zone stays active
        ssd.zns_close(z(0)).await.unwrap();
        ssd.zns_close(z(1)).await.unwrap();
        ssd.zns_open(z(4)).await.unwrap();
        ssd.zns_open(z(5)).await.unwrap(); // active: 0..=5 = 6 = MAX_ACTIVE
        assert_eq!(ssd.zns_open(z(6)).await.unwrap_err(), NvmeStatus::TOO_MANY_ACTIVE_ZONES);
        assert_eq!(ssd.zns_write(z(6), &blk(1, 1)).await.unwrap_err(), NvmeStatus::TOO_MANY_ACTIVE_ZONES);
        // a closed zone is already active, but it needs an open resource
        assert_eq!(ssd.zns_open(z(0)).await.unwrap_err(), NvmeStatus::TOO_MANY_OPEN_ZONES);
        // finishing a zone releases both
        ssd.zns_finish(z(2)).await.unwrap();
        ssd.zns_open(z(0)).await.unwrap();
        ssd.zns_open(z(6)).await.unwrap_err(); // 6 active again: 0,1,3,4,5 + ... only one slot left
        ssd.zns_reset(z(3)).await.unwrap(); // reset releases too
        ssd.zns_close(z(4)).await.unwrap();
        ssd.zns_open(z(6)).await.unwrap();
    });
}

#[test]
fn implicitly_open_zones_are_closed_to_make_room() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        for i in 0..ZNS_MAX_OPEN as u64 {
            ssd.zns_write(z(i), &blk(i as u8 + 1, 1)).await.unwrap();
        }
        for i in 0..ZNS_MAX_OPEN as u64 {
            assert_eq!(state(&ssd, i).await, ZoneState::ImpOpen);
        }
        // the fifth zone: the controller closes an implicitly open one
        ssd.zns_write(z(4), &blk(5, 1)).await.unwrap();
        assert_eq!(state(&ssd, 4).await, ZoneState::ImpOpen);
        assert_eq!(state(&ssd, 0).await, ZoneState::Closed);
        // writing to the closed zone continues at its write pointer
        ssd.zns_write(z(0) + 1, &blk(9, 1)).await.unwrap();
        assert_eq!(state(&ssd, 0).await, ZoneState::ImpOpen);
        assert_eq!(state(&ssd, 1).await, ZoneState::Closed);
        assert_eq!(ssd.zns_read(z(0), 2).await.unwrap(), [blk(1, 1), blk(9, 1)].concat());
        // active resources are not recycled: 5 zones active so far, a sixth is fine, a seventh is not
        ssd.zns_write(z(5), &blk(6, 1)).await.unwrap();
        assert_eq!(ssd.zns_write(z(6), &blk(7, 1)).await.unwrap_err(), NvmeStatus::TOO_MANY_ACTIVE_ZONES);
        let (n, v) = ssd.zns_report(0, ZRAS_ALL, false).await.unwrap();
        assert_eq!(n, ZNS_ZONES as u64);
        let active = v.iter().filter(|d| matches!(d.state, ZoneState::ImpOpen | ZoneState::ExpOpen | ZoneState::Closed)).count();
        let open = v.iter().filter(|d| matches!(d.state, ZoneState::ImpOpen | ZoneState::ExpOpen)).count();
        assert_eq!((active, open), (ZNS_MAX_ACTIVE, ZNS_MAX_OPEN));
    });
}

#[test]
fn select_all() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.zns_open(z(0)).await.unwrap();
        ssd.zns_open(z(1)).await.unwrap();
        ssd.zns_write(z(2), &blk(2, 1)).await.unwrap(); // implicitly open
        ssd.zns_send_all(ZSA_CLOSE).await.unwrap();
        for i in 0..3 {
            assert_eq!(state(&ssd, i).await, ZoneState::Closed);
        }
        assert_eq!(state(&ssd, 5).await, ZoneState::Empty); // not eligible: untouched
        ssd.zns_send_all(ZSA_OPEN).await.unwrap(); // closed zones only
        for i in 0..3 {
            assert_eq!(state(&ssd, i).await, ZoneState::ExpOpen);
        }
        assert_eq!(state(&ssd, 5).await, ZoneState::Empty);
        ssd.zns_send_all(ZSA_FINISH).await.unwrap(); // open and closed zones, not empty ones
        for i in 0..3 {
            assert_eq!(state(&ssd, i).await, ZoneState::Full);
        }
        assert_eq!(state(&ssd, 5).await, ZoneState::Empty);
        ssd.zns_send_all(ZSA_RESET).await.unwrap();
        let (_, v) = ssd.zns_report(0, ZRAS_ALL, false).await.unwrap();
        assert!(v.iter().all(|d| d.state == ZoneState::Empty));
        assert_eq!(ssd.zns_read(z(2), 1).await.unwrap(), blk(0, 1));
        // Offline Zone All only takes Read Only zones
        ssd.zns_send_all(ZSA_OFFLINE).await.unwrap();
        assert_eq!(state(&ssd, 7).await, ZoneState::Empty);
        ssd.zns_inject_read_only(7).await;
        ssd.zns_send_all(ZSA_OFFLINE).await.unwrap();
        assert_eq!(state(&ssd, 7).await, ZoneState::Offline);
    });
}

// ---- Zone Append ---------------------------------------------------------------------------------------

#[test]
fn zone_append() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let z4 = z(4);
        assert_eq!(ssd.zns_append(z4, &blk(1, 2)).await.unwrap(), z4);
        assert_eq!(ssd.zns_append(z4, &blk(2, 3)).await.unwrap(), z4 + 2);
        assert_eq!(ssd.zns_zone(z4).await.unwrap().wp, z4 + 5);
        assert_eq!(state(&ssd, 4).await, ZoneState::ImpOpen);
        assert_eq!(ssd.zns_read(z4, 5).await.unwrap(), [blk(1, 2), blk(2, 3)].concat());
        // a normal write at the write pointer interleaves with appends
        ssd.zns_write(z4 + 5, &blk(3, 1)).await.unwrap();
        assert_eq!(ssd.zns_append(z4, &blk(4, 1)).await.unwrap(), z4 + 6);

        // ZSLBA must be the zone's first LBA; size limit ZASL; range
        assert_eq!(ssd.zns_append(z4 + 1, &blk(1, 1)).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.zns_append(z4, &blk(1, 9)).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // > ZASL (8)
        assert_eq!(ssd.zns_append(NSZE_BLOCKS, &blk(1, 1)).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE);
        assert_eq!(ssd.zns_zone(z4).await.unwrap().wp, z4 + 7); // nothing changed

        // fill a zone with maximum size appends: 7 x 8 blocks = capacity
        let z5 = z(5);
        for k in 0..7u64 {
            assert_eq!(ssd.zns_append(z5, &blk(k as u8, 8)).await.unwrap(), z5 + 8 * k);
        }
        assert_eq!(state(&ssd, 5).await, ZoneState::Full);
        assert_eq!(ssd.zns_append(z5, &blk(1, 1)).await.unwrap_err(), NvmeStatus::ZONE_IS_FULL);
        // an append that does not fit is a boundary error and writes nothing
        let z6 = z(6);
        for _ in 0..6 {
            ssd.zns_append(z6, &blk(1, 8)).await.unwrap();
        }
        ssd.zns_append(z6, &blk(2, 4)).await.unwrap(); // wp 52
        assert_eq!(ssd.zns_append(z6, &blk(3, 8)).await.unwrap_err(), E_BOUNDARY);
        assert_eq!(ssd.zns_zone(z6).await.unwrap().wp, z6 + 52);
        assert_eq!(ssd.zns_append(z6, &blk(3, 4)).await.unwrap(), z6 + 52);
        assert_eq!(state(&ssd, 6).await, ZoneState::Full);
    });
}

#[test]
fn concurrent_appends_get_distinct_addresses_and_writes_are_ordered_by_the_pointer() {
    let ssd = common::with_kv_zns(Ssd::new());
    let bufs: Vec<u64> = (0..4).map(|_| ssd.host_alloc(4 * PAGE_SIZE)).collect();
    run(&ssd, async {
        let z7 = z(7);
        let mut cmds = Vec::new();
        for (i, &b) in bufs.iter().enumerate() {
            ssd.host_copy_in(b, &blk(0xA0 + i as u8, 2));
            let mut cdw = [0u32; 16];
            cdw[10] = z7 as u32;
            cdw[12] = 1; // 2 blocks
            cmds.push(ssd.zns_command(Op::ZoneAppend, 0, 0, cdw, b));
        }
        let mut it = cmds.into_iter();
        let (a, b) = (it.next().unwrap(), it.next().unwrap());
        let (c, d) = (it.next().unwrap(), it.next().unwrap());
        let ((r0, r1), (r2, r3)) = join(join(a, b), join(c, d)).await;
        let mut albas: Vec<u64> = [r0, r1, r2, r3]
            .iter()
            .map(|r| {
                let r = r.as_ref().unwrap();
                assert_eq!(r.status, Status::Success);
                r.result
            })
            .collect();
        let each = albas.clone();
        albas.sort();
        assert_eq!(albas, vec![z7, z7 + 2, z7 + 4, z7 + 6]); // contiguous, no overlap
        for (i, alba) in each.iter().enumerate() {
            assert_eq!(ssd.zns_read(*alba, 2).await.unwrap(), blk(0xA0 + i as u8, 2), "append {i}");
        }
        assert_eq!(ssd.zns_zone(z7).await.unwrap().wp, z7 + 8);

        // two ordinary writes at the same write pointer: exactly one can succeed
        let wp = z7 + 8;
        ssd.host_copy_in(bufs[0], &blk(1, 1));
        ssd.host_copy_in(bufs[1], &blk(2, 1));
        let (x, y) = join(
            ssd.zns_command(Op::Write, wp, 1, [0; 16], bufs[0]),
            ssd.zns_command(Op::Write, wp, 1, [0; 16], bufs[1]),
        )
        .await;
        let mut codes = vec![x.unwrap().status.to_nvme(), y.unwrap().status.to_nvme()];
        codes.sort_by_key(|c| c.sc);
        assert_eq!(codes, vec![NvmeStatus::SUCCESS, NvmeStatus::ZONE_INVALID_WRITE]);
        assert_eq!(ssd.zns_zone(z7).await.unwrap().wp, wp + 1);
    });
}

// ---- Report Zones ----------------------------------------------------------------------------------------

#[test]
fn report_zones() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.zns_write(z(0), &blk(1, 3)).await.unwrap(); // ImpOpen
        ssd.zns_open(z(1)).await.unwrap(); // ExpOpen
        ssd.zns_open(z(2)).await.unwrap();
        ssd.zns_close(z(2)).await.unwrap(); // Closed
        ssd.zns_finish(z(3)).await.unwrap(); // Full
        ssd.zns_inject_read_only(4).await;
        ssd.zns_inject_offline(5).await;

        let (nz, all) = ssd.zns_report(0, ZRAS_ALL, false).await.unwrap();
        assert_eq!((nz as usize, all.len()), (ZNS_ZONES, ZNS_ZONES));
        for (i, d) in all.iter().enumerate() {
            assert_eq!((d.zt, d.zcap, d.zslba), (2, ZNS_ZONE_CAP, z(i as u64)));
        }
        assert_eq!(all[0].wp, 3);
        assert_eq!(all[1].wp, z(1)); // ExpOpen with nothing written
        assert_eq!(all[3].wp, u64::MAX); // Full: invalid
        assert_eq!(all[5].wp, u64::MAX); // Offline: invalid
        assert_eq!(all[4].wp, z(4)); // Read Only keeps a valid write pointer
        for (zras, want, first) in [
            (ZRAS_EMPTY, 10, 6u64),
            (ZRAS_IMP_OPEN, 1, 0),
            (ZRAS_EXP_OPEN, 1, 1),
            (ZRAS_CLOSED, 1, 2),
            (ZRAS_FULL, 1, 3),
            (ZRAS_READ_ONLY, 1, 4),
            (ZRAS_OFFLINE, 1, 5),
            (ZRAS_ATTRIBUTES, 0, 0),
        ] {
            let (nz, v) = ssd.zns_report(0, zras, false).await.unwrap();
            assert_eq!((nz, v.len()), (want, want as usize), "filter {zras}");
            if want > 0 {
                assert_eq!(v[0].zslba, z(first), "filter {zras}");
            }
        }
        for bad in [8u8, 10, 0xFF] {
            assert_eq!(ssd.zns_report(0, bad, false).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "ZRAS {bad}");
        }

        // starting inside a zone reports from that zone on
        let (nz, v) = ssd.zns_report(z(2) + 17, ZRAS_ALL, false).await.unwrap();
        assert_eq!((nz as usize, v[0].zslba), (ZNS_ZONES - 2, z(2)));
        assert_eq!(ssd.zns_report(NSZE_BLOCKS, ZRAS_ALL, false).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE);

        // a buffer for three descriptors: NZ counts all matches unless Partial Report is set
        let small = 64 + 3 * 64;
        let (nz, v) = ssd.zns_report_raw(0, 0, small).await.unwrap();
        assert_eq!((nz as usize, v.len()), (ZNS_ZONES, 3));
        let (nz, v) = ssd.zns_report_raw(0, 1 << 16, small).await.unwrap();
        assert_eq!((nz, v.len()), (3, 3));
        // only a header, then less than a header
        let (nz, v) = ssd.zns_report_raw(0, 0, 64).await.unwrap();
        assert_eq!((nz as usize, v.len()), (ZNS_ZONES, 0));
        let (nz, v) = ssd.zns_report_raw(0, 0, 32).await.unwrap();
        assert_eq!((nz as usize, v.len()), (ZNS_ZONES, 0));
    });
}

// ---- Read Only and Offline zones ----------------------------------------------------------------------------

#[test]
fn read_only_and_offline_zones() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.zns_write(z(0), &blk(5, 4)).await.unwrap();
        ssd.zns_write(z(1), &blk(6, 2)).await.unwrap();
        ssd.zns_open(z(1)).await.unwrap(); // explicit: cannot be closed implicitly
        ssd.zns_inject_read_only(0).await;
        assert_eq!(state(&ssd, 0).await, ZoneState::ReadOnly);
        assert_eq!(ssd.zns_read(z(0), 4).await.unwrap(), blk(5, 4)); // still readable
        assert_eq!(ssd.zns_write(z(0) + 4, &blk(1, 1)).await.unwrap_err(), NvmeStatus::ZONE_IS_READ_ONLY);
        assert_eq!(ssd.zns_append(z(0), &blk(1, 1)).await.unwrap_err(), NvmeStatus::ZONE_IS_READ_ONLY);
        for zsa in [ZSA_OPEN, ZSA_CLOSE, ZSA_FINISH, ZSA_RESET] {
            assert_eq!(ssd.zns_send(z(0), zsa).await.unwrap_err(), NvmeStatus::ZONE_IS_READ_ONLY, "ZSA {zsa}");
        }
        // it released its resources: four other zones can be opened although zone 1 is open too
        ssd.zns_open(z(2)).await.unwrap();
        ssd.zns_open(z(3)).await.unwrap();
        ssd.zns_open(z(4)).await.unwrap();
        assert_eq!(ssd.zns_open(z(5)).await.unwrap_err(), NvmeStatus::TOO_MANY_OPEN_ZONES);

        // Read Only -> Offline by command; nothing leaves Offline
        ssd.zns_offline(z(0)).await.unwrap();
        assert_eq!(state(&ssd, 0).await, ZoneState::Offline);
        ssd.zns_offline(z(0)).await.unwrap(); // already offline
        assert_eq!(ssd.zns_read(z(0), 1).await.unwrap_err(), NvmeStatus::ZONE_IS_OFFLINE);
        assert_eq!(ssd.zns_write(z(0) + 4, &blk(1, 1)).await.unwrap_err(), NvmeStatus::ZONE_IS_OFFLINE);
        assert_eq!(ssd.zns_append(z(0), &blk(1, 1)).await.unwrap_err(), NvmeStatus::ZONE_IS_OFFLINE);
        for zsa in [ZSA_OPEN, ZSA_CLOSE, ZSA_FINISH, ZSA_RESET] {
            assert_eq!(ssd.zns_send(z(0), zsa).await.unwrap_err(), NvmeStatus::ZONE_IS_OFFLINE, "ZSA {zsa}");
        }
        // Select All skips them without error
        ssd.zns_send_all(ZSA_RESET).await.unwrap();
        assert_eq!(state(&ssd, 0).await, ZoneState::Offline);
        assert_eq!(state(&ssd, 1).await, ZoneState::Empty);
        // an open zone that goes Offline gives its resources back
        ssd.zns_open(z(1)).await.unwrap();
        ssd.zns_inject_offline(1).await;
        ssd.zns_open(z(2)).await.unwrap();
    });
}

// ---- persistence ---------------------------------------------------------------------------------------------------

#[test]
fn power_cycle_keeps_zones_and_closes_open_ones() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.zns_write(z(0), &blk(1, 5)).await.unwrap(); // ImpOpen, data
        ssd.zns_open(z(1)).await.unwrap(); // ExpOpen, nothing written
        ssd.zns_open(z(2)).await.unwrap();
        ssd.zns_write(z(2), &blk(3, 2)).await.unwrap(); // ExpOpen, data
        ssd.zns_open(z(3)).await.unwrap();
        ssd.zns_close(z(3)).await.unwrap(); // Closed, nothing written
        ssd.zns_write(z(4), &blk(4, 1)).await.unwrap();
        ssd.zns_close(z(4)).await.unwrap(); // Closed, data
        ssd.zns_write(z(5), &blk(5, 2)).await.unwrap();
        ssd.zns_finish(z(5)).await.unwrap(); // Full
        ssd.zns_inject_read_only(6).await;
        ssd.zns_inject_offline(7).await;
        ssd.quiesce().await;
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let want = [
            ZoneState::Closed, // had data
            ZoneState::Empty,  // write pointer at the start
            ZoneState::Closed,
            ZoneState::Empty,
            ZoneState::Closed,
            ZoneState::Full,
            ZoneState::ReadOnly,
            ZoneState::Offline,
            ZoneState::Empty,
        ];
        for (i, w) in want.iter().enumerate() {
            assert_eq!(state(&ssd, i as u64).await, *w, "zone {i}");
        }
        assert_eq!(ssd.zns_read(z(0), 5).await.unwrap(), blk(1, 5));
        assert_eq!(ssd.zns_read(z(2), 2).await.unwrap(), blk(3, 2));
        assert_eq!(ssd.zns_zone(z(2)).await.unwrap().wp, z(2) + 2);
        ssd.zns_write(z(2) + 2, &blk(9, 1)).await.unwrap(); // continues where it was
        assert_eq!(ssd.zns_read(z(5), 2).await.unwrap(), blk(5, 2));
        // all resources are free: four zones open at once
        for i in [1u64, 8, 9, 0] {
            ssd.zns_open(z(i)).await.unwrap();
        }
    });
}

#[test]
fn format_and_sanitize_reset_zones() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(PAGE_SIZE);
    run(&ssd, async {
        ssd.host_fill(hb, PAGE_SIZE, 0x77);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        ssd.zns_write(z(0), &blk(1, 3)).await.unwrap();
        ssd.zns_finish(z(1)).await.unwrap();
        ssd.zns_inject_offline(9).await;

        // Format of the NVM namespace leaves zones alone ...
        assert_eq!(ssd.format_nvm(1).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.zns_read(z(0), 3).await.unwrap(), blk(1, 3));
        // ... Format of the zoned namespace resets them (Offline stays) and leaves the NVM data
        ssd.host_fill(hb, PAGE_SIZE, 0x66);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        assert_eq!(ssd.zns_format(common::ZNS_NSID).await, NvmeStatus::SUCCESS);
        assert_eq!(state(&ssd, 0).await, ZoneState::Empty);
        assert_eq!(state(&ssd, 1).await, ZoneState::Empty);
        assert_eq!(state(&ssd, 9).await, ZoneState::Offline);
        assert_eq!(ssd.zns_read(z(0), 3).await.unwrap(), blk(0, 3));
        ssd.host_fill(hb, PAGE_SIZE, 0);
        assert_eq!(ssd.read(0, 1, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, PAGE_SIZE).iter().all(|&b| b == 0x66));
        assert_eq!(ssd.identify_namespace(common::ZNS_NSID).await.unwrap().nuse, 0);

        // FFFFFFFFh formats everything
        ssd.zns_write(z(0), &blk(1, 1)).await.unwrap();
        assert_eq!(ssd.zns_format(NSID_ALL).await, NvmeStatus::SUCCESS);
        assert_eq!(state(&ssd, 0).await, ZoneState::Empty);

        // Sanitize: zoned commands bounce while it runs, zones are Empty afterwards
        ssd.zns_write(z(0), &blk(2, 2)).await.unwrap();
        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.zns_write(z(0) + 2, &blk(3, 1)).await.unwrap_err(), NvmeStatus::SANITIZE_IN_PROGRESS);
        assert_eq!(ssd.zns_open(z(1)).await.unwrap_err(), NvmeStatus::SANITIZE_IN_PROGRESS);
        assert_eq!(ssd.zns_report(0, 0, false).await.unwrap_err(), NvmeStatus::SANITIZE_IN_PROGRESS);
        while ssd.sanitize_log().await.unwrap().status() == SSTAT_IN_PROGRESS {
            embassy_time::Timer::after_millis(5).await;
        }
        assert_eq!(state(&ssd, 0).await, ZoneState::Empty);
        assert_eq!(ssd.zns_read(z(0), 2).await.unwrap(), blk(0, 2));
        ssd.zns_write(z(0), &blk(4, 1)).await.unwrap();
    });
}

// ---- interplay with the NVM namespace ---------------------------------------------------------------------------

#[test]
fn other_namespaces_and_commands() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(4 * PAGE_SIZE);
    run(&ssd, async {
        // NVM commands for a namespace that is neither the NVM nor the zoned one
        for nsid in [NSID_COMPUTE, NSID_SLM, common::KV_NSID, 9] {
            let r = ssd.execute_cmd(1, Op::Write, nsid, [0; 16], hb).await.unwrap();
            assert_eq!(r.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE, "NSID {nsid}");
        }
        // zone commands only exist on NSID 5
        for op in [Op::ZoneAppend, Op::ZoneSend, Op::ZoneRecv] {
            let r = ssd.execute_cmd(1, op, NSID, [0; 16], hb).await.unwrap();
            assert_eq!(r.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE, "{op:?}");
        }
        // Dataset Management (Trim) is not part of this zoned namespace
        let r = ssd.zns_command(Op::Trim, 0, 1, [0; 16], 0).await.unwrap();
        assert_eq!(r.status.to_nvme(), NvmeStatus::INVALID_OPCODE);
        // Flush to FFFFFFFFh is allowed
        let r = ssd.execute_cmd(1, Op::Flush, NSID_ALL, [0; 16], 0).await.unwrap();
        assert_eq!(r.status, Status::Success);
        // failures are logged with the zoned namespace
        assert_eq!(ssd.zns_write(5, &blk(1, 1)).await.unwrap_err(), NvmeStatus::ZONE_INVALID_WRITE);
        let log = ssd.error_log(true).await.unwrap();
        assert!(log.iter().any(|e| e.nsid == common::ZNS_NSID && e.status_field == NvmeStatus::ZONE_INVALID_WRITE.field()));
    });
}

#[test]
fn zones_alongside_normal_io() {
    let ssd = common::with_kv_zns(Ssd::new());
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        let io = async {
            for i in 0..20u64 {
                ssd.host_fill(hb, 8 * PAGE_SIZE, i as u8 + 1);
                assert_eq!(ssd.write(i * 8, 8, hb).await, Status::Success);
            }
            assert_eq!(ssd.flush().await, Status::Success);
        };
        let zones = async {
            for k in 0..14u64 {
                ssd.zns_append(z(k / 7), &blk(k as u8 + 1, 8)).await.unwrap();
            }
        };
        join(io, zones).await;
        assert_eq!(ssd.zns_read(z(1) + 8, 8).await.unwrap(), blk(9, 8));
        ssd.host_fill(hb, 8 * PAGE_SIZE, 0);
        assert_eq!(ssd.read(8 * 19, 8, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, 8 * PAGE_SIZE).iter().all(|&b| b == 20));
        // ZNS reads, writes and appends count in the SMART log like NVM ones: 20 + 14 writes
        assert_eq!(ssd.smart_log(true).await.unwrap().host_write_cmds, 34);
    });
}

// ---- zone random write area (ZRWA; wire encodings assumed, see docs/ZNS.md) ------------------------

#[test]
fn zrwa_identify_and_descriptor_attribute() {
    let id = parse_zns_identify_namespace(&build_zns_identify_namespace());
    assert_eq!((id.numzrwa, id.zrwas, id.zrwafg), (ZNS_MAX_ZRWA as u32, ZNS_ZRWAS as u32, ZNS_ZRWAFG as u32));
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert_eq!(ssd.zns_zone(z(1)).await.unwrap().za & ZA_ZRWAV, 0);
        ssd.zns_open_zrwa(z(1)).await.unwrap();
        let d = ssd.zns_zone(z(1)).await.unwrap();
        assert_eq!((d.state, d.za & ZA_ZRWAV), (ZoneState::ExpOpen, ZA_ZRWAV));
        ssd.zns_close(z(1)).await.unwrap();
        assert_eq!(ssd.zns_zone(z(1)).await.unwrap().za & ZA_ZRWAV, 0);
    });
}

#[test]
fn zrwa_accepts_random_writes_and_overwrites_inside_the_window() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.zns_open_zrwa(z(2)).await.unwrap();
        ssd.zns_write(z(2) + 3, &blk(7, 1)).await.unwrap(); // not at the write pointer
        ssd.zns_write(z(2) + 1, &blk(5, 2)).await.unwrap();
        ssd.zns_write(z(2) + 3, &blk(9, 1)).await.unwrap(); // overwrite
        assert_eq!(ssd.zns_zone(z(2)).await.unwrap().wp, z(2)); // nothing moved the write pointer
        let r = ssd.zns_read(z(2), 5).await.unwrap();
        let first = |i: usize| r[i * PAGE_SIZE];
        assert_eq!([first(0), first(1), first(2), first(3), first(4)], [0, 5, 5, 9, 0]);
        // below the write pointer / beyond the window + flush region
        assert_eq!(ssd.zns_write(z(2) + ZNS_ZRWAS + ZNS_ZRWAFG, &blk(1, 1)).await.unwrap_err(), NvmeStatus::ZONE_INVALID_WRITE);
        // Zone Append is not allowed
        assert_eq!(ssd.zns_append(z(2), &blk(1, 1)).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn zrwa_explicit_flush_commits_to_the_flash() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.zns_open_zrwa(z(0)).await.unwrap();
        ssd.zns_write(z(0), &blk(3, 6)).await.unwrap();
        assert_eq!(ssd.zns_flush_zrwa(z(0) + 1).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // not a multiple of the granularity
        assert_eq!(ssd.zns_flush_zrwa(z(0) + ZNS_ZRWAS + ZNS_ZRWAFG).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // past the window
        ssd.zns_flush_zrwa(z(0) + ZNS_ZRWAFG).await.unwrap();
        assert_eq!(ssd.zns_zone(z(0)).await.unwrap().wp, z(0) + ZNS_ZRWAFG);
        assert_eq!(ssd.zns_write(z(0), &blk(1, 1)).await.unwrap_err(), NvmeStatus::ZONE_INVALID_WRITE); // behind the write pointer now
        let r = ssd.zns_read(z(0), 6).await.unwrap(); // 4 blocks from the flash, 2 from the window
        assert!(r[..6 * PAGE_SIZE].chunks(PAGE_SIZE).all(|b| b.iter().all(|&x| x == 3)));
        assert_eq!(ssd.zns_flush_zrwa(z(0)).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // not beyond the write pointer
    });
}

#[test]
fn zrwa_implicit_flush_when_a_write_goes_past_the_window() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.zns_open_zrwa(z(0)).await.unwrap();
        ssd.zns_write(z(0), &blk(1, ZNS_ZRWAS as usize)).await.unwrap(); // fills the window exactly
        assert_eq!(ssd.zns_zone(z(0)).await.unwrap().wp, z(0));
        // one block past the window: the oldest granule goes to the flash
        ssd.zns_write(z(0) + ZNS_ZRWAS, &blk(2, 1)).await.unwrap();
        assert_eq!(ssd.zns_zone(z(0)).await.unwrap().wp, z(0) + ZNS_ZRWAFG);
        let r = ssd.zns_read(z(0) + ZNS_ZRWAS - 1, 2).await.unwrap();
        assert_eq!((r[0], r[PAGE_SIZE]), (1, 2));
    });
}

#[test]
fn zrwa_resources_are_limited_and_close_commits_what_was_written() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        for i in 0..ZNS_MAX_ZRWA as u64 {
            ssd.zns_open_zrwa(z(i)).await.unwrap();
        }
        assert!(ssd.zns_open_zrwa(z(ZNS_MAX_ZRWA as u64)).await.is_err());
        ssd.zns_write(z(0) + 5, &blk(4, 1)).await.unwrap();
        ssd.zns_close(z(0)).await.unwrap(); // commits up to block 6, rounded up to the granule (8)
        let d = ssd.zns_zone(z(0)).await.unwrap();
        assert_eq!((d.state, d.wp), (ZoneState::Closed, z(0) + 8));
        let r = ssd.zns_read(z(0) + 4, 2).await.unwrap();
        assert_eq!((r[0], r[PAGE_SIZE]), (0, 4));
        // a ZRWA slot is free again
        ssd.zns_open_zrwa(z(ZNS_MAX_ZRWA as u64)).await.unwrap();
        // Reset throws the window away
        ssd.zns_write(z(1) + 2, &blk(6, 1)).await.unwrap();
        ssd.zns_reset(z(1)).await.unwrap();
        assert_eq!(ssd.zns_zone(z(1)).await.unwrap().wp, z(1));
        assert_eq!(ssd.zns_zone(z(1)).await.unwrap().za & ZA_ZRWAV, 0);
        // a ZRWA cannot be allocated on a zone that is already open without one
        ssd.zns_open(z(5)).await.unwrap();
        assert_eq!(ssd.zns_open_zrwa(z(5)).await.unwrap_err(), NvmeStatus::INVALID_ZONE_STATE_TRANSITION);
    });
}

#[test]
fn zrwa_a_power_cut_loses_only_the_window() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.zns_open_zrwa(z(1)).await.unwrap();
        ssd.zns_write(z(1), &blk(8, 4)).await.unwrap();
        ssd.zns_flush_zrwa(z(1) + 4).await.unwrap();
        ssd.zns_write(z(1) + 4, &blk(9, 2)).await.unwrap(); // only in the window
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let d = ssd.zns_zone(z(1)).await.unwrap();
        assert_eq!((d.state, d.wp, d.za & ZA_ZRWAV), (ZoneState::Closed, z(1) + 4, 0)); // the flushed blocks survived, the window did not
        assert!(ssd.zns_read(z(1), 4).await.unwrap().iter().all(|&x| x == 8));
    });
}

#[test]
fn zrwa_a_zone_can_be_filled_through_the_window() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.zns_open_zrwa(z(0)).await.unwrap();
        for i in (0..ZNS_ZONE_CAP).step_by(ZNS_ZRWAFG as usize) {
            ssd.zns_write(z(0) + i, &blk(i as u8 + 1, ZNS_ZRWAFG as usize)).await.unwrap();
        }
        // the last window is still in RAM: Finish commits it and the zone is Full without a ZRWA
        ssd.zns_finish(z(0)).await.unwrap();
        let d = ssd.zns_zone(z(0)).await.unwrap();
        assert_eq!((d.state, d.za & ZA_ZRWAV), (ZoneState::Full, 0));
        let mut r = Vec::new();
        for i in (0..ZNS_ZONE_CAP).step_by(4) {
            r.extend(ssd.zns_read(z(0) + i, 4).await.unwrap());
        }
        for i in 0..ZNS_ZONE_CAP as usize {
            assert_eq!(r[i * PAGE_SIZE], (i / ZNS_ZRWAFG as usize * ZNS_ZRWAFG as usize) as u8 + 1, "block {i}");
        }
    });
}


#[test]
fn zone_descriptor_changed_notice_and_changed_zone_list() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert!(ssd.set_feature(FID_ASYNC_EVENT_CFG, AEC_ZONE_NOTICE).await.status.is_success());
        assert!(ssd.get_log_page(LID_CHANGED_ZONE_LIST, 4096, true).await.is_ok());
        let p = ssd.admin_submit(AdminCmd { opcode: OP_ASYNC_EVENT_REQUEST, ..Default::default() }).unwrap();
        // the host's own zone commands are not news to it
        ssd.zns_open(z(2)).await.unwrap();
        assert_eq!(ssd.zns_changed_zones(true).await.unwrap(), Vec::<u64>::new());
        // the device decides a zone is Read Only: event, and the zone is listed
        ssd.zns_inject_read_only(3).await;
        let c = ssd.admin_wait(p).await;
        assert_eq!((c.dw0 & 0xFF, c.dw0 >> 8 & 0xFF, c.dw0 >> 16 & 0xFF), (AET_NOTICE as u32, AEI_NOTICE_ZONE_CHANGED as u32, LID_CHANGED_ZONE_LIST as u32));
        assert_eq!(ssd.zns_changed_zones(true).await.unwrap(), vec![z(3)], "RAE set: not cleared");
        // reading without RAE empties it and re-arms the event
        assert_eq!(ssd.zns_changed_zones(false).await.unwrap(), vec![z(3)]);
        assert_eq!(ssd.zns_changed_zones(false).await.unwrap(), Vec::<u64>::new());
        let p = ssd.admin_submit(AdminCmd { opcode: OP_ASYNC_EVENT_REQUEST, ..Default::default() }).unwrap();
        ssd.zns_inject_offline(1).await;
        ssd.zns_inject_offline(0).await;
        let c = ssd.admin_wait(p).await;
        assert_eq!(c.dw0 >> 16 & 0xFF, LID_CHANGED_ZONE_LIST as u32);
        assert_eq!(ssd.zns_changed_zones(false).await.unwrap(), vec![z(0), z(1)], "lowest zone first");
    });
}

#[test]
fn no_zone_notice_unless_enabled_and_the_log_is_listed() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let p = ssd.admin_submit(AdminCmd { opcode: OP_ASYNC_EVENT_REQUEST, ..Default::default() }).unwrap();
        ssd.zns_inject_read_only(4).await;
        let waited = embassy_futures::select::select(ssd.admin_wait(p), embassy_time::Timer::after_millis(5)).await;
        assert!(matches!(waited, embassy_futures::select::Either::Second(_)), "Zone Descriptor Changed Notices are off by default");
        assert_eq!(ssd.zns_changed_zones(true).await.unwrap(), vec![z(4)], "but the list is kept");
        let ids = ssd.supported_log_pages().await.unwrap();
        assert!(ids.contains(&LID_CHANGED_ZONE_LIST));
    });
}

#[cfg(feature = "zns-die-map")]
#[test]
fn zones_stay_on_their_die() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        for zone in 0..4u64 {
            ssd.zns_write(z(zone), &blk(zone as u8 + 1, 6)).await.unwrap();
        }
        let g = ssd.ftl.lock().await;
        for zone in 0..4usize {
            let dies: std::collections::BTreeSet<usize> = (0..6u64)
                .map(|p| {
                    let ppn = g.lookup((ZNS_LBA_BASE + zone * ZNS_ZONE_CAP as usize + p as usize) as u32).unwrap() as usize;
                    ppn / PAGES_PER_BLOCK / BLOCKS_PER_DIE
                })
                .collect();
            assert_eq!(dies, [zns_zone_die(zone)].into_iter().collect(), "zone {zone}");
        }
    });
}

/// Two zoned namespaces split the zones: each has its own zone numbers and LBAs from 0, its own open-zone limit, its own Select All
/// and Changed Zone List, and deleting one leaves the other's data.
#[test]
fn two_zoned_namespaces_have_their_own_zones() {
    if ZNS_ZONES < 2 * ZNS_MAX_OPEN + 2 {
        return; // too few zones for the limits to show
    }
    let half = (ZNS_ZONES / 2) as u64 * ZNS_ZONE_SIZE;
    let ssd = Ssd::new();
    let a = run(&ssd, async {
        let a = ssd.ns_create_raw(&nvme_rs::ns::build_ns_create_data(half, half), CSI_ZNS).await.unwrap();
        let b = ssd.ns_create_raw(&nvme_rs::ns::build_ns_create_data(half, half), CSI_ZNS).await.unwrap();
        ssd.zns_select(Some(a));
        ssd.zns_write(0, &[1; PAGE_SIZE]).await.unwrap();
        ssd.zns_select(Some(b));
        // b's zone 0 is not a's
        assert_eq!(ssd.zns_zone(0).await.unwrap().wp, 0);
        assert_eq!(ssd.zns_read(0, 1).await.unwrap(), vec![0; PAGE_SIZE]);
        ssd.zns_write(0, &[2; PAGE_SIZE]).await.unwrap();
        assert_eq!(ssd.zns_report(0, ZRAS_ALL, false).await.unwrap().0, (ZNS_ZONES / 2) as u64, "b reports its own zones");
        assert_eq!(ssd.zns_read(half, 1).await.unwrap_err(), NvmeStatus::LBA_OUT_OF_RANGE, "b ends at its NSZE");
        assert_eq!(ssd.zns_identify_namespace().await.map(|_| ()), Ok(()));
        // the open limit is b's own: a's open zones do not count
        ssd.zns_select(Some(a));
        for i in 1..=ZNS_MAX_OPEN as u64 - 1 {
            ssd.zns_open(z(i)).await.unwrap();
        }
        ssd.zns_select(Some(b));
        for i in 1..=ZNS_MAX_OPEN as u64 {
            ssd.zns_open(z(i)).await.unwrap(); // the last one closes the implicitly open zone 0 to make room
        }
        assert_eq!(ssd.zns_open(z(ZNS_MAX_OPEN as u64 + 1)).await, Err(NvmeStatus::TOO_MANY_OPEN_ZONES), "b's own limit");
        // Select All acts on b's zones only
        ssd.zns_send_all(ZSA_RESET).await.unwrap();
        assert_eq!(ssd.zns_read(0, 1).await.unwrap(), vec![0; PAGE_SIZE]);
        ssd.zns_select(Some(a));
        assert_eq!(ssd.zns_read(0, 1).await.unwrap(), vec![1; PAGE_SIZE], "a's data stays");
        assert_eq!(ssd.zns_zone(z(1)).await.unwrap().state, ZoneState::ExpOpen, "a's zones stay open");
        // a zone of a's that the device changes is on a's Changed Zone List, at a's own ZSLBA, and not on b's
        ssd.zns_inject_read_only(ZNS_ZONES / 2 + 2).await; // b's zone 2 in the zone table
        assert_eq!(ssd.zns_changed_zones(true).await.unwrap(), Vec::<u64>::new());
        ssd.zns_select(Some(b));
        assert_eq!(ssd.zns_changed_zones(false).await.unwrap(), vec![z(2)]);
        ssd.ns_delete(b).await.unwrap();
        ssd.zns_select(Some(a));
        assert_eq!(ssd.zns_read(0, 1).await.unwrap(), vec![1; PAGE_SIZE], "deleting b leaves a");
        a
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        ssd.zns_select(Some(a));
        assert_eq!(ssd.zns_read(0, 1).await.unwrap(), vec![1; PAGE_SIZE], "a after a power cycle");
        // b's zones are free again: a namespace made in them starts empty
        let c = ssd.ns_create_raw(&nvme_rs::ns::build_ns_create_data(half, half), CSI_ZNS).await.unwrap();
        ssd.zns_select(Some(c));
        assert_eq!(ssd.zns_zone(z(2)).await.unwrap().state, ZoneState::Empty);
        assert_eq!(ssd.zns_read(0, 1).await.unwrap(), vec![0; PAGE_SIZE]);
    });
}
