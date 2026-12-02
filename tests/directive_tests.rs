//! Directive Send / Receive: the Identify and Streams directives.
//!
//! Run:  cargo test --release --features sim --test directive_tests


use ssd_dma_fw_embassy::directive::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{AdminCmd, Ssd, Status};

mod common;
use common::run;

async fn wr(ssd: &Ssd, sid: u16, lba: u64, n: u32) -> Status {
    let hb = ssd.host_alloc(4096 * n as usize);
    ssd.write_stream(1, lba, n, hb, sid).await
}

#[test]
fn identify_directive_reports_supported_and_enabled() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.directives().await, Ok((0b11, 0b01)), "identify and streams supported; identify enabled");
        assert!(ssd.streams_enable(true).await.is_success());
        assert_eq!(ssd.directives().await, Ok((0b11, 0b11)));
        assert!(ssd.streams_enable(false).await.is_success());
        assert_eq!(ssd.directives().await, Ok((0b11, 0b01)));
        // only streams can be switched
        let c = ssd.admin(AdminCmd { opcode: OP_DIRECTIVE_SEND, cdw11: 1, cdw12: 1 | 5 << 8, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        let c = ssd.admin(AdminCmd { opcode: OP_DIRECTIVE_SEND, cdw11: 7, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "unknown operation");
        let c = ssd.admin(AdminCmd { opcode: OP_DIRECTIVE_RECEIVE, cdw11: 1 | 9 << 8, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD, "unknown directive type");
    });
}

#[test]
fn streams_must_be_enabled_and_allocated_first() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.streams_params(1).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "disabled");
        assert_eq!(wr(&ssd, 1, 0, 1).await, Status::InvalidField, "a stream write while disabled");
        assert!(ssd.streams_enable(true).await.is_success());
        let p = ssd.streams_params(1).await.unwrap();
        assert_eq!((p.msl, p.nssa, p.nsso, p.nsa, p.nso), (MSL, 0, 0, 0, 0));
        assert_eq!((p.sws, p.sgs), (SWS, 1));
        assert_eq!(wr(&ssd, 1, 0, 1).await, Status::InvalidField, "nothing allocated");
        assert_eq!(wr(&ssd, 0, 0, 1).await, Status::Success, "stream 0 = no stream");
        assert_eq!(ssd.streams_params(NSID_ALL).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.streams_params(9).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn allocation_is_limited_by_msl_and_happens_once() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.streams_enable(true).await.is_success());
        assert_eq!(ssd.streams_allocate(1, 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.streams_allocate(1, 100).await, Ok(MSL), "limited to what the controller has");
        assert_eq!(ssd.streams_allocate(1, 2).await.unwrap_err(), NvmeStatus::COMMAND_SEQUENCE_ERROR);
        let p = ssd.streams_params(1).await.unwrap();
        assert_eq!((p.nssa, p.nsa), (MSL, MSL));
        assert!(ssd.streams_release_all(1).await.is_success());
        assert_eq!(ssd.streams_allocate(1, 4).await, Ok(4));
        assert_eq!(ssd.streams_params(1).await.unwrap().nssa, 4);
    });
}

#[test]
fn writes_open_streams_and_are_counted() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.streams_enable(true).await.is_success());
        assert_eq!(ssd.streams_allocate(1, 3).await, Ok(3));
        assert_eq!(wr(&ssd, 2, 0, 2).await, Status::Success);
        assert_eq!(wr(&ssd, 2, 10, 1).await, Status::Success);
        assert_eq!(wr(&ssd, 1, 20, 4).await, Status::Success);
        assert_eq!(wr(&ssd, 4, 30, 1).await, Status::InvalidField, "only 3 allocated");
        assert_eq!((ssd.stream_writes(1, 1), ssd.stream_writes(1, 2), ssd.stream_writes(1, 3)), (4, 3, 0));
        assert_eq!(ssd.streams_status(1).await.unwrap(), vec![1, 2]);
        let p = ssd.streams_params(1).await.unwrap();
        assert_eq!((p.nso, p.nsso), (2, 2));
        // release one id: it can be opened again by a later write
        assert!(ssd.streams_release_id(1, 2).await.is_success());
        assert_eq!(ssd.streams_status(1).await.unwrap(), vec![1]);
        assert_eq!(ssd.streams_release_id(1, 2).await, NvmeStatus::INVALID_FIELD, "not open");
        assert_eq!(wr(&ssd, 2, 0, 1).await, Status::Success);
        assert_eq!(ssd.streams_status(1).await.unwrap(), vec![1, 2]);
        // the data is stored like any other write
        let hb = ssd.host_alloc(4096);
        assert_eq!(ssd.read(20, 1, hb).await, Status::Success);
    });
}

#[test]
fn other_directive_types_on_writes_are_rejected() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.streams_enable(true).await.is_success());
        let hb = ssd.host_alloc(4096);
        assert_eq!(ssd.write_dtype(1, 0, 1, hb, 2, 0).await, Status::InvalidField, "DTYPE 2 is not defined");
        assert_eq!(ssd.write_dtype(1, 0, 1, hb, 0, 5).await, Status::Success, "no directive: DSPEC is ignored");
    });
}

#[test]
fn a_reset_clears_directives_and_deleting_a_namespace_frees_its_streams() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.ns_delete(1).await.unwrap();
        let ns = ssd.ns_create(1000).await.unwrap();
        ssd.ns_attach(ns).await.unwrap();
        assert!(ssd.streams_enable(true).await.is_success());
        assert_eq!(ssd.streams_allocate(ns, 5).await, Ok(5));
        assert_eq!(ssd.streams_params(ns).await.unwrap().nssa, 5);
        ssd.ns_detach(ns).await.unwrap();
        ssd.ns_delete(ns).await.unwrap();
        let ns = ssd.ns_create(1000).await.unwrap();
        ssd.ns_attach(ns).await.unwrap();
        assert_eq!(ssd.streams_params(ns).await.unwrap().nssa, 0, "the old allocation went with the namespace");
        ssd.ctrl_disable().await.unwrap();
        let (asq, acq) = (ssd.host_alloc(8 * 64), ssd.host_alloc(8 * 16));
        ssd.ctrl_enable(8, asq, acq).await.unwrap();
        assert_eq!(ssd.directives().await, Ok((0b11, 0b01)));
    });
}

#[test]
fn oacs_bit_five_and_the_effects_log() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_ne!(ssd.identify_controller().await.unwrap().oacs & 0x20, 0);
        let (admin, _) = ssd.commands_effects().await.unwrap();
        for op in [OP_DIRECTIVE_SEND, OP_DIRECTIVE_RECEIVE] {
            assert!(admin.iter().any(|e| e.0 == op && e.1 & CE_CSUPP != 0));
        }
    });
}
