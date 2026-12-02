//! Computational Programs (CSI 04h) and Subsystem Local Memory (CSI 03h)
//! command set tests: discovery, program life cycle, memory range sets,
//! Execute Program (device-defined and downloaded programs), SLM commands,
//! timing, sanitize / power-cycle semantics, version gating.
//!
//! Run:  cargo test --release --features sim --test compute_tests


use embassy_futures::join::join;
use ssd_dma_fw_embassy::compute::*;
use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::ebpf::asm::*;
use ssd_dma_fw_embassy::ebpf::Insn;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::{AdminCmd, Op, Ssd, Status};

mod common;
use common::run;

// ---- reference implementations & helpers --------------------------------------------------

fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
        }
    }
    !crc
}

fn pattern(n: usize, seed: u32) -> Vec<u8> {
    let mut x = seed | 1;
    (0..n)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            (x >> 8) as u8
        })
        .collect()
}

/// sum of all mapped bytes (5 instructions per byte)
fn prog_sum_bytes() -> Vec<Insn> {
    sum_bytes().to_vec()
}

fn image(code: &[Insn]) -> Vec<u8> {
    encode(code)
}

/// A program that returns `v`.
fn ret(v: i32) -> Vec<Insn> {
    vec![mov64_imm(0, v), exit()]
}

// The context R1 points at: memory pointer, memory length, program data pointer, program data length, CPARAM1, CPARAM2.
const CTX_MEM: i16 = 0;
const CTX_MEM_LEN: i16 = 8;
const CTX_DATA: i16 = 16;
const CTX_DATA_LEN: i16 = 24;
const CTX_P1: i16 = 32;
const CTX_P2: i16 = 40;

/// An endless loop (stopped by the step limit).
fn forever() -> Vec<Insn> {
    vec![ja(-1)]
}

/// Load program `pind` (type eBPF) and activate it.
async fn install(ssd: &Ssd, pind: u16, code: &[Insn]) {
    ssd.cp_load_program(pind, PTYPE_EBPF, None, &image(code)).await.unwrap();
    ssd.cp_activate(pind).await.unwrap();
}

const ALL: u16 = 0xFFFF;

// ---- wire formats -----------------------------------------------------------------------------

#[test]
fn identify_structures_wire_format() {
    let b = build_cp_identify_namespace();
    assert_eq!(b.len(), 4096);
    let id = parse_cp_identify_namespace(&b);
    assert_eq!(id.maxact as usize, CP_MAX_ACTIVE);
    assert_eq!(id.maxmemrs as usize, CP_MAX_RANGE_SETS);
    assert_eq!(id.maxmemr as usize, CP_MAX_RANGES);
    assert_eq!(id.lpg, CP_LOAD_GRANULARITY_LOG2);
    assert_eq!(id.mrsg, 2);
    // byte positions from the spec
    assert_eq!(u16::from_le_bytes([b[0], b[1]]) as usize, CP_MAX_ACTIVE);
    assert_eq!(b[16], CP_LOAD_GRANULARITY_LOG2);

    let b = build_slm_identify_namespace();
    let id = parse_slm_identify_namespace(&b);
    assert_eq!(id.nsze, SLM_SIZE as u64);
    assert_eq!(id.nf, 0);
    assert!(id.f0_val);
    assert_eq!(id.f0_ds, 0);
    assert_eq!(id.mcmsrc as usize + 1, SLM_MAX_COPY_RANGES);
    assert_eq!(id.mcdfs, SLM_COPY_FORMATS);
    assert_eq!(id.mcdfs, 1 << 4, "format 4 only");
    assert_eq!(id.mcmcl, SLM_MAX_XFER as u64);
    assert_eq!(&b[0..8], &(SLM_SIZE as u64).to_le_bytes());
    assert_eq!(b[527] & 0x80, 0x80); // format 0 descriptor VAL = bit 127

    assert_eq!(parse_cs_identify_controller(&build_cs_identify_controller()), 0x0001_0300);
}

#[test]
fn log_page_wire_formats() {
    let v = vec![
        ProgramInfo { pind: 0, peocc: PEOCC_DEVICE, act: true, pit: 0, pid: 0, ptype_index: 0 },
        ProgramInfo { pind: 1, peocc: PEOCC_DOWNLOADABLE, act: false, pit: 1, pid: 0x1122_3344_5566_7788, ptype_index: 0 },
        ProgramInfo { pind: 2, peocc: PEOCC_EMPTY, act: false, pit: 0, pid: 0, ptype_index: 0 },
    ];
    let b = build_program_list(&v);
    assert_eq!(b.len(), 64 + 3 * 64);
    assert_eq!(u32::from_le_bytes(b[0..4].try_into().unwrap()) as usize * 4, b.len());
    assert_eq!(b[64], (1 << 2) | PEOCC_DEVICE); // PIT 0, ACT, PEOCC 2
    assert_eq!(b[128], (1 << 3) | PEOCC_DOWNLOADABLE);
    assert_eq!(&b[128 + 8..128 + 16], &0x1122_3344_5566_7788u64.to_le_bytes());
    assert_eq!(parse_program_list(&b), v);

    let t = build_program_types();
    assert_eq!(parse_program_types(&t), vec![(PTYPE_EBPF, 0, 1)]);
    assert_eq!(t[32], PTYPE_EBPF);

    let sets = vec![
        (1u16, vec![MemRange::slm(0, 64), MemRange::slm(4096, 16)]),
        (3u16, vec![MemRange::slm(128, 8)]),
    ];
    let b = build_mrs_list(&sets, false);
    let parsed = parse_mrs_list(&b);
    assert_eq!(parsed[0], (0, vec![])); // set 0 always first
    assert_eq!(&parsed[1..], &sets[..]);
    assert_eq!(b.len(), 4 + 32 * 3 + 32 * 3);
    let rio = parse_mrs_list(&build_mrs_list(&sets, true));
    assert_eq!(rio, vec![(0, vec![]), (1, vec![]), (3, vec![])]);

    let r = MemRange::slm(0x1234, 64);
    let bytes = r.to_bytes();
    assert_eq!(&bytes[0..4], &NSID_SLM.to_le_bytes());
    assert_eq!(&bytes[4..8], &64u32.to_le_bytes());
    assert_eq!(&bytes[8..16], &0x1234u64.to_le_bytes());
    assert_eq!(MemRange::from_bytes(&bytes), r);
}

// ---- discovery ------------------------------------------------------------------------------

#[test]
fn discovery_and_identify() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        // CNS 07h: the active namespaces of one I/O command set
        assert_eq!(ssd.identify_io_ns_list(CSI_NVM, 0).await.unwrap(), vec![1]);
        assert_eq!(ssd.identify_io_ns_list(CSI_SLM, 0).await.unwrap(), vec![3]);
        assert_eq!(ssd.identify_io_ns_list(CSI_COMPUTE, 0).await.unwrap(), vec![2]);
        assert!(ssd.identify_io_ns_list(CSI_COMPUTE, 2).await.unwrap().is_empty());
        assert_eq!(ssd.identify_io_ns_list(7, 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD);

        // descriptors carry the right CSI per namespace
        for (nsid, csi) in [(1u32, 0u8), (2, 4), (3, 3)] {
            let d = ssd.identify_ns_descriptors(nsid).await.unwrap();
            assert_eq!(d[0].0, NIDT_NGUID);
            assert_eq!(d[1], (NIDT_CSI, vec![csi]), "NSID {nsid}");
        }
        // NGUIDs are distinct
        let g: Vec<_> = (1..=3u32).map(|n| ssd.identify_ns_descriptors(n)).collect();
        let mut v = Vec::new();
        for f in g {
            v.push(f.await.unwrap()[0].1.clone());
        }
        assert!(v[0] != v[1] && v[1] != v[2] && v[0] != v[2]);

        // command-set specific Identify Namespace
        let cp = ssd.cp_identify_namespace().await.unwrap();
        assert_eq!(cp.maxact as usize, CP_MAX_ACTIVE);
        let slm = ssd.slm_identify_namespace().await.unwrap();
        assert_eq!(slm.nsze, SLM_SIZE as u64);
        // wrong CSI for the NSID, nonexistent NSID, wrong CNS for the namespace
        assert_eq!(
            ssd.identify_csi(CNS_NVM_NAMESPACE, NSID_COMPUTE, CSI_SLM).await.unwrap_err(),
            NvmeStatus::INVALID_FIELD
        );
        assert_eq!(
            ssd.identify_csi(CNS_NVM_NAMESPACE, 9, CSI_COMPUTE).await.unwrap_err(),
            NvmeStatus::INVALID_NAMESPACE
        );
        assert_eq!(ssd.identify_namespace(NSID_COMPUTE).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.identify_namespace(NSID_SLM).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);

        // controller side: specification version of each command set
        assert_eq!(ssd.cs_spec_version(CSI_COMPUTE).await.unwrap(), 0x0001_0300);
        assert_eq!(ssd.cs_spec_version(CSI_SLM).await.unwrap(), 0x0001_0300);
        assert_eq!(ssd.cs_spec_version(9).await.unwrap_err(), NvmeStatus::INVALID_FIELD);

        // the NVM namespace still works exactly as before
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nsze, LOGICAL_BLOCKS as u64);
    });
}

#[test]
fn nothing_exists_before_nvme_2_0() {
    let ssd = Ssd::with_version(NvmeVersion::V1_4);
    run(&ssd, async {
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1]);
        assert_eq!(ssd.identify_ns_descriptors(2).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        assert_eq!(ssd.identify_io_ns_list(CSI_NVM, 0).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.cp_load_program(4, PTYPE_EBPF, None, &image(&ret(0))).await.unwrap_err(), NvmeStatus::INVALID_OPCODE);
        assert_eq!(ssd.cp_activate(0).await.unwrap_err(), NvmeStatus::INVALID_OPCODE);
        assert_eq!(ssd.cp_create_range_set(&[(0, 64)]).await.unwrap_err(), NvmeStatus::INVALID_OPCODE);
        assert_eq!(ssd.cp_program_list().await.unwrap_err(), NvmeStatus::INVALID_LOG_PAGE);
        // I/O commands to the (nonexistent) namespaces
        let c = ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, exec_cdw(0, 0, 0, 0, 0, 0), 0).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_OPCODE);
        let c = ssd.execute_cmd(1, Op::MemFill, NSID_SLM, [0; 16], 0).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_OPCODE);
        // the NVM command set is unaffected
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
    });
}

#[test]
fn every_2x_version_has_the_command_sets() {
    for v in [NvmeVersion::V2_0, NvmeVersion::V2_1, NvmeVersion::V2_2, NvmeVersion::V2_3, NvmeVersion::V2_4] {
        let ssd = Ssd::with_version(v);
        run(&ssd, async {
            assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5], "{}", v.name());
            ssd.slm_write(0, &[1, 2, 3, 4]).await.unwrap();
            assert_eq!(ssd.slm_read(0, 4).await.unwrap(), vec![1, 2, 3, 4]);
            let r = ssd.cp_execute(DP_SUM32 as u16, RangeSel::Ranges(&[(0, 4)]), &[], 0, 0).await;
            assert_eq!(r, Err(NvmeStatus::PROGRAM_NOT_ACTIVATED), "{}", v.name());
            ssd.cp_activate(DP_SUM32 as u16).await.unwrap();
            assert_eq!(
                ssd.cp_execute(DP_SUM32 as u16, RangeSel::Ranges(&[(0, 4)]), &[], 0, 0).await,
                Ok(0x0403_0201),
                "{}",
                v.name()
            );
        });
    }
}

// ---- logs -----------------------------------------------------------------------------------------

#[test]
fn log_pages_and_effects() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let lids = ssd.supported_log_pages().await.unwrap();
        for l in [LID_PROGRAM_LIST, LID_PROGRAM_TYPES, LID_MEMORY_RANGE_SETS, LID_HOST_ADDRESSABLE_NS] {
            assert!(lids.contains(&l));
        }
        // Host Addressable Namespaces: the SLM namespace, with the formats its Identify gives
        let h = ssd.cp_host_addressable().await.unwrap();
        assert_eq!(h, vec![HostAddressableNs { nsid: NSID_SLM, csi: CSI_SLM, flags: 1, size: SLM_SIZE as u64, copy_formats: SLM_COPY_FORMATS }]);
        // Program List: four device-defined programs, rest empty
        let pl = ssd.cp_program_list().await.unwrap();
        assert_eq!(pl.len(), CP_MAX_PROGRAMS);
        for (i, p) in pl.iter().enumerate() {
            assert_eq!(p.pind as usize, i);
            assert_eq!(p.peocc, if i < CP_DEVICE_PROGRAMS { PEOCC_DEVICE } else { PEOCC_EMPTY });
            assert!(!p.act);
        }
        assert_eq!(ssd.cp_program_types().await.unwrap(), vec![(PTYPE_EBPF, 0, 1)]);
        // Memory Range Set List holds set 0 even when nothing was created
        assert_eq!(ssd.cp_range_set_list(false).await.unwrap(), vec![(0, vec![])]);

        // scoped to the compute namespace: other NSIDs are rejected, 0 / FFFFFFFFh accepted
        for nsid in [1u32, 3, 9] {
            let buf = ssd.host_alloc(4096);
            let c = ssd.admin(AdminCmd::get_log_page(LID_PROGRAM_LIST, nsid, buf, 4096, true, 0)).await;
            assert_eq!(c.status, NvmeStatus::INVALID_NAMESPACE, "NSID {nsid}");
        }
        let buf = ssd.host_alloc(4096);
        for nsid in [0u32, NSID_COMPUTE, NSID_ALL] {
            let c = ssd.admin(AdminCmd::get_log_page(LID_PROGRAM_TYPES, nsid, buf, 4096, true, 0)).await;
            assert!(c.status.is_success(), "NSID {nsid}");
        }

        // Commands Supported and Effects, per command set
        let ops = |v: &Vec<(u8, u32)>| v.iter().map(|e| e.0).collect::<Vec<_>>();
        let (admin_c, io_c) = ssd.commands_effects_csi(CSI_COMPUTE).await.unwrap();
        assert_eq!(ops(&io_c), vec![0x01]);
        assert!(ops(&admin_c).contains(&OP_LOAD_PROGRAM));
        let (_, io_s) = ssd.commands_effects_csi(CSI_SLM).await.unwrap();
        assert_eq!(ops(&io_s), vec![0x01, 0x02, 0x04, 0x05]);
        let (_, io_n) = ssd.commands_effects_csi(CSI_NVM).await.unwrap();
        assert!(ops(&io_n).contains(&0x02) && ops(&io_n).contains(&0x01));
        assert_eq!(ssd.commands_effects_csi(9).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
    });
    let ssd = Ssd::with_version(NvmeVersion::V1_4);
    run(&ssd, async {
        assert_eq!(ssd.commands_effects_csi(CSI_COMPUTE).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        let (a, _) = ssd.commands_effects_csi(CSI_NVM).await.unwrap();
        assert!(!a.iter().any(|e| e.0 == OP_LOAD_PROGRAM));
    });
}

// ---- program life cycle -----------------------------------------------------------------------------

#[test]
fn program_lifecycle_chunked_load() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // more than one admin transfer: needs several Load Program commands (eBPF jumps are relative: the prefix moves nothing)
        let mut code = vec![mov64_reg(7, 7); ADMIN_BUF_SIZE / 8 + 100];
        code.extend(prog_sum_bytes());
        let img = image(&code);
        assert!(img.len() > ADMIN_BUF_SIZE);
        ssd.cp_load_program(5, PTYPE_EBPF, Some(0xABCD_0001), &img).await.unwrap();

        let p = ssd.cp_program_list().await.unwrap()[5];
        assert_eq!((p.peocc, p.act, p.pit, p.pid), (PEOCC_DOWNLOADABLE, false, 1, 0xABCD_0001));

        // not active yet
        assert_eq!(
            ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await,
            Err(NvmeStatus::PROGRAM_NOT_ACTIVATED)
        );
        ssd.cp_activate(5).await.unwrap();
        assert!(ssd.cp_program_list().await.unwrap()[5].act);

        ssd.slm_write(0, &[1, 2, 3, 4, 5, 6, 7, 8]).await.unwrap();
        assert_eq!(ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Ok(36));

        // in use: neither reload nor unload while active
        assert_eq!(ssd.cp_unload_program(5).await.unwrap_err(), NvmeStatus::PROGRAM_IN_USE);
        assert_eq!(
            ssd.cp_load_program(5, PTYPE_EBPF, None, &image(&ret(0))).await.unwrap_err(),
            NvmeStatus::PROGRAM_IN_USE
        );
        ssd.cp_deactivate(5).await.unwrap();
        ssd.cp_deactivate(5).await.unwrap(); // already inactive: fine
        assert!(!ssd.cp_program_list().await.unwrap()[5].act);
        ssd.cp_unload_program(5).await.unwrap();
        assert_eq!(ssd.cp_program_list().await.unwrap()[5].peocc, PEOCC_EMPTY);
        assert_eq!(
            ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await,
            Err(NvmeStatus::NO_PROGRAM)
        );

        // replacing an inactive program with a different one
        ssd.cp_load_program(5, PTYPE_EBPF, None, &image(&ret(7))).await.unwrap();
        ssd.cp_load_program(5, PTYPE_EBPF, None, &image(&ret(9))).await.unwrap();
        ssd.cp_activate(5).await.unwrap();
        assert_eq!(ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Ok(9));
    });
}

#[test]
fn load_program_errors() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let img = image(&ret(7));
        let n = img.len() as u32;
        let cd = |pind: u32, ptype: u32, pit: u32| pind | (ptype << 16) | (pit << 25);
        let t = PTYPE_EBPF as u32;

        let sc = |c: AdminCqe| c.status;
        assert_eq!(sc(ssd.cp_load_piece(cd(8, t, 0), n, &img, 0).await), NvmeStatus::INVALID_PROGRAM_INDEX);
        assert_eq!(sc(ssd.cp_load_piece(cd(0xFFFF, t, 0), n, &img, 0).await), NvmeStatus::INVALID_PROGRAM_INDEX);
        assert_eq!(sc(ssd.cp_load_piece(cd(0, t, 0), n, &img, 0).await), NvmeStatus::PROGRAM_INDEX_NOT_DOWNLOADABLE);
        assert_eq!(sc(ssd.cp_load_piece(cd(4, 0x11, 0), n, &img, 0).await), NvmeStatus::INVALID_PROGRAM_TYPE);
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 2), n, &img, 0).await), NvmeStatus::INVALID_FIELD); // PIT
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 0), 0, &img, 0).await), NvmeStatus::INVALID_FIELD);
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 0), n + 1, &img, 0).await), NvmeStatus::INVALID_FIELD); // PSIZE % 4
        assert_eq!(
            sc(ssd.cp_load_piece(cd(4, t, 0), CP_MAX_PROGRAM_BYTES as u32 + 4, &img, 0).await),
            NvmeStatus::PROGRAM_TOO_BIG
        );
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 0), n, &img[..6], 0).await), NvmeStatus::INVALID_FIELD); // NUMB % 4
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 0), n, &img, 4).await), NvmeStatus::INVALID_FIELD); // runs past PSIZE
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 0), n, &img[..8], 8).await), NvmeStatus::NO_PROGRAM); // no first piece yet
        // wrong namespace
        let mut c = AdminCmd { opcode: OP_LOAD_PROGRAM, nsid: NSID, cdw10: cd(4, t, 0), ..Default::default() };
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_NAMESPACE);
        c.nsid = NSID_SLM;
        assert_eq!(ssd.admin(c).await.status, NvmeStatus::INVALID_NAMESPACE);

        // corrupt image: rejected when complete, and the index is empty again
        let mut bad = img.clone();
        bad[8] = 0xFE; // unknown opcode
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 0), n, &bad, 0).await), NvmeStatus::INVALID_PROGRAM_DATA);
        assert_eq!(ssd.cp_program_list().await.unwrap()[4].peocc, PEOCC_EMPTY);

        // incomplete download: present but cannot be activated
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 0), n, &img[..8], 0).await), NvmeStatus::SUCCESS);
        assert_eq!(ssd.cp_activate(4).await.unwrap_err(), NvmeStatus::INVALID_PROGRAM_DATA);
        // a later piece with a different PSIZE is refused; the right one completes it
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 0), n + 8, &img[8..16], 8).await), NvmeStatus::INVALID_FIELD);
        assert_eq!(sc(ssd.cp_load_piece(cd(4, t, 0), n, &img[8..], 8).await), NvmeStatus::SUCCESS);
        ssd.cp_activate(4).await.unwrap();
        assert_eq!(ssd.cp_execute(4, RangeSel::Ranges(&[(0, 4)]), &[], 0, 0).await, Ok(7));

        // unload errors
        assert_eq!(ssd.cp_unload_program(6).await.unwrap_err(), NvmeStatus::NO_PROGRAM);
        assert_eq!(ssd.cp_unload_program(2).await.unwrap_err(), NvmeStatus::PROGRAM_INDEX_NOT_DOWNLOADABLE);
        assert_eq!(ssd.cp_unload_program(12).await.unwrap_err(), NvmeStatus::INVALID_PROGRAM_INDEX);
        assert_eq!(ssd.cp_unload_program(ALL).await.unwrap_err(), NvmeStatus::PROGRAM_IN_USE); // 4 is active
        ssd.cp_deactivate(ALL).await.unwrap();
        ssd.cp_unload_program(ALL).await.unwrap();
        let pl = ssd.cp_program_list().await.unwrap();
        assert!(pl.iter().skip(CP_DEVICE_PROGRAMS).all(|p| p.peocc == PEOCC_EMPTY));
        assert!(pl.iter().take(CP_DEVICE_PROGRAMS).all(|p| p.peocc == PEOCC_DEVICE)); // untouched
    });
}

#[test]
fn activation_limits_and_errors() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for p in 0..CP_MAX_ACTIVE as u16 {
            ssd.cp_activate(p).await.unwrap();
        }
        ssd.cp_activate(1).await.unwrap(); // idempotent, not counted twice
        ssd.cp_load_program(4, PTYPE_EBPF, None, &image(&ret(0))).await.unwrap();
        assert_eq!(ssd.cp_activate(4).await.unwrap_err(), NvmeStatus::MAX_PROGRAMS_ACTIVATED);
        ssd.cp_deactivate(0).await.unwrap();
        ssd.cp_activate(4).await.unwrap();
        let act: Vec<u16> = ssd.cp_program_list().await.unwrap().iter().filter(|p| p.act).map(|p| p.pind).collect();
        assert_eq!(act, vec![1, 2, 3, 4]);

        assert_eq!(ssd.cp_activate(6).await.unwrap_err(), NvmeStatus::NO_PROGRAM);
        assert_eq!(ssd.cp_activate(8).await.unwrap_err(), NvmeStatus::INVALID_PROGRAM_INDEX);
        assert_eq!(ssd.cp_activate(ALL).await.unwrap_err(), NvmeStatus::INVALID_PROGRAM_INDEX);
        assert_eq!(ssd.cp_deactivate(8).await.unwrap_err(), NvmeStatus::INVALID_PROGRAM_INDEX);
        // selector 2 is reserved; wrong namespace
        let c = ssd.admin(AdminCmd { opcode: OP_PROGRAM_ACTIVATION, nsid: NSID_COMPUTE, cdw10: 2 << 16, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_FIELD);
        let c = ssd.admin(AdminCmd { opcode: OP_PROGRAM_ACTIVATION, nsid: NSID, cdw10: 1 << 16, ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_NAMESPACE);

        ssd.cp_deactivate(ALL).await.unwrap();
        assert!(ssd.cp_program_list().await.unwrap().iter().all(|p| !p.act));
    });
}

// ---- memory range sets --------------------------------------------------------------------------------

#[test]
fn memory_range_set_management() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = ssd.cp_create_range_set(&[(0, 64), (4096, 32)]).await.unwrap();
        let b = ssd.cp_create_range_set(&[(128, 16)]).await.unwrap();
        assert_eq!((a, b), (1, 2));
        let l = ssd.cp_range_set_list(false).await.unwrap();
        assert_eq!(l.len(), 3);
        assert_eq!(l[0], (0, vec![]));
        assert_eq!(l[1], (1, vec![MemRange::slm(0, 64), MemRange::slm(4096, 32)]));
        assert_eq!(l[2], (2, vec![MemRange::slm(128, 16)]));
        assert_eq!(ssd.cp_range_set_list(true).await.unwrap(), vec![(0, vec![]), (1, vec![]), (2, vec![])]);

        // identifiers are reused after a delete
        ssd.cp_delete_range_set(1).await.unwrap();
        assert_eq!(ssd.cp_create_range_set(&[(256, 4)]).await.unwrap(), 1);

        // errors
        assert_eq!(ssd.cp_delete_range_set(77).await.unwrap_err(), NvmeStatus::INVALID_MEMORY_RANGE_SET_ID);
        assert_eq!(ssd.cp_create_range_set(&[]).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // NUMR 0
        let bad_ns = MemRange { mnsid: 1, len: 64, sb: 0 };
        assert_eq!(ssd.cp_create_range_set_raw(&[bad_ns]).await.unwrap_err(), NvmeStatus::INVALID_MEMORY_NAMESPACE);
        assert_eq!(ssd.cp_create_range_set(&[(0, 64), (32, 64)]).await.unwrap_err(), NvmeStatus::OVERLAPPING_MEMORY_RANGES);
        assert_eq!(ssd.cp_create_range_set(&[(2, 64)]).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // unaligned SB
        assert_eq!(ssd.cp_create_range_set(&[(0, 62)]).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // unaligned LEN
        assert_eq!(ssd.cp_create_range_set(&[(0, 0)]).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(
            ssd.cp_create_range_set(&[(SLM_SIZE as u64 - 8, 16)]).await.unwrap_err(),
            NvmeStatus::INVALID_FIELD
        ); // beyond the memory
        let many: Vec<(u64, u32)> = (0..CP_MAX_RANGES as u64 + 1).map(|i| (i * 8, 4)).collect();
        assert_eq!(ssd.cp_create_range_set(&many).await.unwrap_err(), NvmeStatus::MAX_MEMORY_RANGES_EXCEEDED);
        let ok: Vec<(u64, u32)> = many[..CP_MAX_RANGES].to_vec();
        assert!(ssd.cp_create_range_set(&ok).await.is_ok());

        // set limit
        let have = ssd.cp_range_set_list(true).await.unwrap().len() - 1;
        for _ in have..CP_MAX_RANGE_SETS {
            ssd.cp_create_range_set(&[(0, 4)]).await.unwrap();
        }
        assert_eq!(
            ssd.cp_create_range_set(&[(0, 4)]).await.unwrap_err(),
            NvmeStatus::MAX_MEMORY_RANGE_SETS_EXCEEDED
        );
        // wrong namespace for the command
        let c = ssd.admin(AdminCmd { opcode: OP_MEMORY_RANGE_SET_MGMT, nsid: NSID_SLM, cdw10: 1 | (1 << 16), ..Default::default() }).await;
        assert_eq!(c.status, NvmeStatus::INVALID_NAMESPACE);

        // delete all
        ssd.cp_delete_range_set(ALL).await.unwrap();
        assert_eq!(ssd.cp_range_set_list(true).await.unwrap(), vec![(0, vec![])]);
    });
}

// ---- Execute Program: device-defined programs ---------------------------------------------------------------

#[test]
fn builtin_programs_match_reference() {
    let ssd = Ssd::new();
    run(&ssd, async {
        for p in 0..CP_DEVICE_PROGRAMS as u16 {
            ssd.cp_activate(p).await.unwrap();
        }
        let data = pattern(8192, 0xC0DE);
        ssd.slm_write(0, &data[..4096]).await.unwrap();
        ssd.slm_write(4096, &data[4096..]).await.unwrap();

        // CRC-32 over one inline range, over a set of two ranges, and the classic check value
        assert_eq!(
            ssd.cp_execute(DP_CRC32 as u16, RangeSel::Ranges(&[(0, 8192)]), &[], 0, 0).await,
            Ok(crc32(&data) as u64)
        );
        let set = ssd.cp_create_range_set(&[(400, 1000), (6000, 2000)]).await.unwrap();
        let mut cat = data[400..1400].to_vec();
        cat.extend_from_slice(&data[6000..8000]);
        assert_eq!(
            ssd.cp_execute(DP_CRC32 as u16, RangeSel::Set(set), &[], 0, 0).await,
            Ok(crc32(&cat) as u64)
        );
        ssd.slm_write(0x8000, b"123456789\0\0\0").await.unwrap();
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(
            ssd.cp_execute(DP_CRC32 as u16, RangeSel::Ranges(&[(0x8000, 8)]), &[], 0, 0).await,
            Ok(crc32(&b"12345678"[..]) as u64)
        );

        // count byte (CPARAM1)
        let needle = data[17];
        let want = data.iter().filter(|&&b| b == needle).count() as u64;
        assert!(want >= 1);
        assert_eq!(
            ssd.cp_execute(DP_COUNT_BYTE as u16, RangeSel::Ranges(&[(0, 8192)]), &[], needle as u64, 0).await,
            Ok(want)
        );

        // sum of little-endian dwords, 64-bit accumulator
        let sum: u64 = data.chunks(4).map(|c| u32::from_le_bytes(c.try_into().unwrap()) as u64).sum();
        assert_eq!(ssd.cp_execute(DP_SUM32 as u16, RangeSel::Ranges(&[(0, 8192)]), &[], 0, 0).await, Ok(sum));

        // fill: returns the byte count; neighbours are untouched
        assert_eq!(
            ssd.cp_execute(DP_FILL as u16, RangeSel::Ranges(&[(64, 128), (1024, 64)]), &[], 0x5A, 0).await,
            Ok(192)
        );
        let mem = ssd.slm_read(0, 2048).await.unwrap();
        assert_eq!(&mem[..64], &data[..64]);
        assert!(mem[64..192].iter().all(|&b| b == 0x5A));
        assert_eq!(&mem[192..1024], &data[192..1024]);
        assert!(mem[1024..1088].iter().all(|&b| b == 0x5A));
        assert_eq!(&mem[1088..2048], &data[1088..2048]);
    });
}

// ---- Execute Program: downloaded programs ----------------------------------------------------------------------

#[test]
fn downloaded_programs_compute() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, 4, &prog_sum_bytes()).await;
        ssd.slm_write(0, &[10, 20, 30, 40]).await.unwrap();
        ssd.slm_write(64, &[1, 1, 1, 1]).await.unwrap();
        // memory is the concatenation of the ranges
        assert_eq!(ssd.cp_execute(4, RangeSel::Ranges(&[(0, 4), (64, 4)]), &[], 0, 0).await, Ok(104));

        // the context: CPARAM1/2, bytes of memory, bytes of program data, and the program data itself
        install(
            &ssd,
            5,
            &[
                ldx(DW, 2, 1, CTX_DATA),
                ldx(B, 0, 2, 1), // pdata[1]
                ldx(DW, 3, 1, CTX_P1),
                alu64_reg(ADD, 0, 3),
                ldx(DW, 3, 1, CTX_P2),
                alu64_reg(ADD, 0, 3),
                ldx(DW, 3, 1, CTX_MEM_LEN),
                alu64_reg(ADD, 0, 3),
                ldx(DW, 3, 1, CTX_DATA_LEN),
                alu64_reg(ADD, 0, 3),
                exit(),
            ],
        )
        .await;
        let r = ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[9, 100, 9], 1000, 20_000).await;
        assert_eq!(r, Ok(100 + 1000 + 20_000 + 8 + 3));

        // stores: write CPARAM1 into byte 0 and dword CPARAM2 at offset 4
        install(
            &ssd,
            6,
            &[
                ldx(DW, 2, 1, CTX_MEM),
                ldx(DW, 3, 1, CTX_P1),
                stx(B, 2, 0, 3),
                ldx(DW, 3, 1, CTX_P2),
                stx(W, 2, 4, 3),
                mov64_imm(0, 4),
                exit(),
            ],
        )
        .await;
        ssd.slm_fill(256, 16).await.unwrap();
        ssd.cp_execute(6, RangeSel::Ranges(&[(256, 16)]), &[], 0xAB, 0x1122_3344).await.unwrap();
        assert_eq!(ssd.slm_read(256, 8).await.unwrap(), vec![0xAB, 0, 0, 0, 0x44, 0x33, 0x22, 0x11]);

        // 64-bit arithmetic: (0x7FFF_FFFF << 4) squared, wrapping
        install(&ssd, 7, &[mov64_imm(3, 0x7FFF_FFFF), alu64_imm(LSH, 3, 4), alu64_reg(MUL, 3, 3), mov64_reg(0, 3), exit()]).await;
        let x = 0x7FFF_FFFFu64 << 4;
        assert_eq!(
            ssd.cp_execute(7, RangeSel::Ranges(&[(0, 4)]), &[], 0, 0).await,
            Ok(x.wrapping_mul(x))
        );
    });
}

#[test]
fn program_faults_fail_the_command_and_leave_the_engine_usable() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // reads mem[len]: one past the end
        install(&ssd, 4, &[ldx(DW, 2, 1, CTX_MEM), ldx(DW, 3, 1, CTX_MEM_LEN), alu64_reg(ADD, 2, 3), ldx(B, 0, 2, 0), exit()]).await;
        assert_eq!(
            ssd.cp_execute(4, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await,
            Err(NvmeStatus::INTERNAL_ERROR)
        );
        install(&ssd, 5, &[ldx(DW, 2, 1, CTX_DATA), ldx(B, 0, 2, 0), exit()]).await; // program data read with no data
        assert_eq!(
            ssd.cp_execute(5, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await,
            Err(NvmeStatus::INTERNAL_ERROR)
        );
        // falls off the end: the verifier refuses it at load, the index stays empty
        assert_eq!(
            ssd.cp_load_program(6, PTYPE_EBPF, None, &image(&[mov64_imm(0, 1)])).await.unwrap_err(),
            NvmeStatus::INVALID_PROGRAM_DATA
        );
        assert_eq!(ssd.cp_program_list().await.unwrap()[6].peocc, PEOCC_EMPTY);
        // endless loop: stopped by the step limit, which also costs time
        install(&ssd, 7, &forever()).await;
        let t0 = ssd_dma_fw_embassy::time::now_ns();
        assert_eq!(
            ssd.cp_execute(7, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await,
            Err(NvmeStatus::INTERNAL_ERROR)
        );
        let took = (ssd_dma_fw_embassy::time::now_ns() - t0) / 1000;
        assert!(took >= CP_MAX_STEPS * CP_STEP_NS / 1000, "{took} us");

        // everything still works and the failures were counted
        assert_eq!(ssd.cp_execute(4, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Err(NvmeStatus::INTERNAL_ERROR));
        ssd.cp_deactivate(ALL).await.unwrap();
        ssd.cp_activate(DP_SUM32 as u16).await.unwrap();
        assert_eq!(ssd.cp_execute(DP_SUM32 as u16, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Ok(0));
        assert!(!ssd.error_log(true).await.unwrap().is_empty());
    });
}

#[test]
fn execute_validation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.cp_activate(DP_SUM32 as u16).await.unwrap();
        async fn ex(ssd: &Ssd, p: u16, sel: RangeSel<'_>) -> Result<u64, NvmeStatus> {
            ssd.cp_execute(p, sel, &[], 0, 0).await
        }
        let ok = RangeSel::Ranges(&[(0, 8)]);

        assert_eq!(ex(&ssd, 1, ok).await, Err(NvmeStatus::PROGRAM_NOT_ACTIVATED)); // device program, inactive
        assert_eq!(ex(&ssd, 6, ok).await, Err(NvmeStatus::NO_PROGRAM));
        assert_eq!(ex(&ssd, 8, ok).await, Err(NvmeStatus::INVALID_PROGRAM_INDEX));
        assert_eq!(ex(&ssd, 3, RangeSel::Set(42)).await, Err(NvmeStatus::INVALID_MEMORY_RANGE_SET_ID));
        let bad_ns = MemRange { mnsid: 1, len: 8, sb: 0 };
        assert_eq!(ex(&ssd, 3, RangeSel::Descs(&[bad_ns])).await, Err(NvmeStatus::INVALID_MEMORY_NAMESPACE));
        assert_eq!(
            ex(&ssd, 3, RangeSel::Ranges(&[(0, 16), (8, 16)])).await,
            Err(NvmeStatus::OVERLAPPING_MEMORY_RANGES)
        );
        assert_eq!(ex(&ssd, 3, RangeSel::Ranges(&[(0, 6)])).await, Err(NvmeStatus::INVALID_FIELD));
        assert_eq!(ex(&ssd, 3, RangeSel::Ranges(&[(SLM_SIZE as u64, 4)])).await, Err(NvmeStatus::INVALID_FIELD));
        let many: Vec<(u64, u32)> = (0..CP_MAX_RANGES as u64 + 1).map(|i| (i * 8, 4)).collect();
        assert_eq!(ex(&ssd, 3, RangeSel::Ranges(&many)).await, Err(NvmeStatus::MAX_MEMORY_RANGES_EXCEEDED));

        // RSID and inline ranges together are invalid; so is a data buffer shorter than the descriptors
        let buf = ssd.host_alloc(4096);
        let both = exec_cdw(3, 1, 1, 32, 0, 0);
        let c = ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, both, buf).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_FIELD);
        let short = exec_cdw(3, 0, 2, 32, 0, 0);
        let c = ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, short, buf).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_FIELD);
        // I/O to the wrong namespace
        let c = ssd.execute_cmd(1, Op::Execute, NSID, exec_cdw(3, 0, 0, 0, 0, 0), buf).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE);
        let c = ssd.execute_cmd(1, Op::Execute, NSID_SLM, exec_cdw(3, 0, 0, 0, 0, 0), buf).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE);
        // and an SLM command to the compute namespace
        let c = ssd.execute_cmd(1, Op::MemFill, NSID_COMPUTE, [0; 16], buf).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE);
        // a DMA fault on the data buffer address is a transfer error, not a crash
        let c = ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, exec_cdw(3, 0, 1, 32, 0, 0), 0x10).await.unwrap();
        assert_eq!(c.status, Status::DmaError);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn in_use_resources_cannot_change_while_a_program_runs() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, 4, &forever()).await; // runs for the full step budget (~40 ms)
        let set = ssd.cp_create_range_set(&[(0, 8)]).await.unwrap();
        let ex = async { ssd.cp_execute(4, RangeSel::Set(set), &[], 0, 0).await };
        let admin = async {
            embassy_time::Timer::after_millis(5).await;
            assert_eq!(ssd.cp_delete_range_set(set).await.unwrap_err(), NvmeStatus::MEMORY_RANGE_SET_IN_USE);
            assert_eq!(ssd.cp_delete_range_set(ALL).await.unwrap_err(), NvmeStatus::MEMORY_RANGE_SET_IN_USE);
            assert_eq!(ssd.cp_deactivate(4).await.unwrap_err(), NvmeStatus::PROGRAM_IN_USE);
            assert_eq!(ssd.cp_deactivate(ALL).await.unwrap_err(), NvmeStatus::PROGRAM_IN_USE);
            assert_eq!(ssd.cp_unload_program(4).await.unwrap_err(), NvmeStatus::PROGRAM_IN_USE);
            // other programs and sets are not affected
            assert!(ssd.cp_create_range_set(&[(64, 8)]).await.is_ok());
        };
        let (r, ()) = join(ex, admin).await;
        assert_eq!(r, Err(NvmeStatus::INTERNAL_ERROR));
        // finished: everything may change again
        ssd.cp_deactivate(4).await.unwrap();
        ssd.cp_delete_range_set(set).await.unwrap();
        ssd.cp_unload_program(4).await.unwrap();
    });
}

// ---- Subsystem Local Memory ------------------------------------------------------------------------------------------

#[test]
fn slm_read_write_fill() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // starts zeroed
        assert!(ssd.slm_read(0, 4096).await.unwrap().iter().all(|&b| b == 0));
        let d = pattern(4096, 7);
        ssd.slm_write(8192, &d).await.unwrap();
        assert_eq!(ssd.slm_read(8192, 4096).await.unwrap(), d);
        assert_eq!(ssd.slm_read(8192 + 100, 8).await.unwrap(), d[100..108].to_vec());
        // last bytes of the memory
        ssd.slm_write(SLM_SIZE as u64 - 8, &[1, 2, 3, 4, 5, 6, 7, 8]).await.unwrap();
        assert_eq!(ssd.slm_read(SLM_SIZE as u64 - 8, 8).await.unwrap(), vec![1, 2, 3, 4, 5, 6, 7, 8]);
        // the maximum transfer
        let big = pattern(SLM_MAX_XFER, 9);
        ssd.slm_write(0, &big).await.unwrap();
        assert_eq!(ssd.slm_read(0, SLM_MAX_XFER).await.unwrap(), big);

        // fill zeroes exactly the range
        ssd.slm_fill(16, 32).await.unwrap();
        let m = ssd.slm_read(0, 64).await.unwrap();
        assert_eq!(&m[..16], &big[..16]);
        assert!(m[16..48].iter().all(|&b| b == 0));
        assert_eq!(&m[48..], &big[48..64]);

        // fill with a pattern: repeated little endian through the range, the rest untouched
        ssd.slm_fill_pattern(64, 20, 0x4433_2211).await.unwrap();
        let m = ssd.slm_read(60, 28).await.unwrap();
        assert_eq!(&m[..4], &big[60..64]);
        assert_eq!(&m[4..24], &[0x11, 0x22, 0x33, 0x44].repeat(5)[..]);
        assert_eq!(&m[24..], &big[84..88]);
        // longer than one command may move
        assert_eq!(ssd.slm_fill(0, SLM_MAX_XFER + 4).await.unwrap_err(), NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED);
        for op in [Op::MemRead, Op::MemWrite] {
            let mut c = [0u32; 16];
            c[12] = SLM_MAX_XFER as u32 + 4;
            let r = ssd.execute_cmd(1, op, NSID_SLM, c, ssd.host_alloc(SLM_MAX_XFER)).await.unwrap();
            assert_eq!(r.status.to_nvme(), NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED);
        }

        // errors: alignment, size, bounds
        for (sb, len) in [(2u64, 8usize), (0, 6), (0, 0), (SLM_SIZE as u64 - 4, 8), (SLM_SIZE as u64, 4)] {
            assert_eq!(ssd.slm_read(sb, len).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "{sb} {len}");
            assert_eq!(ssd.slm_fill(sb, len).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "{sb} {len}");
        }
        assert_eq!(ssd.slm_write(0, &[1, 2, 3]).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.slm_write(SLM_SIZE as u64 - 4, &[0; 8]).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        // a failed write changes nothing
        assert_eq!(ssd.slm_read(SLM_SIZE as u64 - 8, 8).await.unwrap(), vec![1, 2, 3, 4, 5, 6, 7, 8]);
        // SLM commands to the NVM namespace are rejected, as is the wrong opcode for a namespace
        let c = ssd.execute_cmd(1, Op::MemRead, NSID, [0; 16], 0).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE);
    });
}

#[test]
fn slm_copy() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let d = pattern(1024, 3);
        ssd.slm_write(0, &d).await.unwrap();
        // gather three source ranges into consecutive destination bytes
        ssd.slm_copy(4096, &[(0, 64), (512, 128), (100, 8)]).await.unwrap();
        let mut want = d[0..64].to_vec();
        want.extend_from_slice(&d[512..640]);
        want.extend_from_slice(&d[100..108]);
        assert_eq!(ssd.slm_read(4096, want.len()).await.unwrap(), want);
        // source is untouched
        assert_eq!(ssd.slm_read(0, 1024).await.unwrap(), d);

        // errors
        assert_eq!(ssd.slm_copy(0, &[(32, 64)]).await.unwrap_err(), NvmeStatus::OVERLAPPING_IO_RANGE);
        assert_eq!(ssd.slm_copy(2, &[(0, 8)]).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.slm_copy(4096, &[(0, 6)]).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(
            ssd.slm_copy(4096, &[(SLM_SIZE as u64 - 4, 8)]).await.unwrap_err(),
            NvmeStatus::INVALID_FIELD
        );
        assert_eq!(
            ssd.slm_copy(SLM_SIZE as u64 - 4, &[(0, 8)]).await.unwrap_err(),
            NvmeStatus::INVALID_FIELD
        ); // destination beyond the memory
        assert_eq!(ssd.slm_copy_fmt(4096, &[(0, 8)], 0, None).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // DESFMT
        assert_eq!(ssd.slm_copy_fmt(4096, &[(0, 8)], 4, Some(16)).await.unwrap_err(), NvmeStatus::INVALID_FIELD); // LEN != sum
        let many: Vec<(u64, u32)> = (0..SLM_MAX_COPY_RANGES as u64 + 1).map(|i| (i * 8, 4)).collect();
        assert_eq!(ssd.slm_copy(8192, &many).await.unwrap_err(), NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED);
        let ok: Vec<(u64, u32)> = many[..SLM_MAX_COPY_RANGES].to_vec();
        assert!(ssd.slm_copy(8192, &ok).await.is_ok());
        // source in another namespace
        let hb = ssd.host_alloc(4096);
        let mut e = [0u8; 32];
        e[0..4].copy_from_slice(&1u32.to_le_bytes()); // NSID 1
        e[16..20].copy_from_slice(&8u32.to_le_bytes());
        ssd.host_copy_in(hb, &e);
        let mut c = [0u32; 16];
        c[2] = 8;
        c[10] = 4096;
        c[12] = 4 << 8;
        let r = ssd.execute_cmd(1, Op::MemCopy, NSID_SLM, c, hb).await.unwrap();
        assert_eq!(r.status.to_nvme(), NvmeStatus::INCOMPATIBLE_NS_OR_FORMAT);
    });
}

// ---- timing ----------------------------------------------------------------------------------------------------------------

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn execution_time_follows_steps_and_the_engine_is_serialised() {
    let ssd = Ssd::new();
    let (b1, b2) = (ssd.host_alloc(SLM_MAX_XFER), ssd.host_alloc(SLM_MAX_XFER));
    run(&ssd, async {
        install(&ssd, 4, &prog_sum_bytes()).await;
        let lat = |n: u32| {
            let ssd = &ssd;
            async move {
                let (rsid, numr, buf) = Ssd::build_exec_buffer(RangeSel::Ranges(&[(0, n)]), &[]);
                let host = ssd.host_alloc(buf.len().max(4));
                ssd.host_copy_in(host, &buf);
                let cdw = exec_cdw(4, rsid, numr, buf.len() as u32, 0, 0);
                let c = ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, cdw, host).await.unwrap();
                assert_eq!(c.status, Status::Success);
                c.latency_ns
            }
        };
        let small = lat(64).await;
        let large = lat(4096).await;
        // 5 steps per byte (jge, ldx, add, add, ja): 4032 more bytes at CP_STEP_NS each
        let extra = large - small;
        let expect = 4032 * 5 * CP_STEP_NS;
        assert!(extra >= expect * 9 / 10 && extra <= expect * 11 / 10, "extra {extra} expect {expect}");
        assert!(small >= CP_SETUP_NS);

        // two commands at once: the second waits for the compute engine
        let one = lat(4096).await;
        let mk = |b: u64| {
            let (rsid, numr, buf) = Ssd::build_exec_buffer(RangeSel::Ranges(&[(0, 4096)]), &[]);
            ssd.host_copy_in(b, &buf);
            exec_cdw(4, rsid, numr, buf.len() as u32, 0, 0)
        };
        let (c1, c2) = (mk(b1), mk(b2));
        let (x, y) = join(
            ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, c1, b1),
            ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, c2, b2),
        )
        .await;
        let (x, y) = (x.unwrap().latency_ns, y.unwrap().latency_ns);
        let (first, second) = (x.min(y), x.max(y));
        assert!(first < one * 12 / 10, "first {first} one {one}");
        assert!(second > one * 17 / 10, "second {second} one {one}"); // ran after the first
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn slm_access_time_scales_with_size() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(SLM_MAX_XFER);
    run(&ssd, async {
        let rd = |n: usize| {
            let ssd = &ssd;
            async move {
                let mut c = [0u32; 16];
                c[12] = n as u32;
                ssd.execute_cmd(1, Op::MemRead, NSID_SLM, c, hb).await.unwrap().latency_ns
            }
        };
        let a = rd(64).await;
        let b = rd(SLM_MAX_XFER).await;
        assert!(b > a + 5_000, "{a} {b}");
        // 64 KiB at 8 GB/s is 8 us on top of the setup time
        assert!(b - a >= 7_000);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn slm_accesses_are_serialised() {
    let ssd = Ssd::new();
    let (b1, b2) = (ssd.host_alloc(SLM_MAX_XFER), ssd.host_alloc(SLM_MAX_XFER));
    run(&ssd, async {
        let mut c = [0u32; 16];
        c[12] = SLM_MAX_XFER as u32;
        let one = ssd.execute_cmd(1, Op::MemRead, NSID_SLM, c, b1).await.unwrap().latency_ns;
        let (x, y) = join(ssd.execute_cmd(1, Op::MemRead, NSID_SLM, c, b1), ssd.execute_cmd(1, Op::MemRead, NSID_SLM, c, b2)).await;
        let (x, y) = (x.unwrap().latency_ns, y.unwrap().latency_ns);
        assert!(x.max(y) > one + 7_000, "the second read waits for the first: {x} {y} one {one}"); // 64 KiB is 8 us on the memory
    });
}

// ---- counters and the shell -----------------------------------------------------------------------------------------------

#[test]
fn counters_and_the_compute_shell_command() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.cs_stats(), CsStats::default());
        ssd.slm_write(0, &pattern(4096, 5)).await.unwrap();
        ssd.slm_read(0, 64).await.unwrap();
        ssd.slm_fill(128, 32).await.unwrap();
        ssd.slm_copy(8192, &[(0, 16), (64, 16)]).await.unwrap();
        assert!(ssd.slm_read(1, 4).await.is_err()); // refused commands are not counted
        ssd.cp_activate(DP_CRC32 as u16).await.unwrap();
        ssd.cp_execute(DP_CRC32 as u16, RangeSel::Ranges(&[(0, 4096)]), &[], 0, 0).await.unwrap();
        // a program that faults is counted as run and as faulted
        // reads beyond the ranges
        install(&ssd, 4, &[ldx(DW, 2, 1, CTX_MEM), mov64_imm(3, 100_000), alu64_reg(ADD, 2, 3), ldx(B, 0, 2, 0), exit()]).await;
        let _ = ssd.cp_execute(4, RangeSel::Ranges(&[(0, 64)]), &[], 0, 0).await;
        let s = ssd.cs_stats();
        assert_eq!((s.slm_writes, s.slm_reads, s.slm_fills, s.slm_copies), (1, 1, 1, 1));
        assert_eq!(s.slm_bytes, 4096 + 64 + 32 + 32);
        assert_eq!(s.executes, 2);
        assert!(s.steps > 0 && s.engine_ns >= 2 * CP_SETUP_NS);
        let out = ssd.shell_exec("compute").await.to_string();
        assert!(out.contains("executes 2"), "{out}");
        assert!(out.contains("1 reads, 1 writes, 1 fills, 1 copies"), "{out}");
        assert!(out.contains("4: downloadable") && out.contains("0: device-defined"), "{out}");
    });
}

// ---- sanitize / power cycle ----------------------------------------------------------------------------------------------------

#[test]
fn sanitize_deletes_downloaded_programs_and_clears_slm() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.cp_activate(DP_SUM32 as u16).await.unwrap();
        install(&ssd, 4, &ret(5)).await;
        let set = ssd.cp_create_range_set(&[(0, 16)]).await.unwrap();
        ssd.slm_write(0, &[0xFF; 64]).await.unwrap();

        assert_eq!(ssd.sanitize_block_erase().await, NvmeStatus::SUCCESS);
        // everything computational is refused while it runs
        let hb = ssd.host_alloc(4096);
        let c = ssd.execute_cmd(1, Op::MemRead, NSID_SLM, { let mut c = [0u32; 16]; c[12] = 8; c }, hb).await.unwrap();
        assert_eq!(c.status, Status::SanitizeInProgress);
        let c = ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, exec_cdw(3, 0, 0, 0, 0, 0), hb).await.unwrap();
        assert_eq!(c.status, Status::SanitizeInProgress);
        assert_eq!(ssd.cp_activate(1).await.unwrap_err(), NvmeStatus::SANITIZE_IN_PROGRESS);
        assert_eq!(ssd.cp_deactivate(1).await.unwrap_err(), NvmeStatus::SANITIZE_IN_PROGRESS);
        assert_eq!(ssd.cp_create_range_set(&[(0, 4)]).await.unwrap_err(), NvmeStatus::SANITIZE_IN_PROGRESS);
        assert_eq!(ssd.cp_delete_range_set(set).await.unwrap_err(), NvmeStatus::SANITIZE_IN_PROGRESS);
        assert_eq!(
            ssd.cp_load_program(5, PTYPE_EBPF, None, &image(&ret(0))).await.unwrap_err(),
            NvmeStatus::SANITIZE_IN_PROGRESS
        );
        // log pages can still be read
        assert!(ssd.cp_program_list().await.is_ok());

        while ssd.sanitize_log().await.unwrap().status() == SSTAT_IN_PROGRESS {
            embassy_time::Timer::after_millis(5).await;
        }
        let pl = ssd.cp_program_list().await.unwrap();
        assert_eq!(pl[4].peocc, PEOCC_EMPTY, "downloaded program deleted");
        assert_eq!(pl[DP_SUM32].peocc, PEOCC_DEVICE);
        assert!(pl[DP_SUM32].act, "device-defined activation is not affected");
        assert!(ssd.slm_read(0, 64).await.unwrap().iter().all(|&b| b == 0), "SLM cleared");
        assert_eq!(ssd.cp_range_set_list(true).await.unwrap().len(), 2, "range sets are not affected");
        assert_eq!(ssd.cp_execute(DP_SUM32 as u16, RangeSel::Set(set), &[], 0, 0).await, Ok(0));
        // the program slot is reusable
        install(&ssd, 4, &ret(6)).await;
        assert_eq!(ssd.cp_execute(4, RangeSel::Set(set), &[], 0, 0).await, Ok(6));
    });
}

/// A Sanitize that starts while a program is running deletes the program under it: the Execute still completes and the slot is clean afterwards.
#[test]
fn sanitize_while_a_program_runs() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, 4, &prog_sum_bytes()).await;
        let set = ssd.cp_create_range_set(&[(0, 4096)]).await.unwrap();
        let hb = ssd.host_alloc(4096);
        let (rsid, numr, buf) = Ssd::build_exec_buffer(RangeSel::Set(set), &[]);
        ssd.host_copy_in(hb, &buf);
        let cdw = exec_cdw(4, rsid, numr, buf.len() as u32, 0, 0);
        let exec = ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, cdw, hb);
        let san = async {
            embassy_time::Timer::after_micros(100).await; // the program takes about 400 us
            ssd.sanitize_block_erase().await
        };
        let (c, s) = join(exec, san).await;
        assert_eq!(s, NvmeStatus::SUCCESS);
        let _ = c.unwrap(); // success or not, it completed
        while ssd.sanitize_log().await.unwrap().status() == SSTAT_IN_PROGRESS {
            embassy_time::Timer::after_millis(5).await;
        }
        let pl = ssd.cp_program_list().await.unwrap();
        assert_eq!(pl[4].peocc, PEOCC_EMPTY);
        // the slot and the range set are usable and no use count is left behind
        install(&ssd, 4, &ret(3)).await;
        assert_eq!(ssd.cp_execute(4, RangeSel::Set(set), &[], 0, 0).await, Ok(3));
        ssd.cp_deactivate(4).await.unwrap();
        ssd.cp_unload_program(4).await.unwrap();
        ssd.cp_delete_range_set(set).await.unwrap();
    });
}

#[test]
fn power_cycle_loses_all_computational_state() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, 4, &ret(0)).await;
        ssd.cp_activate(0).await.unwrap();
        ssd.cp_create_range_set(&[(0, 16)]).await.unwrap();
        ssd.slm_write(0, &[0x77; 16]).await.unwrap();
    });
    let ssd = ssd.power_cycle();
    run(&ssd, async {
        let pl = ssd.cp_program_list().await.unwrap();
        assert!(pl.iter().all(|p| !p.act));
        assert_eq!(pl[4].peocc, PEOCC_EMPTY);
        assert_eq!(pl[0].peocc, PEOCC_DEVICE);
        assert_eq!(ssd.cp_range_set_list(true).await.unwrap(), vec![(0, vec![])]);
        assert!(ssd.slm_read(0, 16).await.unwrap().iter().all(|&b| b == 0));
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]); // still the same drive
    });
}

// ---- concurrency with the NVM command set -------------------------------------------------------------------------------------

#[test]
fn compute_runs_alongside_normal_io() {
    let ssd = Ssd::new();
    let hb = ssd.host_alloc(8 * PAGE_SIZE);
    run(&ssd, async {
        ssd.cp_activate(DP_CRC32 as u16).await.unwrap();
        let data = pattern(4096, 99);
        ssd.slm_write(0, &data).await.unwrap();
        let io = async {
            for i in 0..20u64 {
                ssd.host_fill(hb, 8 * PAGE_SIZE, i as u8 + 1);
                assert_eq!(ssd.write(i * 8, 8, hb).await, Status::Success);
            }
            assert_eq!(ssd.flush().await, Status::Success);
        };
        let cp = async {
            for _ in 0..20 {
                assert_eq!(
                    ssd.cp_execute(DP_CRC32 as u16, RangeSel::Ranges(&[(0, 4096)]), &[], 0, 0).await,
                    Ok(crc32(&data) as u64)
                );
            }
        };
        join(io, cp).await;
        // the NVM data is intact
        ssd.host_fill(hb, 8 * PAGE_SIZE, 0);
        assert_eq!(ssd.read(8 * 7, 8, hb).await, Status::Success);
        assert!(ssd.host_copy_out(hb, 8 * PAGE_SIZE).iter().all(|&b| b == 8));
        // SMART counted only NVM host commands
        let s = ssd.smart_log(true).await.unwrap();
        assert_eq!(s.host_write_cmds, 20);
    });
}

// ---- asynchronous completion and Abort ---------------------------------------------------------

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn long_programs_do_not_hold_the_workers() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, 4, &forever()).await; // ~40 ms each, one after the other on the single compute engine
        let buf = ssd.host_alloc(4096);
        let cdw = exec_cdw(4, 0, 0, 0, 0, 0);
        let n = SSD_NUM_CTX + 2; // more programs than workers
        let tickets: Vec<_> = (0..n).map(|_| ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, cdw, buf).unwrap()).collect();
        // NVM I/O is not stuck behind them
        let t0 = ssd_dma_fw_embassy::time::now_ns();
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        assert_eq!(ssd.read(0, 1, hb).await, Status::Success);
        let took = ssd_dma_fw_embassy::time::now_ns() - t0;
        assert!(took < 5_000_000, "NVM I/O took {took} ns while programs ran");
        // each program completes (with Internal Error: the endless loop hits the step limit) at its turn on the engine
        let mut last = 0;
        for t in tickets {
            let c = ssd.wait(t).await;
            assert_eq!(c.status.to_nvme(), NvmeStatus::INTERNAL_ERROR);
            assert!(c.latency_ns >= last, "completions in engine order");
            last = c.latency_ns;
        }
        assert!(last > 30_000_000 * n as u64, "the engine serialises the programs: last latency {last}");
        assert_eq!(ssd.cs_stats().executes, n as u64);
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn abort_cancels_an_execute_on_the_engine() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, 4, &forever()).await;
        let buf = ssd.host_alloc(4096);
        let cdw = exec_cdw(4, 0, 0, 0, 0, 0);
        let a = ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, cdw, buf).unwrap();
        let b = ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, cdw, buf).unwrap();
        embassy_time::Timer::after_millis(1).await;
        // the second one is queued behind the first on the engine
        let r = ssd.abort(1, b.0).await;
        assert!(r.status.is_success() && r.dw0 & 1 == 0, "aborted: {r:?}");
        let cb = ssd.wait(b).await;
        assert_eq!(cb.status.to_nvme(), NvmeStatus::ABORT_REQUESTED);
        assert!(cb.latency_ns < 5_000_000, "completed at once: {}", cb.latency_ns);
        // the engine was given back: a new program starts when the first ends, not after the aborted one
        let c = ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, cdw, buf).unwrap();
        let ca = ssd.wait(a).await;
        let cc = ssd.wait(c).await;
        assert!(cc.latency_ns < ca.latency_ns + 60_000_000, "{} vs {}", cc.latency_ns, ca.latency_ns);
        // a command that has completed (or never existed) is not aborted
        let r = ssd.abort(1, a.0).await;
        assert!(r.status.is_success() && r.dw0 & 1 == 1);
        // no use count is left behind
        ssd.cp_deactivate(4).await.unwrap();
        ssd.cp_unload_program(4).await.unwrap();
    });
}

// ---- I/O command set profile (FID 19h) -------------------------------------------------------------

async fn set_profile(ssd: &Ssd, idx: u32) -> NvmeStatus {
    ssd.admin(AdminCmd::set_features(0x19, idx, false)).await.status
}

#[test]
fn the_io_command_set_profile_enables_and_disables_command_sets() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        // combination 1: everything but the computational sets
        assert_eq!(set_profile(&ssd, 1).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 4, 5], "compute and SLM namespaces are gone");
        assert_eq!(ssd.identify_io_ns_list(CSI_COMPUTE, 0).await.unwrap(), Vec::<u32>::new());
        let c = ssd.execute_cmd(1, Op::Execute, NSID_COMPUTE, exec_cdw(0, 0, 0, 0, 0, 0), 0).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE);
        let c = ssd.execute_cmd(1, Op::MemFill, NSID_SLM, [0; 16], 0).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE);
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success, "NVM is unaffected");
        // the last combination: NVM alone
        let last = ssd_dma_fw_embassy::idlists::combinations().1 as u32 - 1;
        assert_eq!(set_profile(&ssd, last).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1]);
        // an index the controller does not have
        assert_eq!(set_profile(&ssd, last + 1).await, NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.admin(AdminCmd::get_features(0x19, 0)).await.dw0, last);
        // back to everything
        assert_eq!(set_profile(&ssd, 0).await, NvmeStatus::SUCCESS);
        assert_eq!(ssd.identify_ns_list(0).await.unwrap(), vec![1, 2, 3, 4, 5]);
        ssd.slm_write(0, &[1, 2, 3, 4]).await.unwrap();
    });
}

// ---- arbitration of Execute across queues, and the compute namespaces shared by controllers -------------------------------------------------

/// An Execute of the built-in sum program over `n` bytes of the SLM: its length on the engine is proportional to `n`.
fn exec_of(ssd: &Ssd, n: u32) -> ([u32; 16], u64) {
    let (rsid, numr, buf) = Ssd::build_exec_buffer(RangeSel::Ranges(&[(0, n)]), &[]);
    let host = ssd.host_alloc(buf.len().max(4));
    ssd.host_copy_in(host, &buf);
    (exec_cdw(4, rsid, numr, buf.len() as u32, 0, 0), host)
}

async fn queue(ssd: &Ssd, q: u16, prio: u8) {
    ssd.create_io_queue_pair_prio(q, 16, prio).await.unwrap();
}

/// Submit one Execute per entry of `plan` (queue ids, in this order, all at once) and return each one's latency.
async fn run_plan(ssd: &Ssd, plan: &[u16], n: u32) -> Vec<u64> {
    let tickets: Vec<_> = plan
        .iter()
        .map(|&q| {
            let (cdw, host) = exec_of(ssd, n);
            ssd.submit_cmd(q, Op::Execute, NSID_COMPUTE, cdw, host).unwrap()
        })
        .collect();
    let mut out = Vec::new();
    for t in tickets {
        let c = ssd.wait(t).await;
        assert_eq!(c.status, Status::Success);
        out.push(c.latency_ns);
    }
    out
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn execute_commands_of_different_queues_take_turns_on_the_engine() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, 4, &prog_sum_bytes()).await;
        queue(&ssd, 2, 0).await;
        // queue 1 fills the engine's backlog first; queue 2's single Execute comes after all of them but is not made to wait for all of them
        let lat = run_plan(&ssd, &[1, 1, 1, 1, 2], 2048).await;
        let q2 = lat[4];
        assert!(lat[0] < q2 && q2 < lat[1], "round robin: queue 2's program goes after the one running, not after the whole backlog of queue 1 ({lat:?})");
        assert!(lat[1] < lat[2] && lat[2] < lat[3], "queue 1's own programs stay in order ({lat:?})");
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn weighted_round_robin_puts_a_high_priority_queue_ahead_of_a_low_one_and_urgent_first() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.ctrl_disable().await.unwrap();
        let asq = ssd.host_alloc(8 * 64);
        let acq = ssd.host_alloc(8 * 16);
        ssd.ctrl_enable_ams(1, 8, asq, acq).await.unwrap();
        install(&ssd, 4, &prog_sum_bytes()).await;
        for (q, p) in [(1u16, 3u8), (2, 1), (3, 0)] {
            queue(&ssd, q, p).await; // low, high, urgent
        }
        assert!(ssd.set_feature(FID_ARBITRATION, 3 << 24 | 1 << 16).await.status.is_success());
        // queue 1 (default class) first, then a queue of the high class, then the urgent one
        let lat = run_plan(&ssd, &[1, 1, 1, 2, 3], 2048).await;
        assert!(lat[4] < lat[3], "urgent before high ({lat:?})");
        assert!(lat[3] < lat[2], "high before the rest of queue 1 ({lat:?})");
    });
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn an_aborted_execute_that_has_not_started_gives_its_time_to_the_others() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, 4, &prog_sum_bytes()).await;
        queue(&ssd, 2, 0).await;
        let one = run_plan(&ssd, &[1], 2048).await[0];
        embassy_time::Timer::after_millis(5).await;
        let (c1, h1) = exec_of(&ssd, 2048);
        let (c2, h2) = exec_of(&ssd, 2048);
        let (c3, h3) = exec_of(&ssd, 2048);
        let t1 = ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, c1, h1).unwrap();
        let t2 = ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, c2, h2).unwrap();
        let t3 = ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, c3, h3).unwrap();
        embassy_time::Timer::after_micros(20).await;
        let cid = t2.0;
        let a = ssd.admin(AdminCmd::abort(1, cid)).await;
        assert!(a.status.is_success());
        let (x, y, z) = (ssd.wait(t1).await, ssd.wait(t2).await, ssd.wait(t3).await);
        assert_eq!(y.status, Status::Other(NvmeStatus::ABORT_REQUESTED));
        assert_eq!((x.status, z.status), (Status::Success, Status::Success));
        assert!(z.latency_ns < one * 25 / 10, "the third did not wait for the aborted one: {} vs one {one}", z.latency_ns);
    });
}

#[cfg(test)]
mod shared {
    use super::*;
    use embassy_futures::select::{select, Either};
    use ssd_dma_fw_embassy::sim;

    fn run2<R>(a: &Ssd, b: &Ssd, body: impl core::future::Future<Output = R>) -> R {
        sim::run(async {
            match select(select(a.firmware(), b.firmware()), body).await {
                Either::First(_) => unreachable!(),
                Either::Second(v) => v,
            }
        })
    }

    #[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
    #[test]
    fn the_compute_and_slm_namespaces_are_one_for_all_controllers() {
        let a = Ssd::new();
        let b = a.add_controller().expect("a second controller");
        run2(&a, &b, async {
            install(&a, 4, &prog_sum_bytes()).await; // loaded through A, run through B
            a.slm_write(0, &[7u8; 64]).await.unwrap();
            assert_eq!(b.slm_read(0, 64).await.unwrap(), vec![7u8; 64], "the SLM written through A reads through B");
            b.slm_fill(0, 32).await.unwrap();
            assert_eq!(a.slm_read(0, 64).await.unwrap()[..32], [0u8; 32][..]);
            // the program through B sums what A wrote: the same memory
            a.slm_write(0, &[1u8; 16]).await.unwrap();
            let s = b.cp_execute(4, RangeSel::Ranges(&[(0, 16)]), &[], 0, 0).await.unwrap();
            assert_eq!(s, 16);
            // one engine: the two controllers' programs queue behind each other
            let (c1, h1) = exec_of(&a, 2048);
            let (c2, h2) = exec_of(&b, 2048);
            let one = a.execute_cmd(1, Op::Execute, NSID_COMPUTE, c1, h1).await.unwrap().latency_ns;
            embassy_time::Timer::after_millis(5).await;
            let (x, y) = embassy_futures::join::join(a.execute_cmd(1, Op::Execute, NSID_COMPUTE, c1, h1), b.execute_cmd(1, Op::Execute, NSID_COMPUTE, c2, h2)).await;
            let (x, y) = (x.unwrap().latency_ns, y.unwrap().latency_ns);
            assert!(x.min(y) < one * 12 / 10 && x.max(y) > one * 17 / 10, "{x} {y} one {one}");
        });
    }
}
