//! Computational Programs (CSI 04h) and Subsystem Local Memory (CSI 03h)
//! command set tests: discovery, program life cycle, memory range sets,
//! Execute Program (device-defined and downloaded programs), SLM commands,
//! timing, sanitize / power-cycle semantics, version gating.
//!
//! Run:  cargo test --release --features sim --test compute_tests


use embassy_futures::join::join;
use nvme_rs::compute::*;
use nvme_rs::config::*;
use nvme_rs::ebpf::asm::*;
use nvme_rs::ebpf::Insn;
use nvme_rs::nvme::*;
use nvme_rs::slm::*;
use nvme_rs::{AdminCmd, Op, Ssd, Status};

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

/// Wait until `n` Execute completions are queued on the (held) compute engine.
async fn queued(ssd: &Ssd, n: usize) {
    for _ in 0..10_000 {
        if ssd.cs_queue().len() >= n {
            return;
        }
        embassy_futures::yield_now().await;
    }
    panic!("{} of {n} Execute commands queued", ssd.cs_queue().len());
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
    assert_eq!(id.mcmcl, SLM_MAX_XFER as u64);
    assert_eq!(&b[0..8], &(SLM_SIZE as u64).to_le_bytes());
    assert_eq!(b[527] & 0x80, 0x80); // format 0 descriptor VAL = bit 127

    assert_eq!(parse_cs_identify_controller(&build_cs_identify_controller()), 0x0001_0200);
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
    // every compiled-in runtime, eBPF first (WebAssembly too with `cs-wasm`)
    assert_eq!(parse_program_types(&t), nvme_rs::runtime::RUNTIMES.iter().map(|&(t, info)| (t, 0, info)).collect::<Vec<_>>());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
        assert_eq!(ssd.cs_spec_version(CSI_COMPUTE).await.unwrap(), 0x0001_0200);
        assert_eq!(ssd.cs_spec_version(CSI_SLM).await.unwrap(), SLM_SPEC_VERSION);
        assert_eq!(ssd.cs_spec_version(9).await.unwrap_err(), NvmeStatus::INVALID_FIELD);

        // the NVM namespace still works exactly as before
        assert_eq!(ssd.identify_namespace(NSID).await.unwrap().nsze, LOGICAL_BLOCKS as u64);
    });
}

#[test]
fn nothing_exists_before_nvme_2_0() {
    let ssd = common::with_kv_zns(Ssd::with_version(NvmeVersion::V1_4));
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
        let ssd = common::with_kv_zns(Ssd::with_version(v));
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
    let ssd = common::with_kv_zns(Ssd::new());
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
        assert_eq!(ssd.cp_program_types().await.unwrap(), nvme_rs::runtime::RUNTIMES.iter().map(|&(t, info)| (t, 0, info)).collect::<Vec<_>>());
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
    let ssd = common::with_kv_zns(Ssd::with_version(NvmeVersion::V1_4));
    run(&ssd, async {
        assert_eq!(ssd.commands_effects_csi(CSI_COMPUTE).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        let (a, _) = ssd.commands_effects_csi(CSI_NVM).await.unwrap();
        assert!(!a.iter().any(|e| e.0 == OP_LOAD_PROGRAM));
    });
}

// ---- program life cycle -----------------------------------------------------------------------------

#[test]
fn program_lifecycle_chunked_load() {
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
        // endless loop: stopped by the step limit
        install(&ssd, 7, &forever()).await;
        let before = ssd.cs_stats();
        assert_eq!((before.faults, before.runaways), (2, 0), "the two bad accesses are faults, not runaways");
        let s0 = before.steps;
        assert_eq!(
            ssd.cp_execute(7, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await,
            Err(NvmeStatus::INTERNAL_ERROR)
        );
        assert!(ssd.cs_stats().steps - s0 >= CP_MAX_STEPS, "it ran up to the limit");
        assert_eq!((ssd.cs_stats().faults, ssd.cs_stats().runaways), (3, 1), "the endless loop is counted as a runaway");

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
    let ssd = common::with_kv_zns(Ssd::new());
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

#[test]
fn in_use_resources_cannot_change_while_a_program_runs() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        install(&ssd, 4, &forever()).await;
        let set = ssd.cp_create_range_set(&[(0, 8)]).await.unwrap();
        ssd.cs_hold_engine(true); // the Execute stays "running" until its completion is posted
        let ex = async { ssd.cp_execute(4, RangeSel::Set(set), &[], 0, 0).await };
        let admin = async {
            queued(&ssd, 1).await;
            assert_eq!(ssd.cp_delete_range_set(set).await.unwrap_err(), NvmeStatus::MEMORY_RANGE_SET_IN_USE);
            assert_eq!(ssd.cp_delete_range_set(ALL).await.unwrap_err(), NvmeStatus::MEMORY_RANGE_SET_IN_USE);
            assert_eq!(ssd.cp_deactivate(4).await.unwrap_err(), NvmeStatus::PROGRAM_IN_USE);
            assert_eq!(ssd.cp_deactivate(ALL).await.unwrap_err(), NvmeStatus::PROGRAM_IN_USE);
            assert_eq!(ssd.cp_unload_program(4).await.unwrap_err(), NvmeStatus::PROGRAM_IN_USE);
            // other programs and sets are not affected
            assert!(ssd.cp_create_range_set(&[(64, 8)]).await.is_ok());
            ssd.cs_hold_engine(false);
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
    let ssd = common::with_kv_zns(Ssd::new());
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

        // Fill writes zeros whatever CDW13 holds (SLM 1.2 section 3.2.2: CDW13 is reserved), the rest untouched
        let mut c = [0u32; 16];
        (c[10], c[12], c[13]) = (64, 20, 0x4433_2211);
        assert_eq!(ssd.execute_cmd(1, Op::MemFill, NSID_SLM, c, 0).await.unwrap().status, Status::Success);
        let m = ssd.slm_read(60, 28).await.unwrap();
        assert_eq!(&m[..4], &big[60..64]);
        assert!(m[4..24].iter().all(|&b| b == 0));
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
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        // the formats must be enabled in Host Behavior Support first (SLM 1.2 section 3.2.1)
        assert_eq!(ssd.slm_copy(4096, &[(0, 8)]).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        ssd.slm_enable_copy_formats().await.unwrap();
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
        // a namespace that is not memory: Invalid Namespace or Format, the code SLM 1.2 recommends
        assert_eq!(r.status.to_nvme(), NvmeStatus::INVALID_NAMESPACE);
    });
}

// ---- timing ----------------------------------------------------------------------------------------------------------------




// ---- counters and the shell -----------------------------------------------------------------------------------------------

#[test]
fn counters_and_the_compute_shell_command() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.slm_enable_copy_formats().await.unwrap();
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
        let m = ssd.slm_stats();
        assert_eq!((m.writes, m.reads, m.fills, m.copies, m.faults), (1, 1, 1, 1, 0));
        assert_eq!(m.bytes, 4096 + 64 + 32 + 32);
        let s = ssd.cs_stats();
        assert_eq!(s.executes, 2);
        assert!(s.steps > 0);
        let out = ssd.shell_exec("compute").await.to_string();
        assert!(out.contains("executes 2"), "{out}");
        assert!(out.contains(&format!("engine: {ENGINE_BACKEND}")), "{out}");
        assert!(out.contains("local memory 256 KiB, ram backend"), "{out}");
        let out = ssd.shell_exec("slm").await.to_string();
        assert!(out.contains("1 reads, 1 writes, 1 fills, 1 copies"), "{out}");
        let out = ssd.shell_exec("compute").await.to_string();
        assert!(out.contains("4: downloadable") && out.contains("0: device-defined"), "{out}");
    });
}

// ---- sanitize / power cycle ----------------------------------------------------------------------------------------------------

#[test]
fn sanitize_deletes_downloaded_programs_and_clears_slm() {
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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
    let ssd = common::with_kv_zns(Ssd::new());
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

#[test]
fn long_programs_do_not_hold_the_workers() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        install(&ssd, 4, &forever()).await;
        let buf = ssd.host_alloc(4096);
        let cdw = exec_cdw(4, 0, 0, 0, 0, 0);
        ssd.cs_hold_engine(true);
        let n = SSD_NUM_CTX + 2; // more programs than workers
        let tickets: Vec<_> = (0..n).map(|_| ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, cdw, buf).unwrap()).collect();
        queued(&ssd, n).await;
        // every worker is free again: NVM I/O is not stuck behind the queued completions
        let hb = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.write(0, 1, hb).await, Status::Success);
        assert_eq!(ssd.read(0, 1, hb).await, Status::Success);
        let order: Vec<u16> = ssd.cs_queue().iter().map(|q| q.2).collect();
        assert_eq!(order, tickets.iter().map(|t| t.0).collect::<Vec<_>>(), "one queue: its programs in order");
        ssd.cs_hold_engine(false);
        // each completes (with Internal Error: the endless loop hits the step limit)
        for t in tickets {
            assert_eq!(ssd.wait(t).await.status.to_nvme(), NvmeStatus::INTERNAL_ERROR);
        }
        assert_eq!(ssd.cs_stats().executes, n as u64);
        assert!(ssd.cs_queue().is_empty());
    });
}

#[test]
fn abort_cancels_an_execute_on_the_engine() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        install(&ssd, 4, &forever()).await;
        let buf = ssd.host_alloc(4096);
        let cdw = exec_cdw(4, 0, 0, 0, 0, 0);
        ssd.cs_hold_engine(true);
        let a = ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, cdw, buf).unwrap();
        let b = ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, cdw, buf).unwrap();
        queued(&ssd, 2).await;
        // the second one is queued behind the first on the engine
        let r = ssd.abort(1, b.0).await;
        assert!(r.status.is_success() && r.dw0 & 1 == 0, "aborted: {r:?}");
        let cb = ssd.wait(b).await; // completes at once, though the engine is held
        assert_eq!(cb.status.to_nvme(), NvmeStatus::ABORT_REQUESTED);
        assert_eq!(ssd.cs_queue().iter().map(|q| q.2).collect::<Vec<_>>(), vec![a.0], "only the first is left");
        ssd.cs_hold_engine(false);
        assert_eq!(ssd.wait(a).await.status.to_nvme(), NvmeStatus::INTERNAL_ERROR);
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
    let ssd = common::with_kv_zns(Ssd::new());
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
        let last = nvme_rs::idlists::combinations().1 as u32 - 1;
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

/// Submit one Execute per entry of `plan` (queue ids, in this order, all at once) with the engine held; return the queue ids in the
/// order the engine will post the completions, then let them complete.
async fn run_plan(ssd: &Ssd, plan: &[u16], n: u32) -> Vec<u16> {
    ssd.cs_hold_engine(true);
    let tickets: Vec<_> = plan
        .iter()
        .map(|&q| {
            let (cdw, host) = exec_of(ssd, n);
            ssd.submit_cmd(q, Op::Execute, NSID_COMPUTE, cdw, host).unwrap()
        })
        .collect();
    queued(ssd, plan.len()).await;
    let order = ssd.cs_queue().iter().map(|q| q.1).collect();
    ssd.cs_hold_engine(false);
    for t in tickets {
        assert_eq!(ssd.wait(t).await.status, Status::Success);
    }
    order
}

#[test]
fn execute_commands_of_different_queues_take_turns_on_the_engine() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        install(&ssd, 4, &prog_sum_bytes()).await;
        queue(&ssd, 2, 0).await;
        // queue 1 fills the engine's backlog first; queue 2's single Execute comes after all of them but is not made to wait for all of them,
        // and queue 1's own programs stay in order
        assert_eq!(run_plan(&ssd, &[1, 1, 1, 1, 2], 2048).await, vec![1, 2, 1, 1, 1]);
    });
}

#[test]
fn weighted_round_robin_puts_a_high_priority_queue_ahead_of_a_low_one_and_urgent_first() {
    let ssd = common::with_kv_zns(Ssd::new());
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
        // urgent first, then high, then the low queue
        assert_eq!(run_plan(&ssd, &[1, 1, 1, 2, 3], 2048).await, vec![3, 2, 1, 1, 1]);
    });
}

#[test]
fn an_aborted_execute_leaves_the_others_in_order() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        install(&ssd, 4, &prog_sum_bytes()).await;
        ssd.cs_hold_engine(true);
        let t: Vec<_> = (0..3)
            .map(|_| {
                let (c, h) = exec_of(&ssd, 2048);
                ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, c, h).unwrap()
            })
            .collect();
        queued(&ssd, 3).await;
        assert!(ssd.admin(AdminCmd::abort(1, t[1].0)).await.status.is_success());
        assert_eq!(ssd.wait(t[1]).await.status, Status::Other(NvmeStatus::ABORT_REQUESTED));
        assert_eq!(ssd.cs_queue().iter().map(|q| q.2).collect::<Vec<_>>(), vec![t[0].0, t[2].0]);
        ssd.cs_hold_engine(false);
        assert_eq!((ssd.wait(t[0]).await.status, ssd.wait(t[2]).await.status), (Status::Success, Status::Success));
    });
}

#[cfg(test)]
mod shared {
    use super::*;
    use embassy_futures::select::{select, Either};
    use nvme_rs::sim;

    fn run2<R>(a: &Ssd, b: &Ssd, body: impl core::future::Future<Output = R>) -> R {
        sim::run(async {
            match select(select(a.firmware(), b.firmware()), body).await {
                Either::First(_) => unreachable!(),
                Either::Second(v) => v,
            }
        })
    }

    #[test]
    fn the_compute_and_slm_namespaces_are_one_for_all_controllers() {
        let a = common::with_kv_zns(Ssd::new());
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
            a.cs_hold_engine(true);
            let (ta, tb) = (a.submit_cmd(1, Op::Execute, NSID_COMPUTE, c1, h1).unwrap(), b.submit_cmd(1, Op::Execute, NSID_COMPUTE, c2, h2).unwrap());
            queued(&a, 2).await;
            let q = b.cs_queue();
            assert_eq!(q.len(), 2, "one queue, seen through either controller");
            assert_ne!(q[0].0, q[1].0, "one from each controller");
            a.cs_hold_engine(false);
            assert_eq!((a.wait(ta).await.status, b.wait(tb).await.status), (Status::Success, Status::Success));
        });
    }
}

// ---- the runtime trait --------------------------------------------------------------------

/// The compute engine reaches eBPF only through `ProgramRuntime`: the registry, load, and run, and the Program Types log follows the
/// registry.
#[test]
fn programs_run_through_the_runtime_trait() {
    use nvme_rs::runtime::{self, Ebpf, ExecCtx, Loaded, ProgramRuntime, RunFault, RUNTIMES};
    assert_eq!(RUNTIMES[0], (PTYPE_EBPF, 1));
    #[cfg(feature = "cs-wasm")]
    assert_eq!(RUNTIMES[1..], [(PTYPE_WASM, 1)]);
    #[cfg(not(feature = "cs-wasm"))]
    assert_eq!(RUNTIMES.len(), 1);
    assert!(runtime::supported(PTYPE_EBPF) && !runtime::supported(0x7F));
    let img = encode(&sum_bytes());
    assert!(runtime::load(0x7F, &img).is_none(), "no runtime for the type");
    assert!(runtime::load(PTYPE_EBPF, &img[..12]).is_none(), "the runtime rejects a bad image");
    let prog = runtime::load(PTYPE_EBPF, &img).expect("the sample program loads");
    assert!(matches!(prog, Loaded::Ebpf(_)));

    struct Bytes(Vec<u8>);
    impl Mem for Bytes {
        fn len(&self) -> u64 {
            self.0.len() as u64
        }
        fn load(&self, off: u64) -> Option<u8> {
            self.0.get(off as usize).copied()
        }
        fn store(&mut self, off: u64, v: u8) -> bool {
            self.0.get_mut(off as usize).map(|b| *b = v).is_some()
        }
    }
    let ctx = ExecCtx { pdata: &[], p1: 0, p2: 0, time_ns: 0, max_steps: 10_000 };
    let mut mem = Bytes((1..=10).collect());
    let o = runtime::run(&prog, &mut mem, &ctx).expect("a loaded program runs");
    assert_eq!(o.value, Ok(55));
    assert_eq!(Ebpf::run(&Ebpf::load(&img).unwrap(), &mut mem, &ctx), o, "the dispatch is the runtime's own run");
    let short = ExecCtx { max_steps: 3, ..ctx };
    let f = runtime::run(&prog, &mut mem, &short).unwrap();
    assert_eq!(f.value, Err(RunFault::StepLimit), "a runaway program faults, and says why");
    assert!(runtime::run(&Loaded::None, &mut mem, &ctx).is_none());

    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let types = ssd.cp_program_types().await.unwrap();
        assert_eq!(types, RUNTIMES.iter().map(|&(t, info)| (t, 0, info)).collect::<Vec<_>>());
        assert_eq!(ssd.cp_load_program(CP_DEVICE_PROGRAMS as u16, 0x7F, None, &img).await, Err(NvmeStatus::INVALID_PROGRAM_TYPE));
    });
}

// ---- the SLM backend seam ------------------------------------------------------------------------------------------------

/// A test double for an external SLM backend (a CXL window, say): `len` bytes, every access counted, and one poisoned dword that
/// fails any access touching it.
struct Window {
    mem: Vec<u8>,
    poison: Option<usize>,
    accesses: std::rc::Rc<core::cell::Cell<u32>>,
}

impl Window {
    fn hits(&self, off: usize, n: usize) -> bool {
        self.poison.is_some_and(|p| off < p + 4 && p < off + n)
    }
}

impl SlmMemory for Window {
    fn name(&self) -> &'static str {
        "window"
    }
    fn len(&self) -> usize {
        self.mem.len()
    }
    fn read(&self, off: usize, out: &mut [u8]) -> Result<(), SlmFault> {
        self.accesses.set(self.accesses.get() + 1);
        if self.hits(off, out.len()) {
            return Err(SlmFault);
        }
        out.copy_from_slice(&self.mem[off..off + out.len()]);
        Ok(())
    }
    fn write(&mut self, off: usize, data: &[u8]) -> Result<(), SlmFault> {
        self.accesses.set(self.accesses.get() + 1);
        if self.hits(off, data.len()) {
            return Err(SlmFault);
        }
        self.mem[off..off + data.len()].copy_from_slice(data);
        Ok(())
    }
}

fn window(len: usize, poison: Option<usize>) -> (SlmBackend, std::rc::Rc<core::cell::Cell<u32>>) {
    let n = std::rc::Rc::new(core::cell::Cell::new(0));
    (SlmBackend::External(Box::new(Window { mem: vec![0; len], poison, accesses: n.clone() })), n)
}

#[test]
fn an_external_slm_backend_serves_the_commands_and_sets_the_size() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.slm_enable_copy_formats().await.unwrap();
        assert_eq!((ssd.slm_backend(), ssd.slm_size()), ("ram", SLM_SIZE as u64));
        ssd.slm_write(0, &[9; 16]).await.unwrap();
        let (w, accesses) = window(64 * 1024, None);
        let old = ssd.slm_install(w);
        assert_eq!(old.len(), SLM_SIZE);
        assert_eq!((ssd.slm_backend(), ssd.slm_size()), ("window", 64 * 1024));
        // the new memory starts as the backend has it, and every command goes through it
        assert_eq!(ssd.slm_read(0, 16).await.unwrap(), vec![0; 16]);
        ssd.slm_write(100 * 4, &[1, 2, 3, 4, 5, 6, 7, 8]).await.unwrap();
        ssd.slm_write(1024, &[0xAA, 0xBB, 0xCC, 0xDD]).await.unwrap();
        ssd.slm_fill(1028, 8).await.unwrap(); // the provided fill, through `write`
        ssd.slm_copy(2048, &[(400, 8), (1024, 4)]).await.unwrap(); // the provided copy, through `read` and `write`
        assert_eq!(ssd.slm_read(2048, 12).await.unwrap(), vec![1, 2, 3, 4, 5, 6, 7, 8, 0xAA, 0xBB, 0xCC, 0xDD]);
        assert_eq!(ssd.slm_read(1028, 8).await.unwrap(), vec![0; 8]);
        assert!(accesses.get() >= 6);
        // Identify and the range checks follow the backend's size
        assert_eq!(ssd.slm_identify_namespace().await.unwrap().nsze, 64 * 1024);
        assert_eq!(ssd.slm_read(64 * 1024 - 4, 8).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.slm_read(64 * 1024 - 4, 4).await.unwrap(), vec![0; 4]);
        // programs run on it too
        ssd.cp_activate(DP_SUM32 as u16).await.unwrap();
        assert_eq!(ssd.cp_execute(DP_SUM32 as u16, RangeSel::Ranges(&[(400, 8)]), &[], 0, 0).await, Ok(0x0403_0201 + 0x0807_0605));
        // and back: the RAM memory kept its contents
        ssd.slm_install(old);
        assert_eq!(ssd.slm_read(0, 16).await.unwrap(), vec![9; 16]);
    });
}

#[test]
fn a_backend_fault_fails_the_command_that_met_it() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.slm_enable_copy_formats().await.unwrap();
        let (w, _) = window(16 * 1024, Some(512));
        ssd.slm_install(w);
        assert_eq!(ssd.slm_read(500, 16).await.unwrap_err(), NvmeStatus::UNRECOVERED_READ);
        assert_eq!(ssd.slm_write(508, &[1; 8]).await.unwrap_err(), NvmeStatus::WRITE_FAULT);
        assert_eq!(ssd.slm_fill(256, 512).await.unwrap_err(), NvmeStatus::WRITE_FAULT);
        assert_eq!(ssd.slm_copy(4096, &[(512, 4)]).await.unwrap_err(), NvmeStatus::WRITE_FAULT);
        assert_eq!(ssd.slm_read(0, 16).await.unwrap(), vec![0; 16], "the rest of the memory works");
        let m = ssd.slm_stats();
        assert_eq!((m.faults, m.reads, m.writes, m.fills, m.copies), (4, 1, 0, 0, 0));
        // a device-defined program whose ranges cross the poison fails (a memory fault); one that does not, runs
        ssd.cp_activate(DP_CRC32 as u16).await.unwrap();
        assert_eq!(ssd.cp_execute(DP_CRC32 as u16, RangeSel::Ranges(&[(256, 512)]), &[], 0, 0).await, Err(NvmeStatus::INTERNAL_ERROR));
        assert!(ssd.cp_execute(DP_CRC32 as u16, RangeSel::Ranges(&[(0, 256)]), &[], 0, 0).await.is_ok());
        let out = ssd.shell_exec("slm").await.to_string();
        assert!(out.contains("backend window") && out.contains("4 backend faults"), "{out}");
    });
}

/// The device-defined programs come from one registry (`src/cmdset/cs/device/`): its order is the program index, its length the number
/// of device-defined slots, and the Program List, Execute and the shell follow it.
#[test]
fn device_programs_come_from_the_registry() {
    use nvme_rs::device::{index_of, REGISTRY};
    assert_eq!(REGISTRY.len(), CP_DEVICE_PROGRAMS);
    assert_eq!([DP_CRC32, DP_COUNT_BYTE, DP_FILL, DP_SUM32].map(|i| REGISTRY[i].name), ["crc32", "count", "fill", "sum32"]);
    for (i, p) in REGISTRY.iter().enumerate() {
        assert_eq!(index_of(p.name), Some(i));
        assert!(!p.about.is_empty() && !p.name.contains(' '), "{}", p.name);
    }
    assert_eq!(index_of("no-such-program"), None);
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let list = ssd.cp_program_list().await.unwrap();
        for (i, slot) in list.iter().enumerate().take(REGISTRY.len()) {
            assert_eq!(slot.peocc, PEOCC_DEVICE, "slot {i}");
            ssd.cp_activate(i as u16).await.unwrap();
        }
        assert_ne!(list[REGISTRY.len()].peocc, PEOCC_DEVICE, "the downloadable slots follow");
        ssd.slm_write(0, &[7, 1, 7, 2, 7, 3, 7, 4]).await.unwrap();
        let sel = RangeSel::Ranges(&[(0, 8)]);
        assert_eq!(ssd.cp_execute(index_of("count").unwrap() as u16, sel, &[], 7, 0).await, Ok(4));
        assert_eq!(ssd.cp_execute(index_of("sum32").unwrap() as u16, sel, &[], 0, 0).await, Ok(0x0207_0107 + 0x0407_0307)); // little-endian words
        let c = ssd.shell_exec("compute").await;
        for p in REGISTRY {
            assert!(c.contains(&format!("device-defined {}: {}", p.name, p.about)), "{c}");
        }
    });
}

/// SLM 1.2 section 3.2.1: Memory Copy from logical blocks of an NVM namespace (format 2h), and the status of each wrong source.
#[cfg(feature = "hbs")]
#[test]
fn memory_copy_from_logical_blocks_and_its_source_checks() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        // two blocks of NSID 1 with known bytes
        let buf = ssd.host_alloc(2 * PAGE_SIZE);
        let data: Vec<u8> = (0..2 * PAGE_SIZE).map(|i| (i * 7 % 251) as u8).collect();
        ssd.host_copy_in(buf, &data);
        assert_eq!(ssd.write(10, 2, buf).await, Status::Success);
        assert_eq!(ssd.slm_copy_blocks_from(0, &[(1, 10, 2)]).await.unwrap_err(), NvmeStatus::INVALID_FIELD, "format 2h not enabled");
        ssd.slm_enable_copy_formats().await.unwrap();
        ssd.slm_copy_blocks_from(4096, &[(1, 11, 1), (1, 10, 1)]).await.unwrap();
        let m = ssd.slm_read(4096, 2 * PAGE_SIZE).await;
        // slm_read moves at most SLM_MAX_XFER; read each block
        let (a, b) = match m {
            Ok(m) => (m[..PAGE_SIZE].to_vec(), m[PAGE_SIZE..].to_vec()),
            Err(_) => (ssd.slm_read(4096, PAGE_SIZE).await.unwrap(), ssd.slm_read(4096 + PAGE_SIZE as u64, PAGE_SIZE).await.unwrap()),
        };
        assert_eq!(a, data[PAGE_SIZE..]);
        assert_eq!(b, data[..PAGE_SIZE]);
        // sources: the destination itself, 0, an absent NSID, a namespace without logical blocks
        assert_eq!(ssd.slm_copy_blocks_from(0, &[(NSID_SLM, 0, 1)]).await.unwrap_err(), NvmeStatus::INCOMPATIBLE_NS_OR_FORMAT);
        assert_eq!(ssd.slm_copy_blocks_from(0, &[(0, 0, 1)]).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.slm_copy_blocks_from(0, &[(0x7777, 0, 1)]).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
        assert_eq!(ssd.slm_copy_blocks_from(0, &[(NSID_COMPUTE, 0, 1)]).await.unwrap_err(), NvmeStatus::INVALID_NAMESPACE);
        // format 4h: a source that is not the memory
        assert_eq!(ssd.slm_copy_fmt(4096, &[(0, 8)], 4, None).await, Ok(()));
    });
}

/// SLM 1.2: Flush has no effect and succeeds; Format NVM (index 0 only) zeroes the memory; Namespace Management refuses CSI 03h;
/// Identify Controller reports the SLM version and CDFS format 4h; reservations apply to the memory commands.
#[test]
fn the_memory_namespace_takes_flush_format_and_reservations() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.slm_write(0, &[9; 64]).await.unwrap();
        assert_eq!(ssd.execute_cmd(1, Op::Flush, NSID_SLM, [0; 16], 0).await.unwrap().status, Status::Success);
        assert_eq!(ssd.cs_spec_version(CSI_SLM).await.unwrap(), SLM_SPEC_VERSION);
        let id = ssd.identify_csi(0x01, 0, 0).await.unwrap();
        assert_ne!(u16::from_le_bytes([id[534], id[535]]) & 1 << 4, 0, "CDFS: format 4h");
        // Format NVM: format index 0 only, and the memory is zero after it
        let fmt = |lbaf: u32| AdminCmd { opcode: 0x80, nsid: NSID_SLM, cdw10: lbaf, ..Default::default() };
        assert_eq!(ssd.admin(fmt(1)).await.status, NvmeStatus::INVALID_FORMAT);
        assert_eq!(ssd.admin(fmt(0)).await.status, NvmeStatus::SUCCESS);
        assert_eq!(ssd.slm_read(0, 64).await.unwrap(), vec![0; 64]);
        // Namespace Management create with CSI 03h
        assert_eq!(ssd.ns_create_raw(&[0u8; 4096], CSI_SLM).await.unwrap_err(), NvmeStatus::INVALID_FIELD);
    });
}

#[cfg(feature = "rsv")]
#[test]
fn reservations_cover_the_memory_commands() {
    use nvme_rs::rsv::RT_EA;
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        ssd.create_io_queue_pair(2, 16).await.unwrap();
        ssd.rsv_bind_queue(1, Some(0xA));
        ssd.rsv_bind_queue(2, Some(0xB));
        let conflict = Status::Other(NvmeStatus::RESERVATION_CONFLICT);
        let buf = ssd.host_alloc(PAGE_SIZE);
        let mem = |q: u16, op: Op| {
            let ssd = &ssd;
            async move {
                let mut c = [0u32; 16];
                c[12] = 16;
                ssd.execute_cmd(q, op, NSID_SLM, c, buf).await.unwrap().status
            }
        };
        assert_eq!(ssd.rsv_register(1, NSID_SLM, 0, false, 0, 0, 0x11).await, Status::Success);
        assert_eq!(ssd.rsv_acquire(1, NSID_SLM, 0, RT_EA, false, 0x11, 0).await, Status::Success);
        assert_eq!(mem(1, Op::MemWrite).await, Status::Success);
        for op in [Op::MemRead, Op::MemWrite, Op::MemFill] {
            assert_eq!(mem(2, op).await, conflict, "{op:?}");
        }
        assert_eq!(mem(2, Op::Flush).await, Status::Success);
        // the compute namespace (CP 1.2 Figure 15): Flush has no effect; Execute Program is refused to a host without access
        assert_eq!(ssd.execute_cmd(2, Op::Flush, NSID_COMPUTE, [0; 16], 0).await.unwrap().status, Status::Success);
        assert_eq!(ssd.rsv_register(1, NSID_COMPUTE, 0, false, 0, 0, 0x11).await, Status::Success);
        assert_eq!(ssd.rsv_acquire(1, NSID_COMPUTE, 0, RT_EA, false, 0x11, 0).await, Status::Success);
        assert_eq!(ssd.execute_cmd(2, Op::Execute, NSID_COMPUTE, [0; 16], 0).await.unwrap().status, conflict);
    });
}
