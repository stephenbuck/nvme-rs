//! Identify and other admin command output is built in a PRP pool page of controller DRAM: no heap allocation on the firmware side.
//!
//! A counting global allocator (per thread) measures the allocations made while the controller serves Identify commands.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use nvme_rs::config::*;
use nvme_rs::ns::{ns_name, NS_SLOTS};
use nvme_rs::nvme::*;
use nvme_rs::{sim, AdminCmd, Ssd};

thread_local! {
    static COUNT: Cell<u64> = const { Cell::new(0) };
    static ON: Cell<bool> = const { Cell::new(false) };
    /// Allocations made on a firmware worker's stack (as opposed to the host helper code of this crate, which models the host).
    static FW_COUNT: Cell<u64> = const { Cell::new(0) };
}

struct Counting;

/// Count one allocation, unless it comes from the simulator's own scheduler (test infrastructure, not firmware).
fn note() {
    let _ = ON.try_with(|on| {
        if on.get() {
            on.set(false); // the backtrace allocates
            let bt = std::backtrace::Backtrace::force_capture().to_string();
            // The media futures are boxed once per media operation (`Media` is a trait object with async methods, `docs/HEAP.md`): a known,
            // deliberate cost of the asynchronous FTL, so those boxes are not counted here.
            if !bt.contains("sim::advance_to_next") && !bt.contains("media::Media>::") {
                if std::env::var_os("ALLOC_BT").is_some() {
                    // debugging aid: where does the allocation come from?
                    let lines: Vec<&str> = bt.lines().filter(|l| (l.contains("nvme_rs") || l.contains("at ./src")) && !l.contains("identify_heap_tests")).take(8).collect();
                    eprintln!("ALLOC from: {lines:#?}");
                }
                let _ = COUNT.try_with(|c| c.set(c.get() + 1));
                if ["Ssd>::worker::{closure", "Ssd>::admin_task", "Ssd>::selftest_task", "Ssd>::bg_task", "Ssd>::dispatcher", "Ssd>::irq_coalescer", "Ssd>::regs_task"].iter().any(|t| bt.contains(t)) {
                    let _ = FW_COUNT.try_with(|c| c.set(c.get() + 1));
                }
            }
            on.set(true);
        }
    });
}

// SAFETY: every method forwards to an allocator that meets `GlobalAlloc`\'s contract and only counts what it returns.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            note();
            System.alloc(l)
        }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            System.dealloc(p, l);
        }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        // SAFETY: the caller upholds `GlobalAlloc`'s contract for this call, and it is passed on unchanged.
        unsafe {
            note();
            System.realloc(p, l, n)
        }
    }
}

#[global_allocator]
static A: Counting = Counting;

/// (name, setup, command builder) of one Get Log Page case.
type LogCase = (String, Setup, Box<dyn Fn(u64) -> AdminCmd>);
/// (name, setup, payload, command builder) of one admin command with data in.
type InputCase = (&'static str, Setup, Vec<u8>, Box<dyn Fn(u64) -> AdminCmd>);
/// (name, op, nsid, lba, blocks, command dwords, payload) of one NVM command.
type NvmCase = (&'static str, nvme_rs::Op, u32, u64, u32, [u32; 16], Vec<u8>);

fn allocs<R>(f: impl FnOnce() -> R) -> (R, u64) {
    COUNT.with(|c| c.set(0));
    ON.with(|o| o.set(true));
    let r = f();
    ON.with(|o| o.set(false));
    (r, COUNT.with(Cell::get))
}

#[test]
fn ns_name_text_and_length() {
    assert_eq!(ns_name(1, 0).as_bytes(), b"SSDEMU-NS1");
    assert_eq!(ns_name(5, 0).as_bytes(), b"SSDEMU-NS5");
    assert_eq!(ns_name(6, 0).as_bytes(), b"SSDEMU-6.0");
    assert_eq!(ns_name(1, 3).as_bytes(), b"SSDEMU-1.3");
    assert_eq!(ns_name(u32::MAX, u32::MAX).as_bytes(), b"SSDEMU-4294967295.4294967295");
}

#[test]
fn ns_name_makes_no_allocation() {
    let (_, n) = allocs(|| {
        let a = ns_name(1, 0);
        let b = ns_name(77, 12);
        a.len() + b.len()
    });
    assert_eq!(n, 0);
}

#[test]
fn write_identify_ns_makes_no_allocation() {
    let mut page = [0u8; 4096];
    let (_, n) = allocs(|| write_identify_ns(NvmeVersion::V2_0, 100, 100, 7, &ns_name(1, 0), true, &mut page));
    assert_eq!(n, 0);
    assert_eq!(u64::from_le_bytes(page[16..24].try_into().unwrap()), 7);
    assert_eq!(&page[104..114], b"SSDEMU-NS1");
}

#[test]
fn identify_namespace_command_stays_off_the_heap() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(4096);
        // warm up: first use of queues / pool may size internal structures
        for cns in [CNS_NAMESPACE, CNS_ALLOC_NS_LIST] {
            let c = ssd.admin(AdminCmd::identify(cns, 1, buf)).await;
            assert!(c.status.is_success());
        }
        let c = ssd.admin(AdminCmd::identify(CNS_NAMESPACE, 1, buf)).await;
        assert!(c.status.is_success());
        // measure the same command again, polling the future by hand so only its own allocations count
        let fut = ssd.admin(AdminCmd::identify(CNS_NAMESPACE, 1, buf));
        let (c, n) = {
            COUNT.with(|c| c.set(0));
            ON.with(|o| o.set(true));
            let c = fut.await;
            ON.with(|o| o.set(false));
            (c, COUNT.with(Cell::get))
        };
        assert!(c.status.is_success());
        eprintln!("allocations during Identify Namespace: {n}");
        assert_eq!(n, 0, "Identify Namespace allocated {n} times");
        // content is right
        let id = ssd.host_with(buf, 4096, |b| parse_identify_namespace(b));
        assert_eq!(id.nsze, LOGICAL_BLOCKS as u64);
        assert!(!id.lbafs.is_empty());
    }));
}

/// Allocations made while the controller serves one Identify command (after a warm-up run of the same command).
fn identify_allocs(cns: u8, nsid: u32) -> u64 {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(4096);
        let c = ssd.admin(AdminCmd::identify(cns, nsid, buf)).await;
        assert!(c.status.is_success(), "cns {cns:#x} nsid {nsid}: {:?}", c.status);
        let fut = ssd.admin(AdminCmd::identify(cns, nsid, buf));
        COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        let c = fut.await;
        ON.with(|o| o.set(false));
        assert!(c.status.is_success());
        COUNT.with(Cell::get)
    }))
}

#[test]
fn namespace_identify_variants_stay_off_the_heap() {
    let mut bad = Vec::new();
    for (name, cns, nsid) in [
        ("Identify Namespace, NVM (CNS 00h)", CNS_NAMESPACE, 1),
        ("Identify Namespace, ZNS (CNS 00h, NSID 5)", CNS_NAMESPACE, 5),
        ("Allocated Namespace (CNS 11h)", CNS_ALLOC_NS, 1),
        ("Active NS list (CNS 02h)", CNS_ACTIVE_NS_LIST, 0),
        ("Allocated NS list (CNS 10h)", CNS_ALLOC_NS_LIST, 0),
        ("Namespace Descriptors (CNS 03h)", CNS_NS_DESCRIPTORS, 1),
        ("Namespace Controller List (CNS 12h)", CNS_NS_CTRL_LIST, 1),
        ("Controller List (CNS 13h)", CNS_CTRL_LIST, 0),
    ] {
        let n = identify_allocs(cns, nsid);
        eprintln!("{name}: {n} allocations");
        if n != 0 {
            bad.push(format!("{name}: {n}"));
        }
    }
    assert!(bad.is_empty(), "allocating Identify paths: {bad:?}");
}

#[derive(Clone, Copy)]
enum Setup {
    None,
    Suspended,
    Tracking,
    /// A namespace created (NSID 1 after deleting the default, detached).
    NsCreated,
}

/// Allocations made while the controller serves `cmd` (after one warm-up run of the same command).
fn admin_allocs(setup: Setup, mk: impl Fn(u64) -> AdminCmd) -> (NvmeStatus, u64) {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(8192);
        match setup {
            Setup::None => {}
            Setup::Suspended => assert!(ssd.migration_suspend().await.is_success()),
            Setup::Tracking => assert!(ssd.track_start().await.is_success()),
            Setup::NsCreated => unreachable!(),
        }
        let _ = ssd.admin(mk(buf)).await;
        let fut = ssd.admin(mk(buf));
        COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        let c = fut.await;
        ON.with(|o| o.set(false));
        (c.status, COUNT.with(Cell::get))
    }))
}

fn raw(opcode: u8, nsid: u32, cdw10: u32, cdw11: u32) -> impl Fn(u64) -> AdminCmd {
    move |buf| AdminCmd { opcode, nsid, cdw10, cdw11, prp1: buf, ..Default::default() }
}

#[test]
fn admin_command_output_stays_off_the_heap() {
    let log = |lid: u8| raw(OP_GET_LOG_PAGE, NSID_ALL, ((127u32) << 16) | lid as u32, 0);
    let feat = |fid: u8, cdw11: u32| raw(OP_GET_FEATURES, 0, fid as u32, cdw11);
    let mut cases: Vec<LogCase> = Vec::new();
    for (n, lid) in [
        ("error", LID_ERROR),
        ("smart", LID_SMART),
        ("fw slot", LID_FW_SLOT),
        ("changed ns", LID_CHANGED_NS),
        ("cmd effects", LID_CMD_EFFECTS),
        ("self test", LID_SELF_TEST),
        ("supported", LID_SUPPORTED),
        ("feature effects", LID_FEATURE_EFFECTS),
        ("sanitize", LID_SANITIZE),
        ("telemetry host", LID_TELEMETRY_HOST),
        ("telemetry ctrl", LID_TELEMETRY_CTRL),
    ] {
        cases.push((format!("get log page {n}"), Setup::None, Box::new(log(lid))));
    }
    cases.push(("get features APST".into(), Setup::None, Box::new(feat(nvme_rs::power::FID_APST, 0))));
    cases.push(("get features timestamp".into(), Setup::None, Box::new(feat(nvme_rs::timestamp::FID_TIMESTAMP, 0))));
    cases.push(("get features HMB".into(), Setup::None, Box::new(feat(nvme_rs::hmb::FID_HMB, 0))));
    cases.push(("get features host behavior".into(), Setup::None, Box::new(feat(nvme_rs::hbs::FID_HOST_BEHAVIOR, 0))));
    cases.push(("get features rate limit".into(), Setup::None, Box::new(feat(nvme_rs::ratelimit::FID_RATE_LIMIT, 0))));
    cases.push(("get features host id".into(), Setup::None, Box::new(feat(nvme_rs::rsv::FID_HOST_ID, 1))));
    cases.push(("directive receive identify".into(), Setup::None, Box::new(raw(nvme_rs::directive::OP_DIRECTIVE_RECEIVE, 1, 23, 1))));
    cases.push(("security receive info".into(), Setup::None, Box::new(raw(OP_SECURITY_RECEIVE, 0, 0, 512))));
    cases.push(("security receive level 0".into(), Setup::None, Box::new(raw(OP_SECURITY_RECEIVE, 0, (1 << 24) | (1 << 8), 512))));
    cases.push(("migration receive".into(), Setup::Suspended, Box::new(raw(OP_MIGRATION_RECEIVE, 0, 0, 4096))));
    cases.push(("track receive".into(), Setup::Tracking, Box::new(raw(OP_TRACK_RECEIVE, 0, 0, 4096))));
    let mut bad = Vec::new();
    for (name, setup, mk) in &cases {
        let (st, n) = admin_allocs(*setup, mk);
        eprintln!("{name}: status {:#x}, {n} allocations", st.field());
        if n != 0 {
            bad.push(format!("{name}: {n}"));
        }
    }
    assert!(bad.is_empty(), "allocating admin paths: {bad:?}");
}

// ---- admin command data input ----------------------------------------------------------------------------------

/// Allocations while the controller serves `mk(buf)` with `payload` in the host buffer (after one warm-up run).
fn input_allocs(setup: Setup, payload: &[u8], mk: impl Fn(u64) -> AdminCmd) -> (NvmeStatus, u64) {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(8192);
        ssd.host_copy_in(buf, payload);
        match setup {
            Setup::Suspended => assert!(ssd.migration_suspend().await.is_success()),
            Setup::NsCreated => {
                ssd.ns_delete(1).await.unwrap();
                assert_eq!(ssd.ns_create(2).await, Ok(1));
            }
            _ => {}
        }
        let _ = ssd.admin(mk(buf)).await;
        let fut = ssd.admin(mk(buf));
        COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        let c = fut.await;
        ON.with(|o| o.set(false));
        (c.status, COUNT.with(Cell::get))
    }))
}

fn le32(v: u32) -> [u8; 4] {
    v.to_le_bytes()
}

#[test]
fn admin_command_data_input_stays_off_the_heap() {
    use nvme_rs::{hbs, power, ratelimit, rsv, timestamp};
    let set = |fid: u8, cdw11: u32| move |buf| AdminCmd { opcode: OP_SET_FEATURES, cdw10: fid as u32, cdw11, prp1: buf, ..Default::default() };
    let mut rate = [0u8; ratelimit::RATE_BYTES];
    rate[0..4].copy_from_slice(&le32(1000));
    rate[4..8].copy_from_slice(&le32(2048));
    let mut ts = [0u8; 8];
    ts[..6].copy_from_slice(&[1, 2, 3, 4, 5, 0]);
    // (name, setup, payload, command)
    let mut cases: Vec<InputCase> = vec![
        ("set features APST", Setup::None, vec![0u8; power::APST_BYTES], Box::new(set(power::FID_APST, 1))),
        ("set features timestamp", Setup::None, ts.to_vec(), Box::new(set(timestamp::FID_TIMESTAMP, 0))),
        ("set features host behavior", Setup::None, vec![0u8; hbs::HBS_LEN], Box::new(set(hbs::FID_HOST_BEHAVIOR, 0))),
        ("set features rate limit", Setup::None, rate.to_vec(), Box::new(set(ratelimit::FID_RATE_LIMIT, 0))),
        ("set features host id (64-bit)", Setup::None, vec![7u8; 16], Box::new(set(rsv::FID_HOST_ID, 0))),
        ("set features host id (128-bit)", Setup::None, vec![7u8; 16], Box::new(set(rsv::FID_HOST_ID, 1))),
        // an exact retransmission of a fragment: the download image does not grow
        ("firmware image download (retransmit)", Setup::None, vec![0xA5; 4096], Box::new(raw(OP_FW_DOWNLOAD, 0, 1023, 0))),
        // list of one controller (id 0): detached -> attached; the measured run is the repeat (already attached)
        ("namespace attach", Setup::NsCreated, vec![1, 0, 0, 0], Box::new(|buf| AdminCmd::ns_attachment(1, true, buf))),
    ];
    // Set Controller State: a state blob from this very controller
    let state = {
        let ssd = Ssd::new();
        sim::run(ssd.drive(async {
            assert!(ssd.migration_suspend().await.is_success());
            ssd.migration_get_state().await.unwrap()
        }))
    };
    let slen = state.len() as u32;
    cases.push(("migration set state", Setup::Suspended, state, Box::new(move |buf| AdminCmd { opcode: OP_MIGRATION_SEND, cdw10: 2, cdw11: slen, prp1: buf, ..Default::default() })));
    let mut bad = Vec::new();
    for (name, setup, payload, mk) in &cases {
        let (st, n) = input_allocs(*setup, payload, mk);
        eprintln!("{name}: status {:#x}, {n} allocations", st.field());
        if n != 0 {
            bad.push(format!("{name}: {n}"));
        }
        // the data really was parsed: only the attach repeat may fail (NS Already Attached), nothing else
        if *name == "namespace attach" {
            assert_eq!(st, NvmeStatus::NS_ALREADY_ATTACHED);
        } else {
            assert!(st.is_success(), "{name}: {st:?}");
        }
    }
    assert!(bad.is_empty(), "allocating admin input paths: {bad:?}");
}

// ---- I/O paths ---------------------------------------------------------------------------------------------------

/// Allocations while the controller serves one I/O command (after a warm-up of the same command).
fn io_allocs(op: nvme_rs::Op, lba: u64, n: u32) -> (String, u64) {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(64 * 4096);
        ssd.host_copy_in(buf, &vec![0x5A; 64 * 4096]);
        let _ = ssd.execute(op, lba, n, buf).await;
        let fut = ssd.execute(op, lba, n, buf);
        COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        let c = fut.await;
        ON.with(|o| o.set(false));
        (format!("{:?}", c.status), COUNT.with(Cell::get))
    }))
}

#[test]
fn io_commands_stay_off_the_heap() {
    use nvme_rs::Op;
    let mut rep = Vec::new();
    for n in [1u32, 8, 32] {
        rep.push((format!("write {n} blocks"), io_allocs(Op::Write, 100, n)));
    }
    for n in [1u32, 8, 32] {
        rep.push((format!("read {n} blocks"), io_allocs(Op::Read, 100, n)));
    }
    rep.push(("flush".to_string(), io_allocs(Op::Flush, 0, 0)));
    rep.push(("trim".to_string(), io_allocs(Op::Trim, 100, 8)));
    let mut bad = Vec::new();
    for (n, (st, a)) in &rep {
        eprintln!("IO {n}: {st}, {a} allocations");
        if *a != 0 {
            bad.push(format!("{n}: {a}"));
        }
    }
    assert!(bad.is_empty(), "allocating I/O commands: {bad:?}");
}

/// A mixed workload on fresh and used LBAs; prints where every allocation came from (ALLOC_BT=1) and its total.
#[test]
fn io_workload_stays_off_the_heap() {
    use nvme_rs::Op;
    let ssd = Ssd::new();
    let n = sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(64 * 4096);
        ssd.host_copy_in(buf, &vec![0x5A; 64 * 4096]);
        let pass = |base: u64| {
            let ssd = &ssd;
            async move {
                for i in 0..40u64 {
                    let l = base + i * 4;
                    assert_eq!(ssd.write(l, 1, buf).await, nvme_rs::Status::Success);
                    assert_eq!(ssd.write(l + 1, 8, buf).await, nvme_rs::Status::Success);
                    assert_eq!(ssd.read(l, 1, buf).await, nvme_rs::Status::Success);
                    assert_eq!(ssd.read(l + 1, 8, buf).await, nvme_rs::Status::Success);
                    if i % 8 == 0 {
                        let _ = ssd.flush().await;
                        let _ = ssd.trim(l, 2).await;
                        let _ = ssd.write_zeroes(l + 3, 1, false).await;
                        let _ = ssd.compare(l + 1, 2, buf).await;
                        let _ = ssd.execute(Op::Write, l, 20, buf).await; // PRP list
                    }
                }
            }
        };
        pass(0).await; // warm-up
        COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        pass(0).await; // overwrites
        pass(1000).await; // fresh LBAs
        ON.with(|o| o.set(false));
        COUNT.with(Cell::get)
    }));
    eprintln!("IO workload: {n} allocations");
    assert_eq!(n, 0, "the mixed I/O workload allocated");
}

/// Allocations for one NVM command with raw dwords (after one warm-up of the same command); the host buffer holds `payload`.
fn nvm_allocs(op: nvme_rs::Op, nsid: u32, lba: u64, n: u32, cdw: [u32; 16], payload: &[u8]) -> (String, u64) {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(64 * 4096);
        ssd.host_copy_in(buf, payload);
        let _ = ssd.write(0, 16, buf).await; // something on the media for Compare / Verify / Copy to read
        ssd.host_copy_in(buf, payload);
        let _ = ssd.execute_nvm(op, nsid, lba, n, buf, cdw).await;
        let fut = ssd.execute_nvm(op, nsid, lba, n, buf, cdw);
        COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        let st = fut.await;
        ON.with(|o| o.set(false));
        (format!("{st:?}"), COUNT.with(Cell::get))
    }))
}

#[test]
fn nvm_commands_stay_off_the_heap() {
    use nvme_rs::Op;
    let mut copy = vec![0u8; 4096];
    copy[8..16].copy_from_slice(&0u64.to_le_bytes());
    copy[16..18].copy_from_slice(&3u16.to_le_bytes()); // 4 blocks from LBA 0
    let mut deac = [0u32; 16];
    deac[12] = 1 << 25;
    let mut one = [0u32; 16];
    one[12] = 0; // one range
    let page = vec![0u8; 16 * 4096];
    let cases: Vec<NvmCase> = vec![
        ("verify", Op::Verify, 1, 0, 8, [0; 16], page.clone()),
        ("write zeroes", Op::WriteZeroes, 1, 0, 8, [0; 16], page.clone()),
        ("write zeroes (deallocate)", Op::WriteZeroes, 1, 0, 8, deac, page.clone()),
        ("write uncorrectable", Op::WriteUncorrectable, 1, 20, 2, [0; 16], page.clone()),
        ("compare", Op::Compare, 1, 0, 8, [0; 16], vec![0u8; 16 * 4096]),
        ("copy", Op::Copy, 1, 32, 0, one, copy),
        ("zns read", Op::Read, nvme_rs::ns::FACTORY_ZNS_NSID, 0, 1, [0; 16], page.clone()),
    ];
    let mut bad = Vec::new();
    for (name, op, nsid, lba, n, cdw, payload) in &cases {
        let (st, a) = nvm_allocs(*op, *nsid, *lba, *n, *cdw, payload);
        eprintln!("NVM {name}: {st}, {a} allocations");
        if a != 0 {
            bad.push(format!("{name}: {a}"));
        }
    }
    assert!(bad.is_empty(), "allocating NVM commands: {bad:?}");
}

/// Per-command-set survey: allocations made on the firmware workers (host helper code is not counted; run with
/// ALLOC_BT=1 to see where each one comes from).
#[test]
fn command_sets_stay_off_the_heap() {
    let ssd = Ssd::new();
    let rows = sim::run(ssd.drive(async {
        let mut rows: Vec<(&str, u64, u64)> = Vec::new();
        macro_rules! m {
            ($name:expr, $e:expr) => {{
                let fut = $e;
                COUNT.with(|c| c.set(0));
                FW_COUNT.with(|c| c.set(0));
                ON.with(|o| o.set(true));
                let _ = fut.await;
                ON.with(|o| o.set(false));
                rows.push(($name, FW_COUNT.with(|c| c.get()), COUNT.with(|c| c.get())));
            }};
        }
        let key = b"key-0001";
        let val = vec![7u8; 512];
        let blk = vec![3u8; 4096];
        let buf = ssd.host_alloc(64 * 4096);
        let _ = ssd.kv_store(key, &val).await; // buffers set up
        let _ = ssd.kv_retrieve(key).await;
        m!("kv store (inserting)", ssd.kv_store(key, &val));
        m!("kv store (overwrite)", ssd.kv_store(key, &val));
        m!("kv retrieve", ssd.kv_retrieve(key));
        m!("kv exist", ssd.kv_exist(key));
        m!("kv delete (missing)", ssd.kv_delete(b"nokey"));
        m!("kv list", ssd.kv_list(b""));
        m!("zns append", ssd.zns_append(0, &blk));
        m!("zns read", ssd.zns_read(0, 1));
        m!("zns flush", ssd.zns_flush());
        m!("zns open", ssd.zns_open(0));
        m!("zns close", ssd.zns_close(0));
        ssd.slm_enable_copy_formats().await.unwrap();
        m!("slm write", ssd.slm_write(0, &blk));
        m!("slm read", ssd.slm_read(0, 4096));
        m!("slm fill", ssd.slm_fill(0, 4096));
        m!("slm copy", ssd.slm_copy(8192, &[(0, 4096)]));
        let d = ssd.sgl_build(&[(buf, 4096), (buf + 4096, 4096)], 2);
        m!("sgl read", ssd.execute_sgl(1, nvme_rs::Op::Read, 1, 0, 2, [0; 16], d));
        m!("sgl write", ssd.execute_sgl(1, nvme_rs::Op::Write, 1, 0, 2, [0; 16], d));
        rows
    }));
    let mut bad = Vec::new();
    for (n, fw, all) in &rows {
        eprintln!("SURVEY {n}: {fw} firmware allocations ({all} with host helpers)");
        // the KV commands' own path allocates nothing; what the backend does is its own (redb allocates per transaction)
        let backend = n.starts_with("kv ") && nvme_rs::kv::KV_BACKEND.starts_with("redb");
        if *fw != 0 && !backend {
            bad.push(format!("{n}: {fw}"));
        }
    }
    assert!(bad.is_empty(), "unexpected firmware allocations: {bad:?}");
}

/// Two Simple Copy commands at once share the copy staging area: both must still land the right data.
#[test]
fn concurrent_copies_share_the_staging_area() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(16 * 4096);
        for (lba, byte) in [(0u64, 0x11u8), (8, 0x22)] {
            ssd.host_copy_in(buf, &vec![byte; 4 * 4096]);
            assert_eq!(ssd.write(lba, 4, buf).await, nvme_rs::Status::Success);
        }
        let (d1, d2) = (ssd.host_alloc(4096), ssd.host_alloc(4096));
        let (a, b) = embassy_futures::join::join(ssd.copy(32, &[(0, 4)], d1), ssd.copy(48, &[(8, 4)], d2)).await;
        assert_eq!((a, b), (nvme_rs::Status::Success, nvme_rs::Status::Success));
        for (lba, byte) in [(32u64, 0x11u8), (48, 0x22)] {
            assert_eq!(ssd.read(lba, 4, buf).await, nvme_rs::Status::Success);
            assert!(ssd.host_copy_out(buf, 4 * 4096).iter().all(|&x| x == byte), "copy to {lba}");
        }
    }));
}

// ---- Persistent Event Log ------------------------------------------------------------------------------------------

/// Events are logged while the store overflows and the log is read out; none of it may allocate.
#[test]
fn persistent_event_log_stays_off_the_heap() {
    use nvme_rs::pel::{LID_PEL, LSP_ESTABLISH, LSP_READ, LSP_RELEASE, PEL_MAX_BYTES};
    let ssd = Ssd::new();
    let n = sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(8192);
        let set = |v: u32| AdminCmd { opcode: OP_SET_FEATURES, cdw10: FID_VOLATILE_WC as u32, cdw11: v & 1, prp1: buf, ..Default::default() };
        let log = |lsp: u8, off: u64| AdminCmd {
            opcode: OP_GET_LOG_PAGE,
            nsid: NSID_ALL,
            cdw10: (1023u32 << 16) | ((lsp as u32) << 8) | LID_PEL as u32,
            cdw12: off as u32,
            cdw13: (off >> 32) as u32,
            prp1: buf,
            ..Default::default()
        };
        // enough events to fill the 64 KiB store twice over (each Set Features logs one)
        let rounds = 2 * PEL_MAX_BYTES / 40;
        let pass = |count: bool| {
            let ssd = &ssd;
            async move {
                for k in 0..rounds as u32 {
                    let c = ssd.admin(set(k)).await;
                    assert!(c.status.is_success(), "{:?}", c.status);
                }
                assert!(ssd.admin(log(LSP_ESTABLISH, 0)).await.status.is_success());
                for off in [512u64, 4096, 8192] {
                    assert!(ssd.admin(log(LSP_READ, off)).await.status.is_success());
                }
                assert!(ssd.admin(log(LSP_RELEASE, 0)).await.status.is_success());
                let _ = count;
            }
        };
        // no warm-up: the store fills from empty (that is where a growing Vec would allocate), then starts dropping
        // its oldest events; one single warm-up command only gets the admin task going
        let _ = ssd.admin(AdminCmd { opcode: OP_IDENTIFY, cdw10: 1, prp1: buf, ..Default::default() }).await;
        COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        pass(true).await;
        pass(false).await;
        ON.with(|o| o.set(false));
        COUNT.with(Cell::get)
    }));
    eprintln!("PEL: {n} allocations");
    assert_eq!(n, 0);
}

// ---- feature processing ------------------------------------------------------------------------------------------

/// Get Features then Set Features (same value and data back) for every feature id, allocations per command.
fn feature_sweep() -> Vec<(u8, &'static str, u64)> {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(8192);
        let mut rows = Vec::new();
        for pass in 0..2 {
            for fid in 0..=255u8 {
                for (name, set) in [("get", false), ("set", true)] {
                    let mk = |dw0: u32| AdminCmd {
                        opcode: if set { OP_SET_FEATURES } else { OP_GET_FEATURES },
                        nsid: 0,
                        cdw10: fid as u32,
                        cdw11: dw0,
                        prp1: buf,
                        ..Default::default()
                    };
                    // current value (Get Features DW0) to feed back
                    let cur = ssd.admin(AdminCmd { opcode: OP_GET_FEATURES, cdw10: fid as u32, prp1: buf, ..Default::default() }).await;
                    let dw0 = if cur.status.is_success() { cur.dw0 } else { 0 };
                    let fut = ssd.admin(mk(dw0));
                    COUNT.with(|c| c.set(0));
                    ON.with(|o| o.set(true));
                    let _ = fut.await;
                    ON.with(|o| o.set(false));
                    let n = COUNT.with(Cell::get);
                    if n != 0 {
                        rows.push((fid, if pass == 0 { name } else { "again" }, n));
                    }
                }
            }
        }
        rows
    }))
}

#[test]
fn feature_commands_stay_off_the_heap() {
    let rows = feature_sweep();
    for (fid, name, n) in &rows {
        eprintln!("FEATURE {name} FID {fid:#04x}: {n} allocations");
    }
    assert!(rows.is_empty(), "allocating Get/Set Features: {rows:?}");
}

/// The features area at work: stream writes, shadow doorbells, MSI-X, reservations, telemetry, self-test, event log,
/// saved features.  Each step is counted from a cold start (no warm-up of that step), firmware side only.
#[test]
fn features_stay_off_the_heap() {
    use nvme_rs::{Op, Status};
    let ssd = Ssd::new();
    let rows = sim::run(ssd.drive(async {
        let mut rows: Vec<(&str, u64)> = Vec::new();
        macro_rules! m {
            ($name:expr, $e:expr) => {{
                let fut = $e;
                FW_COUNT.with(|c| c.set(0));
                ON.with(|o| o.set(true));
                let r = fut.await;
                ON.with(|o| o.set(false));
                rows.push(($name, FW_COUNT.with(|c| c.get())));
                r
            }};
        }
        let buf = ssd.host_alloc(64 * 4096);
        ssd.host_copy_in(buf, &vec![0x5A; 16 * 4096]);
        // directives / streams (the first write on each stream used to insert into a map)
        #[cfg(feature = "streams")]
        {
        assert!(ssd.streams_enable(true).await.is_success());
        assert_eq!(ssd.streams_allocate(1, 4).await, Ok(4));
        for sid in 1..=4u32 {
            let mut cdw = [0u32; 16];
            cdw[12] = 1 << 20;
            cdw[13] = sid << 16;
            let st = m!("stream write (first write on the stream)", ssd.execute_nvm(Op::Write, 1, sid as u64, 1, buf, cdw));
            assert_eq!(st, Status::Success);
        }
        }
        // shadow doorbells
        let (shadow, event) = (ssd.host_alloc(4096), ssd.host_alloc(4096));
        let st = m!("dbbuf config", ssd.dbbuf_config(shadow, event));
        assert!(st.is_success());
        for k in 0..8u64 {
            let st = m!("write with shadow doorbells", ssd.write(100 + k, 1, buf));
            assert_eq!(st, Status::Success);
        }
        // MSI-X
        ssd.msix_set_enable(true);
        for v in 0..16 {
            ssd.msix_table_write(v, 0xFEE0_0000, v as u32, false);
        }
        for k in 0..8u64 {
            let st = m!("write with MSI-X on", ssd.write(200 + k, 1, buf));
            assert_eq!(st, Status::Success);
        }
        let _ = ssd.msix_take_messages();
        // reservations
        let st = m!("reservation register", ssd.rsv_register(1, 1, 0, false, 0, 0, 0xAA));
        assert_eq!(st, Status::Success);
        let st = m!("reservation acquire", ssd.rsv_acquire(1, 1, 0, 1, false, 0xAA, 0));
        assert_eq!(st, Status::Success);
        let r = m!("reservation report", ssd.rsv_report(1, 1, true));
        assert!(r.is_ok());
        let st = m!("reservation release", ssd.rsv_release(1, 1, 0, 1, false, 0xAA));
        assert_eq!(st, Status::Success);
        // telemetry (controller side; the parse of the log is host code)
        let log = |lid: u8, lsp: u8| AdminCmd {
            opcode: OP_GET_LOG_PAGE,
            nsid: NSID_ALL,
            cdw10: (1023u32 << 16) | ((lsp as u32) << 8) | lid as u32,
            prp1: buf,
            ..Default::default()
        };
        let c = m!("telemetry host snapshot", ssd.admin(log(LID_TELEMETRY_HOST, 1)));
        assert!(c.status.is_success());
        let c = m!("telemetry read", ssd.admin(log(LID_TELEMETRY_HOST, 0)));
        assert!(c.status.is_success());
        // self-test to completion (several trace lines, results list)
        for _ in 0..4 {
            let st = m!("self-test short, to the end", async {
                let st = ssd.self_test_start(false, None).await;
                nvme_rs::time::sleep_ns(200_000_000).await;
                st
            });
            assert!(st.is_success(), "{st:?}");
        }
        // saved features
        let c = m!(
            "set features with Save",
            ssd.admin(AdminCmd { opcode: OP_SET_FEATURES, cdw10: (1 << 31) | FID_VOLATILE_WC as u32, cdw11: 1, prp1: buf, ..Default::default() })
        );
        let _ = c;
        // a controller reset (traces, event log, replays saved features)
        rows
    }));
    let mut bad = Vec::new();
    for (n, a) in &rows {
        eprintln!("FEATURES {n}: {a} firmware allocations");
        if *a != 0 {
            bad.push(format!("{n}: {a}"));
        }
    }
    assert!(bad.is_empty(), "allocating feature paths: {bad:?}");
}

#[test]
fn namespace_processing_stays_off_the_heap() {
    // Namespace Management create / delete, Attachment attach / detach, the Changed Namespace List log and
    // the identify lists, from a cold start.  The host helpers build their own Vecs; only the firmware side is counted.
    let ssd = Ssd::new();
    let rows = sim::run(ssd.drive(async {
        let mut rows: Vec<(String, u64)> = Vec::new();
        macro_rules! m {
            ($name:expr, $e:expr) => {{
                let fut = $e;
                FW_COUNT.with(|c| c.set(0));
                ON.with(|o| o.set(true));
                let r = fut.await;
                ON.with(|o| o.set(false));
                rows.push(($name.to_string(), FW_COUNT.with(|c| c.get())));
                r
            }};
        }
        let _ = ssd.set_feature(FID_ASYNC_EVENT_CFG, 0xFFFF).await;
        // the key-value namespace's store is the backend's (redb allocates): out of the way first, so "delete every namespace" measures the table
        #[cfg(feature = "kv")]
        let _ = ssd.ns_delete(nvme_rs::ns::FACTORY_KV_NSID).await;
        // and the zoned one: it holds a pool NSID the table needs
        #[cfg(feature = "zns")]
        let _ = ssd.ns_delete(nvme_rs::ns::FACTORY_ZNS_NSID).await;
        let r = m!("delete the default namespace", ssd.ns_delete(1));
        assert!(r.is_ok(), "{r:?}");
        let mut ids = Vec::new();
        let lb = LOGICAL_BLOCKS as u64;
        for (k, blocks) in (0..NS_SLOTS).map(|i| lb / (4 << i.min(5)) / 2).enumerate() {
            let r = m!(format!("create #{k}"), ssd.ns_create(blocks));
            ids.push(r.unwrap_or_else(|e| panic!("create #{k} ({blocks} blocks): {e:?}")));
        }
        // table full: no free NSID
        let r = m!("create with no free NSID", ssd.ns_create(8));
        assert!(r.is_err());
        for &id in &ids {
            let r = m!(format!("attach {id}"), ssd.ns_attach(id));
            assert!(r.is_ok(), "{r:?}");
        }
        let r = m!("attach again (already attached)", ssd.ns_attach(ids[0]));
        assert!(r.is_err());
        let r = m!("attach a list of controllers", ssd.ns_attach_ids(ids[1], false, &[0]));
        assert!(r.is_ok());
        let r = m!("detach", ssd.ns_detach(ids[2]));
        assert!(r.is_ok());
        let l = m!("identify allocated list", ssd.identify_allocated_ns_list(0));
        let l = l.unwrap();
        assert!(ids.iter().all(|i| l.contains(i)), "{l:?} {ids:?}");
        let l = m!("identify allocated namespace", ssd.identify_allocated_ns(ids[0]));
        assert!(l.is_ok());
        let l = m!("identify namespace controllers", ssd.identify_ns_controllers(ids[0]));
        assert!(l.is_ok());
        let l = m!("identify controller capacity", ssd.nvm_capacity());
        assert!(l.is_ok());
        let l = m!("changed namespace list", ssd.changed_ns_list(false));
        assert!(!l.unwrap().is_empty());
        let r = m!("delete one", ssd.ns_delete(ids[3]));
        assert!(r.is_ok());
        let r = m!("create again (first fit in the hole)", ssd.ns_create(lb / 64));
        assert!(r.is_ok());
        let r = m!("delete every namespace", ssd.ns_delete(0xFFFF_FFFF));
        assert!(r.is_ok());
        let r = m!("create after delete-all", ssd.ns_create(lb / 2));
        assert!(r.is_ok());
        let s = m!("format", ssd.format_nvm(0));
        let _ = s;
        rows
    }));
    let mut bad = Vec::new();
    for (n, a) in &rows {
        eprintln!("NAMESPACE {n}: {a} firmware allocations");
        if *a != 0 {
            bad.push(format!("{n}: {a}"));
        }
    }
    assert!(bad.is_empty(), "allocating namespace paths: {bad:?}");
}

#[test]
fn vendor_commands_stay_off_the_heap() {
    // the built-in vendor admin / I/O commands, the vendor log page and the vendor feature, cold start and warm
    let ssd = Ssd::new();
    let rows = sim::run(ssd.drive(async {
        let mut rows: Vec<(String, u64)> = Vec::new();
        macro_rules! m {
            ($name:expr, $e:expr) => {{
                let fut = $e;
                FW_COUNT.with(|c| c.set(0));
                ON.with(|o| o.set(true));
                let r = fut.await;
                ON.with(|o| o.set(false));
                rows.push(($name.to_string(), FW_COUNT.with(|c| c.get())));
                r
            }};
        }
        // (the first host command grows the admin submission queue's own storage; not counted here)
        let _ = ssd.set_feature(FID_VOLATILE_WC, 1).await;
        let (big4k, big16k) = (vec![7u8; 4096], vec![3u8; 16384]);
        for pass in ["cold", "warm"] {
            let r = m!(format!("{pass}: admin C0 clear counters"), ssd.vendor_admin_cmd(0xC0, 0, [0; 4], &[], 0));
            assert!(r.is_ok());
            let r = m!(format!("{pass}: admin C2 statistics"), ssd.vendor_admin_cmd(0xC2, 0, [0; 4], &[], 128));
            assert_eq!(r.unwrap().0.len(), 128);
            let data: Vec<u8> = (0..256u32).map(|i| i as u8).collect();
            let r = m!(format!("{pass}: admin C3 loopback 256"), ssd.vendor_admin_cmd(0xC3, 0, [0; 4], &data, 256));
            assert_eq!(r.unwrap().0[1], !1u8);
            let r = m!(format!("{pass}: admin C3 loopback 4096"), ssd.vendor_admin_cmd(0xC3, 0, [0; 4], &big4k, 4096));
            assert_eq!(r.unwrap().0[4095], !7u8);
            let r = m!(format!("{pass}: admin C4 status echo"), ssd.vendor_admin_cmd(0xC4, 0, [0x103, 77, 0, 0], &[], 0));
            assert!(r.is_err());
            let r = m!(format!("{pass}: admin C6 banner"), ssd.vendor_admin_cmd(0xC6, 0, [0; 4], &[], 32));
            assert!(r.is_ok());
            let r = m!(format!("{pass}: admin CE rot status"), ssd.vendor_admin_cmd(0xCE, 0, [0; 4], &[], 48));
            assert!(r.is_ok(), "{r:?}");
            let r = m!(format!("{pass}: admin CA otp read"), ssd.vendor_admin_cmd(0xCA, 0, [0, 8, 0, 0], &[], 32));
            assert!(r.is_ok(), "{r:?}");
            let r = m!(format!("{pass}: admin unknown opcode"), ssd.vendor_admin_cmd(0xFD, 0, [0; 4], &[], 0));
            assert!(r.is_err());
            // vendor I/O
            let r = m!(format!("{pass}: io 80 nop"), ssd.vendor_io_cmd(0x80, 1, [5, 0, 0, 0], &[], 0));
            assert_eq!(r.unwrap().1, 6);
            let r = m!(format!("{pass}: io 83 loopback 16 KiB"), ssd.vendor_io_cmd(0x83, 1, [0; 4], &big16k, 16384));
            assert_eq!(r.unwrap().0[16383], !3u8);
            let r = m!(format!("{pass}: io 84 status echo"), ssd.vendor_io_cmd(0x84, 1, [0x102, 1, 0, 0], &[], 0));
            assert!(r.is_err());
            // vendor log page and feature
            let l = m!(format!("{pass}: log C0"), ssd.get_log_page(0xC0, 128, false));
            assert_eq!(l.unwrap().len(), 128);
            let c = m!(format!("{pass}: set feature C0"), ssd.set_feature(0xC0, 3));
            assert!(c.status.is_success());
            let c = m!(format!("{pass}: get feature C0"), ssd.get_feature(0xC0));
            assert_eq!(c.dw0, 3);
        }
        // OTP and root of trust
        let lc = |to: u32| ssd.vendor_admin_cmd(0xCC, 0, [to, 0, 0, 0], &[], 0);
        let ids: Vec<u8> = (0..12u32).flat_map(|i| (i + 1).to_le_bytes()).collect(); // UID (4 words) and UDS (8)
        let r = m!("admin CC lifecycle -> manufacturing", lc(1));
        assert!(r.is_ok(), "{r:?}");
        let r = m!("admin C9 otp program", ssd.vendor_admin_cmd(0xC9, 0, [20, 0, 0, 0], &ids, 0));
        assert!(r.is_ok(), "{r:?}");
        let r = m!("admin CC lifecycle -> provisioned", lc(2));
        assert!(r.is_ok(), "{r:?}");
        let nonce = [9u8; 32];
        let r = m!("admin CB rot attest", ssd.vendor_admin_cmd(0xCB, 0, [0; 4], &nonce, 160));
        assert!(r.is_ok(), "{r:?}");
        rows
    }));
    let mut bad = Vec::new();
    for (n, a) in &rows {
        eprintln!("VENDOR {n}: {a} firmware allocations");
        if *a != 0 {
            bad.push(format!("{n}: {a}"));
        }
    }
    assert!(bad.is_empty(), "allocating vendor paths: {bad:?}");
}

/// Garbage collection, wear leveling and refresh run in the background task and relocate pages: no allocation after construction.
#[test]
fn garbage_collection_stays_off_the_heap() {
    let ssd = Ssd::new();
    let (n, gc) = sim::run(ssd.drive(async {
        let buf = ssd.host_alloc(MAX_XFER_BLOCKS * 4096);
        ssd.host_copy_in(buf, &vec![0xA5; MAX_XFER_BLOCKS * 4096]);
        // fill the logical space (warm-up, not counted)
        for lba in (0..LOGICAL_BLOCKS as u64).step_by(MAX_XFER_BLOCKS) {
            let n = (LOGICAL_BLOCKS as u64 - lba).min(MAX_XFER_BLOCKS as u64) as u32; // the last write stops at the end
            assert_eq!(ssd.write(lba, n, buf).await, nvme_rs::Status::Success);
        }
        let gc0 = ssd.ftl.borrow().stats().gc_runs;
        COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        let mut x = 12345u32;
        for _ in 0..12000 {
            x = x.wrapping_mul(1664525).wrapping_add(1013904223);
            let lba = (x >> 8) as u64 % LOGICAL_BLOCKS as u64;
            assert_eq!(ssd.write(lba, 1, buf).await, nvme_rs::Status::Success);
        }
        ssd.quiesce().await;
        ON.with(|o| o.set(false));
        (COUNT.with(Cell::get), ssd.ftl.borrow().stats().gc_runs - gc0)
    }));
    eprintln!("GC workload: {gc} GC runs, {n} allocations");
    assert!(gc > 50, "the workload did not exercise garbage collection");
    assert_eq!(n, 0, "garbage collection allocated");
}

/// Metadata and protection information: Format with PI, writes with and without a host metadata buffer, reads, Verify, Write Zeroes,
/// Write Uncorrectable, Dataset Management.
#[test]
fn protection_information_stays_off_the_heap() {
    use nvme_rs::pi::PiParams;
    let ssd = Ssd::new();
    let n = sim::run(ssd.drive(async {
        assert_eq!(ssd.format_nvm_pi(1, 1, 1, false, 0).await, NvmeStatus::SUCCESS);
        let data = ssd.host_alloc(8 * 4096);
        ssd.host_copy_in(data, &vec![0x3C; 8 * 4096]);
        let md = ssd.host_alloc(8 * 8);
        let gen = PiParams { pract: true, chk_guard: true, chk_ref: true, ..Default::default() };
        let chk = PiParams { chk_guard: true, chk_ref: true, ..Default::default() };
        // warm-up pass, then the counted one
        for counted in [false, true] {
            if counted {
                COUNT.with(|c| c.set(0));
                ON.with(|o| o.set(true));
            }
            assert_eq!(ssd.write_md(1, 0, 8, data, 0, gen).await, nvme_rs::Status::Success);
            assert_eq!(ssd.read_md(1, 0, 8, data, md, chk).await, nvme_rs::Status::Success);
            assert_eq!(ssd.verify_md(1, 0, 8, chk).await, nvme_rs::Status::Success);
            let _ = ssd.write_md(1, 8, 8, data, md, chk).await;
            let _ = ssd.write_zeroes(0, 4, false).await;
            let _ = ssd.write_uncorrectable(4, 2).await;
            let _ = ssd.trim(0, 8).await;
        }
        ON.with(|o| o.set(false));
        COUNT.with(Cell::get)
    }));
    eprintln!("PI workload: {n} allocations");
    assert_eq!(n, 0, "metadata / PI commands allocated");
}
