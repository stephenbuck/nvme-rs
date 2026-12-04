//! Allocation survey: how many heap allocations the firmware makes for the paths that earlier measurements did not cover (computational programs, the
//! parked Execute completions, the Persistent Memory Region, the newer shell commands, the reachability logs, the command set profile), and how many boxes
//! the asynchronous media calls make per command.  A survey prints numbers (`--nocapture`); only the rows that are known to be heap free assert.
//!
//! Run:  cargo test --release --features sim,full --test alloc_survey_tests -- --nocapture

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use nvme_rs::{sim, Ssd};

thread_local! {
    static COUNT: Cell<u64> = const { Cell::new(0) };
    static ON: Cell<bool> = const { Cell::new(false) };
    /// Allocations made on a firmware worker's stack (as opposed to the host helper code of this crate, which models the host).
    static FW_COUNT: Cell<u64> = const { Cell::new(0) };
    /// Boxes made for media futures (counted apart: the known one-box-per-media-call cost).
    static MEDIA: Cell<u64> = const { Cell::new(0) };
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
            if bt.contains("media::Media>::") && !bt.contains("sim::advance_to_next") {
                let _ = MEDIA.try_with(|c| c.set(c.get() + 1));
            }
            // the simulator's own timer queue (`schedule_wake`) is test infrastructure too (on hardware a timer is a register write)
            if !bt.contains("sim::advance_to_next") && !bt.contains("schedule_wake") && !bt.contains("media::Media>::") {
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


fn run_rows(ssd: &Ssd, f: impl std::future::Future<Output = Vec<(String, u64, u64, u64)>>) -> Vec<(String, u64, u64, u64)> {
    sim::run(ssd.drive(f))
}

macro_rules! m {
    ($rows:expr, $name:expr, $e:expr) => {{
        let fut = $e;
        COUNT.with(|c| c.set(0));
        FW_COUNT.with(|c| c.set(0));
        MEDIA.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        let _ = fut.await;
        ON.with(|o| o.set(false));
        $rows.push(($name.to_string(), FW_COUNT.with(|c| c.get()), COUNT.with(|c| c.get()), MEDIA.with(|c| c.get())));
    }};
}

fn show(rows: &[(String, u64, u64, u64)]) {
    for (n, fw, all, media) in rows {
        eprintln!("SURVEY {n}: firmware {fw}, with host helpers {all}, media boxes {media}");
    }
}

#[test]
fn media_boxes_per_command() {
    use nvme_rs::Op;
    let ssd = Ssd::new();
    let rows = run_rows(&ssd, async {
        let mut rows = Vec::new();
        let buf = ssd.host_alloc(64 * 4096);
        ssd.host_copy_in(buf, &vec![0x5A; 64 * 4096]);
        for _ in 0..2 {
            let _ = ssd.execute(Op::Write, 100, 32, buf).await; // warm up
        }
        // and through to the NAND, sizes mixed: the cipher's buffer pool (encryption) grows once to the most writes in flight
        let _ = ssd.execute(Op::Flush, 0, 0, buf).await;
        for n in [1u32, 8, 32] {
            let _ = ssd.execute(Op::Write, 100, n, buf).await;
        }
        for n in [1u32, 8, 32] {
            m!(rows, format!("write {n} blocks"), ssd.execute(Op::Write, 100, n, buf));
        }
        for n in [1u32, 8, 32] {
            m!(rows, format!("read {n} blocks"), ssd.execute(Op::Read, 100, n, buf));
        }
        m!(rows, "flush", ssd.execute(Op::Flush, 0, 0, buf));
        m!(rows, "trim 8", ssd.execute(Op::Trim, 100, 8, buf));
        rows
    });
    show(&rows);
    // firmware allocations stay zero (media boxes are counted apart)
    assert!(rows.iter().all(|r| r.1 == 0), "{rows:?}");
}

#[cfg(feature = "cs")]
#[test]
fn compute_and_the_parked_completions() {
    use nvme_rs::compute::*;
    let ssd = Ssd::new();
    let rows = run_rows(&ssd, async {
        let mut rows = Vec::new();
        ssd.slm_write(0, &vec![1u8; 4096]).await.unwrap();
        ssd.cp_activate(DP_CRC32 as u16).await.unwrap();
        ssd.cp_activate(DP_FILL as u16).await.unwrap();
        // warm up (first parked entry grows the list)
        let _ = ssd.cp_execute(DP_CRC32 as u16, RangeSel::Ranges(&[(0, 4096)]), &[], 0, 0).await;
        m!(rows, "execute device program (CRC-32 of 4 KiB)", ssd.cp_execute(DP_CRC32 as u16, RangeSel::Ranges(&[(0, 4096)]), &[], 0, 0));
        m!(rows, "execute device program (fill 4 KiB)", ssd.cp_execute(DP_FILL as u16, RangeSel::Ranges(&[(0, 4096)]), &[], 0x5A, 0));
        m!(rows, "execute with a range set", async {
            let set = ssd.cp_create_range_set(&[(0, 4096)]).await.unwrap();
            ssd.cp_execute(DP_CRC32 as u16, RangeSel::Set(set), &[], 0, 0).await
        });
        rows
    });
    show(&rows);
}

#[cfg(feature = "cs")]
#[test]
fn queued_executes_allocate_once_each_and_the_parked_list_does_not_grow() {
    use nvme_rs::compute::*;
    use nvme_rs::nvme::*;
    use nvme_rs::Op;
    let ssd = Ssd::new();
    let (first, second) = sim::run(ssd.drive(async {
        ssd.cp_activate(DP_CRC32 as u16).await.unwrap();
        ssd.slm_write(0, &[1u8; 64]).await.unwrap();
        let buf = ssd.host_alloc(4096);
        let (_, _, data) = Ssd::build_exec_buffer(RangeSel::Ranges(&[(0, 64)]), &[]);
        ssd.host_copy_in(buf, &data);
        let cdw = exec_cdw(DP_CRC32 as u16, 0, 1, data.len() as u32, 0, 0);
        let burst = |n: usize| {
            let t: Vec<_> = (0..n).map(|_| ssd.submit_cmd(1, Op::Execute, NSID_COMPUTE, cdw, buf).unwrap()).collect();
            t
        };
        COUNT.with(|c| c.set(0));
        FW_COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        let t = burst(20);
        for x in t {
            ssd.wait(x).await;
        }
        ON.with(|o| o.set(false));
        let first = FW_COUNT.with(Cell::get);
        FW_COUNT.with(|c| c.set(0));
        ON.with(|o| o.set(true));
        let t = burst(20);
        for x in t {
            ssd.wait(x).await;
        }
        ON.with(|o| o.set(false));
        (first, FW_COUNT.with(Cell::get))
    }));
    eprintln!("SURVEY 20 queued Executes: first burst {first} firmware allocations, second burst {second}");
    // Measured: one allocation per Execute, from `Ssd::staging` (a `to_vec` of the worker staging buffer).  The parked list itself
    // (`Vec<Parked>`) only grows on the first pushes.  Bound the number so a regression shows, but do not pretend it is zero.
    assert!(second <= 20, "more than one allocation per Execute: {second}");
}

#[cfg(all(feature = "pmr", feature = "pcie"))]
#[test]
fn the_persistent_memory_region() {
    use nvme_rs::pcie::{CMD_BME, CMD_MSE};
    use nvme_rs::pmr::*;
    let ssd = Ssd::new();
    let rows = run_rows(&ssd, async {
        let mut rows = Vec::new();
        ssd.pcie_cfg_write(0x04, (CMD_MSE | CMD_BME) as u32);
        assert!(ssd.pmr_enable(BAR4_DEFAULT));
        embassy_time::Timer::after_millis(2).await;
        m!(rows, "PMR BAR write, durable at once", async { ssd.pcie_mem_write(BAR4_DEFAULT, 8, 1) });
        ssd.pmr_set_lossy(true);
        m!(rows, "PMR BAR write, lossy (undo log entry)", async { ssd.pcie_mem_write(BAR4_DEFAULT, 8, 2) });
        m!(rows, "PMR BAR read (barrier)", async { ssd.pcie_mem_read(BAR4_DEFAULT, 8) });
        rows
    });
    show(&rows);
}

#[cfg(feature = "shell")]
#[test]
fn the_newer_shell_commands() {
    let ssd = Ssd::new();
    let rows = run_rows(&ssd, async {
        let mut rows = Vec::new();
        for c in ["lba 1 7", "blocks", "crypto otp", "crypto rot", "zones zrwa", "streams", "crypto opal", "crypto", "crypto keys", "nswp", "pi", "virt", "snap", "diff", "topology", "watch 2 1 echo hi"] {
            let _ = ssd.shell_exec(c).await; // warm up
            m!(rows, c, ssd.shell_exec(c));
        }
        rows
    });
    show(&rows);
}

