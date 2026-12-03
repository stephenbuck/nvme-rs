//! NOR persistence at run time (flush passes, saved features, the error log, namespaces, firmware images, log rotation) makes
//! no heap allocation on the firmware side.  Mounting and the host-side helpers are not counted.
//!
//! Run:  cargo test --release --features sim --test nor_heap_tests -- --nocapture

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use nvme_rs::fwupdate::*;
use nvme_rs::nor::*;
use nvme_rs::nvme::*;
use nvme_rs::time::sleep_ns;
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
            if !bt.contains("sim::advance_to_next") {
                if std::env::var_os("ALLOC_BT").is_some() {
                    // debugging aid: where does the allocation come from?
                    let lines: Vec<&str> = bt.lines().filter(|l| (l.contains("nvme_rs") || l.contains("at ./src")) && !l.contains("nor_heap_tests")).take(8).collect();
                    eprintln!("ALLOC from: {lines:#?}");
                }
                let _ = COUNT.try_with(|c| c.set(c.get() + 1));
                if ["Ssd>::worker::{closure", "Ssd>::admin_task", "Ssd>::selftest_task", "Ssd>::bg_task", "Ssd>::dispatcher", "Ssd>::irq_coalescer", "Ssd>::regs_task", "Ssd>::nor_service", "Ssd>::nor_flush_pass"].iter().any(|t| bt.contains(t)) {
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


const FLASH: usize = 4 * 1024 * 1024 + 4096 * 8;

fn payload(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)).collect()
}

#[test]
fn nor_processing_stays_off_the_heap() {
    let f = SimNor::<4>::new(FLASH);
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    let rows = sim::run(ssd.drive_with_nor(f.clone(), async move {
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
        // warm up: the first commands size queues and the like
        let _ = ssd.set_feature(FID_VOLATILE_WC, 1).await;
        let _ = ssd.nor_flush().await;
        ssd.ns_delete(1).await.unwrap(); // NSID 1 spans the media; make room for created namespaces
        let img = build_fw_image("n1", 0, &payload(20_000, 1));
        let img2 = build_fw_image("n2", 0, &payload(15_000, 2));
        for pass in ["cold", "warm"] {
            let c = m!(format!("{pass}: Set Features, save"), ssd.admin(AdminCmd::set_features(FID_VOLATILE_WC, (pass == "warm") as u32, true)));
            assert!(c.status.is_success());
            let c = m!(format!("{pass}: Set Features, save temp threshold"), ssd.admin(AdminCmd::set_features(FID_TEMP_THRESHOLD, 330 | (1 << 16), true)));
            assert!(c.status.is_success());
            m!(format!("{pass}: flush (SMART changed)"), async {
                let _ = ssd.get_feature(FID_ARBITRATION).await;
                ssd.nor_flush().await.unwrap();
            });
            // an error, then the deferred error log flush
            m!(format!("{pass}: error log flush"), async {
                let _ = ssd.admin(AdminCmd::set_features(0x7F, 0, false)).await;
                sleep_ns(300_000_000).await;
                ssd.nor_flush().await.unwrap();
            });
            let n = m!(format!("{pass}: Namespace Management create + attach"), async {
                let n = ssd.ns_create(100).await.unwrap();
                ssd.ns_attach(n).await.unwrap();
                n
            });
            m!(format!("{pass}: Namespace Management detach + delete"), async {
                ssd.ns_detach(n).await.unwrap();
                ssd.ns_delete(n).await.unwrap();
            });
            ssd.fw_download(if pass == "cold" { &img } else { &img2 }).await.unwrap();
            let st = m!(format!("{pass}: Firmware Commit (image write)"), ssd.fw_commit(2, 0));
            assert_eq!(st, NvmeStatus::SUCCESS);
            // a few hundred saved features: the log rotates several times
            let before = ssd.nor_stats().store.rotations;
            m!(format!("{pass}: 600 saves (log rotation)"), async {
                for i in 0..600u32 {
                    // a saveable feature with many values (Arbitration's AB field when coalescing is compiled out)
                    let (fid, v) = if cfg!(feature = "coalescing") { (FID_IRQ_COALESCING, i & 0x7F7F) } else { (FID_ARBITRATION, i & 7) };
                    let c = ssd.admin(AdminCmd::set_features(fid, v, true)).await;
                    assert!(c.status.is_success());
                }
            });
            assert!(ssd.nor_stats().store.rotations > before, "the log did rotate");
        }
        rows
    }))
    .expect("mount");
    let mut bad = 0;
    for (name, n) in &rows {
        eprintln!("{n:4}  {name}");
        // the one allowed allocation: the first image ever committed to a slot fills that slot's RAM copy in the
        // (stand-in) RoT slot store; re-committing an image that fits reuses the buffer
        let allowed = if name == "cold: Firmware Commit (image write)" { 1 } else { 0 };
        assert!(*n >= allowed, "{name}: expected the RoT slot's first fill to be counted");
        bad += *n - allowed;
    }
    assert_eq!(bad, 0, "NOR processing allocated");
}
