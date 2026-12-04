//! The WebAssembly program type of the compute namespace (feature `cs-wasm`, docs/WASM.md): modules written here in the text format
//! (`wat`, a dev-dependency only) are loaded with Load Program, activated and run by Execute Program over SLM memory ranges.
//!
//! Run:  cargo test --release --features sim,cs-wasm --test wasm_tests

use nvme_rs::compute::*;
use nvme_rs::nvme::NvmeStatus;
use nvme_rs::config::CP_DEVICE_PROGRAMS;
use nvme_rs::Ssd;

mod common;
use common::run;

/// The first downloadable program slot.
const P: u16 = CP_DEVICE_PROGRAMS as u16;

fn wasm(text: &str) -> Vec<u8> {
    nvme_rs::wasm::pad_image(&wat::parse_str(text).expect("valid WebAssembly text"))
}

async fn install(ssd: &Ssd, pind: u16, text: &str) {
    ssd.cp_load_program(pind, PTYPE_WASM, None, &wasm(text)).await.unwrap();
    ssd.cp_activate(pind).await.unwrap();
}

/// Sums the bytes of the memory ranges, plus p1.
const SUM: &str = r#"(module
  (import "nvme" "mem_len" (func $len (result i64)))
  (import "nvme" "mem_read" (func $rd (param i64 i32 i32) (result i32)))
  (memory (export "memory") 1)
  (func (export "run") (param $p1 i64) (param $p2 i64) (result i64)
    (local $n i32) (local $i i32) (local $s i64)
    (local.set $n (i32.wrap_i64 (call $len)))
    (drop (call $rd (i64.const 0) (i32.const 0) (local.get $n)))
    (block $done (loop $l
      (br_if $done (i32.ge_u (local.get $i) (local.get $n)))
      (local.set $s (i64.add (local.get $s) (i64.load8_u (local.get $i))))
      (local.set $i (i32.add (local.get $i) (i32.const 1)))
      (br $l)))
    (i64.add (local.get $s) (local.get $p1))))"#;

#[test]
fn the_program_types_log_lists_webassembly() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let t = ssd.cp_program_types().await.unwrap();
        assert!(t.contains(&(PTYPE_WASM, 0, 1)), "{t:?}");
    });
}

#[test]
fn a_module_reads_the_memory_ranges_and_returns_a_result() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, P, SUM).await;
        ssd.slm_write(0, &[1, 2, 3, 4, 5, 6, 7, 8]).await.unwrap();
        assert_eq!(ssd.cp_execute(P, RangeSel::Ranges(&[(0, 8)]), &[], 100, 0).await, Ok(136));
        // each Execute is a new instance: the same result again
        assert_eq!(ssd.cp_execute(P, RangeSel::Ranges(&[(0, 4)]), &[], 0, 0).await, Ok(10));
    });
}

#[test]
fn a_module_writes_the_memory_ranges() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(
            &ssd,
            P,
            r#"(module
              (import "nvme" "mem_write" (func $wr (param i64 i32 i32) (result i32)))
              (memory (export "memory") 1)
              (data (i32.const 16) "wasm")
              (func (export "run") (param i64 i64) (result i64)
                (drop (call $wr (local.get 0) (i32.const 16) (i32.const 4)))
                (i64.const 0)))"#,
        )
        .await;
        assert_eq!(ssd.cp_execute(P, RangeSel::Ranges(&[(0, 16)]), &[], 3, 0).await, Ok(0));
        assert_eq!(&ssd.slm_read(0, 8).await.unwrap()[..], &[0, 0, 0, b'w', b'a', b's', b'm', 0]);
        // past the ranges: the run faults and the command fails
        assert_eq!(ssd.cp_execute(P, RangeSel::Ranges(&[(0, 16)]), &[], 14, 0).await, Err(NvmeStatus::INTERNAL_ERROR));
    });
}

#[test]
fn a_wasi_command_reads_its_program_data_prints_and_exits_with_a_status() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // _start: read the program data from fd 0, echo it to fd 1, exit with its length
        install(
            &ssd,
            P,
            r#"(module
              (import "wasi_snapshot_preview1" "fd_read" (func $rd (param i32 i32 i32 i32) (result i32)))
              (import "wasi_snapshot_preview1" "fd_write" (func $wr (param i32 i32 i32 i32) (result i32)))
              (import "wasi_snapshot_preview1" "proc_exit" (func $exit (param i32)))
              (memory (export "memory") 1)
              (func (export "_start")
                ;; iovec at 0: buffer 64, length 32; counts at 8
                (i32.store (i32.const 0) (i32.const 64))
                (i32.store (i32.const 4) (i32.const 32))
                (drop (call $rd (i32.const 0) (i32.const 0) (i32.const 1) (i32.const 8)))
                (i32.store (i32.const 4) (i32.load (i32.const 8)))
                (drop (call $wr (i32.const 1) (i32.const 0) (i32.const 1) (i32.const 12)))
                (call $exit (i32.load (i32.const 8)))))"#,
        )
        .await;
        assert_eq!(ssd.cp_execute(P, RangeSel::Ranges(&[(0, 8)]), b"hello, nvme", 0, 0).await, Ok(11));
        assert_eq!(ssd.cp_output(), b"hello, nvme");
    });
}

#[test]
fn a_runaway_module_stops_at_the_step_limit_and_a_trap_fails_the_command() {
    let ssd = Ssd::new();
    run(&ssd, async {
        install(&ssd, P, r#"(module (func (export "run") (param i64 i64) (result i64) (loop $l (br $l)) (i64.const 0)))"#).await;
        install(&ssd, P + 1, r#"(module (func (export "run") (param i64 i64) (result i64) unreachable))"#).await;
        assert_eq!(ssd.cp_execute(P, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Err(NvmeStatus::INTERNAL_ERROR));
        assert_eq!(ssd.cp_execute(P + 1, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Err(NvmeStatus::INTERNAL_ERROR));
        let s = ssd.cs_stats();
        assert_eq!((s.faults, s.runaways), (2, 1));
    });
}

#[test]
fn a_module_with_an_unknown_import_or_no_entry_point_is_refused() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let bad = [
            // a WASI function this drive does not provide
            r#"(module (import "wasi_snapshot_preview1" "path_open" (func (param i32 i32 i32 i32 i32 i64 i64 i32 i32) (result i32))) (func (export "run") (param i64 i64) (result i64) (i64.const 0)))"#,
            // a provided one with another signature
            r#"(module (import "nvme" "mem_len" (func (result i32))) (func (export "run") (param i64 i64) (result i64) (i64.const 0)))"#,
            // no run and no _start
            r#"(module (func (export "main") (result i32) (i32.const 0)))"#,
            // run of the wrong type
            r#"(module (func (export "run") (result i32) (i32.const 0)))"#,
        ];
        for text in bad {
            assert_eq!(ssd.cp_load_program(P, PTYPE_WASM, None, &wasm(text)).await, Err(NvmeStatus::INVALID_PROGRAM_DATA), "{text}");
        }
        assert_eq!(ssd.cp_load_program(P, PTYPE_WASM, None, b"not wasm").await, Err(NvmeStatus::INVALID_PROGRAM_DATA));
        // the padding is a custom section: every length loads
        for extra in 0..4 {
            let mut m = wat::parse_str(r#"(module (func (export "run") (param i64 i64) (result i64) (i64.const 7)))"#).unwrap();
            m.extend(std::iter::repeat_n(0u8, 0).chain([0u8, 1 + extra as u8, 0]).chain(std::iter::repeat_n(0xAA, extra))); // a custom section of its own
            let img = nvme_rs::wasm::pad_image(&m);
            assert_eq!(img.len() % 4, 0);
            assert!(img.starts_with(&m));
            ssd.cp_load_program(P, PTYPE_WASM, None, &img).await.unwrap();
            ssd.cp_activate(P).await.unwrap();
            assert_eq!(ssd.cp_execute(P, RangeSel::Ranges(&[(0, 8)]), &[], 0, 0).await, Ok(7), "{} bytes", m.len());
            ssd.cp_deactivate(P).await.unwrap();
        }
    });
}
