//! Panic record: building, parsing, the blocking write a panic handler does, torn writes, and what the controller does with a record at boot.
//!
//! Run:  cargo test --release --features sim --test panic_tests

use std::future::Future;

use ssd_dma_fw_embassy::nor::*;
use ssd_dma_fw_embassy::panicrec::*;
use ssd_dma_fw_embassy::{sim, Ssd};

const FLASH: usize = 4 * 1024 * 1024 + 4096 * 8; // the NOR layout of the other tests with room above it

fn boot_with<R, B: Future<Output = R>>(f: &SimNor, body: impl FnOnce(&'static Ssd) -> B) -> R {
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    sim::run(ssd.drive_with_nor(f.clone(), body(ssd))).expect("mount")
}

/// What the panic handler does, on the simulated chip (which needs the simulated clock).
fn persist_now(f: &SimNor, r: &PanicRecord) -> Result<(), ()> {
    sim::run(persist_async(&mut f.clone(), r))
}

fn rec(n: u32) -> PanicRecord {
    PanicRecord::build(12_345 + n as u64, "src/controller/fw.rs", 100 + n, format_args!("index out of bounds: the len is {n} but the index is {}", n + 9))
}

#[test]
fn a_record_round_trips_and_a_damaged_one_is_refused() {
    let r = rec(7);
    let p = PanicRecord::parse(r.bytes()).expect("valid");
    assert_eq!((p.file(), p.line(), p.uptime_ms()), ("src/controller/fw.rs", 107, 12_352));
    assert!(p.message().contains("index out of bounds"));
    assert!(format!("{p}").contains("panic at src/controller/fw.rs:107"));
    // every single byte flip is caught (header, texts, CRC)
    for i in 0..r.bytes().len() {
        let mut b = r.bytes().to_vec();
        b[i] ^= 0x10;
        assert!(PanicRecord::parse(&b).is_none(), "a flip of byte {i} went unnoticed");
    }
    // short, blank and erased data
    assert!(PanicRecord::parse(&r.bytes()[..20]).is_none());
    assert!(PanicRecord::parse(&[0xFF; 1024]).is_none());
    assert!(PanicRecord::parse(&[0; 1024]).is_none());
}

#[test]
fn long_texts_are_cut_and_never_overflow() {
    let long = "x".repeat(5000);
    let r = PanicRecord::build(1, &format!("a/very/long/{}/file.rs", "dir".repeat(60)), 9, format_args!("{long} é"));
    assert!(r.bytes().len() <= PANIC_REC_MAX);
    let p = PanicRecord::parse(r.bytes()).unwrap();
    assert!(p.file().ends_with("file.rs"), "{}", p.file());
    assert!(p.message().len() <= 400 && p.message().starts_with("xxx"));
    // a multi-byte character cut in the middle is dropped, not left half there
    let r = PanicRecord::build(1, "f.rs", 1, format_args!("{}{}", "é".repeat(300), "z"));
    assert!(PanicRecord::parse(r.bytes()).unwrap().message().chars().all(|c| c == 'é'));
}

#[test]
fn the_record_is_found_at_the_next_boot_and_survives_until_cleared() {
    let f: SimNor = SimNor::new(FLASH);
    // no record yet
    boot_with(&f, |ssd| async move {
        assert!(ssd.panic_last().is_none());
        assert_eq!(ssd.panic_found_at_boot(), 0);
    });
    // a panic handler writes one with the blocking path
    persist_now(&f, &rec(1)).expect("persist");
    assert_eq!(f.violations(), 0);
    boot_with(&f, |ssd| async move {
        let p = ssd.panic_last().expect("found");
        assert_eq!((p.line(), p.uptime_ms()), (101, 12_346));
        assert_eq!(ssd.panic_found_at_boot(), 1);
    });
    // still there after another boot, until it is cleared
    boot_with(&f, |ssd| async move {
        assert!(ssd.panic_last().is_some());
        ssd.panic_clear();
        ssd.nor_flush().await.unwrap();
    });
    boot_with(&f, |ssd| async move {
        assert!(ssd.panic_last().is_none());
    });
    // a newer panic replaces the old one
    persist_now(&f, &rec(2)).unwrap();
    persist_now(&f, &rec(3)).unwrap();
    boot_with(&f, |ssd| async move { assert_eq!(ssd.panic_last().unwrap().line(), 103) });
}

#[test]
fn a_panic_saved_by_the_firmware_goes_through_the_flush_service() {
    let f: SimNor = SimNor::new(FLASH);
    boot_with(&f, |ssd| async move {
        ssd.panic_save(rec(4));
        ssd.nor_flush().await.unwrap();
        assert_eq!(ssd.panic_last().unwrap().line(), 104);
    });
    boot_with(&f, |ssd| async move { assert_eq!(ssd.panic_last().unwrap().line(), 104) });
}

#[test]
fn a_write_cut_short_leaves_no_record_or_a_complete_one() {
    // power is lost after n flash operations of the panic handler's erase and write
    let mut seen_none = false;
    let mut seen_full = false;
    for n in 0..40u64 {
        let f: SimNor = SimNor::new(FLASH);
        persist_now(&f, &rec(1)).unwrap(); // an older record to be replaced
        f.cut_power_after(n);
        let r = persist_now(&f, &rec(2));
        f.restore_power();
        let found = {
            let mut found = None;
            let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
            sim::run(ssd.drive_with_nor(f.clone(), async { found = ssd.panic_last() })).unwrap();
            found
        };
        let line = found.as_ref().map(|p| p.line());
        match found {
            None => seen_none = true,
            Some(p) => {
                // an intact record: the new one, or (the cut came before the erase) the old one; never a mixture
                assert!(p.line() == 102 || p.line() == 101, "n={n}: line {}", p.line());
                assert!(p.message().contains("index out of bounds"));
                if p.line() == 102 {
                    seen_full = true;
                }
            }
        }
        if r.is_ok() {
            assert_eq!(line, Some(102), "n={n}: a write that returned Ok is there");
        }
    }
    assert!(seen_none && seen_full, "the sweep covers a lost record and a complete one");
}

#[cfg(feature = "shell")]
#[test]
fn the_shell_shows_and_clears_the_record() {
    let f: SimNor = SimNor::new(FLASH);
    persist_now(&f, &rec(5)).unwrap();
    boot_with(&f, |ssd| async move {
        let out = ssd.shell_exec("panic").await.to_string();
        assert!(out.contains("panic at src/controller/fw.rs:105"), "{out}");
        assert!(ssd.shell_exec("panic clear").await.to_string().contains("cleared"));
        assert!(ssd.shell_exec("panic").await.to_string().contains("no panic record"));
        ssd.nor_flush().await.unwrap();
    });
}

#[test]
fn a_flash_without_room_has_no_panic_storage() {
    // a flash exactly the size of the NOR layout leaves no sector for the record: panic_save is dropped, nothing breaks
    let lay = NorLayout::new::<SimNor>().total::<SimNor>();
    let f: SimNor = SimNor::new(lay);
    boot_with(&f, |ssd| async move {
        ssd.panic_save(rec(6));
        assert!(ssd.nor_flush().await.is_ok());
    });
    boot_with(&f, |ssd| async move { assert!(ssd.panic_last().is_none() || ssd.panic_found_at_boot() == 0) });
}
