//! The inspection commands added to the shell: `lba`, `blocks`, `otp`, `rot`, `zones zrwa`, `streams`, `opal`, `nswp`, `pi`, `virt`, `snap` / `diff`, `watch`,
//! and the `ns create` options.
//!
//! Run:  cargo test --release --features sim,shell --test shell_more_tests

use nvme_rs::{sim, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

#[test]
fn lba_follows_a_block_to_its_page() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let o = ssd.shell_exec("lba 1 7").await.to_string();
        assert!(o.contains("FTL lba") && o.contains("not mapped"), "{o}");
        ssd.shell_exec("write 1 7 inc 1 confirm").await;
        ssd.shell_exec("write 1 8 inc 1 confirm").await;
        let o = ssd.shell_exec("lba 1 7").await.to_string();
        assert!(o.contains("lives at   die ") && o.contains("(channel ") && o.contains(", page ") && o.contains("physical page"), "{o}");
        assert!(o.contains("pages valid, state open") && o.contains("erased 0 times"), "a fresh block, still being filled: {o}");
        let lives = o.lines().find(|l| l.contains("lives at")).unwrap().to_string();
        let o8 = ssd.shell_exec("lba 1 8").await.to_string();
        assert!(!o8.contains(&lives), "two blocks, two places: {o8}");
        let o = ssd.shell_exec("lba 1 99999999").await.to_string();
        assert!(o.contains("past the end"), "{o}");
        assert!(ssd.shell_exec("lba 1").await.to_string().contains("usage"));
    });
}

#[test]
fn blocks_map_counts_every_block() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let o = ssd.shell_exec("blocks").await.to_string();
        assert!(o.contains("die 0") && o.contains("free ") && o.contains("bad "), "{o}");
        let total: usize = ["free", "open", "full", "bad"].iter().map(|k| o.split(k).nth(1).and_then(|r| r.split_whitespace().next()).and_then(|n| n.parse::<usize>().ok()).unwrap_or(0)).sum();
        assert_eq!(total, nvme_rs::config::TOTAL_BLOCKS, "{o}");
    });
}

#[test]
fn snap_and_diff_show_only_what_changed() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("diff").await.to_string().contains("run `snap` first"));
        ssd.shell_exec("snap").await;
        assert!(ssd.shell_exec("diff").await.to_string().contains("nothing changed"));
        ssd.shell_exec("write 1 0 0x5a 4 confirm").await;
        let d = ssd.shell_exec("diff").await.to_string();
        assert!(d.contains("writes") && !d.contains("trims"), "{d}");
        ssd.shell_exec("snap clear").await;
        assert!(ssd.shell_exec("diff").await.to_string().contains("run `snap` first"));
    });
}

#[test]
fn watch_runs_the_command_repeatedly() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let o = ssd.shell_exec("watch 3 10 echo hi").await.to_string();
        assert_eq!(o.matches("hi\n").count(), 3, "{o}");
        assert!(o.contains("--- 3/3"), "{o}");
        assert!(ssd.shell_exec("watch 99 10 echo hi").await.to_string().contains("usage"));
    });
}

#[cfg(all(feature = "otp", feature = "rot"))]
#[test]
fn otp_and_rot_show_the_security_state() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let o = ssd.shell_exec("crypto otp").await.to_string();
        assert!(o.contains("lifecycle") && o.contains("secure boot") && o.contains("minimum security version"), "{o}");
        let r = ssd.shell_exec("crypto rot").await.to_string();
        assert!(r.contains("boot ") && r.contains("attestations"), "{r}");
    });
}

#[cfg(feature = "nswp")]
#[test]
fn nswp_pi_opal_virt_and_streams_views() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("ns wp").await.to_string().contains("commands refused"));
        assert!(ssd.shell_exec("pi").await.to_string().contains("LBAF"));
        assert!(ssd.shell_exec("crypto opal").await.to_string().contains("Opal locking SP"));
        assert!(ssd.shell_exec("virt").await.to_string().contains("secondary 1"));
        #[cfg(feature = "streams")]
        assert!(ssd.shell_exec("streams").await.to_string().contains("Streams: disabled"));
        assert!(ssd.shell_exec("zones zrwa").await.to_string().contains("no zone has"));
    });
}

#[test]
fn ns_create_takes_shared_and_group() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("ns delete 1 confirm").await; // namespace 1 owns all the flash
        let o = ssd.shell_exec("ns create 64 shared group 2").await.to_string();
        assert!(o.contains("created namespace") && o.contains("shareable"), "{o}");
        let bad = ssd.shell_exec("ns create 64 group 9").await.to_string();
        assert!(bad.contains("create failed"), "{bad}");
        assert!(ssd.shell_exec("ns create 64 bogus").await.to_string().contains("usage"));
        let t = ssd.shell_exec("topology").await.to_string();
        assert!(t.contains("ANA group:"), "{t}");
    });
}
