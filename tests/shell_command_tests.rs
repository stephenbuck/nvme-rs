//! Shell commands (feature `shell`): categories, inspection, data path, command log and trace, faults, aliases, line editor.
//!
//! Run:  cargo test --release --features sim --test shell_command_tests

use embassy_futures::join::join;
use embassy_time::Timer;
mod common;
use nvme_rs::shell::*;
use nvme_rs::{sim, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

fn session(ssd: &Ssd, script: &[&str]) -> String {
    let term = SimTerminal::new();
    run(ssd, async {
        let t2 = term.clone();
        let driver = async {
            for item in script {
                Timer::after_millis(20).await;
                term.type_str(item);
            }
            Timer::after_millis(20).await;
            term.close();
        };
        let mut io = t2;
        let _ = join(ssd.shell_run(&mut io), driver).await;
    });
    term.output()
}

#[test]
fn help_lists_categories() {
    let ssd = Ssd::new();
    ssd.shell_register("hello", "greet", |_, _, o| {
        use std::fmt::Write;
        let _ = writeln!(o, "hi");
    });
    run(&ssd, async {
        let h = ssd.shell_exec("help").await;
        assert!(!h.is_truncated(), "{h}");
        for c in ["system", "health", "controller", "trace", "firmware", "data", "test", "hardware", "shell", "other", "read", "bench", "lastcmd", "hello"] {
            assert!(h.contains(c), "help lacks {c}:\n{h}");
        }
        let d = ssd.shell_exec("help data").await;
        assert!(d.contains("read") && d.contains("bench") && !d.contains("uptime"), "{d}");
        assert!(ssd.shell_exec("help read").await.contains("read blocks"));
        assert!(ssd.shell_exec("read -h").await.starts_with("read:"));
        let all = ssd.shell_exec("help all 1").await;
        assert!(!all.is_truncated() && all.contains("aer") && all.contains("page 1 of"), "{all}");
        assert!(ssd.shell_exec("help all 3").await.contains("write"));
        assert!(ssd.shell_exec("help nonsense").await.contains("no such"));
        // every extended command is in a category (none falls into `other` except registered ones)
        let other = ssd.shell_exec("help other").await;
        assert!(other.contains("hello") && !other.contains("regs"), "{other}");
    });
}

#[test]
fn inspection_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let r = ssd.shell_exec("regs").await;
        assert!(r.contains("CAP") && r.contains("CSTS") && r.contains("VS"), "{r}");
        let c = ssd.shell_exec("identify ctrl").await;
        assert!(c.contains("MDTS") && c.contains("CTRATT") && c.contains("NN "), "{c}");
        let n = ssd.shell_exec("identify ns 1").await;
        assert!(n.contains("NSZE") && n.contains("LBAF0"), "{n}");
        assert!(ssd.shell_exec("identify list").await.contains("active namespaces: 1 (NVM)"));
        let f = ssd.shell_exec("features get kato").await;
        assert!(f.contains("kato"), "{f}");
        assert!(ssd.shell_exec("features set kato 12400").await.contains(": Success"));
        assert!(ssd.shell_exec("features get 0x0f").await.contains("12400"));
        assert!(ssd.shell_exec("features get zzz").await.contains("usage"));
        assert!(ssd.shell_exec("log 2").await.contains("critical warning"), "decoded");
        assert!(ssd.shell_exec("log 3").await.contains("slot"));
        assert!(ssd.shell_exec("log 1").await.contains("errors in total"));
        assert!(ssd.shell_exec("log 2 32").await.starts_with("0000:"), "a byte count gives the hex dump");
        assert!(ssd.shell_exec("logpage 2").await.contains("command not found"), "merged into `log`");
        assert!(ssd.shell_exec("time").await.contains("uptime"));
        let d = ssd.shell_exec("dumpstate").await;
        assert!(d.contains("last commands") && !d.is_truncated(), "{d}");
    });
}

#[test]
fn data_path_and_destructive_confirmation() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("write 1 10 a5 2").await.contains("usage"), "write without confirm must refuse");
        assert!(ssd.shell_exec("write 1 10 a5 2 confirm").await.contains("Success"));
        let r = ssd.shell_exec("read 1 10 2").await;
        assert!(r.contains("Success") && r.contains("a5 a5 a5 a5"), "{r}");
        let h = ssd.shell_exec("hexdump 4096 16").await;
        assert!(h.contains("01000:") && h.contains("a5 a5"), "{h}");
        assert!(ssd.shell_exec("write 1 20 inc confirm").await.contains("Success"));
        assert!(ssd.shell_exec("read 1 20").await.contains("00 01 02 03"));
        let v = ssd.shell_exec("verify 1 10 4").await;
        assert!(v.contains("verified 4 blocks"), "{v}");
        assert!(ssd.shell_exec("fill 1 30 8 5a").await.contains("usage"));
        assert!(ssd.shell_exec("fill 1 30 8 5a confirm").await.contains("filled 8 of 8"));
        assert!(ssd.shell_exec("read 1 37").await.contains("5a 5a 5a"));
        assert!(ssd.shell_exec("trim 1 30 8").await.contains("usage"));
        assert!(ssd.shell_exec("trim 1 30 8 confirm").await.contains("Success"));
        assert!(ssd.shell_exec("read 1 37").await.contains("00 00 00 00"));
        assert!(ssd.shell_exec("read 1 0 999").await.contains("n must be"));
        let b = ssd.shell_exec("bench 1 rand r 1").await;
        assert!(b.contains("IOPS") && b.contains("0 errors"), "{b}");
        assert!(ssd.shell_exec("bench 1 seq w 1").await.contains("usage"), "write bench needs confirm");
    });
}

#[test]
fn command_log_and_trace() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("write 1 1 11 confirm").await;
        ssd.shell_exec("read 1 1").await;
        let l = ssd.shell_exec("lastcmd 4").await;
        assert!(l.contains("read") && l.contains("write") && l.contains("lba 1"), "{l}");
        // admin commands are logged too
        ssd.shell_exec("identify ctrl").await;
        let l = ssd.shell_exec("lastcmd 2").await;
        assert!(l.contains("admin") && l.contains("identify"), "{l}");
        assert!(ssd.shell_exec("cmds").await.contains("0 in flight"));

        // trace: off by default, filters apply
        assert!(ssd.shell_exec("trace dump").await.contains("0 of 0"));
        assert!(ssd.shell_exec("trace on op=read").await.contains("op read*"));
        ssd.shell_exec("read 1 2").await;
        ssd.shell_exec("write 1 2 22 confirm").await;
        let t = ssd.shell_exec("trace dump").await;
        assert!(t.contains("read") && !t.contains("write"), "{t}");
        assert!(ssd.shell_exec("trace filter").await.contains("tracing on"));
        ssd.shell_exec("trace clear").await;
        ssd.shell_exec("trace on err").await;
        ssd.shell_exec("read 1 3").await;
        assert!(ssd.shell_exec("trace dump").await.contains("0 of 0"), "successful commands are filtered out");
        ssd.shell_exec("inject uncorrectable 3").await;
        ssd.shell_exec("read 1 3").await;
        let t = ssd.shell_exec("trace dump").await;
        assert!(t.contains("lba 3") && !t.contains("Success"), "{t}");
        assert!(ssd.shell_exec("trace on bogus").await.contains("unknown filter"));
        assert!(ssd.shell_exec("trace off").await.contains("off"));
        // the rings are bounded
        for i in 0..40 {
            ssd.shell_exec(&format!("read 1 {i}")).await;
        }
        let l = ssd.shell_exec("lastcmd 99").await;
        assert!(l.contains("16 of 16 kept"), "{l}");
    });
}

#[test]
fn faults_latency_and_wear() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("write 1 5 77 confirm").await;
        ssd.shell_exec("read 1 5").await;
        let base = ssd.fw.stats.borrow().lat_max[0];
        assert!(ssd.shell_exec("inject delay 500 2").await.contains("2 completions"));
        ssd.shell_exec("read 1 5").await;
        let after = ssd.fw.stats.borrow().lat_max[0];
        assert!(after >= base + 400_000, "delay must show in the read latency: {base} -> {after}");
        assert!(ssd.shell_exec("inject list").await.contains("1 delayed so far") || ssd.shell_exec("inject list").await.contains("delayed so far"));
        ssd.shell_exec("inject clear").await;
        assert!(ssd.shell_exec("inject list").await.contains("on the next 0"));
        assert!(ssd.shell_exec("inject bitflip 5 3").await.contains("3 extra bit errors"));
        assert!(ssd.shell_exec("inject bitflip 999999 3").await.contains("usage"));
        assert!(ssd.shell_exec("inject uncorrectable 7 2").await.contains("2 LBAs"));
        assert!(!ssd.shell_exec("read 1 8").await.contains("Success"));
        ssd.shell_exec("inject clear").await;

        let l = ssd.shell_exec("lat").await;
        assert!(l.contains("read") && l.contains("p99.9"), "{l}");
        assert!(ssd.shell_exec("lat reset").await.contains("cleared"));
        assert!(ssd.shell_exec("lat").await.contains("no samples"));
        let w = ssd.shell_exec("wear").await;
        assert!(w.contains("erase count") && w.contains("most worn"), "{w}");
        assert!(ssd.shell_exec("blocks bad").await.contains("bad blocks"));
        let s = ssd.shell_exec("scrub 16").await;
        assert!(s.contains("scrubbed") && s.contains("uncorrectable"), "{s}");
        assert!(ssd.shell_exec("scrub reset").await.contains("LBA 0"));
        assert!(ssd.shell_exec("powerfail nssr").await.contains("usage: powerfail nssr confirm"));
        assert!(!ssd.shell_exec("help").await.contains("\n  pf "), "pf is folded into powerfail");
        assert!(ssd.shell_exec("selftest nope").await.contains("usage"));
    });
}

#[test]
fn namespaces_ratelimit_and_aliases() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("ns create 64").await.contains("failed"), "namespace 1 owns all the flash");
        assert!(ssd.shell_exec("ns delete 1").await.contains("usage"));
        assert!(ssd.shell_exec("ns delete 1 confirm").await.contains("deleted namespace 1"));
        let c = ssd.shell_exec("ns create 64").await;
        let id: u32 = c.split("created namespace ").nth(1).and_then(|r| r.split_whitespace().next()).and_then(|n| n.parse().ok()).unwrap_or_else(|| panic!("{c}"));
        assert!(ssd.shell_exec(&format!("ns attach {id}")).await.contains("attached"));
        assert!(ssd.shell_exec("ns").await.contains(&format!("nsid {id}")));
        assert!(ssd.shell_exec(&format!("ns detach {id}")).await.contains("detached"));
        assert!(ssd.shell_exec(&format!("ns delete {id} confirm")).await.contains("deleted"));
        assert!(ssd.shell_exec("ratelimit set 0 1000 0 100").await.contains("ratelimit set"));
        assert!(ssd.shell_exec("ratelimit show").await.contains("1000 IOPS"));

        // utilities
        assert_eq!(ssd.shell_exec("echo a  b").await.as_str(), "a b\n");
        let r = ssd.shell_exec("repeat 3 echo x").await;
        assert_eq!(r.as_str(), "x\nx\nx\n");
        assert!(ssd.shell_exec("repeat 99 echo x").await.contains("usage"));
        assert_eq!(ssd.shell_exec("echo one; echo two").await.as_str(), "one\ntwo\n");
        assert_eq!(ssd.shell_exec("echo \"a;b\"").await.as_str(), "a;b\n");
        assert_eq!(ssd.shell_exec("alias both \"echo p; echo q\"").await.as_str(), "");
        assert_eq!(ssd.shell_exec("both").await.as_str(), "p\nq\n");
        assert_eq!(ssd.shell_exec("run both").await.as_str(), "p\nq\n");
        assert_eq!(ssd.shell_exec("alias e echo").await.as_str(), "");
        assert_eq!(ssd.shell_exec("e hi there").await.as_str(), "hi there\n");
        assert!(ssd.shell_exec("alias").await.contains("both = echo p; echo q"));
        assert!(ssd.shell_exec("alias status echo").await.contains("bad name"), "an alias must not hide a command");
        assert!(ssd.shell_exec("unalias both").await.is_empty());
        assert!(ssd.shell_exec("both").await.contains("not found"));
        assert_eq!(ssd.shell_exec("more echo paged").await.as_str(), "paged\n");
    });
}

#[test]
fn line_editor_history_completion_and_paging() {
    let ssd = Ssd::new();
    // Up arrow recalls the previous line
    let out = session(&ssd, &["echo first\r", "echo second\r", "\x1b[A\x1b[A\r"]);
    assert_eq!(out.matches("first").count(), 4, "typed, output, recalled line shown, output again: {out}");
    // Tab completes a unique prefix
    let out = session(&ssd, &["upti\t\r"]);
    assert!(out.contains("uptime"), "{out}");
    // ambiguous prefix lists the candidates
    let out = session(&ssd, &["re\t\r"]);
    assert!(out.contains("read") && out.contains("regs") && out.contains("reset"), "{out}");
    // and a unique one completes in place
    let out = session(&ssd, &["wri\t1 2\r"]);
    assert!(out.contains("ssd> write 1 2"), "{out}");
    // paging: `more help all` stops after a page and `q` ends it
    let out = session(&ssd, &["more help all\r", "q"]);
    assert!(out.contains("--More--"), "{out}");
}

/// `identify` decodes every command set's namespace, not only NVM: each shows its command set and its CNS 05h structure.
#[cfg(all(feature = "kv", feature = "zns", feature = "cs"))]
#[test]
fn identify_knows_every_command_set() {
    // a new drive has neither: the shell says so instead of sending to NSID 0
    let fresh = Ssd::new();
    run(&fresh, async {
        let s = fresh.shell_exec("identify kv").await;
        assert!(s.contains("no kv namespace"), "{s}");
    });
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let k = ssd.shell_exec("identify kv").await;
        assert!(k.contains("namespace 4: key value command set") && k.contains("KVF0: max key "), "{k}");
        assert_eq!(k.to_string(), ssd.shell_exec("identify ns 4").await.to_string(), "a name is its namespace");
        let z = ssd.shell_exec("identify zns").await;
        assert!(z.contains("namespace 5: zoned command set") && z.contains("NSZE") && z.contains("ZSZE") && z.contains("MAR "), "{z}");
        let c = ssd.shell_exec("identify compute").await;
        assert!(c.contains("computational programs command set") && c.contains("MAXACT"), "{c}");
        let m = ssd.shell_exec("identify slm").await;
        assert!(m.contains("subsystem local memory command set") && m.contains("MCMCL"), "{m}");
        let n = ssd.shell_exec("identify ns 1").await;
        assert!(n.contains("NVM command set") && !n.contains("CNS 05h"), "{n}");
        let l = ssd.shell_exec("identify list").await;
        assert!(l.contains("4 (key value)") && l.contains("5 (zoned)"), "{l}");
        let zc = ssd.shell_exec("identify ctrl zns").await;
        assert!(zc.contains("ZASL") && zc.contains("version"), "{zc}");
        assert!(ssd.shell_exec("identify ctrl kv").await.contains("no fields"));
        assert!(ssd.shell_exec("identify ctrl bogus").await.contains("usage"));
        assert!(ssd.shell_exec("identify ns 77").await.contains("identify ns 77: "), "an NSID out of range is the controller's error");
    });
}
