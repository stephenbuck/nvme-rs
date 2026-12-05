//! Shell: command execution, line editing over a terminal, status commands with NOR / ADC attached.
//!
//! Run:  cargo test --release --features sim --test shell_tests

use embassy_futures::join::join;
use embassy_time::Timer;
use nvme_rs::adc::*;
mod common;
use nvme_rs::config::*;
use nvme_rs::fwupdate::*;
use nvme_rs::nor::*;
use nvme_rs::nvme::*;
use nvme_rs::shell::*;
use nvme_rs::{sim, Ssd, Status};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

#[test]
fn commands_and_registration() {
    let ssd = Ssd::new();
    ssd.shell_register("hello", "greet", |_, a, o| {
        use std::fmt::Write;
        let _ = writeln!(o, "hello {}", a.join("+"));
    });
    run(&ssd, async {
        let h = ssd.shell_exec("help").await;
        for c in ["status", "smart", "temp", "errors", "fw", "nor", "boot", "queues", "features", "ftl", "log", "tasks", "hello"] {
            assert!(h.contains(c), "help lacks {c}:\n{h}");
        }
        assert_eq!(ssd.shell_exec("hello a \"b c\"  d").await, "hello a+b c+d\n"); // quoting
        // help lists every command once, in name order
        let mut all = String::new();
        for page in 1..10 {
            let p = ssd.shell_exec(&format!("help all {page}")).await;
            assert!(!p.is_truncated(), "{p}");
            all += &p.lines().filter(|l| l.starts_with("  ")).map(|l| format!("{l}\n")).collect::<String>();
            if !p.contains("help all <n>") {
                break;
            }
        }
        let all = format!("commands:\n{all}");
        let names: Vec<&str> = all.lines().skip(1).map(|l| l.split_whitespace().next().unwrap()).collect();
        let mut sorted = names.clone();
        sorted.sort();
        sorted.dedup();
        assert_eq!(names, sorted, "help all is sorted and has no duplicates:\n{all}");
        assert_eq!(ssd.shell_exec("   ").await, "");
        assert!(ssd.shell_exec("frobnicate").await.contains("command not found"));
        assert_eq!(ssd.shell_exec("debug").await, ""); // the empty stub
        assert_eq!(ssd.shell_exec("debug a b").await, "");
        assert!(h.contains("debug"), "help lists it");
        // a registered command replaces a built-in of the same name
        ssd.shell_register("uptime", "mine", |_, _, o| o.push_str("custom\n"));
        assert_eq!(ssd.shell_exec("uptime").await, "custom\n");
        let mut h2 = String::new();
        for page in 1..=10 {
            h2 += &ssd.shell_exec(&format!("help all {page}")).await; // as many pages as there are commands
        }
        assert_eq!(h2.matches("  uptime ").count(), 1, "the registered uptime hides the built-in one");
        assert!(h2.contains("mine"));

        let s = ssd.shell_exec("status").await;
        for k in ["uptime", "firmware", "NVMe 2.4", "temperature", "queues", "nor", "not attached", "power cycles"] {
            assert!(s.contains(k), "status lacks {k}:\n{s}");
        }
        assert!(ssd.shell_exec("version").await.contains("0.2.0"));
        let b = ssd.shell_exec("board").await.to_string();
        let p = nvme_rs::platform::PLATFORM;
        assert!(b.contains(&format!("board         {} ({})", p.description, p.name)), "{b}");
        for k in ["clock", "host link", "data on", "size set      default", "media       FTL", "NAND        simulated NAND (RAM model)", "DMA copy    cpu (memcpy)", "NOR         not attached", "compute     eBPF interpreter"] {
            assert!(b.contains(k), "board lacks {k}:\n{b}");
        }
        assert!(ssd.shell_exec("tasks").await.contains("no supervisor"));
        assert!(ssd.shell_exec("nor").await.contains("no NOR"));
        assert!(ssd.shell_exec("led").await.contains("command not found"), "`led` was removed");
        assert!(ssd.shell_exec("features").await.contains("volatile write cache true"));
        let out = ssd.shell_exec("ftl").await.to_string();
        assert!(out.contains("free blocks"), "{out}");
        let gc = if cfg!(feature = "gc-cost-benefit") { "cost-benefit" } else { "greedy" };
        assert!(out.contains("media: FTL") && out.contains("NAND driver: simulated NAND (RAM model)") && out.contains(&format!("GC policy: {gc}")), "{out}");
        assert!(ssd.shell_exec("watchdog").await.contains("fed 0 times"));
    });
}

#[test]
fn smart_errors_temp_queues_follow_the_controller() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let hb = ssd.host_alloc(PAGE_SIZE);
        for l in 0..4 {
            assert_eq!(ssd.write(l, 1, hb).await, Status::Success);
        }
        assert_ne!(ssd.read(LOGICAL_BLOCKS as u64 + 7, 1, hb).await, Status::Success);
        let s = ssd.shell_exec("smart").await;
        assert!(s.contains("host write commands   4"), "{s}");
        assert!(s.contains("error log entries     1"), "{s}");
        let e = ssd.shell_exec("errors").await;
        assert!(e.contains("1 errors in total"), "{e}");
        assert!(e.contains(&format!("lba {}", LOGICAL_BLOCKS as u64 + 7)), "{e}");
        assert_eq!(ssd.shell_exec("errors 0").await.lines().count(), 1);

        // temperature override and the warning bit
        assert!(ssd.shell_exec("temp").await.contains("source: model"));
        assert!(ssd.shell_exec("temp set 360").await.contains("override 360 K"));
        let t = ssd.shell_exec("temp").await;
        assert!(t.contains("source: override") && t.contains("360 K"), "{t}");
        assert!(ssd.shell_exec("temp set off").await.contains("removed"));
        assert!(ssd.shell_exec("temp set x").await.contains("usage"));

        // queues
        let before = ssd.shell_exec("queues").await;
        assert!(!before.contains("SQ 3"), "{before}");
        ssd.create_io_queue_pair(3, 16).await.unwrap();
        let q = ssd.shell_exec("queues").await;
        assert!(q.contains("SQ 3") && q.contains("CQ 3"), "{q}");
        // log page dump: SMART log, first bytes
        let l = ssd.shell_exec("log 2 32").await;
        assert_eq!(l.lines().count(), 2, "{l}");
        assert!(l.starts_with("0000:"));
        assert!(ssd.shell_exec("log zz").await.contains("usage"));
        assert!(ssd.shell_exec("log 77").await.contains("InvalidLogPage") || ssd.shell_exec("log 77").await.contains("log 0x77"));
    });
}

#[test]
fn temperature_source_shows_the_adc() {
    let ssd = Ssd::new();
    let cfg = AdcConfig::rp2350_die(3300);
    let adc = SimAdc::new(cfg, 321.0);
    sim::run(ssd.drive_with_adc(adc.clone(), cfg, async {
        Timer::after_millis(600).await;
        let t = ssd.shell_exec("temp").await;
        assert!(t.contains("source: adc"), "{t}");
        assert!(t.contains("321 K") || t.contains("320 K") || t.contains("322 K"), "{t}");
        adc.set_stuck(Some(0));
        Timer::after_millis(600).await;
        let t = ssd.shell_exec("temp").await;
        assert!(t.contains("sensor faulty") && t.contains("FAULTY NOW"), "{t}");
        assert!(ssd.shell_exec("status").await.contains("model, adc sensor faulty"));
    }));
}

// ---- the line editor -----------------------------------------------------------------------------------------

/// Run an interactive session: feed `script` (waiting 20 ms between items), return everything printed.
fn session(ssd: &Ssd, script: &[&str], close: bool) -> String {
    let term = SimTerminal::new();
    run(ssd, async {
        let t2 = term.clone();
        let driver = async {
            for item in script {
                Timer::after_millis(20).await;
                term.type_str(item);
            }
            Timer::after_millis(20).await;
            if close {
                term.close();
            }
        };
        let mut io = t2;
        let (r, _) = join(ssd.shell_run(&mut io), driver).await;
        if close {
            assert_eq!(r, Ok(()));
        }
    });
    term.output()
}

#[test]
fn line_editing() {
    let ssd = Ssd::new();
    // backspace, kill line, ^C, CRLF as one line end, ignored escape sequences
    let o = session(&ssd, &["statZZ\x7F\x7Fus\r", "xyz\x15uptime\r\n", "garbage\x03", "\x1b[D\x1b[Chelp\r", "version\r\n"], true);
    assert!(o.starts_with("ssd-dma-fw shell"), "{o}");
    assert!(o.contains("firmware") && o.contains("temperature"), "status did not run:\n{o}");
    assert!(o.contains("0d 00:00:0"), "uptime did not run:\n{o}"); // 'xyz' was erased
    assert!(!o.contains("command not found"), "{o}");
    assert!(o.contains("^C"));
    assert!(o.matches("\x08 \x08").count() >= 5, "backspaces (2) and ^U (3 characters) must erase on the terminal too");
    assert!(o.contains("commands by category"), "arrow keys must not leak into the line:\n{o}");
    assert!(o.contains("0.2.0"), "version did not run:\n{o}");
    // CRLF counted once: exactly one prompt per command (5 prompts after the banner + the last), lines end in CRLF
    assert_eq!(o.matches("ssd> ").count(), 6, "{o}");
    assert!(!o.contains("\n\n") && o.replace("\r\n", "").find('\n').is_none(), "bare LF in output");
}

#[test]
fn eof_and_ctrl_d_end_the_session_and_long_lines_are_capped() {
    let ssd = Ssd::new();
    let o = session(&ssd, &["help\r", "\x04"], false); // Ctrl-D on an empty line returns without close()
    assert!(o.contains("commands by category"));
    let long = "a".repeat(SHELL_LINE_MAX + 50);
    let o = session(&ssd, &[&long, "\r"], true);
    assert!(o.contains('\x07'), "no bell for the rejected characters");
    assert!(o.contains(&format!("{}: command not found", "a".repeat(SHELL_LINE_MAX))), "line was not cut at {SHELL_LINE_MAX}");
}

// ---- with NOR attached --------------------------------------------------------------------------------------------

#[test]
fn nor_fw_and_boot_commands() {
    let f = SimNor::<4>::new(4 * 1024 * 1024 + 4096 * 8);
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    sim::run(ssd.drive_with_nor(f.clone(), async {
        let n = ssd.shell_exec("nor").await;
        assert!(n.contains("flushes") && n.contains("records"), "{n}");
        assert!(n.contains("backend simulated NOR flash (RAM)"), "{n}");
        assert!(ssd.shell_exec("board").await.contains("NOR         simulated NOR flash (RAM)"));
        assert!(ssd.shell_exec("status").await.contains("nor           attached"));
        // put an image in slot 2 and activate it from the shell
        let im = build_fw_image("v2", 0, &vec![5u8; 9000]);
        let mut padded = im.clone();
        while !padded.len().is_multiple_of(4) {
            padded.push(0);
        }
        ssd.fw_download(&padded).await.unwrap();
        assert_eq!(ssd.fw_commit(2, 0).await, NvmeStatus::SUCCESS);
        let fw = ssd.shell_exec("fw").await;
        assert!(fw.contains("slot 1:") && fw.contains("active"), "{fw}");
        assert!(fw.contains("slot 2: v2"), "{fw}");
        assert!(fw.contains("slot 3: empty"), "{fw}");
        assert!(ssd.shell_exec("fw activate 2").await.contains("slot 2 will be activated"));
        assert!(ssd.shell_exec("fw").await.contains("next"));
        assert!(ssd.shell_exec("fw activate 3").await.contains("failed"));
        assert!(ssd.shell_exec("fw activate").await.contains("usage"));
        // out of range: refused, not cut to the 3-bit slot field (9 would become slot 1)
        for bad in ["0", "4", "9", "255"] {
            let r = ssd.shell_exec(&format!("fw activate {bad}")).await;
            assert!(r.contains("slot must be 1..3"), "fw activate {bad}: {r}");
        }
        for gone in ["fwactivate 9", "fwslot"] {
            assert!(ssd.shell_exec(gone).await.contains("command not found"), "{gone}: merged into `fw`");
        }
        assert!(ssd.shell_exec("fw bogus").await.contains("unknown"));
        assert!(ssd.shell_exec("nor flush").await.contains("flushed"));
    }))
    .unwrap();
    let ssd: &'static Ssd = Box::leak(Box::new(Ssd::new()));
    sim::run(ssd.drive_with_nor(f.clone(), async {
        let b = ssd.shell_exec("boot").await;
        assert!(b.contains("Swap") && b.contains("trial slot 2"), "{b}");
        assert!(ssd.shell_exec("fw confirm").await.contains("confirmed"));
        assert!(ssd.shell_exec("boot").await.contains("state Boot"));
        assert!(ssd.shell_exec("status").await.contains("power cycles  2"));
        assert!(ssd.shell_exec("nor shutdown").await.contains("safe to remove power"));
    }))
    .unwrap();
}

#[test]
fn bounded_buffers() {
    use nvme_rs::config::*;
    use nvme_rs::shell::ShellOut;
    let ssd = Ssd::new();
    run(&ssd, async {
        // too many words / too long a line are refused, not truncated silently
        assert!(ssd.shell_exec("a b c d e f g h i").await.contains("too many words"));
        let long = "x".repeat(SHELL_LINE_MAX + 1);
        assert!(ssd.shell_exec(&long).await.contains("line too long"));
        let ok = format!("{} ", "y".repeat(SHELL_LINE_MAX - 2));
        assert!(ssd.shell_exec(&ok).await.contains("command not found"));
    });
    // output that does not fit is cut at a char boundary and marked
    let mut o = ShellOut::new();
    for _ in 0..SHELL_OUT_MAX {
        o.push_str("é");
    }
    assert!(o.is_truncated());
    assert!(o.ends_with("[truncated]\n"));
    assert!(o.len() <= SHELL_OUT_MAX);
    o.push_str("more");
    assert!(!o.contains("more"));
    o.clear();
    assert_eq!(o, "");
}

#[test]
fn command_table_is_bounded() {
    use nvme_rs::config::*;
    let ssd = Ssd::new();
    let names: [&'static str; SHELL_CMDS_MAX + 1] =
        ["c0", "c1", "c2", "c3", "c4", "c5", "c6", "c7", "c8", "c9", "c10", "c11", "c12", "c13", "c14", "c15", "c16"];
    for n in &names[..SHELL_CMDS_MAX] {
        assert!(ssd.shell_register(n, "x", |_, _, o| o.push_str("ran\n")));
    }
    assert!(!ssd.shell_register(names[SHELL_CMDS_MAX], "x", |_, _, _| {}));
    // replacing an existing name still works when full
    assert!(ssd.shell_register("c3", "y", |_, _, o| o.push_str("again\n")));
    run(&ssd, async {
        assert_eq!(ssd.shell_exec("c3").await, "again\n");
        assert_eq!(ssd.shell_exec("c4").await, "ran\n");
        assert!(ssd.shell_exec("help").await.contains("c15"));
    });
}

#[test]
fn log_dump_and_tasks_without_heap_helpers() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let l = ssd.shell_exec("log 2 512").await;
        assert!(l.contains("0000:") && l.contains("01f0:"), "{l}");
        assert!(!l.contains("truncated"));
        assert!(ssd.shell_exec("log zz").await.contains("usage"));
        assert!(ssd.shell_exec("errors 3").await.contains("errors in total"));
    });
}

#[test]
fn stats_power_mem_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let h = ssd.shell_exec("help").await;
        for c in ["stats", "power", "mem"] {
            assert!(h.contains(c), "help lacks {c}");
        }
        let s = ssd.shell_exec("stats").await;
        assert!(s.contains("reads 0  writes 0"), "{s}");
        let hb = ssd.host_alloc(PAGE_SIZE);
        for l in 0..3 {
            assert_eq!(ssd.write(l, 1, hb).await, Status::Success);
        }
        assert_eq!(ssd.read(0, 1, hb).await, Status::Success);
        let s = ssd.shell_exec("stats").await;
        assert!(s.contains("reads 1  writes 3"), "{s}");
        assert!(s.contains(&format!("bytes read {}  written {}", PAGE_SIZE, 3 * PAGE_SIZE)), "{s}");
        assert!(s.contains("write latency") && s.contains("(3 samples)"), "{s}");
        Timer::after_millis(1).await; // time spent in PS0
        let p = ssd.shell_exec("power").await;
        assert!(p.contains("state 0") && p.contains("PS0:"), "{p}");
        let m = ssd.shell_exec("mem").await;
        assert!(m.contains(&format!("NAND {}", TOTAL_PAGES * PAGE_SIZE / 1024)), "{m}");
        assert!(m.contains(&format!("L2P {}", LOGICAL_BLOCKS * 4 / 1024)), "{m}");
    });
}

#[cfg(feature = "pcie")]
#[test]
fn pcie_command() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (sp, w) = ssd.pcie_link();
        let p = ssd.shell_exec("pcie").await;
        assert!(p.contains(&format!("link Gen{sp} x{w}")), "{p}");
        assert!(p.contains(&format!("{} MB/s", ssd.pcie_bandwidth_mbps())), "{p}");
        ssd.pcie_retrain();
        assert!(ssd.shell_exec("pcie").await.contains("retrains 1"));
    });
}

#[cfg(feature = "fdp")]
#[test]
fn fdp_command() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert_eq!(ssd.shell_exec("fdp").await, "FDP disabled\n");
        ssd.ns_delete(1).await.unwrap();
        assert_eq!(ssd.fdp_set(true, 0).await, NvmeStatus::SUCCESS);
        let n = ssd.ns_create_fdp(256, &[0, 1]).await.unwrap();
        ssd.ns_attach(n).await.unwrap();
        let f = ssd.shell_exec("fdp").await;
        assert!(f.contains("FDP on") && f.contains("4 handles") && f.contains("RUH 0:") && f.contains("RUH 3:"), "{f}");
    });
}

#[test]
fn config_command() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("help").await.contains("config"));
        let c = ssd.shell_exec("config").await;
        assert!(c.starts_with(&format!("product {PRODUCT_NAME}  model number {MODEL_NUMBER}\n")), "{c}");
        assert_eq!(ssd.identify_controller().await.unwrap().mn, MODEL_NUMBER, "the model number is what Identify reports");
        assert!(c.contains(&format!("{} channels x {} dies", NUM_CHANNELS, DIES_PER_CHANNEL)), "{c}");
        assert!(c.contains(&format!("{} logical blocks  max transfer {} blocks", LOGICAL_BLOCKS, MAX_XFER_BLOCKS)), "{c}");
        let on = c.lines().find(|l| l.starts_with("features on:")).unwrap();
        let off = c.lines().find(|l| l.starts_with("features off:")).unwrap();
        assert!(on.contains(" sim") && on.contains(" host") && !off.contains(" sim"), "{c}");
        assert_eq!(on.contains(" fdp"), cfg!(feature = "fdp"));
        assert!(!c.contains("[truncated]"), "{c}");
    });
}

#[cfg(feature = "smbus")]
#[test]
fn smbus_command() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let s = ssd.shell_exec("smbus").await;
        assert!(s.contains("MCTP endpoint 0x1d") && s.contains("basic management 0x6a") && s.contains("not seen yet"), "{s}");
        assert!(ssd.smbus_read(0x6A, &[0]).is_some());
        assert!(ssd.shell_exec("smbus").await.contains("basic reads 1"));
    });
}

#[test]
fn read_only_state_commands() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        let h = ssd.shell_exec("help").await;
        for c in ["hmb", "rsv", "gc", "aer", "zones", "kv", "dma", "sanitize", "reset", "inject"] {
            assert!(h.contains(c), "help lacks {c}:\n{h}");
        }
        assert!(ssd.shell_exec("hmb").await.contains("HMB disabled"));
        assert!(ssd.shell_exec("rsv").await.contains("registers 0"));
        let g = ssd.shell_exec("gc").await;
        assert!(g.contains("GC runs 0") && g.contains("write amplification"), "{g}");
        assert!(ssd.shell_exec("gc run").await.contains("nothing to do"));
        assert!(ssd.shell_exec("aer").await.contains("AER commands waiting 0"));
        let z = ssd.shell_exec("zones").await;
        assert!(z.contains(&format!("{} zones", ZNS_ZONES)) && z.contains("empty"), "{z}");
        assert!(ssd.shell_exec("kv").await.contains("0 keys"));
        ssd.kv_store(b"k", b"value").await.unwrap();
        assert!(ssd.shell_exec("kv").await.contains("1 keys"));
        let d = ssd.shell_exec("dma").await;
        assert!(d.contains("transfers") && d.contains("errors 0"), "{d}");
        let s = ssd.shell_exec("sanitize").await;
        assert!(s.contains("ever sanitized false"), "{s}");
        assert!(ssd.shell_exec("sanitize start").await.contains("confirm"));
    });
}

#[test]
fn reset_and_inject_commands() {
    let ssd = common::with_kv_zns(Ssd::new());
    run(&ssd, async {
        assert!(ssd.shell_exec("reset").await.contains("usage"));
        assert!(ssd.shell_exec("inject").await.contains("usage"));
        assert!(ssd.shell_exec("inject zone 3 ro").await.contains("zone 3: read only"));
        assert!(ssd.shell_exec("inject zone 4 offline").await.contains("zone 4: offline"));
        let z = ssd.shell_exec("zones").await;
        assert!(z.contains("read only 1") && z.contains("offline 1"), "{z}");
        assert!(ssd.shell_exec("inject zone 999 ro").await.contains("usage"));
        assert!(ssd.shell_exec("inject program-fail 5").await.contains("block 5"));
        assert!(ssd.shell_exec("inject read-error 7 3").await.contains("3 extra bit errors"));
        #[cfg(feature = "pcie")]
        {
            assert!(ssd.shell_exec("inject pcie ecrc").await.contains("Ecrc"));
            assert!(ssd.shell_exec("inject pcie bogus").await.contains("pcie errors:"));
        }
        ssd.kv_store(b"k", b"v").await.unwrap();
        assert!(ssd.shell_exec("reset stats").await.contains("cleared"));
        assert!(ssd.shell_exec("stats").await.contains("reads 0  writes 0"));
    });
}

/// `help` lists the categories in name order, and the commands of each category (on that line and in `help <category>`) in name order.
#[test]
fn categories_and_members_are_sorted() {
    let ssd = Ssd::new();
    ssd.shell_register("zzz", "last one", |_, _, _| {});
    ssd.shell_register("aaa", "first one", |_, _, _| {});
    run(&ssd, async {
        let h = ssd.shell_exec("help").await;
        let mut cats = Vec::new();
        for line in h.lines().skip(1) {
            let mut w = line.split_whitespace();
            let (Some(cat), members) = (w.next(), w.collect::<Vec<_>>()) else { continue };
            let mut sorted = members.clone();
            sorted.sort_unstable();
            assert_eq!(members, sorted, "commands of `{cat}` are in name order:\n{h}");
            cats.push(cat.to_string());
        }
        let mut sorted = cats.clone();
        sorted.sort();
        assert_eq!(cats, sorted, "categories are in name order:\n{h}");
        assert!(cats.contains(&"other".to_string()), "registered commands outside every category are listed under `other`:\n{h}");
        let other = h.lines().find(|l| l.trim_start().starts_with("other")).unwrap();
        assert!(other.find("aaa").unwrap() < other.find("zzz").unwrap(), "{other}");
        // `help <category>`: one command per line, in name order
        for cat in &cats {
            let t = ssd.shell_exec(&format!("help {cat}")).await;
            let names: Vec<&str> = t.lines().skip(1).filter_map(|l| l.split_whitespace().next()).collect();
            let mut s = names.clone();
            s.sort_unstable();
            assert_eq!(names, s, "help {cat}:\n{t}");
        }
    });
}

#[test]
fn every_command_has_a_category() {
    // no registered commands: every built-in and extended command must sit in a named category and show in the overview
    let ssd = Ssd::new();
    run(&ssd, async {
        let h = ssd.shell_exec("help").await;
        assert!(!h.lines().any(|l| l.trim_start().starts_with("other")), "commands outside every category:\n{h}");
        let overview: Vec<&str> = h.lines().skip(1).flat_map(|l| l.split_whitespace().skip(1)).collect();
        let mut page = 1;
        loop {
            let t = ssd.shell_exec(&format!("help all {page}")).await;
            for n in t.lines().skip(1).filter(|l| l.starts_with("  ")).filter_map(|l| l.split_whitespace().next()) {
                assert!(overview.contains(&n), "`{n}` is missing from the `help` overview (add it to CATEGORIES):\n{h}");
            }
            if !t.contains("`help all <n>`") {
                break;
            }
            page += 1;
        }
    });
}
