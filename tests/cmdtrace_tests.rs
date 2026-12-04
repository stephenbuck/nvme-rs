//! Command tracing (feature `cmdtrace`): phase times of each command, the runtime switch, and the build without it.
//!
//! Run:  cargo test --release --features sim --test cmdtrace_tests
//! and without the feature:  cargo test --release --no-default-features --features sim,shell,host --test cmdtrace_tests

use nvme_rs::config::*;
use nvme_rs::shell::*;
use nvme_rs::{Op, Ssd, Status};

mod common;
use common::run;

const NS: u32 = 1;

async fn io(ssd: &Ssd, op: Op, lba: u64, n: u32, buf: u64) -> Status {
    ssd.execute_nvm(op, NS, lba, n, buf, [0; 16]).await
}

#[cfg(feature = "cmdtrace")]
#[test]
fn each_command_records_its_phases_in_order() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = ssd.host_alloc(4 * PAGE_SIZE);
        assert_eq!(io(&ssd, Op::Write, 0, 4, b).await, Status::Success);
        assert_eq!(io(&ssd, Op::Read, 0, 4, b).await, Status::Success);
        assert_eq!(io(&ssd, Op::Compare, 0, 4, b).await, Status::Success);
        let log = ssd.cmd_log(3); // newest first
        let (cmp, rd, wr) = (log[0], log[1], log[2]);
        let ph = |r: &CmdRec, p| r.phase_ns(p);
        // a write: taken, data in, programmed; nothing goes out
        let (s, i, m) = (ph(&wr, CmdPhase::Start).unwrap(), ph(&wr, CmdPhase::DataIn).unwrap(), ph(&wr, CmdPhase::Media).unwrap());
        assert!(s <= i && i <= m, "write phases {s} {i} {m}");
        assert_eq!(ph(&wr, CmdPhase::DataOut), None);
        assert!(u64::from(m) <= wr.t_done - wr.t_submit, "the phases come before the completion");
        // a read: taken, read from the media, sent
        let (s, m, o) = (ph(&rd, CmdPhase::Start).unwrap(), ph(&rd, CmdPhase::Media).unwrap(), ph(&rd, CmdPhase::DataOut).unwrap());
        assert!(s <= m && m <= o, "read phases {s} {m} {o}");
        assert_eq!(ph(&rd, CmdPhase::DataIn), None);
        // a compare: data in, then the media
        assert!(ph(&cmp, CmdPhase::DataIn).unwrap() <= ph(&cmp, CmdPhase::Media).unwrap());
        // the shell shows them
        let out = ssd.shell_exec("lastcmd 3").await.to_string();
        assert!(out.contains("[start +") && out.contains(" in +") && out.contains(" media +") && out.contains(" out +"), "{out}");
        // admin commands are recorded without phases
        let _ = ssd.identify_namespace(NS).await;
        let a = ssd.cmd_log(1)[0];
        assert_eq!(a.phases, [PHASE_NONE; PHASES]);
    });
}

#[cfg(feature = "cmdtrace")]
#[test]
fn recording_stops_at_run_time() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(io(&ssd, Op::Write, 0, 1, b).await, Status::Success);
        assert_eq!(ssd.cmd_log(LAST_N).len(), 1);
        assert!(ssd.shell_exec("trace record off").await.contains("off"));
        ssd.shell_exec("trace on").await;
        for lba in 0..5 {
            assert_eq!(io(&ssd, Op::Read, lba, 1, b).await, Status::Success);
        }
        let _ = ssd.identify_namespace(NS).await;
        assert_eq!(ssd.cmd_log(LAST_N).len(), 1, "nothing recorded while off");
        assert!(ssd.shell_exec("trace dump").await.contains("0 of 0"));
        assert!(ssd.shell_exec("cmds").await.contains("0 in flight"));
        assert!(ssd.shell_exec("trace record").await.contains("off"));
        ssd.shell_exec("trace record on").await;
        assert_eq!(io(&ssd, Op::Read, 0, 1, b).await, Status::Success);
        let log = ssd.cmd_log(LAST_N);
        assert_eq!(log.len(), 2);
        assert!(log[0].phase_ns(CmdPhase::DataOut).is_some(), "phases again");
    });
}

#[cfg(not(feature = "cmdtrace"))]
#[test]
fn without_the_feature_nothing_is_recorded() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let b = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(io(&ssd, Op::Write, 0, 1, b).await, Status::Success);
        assert_eq!((LAST_N, TRACE_N), (0, 0), "the tables have no entries");
        assert!(ssd.cmd_log(16).is_empty());
        assert!(ssd.shell_exec("trace record off").await.contains("compiled out"));
        assert!(ssd.shell_exec("lastcmd").await.contains("0 of 0"));
    });
}
