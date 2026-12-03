//! The shell's `fabrics` and `tcp` commands.
//!
//! Run:  cargo test --release --features sim,shell,tcp --test shell_tcp_tests
#![cfg(all(feature = "sim", feature = "shell", feature = "tcp"))]

use nvme_rs::nvmetcp::Digests;
use nvme_rs::{sim, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

#[test]
fn fabrics_summary_and_idle_tcp() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let f = ssd.shell_exec("fabrics").await;
        assert!(f.contains("subsystem NQN nqn.") && f.contains("no association open"), "{f}");
        assert!(ssd.shell_exec("tcp").await.contains("0 connection(s), 0 open"));
        assert!(ssd.shell_exec("tcp stats").await.contains("PDUs in 0"));
        assert!(ssd.shell_exec("tcp bogus").await.contains("usage"));
        assert!(ssd.shell_exec("tcp selftest").await.contains("confirm"));
    });
}

#[test]
fn selftest_passes_with_and_without_digests_and_leaves_no_connection_open() {
    for args in ["", " hdgst", " hdgst ddgst"] {
        let ssd = Ssd::new();
        run(&ssd, async {
            let r = ssd.shell_exec(&format!("tcp selftest confirm{args}")).await;
            assert!(r.contains("tcp selftest passed") && !r.contains("FAIL"), "{args}: {r}");
            let c = ssd.shell_exec("tcp").await;
            assert!(c.contains(", 0 open"), "{c}");
            assert!(ssd.shell_exec("fabrics").await.contains("no association open"));
            assert!(ssd.shell_exec("tcp stats").await.contains("commands"));
        });
    }
}

#[test]
fn open_association_is_listed_and_close_all_ends_it() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::NONE, 3).await.unwrap();
        let r = ssd.tcp_connect(c, 0, 7, 0, "nqn.2024-01.org.example:h", Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        let l = ssd.shell_exec("tcp").await;
        assert!(l.contains("1 open") && l.contains("admin") && l.contains("nqn.2024-01.org.example:h"), "{l}");
        assert!(ssd.shell_exec("fabrics").await.contains("association open"));
        // a second selftest is refused while an association is open
        assert!(ssd.shell_exec("tcp selftest confirm").await.contains("already open"));
        assert!(ssd.shell_exec("tcp close all").await.contains("closed 1"));
        assert!(ssd.shell_exec("fabrics").await.contains("no association open"));
        assert!(ssd.shell_exec("tcp close x").await.contains("usage"));
    });
}

#[test]
fn discover_lists_the_subsystem_and_connections_are_labelled() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.tcp_set_listen("192.0.2.9", "4420");
        let d = ssd.shell_exec("tcp discover").await;
        assert!(d.contains("1 entry") && d.contains("192.0.2.9:4420") && d.contains("nqn."), "{d}");
        let f = ssd.shell_exec("fabrics").await;
        assert!(f.contains("discovery NQN nqn.2014-08.org.nvmexpress.discovery") && f.contains("listener 192.0.2.9:4420"), "{f}");
        // a discovery connection that stays open is labelled
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::NONE, 3).await.unwrap();
        let data = nvme_rs::fabrics::connect_data([1; 16], 0xFFFF, nvme_rs::discovery::DISCOVERY_NQN, "nqn.2024-01.org.example:x");
        let r = ssd.tcp_exec(c, &nvme_rs::fabrics::sqe_connect(0, 0, 7, 0), &data, Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert!(ssd.shell_exec("tcp").await.contains("discovery"));
        assert!(ssd.shell_exec("tcp selftest confirm").await.contains("discovery log lists the subsystem: ok"));
    });
}

#[test]
fn host_allow_list_and_digest_policy() {
    use nvme_rs::nvme::NvmeStatus;
    use nvme_rs::nvmetcp::TcpError;
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("fabrics bogus").await.contains("usage"));
        assert!(ssd.shell_exec("fabrics allow add nqn.2024-01.org.example:ok").await.contains("only the listed hosts"));
        assert!(ssd.shell_exec("fabrics allow list").await.contains("allowed nqn.2024-01.org.example:ok"));
        // a host that is not listed is refused with Connect Invalid Host, and no association starts
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::NONE, 3).await.unwrap();
        let r = ssd.tcp_connect(c, 0, 7, 0, "nqn.2024-01.org.example:intruder", Digests::NONE).await.unwrap();
        assert_eq!(r.status, NvmeStatus::CONNECT_INVALID_HOST.field());
        assert!(ssd.tcp_host().is_none());
        // the listed host gets in
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::NONE, 3).await.unwrap();
        assert_eq!(ssd.tcp_connect(c, 0, 7, 0, "nqn.2024-01.org.example:ok", Digests::NONE).await.unwrap().status, 0);
        ssd.shell_exec("tcp close all").await;
        // digests required: an Initialize Connection without them ends in a termination request
        assert!(ssd.shell_exec("fabrics digest header on").await.contains("require header digest on"));
        let c = ssd.tcp_accept().expect("a free connection slot");
        assert_eq!(ssd.tcp_init(c, Digests::NONE, 3).await, Err(TcpError::Terminated(6)));
        let c = ssd.tcp_accept().expect("a free connection slot");
        ssd.tcp_init(c, Digests::HEADER, 3).await.unwrap();
        assert!(ssd.shell_exec("fabrics reset").await.contains("any host may connect"));
        assert!(ssd.shell_exec("fabrics").await.contains("policy: any host"));
    });
}
