//! NVMe/TCP in-band authentication (DH-HMAC-CHAP, SHA-256, NULL group) and the `fabrics auth` shell commands.
//!
//! Run:  cargo test --release --features sim,shell,tcp --test nvmf_auth_tests
#![cfg(all(feature = "sim", feature = "shell", feature = "tcp"))]

use nvme_rs::nvmetcp::Digests;
use nvme_rs::auth::{self, response};
use nvme_rs::fabrics::*;
use nvme_rs::regs::*;
use nvme_rs::Ssd;

mod common;
use common::run;

const HOST: &str = "nqn.2024-01.org.example:auth-host";
const SECRET: &str = "correct-horse-battery-staple";
const CSECRET: &str = "controller-side-secret";

/// Connect the admin queue and report whether the controller asked for authentication.
async fn connect(ssd: &Ssd) -> (u16, bool, u16) {
    let c = ssd.tcp_accept().expect("a free connection slot");
    ssd.tcp_init(c, Digests::NONE, 3).await.unwrap();
    let r = ssd.tcp_connect(c, 0, 7, 0, HOST, Digests::NONE).await.unwrap();
    (c, r.dw0 & (1 << 17) != 0, r.status)
}

#[test]
fn response_formula_is_keyed_and_direction_specific() {
    let c = [9u8; 32];
    let h = response(true, b"k1k1k1k1", &c, 5, 7, HOST, "sub");
    assert_eq!(h, response(true, b"k1k1k1k1", &c, 5, 7, HOST, "sub"));
    assert_ne!(h, response(true, b"k2k2k2k2", &c, 5, 7, HOST, "sub"));
    assert_ne!(h, response(false, b"k1k1k1k1", &c, 5, 7, HOST, "sub"));
    assert_ne!(h, response(true, b"k1k1k1k1", &c, 6, 7, HOST, "sub"));
    assert_ne!(h, response(true, b"k1k1k1k1", &c, 5, 8, HOST, "sub"));
}

#[test]
fn host_with_a_secret_authenticates_and_then_runs_commands() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec(&format!("fabrics auth host {HOST} {SECRET}")).await;
        let (c, asked, st) = connect(&ssd).await;
        assert!(st == 0 && asked, "connect status {st:#x}, auth asked {asked}");
        // nothing but authentication runs before it is done
        let r = ssd.tcp_exec(c, &sqe_prop_get(1, REG_CSTS, false), &[], Digests::NONE).await.unwrap();
        assert_eq!((r.status >> 1) & 0x7ff, 0x191, "{:#x}", r.status);
        assert!(ssd.tcp_authenticate(c, HOST, SECRET.as_bytes(), None, Digests::NONE).await.unwrap());
        let r = ssd.tcp_exec(c, &sqe_prop_get(2, REG_CSTS, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        assert!(ssd.shell_exec("fabrics").await.contains("auth 1 ok / 0 failed"));
    });
}

#[test]
fn wrong_secret_is_refused_and_the_connection_ends() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec(&format!("fabrics auth host {HOST} {SECRET}")).await;
        let (c, asked, _) = connect(&ssd).await;
        assert!(asked);
        assert!(!ssd.tcp_authenticate(c, HOST, b"not the secret at all", None, Digests::NONE).await.unwrap());
        assert!(ssd.tcp_is_closed(c));
        let f = ssd.shell_exec("fabrics").await;
        assert!(f.contains("auth 0 ok / 1 failed") && f.contains("no association open"), "{f}");
    });
}

#[test]
fn bidirectional_authentication_checks_the_controller_too() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec(&format!("fabrics auth host {HOST} {SECRET}")).await;
        ssd.shell_exec(&format!("fabrics auth ctrl {CSECRET}")).await;
        let (c, _, _) = connect(&ssd).await;
        assert!(ssd.tcp_authenticate(c, HOST, SECRET.as_bytes(), Some(CSECRET.as_bytes()), Digests::NONE).await.unwrap());
        let r = ssd.tcp_exec(c, &sqe_prop_get(3, REG_CSTS, false), &[], Digests::NONE).await.unwrap();
        assert_eq!(r.status, 0);
        // a host that expects another controller secret does not accept this controller
        ssd.shell_exec("tcp close all").await;
        let (c, _, _) = connect(&ssd).await;
        assert!(!ssd.tcp_authenticate(c, HOST, SECRET.as_bytes(), Some(b"some-other-secret"), Digests::NONE).await.unwrap());
    });
}

#[test]
fn hosts_without_a_secret_connect_freely_until_authentication_is_required() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec(&format!("fabrics auth host nqn.other:host {SECRET}")).await;
        let (_, asked, st) = connect(&ssd).await;
        assert!(st == 0 && !asked);
        ssd.shell_exec("tcp close all").await;
        let r = ssd.shell_exec("fabrics auth require on").await;
        assert!(r.contains("required for all hosts on"), "{r}");
        let (_, _, st) = connect(&ssd).await;
        assert_eq!((st >> 1) & 0x7ff, 0x184, "{st:#x}"); // invalid host
        ssd.shell_exec("fabrics reset").await;
        assert!(ssd.shell_exec("fabrics").await.contains("authentication per host (0 host secret(s))"));
    });
}

#[test]
fn shell_checks_its_arguments_and_never_prints_secrets() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("fabrics auth host h short").await.contains("usage"));
        let r = ssd.shell_exec(&format!("fabrics auth host h {SECRET}")).await;
        assert!(r.contains("host h: secret set") && !r.contains(SECRET), "{r}");
        assert!(ssd.shell_exec("fabrics auth del h").await.contains("required for all hosts off"));
        assert!(ssd.shell_exec("fabrics auth ctrl none").await.contains("controller secret none"));
        let _ = auth::AUTH_SECP;
    });
}
