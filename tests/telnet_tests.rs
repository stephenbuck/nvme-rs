//! The shell over a telnet connection (`TelnetStream`, `TelnetConsole`), against the simulated client `SimTelnet`.
//!
//! Run:  cargo test --release --features sim,telnet --test telnet_tests

use embassy_futures::select::select;
use embassy_time::Timer;
use ssd_dma_fw_embassy::shell::ShellIo;
use ssd_dma_fw_embassy::telnet::*;
use ssd_dma_fw_embassy::{sim, Ssd};

const IAC: u8 = 255;
const DONT: u8 = 254;
const DO: u8 = 253;
const WONT: u8 = 252;
const WILL: u8 = 251;
const SB: u8 = 250;
const SE: u8 = 240;
const IP: u8 = 244;

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

async fn serve(ssd: &Ssd, srv: &mut SimTelnet, script: impl std::future::Future<Output = ()>) {
    select(ssd.telnet_shell_task(srv), script).await;
}

fn text(b: &[u8]) -> String {
    String::from_utf8_lossy(b).into_owned()
}

#[test]
fn the_server_opens_with_its_negotiation_and_a_prompt() {
    let ssd = Ssd::new();
    let cl = SimTelnet::new();
    let mut srv = cl.clone();
    run(&ssd, async {
        serve(&ssd, &mut srv, async {
            cl.client_connect();
            Timer::after_millis(20).await;
            let b = cl.client_take();
            assert_eq!(&b[..9], &[IAC, WILL, 1, IAC, WILL, 3, IAC, DO, 3], "WILL ECHO, WILL SGA, DO SGA");
            assert!(text(&b[9..]).contains("ssd-dma-fw shell"), "{}", text(&b));
            assert!(cl.client_connected());
        })
        .await;
    });
}

#[test]
fn commands_run_with_crlf_and_cr_nul_line_ends() {
    let ssd = Ssd::new();
    let cl = SimTelnet::new();
    let mut srv = cl.clone();
    run(&ssd, async {
        serve(&ssd, &mut srv, async {
            cl.client_connect();
            Timer::after_millis(20).await;
            cl.client_take();
            cl.client_send(b"help\r\n");
            Timer::after_millis(50).await;
            assert!(text(&cl.client_take()).contains("commands by category"));
            cl.client_send(b"uptime\r\0");
            Timer::after_millis(50).await;
            let t = text(&cl.client_take());
            assert!(t.contains("0d 00:00:") && !t.contains("command not found"), "{t}");
        })
        .await;
    });
}

#[test]
fn other_options_are_refused_and_wont_dont_are_never_answered() {
    let ssd = Ssd::new();
    let cl = SimTelnet::new();
    let mut srv = cl.clone();
    run(&ssd, async {
        serve(&ssd, &mut srv, async {
            cl.client_connect();
            Timer::after_millis(20).await;
            cl.client_take();
            // the client answers our offers (accepted silently), then asks for terminal type and offers window size
            cl.client_send(&[IAC, DO, 1, IAC, DO, 3, IAC, WILL, 3]);
            cl.client_send(&[IAC, DO, 24, IAC, WILL, 31]);
            cl.client_send(&[IAC, WONT, 99, IAC, DONT, 98]);
            Timer::after_millis(30).await;
            let b = cl.client_take();
            assert_eq!(b, vec![IAC, WONT, 24, IAC, DONT, 31], "only the two refusals");
        })
        .await;
    });
    assert_eq!(ssd.telnet_stats().options_refused, 2);
}

#[test]
fn subnegotiations_and_split_sequences_do_not_reach_the_shell() {
    let ssd = Ssd::new();
    let cl = SimTelnet::new();
    let mut srv = cl.clone();
    run(&ssd, async {
        serve(&ssd, &mut srv, async {
            cl.client_connect();
            Timer::after_millis(20).await;
            cl.client_take();
            // window size sub-negotiation in the middle of a command, the IAC SE split over two writes
            cl.client_send(&[b'u', b'p', IAC, SB, 31, 0, 80, 0, 24, IAC]);
            Timer::after_millis(5).await;
            cl.client_send(&[SE, b't', b'i', b'm', b'e', b'\r']);
            Timer::after_millis(50).await;
            let t = text(&cl.client_take());
            assert!(t.contains("0d 00:00:") && !t.contains("command not found"), "{t}");
        })
        .await;
    });
}

#[test]
fn interrupt_becomes_ctrl_c() {
    let ssd = Ssd::new();
    let cl = SimTelnet::new();
    let mut srv = cl.clone();
    run(&ssd, async {
        serve(&ssd, &mut srv, async {
            cl.client_connect();
            Timer::after_millis(20).await;
            cl.client_take();
            cl.client_send(&[b'g', b'a', b'r', b'b', IAC, IP]);
            Timer::after_millis(30).await;
            let t = text(&cl.client_take());
            assert!(t.contains("^C"), "{t}");
            cl.client_send(b"uptime\r");
            Timer::after_millis(30).await;
            let t = text(&cl.client_take());
            assert!(t.contains("0d 00:00:") && !t.contains("command not found"), "the abandoned text was dropped: {t}");
        })
        .await;
    });
}

#[test]
fn ff_bytes_are_doubled_on_output() {
    let ssd = Ssd::new();
    let cl = SimTelnet::new();
    let mut srv = cl.clone();
    run(&ssd, async {
        cl.client_connect();
        srv.accept().await.unwrap();
        let mut io = TelnetConsole::new(&ssd, &mut srv);
        io.write_all(&[b'A', 0xFF, b'B', 0xFF, 0xFF]).await.unwrap();
        assert_eq!(cl.client_take(), vec![b'A', 0xFF, 0xFF, b'B', 0xFF, 0xFF, 0xFF, 0xFF]);
        // longer than the internal chunk
        let big = vec![0xFFu8; 100];
        io.write_all(&big).await.unwrap();
        assert_eq!(cl.client_take().len(), 200);
    });
    assert_eq!(ssd.telnet_stats().tx_bytes, 105);
}

#[test]
fn ctrl_d_closes_the_connection_and_the_next_client_gets_a_session() {
    let ssd = Ssd::new();
    let cl = SimTelnet::new();
    let mut srv = cl.clone();
    run(&ssd, async {
        serve(&ssd, &mut srv, async {
            cl.client_connect();
            Timer::after_millis(20).await;
            cl.client_send(&[0x04]);
            Timer::after_millis(30).await;
            assert!(!cl.client_connected());
            assert_eq!(cl.server_closes(), 1);
            cl.client_take();
            cl.client_connect();
            Timer::after_millis(30).await;
            assert!(cl.client_connected());
            assert!(text(&cl.client_take()).contains("ssd-dma-fw shell"));
        })
        .await;
    });
    assert_eq!(ssd.telnet_stats().sessions, 2);
}

#[test]
fn a_client_that_hangs_up_ends_the_session() {
    let ssd = Ssd::new();
    let cl = SimTelnet::new();
    let mut srv = cl.clone();
    run(&ssd, async {
        serve(&ssd, &mut srv, async {
            cl.client_connect();
            Timer::after_millis(20).await;
            cl.client_close();
            Timer::after_millis(30).await;
            assert_eq!(cl.server_closes(), 1);
            assert!(!cl.client_connected());
        })
        .await;
    });
}

#[test]
fn the_shell_command_reports_the_connection() {
    let ssd = Ssd::new();
    let cl = SimTelnet::new();
    let mut srv = cl.clone();
    run(&ssd, async {
        serve(&ssd, &mut srv, async {
            cl.client_connect();
            Timer::after_millis(20).await;
            cl.client_take();
            cl.client_send(b"telnet\r");
            Timer::after_millis(30).await;
            let t = text(&cl.client_take());
            assert!(t.contains("client connected") && t.contains("sessions 1"), "{t}");
        })
        .await;
    });
}
