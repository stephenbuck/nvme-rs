//! The shell over a USB CDC-ACM packet pipe (`UsbSerial`, `UsbConsole`), against the simulated host `SimUsb`.
//!
//! Run:  cargo test --release --features sim,usb --test usb_tests

use embassy_futures::select::select;
use embassy_time::Timer;
use ssd_dma_fw_embassy::shell::ShellIo;
use ssd_dma_fw_embassy::usb::*;
use ssd_dma_fw_embassy::{sim, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

/// Serve the shell on `dev` while `script` runs; returns when the script is done.
async fn serve<const MAXP: usize>(ssd: &Ssd, dev: &mut SimUsb, script: impl std::future::Future<Output = ()>) {
    select(ssd.usb_shell_task::<_, MAXP>(dev), script).await;
}

#[test]
fn a_session_runs_commands_over_packets() {
    let ssd = Ssd::new();
    let host = SimUsb::new(64);
    let mut dev = host.clone();
    run(&ssd, async {
        serve::<64>(&ssd, &mut dev, async {
            host.connect();
            Timer::after_millis(20).await;
            assert!(host.host_take_text().contains("ssd-dma-fw shell"), "banner on connect");
            // a command split over two packets, and a command longer than a packet
            host.host_send_packet(b"he");
            Timer::after_millis(5).await;
            host.host_send_packet(b"lp\r");
            Timer::after_millis(50).await;
            let t = host.host_take_text();
            assert!(t.contains("commands by category"), "{t}");
            host.host_send(b"usb\r");
            Timer::after_millis(50).await;
            let t = host.host_take_text();
            assert!(t.contains("connected") && t.contains("sessions 1"), "{t}");
        })
        .await;
    });
    let s = ssd.usb_stats();
    assert_eq!(s.sessions, 1);
    assert!(s.rx_bytes >= 9 && s.tx_bytes > 100, "{s:?}");
}

#[test]
fn output_is_cut_at_the_endpoint_size() {
    let ssd = Ssd::new();
    let host = SimUsb::new(16);
    let mut dev = host.clone();
    run(&ssd, async {
        serve::<16>(&ssd, &mut dev, async {
            host.connect();
            Timer::after_millis(20).await;
            host.host_send(b"help\r");
            Timer::after_millis(100).await;
            let p = host.host_take_packets();
            assert!(p.len() > 4);
            assert!(p.iter().all(|x| x.len() <= 16), "no packet over the endpoint size");
            assert!(p.iter().filter(|x| !x.is_empty()).count() > 3);
        })
        .await;
    });
}

#[test]
fn a_write_ending_on_a_packet_boundary_is_closed_with_a_zero_length_packet() {
    let ssd = Ssd::new();
    let host = SimUsb::new(64);
    let mut dev = host.clone();
    run(&ssd, async {
        host.connect();
        let mut io = UsbConsole::<_, 64>::new(&ssd, &mut dev);
        io.write_all(&[b'x'; 64]).await.unwrap();
        let p = host.host_take_packets();
        assert_eq!(p.iter().map(|x| x.len()).collect::<Vec<_>>(), vec![64, 0], "one full packet, then the ZLP");
        io.write_all(&[b'y'; 100]).await.unwrap();
        let p = host.host_take_packets();
        assert_eq!(p.iter().map(|x| x.len()).collect::<Vec<_>>(), vec![64, 36], "a short last packet needs no ZLP");
        io.write_all(&[]).await.unwrap();
        assert!(host.host_take_packets().is_empty(), "nothing to send");
    });
    assert_eq!(ssd.usb_stats().zlps_sent, 1);
}

#[test]
fn zero_length_packets_from_the_host_are_ignored() {
    let ssd = Ssd::new();
    let host = SimUsb::new(64);
    let mut dev = host.clone();
    run(&ssd, async {
        serve::<64>(&ssd, &mut dev, async {
            host.connect();
            Timer::after_millis(20).await;
            host.host_take_text();
            host.host_send_packet(b"upti");
            host.host_send_packet(b"");
            host.host_send_packet(b"me\r");
            Timer::after_millis(50).await;
            let t = host.host_take_text();
            assert!(t.contains("0d 00:00:"), "the command ran across the empty packet: {t}");
            assert!(!t.contains("command not found"));
        })
        .await;
    });
    assert_eq!(ssd.usb_stats().zlps_received, 1);
}

#[test]
fn unplug_and_replug_start_a_new_session() {
    let ssd = Ssd::new();
    let host = SimUsb::new(64);
    let mut dev = host.clone();
    run(&ssd, async {
        serve::<64>(&ssd, &mut dev, async {
            host.connect();
            Timer::after_millis(20).await;
            host.host_send(b"stat");
            Timer::after_millis(10).await;
            host.disconnect();
            Timer::after_millis(30).await;
            assert!(!host.is_connected());
            host.host_take_text();
            host.connect();
            Timer::after_millis(30).await;
            let t = host.host_take_text();
            assert!(t.contains("ssd-dma-fw shell"), "a fresh banner: {t}");
            host.host_send(b"help\r");
            Timer::after_millis(50).await;
            let t = host.host_take_text();
            assert!(t.contains("commands by category") && !t.contains("command not found"), "the half typed 'stat' did not survive the unplug: {t}");
        })
        .await;
    });
    let s = ssd.usb_stats();
    assert_eq!((s.sessions, s.disconnects), (2, 1), "{s:?}");
}

#[test]
fn ctrl_d_ends_the_session_and_the_next_one_starts() {
    let ssd = Ssd::new();
    let host = SimUsb::new(64);
    let mut dev = host.clone();
    run(&ssd, async {
        serve::<64>(&ssd, &mut dev, async {
            host.connect();
            Timer::after_millis(20).await;
            host.host_take_text();
            host.host_send(b"\x04");
            Timer::after_millis(100).await; // the task waits 10 ms, then offers a session to the still connected host
            let t = host.host_take_text();
            assert!(t.contains("ssd-dma-fw shell"), "{t}");
        })
        .await;
    });
    let s = ssd.usb_stats();
    assert_eq!((s.sessions, s.disconnects), (2, 0), "{s:?}");
}
