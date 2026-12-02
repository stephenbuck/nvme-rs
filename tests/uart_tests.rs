//! 16550-style UART and the shell on it.
//!
//! Run:  cargo test --release --features sim --test uart_tests


use embassy_futures::select::select;
use embassy_time::Timer;
use ssd_dma_fw_embassy::uart::*;
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

/// One 8N1 character at 115200 baud (divisor 1 of the 1.8432 MHz clock), in ns.
const FRAME: u64 = 86_805;

#[test]
fn registers_and_baud_rate() {
    let ssd = Ssd::new();
    assert_eq!(ssd.uart_baud(), 115_200);
    ssd.uart_reg_write(UART_SCR, 0xA5);
    assert_eq!(ssd.uart_reg_read(UART_SCR), 0xA5);
    ssd.uart_reg_write(UART_IER, 0xFF);
    assert_eq!(ssd.uart_reg_read(UART_IER), 0x0F, "only four interrupt enables exist");
    // divisor latch behind DLAB
    ssd.uart_reg_write(UART_LCR, LCR_DLAB | 3);
    ssd.uart_reg_write(UART_DLL, 12);
    ssd.uart_reg_write(UART_DLM, 0);
    assert_eq!((ssd.uart_reg_read(UART_DLL), ssd.uart_reg_read(UART_DLM)), (12, 0));
    assert_eq!(ssd.uart_reg_read(UART_IER), 0, "DLM replaces IER while DLAB is set");
    ssd.uart_reg_write(UART_LCR, 3);
    assert_eq!(ssd.uart_baud(), 9_600);
    ssd.uart_init(38_400);
    assert_eq!(ssd.uart_baud(), 38_400);
    assert_eq!(ssd.uart_reg_read(UART_LCR), 3);
    assert_eq!(ssd.uart_reg_read(UART_IIR) & 0xC0, 0xC0, "FIFOs enabled");
}

#[test]
fn transmit_takes_one_frame_per_character_and_lsr_follows() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(115_200);
        assert_eq!(ssd.uart_reg_read(UART_LSR) & (LSR_THRE | LSR_TEMT), LSR_THRE | LSR_TEMT);
        let t0 = embassy_time::Instant::now().as_micros() * 1000;
        ssd.uart_reg_write(UART_THR, b'A');
        ssd.uart_reg_write(UART_THR, b'B');
        // 'A' is in the shift register, 'B' waits in the FIFO
        assert_eq!(ssd.uart_reg_read(UART_LSR) & (LSR_THRE | LSR_TEMT), 0);
        Timer::after_micros(FRAME / 1000 + 2).await;
        assert_eq!(ssd.uart_reg_read(UART_LSR) & (LSR_THRE | LSR_TEMT), LSR_THRE, "B is being sent");
        Timer::after_micros(FRAME / 1000 + 2).await;
        assert_eq!(ssd.uart_reg_read(UART_LSR) & (LSR_THRE | LSR_TEMT), LSR_THRE | LSR_TEMT);
        let w = ssd.uart_wire_take_timed();
        assert_eq!(w.iter().map(|x| x.1).collect::<Vec<_>>(), b"AB");
        assert!((w[0].0 - t0).abs_diff(FRAME) < 2000, "first character after one frame");
        assert!(w[1].0 - w[0].0 >= FRAME - 1 && w[1].0 - w[0].0 <= FRAME + 1, "{:?}", w);
        assert_eq!(ssd.uart_stats().tx_bytes, 2);
    });
}

#[test]
fn baud_rate_and_frame_format_set_the_character_time() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(9_600);
        ssd.uart_reg_write(UART_THR, b'x');
        Timer::after_millis(2).await;
        let w = ssd.uart_wire_take_timed();
        assert!(w[0].0 > 0);
        let t = w[0].0;
        // 7E2: 1 + 7 + 1 + 2 = 11 bits at 9600
        ssd.uart_reg_write(UART_LCR, 0x02 | 4 | 8);
        let before = embassy_time::Instant::now().as_micros() * 1000;
        ssd.uart_reg_write(UART_THR, b'y');
        Timer::after_millis(3).await;
        let w = ssd.uart_wire_take_timed();
        let dt = w[0].0 - before;
        assert!(dt.abs_diff(11 * 1_000_000_000 / 9_600) < 2000, "{dt}");
        assert!(t.abs_diff(10 * 1_000_000_000 / 9_600) < 5_000, "10 bits at 9600 baud: {t}");
    });
}

#[test]
fn tx_fifo_depth_and_non_fifo_mode() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(115_200);
        for i in 0..20u8 {
            ssd.uart_reg_write(UART_THR, i);
        }
        // one in the shift register, sixteen waiting: three are lost
        assert_eq!(ssd.uart_stats().tx_lost, 3);
        Timer::after_millis(3).await;
        assert_eq!(ssd.uart_wire_take(), (0..17).collect::<Vec<u8>>());
        // without FIFOs: the shift register and one holding register
        ssd.uart_reg_write(UART_FCR, 0);
        let lost = ssd.uart_stats().tx_lost;
        for i in 0..4u8 {
            ssd.uart_reg_write(UART_THR, 0x30 + i);
        }
        assert_eq!(ssd.uart_stats().tx_lost, lost + 2);
        Timer::after_millis(1).await;
        assert_eq!(ssd.uart_wire_take(), vec![0x30, 0x31]);
    });
}

#[test]
fn receive_arrives_one_frame_apart_and_trigger_level_sets_the_interrupt() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(115_200);
        ssd.uart_reg_write(UART_FCR, 0x01 | 2 | (1 << 6)); // trigger at 4
        ssd.uart_reg_write(UART_IER, IER_RDA);
        ssd.uart_wire_send(b"abcdef");
        assert_eq!(ssd.uart_reg_read(UART_LSR) & LSR_DR, 0, "nothing has arrived yet");
        Timer::after_micros(FRAME / 1000 * 3 + 10).await;
        assert_eq!(ssd.uart_reg_read(UART_LSR) & LSR_DR, LSR_DR);
        assert_eq!(ssd.uart_reg_read(UART_IIR) & 0x0F, IIR_NONE, "3 characters: below the trigger level");
        Timer::after_micros(FRAME / 1000 + 10).await;
        assert_eq!(ssd.uart_reg_read(UART_IIR) & 0x0F, IIR_RDA);
        let got: Vec<u8> = (0..4).map(|_| ssd.uart_reg_read(UART_RBR)).collect();
        assert_eq!(got, b"abcd");
        assert_eq!(ssd.uart_reg_read(UART_IIR) & 0x0F, IIR_NONE);
        Timer::after_millis(1).await;
        assert_eq!((ssd.uart_reg_read(UART_RBR), ssd.uart_reg_read(UART_RBR)), (b'e', b'f'));
        assert_eq!(ssd.uart_reg_read(UART_LSR) & LSR_DR, 0);
        assert_eq!(ssd.uart_stats().rx_bytes, 6);
    });
}

#[test]
fn overrun_loses_the_new_character_and_lsr_clears_on_read() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(115_200);
        ssd.uart_wire_send(&[7u8; 20]);
        Timer::after_millis(3).await;
        assert_eq!(ssd.uart_stats().overruns, 4);
        assert_ne!(ssd.uart_reg_read(UART_LSR) & LSR_OE, 0);
        assert_eq!(ssd.uart_reg_read(UART_LSR) & LSR_OE, 0, "read clears it");
        let mut n = 0;
        while ssd.uart_reg_read(UART_LSR) & LSR_DR != 0 {
            ssd.uart_reg_read(UART_RBR);
            n += 1;
        }
        assert_eq!(n, 16);
        // FIFOs off: a second character before RBR is read overruns
        ssd.uart_reg_write(UART_FCR, 0);
        ssd.uart_wire_send(b"pq");
        Timer::after_millis(1).await;
        assert_eq!(ssd.uart_reg_read(UART_RBR), b'p');
        assert_eq!(ssd.uart_reg_read(UART_LSR) & LSR_DR, 0, "q was lost");
    });
}

#[test]
fn a_wrong_baud_rate_or_format_gives_framing_errors() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(115_200);
        ssd.uart_wire_send_with(b"hi", WireFormat::n81(9_600));
        Timer::after_millis(3).await;
        let l = ssd.uart_reg_read(UART_LSR);
        assert_ne!(l & LSR_FE, 0);
        assert_eq!((ssd.uart_reg_read(UART_RBR), ssd.uart_reg_read(UART_RBR)), (0, 0), "garbage reads as 00");
        assert_eq!(ssd.uart_stats().framing_errors, 2);
        // 2 % off is fine, 4 % is not
        ssd.uart_wire_send_with(b"ok", WireFormat::n81(117_500));
        Timer::after_millis(1).await;
        assert_eq!((ssd.uart_reg_read(UART_RBR), ssd.uart_reg_read(UART_RBR)), (b'o', b'k'));
        ssd.uart_wire_send_with(b"x", WireFormat::n81(120_000));
        Timer::after_millis(1).await;
        assert_eq!(ssd.uart_stats().framing_errors, 3);
        ssd.uart_reg_read(UART_RBR);
        // wrong format: 7 data bits against 8N1
        ssd.uart_reg_read(UART_LSR);
        ssd.uart_wire_send_with(b"z", WireFormat { baud: 115_200, data_bits: 7, parity: false, stop_bits: 1 });
        Timer::after_millis(1).await;
        assert_eq!(ssd.uart_stats().framing_errors, 4);
        // the line status interrupt
        ssd.uart_reg_write(UART_IER, IER_LINE);
        assert_eq!(ssd.uart_reg_read(UART_IIR) & 0x0F, IIR_LINE);
    });
}

#[test]
fn loopback_connects_tx_to_rx() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(115_200);
        ssd.uart_reg_write(UART_MCR, MCR_LOOP);
        for b in *b"loop" {
            ssd.uart_reg_write(UART_THR, b);
        }
        Timer::after_millis(1).await;
        let got: Vec<u8> = (0..4).map(|_| ssd.uart_reg_read(UART_RBR)).collect();
        assert_eq!(got, b"loop");
        assert!(ssd.uart_wire_take().is_empty(), "nothing reached the wire");
    });
}

#[test]
fn transmitter_empty_interrupt() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(115_200);
        ssd.uart_reg_write(UART_IER, IER_THRE);
        assert_eq!(ssd.uart_reg_read(UART_IIR) & 0x0F, IIR_THRE, "empty at start");
        assert_eq!(ssd.uart_reg_read(UART_IIR) & 0x0F, IIR_NONE, "reading IIR cleared it");
        ssd.uart_reg_write(UART_THR, b'a');
        ssd.uart_reg_write(UART_THR, b'b');
        assert_eq!(ssd.uart_reg_read(UART_IIR) & 0x0F, IIR_NONE, "still has something to send");
        Timer::after_micros(FRAME / 1000 + 5).await;
        assert_eq!(ssd.uart_reg_read(UART_IIR) & 0x0F, IIR_THRE);
    });
}

#[test]
fn fifo_clear_bits() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(115_200);
        ssd.uart_wire_send(b"abc");
        Timer::after_millis(1).await;
        assert_ne!(ssd.uart_reg_read(UART_LSR) & LSR_DR, 0);
        ssd.uart_reg_write(UART_FCR, 0x03);
        assert_eq!(ssd.uart_reg_read(UART_LSR) & LSR_DR, 0);
        for b in *b"wxyz" {
            ssd.uart_reg_write(UART_THR, b);
        }
        ssd.uart_reg_write(UART_FCR, 0x05); // clear TX: 'w' is already being sent
        Timer::after_millis(1).await;
        assert_eq!(ssd.uart_wire_take(), b"w");
    });
}

/// Type `script` on the wire at 115200 and let the shell answer; returns what it printed.
fn shell_session(ssd: &Ssd, baud: u32, script: &[&str]) -> String {
    run(ssd, async {
        ssd.uart_init(baud);
        let mut io = ssd.uart_io();
        let driver = async {
            Timer::after_millis(50).await;
            for s in script {
                ssd.uart_wire_send_with(s.as_bytes(), WireFormat::n81(baud));
                Timer::after_millis(300).await;
            }
        };
        select(ssd.shell_run(&mut io), driver).await;
        ssd.uart_wire_text()
    })
}

#[test]
fn the_shell_runs_on_the_uart() {
    let ssd = Ssd::new();
    let o = shell_session(&ssd, 115_200, &["uptime\r", "uart\r"]);
    assert!(o.starts_with("ssd-dma-fw shell"), "{o}");
    assert!(o.contains("0d 00:00:0"), "{o}");
    assert!(o.contains("baud 115200  8N1  fifo on"), "{o}");
    assert_eq!(o.matches("ssd> ").count(), 3, "{o}");
    // the characters were typed in: the shell echoes them back
    assert!(o.contains("uptime") && o.contains("uart"));
    let s = ssd.uart_stats();
    assert_eq!(s.rx_bytes, 12);
    assert_eq!((s.overruns, s.framing_errors), (0, 0));
}

#[test]
fn shell_output_is_paced_by_the_baud_rate() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(9_600);
        let mut io = ssd.uart_io();
        let driver = async {
            Timer::after_millis(5).await;
            ssd.uart_wire_send_with(b"version\r", WireFormat::n81(9_600));
            Timer::after_millis(400).await;
        };
        select(ssd.shell_run(&mut io), driver).await;
        let w = ssd.uart_wire_take_timed();
        let n = w.len() as u64;
        assert!(n > 60);
        // every character takes 10 bits at 9600 baud: 1.04 ms, so n characters need at least (n - 1) frames
        let span = w.last().unwrap().0 - w.first().unwrap().0;
        assert!(span >= (n - 1) * 1_041_000, "{span} for {n} characters");
        assert!(w.windows(2).all(|p| p[1].0 - p[0].0 >= 1_040_000));
    });
}

#[test]
fn a_terminal_at_the_wrong_speed_gets_nothing_useful() {
    let ssd = Ssd::new();
    let o = shell_session(&ssd, 115_200, &[]);
    assert!(o.contains("ssd> "));
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(115_200);
        let mut io = ssd.uart_io();
        let driver = async {
            Timer::after_millis(20).await;
            ssd.uart_wire_send_with(b"uptime\r", WireFormat::n81(9_600));
            Timer::after_millis(200).await;
        };
        select(ssd.shell_run(&mut io), driver).await;
        let out = ssd.uart_wire_text();
        assert!(!out.contains("0d 00:00"), "{out}");
        assert_eq!(ssd.uart_stats().framing_errors, 7);
    });
}

#[test]
fn shell_command_reports_the_configuration() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.uart_init(57_600);
        let s = ssd.shell_exec("uart").await;
        assert!(s.contains("baud 57600") && s.contains("8N1") && s.contains("fifo on"), "{s}");
        assert!(ssd.shell_exec("help").await.contains("uart"));
    });
}
