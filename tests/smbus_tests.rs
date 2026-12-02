//! SMBus / I2C binding: PEC, MCTP over SMBus, the basic management command, and the serve loop over scripted bus doubles.
//!
//! Run:  cargo test --release --features sim,smbus,mctp --test smbus_tests

use std::collections::VecDeque;

use ssd_dma_fw_embassy::smbus::*;
use ssd_dma_fw_embassy::{sim, Ssd};

const BMC7: u8 = 0x11; // the bus owner's 7-bit address
const BMC_EID: u8 = 0x0B;

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

/// An MCTP packet carrying `msg` (single packet request, null destination EID).
fn mctp_pkt(msg: &[u8]) -> Vec<u8> {
    let mut p = vec![1, 0, BMC_EID, 0x80 | 0x40 | 0x08 | 1];
    p.extend_from_slice(msg);
    p
}

const GET_EID: [u8; 3] = [0x00, 0x80 | 1, 0x02];

/// Check a frame the drive sends: address byte, command, count, source, PEC.  Returns the MCTP packet.
fn unframe(dest7: u8, f: &[u8]) -> Vec<u8> {
    assert_eq!(f[0], MCTP_SMBUS_CMD);
    assert_eq!(f[1] as usize + 3, f.len());
    assert_eq!(f[2] & 1, 1, "source address byte has bit 0 set");
    let (body, p) = f.split_at(f.len() - 1);
    assert_eq!(pec(pec(0, &[dest7 << 1]), body), p[0], "PEC");
    body[3..].to_vec()
}

#[test]
fn pec_matches_the_crc8_check_value() {
    assert_eq!(pec(0, b"123456789"), 0xF4); // CRC-8 / poly 07 / init 0
    assert_eq!(pec(0, &[]), 0);
}

#[test]
fn mctp_over_smbus_round_trip() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let me = ssd.smbus_addresses().0;
        let f = mctp_frame(me, BMC7, &mctp_pkt(&GET_EID));
        ssd.smbus_write(me, &f).await;
        assert_eq!(ssd.smbus_peer(), Some(BMC7));
        let (dest, out) = ssd.smbus_tx_next().expect("a response");
        assert_eq!(dest, BMC7);
        let p = unframe(dest, &out);
        assert_eq!((p[1], p[2], p[3] & 8), (BMC_EID, p[2], 0), "addressed to the requester, TO clear");
        assert_eq!(&p[4..8], &[0x00, 1, 0x02, 0x00], "control message, Get Endpoint ID, success");
        assert!(ssd.smbus_tx_next().is_none());
        let s = ssd.smbus_stats();
        assert_eq!((s.rx_frames, s.pec_errors, s.bad_frames), (1, 0, 0));
    });
}

#[test]
fn bad_frames_are_counted_and_not_delivered() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let me = ssd.smbus_addresses().0;
        let good = mctp_frame(me, BMC7, &mctp_pkt(&GET_EID));
        let mut bad_pec = good.clone();
        *bad_pec.last_mut().unwrap() ^= 1;
        let mut bad_cmd = good.clone();
        bad_cmd[0] = 0x10;
        let mut bad_len = good.clone();
        bad_len[1] += 1;
        let mut no_src_bit = good.clone();
        no_src_bit[2] &= !1;
        for f in [&bad_pec, &bad_cmd, &bad_len, &no_src_bit, &good[..3].to_vec()] {
            ssd.smbus_write(me, f).await;
        }
        ssd.smbus_write(me + 1, &good).await; // another address: ignored
        assert!(ssd.smbus_tx_next().is_none());
        assert_eq!(ssd.smbus_peer(), None);
        let s = ssd.smbus_stats();
        assert_eq!((s.pec_errors, s.bad_frames, s.rx_frames), (1, 4, 0));
    });
}

#[test]
fn basic_management_read() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = ssd.smbus_addresses().1;
        assert!(ssd.smbus_read(a + 1, &[0]).is_none(), "wrong address");
        assert!(ssd.smbus_read(a, &[1]).is_none(), "unknown command code");
        let r = ssd.smbus_read(a, &[0]).unwrap();
        assert_eq!(r.len(), 1 + MI_BASIC_LEN as usize + 1);
        assert_eq!(r[0], MI_BASIC_LEN);
        assert_eq!(pec(pec(0, &[a << 1, 0, a << 1 | 1]), &r[..r.len() - 1]), *r.last().unwrap(), "PEC covers the address bytes");
        assert_eq!(r[2], 0x1F, "no SMART warning: all bits set");
        assert_eq!(r[1] & SFLGS_DF, SFLGS_DF);
        assert_eq!(r[4], 0, "no life used");
        ssd.nvme_set_temperature(Some(360));
        assert_eq!(ssd.smbus_read(a, &[0]).unwrap()[3], 87);
        ssd.nvme_set_temperature(Some(300));
        assert_eq!(ssd.smbus_read(a, &[]).unwrap()[3], 27, "no command byte reads the same block");
        assert_eq!(ssd.smbus_stats().mi_reads, 3, "only answered reads count");
    });
    assert_eq!([ctemp(213), ctemp(214), ctemp(272), ctemp(273), ctemp(399), ctemp(400)], [0xC4, 0xC5, 0xFF, 0, 126, 0x7F]);
}

enum Step {
    Ev(TargetEvent, Vec<u8>),
}

/// A bus owner that plays back transactions and records what the drive answers.
struct Script {
    steps: VecDeque<Step>,
    answers: Vec<Vec<u8>>,
}

impl SmbusTarget for Script {
    async fn listen(&mut self, buf: &mut [u8]) -> Result<TargetEvent, SmbusError> {
        let Step::Ev(e, data) = self.steps.pop_front().ok_or(SmbusError::Closed)?;
        buf[..data.len()].copy_from_slice(&data);
        Ok(e)
    }
    async fn respond(&mut self, data: &[u8]) -> Result<(), SmbusError> {
        self.answers.push(data.to_vec());
        Ok(())
    }
}

#[derive(Default)]
struct Bus {
    sent: Vec<(u8, Vec<u8>)>,
    nak: bool,
}

impl SmbusController for Bus {
    async fn write(&mut self, addr7: u8, data: &[u8]) -> Result<(), SmbusError> {
        if self.nak {
            return Err(SmbusError::Nak);
        }
        self.sent.push((addr7, data.to_vec()));
        Ok(())
    }
}

#[test]
fn serve_loop_answers_both_interfaces() {
    let ssd = Ssd::new();
    let (me, mi) = ssd.smbus_addresses();
    let mut t = Script {
        steps: VecDeque::from([
            Step::Ev(TargetEvent::Write { addr: me, len: 0 }, vec![]), // a write with no content: bad frame
            Step::Ev(TargetEvent::WriteRead { addr: mi, len: 1 }, vec![0]),
            { let f = mctp_frame(me, BMC7, &mctp_pkt(&GET_EID)); Step::Ev(TargetEvent::Write { addr: me, len: f.len() }, f) },
        ]),
        answers: vec![],
    };
    let mut b = Bus::default();
    run(&ssd, ssd.smbus_serve(&mut t, &mut b));
    assert_eq!(t.answers.len(), 1);
    assert_eq!(t.answers[0].len(), 1 + MI_BASIC_LEN as usize + 1);
    assert_eq!(b.sent.len(), 1);
    assert_eq!(b.sent[0].0, BMC7);
    let p = unframe(BMC7, &b.sent[0].1);
    assert_eq!(&p[4..8], &[0x00, 1, 0x02, 0x00]);
    let s = ssd.smbus_stats();
    assert_eq!((s.rx_frames, s.bad_frames, s.mi_reads, s.tx_frames, s.tx_failed), (1, 1, 1, 1, 0));
}

#[test]
fn unacknowledged_transmissions_are_counted() {
    let ssd = Ssd::new();
    let me = ssd.smbus_addresses().0;
    let f = mctp_frame(me, BMC7, &mctp_pkt(&GET_EID));
    let mut t = Script { steps: VecDeque::from([Step::Ev(TargetEvent::Write { addr: me, len: f.len() }, f)]), answers: vec![] };
    let mut b = Bus { nak: true, ..Default::default() };
    run(&ssd, ssd.smbus_serve(&mut t, &mut b));
    assert_eq!(ssd.smbus_stats().tx_failed, 1);
    assert_eq!(ssd.smbus_stats().tx_frames, 0);
}

#[cfg_attr(not(feature = "timing-model"), ignore = "needs the timing model")]
#[test]
fn bus_time_is_modelled() {
    let ssd = Ssd::new();
    let me = ssd.smbus_addresses().0;
    let f = mctp_frame(me, BMC7, &mctp_pkt(&GET_EID));
    let n = f.len();
    let mut t = Script { steps: VecDeque::from([Step::Ev(TargetEvent::Write { addr: me, len: n }, f)]), answers: vec![] };
    let mut b = Bus::default();
    let start = ssd_dma_fw_embassy::time::now_ns();
    run(&ssd, ssd.smbus_serve(&mut t, &mut b));
    let us = (ssd_dma_fw_embassy::time::now_ns() - start) / 1000;
    // at least the transmitted response at 100 kHz: > 10 bytes * 90 us
    assert!(us > 900, "{us} us");
}
