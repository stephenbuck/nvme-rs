//! Random input on every wire the host (or a management controller) writes to: no byte sequence may panic the firmware.
//!
//! Each test drives one parser with a fixed-seed generator, so a failure reproduces exactly; the panic message names the case.  The
//! inputs are structured where a parser checks a length or CRC first (a valid common header with random fields, an MI message with a
//! good integrity check), so most cases reach the code past that check instead of dying on it.  Plain random bytes are mixed in.

use nvme_rs::fabrics::*;
use nvme_rs::mctp::{CTL_SET_EID, MSG_CONTROL, MSG_NVME_MI};
use nvme_rs::nvmerdma::*;
use nvme_rs::nvmetcp::*;
use nvme_rs::opal::{COMID_BASE, SECP_TCG};
use nvme_rs::Ssd;
use chacha20::rand_core::{Rng as _, SeedableRng};
use chacha20::ChaCha20Rng;

mod common;
use common::run;

/// The inputs come from RustCrypto's ChaCha20 generator with a fixed seed per test, so a failing case reproduces exactly.
struct Rng(ChaCha20Rng);

impl Rng {
    fn seeded(seed: u64) -> Self {
        Rng(ChaCha20Rng::seed_from_u64(seed))
    }
    fn next(&mut self) -> u64 {
        self.0.next_u64()
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
    fn byte(&mut self) -> u8 {
        self.next().to_le_bytes()[0]
    }
    fn bytes(&mut self, max: usize) -> Vec<u8> {
        let mut b = vec![0; self.below(max as u64 + 1) as usize];
        self.0.fill_bytes(&mut b);
        b
    }
    /// A value near a boundary more often than uniform: 0, 1, the limits, or anything.
    fn edgy_u32(&mut self) -> u32 {
        match self.below(6) {
            0 => 0,
            1 => 1,
            2 => u32::MAX,
            3 => self.below(256) as u32,
            4 => 1 << self.below(32),
            _ => self.next() as u32,
        }
    }
}

const HOST: &str = "nqn.2024-01.org.example:host1";
const CASES: u64 = 4000;

/// One NVMe/TCP PDU with a well-formed 8 byte common header and random everything else (types, lengths, offsets, flags).
fn tcp_pdu(r: &mut Rng) -> Vec<u8> {
    if r.below(5) == 0 {
        return r.bytes(300); // anything at all
    }
    let ty = [0x00, 0x04, 0x06, 0x02, 0x03, 0x05, 0x07, 0x09, r.byte()][r.below(9) as usize];
    let hlen = [8u8, 24, 72, 128, r.byte()][r.below(5) as usize];
    let mut body = r.bytes(260);
    let total = 8 + body.len();
    let plen = if r.below(4) == 0 { r.edgy_u32() } else { total as u32 };
    let pdo = if r.below(2) == 0 { hlen.wrapping_add(if r.below(2) == 0 { 4 } else { 0 }) } else { r.byte() };
    let flags = r.byte() & 0x0F;
    let mut p = vec![ty, flags, hlen, pdo];
    p.extend_from_slice(&plen.to_le_bytes());
    p.append(&mut body);
    p
}

#[test]
fn random_nvme_tcp_pdus_never_panic() {
    let ssd = Ssd::new();
    let mut r = Rng::seeded(0x7C9_0001);
    run(&ssd, async {
        for case in 0..CASES {
            let c = ssd.tcp_accept().expect("a free connection slot");
            // half the cases speak to a connection past its handshake, some past an admin Connect
            match r.below(3) {
                0 => {}
                1 => {
                    let _ = ssd.tcp_send(c, &ic_req(Digests::NONE, 0)).await;
                }
                _ => {
                    let _ = ssd.tcp_send(c, &ic_req(Digests::NONE, 0)).await;
                    let _ = ssd.tcp_send(c, &capsule(&sqe_connect(1, 0, 7, 0), &connect_data([1; 16], 0xFFFF, "nqn.2014-08.org.nvmexpress:uuid:00000000-0000-0000-0000-000000000000", HOST), Digests::NONE)).await;
                }
            }
            for _ in 0..1 + r.below(4) {
                let p = tcp_pdu(&mut r);
                // in random pieces: the framing must reassemble anything
                let mut rest = &p[..];
                while !rest.is_empty() {
                    let k = 1 + r.below(rest.len() as u64) as usize;
                    if ssd.tcp_send(c, &rest[..k]).await.is_err() {
                        break;
                    }
                    rest = &rest[k..];
                }
                let _ = ssd.tcp_recv(c).await;
            }
            let _ = case;
            let _ = ssd.tcp_close(c).await;
        }
        let parsed = ssd.tcp_stats().pdus_in;
        assert!(parsed > CASES, "the PDUs must get past the framing: {parsed}");
    });
}

#[test]
fn random_rdma_connection_requests_and_capsules_never_panic() {
    let ssd = Ssd::new();
    let mut r = Rng::seeded(0x7C9_0002);
    run(&ssd, async {
        let (mut opened, mut answered) = (0, 0);
        for _ in 0..CASES {
            // a random CM request: either fully random or the right size with random fields
            let req = if r.below(2) == 0 { r.bytes(64) } else { rdma_cm_request(r.below(3) as u16, r.below(70) as u16, r.edgy_u32() as u16, r.edgy_u32() as u16, r.edgy_u32() as u16) };
            let _ = ssd.rdma_cm_connect(&req);
            let Ok(qp) = ssd.rdma_open(0, 7, 0, HOST).await else { continue };
            opened += 1;
            for _ in 0..1 + r.below(4) {
                let mut sqe = [0u8; 64];
                for b in &mut sqe {
                    *b = r.byte();
                }
                sqe[0] = [0x7F, 0x06, 0x02, 0x09, 0x0A, 0x01, 0x18, r.byte()][r.below(8) as usize]; // fabrics, identify, log page, features, I/O, anything
                if sqe[0] == 0x7F {
                    sqe[4] = [0x00, 0x01, 0x04, 0x05, 0x06, 0x08, r.byte()][r.below(7) as usize];
                }
                let incap = r.bytes(200);
                let cap = if r.below(6) == 0 { r.bytes(100) } else { rdma_capsule(&sqe, &incap) };
                let _ = ssd.rdma_send(qp, &cap).await;
                while let Ok(Some(_)) = ssd.rdma_poll(qp).await {
                    answered += 1;
                }
            }
            let _ = ssd.rdma_disconnect(qp).await;
        }
        assert!(opened > CASES / 2 && answered > CASES / 2, "the capsules must reach the controller: {opened} queue pairs, {answered} responses");
    });
}

#[test]
fn random_mctp_packets_and_mi_messages_never_panic() {
    const BMC: u8 = 0x09;
    const EP: u8 = 0x1D;
    let ssd = Ssd::new();
    let mut r = Rng::seeded(0x7C9_0003);
    run(&ssd, async {
        let mut answered = 0;
        for _ in 0..CASES {
            // a random Set Endpoint ID of the case before may have moved the endpoint: put it back (a forced set, from the null EID)
            let _ = ssd.mctp_control_request(0, BMC, CTL_SET_EID, &[1, EP]).await;
            match r.below(3) {
                // a raw packet: random header fields and body
                0 => {
                    let mut p = vec![[1u8, r.byte()][r.below(2) as usize], [EP, 0, 0xFF, r.byte()][r.below(4) as usize], BMC, r.byte()];
                    p.extend(r.bytes(80));
                    ssd.mctp_deliver(&p).await;
                }
                // a control message
                1 => {
                    answered += u64::from(ssd.mctp_control_request(EP, BMC, r.byte(), &r.bytes(16)).await.is_some());
                }
                // an NVMe-MI message with a good integrity check and a random body, in random size fragments
                _ => {
                    let nmimt = [1u8, 2, 4, r.byte() & 0x0F][r.below(4) as usize];
                    let msg = Ssd::mi_frame(nmimt, &r.bytes(120));
                    let mtu = [8usize, 16, 64, 68][r.below(4) as usize];
                    answered += u64::from(ssd.mctp_request(EP, BMC, r.byte() & 7, mtu, &msg).await.is_some());
                }
            }
            while ssd.mctp_poll().is_some() {}
        }
        assert!(answered > CASES / 3, "the messages must reach the MI and control handlers: {answered} answers");
    });
}

#[test]
fn random_smbus_writes_never_panic() {
    let ssd = Ssd::new();
    let mut r = Rng::seeded(0x7C9_0004);
    run(&ssd, async {
        let (mctp7, mi7) = ssd.smbus_addresses();
        for _ in 0..CASES {
            let addr = [mctp7, mi7, r.byte() & 0x7F][r.below(3) as usize];
            let data = if r.below(2) == 0 {
                r.bytes(80)
            } else {
                // a well-formed SMBus MCTP frame (command code, byte count, source, PEC) around a random packet
                // (to the null EID, which the endpoint answers whatever its EID: a control or MI message, or any type)
                let mut pkt = vec![1, 0, 0x0B, 0xC8 | (r.byte() & 7), [MSG_CONTROL, MSG_NVME_MI, r.byte()][r.below(3) as usize]];
                pkt.extend(r.bytes(64));
                nvme_rs::smbus::mctp_frame(mctp7, 0x11, &pkt)
            };
            ssd.smbus_write(if data.len() > 5 && r.below(4) != 0 { mctp7 } else { addr }, &data).await;
            let _ = ssd.smbus_read(addr, &r.bytes(4));
            while ssd.smbus_tx_next().is_some() {}
        }
        let st = ssd.smbus_stats();
        assert!(u64::from(st.rx_frames) > CASES / 4 && st.bad_frames > 0, "well-formed frames must reach MCTP, malformed ones the frame checks: {st:?}");
    });
}

#[test]
fn random_tcg_security_send_payloads_never_panic() {
    let ssd = Ssd::new();
    let mut r = Rng::seeded(0x7C9_0005);
    run(&ssd, async {
        let mut answered = 0;
        for _ in 0..CASES {
            match r.below(3) {
                // a random ComPacket on the TCG ComID
                0 => {
                    let _ = ssd.security_send(SECP_TCG, COMID_BASE, &r.bytes(512)).await;
                }
                // a random token stream inside well-formed packet headers, in or out of a session
                1 => {
                    answered += u64::from(ssd.tcg_exchange(0, 0, &r.bytes(200)).await.is_ok());
                }
                // a token stream that starts with a call token, so the parser goes deeper
                _ => {
                    let mut t = vec![0xF8, 0xA8];
                    t.extend(r.bytes(120));
                    answered += u64::from(ssd.tcg_exchange(r.edgy_u32(), r.edgy_u32(), &t).await.is_ok());
                }
            }
        }
        assert!(answered > CASES / 3, "the payloads must reach the session manager: {answered} answers");
    });
}

#[test]
fn random_authentication_messages_never_panic() {
    let ssd = Ssd::new();
    let mut r = Rng::seeded(0x7C9_0006);
    run(&ssd, async {
        ssd.shell_exec(&format!("fabrics auth host {HOST} some-secret")).await;
        let mut answered = 0;
        for _ in 0..CASES / 4 {
            let c = ssd.tcp_accept().expect("a free connection slot");
            if ssd.tcp_init(c, Digests::NONE, 3).await.is_err() || ssd.tcp_connect(c, 0, 7, 0, HOST, Digests::NONE).await.is_err() {
                continue;
            }
            for _ in 0..1 + r.below(4) {
                // a message of a real type and id (Negotiate, Reply, Success2, Failure2) more often than not, with random contents
                let mut m = r.bytes(120);
                if m.len() >= 2 && r.below(4) != 0 {
                    let (ty, id) = [(0u8, 0x00u8), (1, 0x02), (1, 0x04), (1, 0xF0)][r.below(4) as usize];
                    m[0] = ty;
                    m[1] = id;
                }
                let send = sqe_auth_send(1, m.len() as u32, true);
                if let Ok(rep) = ssd.tcp_exec(c, &send, &m, Digests::NONE).await {
                    answered += u64::from(rep.status == 0);
                }
                // and a Receive of a random size: the controller's next message, cut to fit
                let _ = ssd.tcp_exec(c, &sqe_auth_recv(2, r.below(80) as u32), &[], Digests::NONE).await;
            }
            let _ = ssd.tcp_close(c).await;
        }
        assert!(answered > 0, "some messages must be accepted by the authentication state machine");
    });
}
