//! In-band authentication for NVMe/TCP: DH-HMAC-CHAP with the NULL Diffie-Hellman group (feature `tcp`).
//!
//! A host with a secret configured (`fabrics auth host <hostnqn> <secret>`), or any host while authentication is required, must
//! authenticate after its admin Connect before the controller runs a command.  The exchange is the Fabrics Authentication Send /
//! Receive pair: negotiate, challenge, reply, success1 (and success2 when the host also challenged the controller).
//!
//! **Sources.**  Message layouts, ids, failure codes and the status come from the Linux `nvme.h` / `nvme-auth.h` headers (structs
//! `nvmf_auth_dhchap_*`, `nvmf_auth_send_command`; Failure1 is F1h, Failure2 F0h).  The response calculation is the one in the
//! Linux NVMe target: `HMAC(key, challenge || seqnum(le32) || tid(le16) || 00 || "HostHost" || hostnqn || 00 || subnqn)` for the host,
//! and with `"Controller"` and the NQNs swapped for the controller.  The key is the secret as is (no key transform).  Not checked
//! against a real initiator or the specification text.  Only SHA-256 and the NULL DH group are offered.  Secrets are plain bytes (no
//! `DHHC-1:` text format).  Random values come from a SHA-256 of the clock and a counter: fine for a model, not an RBG.

use alloc::vec::Vec;

use crate::crypto::sha256::hmac_sha256;

/// Security protocol of the authentication commands, and the protocol (SPSP) value.
pub const AUTH_SECP: u8 = 0xE9;
pub const AUTH_SPSP: u8 = 0x01;
/// Fabrics command types.
pub const FC_AUTH_SEND: u8 = 0x05;
pub const FC_AUTH_RECEIVE: u8 = 0x06;
/// Status of a command that needs the connection to authenticate first (`NVME_SC_AUTH_REQUIRED`, sct 1 / sc 91h).
pub const SC_AUTH_REQUIRED: u8 = 0x91;

const T_COMMON: u8 = 0;
const T_DHCHAP: u8 = 1;
const ID_NEGOTIATE: u8 = 0x00;
const ID_CHALLENGE: u8 = 0x01;
const ID_REPLY: u8 = 0x02;
const ID_SUCCESS1: u8 = 0x03;
const ID_SUCCESS2: u8 = 0x04;
const ID_FAILURE2: u8 = 0xF0;
const ID_FAILURE1: u8 = 0xF1;
/// HMAC-SHA-256 and the NULL DH group.
const HASH_SHA256: u8 = 1;
const DH_NULL: u8 = 0;
const HL: usize = 32;
const HDR: usize = 16;

/// Failure reasons (`rescode_exp`).
const REASON_FAILED: u8 = 1;
const REASON_HASH: u8 = 4;
const REASON_DH: u8 = 5;

/// The response of the host (`host`) or of the controller.
#[must_use]
pub fn response(host: bool, key: &[u8], challenge: &[u8], seq: u32, tid: u16, hostnqn: &str, subnqn: &str) -> [u8; 32] {
    let mut m: Vec<u8> = Vec::with_capacity(challenge.len() + 16 + hostnqn.len() + subnqn.len());
    m.extend_from_slice(challenge);
    m.extend_from_slice(&seq.to_le_bytes());
    m.extend_from_slice(&tid.to_le_bytes());
    m.push(0);
    if host {
        m.extend_from_slice(b"HostHost");
        m.extend_from_slice(hostnqn.as_bytes());
        m.push(0);
        m.extend_from_slice(subnqn.as_bytes());
    } else {
        m.extend_from_slice(b"Controller");
        m.extend_from_slice(subnqn.as_bytes());
        m.push(0);
        m.extend_from_slice(hostnqn.as_bytes());
    }
    hmac_sha256(key, &m)
}

fn ct_eq(a: &[u8], b: &[u8]) -> bool {
    let mut d = (a.len() ^ b.len()) as u32;
    for i in 0..a.len().max(b.len()) {
        d |= u32::from(a.get(i).copied().unwrap_or(0) ^ b.get(i).copied().unwrap_or(0));
    }
    d == 0
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Step {
    Idle,
    /// Negotiate accepted: the challenge is next.
    Negotiated,
    /// Challenge sent: a reply is next.
    Challenged,
    /// Reply verified: success1 is next.
    ReplyOk,
    /// Success1 sent for a bidirectional exchange: success2 is next.
    Success1Sent,
    Done,
    Failed,
}

/// The state of one connection's authentication.
pub(crate) struct AuthSt {
    step: Step,
    tid: u16,
    reason: u8,
    c1: [u8; 32],
    s1: u32,
    s2: u32,
    c2: [u8; 32],
    pub authed: bool,
}

impl AuthSt {
    pub fn new() -> Self {
        AuthSt { step: Step::Idle, tid: 0, reason: REASON_FAILED, c1: [0; 32], s1: 0, s2: 0, c2: [0; 32], authed: false }
    }

    fn fail(&mut self, reason: u8) {
        self.step = Step::Failed;
        self.reason = reason;
        self.authed = false;
    }

    /// Authentication Send: a message from the host.  Returns false when it was malformed or out of order (the next Receive then says failure).
    #[allow(clippy::too_many_arguments)] // the exchange needs both NQNs, both keys and fresh randomness
    pub fn send(&mut self, d: &[u8], hostnqn: &str, subnqn: &str, host_key: &[u8], ctrl_key: Option<&[u8]>, seq: u32, rnd: [u8; 32]) -> bool {
        if d.len() < 8 {
            self.fail(REASON_FAILED);
            return false;
        }
        let (ty, id) = (d[0], d[1]);
        let tid = u16::from_le_bytes([d[4], d[5]]);
        match (ty, id) {
            (T_COMMON, ID_NEGOTIATE) => {
                *self = AuthSt::new(); // a Negotiate restarts the exchange
                // sc_c (6) must be 0, one protocol descriptor (7); descriptor: authid, rsvd, halen, dhlen, idlist[60]
                if d.len() < 8 + 64 || d[6] != 0 || d[7] != 1 || d[8] != 1 {
                    self.fail(REASON_FAILED);
                    return false;
                }
                let (halen, dhlen) = (d[10] as usize, d[11] as usize);
                if halen == 0 || halen > 30 || dhlen == 0 || dhlen > 30 {
                    self.fail(REASON_FAILED);
                    return false;
                }
                let ids = &d[12..12 + 60];
                if !ids[..halen].contains(&HASH_SHA256) {
                    self.fail(REASON_HASH);
                    return false;
                }
                if !ids[30..30 + dhlen].contains(&DH_NULL) {
                    self.fail(REASON_DH);
                    return false;
                }
                self.tid = tid;
                self.s1 = seq;
                self.c1 = rnd;
                self.step = Step::Negotiated;
                true
            }
            (T_DHCHAP, ID_REPLY) if self.step == Step::Challenged && tid == self.tid => {
                if d.len() < HDR + HL || d[6] as usize != HL || u16::from_le_bytes([d[10], d[11]]) != 0 {
                    self.fail(REASON_FAILED);
                    return false;
                }
                let cvalid = d[8] != 0;
                let s2 = u32::from_le_bytes([d[12], d[13], d[14], d[15]]);
                if d.len() < HDR + HL + if cvalid { HL } else { 0 } {
                    self.fail(REASON_FAILED);
                    return false;
                }
                let want = response(true, host_key, &self.c1, self.s1, self.tid, hostnqn, subnqn);
                if !ct_eq(&want, &d[HDR..HDR + HL]) {
                    self.fail(REASON_FAILED);
                    return false;
                }
                if s2 != 0 {
                    // the host also challenges the controller: it needs a controller key
                    if !cvalid || ctrl_key.is_none() {
                        self.fail(REASON_FAILED);
                        return false;
                    }
                    self.c2.copy_from_slice(&d[HDR + HL..HDR + 2 * HL]);
                    self.s2 = s2;
                } else {
                    self.authed = true; // unidirectional: the host is authenticated now
                }
                self.step = Step::ReplyOk;
                true
            }
            (T_DHCHAP, ID_SUCCESS2) if self.step == Step::Success1Sent && tid == self.tid => {
                self.authed = true;
                self.step = Step::Done;
                true
            }
            (T_DHCHAP, ID_FAILURE2) => {
                self.fail(REASON_FAILED);
                true
            }
            _ => {
                self.fail(REASON_FAILED);
                false
            }
        }
    }

    /// Authentication Receive: the controller's next message (at most `al` bytes).  `None` when `al` is too small.
    pub fn receive(&mut self, al: usize, hostnqn: &str, subnqn: &str, ctrl_key: Option<&[u8]>) -> Option<Vec<u8>> {
        let msg = match self.step {
            Step::Negotiated => {
                let mut m = alloc::vec![0u8; HDR + HL];
                m[0] = T_DHCHAP;
                m[1] = ID_CHALLENGE;
                m[4..6].copy_from_slice(&self.tid.to_le_bytes());
                m[6] = HL as u8;
                m[8] = HASH_SHA256;
                m[9] = DH_NULL;
                // dhvlen (10..12) = 0
                m[12..16].copy_from_slice(&self.s1.to_le_bytes());
                m[HDR..].copy_from_slice(&self.c1);
                self.step = Step::Challenged;
                m
            }
            Step::ReplyOk => {
                let bidir = self.s2 != 0;
                let mut m = alloc::vec![0u8; HDR + if bidir { HL } else { 0 }];
                m[0] = T_DHCHAP;
                m[1] = ID_SUCCESS1;
                m[4..6].copy_from_slice(&self.tid.to_le_bytes());
                m[6] = HL as u8;
                if bidir {
                    let key = ctrl_key.unwrap_or(&[]);
                    m[8] = 1; // rvalid
                    let r = response(false, key, &self.c2, self.s2, self.tid, hostnqn, subnqn);
                    m[HDR..].copy_from_slice(&r);
                    self.step = Step::Success1Sent;
                } else {
                    self.step = Step::Done;
                }
                m
            }
            _ => {
                let mut m = alloc::vec![0u8; 8];
                m[0] = T_DHCHAP;
                m[1] = ID_FAILURE1;
                m[4..6].copy_from_slice(&self.tid.to_le_bytes());
                m[6] = 1; // rescode: failed
                m[7] = self.reason;
                self.step = Step::Failed;
                m
            }
        };
        if msg.len() > al {
            return None;
        }
        Some(msg)
    }

    pub fn done(&self) -> bool {
        self.authed && matches!(self.step, Step::Done)
    }

    pub fn failed(&self) -> bool {
        self.step == Step::Failed
    }
}

// ---- initiator side: builders and parsers used by hosts built on the crate and by the tests --------------------------------

/// Authentication Negotiate offering SHA-256 and the NULL DH group.
#[must_use]
pub fn negotiate(tid: u16) -> Vec<u8> {
    let mut m = alloc::vec![0u8; 8 + 64];
    m[4..6].copy_from_slice(&tid.to_le_bytes());
    m[7] = 1; // napd
    m[8] = 1; // authid: DH-HMAC-CHAP
    m[10] = 1; // halen
    m[11] = 1; // dhlen
    m[12] = HASH_SHA256;
    m[12 + 30] = DH_NULL;
    m
}

/// Parse the controller's challenge: `(tid, seqnum, C1)`.
#[must_use]
pub fn parse_challenge(d: &[u8]) -> Option<(u16, u32, [u8; 32])> {
    if d.len() < HDR + HL || d[0] != T_DHCHAP || d[1] != ID_CHALLENGE || d[6] as usize != HL || d[8] != HASH_SHA256 || d[9] != DH_NULL {
        return None;
    }
    let mut c = [0u8; 32];
    c.copy_from_slice(&d[HDR..HDR + HL]);
    Some((u16::from_le_bytes([d[4], d[5]]), u32::from_le_bytes([d[12], d[13], d[14], d[15]]), c))
}

/// The host's Reply; `ctrl_challenge` (C2) with its sequence number asks the controller to authenticate too.
#[must_use]
pub fn reply(tid: u16, rval: &[u8; 32], ctrl_challenge: Option<([u8; 32], u32)>) -> Vec<u8> {
    let mut m = alloc::vec![0u8; HDR + HL + if ctrl_challenge.is_some() { HL } else { 0 }];
    m[0] = T_DHCHAP;
    m[1] = ID_REPLY;
    m[4..6].copy_from_slice(&tid.to_le_bytes());
    m[6] = HL as u8;
    m[HDR..HDR + HL].copy_from_slice(rval);
    if let Some((c2, s2)) = ctrl_challenge {
        m[8] = 1; // cvalid
        m[12..16].copy_from_slice(&s2.to_le_bytes());
        m[HDR + HL..].copy_from_slice(&c2);
    }
    m
}

/// Parse Success1: the controller's response when it was asked to authenticate (`rvalid`).
#[must_use]
pub fn parse_success1(d: &[u8]) -> Option<Option<[u8; 32]>> {
    if d.len() < HDR || d[0] != T_DHCHAP || d[1] != ID_SUCCESS1 {
        return None;
    }
    if d[8] == 0 {
        return Some(None);
    }
    let r = d.get(HDR..HDR + HL)?;
    let mut o = [0u8; 32];
    o.copy_from_slice(r);
    Some(Some(o))
}

#[must_use]
pub fn success2(tid: u16) -> Vec<u8> {
    let mut m = alloc::vec![0u8; 16];
    m[0] = T_DHCHAP;
    m[1] = ID_SUCCESS2;
    m[4..6].copy_from_slice(&tid.to_le_bytes());
    m
}

/// Is `d` a Failure1 message?
#[must_use]
pub fn is_failure1(d: &[u8]) -> bool {
    d.len() >= 8 && d[0] == T_DHCHAP && d[1] == ID_FAILURE1
}
