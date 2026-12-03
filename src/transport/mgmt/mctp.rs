//! MCTP (DMTF DSP0236) endpoint with the NVMe-MI (DSP0235 / NVM Express Management Interface) message type.
//!
//! All header layouts, command codes, status codes and structure layouts are written from memory
//! and have not been checked against the specifications.  See `docs/MCTP.md`.
//!
//! The physical binding is not modelled: a bus owner (a BMC, in the tests) hands packets to
//! `mctp_deliver` and takes the endpoint's packets from `mctp_poll`.  The management path works with
//! the controller disabled; NVMe-MI Admin commands are pushed into the admin queue past the CC.EN gate.

use alloc::collections::{BTreeMap, VecDeque};
#[cfg(feature = "host")]
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::nvme::*;
use crate::regs::*;
use crate::system::Ssd;
use crate::time::sleep_ns;

pub const MCTP_HDR_VER: u8 = 1;
pub const BASELINE_MTU: usize = 64;
/// Largest MCTP message this endpoint reassembles (NVMe-MI limit).
pub const MAX_MSG: usize = 4224;
/// EIDs 0..=7 are reserved, 255 is the broadcast EID.
pub const EID_MIN: u8 = 8;

pub const MSG_CONTROL: u8 = 0x00;
pub const MSG_NVME_MI: u8 = 0x04;

// MCTP control commands and completion codes
pub const CTL_SET_EID: u8 = 0x01;
pub const CTL_GET_EID: u8 = 0x02;
pub const CTL_GET_UUID: u8 = 0x03;
pub const CTL_GET_VERSION: u8 = 0x04;
pub const CTL_GET_MSG_TYPES: u8 = 0x05;
pub const CC_SUCCESS: u8 = 0;
pub const CC_ERROR: u8 = 1;
pub const CC_INVALID_DATA: u8 = 2;
pub const CC_INVALID_LENGTH: u8 = 3;
pub const CC_UNSUPPORTED_CMD: u8 = 5;
pub const CC_MSG_TYPE_UNSUPPORTED: u8 = 0x80;

/// The endpoint's UUID.
pub const ENDPOINT_UUID: [u8; 16] = *b"EmbassySsdDmaMCT";

// NVMe-MI message types (NMIMT)
pub const NMIMT_MI_COMMAND: u8 = 1;
pub const NMIMT_ADMIN: u8 = 2;

// NVMe-MI commands
pub const MI_READ_DATA_STRUCTURE: u8 = 0;
pub const MI_SUBSYSTEM_HEALTH: u8 = 1;
pub const MI_CONTROLLER_HEALTH: u8 = 2;
pub const MI_CONFIG_SET: u8 = 3;
pub const MI_CONFIG_GET: u8 = 4;
pub const MI_VPD_READ: u8 = 5;
pub const MI_VPD_WRITE: u8 = 6;
pub const MI_RESET: u8 = 7;
pub const MI_SES_RECEIVE: u8 = 8;
pub const MI_SES_SEND: u8 = 9;
pub const MI_ENDPOINT_BUF_READ: u8 = 0x0A;
pub const MI_ENDPOINT_BUF_WRITE: u8 = 0x0B;
pub const MI_SHUTDOWN: u8 = 0x0C;

/// Management Endpoint Buffer size (bytes).
pub const EP_BUF_SIZE: usize = 512;
/// SES diagnostic pages: supported list, configuration, enclosure status / control.
pub const SES_PAGE_SUPPORTED: u8 = 0;
pub const SES_PAGE_CONFIG: u8 = 1;
pub const SES_PAGE_STATUS: u8 = 2;
/// SES element type: Array Device Slot (one element, the drive's own slot).
pub const SES_ELEM_ARRAY_SLOT: u8 = 0x17;

/// Admin opcodes NVMe-MI Send / Receive (tunnel an NVMe-MI command through the admin queue).
pub const OP_NVME_MI_SEND: u8 = 0x1D;
pub const OP_NVME_MI_RECEIVE: u8 = 0x1E;

// NVMe-MI status
pub const MIS_SUCCESS: u8 = 0;
pub const MIS_INTERNAL_ERROR: u8 = 2;
pub const MIS_INVALID_OPCODE: u8 = 3;
pub const MIS_INVALID_PARAMETER: u8 = 4;
pub const MIS_INVALID_COMMAND_SIZE: u8 = 5;
pub const MIS_INVALID_INPUT_SIZE: u8 = 6;

// Read NVMe-MI Data Structure types
pub const DS_SUBSYSTEM_INFO: u8 = 0;
pub const DS_PORT_INFO: u8 = 1;
pub const DS_CONTROLLER_LIST: u8 = 2;
pub const DS_CONTROLLER_INFO: u8 = 3;
pub const DS_COMMAND_LIST: u8 = 4;

// Configuration identifiers
pub const CFG_HEALTH_STATUS_CHANGE: u8 = 2;
pub const CFG_MCTP_TU_SIZE: u8 = 3;

pub const VPD_SIZE: usize = 256;

/// Admin commands the management interface passes to the controller.
pub const MI_ADMIN_OPCODES: [u8; 12] = [
    OP_IDENTIFY, OP_GET_LOG_PAGE, OP_GET_FEATURES, OP_SET_FEATURES, OP_FW_DOWNLOAD, OP_FW_COMMIT, OP_FORMAT_NVM, OP_SANITIZE,
    OP_SECURITY_SEND, OP_SECURITY_RECEIVE, OP_DEVICE_SELF_TEST, OP_NS_MGMT,
];

pub use crate::util::crc::crc32c;

struct Asm {
    next_seq: u8,
    data: Vec<u8>,
}

/// `(status, reserved bytes, payload)` of the last NVMe-MI Send.
type MiLast = (u8, [u8; 3], Vec<u8>);

pub struct MctpState {
    eid: Cell<u8>,
    /// Transmission unit (payload bytes per packet) for packets the endpoint sends and accepts.
    mtu: Cell<usize>,
    asm: RefCell<BTreeMap<(u8, u8), Asm>>,
    out: RefCell<VecDeque<Vec<u8>>>,
    health_mask: Cell<u32>,
    vpd: RefCell<Vec<u8>>,
    buf: Cell<Option<u64>>,
    epbuf: RefCell<Vec<u8>>,
    ses_ident: Cell<bool>,
    ses_fault: Cell<bool>,
    ses_gen: Cell<u32>,
    /// Response of the last NVMe-MI Send (admin 1Dh), for NVMe-MI Receive (1Eh).
    mi_last: RefCell<Option<MiLast>>,
    /// Packets / messages thrown away, by cause.
    pub dropped: Cell<u32>,
    pub crc_errors: Cell<u32>,
}

impl core::fmt::Debug for MctpState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("MctpState").finish_non_exhaustive()
    }
}

impl MctpState {
    #[must_use]
    pub fn new() -> Self {
        let mut vpd = vec![0u8; VPD_SIZE];
        let id = b"EMBASSY SSD DMA   SN0001";
        vpd[..id.len()].copy_from_slice(id);
        MctpState {
            eid: Cell::new(0),
            mtu: Cell::new(BASELINE_MTU),
            asm: RefCell::new(BTreeMap::new()),
            out: RefCell::new(VecDeque::new()),
            health_mask: Cell::new(0),
            vpd: RefCell::new(vpd),
            buf: Cell::new(None),
            epbuf: RefCell::new(vec![0u8; EP_BUF_SIZE]),
            ses_ident: Cell::new(false),
            ses_fault: Cell::new(false),
            ses_gen: Cell::new(0),
            mi_last: RefCell::new(None),
            dropped: Cell::new(0),
            crc_errors: Cell::new(0),
        }
    }
    pub fn eid(&self) -> u8 {
        self.eid.get()
    }
    fn drop_one(&self) {
        self.dropped.set(self.dropped.get() + 1);
    }
}

impl Default for MctpState {
    fn default() -> Self {
        Self::new()
    }
}

fn packets(dest: u8, src: u8, tag: u8, to: bool, mtu: usize, msg: &[u8]) -> Vec<Vec<u8>> {
    let n = msg.len().div_ceil(mtu).max(1);
    (0..n)
        .map(|i| {
            let part = &msg[(i * mtu).min(msg.len())..((i + 1) * mtu).min(msg.len())];
            let f = (u8::from(i == 0) * 0x80) | (u8::from(i == n - 1) * 0x40) | ((i & 3) as u8) << 4 | u8::from(to) << 3 | (tag & 7);
            let mut p = vec![MCTP_HDR_VER, dest, src, f];
            p.extend_from_slice(part);
            p
        })
        .collect()
}

impl Ssd {
    // ---- endpoint side ---------------------------------------------------------------------------------------

    /// A packet arrives from the bus.
    pub async fn mctp_deliver(&self, pkt: &[u8]) {
        let m = &self.mctp;
        if !cfg!(feature = "mctp") {
            return; // no MCTP endpoint: packets are never answered
        }
        if pkt.len() < 5 || pkt[0] & 0x0F != MCTP_HDR_VER {
            return m.drop_one();
        }
        let (dest, src, f) = (pkt[1], pkt[2], pkt[3]);
        let (som, eom, seq, to, tag) = (f & 0x80 != 0, f & 0x40 != 0, (f >> 4) & 3, f & 8 != 0, f & 7);
        // for us: our EID or the null EID (set up before an EID was given), and only requests
        if !to || !(dest == m.eid.get() || dest == 0) || pkt.len() - 4 > m.mtu.get() {
            return m.drop_one();
        }
        let msg = {
            let mut a = m.asm.borrow_mut();
            let key = (src, tag);
            if som {
                a.insert(key, Asm { next_seq: seq, data: Vec::new() });
            }
            let Some(x) = a.get_mut(&key) else {
                return m.drop_one();
            };
            if x.next_seq != seq || x.data.len() + pkt.len() - 4 > MAX_MSG {
                a.remove(&key);
                return m.drop_one();
            }
            x.next_seq = (seq + 1) & 3;
            x.data.extend_from_slice(&pkt[4..]);
            if !eom {
                return;
            }
            let Some(done) = a.remove(&key) else { return };
            done.data
        };
        let reply = match msg[0] & 0x7F {
            MSG_CONTROL => self.mctp_control(&msg),
            MSG_NVME_MI => self.mi_message(&msg).await,
            _ => None,
        };
        match reply {
            None => m.drop_one(),
            Some(r) => {
                let ps = packets(src, m.eid.get(), tag, false, m.mtu.get(), &r);
                let mut o = m.out.borrow_mut();
                for p in ps {
                    o.push_back(p);
                }
            }
        }
    }

    /// The next packet the endpoint wants to send, if any.
    pub fn mctp_poll(&self) -> Option<Vec<u8>> {
        self.mctp.out.borrow_mut().pop_front()
    }

    fn mctp_control(&self, msg: &[u8]) -> Option<Vec<u8>> {
        let m = &self.mctp;
        if msg.len() < 3 || msg[1] & 0x80 == 0 {
            return None; // not a request
        }
        let (inst, cmd) = (msg[1] & 0x1F, msg[2]);
        let d = &msg[3..];
        let rsp = |cc: u8, data: &[u8]| {
            let mut r = vec![MSG_CONTROL, inst, cmd, cc];
            r.extend_from_slice(data);
            Some(r)
        };
        match cmd {
            CTL_SET_EID => {
                if d.len() != 2 {
                    return rsp(CC_INVALID_LENGTH, &[]);
                }
                let (op, eid) = (d[0] & 3, d[1]);
                if op > 1 || eid < EID_MIN || eid == 0xFF {
                    return rsp(CC_INVALID_DATA, &[]);
                }
                // a set does not take over an EID that is already assigned (a force does)
                let accepted = op == 1 || m.eid.get() == 0 || m.eid.get() == eid;
                if accepted {
                    m.eid.set(eid);
                }
                rsp(CC_SUCCESS, &[u8::from(!accepted) << 4, m.eid.get(), 0])
            }
            CTL_GET_EID => rsp(CC_SUCCESS, &[m.eid.get(), 0, 0]),
            CTL_GET_UUID => rsp(CC_SUCCESS, &ENDPOINT_UUID),
            CTL_GET_VERSION => {
                let v = *d.first()?;
                match v {
                    0xFF | 0x00 => rsp(CC_SUCCESS, &[1, 0xF1, 0xF3, 0xF1, 0x00]), // control protocol 1.3.1
                    MSG_NVME_MI => rsp(CC_SUCCESS, &[1, 0xF1, 0xF2, 0xFF, 0x00]), // NVMe-MI 1.2
                    _ => rsp(CC_MSG_TYPE_UNSUPPORTED, &[0]),
                }
            }
            CTL_GET_MSG_TYPES => rsp(CC_SUCCESS, &[1, MSG_NVME_MI]),
            _ => rsp(CC_UNSUPPORTED_CMD, &[]),
        }
    }

    fn mi_buf(&self) -> u64 {
        match self.mctp.buf.get() {
            Some(a) => a,
            None => {
                let a = self.host_alloc(ADMIN_BUF_SIZE);
                self.mctp.buf.set(Some(a));
                a
            }
        }
    }

    /// One NVMe-MI message (with its IC / CRC) -> the response message.
    async fn mi_message(&self, msg: &[u8]) -> Option<Vec<u8>> {
        let m = &self.mctp;
        if msg[0] & 0x80 == 0 || msg.len() < 8 {
            return None; // the integrity check is mandatory
        }
        let body = &msg[..msg.len() - 4];
        if crc32c(body).to_le_bytes() != msg[msg.len() - 4..] {
            m.crc_errors.set(m.crc_errors.get() + 1);
            return None;
        }
        let (ror, nmimt) = (msg[1] >> 7, (msg[1] >> 3) & 0xF);
        if ror != 0 {
            return None;
        }
        let (status, resp3, data) = match nmimt {
            NMIMT_MI_COMMAND => self.mi_command(&body[4..]),
            NMIMT_ADMIN => self.mi_admin(&body[4..]).await,
            _ => return None,
        };
        let mut r = vec![MSG_NVME_MI | 0x80, 0x80 | nmimt << 3 | (msg[1] & 1), 0, 0, status];
        r.extend_from_slice(&resp3);
        r.extend_from_slice(&data);
        let c = crc32c(&r);
        r.extend_from_slice(&c.to_le_bytes());
        Some(r)
    }

    /// MI command: `b` starts at the opcode byte.  Returns (status, 3 response bytes, data).
    fn mi_command(&self, b: &[u8]) -> (u8, [u8; 3], Vec<u8>) {
        if b.len() < 12 {
            return (MIS_INVALID_COMMAND_SIZE, [0; 3], Vec::new());
        }
        let (op, dw0, dw1) = (b[0], get_u32(b, 4), get_u32(b, 8));
        self.mi_command_parts(op, dw0, dw1, &b[12..])
    }

    /// [`mi_command`](Self::mi_command) with the request header already split from the data (no request buffer to assemble).
    fn mi_command_parts(&self, op: u8, dw0: u32, dw1: u32, extra: &[u8]) -> (u8, [u8; 3], Vec<u8>) {
        let m = &self.mctp;
        let err = |s: u8| (s, [0; 3], Vec::new());
        if self.lockdown_mi_blocked(op) {
            return err(crate::lockdown::MIS_PROHIBITED);
        }
        let len3 = |n: usize| [n as u8, (n >> 8) as u8, 0];
        let exact = |n: usize| extra.len() == n;
        match op {
            MI_READ_DATA_STRUCTURE => {
                if !exact(0) {
                    return err(MIS_INVALID_COMMAND_SIZE);
                }
                let id = self.identify_ctrl_fields();
                let d = match (dw0 >> 24) as u8 {
                    DS_SUBSYSTEM_INFO => {
                        let mut d = vec![0u8; 32];
                        d[0] = 0; // NUMP: one port
                        d[1] = 1; // MJR
                        d[2] = 2; // MNR
                        d[3] = 0; // NNSC
                        d
                    }
                    DS_PORT_INFO => {
                        let mut d = vec![0u8; 8];
                        d[0] = 1; // PCIe port
                        d[2..4].copy_from_slice(&(m.mtu.get() as u16).to_le_bytes());
                        d[4..8].copy_from_slice(&(ADMIN_BUF_SIZE as u32).to_le_bytes());
                        d
                    }
                    DS_CONTROLLER_LIST => vec![1, 0, 0, 0],
                    DS_CONTROLLER_INFO => {
                        if dw0 & 0xFFFF != 0 {
                            return err(MIS_INVALID_PARAMETER);
                        }
                        let mut d = vec![0u8; 32];
                        d[8..10].copy_from_slice(&id.0.to_le_bytes()); // PCI vendor ID
                        d[10..12].copy_from_slice(&id.1.to_le_bytes()); // subsystem vendor ID
                        d
                    }
                    DS_COMMAND_LIST => {
                        let mut d = vec![0u8];
                        for o in [MI_READ_DATA_STRUCTURE, MI_SUBSYSTEM_HEALTH, MI_CONTROLLER_HEALTH, MI_CONFIG_SET, MI_CONFIG_GET, MI_VPD_READ, MI_VPD_WRITE, MI_RESET, MI_SES_RECEIVE, MI_SES_SEND, MI_ENDPOINT_BUF_READ, MI_ENDPOINT_BUF_WRITE, MI_SHUTDOWN] {
                            d.extend_from_slice(&[NMIMT_MI_COMMAND, o]);
                        }
                        for o in MI_ADMIN_OPCODES {
                            d.extend_from_slice(&[NMIMT_ADMIN, o]);
                        }
                        d[0] = (d.len() / 2) as u8;
                        d
                    }
                    _ => return err(MIS_INVALID_PARAMETER),
                };
                (MIS_SUCCESS, len3(d.len()), d)
            }
            MI_SUBSYSTEM_HEALTH => {
                if !exact(0) {
                    return err(MIS_INVALID_COMMAND_SIZE);
                }
                let s = self.smart_info();
                let csts = self.reg_read32(REG_CSTS);
                let t = i32::from(s.temperature_k) - 273;
                let ctemp = if t >= 0 { t.min(126) as u8 } else { (256 + t.max(-60)) as u8 };
                let ccs = (csts & 0x1F) as u16; // RDY, CFS, SHST, NSSRO
                let mut d = vec![0u8; 8];
                d[0] = 1 << 2 | 1 << 3 | (u8::from(self.reg_read32(REG_CSTS) & 2 == 0) * (1 << 4)); // DF, RNR, P0LA
                d[1] = s.critical_warning;
                d[2] = ctemp;
                d[3] = s.percentage_used;
                d[4..6].copy_from_slice(&ccs.to_le_bytes());
                (MIS_SUCCESS, [0; 3], d)
            }
            MI_CONTROLLER_HEALTH => {
                if !exact(0) {
                    return err(MIS_INVALID_COMMAND_SIZE);
                }
                let s = self.smart_info();
                let mut d = vec![0u8; 16];
                d[2..4].copy_from_slice(&(self.reg_read32(REG_CSTS) as u16).to_le_bytes());
                d[4..6].copy_from_slice(&s.temperature_k.to_le_bytes());
                d[6] = s.percentage_used;
                d[7] = s.available_spare;
                d[8] = s.critical_warning;
                (MIS_SUCCESS, len3(16), d)
            }
            MI_CONFIG_GET | MI_CONFIG_SET => {
                if !exact(0) {
                    return err(MIS_INVALID_COMMAND_SIZE);
                }
                let id = (dw0 & 0xFF) as u8;
                let set = op == MI_CONFIG_SET;
                match id {
                    CFG_MCTP_TU_SIZE => {
                        if set {
                            let v = (dw1 & 0xFFFF) as usize;
                            if !(BASELINE_MTU..=1024).contains(&v) {
                                return err(MIS_INVALID_PARAMETER);
                            }
                            m.mtu.set(v);
                        }
                        (MIS_SUCCESS, [m.mtu.get() as u8, (m.mtu.get() >> 8) as u8, 0], Vec::new())
                    }
                    CFG_HEALTH_STATUS_CHANGE => {
                        if set {
                            m.health_mask.set(dw1 & 0x00FF_FFFF);
                        }
                        let v = m.health_mask.get();
                        (MIS_SUCCESS, [v as u8, (v >> 8) as u8, (v >> 16) as u8], Vec::new())
                    }
                    _ => err(MIS_INVALID_PARAMETER),
                }
            }
            MI_VPD_READ | MI_VPD_WRITE => {
                let (off, n) = ((dw0 & 0xFFFF) as usize, (dw1 & 0xFFFF) as usize);
                let write = op == MI_VPD_WRITE;
                if !exact(if write { n } else { 0 }) {
                    return err(if write { MIS_INVALID_INPUT_SIZE } else { MIS_INVALID_COMMAND_SIZE });
                }
                if off + n > VPD_SIZE {
                    return err(MIS_INVALID_PARAMETER);
                }
                if write {
                    m.vpd.borrow_mut()[off..off + n].copy_from_slice(extra);
                    (MIS_SUCCESS, [0; 3], Vec::new())
                } else {
                    (MIS_SUCCESS, len3(n), m.vpd.borrow()[off..off + n].to_vec())
                }
            }
            MI_RESET => {
                if !exact(0) {
                    return err(MIS_INVALID_COMMAND_SIZE);
                }
                if dw0 & 0xFF != 0 {
                    return err(MIS_INVALID_PARAMETER); // only the NVM subsystem reset
                }
                self.reg_write32(REG_NSSR, NSSR_MAGIC);
                (MIS_SUCCESS, [0; 3], Vec::new())
            }
            MI_SES_RECEIVE => {
                if !exact(0) {
                    return err(MIS_INVALID_COMMAND_SIZE);
                }
                let page = (dw0 & 0xFF) as u8;
                let alloc = (dw1 & 0xFFFF) as usize;
                let mut d = match page {
                    // header: page code, reserved, length (big endian); then the supported page codes
                    SES_PAGE_SUPPORTED => vec![SES_PAGE_SUPPORTED, 0, 0, 3, SES_PAGE_SUPPORTED, SES_PAGE_CONFIG, SES_PAGE_STATUS],
                    SES_PAGE_CONFIG => {
                        // header (page, subenclosures, length, generation), enclosure descriptor, one type descriptor header
                        let mut d = vec![SES_PAGE_CONFIG, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0];
                        d.extend_from_slice(&[SES_ELEM_ARRAY_SLOT, 1, 0, 0]);
                        d
                    }
                    SES_PAGE_STATUS => {
                        let mut d = vec![SES_PAGE_STATUS, 0, 0, 0, 0, 0, 0, 0];
                        d.extend_from_slice(&[1, 0, 0, 0]); // overall element: OK
                        let (i, f) = (m.ses_ident.get(), m.ses_fault.get());
                        d.extend_from_slice(&[1, 0, u8::from(i) << 1, u8::from(f) << 5]); // the slot: OK, ident / fault requested
                        d
                    }
                    _ => return err(MIS_INVALID_PARAMETER),
                };
                if page != SES_PAGE_SUPPORTED {
                    let body = d.len() - 4;
                    d[2..4].copy_from_slice(&(body as u16).to_be_bytes());
                    d[4..8].copy_from_slice(&m.ses_gen.get().to_be_bytes());
                }
                d.truncate(alloc);
                (MIS_SUCCESS, len3(d.len()), d)
            }
            MI_SES_SEND => {
                if (dw0 & 0xFF) as u8 != SES_PAGE_STATUS {
                    return err(MIS_INVALID_PARAMETER); // only the Enclosure Control page
                }
                if extra.len() != 16 {
                    return err(MIS_INVALID_INPUT_SIZE);
                }
                // overall control (4) then the slot's element control (4): SELECT in bit 7 of its first byte
                let e = &extra[12..16];
                if e[0] & 0x80 != 0 {
                    m.ses_ident.set(e[2] & 2 != 0);
                    m.ses_fault.set(e[3] & 0x20 != 0);
                    m.ses_gen.set(m.ses_gen.get().wrapping_add(1));
                }
                (MIS_SUCCESS, [0; 3], Vec::new())
            }
            MI_ENDPOINT_BUF_READ | MI_ENDPOINT_BUF_WRITE => {
                let (off, n) = ((dw0 & 0xFFFF) as usize, (dw1 & 0xFFFF) as usize);
                let write = op == MI_ENDPOINT_BUF_WRITE;
                if !exact(if write { n } else { 0 }) {
                    return err(if write { MIS_INVALID_INPUT_SIZE } else { MIS_INVALID_COMMAND_SIZE });
                }
                if off + n > EP_BUF_SIZE {
                    return err(MIS_INVALID_PARAMETER);
                }
                if write {
                    m.epbuf.borrow_mut()[off..off + n].copy_from_slice(extra);
                    (MIS_SUCCESS, [0; 3], Vec::new())
                } else {
                    (MIS_SUCCESS, len3(n), m.epbuf.borrow()[off..off + n].to_vec())
                }
            }
            MI_SHUTDOWN => {
                if !exact(0) {
                    return err(MIS_INVALID_COMMAND_SIZE);
                }
                let shn = match dw0 & 0xFF {
                    0 => CC_SHN_NORMAL,
                    1 => CC_SHN_ABRUPT,
                    _ => return err(MIS_INVALID_PARAMETER),
                };
                self.reg_write32(REG_CC, self.reg_read32(REG_CC) & !(3 << 14) | shn);
                (MIS_SUCCESS, [0; 3], Vec::new())
            }
            _ => err(MIS_INVALID_OPCODE),
        }
    }

    /// NVMe-MI Send (admin 1Dh): run the NVMe-MI command whose opcode is `CDW12` bits 7:0 (the NMIMT in bits 15:8 must be 1)
    /// with request dwords `CDW10` / `CDW11` and `CDW13` bytes of data from the buffer; the response waits for NVMe-MI Receive.
    pub(crate) async fn admin_mi_send(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let (op, nmimt, n) = ((cmd.cdw12 & 0xFF) as u8, (cmd.cdw12 >> 8 & 0xFF) as u8, cmd.cdw13 as usize);
        if nmimt != NMIMT_MI_COMMAND || n > ADMIN_BUF_SIZE {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        // the request data is used straight from the pool page; only the response (kept until Receive) is a Vec
        let r = match self.admin_data_in_with(cmd.prp1, cmd.prp2, n, |data| self.mi_command_parts(op, cmd.cdw10, cmd.cdw11, data)).await {
            Ok(r) => r,
            Err(s) => return (s, 0),
        };
        *self.mctp.mi_last.borrow_mut() = Some(r);
        (NvmeStatus::SUCCESS, 0)
    }

    /// NVMe-MI Receive (admin 1Eh): the response of the last NVMe-MI Send.  Completion dword 0 = MI status | length << 8;
    /// the data (up to `CDW13` bytes) goes to the buffer.  Command Sequence Error when nothing is waiting.
    pub(crate) async fn admin_mi_receive(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let Some((st, l3, data)) = self.mctp.mi_last.borrow_mut().take() else {
            return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0);
        };
        let cap = (cmd.cdw13 as usize).min(ADMIN_BUF_SIZE);
        let n = data.len().min(cap);
        if n > 0 {
            if let Err(s) = self.admin_data_out(cmd.prp1, cmd.prp2, &data[..n]).await {
                return (s, 0);
            }
        }
        let len = u32::from(l3[0]) | u32::from(l3[1]) << 8;
        (NvmeStatus::SUCCESS, u32::from(st) | len << 8)
    }

    /// Whether the enclosure control page last asked for the slot's identify (locate) and fault indications.
    pub fn ses_indications(&self) -> (bool, bool) {
        (self.mctp.ses_ident.get(), self.mctp.ses_fault.get())
    }

    /// (PCI vendor ID, subsystem vendor ID) as Identify Controller reports them.
    fn identify_ctrl_fields(&self) -> (u16, u16) {
        (PCI_VID, PCI_SSVID)
    }

    /// Admin command encapsulated in NVMe-MI: `b` starts at the opcode byte.
    async fn mi_admin(&self, b: &[u8]) -> (u8, [u8; 3], Vec<u8>) {
        let err = |s: u8| (s, [0u8; 3], Vec::new());
        if b.len() < 64 {
            return err(MIS_INVALID_COMMAND_SIZE);
        }
        let op = b[0];
        let ctlid = u16::from_le_bytes([b[2], b[3]]);
        let w = |o: usize| get_u32(b, o);
        let (dofst, dlen) = (w(24) as usize, w(28) as usize);
        let _ = dofst;
        let data = &b[64..];
        if !MI_ADMIN_OPCODES.contains(&op) && !(0xC0..=0xFF).contains(&op) {
            return err(MIS_INVALID_OPCODE);
        }
        if ctlid != 0 || dlen > ADMIN_BUF_SIZE || data.len() > ADMIN_BUF_SIZE {
            return err(MIS_INVALID_PARAMETER);
        }
        let buf = self.mi_buf();
        self.host_fill(buf, ADMIN_BUF_SIZE, 0);
        if !data.is_empty() {
            self.host_copy_in(buf, data);
        }
        let cmd = AdminCmd { opcode: op, nsid: w(4), prp1: buf, cdw10: w(40), cdw11: w(44), cdw12: w(48), cdw13: w(52), cdw14: w(56), cdw15: w(60), ..Default::default() };
        let cqe = loop {
            match self.admin_submit_inner(cmd, false) {
                Ok(t) => break self.admin_wait(t).await,
                Err(_) => sleep_ns(1000).await,
            }
        };
        let mut d = vec![0u8; 12];
        d[0..4].copy_from_slice(&cqe.dw0.to_le_bytes());
        d[8..12].copy_from_slice(&(u32::from(cqe.status.field()) << 16 | u32::from(cqe.cid)).to_le_bytes());
        if data.is_empty() && cqe.status.is_success() {
            d.extend_from_slice(&self.host_copy_out(buf, dlen));
        }
        (MIS_SUCCESS, [0; 3], d)
    }

    // ---- bus owner side (what a BMC does; used by the tests) --------------------------------------------------

    #[cfg(feature = "host")]
    /// Send `msg` as a request from `src` to `dest` in packets of `mtu` payload bytes, then collect the response message.
    pub async fn mctp_request(&self, dest: u8, src: u8, tag: u8, mtu: usize, msg: &[u8]) -> Option<Vec<u8>> {
        for p in packets(dest, src, tag, true, mtu, msg) {
            self.mctp_deliver(&p).await;
        }
        let mut asm: Option<(u8, Vec<u8>)> = None;
        while let Some(p) = self.mctp_poll() {
            if p[2] != dest && !(dest == 0) || p[1] != src || p[3] & 8 != 0 || p[3] & 7 != tag & 7 {
                continue;
            }
            let (som, eom, seq) = (p[3] & 0x80 != 0, p[3] & 0x40 != 0, (p[3] >> 4) & 3);
            if som {
                asm = Some((seq, Vec::new()));
            }
            let (next, data) = asm.as_mut()?;
            if *next != seq {
                return None;
            }
            *next = (seq + 1) & 3;
            data.extend_from_slice(&p[4..]);
            if eom {
                return asm.map(|a| a.1);
            }
        }
        None
    }

    #[cfg(feature = "host")]
    /// An MCTP control request; returns the response after the type byte (instance, command, completion code, data).
    pub async fn mctp_control_request(&self, dest: u8, src: u8, cmd: u8, data: &[u8]) -> Option<Vec<u8>> {
        let mut m = vec![MSG_CONTROL, 0x80 | 1, cmd];
        m.extend_from_slice(data);
        self.mctp_request(dest, src, 1, BASELINE_MTU, &m).await.map(|r| r[1..].to_vec())
    }

    #[cfg(feature = "host")]
    /// Frame an NVMe-MI message: header, body (from the opcode byte), CRC.
    #[must_use]
    pub fn mi_frame(nmimt: u8, body: &[u8]) -> Vec<u8> {
        let mut m = vec![MSG_NVME_MI | 0x80, nmimt << 3, 0, 0];
        m.extend_from_slice(body);
        let c = crc32c(&m);
        m.extend_from_slice(&c.to_le_bytes());
        m
    }

    #[cfg(feature = "host")]
    /// Send a ready-made MI message and parse the response: (status, 3 response bytes, data).
    pub async fn mi_exchange(&self, dest: u8, src: u8, mtu: usize, msg: &[u8]) -> Option<(u8, [u8; 3], Vec<u8>)> {
        let r = self.mctp_request(dest, src, 2, mtu, msg).await?;
        if r.len() < 12 || r[0] != MSG_NVME_MI | 0x80 || crc32c(&r[..r.len() - 4]).to_le_bytes() != r[r.len() - 4..] {
            return None;
        }
        Some((r[4], [r[5], r[6], r[7]], r[8..r.len() - 4].to_vec()))
    }

    #[cfg(feature = "host")]
    /// NVMe-MI command with `dw0`, `dw1` and optional input data.
    pub async fn mi_cmd(&self, dest: u8, src: u8, op: u8, dw0: u32, dw1: u32, data: &[u8]) -> Option<(u8, [u8; 3], Vec<u8>)> {
        let mut b = vec![op, 0, 0, 0];
        b.extend_from_slice(&dw0.to_le_bytes());
        b.extend_from_slice(&dw1.to_le_bytes());
        b.extend_from_slice(data);
        self.mi_exchange(dest, src, BASELINE_MTU, &Self::mi_frame(NMIMT_MI_COMMAND, &b)).await
    }

    #[cfg(feature = "host")]
    /// An Admin command through NVMe-MI.  Returns (MI status, CQE DW0, CQE DW3, data).
    pub async fn mi_admin_cmd(&self, dest: u8, src: u8, cmd: &AdminCmd, dlen: usize, data: &[u8]) -> Option<(u8, u32, u32, Vec<u8>)> {
        let mut b = vec![0u8; 64];
        b[0] = cmd.opcode;
        b[4..8].copy_from_slice(&cmd.nsid.to_le_bytes());
        b[28..32].copy_from_slice(&(dlen as u32).to_le_bytes());
        for (i, v) in [cmd.cdw10, cmd.cdw11, cmd.cdw12, cmd.cdw13, cmd.cdw14, cmd.cdw15].iter().enumerate() {
            b[40 + 4 * i..44 + 4 * i].copy_from_slice(&v.to_le_bytes());
        }
        b.extend_from_slice(data);
        let (st, _, d) = self.mi_exchange(dest, src, BASELINE_MTU, &Self::mi_frame(NMIMT_ADMIN, &b)).await?;
        if st != MIS_SUCCESS || d.len() < 12 {
            return Some((st, 0, 0, Vec::new()));
        }
        Some((st, get_u32(&d, 0), get_u32(&d, 8), d[12..].to_vec()))
    }
}

#[cfg(feature = "host")]
/// Text form of an NVMe-MI status for diagnostics.
#[must_use]
pub fn mi_status_name(s: u8) -> String {
    match s {
        MIS_SUCCESS => "success".into(),
        MIS_INTERNAL_ERROR => "internal error".into(),
        MIS_INVALID_OPCODE => "invalid opcode".into(),
        MIS_INVALID_PARAMETER => "invalid parameter".into(),
        MIS_INVALID_COMMAND_SIZE => "invalid command size".into(),
        MIS_INVALID_INPUT_SIZE => "invalid input size".into(),
        x => alloc::format!("status {x:#x}"),
    }
}
