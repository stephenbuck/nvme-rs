//! Persistent Event Log (feature `pel`): log page 0Dh, a log of significant controller events that survives resets and
//! power cycles, read in a header-plus-events layout with an explicit *reporting context*.
//!
//! **Reading** (Get Log Page LID 0Dh, LSP = CDW10 bits 14:8, offset and length as for any log page, more than 4 KiB allowed):
//!
//! | LSP | action |
//! |-----|--------|
//! | 0 | Read Log Data: needs an established context (else Invalid Field); returns the frozen log |
//! | 1 | Establish Context and Read Log Data: freezes the log (header counts, length and the events it holds); Command Sequence Error if a context exists |
//! | 2 | Release Context: no data is returned; the events that arrived meanwhile become part of the log |
//!
//! While a context exists the log the host reads does not change, new events are appended after it (and, when the
//! 64 KiB event store is full, lost and counted in [`Ssd::pel_lost`]).  Without a context a full store drops its oldest
//! events and bumps the generation number.  A power cycle releases the context.
//!
//! **Header** (512 bytes): 00 LID (0Dh), 04 TNEV u32, 08 TLL u64 (header + events), 16 log revision (1), 18 header length u16 (512),
//! 20 timestamp u64 (ms), 28 power-on hours (16 bytes), 44 power cycle count u64, 52 VID, 54 SSVID, 56 SN (20), 76 MN (40),
//! 116 SUBNQN (256), 372 GENNUM u16, 374 RCE u32 (1 = context exists), 480 supported events bitmap (32 bytes, bit n = event type n).
//!
//! **Event** (24-byte header + data): 0 type, 1 revision (1), 2 header length (24), 4 controller id (0), 6 timestamp u64 (ms),
//! 20 vendor info length u16 (0), 22 event length u16, then the data:
//!
//! | Type | Event | Data (this crate's layout) |
//! |------|-------|----------------------------|
//! | 01h | SMART / Health snapshot | the 512-byte SMART log, taken at power-on |
//! | 02h | Firmware commit | old revision (8), new revision (8), commit action (1), slot (1), status (2, 0) |
//! | 03h | Timestamp change | previous timestamp u64, new timestamp u64 (ms) |
//! | 04h | Power-on or reset | firmware revision (8), 0 = power-on / 1 = controller reset (1), 7 reserved |
//! | 06h | Change namespace | NSID (4), action (1: 0 create, 1 delete, 2 attach, 3 detach), 3 reserved |
//! | 07h / 08h | Format NVM start / completion | NSID (4), CDW10 (4) / NSID (4), status (2), 2 reserved |
//! | 09h / 0Ah | Sanitize start / completion | CDW10 (4), CDW11 (4) / status (2: 1 = completed), 6 reserved |
//! | 0Bh | Set Feature | FID (1), 3 reserved, CDW11 (4) |
//! | 0Dh | Thermal excursion | 1 = over temperature / 0 = back in range (1), reserved (1), composite temperature in kelvin (2) |
//!
//! Only successful commands leave events.  A Sanitize completion is written lazily (when the log is next read or another event
//! arrives) but stamped with the time the sanitize ended.  Events of the Set Feature kind also cover saved-feature replays only
//! when they come through Set Features, not at reset.  Not generated: NVM subsystem hardware error (05h), telemetry log
//! created (0Ch), vendor specific (DEh).  The log is not stored in NOR flash: it survives `Ssd::power_cycle` but not a loss
//! of the whole controller state.
//!
//! All layouts, event numbers and status rules are from memory of the NVMe specification and are unverified.

use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::time::now_ns;
use crate::config::*;
use crate::dma_drv::DMA_CH_D2H;
use crate::nvme::*;
use crate::system::Ssd;

pub const LID_PEL: u8 = 0x0D;
pub const PEL_HEADER_LEN: usize = 512;
pub const PEL_EVENT_HEADER_LEN: usize = 24;
pub const PEL_MAX_BYTES: usize = 64 * 1024;

pub const LSP_READ: u8 = 0;
pub const LSP_ESTABLISH: u8 = 1;
pub const LSP_RELEASE: u8 = 2;

pub const ET_SMART: u8 = 0x01;
pub const ET_FW_COMMIT: u8 = 0x02;
pub const ET_TIMESTAMP: u8 = 0x03;
pub const ET_POWER_ON: u8 = 0x04;
pub const ET_NS_CHANGE: u8 = 0x06;
pub const ET_FORMAT_START: u8 = 0x07;
pub const ET_FORMAT_DONE: u8 = 0x08;
pub const ET_SANITIZE_START: u8 = 0x09;
pub const ET_SANITIZE_DONE: u8 = 0x0A;
pub const ET_SET_FEATURE: u8 = 0x0B;

/// Is a successful Set Features of `fid` recorded?  Base 2.3 Figure 249 for an I/O controller: Timestamp (0Eh) is prohibited, Power
/// Management (02h) and Asynchronous Event Configuration (0Bh) are not recommended; the rest may be, and Key Value Configuration (20h)
/// shall be (KV Command Set, Feature Support).  Logging a Set Features that changes nothing is allowed, so no comparison is made.
#[must_use]
pub fn set_feature_logged(fid: u8) -> bool {
    !matches!(fid, 0x02 | 0x0B | 0x0E)
}

/// The Set Feature event data (Base 2.3 Figure 250): the Set Feature Event Layout dword (Dword Count 6: Command Dwords 10 to 15;
/// Logged Command Completion Dword 0 set; no memory buffer), the six command dwords, then completion Dword 0.
#[must_use]
pub fn set_feature_event(cmd: &AdminCmd, dw0: u32) -> [u8; 32] {
    const DWC: u32 = 6;
    const LCCDW0: u32 = 1 << 3;
    let mut d = [0u8; 32];
    let words = [DWC | LCCDW0, cmd.cdw10, cmd.cdw11, cmd.cdw12, cmd.cdw13, cmd.cdw14, cmd.cdw15, dw0];
    for (i, w) in words.iter().enumerate() {
        d[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    d
}
pub const ET_THERMAL: u8 = 0x0D;
const SUPPORTED_TYPES: [u8; 11] = [ET_SMART, ET_FW_COMMIT, ET_TIMESTAMP, ET_POWER_ON, ET_NS_CHANGE, ET_FORMAT_START, ET_FORMAT_DONE, ET_SANITIZE_START, ET_SANITIZE_DONE, ET_SET_FEATURE, ET_THERMAL];

struct Inner {
    ev: Vec<u8>,
    count: u32,
    ctx: bool,
    frozen_len: usize,
    frozen_count: u32,
    gen: u16,
    lost: u32,
    /// A sanitize in flight: (end ns, CDW10).
    pending_san: Option<(u64, u32)>,
}

pub struct PelState {
    i: RefCell<Inner>,
    /// Timestamp (ms) at the start of the admin command being processed, and the timestamp feature before it.
    t0: Cell<u64>,
    prev_ts: Cell<u64>,
    old_fw: Cell<[u8; 8]>,
}

impl core::fmt::Debug for PelState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PelState").finish_non_exhaustive()
    }
}

#[derive(Debug)]
pub struct PelPersist {
    ev: Vec<u8>,
    count: u32,
    gen: u16,
    lost: u32,
}

impl Inner {
    /// An empty store whose event buffer is reserved at its full size, so logging an event never allocates.
    fn new() -> Self {
        Inner { ev: Vec::with_capacity(PEL_MAX_BYTES), count: 0, ctx: false, frozen_len: 0, frozen_count: 0, gen: 0, lost: 0, pending_san: None }
    }
}

impl Default for PelState {
    fn default() -> Self {
        PelState { i: RefCell::new(Inner::new()), t0: Cell::new(0), prev_ts: Cell::new(0), old_fw: Cell::new([0; 8]) }
    }
}

impl PelState {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }
    pub(crate) fn persist(&self) -> PelPersist {
        let i = self.i.borrow();
        PelPersist { ev: i.ev.clone(), count: i.count, gen: i.gen, lost: i.lost }
    }
    pub(crate) fn restore(&self, p: PelPersist) {
        let mut n = Inner::new();
        n.ev.extend_from_slice(&p.ev); // fits the reserved capacity: the store never holds more than PEL_MAX_BYTES
        n.count = p.count;
        n.gen = p.gen;
        n.lost = p.lost;
        *self.i.borrow_mut() = n;
    }
}

/// One parsed event.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PelEvent {
    pub etype: u8,
    pub ts_ms: u64,
    pub data: Vec<u8>,
}

/// A parsed log.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PelLog {
    pub tnev: u32,
    pub tll: u64,
    pub gen: u16,
    pub rce: u32,
    pub ts_ms: u64,
    pub power_cycles: u64,
    pub supported: Vec<u8>,
    pub events: Vec<PelEvent>,
}

/// Parse a complete Persistent Event Log (header and events); `None` if it is malformed.
#[must_use]
pub fn parse_pel(b: &[u8]) -> Option<PelLog> {
    if b.len() < PEL_HEADER_LEN || b[0] != LID_PEL {
        return None;
    }
    let u32at = |o: usize| get_u32(b, o);
    let u64at = |o: usize| get_u64(b, o);
    let mut l = PelLog { tnev: u32at(4), tll: u64at(8), gen: u16::from_le_bytes([b[372], b[373]]), rce: u32at(374), ts_ms: u64at(20), power_cycles: u64at(44), ..Default::default() };
    l.supported = (0..=255u16).filter(|&n| b[480 + n as usize / 8] >> (n % 8) & 1 != 0).map(|n| n as u8).collect();
    let mut o = PEL_HEADER_LEN;
    while o < b.len() {
        if o + PEL_EVENT_HEADER_LEN > b.len() {
            return None;
        }
        let vsil = u16::from_le_bytes([b[o + 20], b[o + 21]]) as usize;
        let el = u16::from_le_bytes([b[o + 22], b[o + 23]]) as usize;
        let end = o + PEL_EVENT_HEADER_LEN + vsil + el;
        if end > b.len() {
            return None;
        }
        l.events.push(PelEvent { etype: b[o], ts_ms: get_u64(b, o + 6), data: b[o + PEL_EVENT_HEADER_LEN + vsil..end].to_vec() });
        o = end;
    }
    (l.events.len() as u32 == l.tnev && l.tll as usize == b.len()).then_some(l)
}

impl Inner {
    fn entry_len(&self, at: usize) -> usize {
        PEL_EVENT_HEADER_LEN + u16::from_le_bytes([self.ev[at + 20], self.ev[at + 21]]) as usize + u16::from_le_bytes([self.ev[at + 22], self.ev[at + 23]]) as usize
    }
}

impl Ssd {
    /// Record an event now.
    pub(crate) fn pel_event(&self, etype: u8, data: &[u8]) {
        self.pel_flush();
        self.pel_push(self.timestamp_now(), etype, data);
    }

    fn pel_push(&self, ts: u64, etype: u8, data: &[u8]) {
        let n = PEL_EVENT_HEADER_LEN + data.len();
        let mut i = self.nvme.pel.i.borrow_mut();
        if n > PEL_MAX_BYTES {
            return;
        }
        while i.ev.len() + n > PEL_MAX_BYTES {
            if i.ctx {
                i.lost += 1; // the reported log must not shift under the host
                return;
            }
            let first = i.entry_len(0);
            i.ev.drain(..first);
            i.count -= 1;
            i.gen = i.gen.wrapping_add(1);
        }
        let mut h = [0u8; PEL_EVENT_HEADER_LEN];
        h[0] = etype;
        h[1] = 1; // event revision
        h[2] = PEL_EVENT_HEADER_LEN as u8;
        h[6..14].copy_from_slice(&ts.to_le_bytes());
        h[22..24].copy_from_slice(&(data.len() as u16).to_le_bytes());
        i.ev.extend_from_slice(&h);
        i.ev.extend_from_slice(data);
        i.count += 1;
    }

    /// Write the completion event of a sanitize that has ended.
    fn pel_flush(&self) {
        let p = self.nvme.pel.i.borrow().pending_san;
        if let Some((end, _)) = p {
            if now_ns() >= end {
                self.nvme.pel.i.borrow_mut().pending_san = None;
                let mut d = [0u8; 8];
                d[0] = 1;
                let ts = self.timestamp_at(end);
                self.pel_push(ts, ET_SANITIZE_DONE, &d);
            }
        }
    }

    /// Power-on (or reset) event, and at power-on the SMART snapshot.
    pub(crate) fn pel_power_on(&self, reset: bool) {
        let mut d = [0u8; 16];
        let fw = self.nvme.fwu.active_rev();
        d[..fw.len().min(8)].copy_from_slice(&fw[..fw.len().min(8)]);
        d[8] = u8::from(reset);
        self.pel_event(ET_POWER_ON, &d);
        if !reset {
            let info = self.smart_info();
            let mut s = [0u8; SMART_LOG_LEN];
            write_smart_log(&info, &mut s);
            self.pel_event(ET_SMART, &s);
        }
    }

    /// Temperature warning came or went.
    pub(crate) fn pel_thermal(&self, over: bool, kelvin: u16) {
        let mut d = [0u8; 4];
        d[0] = u8::from(over);
        d[2..4].copy_from_slice(&kelvin.to_le_bytes());
        self.pel_event(ET_THERMAL, &d);
    }

    /// Before an admin command runs: remember what the events about it need to know.
    pub(crate) fn pel_admin_before(&self, cmd: &AdminCmd) {
        let p = &self.nvme.pel;
        p.t0.set(self.timestamp_now());
        match cmd.opcode {
            OP_SET_FEATURES => p.prev_ts.set(self.timestamp_now()),
            OP_FW_COMMIT => {
                let fw = self.nvme.fwu.active_rev();
                let mut a = [0u8; 8];
                a[..fw.len().min(8)].copy_from_slice(&fw[..fw.len().min(8)]);
                p.old_fw.set(a);
            }
            _ => {}
        }
    }

    /// After a successful admin command: its events.
    pub(crate) fn pel_admin_after(&self, cmd: &AdminCmd, dw0: u32) {
        let p = &self.nvme.pel;
        let t0 = p.t0.get();
        self.pel_flush();
        match cmd.opcode {
            OP_SET_FEATURES => {
                let fid = (cmd.cdw10 & 0xFF) as u8;
                if set_feature_logged(fid) {
                    self.pel_push(t0, ET_SET_FEATURE, &set_feature_event(cmd, dw0));
                }
                if fid == crate::timestamp::FID_TIMESTAMP {
                    let mut t = [0u8; 16];
                    t[..8].copy_from_slice(&p.prev_ts.get().to_le_bytes());
                    t[8..].copy_from_slice(&self.timestamp_now().to_le_bytes());
                    self.pel_push(t0, ET_TIMESTAMP, &t);
                }
            }
            OP_FW_COMMIT => {
                let mut d = [0u8; 20];
                d[..8].copy_from_slice(&p.old_fw.get());
                let fw = self.nvme.fwu.active_rev();
                d[8..8 + fw.len().min(8)].copy_from_slice(&fw[..fw.len().min(8)]);
                d[16] = ((cmd.cdw10 >> 3) & 7) as u8;
                d[17] = (cmd.cdw10 & 7) as u8;
                self.pel_push(t0, ET_FW_COMMIT, &d);
            }
            OP_FORMAT_NVM => {
                let mut s = [0u8; 8];
                s[..4].copy_from_slice(&cmd.nsid.to_le_bytes());
                s[4..].copy_from_slice(&cmd.cdw10.to_le_bytes());
                self.pel_push(t0, ET_FORMAT_START, &s);
                let mut e = [0u8; 8];
                e[..4].copy_from_slice(&cmd.nsid.to_le_bytes());
                self.pel_push(self.timestamp_now(), ET_FORMAT_DONE, &e);
            }
            OP_SANITIZE if self.nvme.sanitize_active() => {
                let mut s = [0u8; 8];
                s[..4].copy_from_slice(&cmd.cdw10.to_le_bytes());
                s[4..].copy_from_slice(&cmd.cdw11.to_le_bytes());
                self.pel_push(t0, ET_SANITIZE_START, &s);
                self.nvme.pel.i.borrow_mut().pending_san = Some((self.nvme.san_end.get(), cmd.cdw10));
            }
            OP_NS_MGMT | OP_NS_ATTACH => {
                let (nsid, action) = if cmd.opcode == OP_NS_MGMT {
                    if cmd.cdw10 & 0xF == 0 { (dw0, 0u8) } else { (cmd.nsid, 1) }
                } else {
                    (cmd.nsid, 2 + ((cmd.cdw10 & 0xF) as u8 & 1))
                };
                let mut d = [0u8; 8];
                d[..4].copy_from_slice(&nsid.to_le_bytes());
                d[4] = action;
                self.pel_push(t0, ET_NS_CHANGE, &d);
            }
            _ => {}
        }
    }

    fn pel_header(&self, h: &mut [u8], count: u32, len: usize, gen: u16, ctx: bool) {
        h[..PEL_HEADER_LEN].fill(0);
        h[0] = LID_PEL;
        h[4..8].copy_from_slice(&count.to_le_bytes());
        h[8..16].copy_from_slice(&((PEL_HEADER_LEN + len) as u64).to_le_bytes());
        h[16] = 1;
        h[18..20].copy_from_slice(&(PEL_HEADER_LEN as u16).to_le_bytes());
        h[20..28].copy_from_slice(&self.timestamp_now().to_le_bytes());
        let s = self.nvme.smart.borrow();
        h[28..36].copy_from_slice(&(now_ns() / 3_600_000_000_000).to_le_bytes());
        h[44..52].copy_from_slice(&s.power_cycles.to_le_bytes());
        h[52..54].copy_from_slice(&0x1D1Du16.to_le_bytes());
        h[54..56].copy_from_slice(&0x1D1Du16.to_le_bytes());
        for (k, &c) in SERIAL.iter().chain(core::iter::repeat(&b' ')).take(20).enumerate() {
            h[56 + k] = c;
        }
        for (k, &c) in MODEL.iter().chain(core::iter::repeat(&b' ')).take(40).enumerate() {
            h[76 + k] = c;
        }
        let nqn = PEL_SUBNQN.as_bytes();
        h[116..116 + nqn.len()].copy_from_slice(nqn);
        h[372..374].copy_from_slice(&gen.to_le_bytes());
        h[374..378].copy_from_slice(&u32::from(ctx).to_le_bytes());
        for t in SUPPORTED_TYPES {
            h[480 + t as usize / 8] |= 1 << (t % 8);
        }
    }

    /// Get Log Page 0Dh.  The log (header + events) is assembled one pool page at a time while it is DMAed out.
    pub(crate) async fn admin_get_pel(&self, cmd: &AdminCmd, len: usize, offset: usize) -> (NvmeStatus, u32) {
        let lsp = ((cmd.cdw10 >> 8) & 0x7F) as u8;
        self.pel_flush();
        let (count, flen, gen) = {
            let mut i = self.nvme.pel.i.borrow_mut();
            match lsp {
                LSP_READ if !i.ctx => return (NvmeStatus::INVALID_FIELD, 0),
                LSP_READ => {}
                LSP_ESTABLISH if i.ctx => return (NvmeStatus::COMMAND_SEQUENCE_ERROR, 0),
                LSP_ESTABLISH => {
                    i.ctx = true;
                    i.frozen_len = i.ev.len();
                    i.frozen_count = i.count;
                }
                LSP_RELEASE => {
                    i.ctx = false;
                    return (NvmeStatus::SUCCESS, 0);
                }
                _ => return (NvmeStatus::INVALID_FIELD, 0),
            }
            (i.frozen_count, i.frozen_len, i.gen)
        };
        let total = PEL_HEADER_LEN + flen;
        if !offset.is_multiple_of(4) || offset >= total {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let n = (offset + len).min(total) - offset;
        let page = self.prp.acquire().await;
        let pl = match self.prp_resolve(cmd.prp1, cmd.prp2, n).await {
            Ok(p) => p,
            Err(e) => return (e, 0),
        };
        let mut done = 0;
        while done < n {
            let at = offset + done;
            let chunk = (n - done).min(PAGE_SIZE);
            {
                let mut m = self.mem.borrow_mut();
                let pg = &mut m.dev[page.dev_off()..page.dev_off() + PAGE_SIZE];
                pg.fill(0);
                let i = self.nvme.pel.i.borrow();
                let mut hdr = [0u8; PEL_HEADER_LEN];
                self.pel_header(&mut hdr, count, flen, gen, true);
                for (k, byte) in pg.iter_mut().enumerate().take(chunk) {
                    let p = at + k;
                    *byte = if p < PEL_HEADER_LEN { hdr[p] } else { i.ev[p - PEL_HEADER_LEN] };
                }
            }
            if self.dma.transfer(DMA_CH_D2H, &pl.descs_out(done, chunk, page.dev_addr())).await.is_err() {
                return (NvmeStatus::DATA_TRANSFER_ERROR, 0);
            }
            done += chunk;
        }
        (NvmeStatus::SUCCESS, 0)
    }

    // ---- host API ------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    /// One Get Log Page 0Dh command (`len` at most 4096, `offset` a multiple of 4).
    pub async fn pel_read(&self, lsp: u8, offset: u64, len: usize) -> Result<Vec<u8>, NvmeStatus> {
        assert!(len <= PAGE_SIZE);
        let buf = self.admin_buf();
        self.host_fill(buf, len, 0);
        let mut c = AdminCmd::get_log_page(LID_PEL, NSID_ALL, buf, len as u32, false, offset);
        c.cdw10 |= u32::from(lsp) << 8;
        let r = self.admin(c).await;
        if !r.status.is_success() {
            return Err(r.status);
        }
        Ok(self.host_copy_out(buf, len))
    }

    #[cfg(feature = "host")]
    /// Establish a context, read the whole log, release the context, parse it.
    pub async fn pel_snapshot(&self) -> Result<PelLog, NvmeStatus> {
        let head = self.pel_read(LSP_ESTABLISH, 0, PEL_HEADER_LEN).await?;
        let total = get_u64(&head, 8) as usize;
        let mut b = head;
        while b.len() < total {
            let n = (total - b.len()).min(PAGE_SIZE);
            match self.pel_read(LSP_READ, b.len() as u64, n).await {
                Ok(c) => b.extend_from_slice(&c),
                Err(e) => {
                    let _ = self.pel_release().await;
                    return Err(e);
                }
            }
        }
        self.pel_release().await?;
        parse_pel(&b).ok_or(NvmeStatus::INTERNAL_ERROR)
    }

    #[cfg(feature = "host")]
    /// Release Context (Get Log Page 0Dh, LSP 2).
    pub async fn pel_release(&self) -> Result<(), NvmeStatus> {
        let mut c = AdminCmd::get_log_page(LID_PEL, NSID_ALL, self.admin_buf(), 4, false, 0);
        c.cdw10 |= u32::from(LSP_RELEASE) << 8;
        let r = self.admin(c).await;
        if r.status.is_success() {
            Ok(())
        } else {
            Err(r.status)
        }
    }

    /// Events lost because a context was held while the store was full.
    pub fn pel_lost(&self) -> u32 {
        self.nvme.pel.i.borrow().lost
    }

    /// Events held now (the whole log, not the frozen part).
    pub fn pel_len(&self) -> usize {
        self.nvme.pel.i.borrow().count as usize
    }
}

#[cfg(any(feature = "tcp", feature = "rdma"))]
const PEL_SUBNQN: &str = crate::fabrics::SUBNQN;
#[cfg(not(any(feature = "tcp", feature = "rdma")))]
const PEL_SUBNQN: &str = "nqn.2024-01.org.example:ssd-dma-fw";
