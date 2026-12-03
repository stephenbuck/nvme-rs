//! Telemetry: log pages 07h (Host-Initiated) and 08h (Controller-Initiated).
//!
//! Both pages are a 512 byte header followed by three data areas, counted in 512 byte blocks:
//! `DA1` = `TEL_DA1_BLOCKS`, `DA2` = `TEL_DA2_BLOCKS`, `DA3` = `TEL_DA3_BLOCKS` (so the whole page is one admin buffer).
//!
//! Header: byte 0 = LID, bytes 8-9 / 10-11 / 12-13 = last block of data area 1 / 2 / 3 (cumulative; 0 = no data),
//! byte 382 = Host-Initiated Data Generation Number, byte 383 = Controller-Initiated Data Available, byte 384 =
//! Controller-Initiated Data Generation Number, bytes 385-511 = Reason Identifier (ASCII here).  The IEEE OUI (bytes 5-7) is 0.
//!
//! **Content is vendor specific; here it is ASCII `key=value` text**, zero padded to the block size:
//! DA1 summary (time, SMART counters, temperature, register state), DA2 FTL / namespaces / features,
//! DA3 the last events of an internal trace (resets, shutdowns, format, sanitize, namespace changes, self-tests, asynchronous events).
//! A data area that does not hold all the text is cut (DA3 keeps the newest lines).
//!
//! * **Host-initiated** (07h): a Get Log Page with LSP bit 0 (Create Telemetry Host-Initiated Data) at offset 0 takes a new
//!   snapshot and bumps the generation number; reading without it returns the last snapshot unchanged (before the first
//!   Create the page has no data).
//! * **Controller-initiated** (08h): the controller takes a snapshot when a critical warning rises or CSTS.CFS is set.
//!   `Data Available` becomes 1 and the generation number changes; a read with RAE = 0 clears `Data Available`.  When AEC
//!   bit 10 is set a *Telemetry Log Changed* notice (AET 2, info 2, log 08h) is raised.
//! * LPA bit 3 advertises it.  The snapshots are RAM only: a power cycle clears them.
//!
//! Host API: [`Ssd::telemetry_create`], [`Ssd::telemetry_host`], [`Ssd::telemetry_controller`].

use alloc::string::String;
use core::cell::{Cell, RefCell};
use core::fmt::{self, Write};

use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;

pub const TEL_BLOCK: usize = 512;
pub const TEL_DA1_BLOCKS: usize = 2;
pub const TEL_DA2_BLOCKS: usize = 3;
pub const TEL_DA3_BLOCKS: usize = 2;
const TRACE_LINES: usize = 64;
/// Longest trace line kept (longer ones are cut).
const TRACE_LINE_MAX: usize = 120;
/// Longest snapshot reason kept (the log page has room for 127).
const REASON_MAX: usize = 96;
const DA1_BYTES: usize = TEL_DA1_BLOCKS * TEL_BLOCK;
const DA2_BYTES: usize = TEL_DA2_BLOCKS * TEL_BLOCK;
const DA3_BYTES: usize = TEL_DA3_BLOCKS * TEL_BLOCK;
const DA_BYTES: usize = DA1_BYTES + DA2_BYTES + DA3_BYTES;
/// AEC bit: Telemetry Log Changed notice.
pub const AEC_TELEMETRY_NOTICE: u32 = 1 << 10;
/// Asynchronous event information of that notice.
pub const AEI_NOTICE_TELEMETRY: u8 = 2;

/// A writer into a fixed buffer: what does not fit is dropped (no heap).
struct Fixed<'a> {
    buf: &'a mut [u8],
    n: usize,
}

impl Write for Fixed<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let k = s.len().min(self.buf.len() - self.n);
        self.buf[self.n..self.n + k].copy_from_slice(&s.as_bytes()[..k]);
        self.n += k;
        Ok(())
    }
}

#[derive(Clone, Copy)]
struct TraceLine {
    n: u8,
    b: [u8; TRACE_LINE_MAX],
}

impl TraceLine {
    const EMPTY: TraceLine = TraceLine { n: 0, b: [0; TRACE_LINE_MAX] };
    fn bytes(&self) -> &[u8] {
        &self.b[..self.n as usize]
    }
}

/// The last [`TRACE_LINES`] trace lines, in a ring of fixed lines.
struct TraceRing {
    lines: [TraceLine; TRACE_LINES],
    head: usize,
    len: usize,
}

impl TraceRing {
    /// Line `k` counted from the oldest.
    fn get(&self, k: usize) -> &TraceLine {
        &self.lines[(self.head + k) % TRACE_LINES]
    }
}

/// A snapshot: the three data areas back to back (zero padded) and the reason.  Fixed size, no heap.
#[derive(Clone)]
struct Snap {
    da: [u8; DA_BYTES],
    reason: [u8; REASON_MAX],
    reason_len: usize,
}

pub struct TelState {
    host: RefCell<Option<Snap>>,
    host_gen: Cell<u8>,
    ctrl: RefCell<Option<Snap>>,
    ctrl_gen: Cell<u8>,
    ctrl_avail: Cell<bool>,
    trace: RefCell<TraceRing>,
}

impl core::fmt::Debug for TelState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TelState").finish_non_exhaustive()
    }
}

impl TelState {
    #[must_use]
    pub fn new() -> Self {
        TelState {
            host: RefCell::new(None),
            host_gen: Cell::new(0),
            ctrl: RefCell::new(None),
            ctrl_gen: Cell::new(0),
            ctrl_avail: Cell::new(false),
            trace: RefCell::new(TraceRing { lines: [TraceLine::EMPTY; TRACE_LINES], head: 0, len: 0 }),
        }
    }
}

impl Default for TelState {
    fn default() -> Self {
        Self::new()
    }
}

/// A parsed telemetry log page.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TelemetryLog {
    pub lid: u8,
    /// Last block of each data area (cumulative); all 0 = no data.
    pub da_last: [u16; 3],
    pub host_gen: u8,
    pub ctrl_available: bool,
    pub ctrl_gen: u8,
    pub reason: String,
    /// Text of data areas 1..3 with the zero padding removed.
    pub da: [String; 3],
}

impl Ssd {
    /// Record an event in the internal trace (the source of data area 3).
    pub(crate) fn trace(&self, what: &str) {
        self.trace_fmt(format_args!("{what}"));
    }

    /// [`trace`](Self::trace) with a formatted message, written straight into a ring line (no `String`).
    pub(crate) fn trace_fmt(&self, args: fmt::Arguments<'_>) {
        let mut t = self.tel.trace.borrow_mut();
        let slot = (t.head + t.len) % TRACE_LINES;
        if t.len == TRACE_LINES {
            t.head = (t.head + 1) % TRACE_LINES; // the oldest line makes room
        } else {
            t.len += 1;
        }
        let line = &mut t.lines[slot];
        let mut w = Fixed { buf: &mut line.b, n: 0 };
        let _ = write!(w, "{:>12} us ", now_ns() / 1000);
        let _ = w.write_fmt(args);
        line.n = w.n as u8;
    }

    fn tel_snapshot(&self, reason: &str) -> Snap {
        let mut snap = Snap { da: [0; DA_BYTES], reason: [0; REASON_MAX], reason_len: 0 };
        let rl = reason.len().min(REASON_MAX);
        snap.reason[..rl].copy_from_slice(&reason.as_bytes()[..rl]);
        snap.reason_len = rl;
        let (d1, rest) = snap.da.split_at_mut(DA1_BYTES);
        let (d2, d3) = rest.split_at_mut(DA2_BYTES);
        let sm = *self.nvme.smart.borrow();
        let mut a = Fixed { buf: d1, n: 0 };
        let _ = writeln!(a, "SSDT1");
        let _ = writeln!(a, "reason={reason}");
        let _ = writeln!(a, "time_us={}", now_ns() / 1000);
        let _ = writeln!(a, "timestamp_ms={}", self.timestamp_now());
        let _ = writeln!(a, "nvme_version={:?}", self.nvme.version);
        let _ = writeln!(a, "temperature_k={}", self.temperature_k());
        let _ = writeln!(a, "critical_warning={:#04x}", self.nvme.critical_warning.get());
        let _ = writeln!(a, "host_reads={}\nhost_writes={}", sm.host_reads, sm.host_writes);
        let _ = writeln!(a, "media_errors={}", sm.media_errors);
        let _ = writeln!(a, "power_cycles={}\nunsafe_shutdowns={}", sm.power_cycles, sm.unsafe_shutdowns);
        let _ = writeln!(a, "cc={:#010x}\ncsts={:#010x}", self.reg_read32(crate::regs::REG_CC), self.reg_read32(crate::regs::REG_CSTS));
        let _ = writeln!(a, "resets={}\nbad_doorbells={}", self.regs.resets(), self.regs.bad_doorbells());
        let (lo, hi, avg) = self.ftl.summary().erase;
        let mut b = Fixed { buf: d2, n: 0 };
        let _ = writeln!(b, "erase_count min={lo} max={hi} avg={avg}");
        let _ = writeln!(b, "spare_pct={}", self.spare_pct());
        let _ = writeln!(b, "pct_used={}", self.pct_used());
        let f = *self.nvme.features.borrow();
        let _ = writeln!(b, "features arb={:#x} vwc={} irq={:#x} aec={:#x} atomicity_dn={}", f.arbitration, f.vwc, f.irq_coalescing, f.async_event_config, f.write_atomicity_dn);
        let _ = writeln!(b, "namespaces:");
        self.ns_summary_to(&mut b);
        // data area 3: the newest trace lines that fit, oldest of them first
        let t = self.tel.trace.borrow();
        let (mut used, mut first) = (0usize, t.len);
        while first > 0 {
            let l = t.get(first - 1).n as usize;
            if used + l + 1 > DA3_BYTES {
                break;
            }
            used += l + 1;
            first -= 1;
        }
        let mut c = Fixed { buf: d3, n: 0 };
        for k in first..t.len {
            let l = t.get(k);
            let _ = c.write_str(core::str::from_utf8(l.bytes()).unwrap_or(""));
            let _ = c.write_char('\n');
        }
        snap
    }

    /// LSP bit 0 on log 07h: take a new host-initiated snapshot.
    pub(crate) fn telemetry_create_host(&self) {
        let s = self.tel_snapshot("host requested");
        *self.tel.host.borrow_mut() = Some(s);
        self.tel.host_gen.set(self.tel.host_gen.get().wrapping_add(1));
        self.trace("telemetry: host-initiated snapshot");
    }

    /// The controller notices something worth keeping: snapshot, mark available, tell the host.
    pub(crate) fn telemetry_capture_ctrl(&self, reason: &str) {
        self.trace_fmt(format_args!("telemetry: controller-initiated snapshot ({reason})"));
        let s = self.tel_snapshot(reason);
        *self.tel.ctrl.borrow_mut() = Some(s);
        self.tel.ctrl_gen.set(self.tel.ctrl_gen.get().wrapping_add(1));
        self.tel.ctrl_avail.set(true);
        if self.nvme.features.borrow().async_event_config & AEC_TELEMETRY_NOTICE != 0 {
            self.raise_event(AET_NOTICE, AEI_NOTICE_TELEMETRY, LID_TELEMETRY_CTRL);
        }
    }

    /// The page for LID 07h / 08h.
    pub(crate) fn telemetry_into(&self, lid: u8, out: &mut [u8]) -> usize {
        let cell = if lid == LID_TELEMETRY_HOST { &self.tel.host } else { &self.tel.ctrl };
        let snap = cell.borrow();
        let b = &mut out[..TEL_BLOCK];
        b[0] = lid;
        b[382] = self.tel.host_gen.get();
        b[383] = u8::from(self.tel.ctrl_avail.get());
        b[384] = self.tel.ctrl_gen.get();
        let mut total = TEL_BLOCK;
        if let Some(s) = snap.as_ref() {
            let n1 = TEL_DA1_BLOCKS;
            let n2 = n1 + TEL_DA2_BLOCKS;
            let n3 = n2 + TEL_DA3_BLOCKS;
            put_u16(b, 8, n1 as u16);
            put_u16(b, 10, n2 as u16);
            put_u16(b, 12, n3 as u16);
            put_str(b, 385, 127, &s.reason[..s.reason_len]);
            out[total..total + DA_BYTES].copy_from_slice(&s.da);
            total += DA_BYTES;
        }
        total
    }

    /// Reading 08h without RAE: the data has been seen.
    pub(crate) fn telemetry_read_done(&self, lid: u8, rae: bool) {
        if lid == LID_TELEMETRY_CTRL && !rae {
            self.tel.ctrl_avail.set(false);
        }
    }

    // ---- host API ------------------------------------------------------------------------------

    fn parse_telemetry(b: &[u8]) -> TelemetryLog {
        let da_last = [get_u16(b, 8), get_u16(b, 10), get_u16(b, 12)];
        let text = |from: u16, to: u16| -> String {
            if to <= from || b.len() < 512 + to as usize * 512 {
                return String::new();
            }
            let raw = &b[512 + from as usize * 512..512 + to as usize * 512];
            let end = raw.iter().rposition(|&c| c != 0).map_or(0, |p| p + 1);
            String::from_utf8_lossy(&raw[..end]).into_owned()
        };
        let reason_end = b[385..512].iter().position(|&c| c == 0).unwrap_or(127);
        TelemetryLog {
            lid: b[0],
            da_last,
            host_gen: b[382],
            ctrl_available: b[383] != 0,
            ctrl_gen: b[384],
            reason: String::from(String::from_utf8_lossy(&b[385..385 + reason_end]).trim_end()),
            da: [text(0, da_last[0]), text(da_last[0], da_last[1]), text(da_last[1], da_last[2])],
        }
    }

    #[cfg(feature = "host")]
    /// Get Log Page 07h with Create Telemetry Host-Initiated Data: a new snapshot.
    pub async fn telemetry_create(&self) -> Result<TelemetryLog, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, 4096, 0);
        let mut cmd = AdminCmd::get_log_page(LID_TELEMETRY_HOST, NSID_ALL, buf, 4096, true, 0);
        cmd.cdw10 |= 1 << 8; // LSP bit 0: create
        let c = self.admin(cmd).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        Ok(Self::parse_telemetry(&self.host_copy_out(buf, 4096)))
    }

    /// Read the last host-initiated snapshot.
    pub async fn telemetry_host(&self) -> Result<TelemetryLog, NvmeStatus> {
        Ok(Self::parse_telemetry(&self.get_log_page(LID_TELEMETRY_HOST, 4096, true).await?))
    }

    /// Read the controller-initiated snapshot (`rae = false` marks it as seen).
    pub async fn telemetry_controller(&self, rae: bool) -> Result<TelemetryLog, NvmeStatus> {
        Ok(Self::parse_telemetry(&self.get_log_page(LID_TELEMETRY_CTRL, 4096, rae).await?))
    }
}
