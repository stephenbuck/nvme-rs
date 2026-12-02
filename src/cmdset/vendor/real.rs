//! Vendor specific command handling.
//!
//! NVMe reserves opcode and identifier ranges for vendors:
//!
//! | what | range |
//! |---|---|
//! | admin opcodes | C0h-FFh |
//! | NVM I/O opcodes | 80h-FFh |
//! | log page identifiers | C0h-FFh |
//! | feature identifiers | C0h-FFh |
//!
//! Firmware extends the controller by *registering handlers* in these ranges (at the
//! default `Ssd::new` there are a few built in, below).  Handlers are plain functions
//! (`fn` pointers, no captured state; this module allocates nothing):
//! `fn(&Ssd, &VendorReq, &mut [u8]) -> VendorDone` ([`VendorBufFn`]); they model their
//! service time with `busy_ns`, which the command then spends before completing.  The
//! registry is a set of fixed tables indexed by opcode / identifier.  Registrations are
//! firmware code, not media state: they are lost on [`Ssd::power_cycle`] and must be
//! registered again (the built-ins come back by themselves).
//!
//! **Buffers.**  An admin command moves its data through one PRP pool page (see
//! `transport/prp.rs`), held for the transfer and for the handler's `busy_ns`; an I/O command
//! uses the worker's staging buffer.  The reply is built in the controller's copy area.
//! Handlers cannot await and must not touch `Ssd::mem` (it is borrowed while they run).
//! State a handler needs lives in statics or in the `Ssd` it is given.
//!
//! ## Data transfer
//! Bits 1:0 of a vendor opcode give the direction (00b none, 01b host to controller,
//! 10b controller to host, 11b bidirectional).  The data length is `NDT` dwords in
//! **CDW10** (CDW11 = NDM is not used); CDW12-15 are the handler's.  Before the
//! handler runs, firmware DMAs host-to-controller data in (`data_in`); after it
//! returns success, firmware DMAs `data_out` (cut to NDT dwords) to the host.  PRP1/PRP2
//! (including lists) describe the host buffer.  Admin commands move at most 4 KiB, I/O
//! commands at most 64 KiB.  An unregistered opcode is Invalid Opcode.
//!
//! Vendor I/O commands (`Op::VendorIo`, opcode in the low byte of `cdw[0]`) work in every
//! NVMe revision, accept NSID 0, FFFFFFFFh or any existing namespace, and, like other
//! media commands, are rejected while a Sanitize runs.
//!
//! ## Built-ins (admin / I/O)
//! | opcode | dir | meaning |
//! |---|---|---|
//! | admin C0h | none | clear the vendor call counters |
//! | admin C2h | in  | internal statistics (128 bytes, see [`parse_vendor_stats`]) |
//! | admin C3h | both | loopback: returns the data bitwise inverted |
//! | admin C4h | none | status echo: SC/SCT/DNR from CDW12, DW0 from CDW13 |
//! | admin C6h | out | banner string |
//! | I/O 80h | none | no-op, DW0 = CDW12 + 1 |
//! | I/O 83h | both | loopback (inverted) |
//! | I/O 84h | none | status echo (CDW12 / CDW13) |
//! | log page C0h | | the internal statistics |
//! | feature C0h | | debug level, 0-7 (8 and up is Invalid Field) |
//!
//! Admin vendor commands are advertised in Identify Controller AVSCC / NVSCC (bit 0: they
//! use this NDT format) and, with their effects, in the Commands Supported and Effects
//! log (NVM CSI) and the Supported Log Pages log.

#[cfg(feature = "host")]
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns};
use crate::types::*;

pub const VENDOR_ADMIN_MIN: u8 = 0xC0;
pub const VENDOR_IO_MIN: u8 = 0x80;
pub const VENDOR_LOG_MIN: u8 = 0xC0;
pub const VENDOR_FEATURE_MIN: u8 = 0xC0;

/// Built-in handlers.
pub const VND_ADMIN_CLEAR: u8 = 0xC0;
pub const VND_ADMIN_STATS: u8 = 0xC2;
pub const VND_ADMIN_LOOPBACK: u8 = 0xC3;
pub const VND_ADMIN_STATUS_ECHO: u8 = 0xC4;
pub const VND_ADMIN_BANNER: u8 = 0xC6;
/// OTP / root of trust (features `otp`, `rot`): see `otp.rs` and `rot.rs`.
pub const VND_ADMIN_OTP_PROGRAM: u8 = 0xC9; // in: CDW12 = first word, data = masks to blow
pub const VND_ADMIN_OTP_READ: u8 = 0xCA; // out: CDW12 = first word, CDW13 = count (1..16)
pub const VND_ADMIN_ROT_ATTEST: u8 = 0xCB; // both: 32 byte nonce in, 160 byte report out
pub const VND_ADMIN_OTP_LIFECYCLE: u8 = 0xCC; // none: CDW12 = target state (1 manufacturing .. 4 RMA)
pub const VND_ADMIN_ROT_STATUS: u8 = 0xCE; // out: 48 bytes (see `rot_status_page`)
pub const VND_IO_NOP: u8 = 0x80;
pub const VND_IO_LOOPBACK: u8 = 0x83;
pub const VND_IO_STATUS_ECHO: u8 = 0x84;
pub const VND_LOG_STATS: u8 = 0xC0;
pub const VND_FEAT_DEBUG_LEVEL: u8 = 0xC0;

pub const VENDOR_BANNER: &[u8] = b"SSDEMU vendor interface v1";

/// A vendor command as the handler sees it: the host data is a slice of controller DRAM.
#[derive(Clone, Copy, Debug)]
pub struct VendorReq<'a> {
    pub opcode: u8,
    pub nsid: u32,
    /// Command dwords by number (`cdw[10]` = NDT, `cdw[12..16]` are the vendor's).
    pub cdw: [u32; 16],
    /// Host-to-controller data (empty unless the opcode's direction has bit 0 set).
    pub data_in: &'a [u8],
}

/// What a heap-free handler returns; its output bytes were written into the `out` slice it was given.
#[derive(Clone, Copy, Debug)]
pub struct VendorDone {
    pub status: NvmeStatus,
    pub dw0: u64,
    /// Bytes of `out` that are valid (cut to the transfer length; ignored if `status` is an error).
    pub out_len: usize,
    pub busy_ns: u64,
}

impl VendorDone {
    pub fn ok() -> Self {
        VendorDone { status: NvmeStatus::SUCCESS, dw0: 0, out_len: 0, busy_ns: 0 }
    }
    pub fn err(s: NvmeStatus) -> Self {
        VendorDone { status: s, ..Self::ok() }
    }
    pub fn with_dw0(mut self, v: u64) -> Self {
        self.dw0 = v;
        self
    }
    pub fn with_busy(mut self, ns: u64) -> Self {
        self.busy_ns = ns;
        self
    }
    pub fn with_out(mut self, n: usize) -> Self {
        self.out_len = n;
        self
    }
}

/// Vendor command handler: `out` is as long as the transfer (NDT dwords); write the reply there.
/// It must not touch controller memory (`Ssd::mem`) and cannot await.
pub type VendorBufFn = fn(&Ssd, &VendorReq, &mut [u8]) -> VendorDone;
/// Vendor log page: writes into the (zeroed) page, returns the length.
pub type VendorLogBufFn = fn(&Ssd, &mut [u8]) -> usize;

/// Called with the new value of a vendor feature; `Err` rejects it.
pub type VendorSetFn = fn(&Ssd, u32) -> Result<(), NvmeStatus>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VendorError {
    /// The opcode / identifier is outside the vendor specific range.
    NotVendorRange,
    /// Something is already registered there (unregister it first).
    Duplicate,
}

/// Counters of the vendor layer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VendorStats {
    pub admin_calls: u64,
    pub io_calls: u64,
    /// Handler returned an error status, or the command was malformed.
    pub errors: u64,
    /// Vendor-range opcodes nobody registered.
    pub unknown: u64,
    pub bytes_in: u64,
    pub bytes_out: u64,
}

#[derive(Clone, Copy)]
struct Feat {
    value: u32,
    default: u32,
    on_set: Option<VendorSetFn>,
}

/// A fixed table with one slot per identifier `BASE ..= 255`: the registry's storage (no allocation).
struct Tab<T: Copy, const N: usize, const BASE: u8> {
    v: [Option<T>; N],
}

impl<T: Copy, const N: usize, const BASE: u8> Tab<T, N, BASE> {
    const fn new() -> Self {
        Tab { v: [None; N] }
    }
    fn get(&self, k: &u8) -> Option<&T> {
        (*k as usize).checked_sub(BASE as usize).and_then(|i| self.v.get(i)).and_then(|e| e.as_ref())
    }
    fn get_mut(&mut self, k: &u8) -> Option<&mut T> {
        (*k as usize).checked_sub(BASE as usize).and_then(|i| self.v.get_mut(i)).and_then(|e| e.as_mut())
    }
    fn contains_key(&self, k: &u8) -> bool {
        self.get(k).is_some()
    }
    /// Callers have range-checked `k`.
    fn insert(&mut self, k: u8, t: T) {
        self.v[(k - BASE) as usize] = Some(t);
    }
    fn remove(&mut self, k: &u8) -> Option<T> {
        let i = (*k as usize).checked_sub(BASE as usize)?;
        self.v.get_mut(i)?.take()
    }
    fn iter(&self) -> impl Iterator<Item = (u8, &T)> {
        self.v.iter().enumerate().filter_map(|(i, e)| e.as_ref().map(|t| (BASE + i as u8, t)))
    }
    fn iter_mut(&mut self) -> impl Iterator<Item = &mut T> {
        self.v.iter_mut().filter_map(|e| e.as_mut())
    }
}

const N_ADMIN: usize = 256 - VENDOR_ADMIN_MIN as usize;
const N_IO: usize = 256 - VENDOR_IO_MIN as usize;
const N_LOG: usize = 256 - VENDOR_LOG_MIN as usize;
const N_FEAT: usize = 256 - VENDOR_FEATURE_MIN as usize;

/// Registered handlers (controller RAM, not persistent).
pub struct VendorState {
    admin: RefCell<Tab<(VendorBufFn, u32), N_ADMIN, VENDOR_ADMIN_MIN>>,
    io: RefCell<Tab<(VendorBufFn, u32), N_IO, VENDOR_IO_MIN>>,
    logs: RefCell<Tab<VendorLogBufFn, N_LOG, VENDOR_LOG_MIN>>,
    feats: RefCell<Tab<Feat, N_FEAT, VENDOR_FEATURE_MIN>>,
    stats: Cell<VendorStats>,
    #[cfg_attr(not(feature = "host"), allow(dead_code))]
    pub(crate) host_buf: Cell<Option<u64>>,
}

impl Default for VendorState {
    fn default() -> Self {
        Self::new()
    }
}

impl VendorState {
    /// The built-in handlers only.
    pub fn new() -> Self {
        let s = VendorState {
            admin: RefCell::new(Tab::new()),
            io: RefCell::new(Tab::new()),
            logs: RefCell::new(Tab::new()),
            feats: RefCell::new(Tab::new()),
            stats: Cell::new(VendorStats::default()),
            host_buf: Cell::new(None),
        };
        let a = |f: VendorBufFn| f;
        let mut adm = s.admin.borrow_mut();
        adm.insert(VND_ADMIN_CLEAR, (a(|ssd, _, _| {
            ssd.nvme.vendor.stats.set(VendorStats::default());
            VendorDone::ok()
        }), CE_CSUPP));
        adm.insert(VND_ADMIN_STATS, (a(|ssd, _, o| VendorDone::ok().with_out(copy_stats(ssd, o))), CE_CSUPP));
        adm.insert(VND_ADMIN_LOOPBACK, (a(loopback), CE_CSUPP));
        adm.insert(VND_ADMIN_STATUS_ECHO, (a(status_echo), CE_CSUPP));
        adm.insert(VND_ADMIN_BANNER, (a(|_, _, o| {
            let n = o.len().min(VENDOR_BANNER.len());
            o[..n].copy_from_slice(&VENDOR_BANNER[..n]);
            VendorDone::ok().with_out(n)
        }), CE_CSUPP));
        #[cfg(feature = "otp")]
        {
            adm.insert(VND_ADMIN_OTP_PROGRAM, (a(vnd_otp_program), CE_CSUPP));
            adm.insert(VND_ADMIN_OTP_READ, (a(vnd_otp_read), CE_CSUPP));
            adm.insert(VND_ADMIN_OTP_LIFECYCLE, (a(vnd_otp_lifecycle), CE_CSUPP));
        }
        #[cfg(feature = "rot")]
        {
            adm.insert(VND_ADMIN_ROT_ATTEST, (a(vnd_rot_attest), CE_CSUPP));
            adm.insert(VND_ADMIN_ROT_STATUS, (a(|ssd, _, o| {
                let mut p = [0u8; 48];
                ssd.rot_status_into(&mut p);
                let n = o.len().min(48);
                o[..n].copy_from_slice(&p[..n]);
                VendorDone::ok().with_out(n)
            }), CE_CSUPP));
        }
        drop(adm);
        let mut io = s.io.borrow_mut();
        io.insert(VND_IO_NOP, (a(|_, c, _| VendorDone::ok().with_dw0(c.cdw[12] as u64 + 1)), CE_CSUPP));
        io.insert(VND_IO_LOOPBACK, (a(loopback), CE_CSUPP));
        io.insert(VND_IO_STATUS_ECHO, (a(status_echo), CE_CSUPP));
        drop(io);
        s.logs.borrow_mut().insert(VND_LOG_STATS, copy_stats);
        s.feats.borrow_mut().insert(
            VND_FEAT_DEBUG_LEVEL,
            Feat {
                value: 0,
                default: 0,
                on_set: Some(|_, v| if v > 7 { Err(NvmeStatus::INVALID_FIELD) } else { Ok(()) }),
            },
        );
        s
    }

    fn bump(&self, f: impl FnOnce(&mut VendorStats)) {
        let mut st = self.stats.get();
        f(&mut st);
        self.stats.set(st);
    }
}

fn loopback(_: &Ssd, c: &VendorReq, out: &mut [u8]) -> VendorDone {
    let n = out.len().min(c.data_in.len());
    for (o, i) in out[..n].iter_mut().zip(c.data_in) {
        *o = !i;
    }
    VendorDone::ok().with_out(n)
}

#[cfg(feature = "otp")]
fn otp_status(e: crate::otp::OtpError) -> NvmeStatus {
    use crate::otp::OtpError::*;
    match e {
        OutOfRange | WouldClearBit => NvmeStatus::INVALID_FIELD,
        Locked | Denied | Secret => NvmeStatus::ACCESS_DENIED,
        BadTransition => NvmeStatus::COMMAND_SEQUENCE_ERROR,
        Backing => NvmeStatus::INTERNAL_ERROR,
    }
}

#[cfg(feature = "otp")]
fn vnd_otp_program(ssd: &Ssd, c: &VendorReq, _: &mut [u8]) -> VendorDone {
    let first = c.cdw[12] as usize;
    let n = c.data_in.len() / 4;
    if n == 0 || n > 16 {
        return VendorDone::err(NvmeStatus::INVALID_FIELD);
    }
    let mut last = 0;
    for i in 0..n {
        let m = crate::util::bytes::get_u32(&c.data_in, i * 4);
        match ssd.nvme.otp.program(first + i, m) {
            Ok(v) => last = v,
            Err(e) => return VendorDone::err(otp_status(e)).with_busy(i as u64 * crate::otp::OTP_BLOW_NS),
        }
    }
    VendorDone::ok().with_dw0(last as u64).with_busy(n as u64 * crate::otp::OTP_BLOW_NS)
}

#[cfg(feature = "otp")]
fn vnd_otp_read(ssd: &Ssd, c: &VendorReq, out: &mut [u8]) -> VendorDone {
    let (first, n) = (c.cdw[12] as usize, c.cdw[13] as usize);
    if n == 0 || n > 16 {
        return VendorDone::err(NvmeStatus::INVALID_FIELD);
    }
    let mut d = [0u8; 64];
    for i in 0..n {
        match ssd.otp_read(first + i) {
            Ok(v) => d[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes()),
            Err(e) => return VendorDone::err(otp_status(e)),
        }
    }
    let k = (n * 4).min(out.len());
    out[..k].copy_from_slice(&d[..k]);
    VendorDone::ok().with_out(k)
}

#[cfg(feature = "otp")]
fn vnd_otp_lifecycle(ssd: &Ssd, c: &VendorReq, _: &mut [u8]) -> VendorDone {
    use crate::otp::Lifecycle::*;
    let to = match c.cdw[12] {
        1 => Manufacturing,
        2 => Provisioned,
        3 => Secured,
        4 => Rma,
        _ => return VendorDone::err(NvmeStatus::INVALID_FIELD),
    };
    match ssd.nvme.otp.advance_pub(to) {
        Ok(()) => VendorDone::ok().with_dw0(to.to_u8() as u64).with_busy(crate::otp::OTP_BLOW_NS),
        Err(e) => VendorDone::err(otp_status(e)),
    }
}

#[cfg(feature = "rot")]
fn vnd_rot_attest(ssd: &Ssd, c: &VendorReq, out: &mut [u8]) -> VendorDone {
    if c.data_in.len() < 32 {
        return VendorDone::err(NvmeStatus::INVALID_FIELD);
    }
    let nonce: [u8; 32] = crate::util::bytes::get_array(&c.data_in, 0);
    match ssd.rot_attest(&nonce) {
        Ok(r) => {
            let n = out.len().min(r.len());
            out[..n].copy_from_slice(&r[..n]);
            VendorDone::ok().with_out(n)
        }
        Err(_) => VendorDone::err(NvmeStatus::COMMAND_SEQUENCE_ERROR),
    }
}

fn status_echo(_: &Ssd, c: &VendorReq, _: &mut [u8]) -> VendorDone {
    let w = c.cdw[12];
    let st = NvmeStatus { sct: ((w >> 8) & 7) as u8, sc: (w & 0xFF) as u8, dnr: w >> 31 != 0 };
    VendorDone { status: st, dw0: c.cdw[13] as u64, out_len: 0, busy_ns: 0 }
}

/// The statistics structure cut to `out` (no heap); returns the bytes written.
fn copy_stats(ssd: &Ssd, out: &mut [u8]) -> usize {
    let mut b = [0u8; 128];
    write_vendor_stats(ssd, &mut b);
    let n = out.len().min(128);
    out[..n].copy_from_slice(&b[..n]);
    n
}

// ---- built-in statistics structure ------------------------------------------------------------------

/// Internal statistics (admin C2h / log page C0h), 128 bytes, little endian:
/// `0` version u32 (1) | `8` fw reads | `16` writes | `24` flushes | `32` trims | `40` errors |
/// `48` ftl host writes | `56` ftl host reads | `64` gc runs | `72` gc pages moved | `80` wl runs |
/// `88` wl pages moved | `96` program failures | `104` blocks retired | `112` vendor admin calls |
/// `120` vendor I/O calls.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VendorStatsPage {
    pub version: u32,
    pub reads: u64,
    pub writes: u64,
    pub flushes: u64,
    pub trims: u64,
    pub errors: u64,
    pub ftl_host_writes: u64,
    pub ftl_host_reads: u64,
    pub gc_runs: u64,
    pub gc_pages_moved: u64,
    pub wl_runs: u64,
    pub wl_pages_moved: u64,
    pub program_failures: u64,
    pub blocks_retired: u64,
    pub vendor_admin_calls: u64,
    pub vendor_io_calls: u64,
}

/// The 128 byte statistics structure into `b` (zeroed or not; every byte is written).
pub(crate) fn write_vendor_stats(ssd: &Ssd, b: &mut [u8; 128]) {
    b.fill(0);
    let f = ssd.fw.stats.borrow();
    let ftl = ssd.ftl.get();
    let t = &ftl.stats();
    let v = ssd.nvme.vendor.stats.get();
    put_u32(b, 0, 1);
    let vals = [
        f.reads, f.writes, f.flushes, f.trims, f.errors, t.host_writes, t.host_reads, t.gc_runs, t.gc_pages_moved,
        t.wl_runs, t.wl_pages_moved, t.program_failures, t.blocks_retired, v.admin_calls, v.io_calls,
    ];
    for (i, x) in vals.iter().enumerate() {
        b[8 + i * 8..16 + i * 8].copy_from_slice(&x.to_le_bytes());
    }
}

pub fn parse_vendor_stats(b: &[u8]) -> VendorStatsPage {
    let q = |i: usize| crate::util::bytes::get_u64(&b, 8 + i * 8);
    VendorStatsPage {
        version: get_u32(b, 0),
        reads: q(0),
        writes: q(1),
        flushes: q(2),
        trims: q(3),
        errors: q(4),
        ftl_host_writes: q(5),
        ftl_host_reads: q(6),
        gc_runs: q(7),
        gc_pages_moved: q(8),
        wl_runs: q(9),
        wl_pages_moved: q(10),
        program_failures: q(11),
        blocks_retired: q(12),
        vendor_admin_calls: q(13),
        vendor_io_calls: q(14),
    }
}

// ---- firmware side --------------------------------------------------------------------------------------

impl Ssd {
    /// Vendor admin command (opcode C0h-FFh).
    pub(crate) async fn vendor_admin(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let v = &self.nvme.vendor;
        let h = v.admin.borrow().get(&cmd.opcode).map(|e| e.0);
        let h = match h {
            Some(h) => h,
            None => {
                v.bump(|s| s.unknown += 1);
                return (NvmeStatus::INVALID_OPCODE, 0);
            }
        };
        let dir = cmd.opcode & 3;
        let len = cmd.cdw10 as u64 * 4;
        if dir != 0 && len > ADMIN_BUF_SIZE as u64 {
            v.bump(|s| s.errors += 1);
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        let len = if dir == 0 { 0 } else { len as usize };
        let mut cdw = [0u32; 16];
        cdw[10] = cmd.cdw10;
        cdw[11] = cmd.cdw11;
        cdw[12] = cmd.cdw12;
        cdw[13] = cmd.cdw13;
        cdw[14] = cmd.cdw14;
        cdw[15] = cmd.cdw15;
        self.vendor_admin_buf(cmd, h, dir, len, cdw).await
    }

    /// The admin handler's transfer: the input is read into one PRP pool page, the handler writes its reply into the
    /// controller's copy area (nothing else uses it across an await), and the reply goes out through the same page.
    async fn vendor_admin_buf(&self, cmd: &AdminCmd, f: VendorBufFn, dir: u8, len: usize, cdw: [u32; 16]) -> (NvmeStatus, u32) {
        let v = &self.nvme.vendor;
        let len_in = if dir & 1 != 0 { len } else { 0 };
        let page = match self.admin_data_in_hold(cmd.prp1, cmd.prp2, len_in).await {
            Ok(p) => p,
            Err(s) => {
                v.bump(|s| s.errors += 1);
                return (s, 0);
            }
        };
        let (r, n) = {
            let po = page.dev_off();
            let mut m = self.mem.borrow_mut();
            let (lo, hi) = m.dev.split_at_mut(PRP_POOL_OFF); // the pool lies after the copy area
            let base = po - PRP_POOL_OFF;
            let out = &mut lo[COPY_OFF..COPY_OFF + len];
            let r = f(self, &VendorReq { opcode: cmd.opcode, nsid: cmd.nsid, cdw, data_in: &hi[base..base + len_in] }, out);
            let n = if r.status.is_success() && dir & 2 != 0 { r.out_len.min(len) } else { 0 };
            // the input is done with: the reply replaces it at the start of the page
            hi[base..base + n].copy_from_slice(&out[..n]);
            (r, n)
        };
        if r.busy_ns > 0 {
            sleep_ns(r.busy_ns).await;
        }
        let mut status = r.status;
        let mut n_out = 0u64;
        if n > 0 {
            match self.admin_page_send(&page, cmd.prp1, cmd.prp2, n).await {
                Ok(()) => n_out = n as u64,
                Err(s) => status = s,
            }
        }
        drop(page);
        v.bump(|s| {
            s.admin_calls += 1;
            s.bytes_in += len_in as u64;
            s.bytes_out += n_out;
            if !status.is_success() {
                s.errors += 1;
            }
        });
        (status, r.dw0 as u32)
    }

    /// Vendor I/O command (`Op::VendorIo`; opcode in `cdw[0]`).
    pub(crate) async fn do_vendor_io(&self, id: usize, sqe: &Sqe) -> (Status, u64, u64) {
        let v = &self.nvme.vendor;
        let opcode = (sqe.cdw[0] & 0xFF) as u8;
        let fail = |s: NvmeStatus| (Status::Other(s), 0u64, 0u64);
        let h = v.io.borrow().get(&opcode).map(|e| e.0);
        let h = match h {
            Some(h) => h,
            None => {
                v.bump(|s| s.unknown += 1);
                return fail(NvmeStatus::INVALID_OPCODE);
            }
        };
        if sqe.nsid != 0 && sqe.nsid != NSID_ALL && ns_csi(self.nvme.version, sqe.nsid).is_none() {
            v.bump(|s| s.errors += 1);
            return fail(NvmeStatus::INVALID_NAMESPACE);
        }
        let dir = opcode & 3;
        let len = sqe.cdw[10] as u64 * 4;
        if dir != 0 && len > (MAX_XFER_BLOCKS * PAGE_SIZE) as u64 {
            v.bump(|s| s.errors += 1);
            return fail(NvmeStatus::INVALID_FIELD);
        }
        let len = if dir == 0 { 0 } else { len as usize };
        let len_in = if dir & 1 != 0 { len } else { 0 };
        if len_in > 0 {
            if let Err(s) = self.dma_in(id, sqe, len_in).await {
                v.bump(|s| s.errors += 1);
                return (s, 0, 0);
            }
        }
        let (r_status, r_dw0, r_busy, n) = {
            // the input is in the worker's staging buffer, the reply is built in the copy area (no await in between)
            let o = crate::controller::fw::buf_off(id);
            let mut m = self.mem.borrow_mut();
            let (lo, hi) = m.dev.split_at_mut(COPY_OFF);
            let out = &mut hi[..len];
            let r = h(self, &VendorReq { opcode, nsid: sqe.nsid, cdw: sqe.cdw, data_in: &lo[o..o + len_in] }, out);
            let n = if r.status.is_success() && dir & 2 != 0 { r.out_len.min(len) } else { 0 };
            lo[o..o + n].copy_from_slice(&out[..n]);
            (r.status, r.dw0, r.busy_ns, n)
        };
        let t = if r_busy > 0 { now_ns() + r_busy } else { 0 };
        let mut n_out = 0u64;
        let mut status = Status::Other(r_status);
        if r_status.is_success() {
            status = Status::Success;
            if n > 0 {
                match self.dma_out(id, sqe, n).await {
                    Ok(()) => n_out = n as u64,
                    Err(s) => status = s,
                }
            }
        }
        v.bump(|s| {
            s.io_calls += 1;
            s.bytes_in += len_in as u64;
            s.bytes_out += n_out;
            if status != Status::Success {
                s.errors += 1;
            }
        });
        (status, t, r_dw0)
    }

    /// Vendor log page (C0h-FFh) into the zeroed page `o`: its length, `None` if not registered.
    pub(crate) fn vendor_log_into(&self, lid: u8, o: &mut [u8]) -> Option<usize> {
        let f = *self.nvme.vendor.logs.borrow().get(&lid)?;
        Some(f(self, o))
    }

    /// Set Features for a vendor identifier.
    pub(crate) fn vendor_set_feature(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let fid = (cmd.cdw10 & 0xFF) as u8;
        let on_set = match self.nvme.vendor.feats.borrow().get(&fid) {
            None => return (NvmeStatus::INVALID_FIELD, 0),
            Some(f) => f.on_set,
        };
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        if let Some(h) = on_set {
            if let Err(s) = h(self, cmd.cdw11) {
                return (s, 0);
            }
        }
        if let Some(f) = self.nvme.vendor.feats.borrow_mut().get_mut(&fid) {
            f.value = cmd.cdw11;
        }
        (NvmeStatus::SUCCESS, 0)
    }

    /// Get Features for a vendor identifier (SEL 0 current, 1 default).
    pub(crate) fn vendor_get_feature(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let fid = (cmd.cdw10 & 0xFF) as u8;
        let sel = (cmd.cdw10 >> 8) & 7;
        match (self.nvme.vendor.feats.borrow().get(&fid), sel) {
            (Some(f), 0) => (NvmeStatus::SUCCESS, f.value),
            (Some(f), 1) => (NvmeStatus::SUCCESS, f.default),
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    /// Add the registered vendor commands to a Commands Supported and Effects page.
    pub(crate) fn vendor_overlay_effects(&self, page: &mut [u8], csi: u8) {
        for (op, e) in self.nvme.vendor.admin.borrow().iter() {
            put_u32(page, op as usize * 4, e.1 | CE_CSUPP);
        }
        if csi == CSI_NVM {
            for (op, e) in self.nvme.vendor.io.borrow().iter() {
                put_u32(page, 1024 + op as usize * 4, e.1 | CE_CSUPP);
            }
        }
    }

    /// Add the registered vendor log pages to the Supported Log Pages page.
    pub(crate) fn vendor_overlay_lids(&self, page: &mut [u8]) {
        for (lid, _) in self.nvme.vendor.logs.borrow().iter() {
            put_u32(page, lid as usize * 4, 1);
        }
    }

    /// Add the registered vendor features to the Feature Identifiers Supported and Effects page.
    pub(crate) fn vendor_overlay_features(&self, page: &mut [u8]) {
        for (fid, _) in self.nvme.vendor.feats.borrow().iter() {
            put_u32(page, fid as usize * 4, FE_FSUPP);
        }
    }

    // ---- registration ----------------------------------------------------------------------------------

    /// Register a vendor admin command. `effects` are extra Commands Supported and Effects bits.
    pub fn vendor_register_admin_buf(&self, opcode: u8, effects: u32, f: VendorBufFn) -> Result<(), VendorError> {
        if opcode < VENDOR_ADMIN_MIN {
            return Err(VendorError::NotVendorRange);
        }
        let mut m = self.nvme.vendor.admin.borrow_mut();
        if m.contains_key(&opcode) {
            return Err(VendorError::Duplicate);
        }
        m.insert(opcode, (f, effects));
        Ok(())
    }

    /// Register a vendor NVM I/O command (opcode 80h-FFh).
    pub fn vendor_register_io_buf(&self, opcode: u8, effects: u32, f: VendorBufFn) -> Result<(), VendorError> {
        if opcode < VENDOR_IO_MIN {
            return Err(VendorError::NotVendorRange);
        }
        let mut m = self.nvme.vendor.io.borrow_mut();
        if m.contains_key(&opcode) {
            return Err(VendorError::Duplicate);
        }
        m.insert(opcode, (f, effects));
        Ok(())
    }

    /// Register a vendor log page (C0h-FFh): the handler fills the zeroed page and returns its length.
    pub fn vendor_register_log_buf(&self, lid: u8, f: VendorLogBufFn) -> Result<(), VendorError> {
        if lid < VENDOR_LOG_MIN {
            return Err(VendorError::NotVendorRange);
        }
        let mut m = self.nvme.vendor.logs.borrow_mut();
        if m.contains_key(&lid) {
            return Err(VendorError::Duplicate);
        }
        m.insert(lid, f);
        Ok(())
    }

    /// Controller reset: vendor features go back to their defaults.
    pub(crate) fn vendor_reset_features(&self) {
        for f in self.nvme.vendor.feats.borrow_mut().iter_mut() {
            f.value = f.default;
        }
    }

    /// Register a vendor feature (C0h-FFh) with its default value and an optional validator.
    pub fn vendor_register_feature(&self, fid: u8, default: u32, on_set: Option<VendorSetFn>) -> Result<(), VendorError> {
        if fid < VENDOR_FEATURE_MIN {
            return Err(VendorError::NotVendorRange);
        }
        let mut m = self.nvme.vendor.feats.borrow_mut();
        if m.contains_key(&fid) {
            return Err(VendorError::Duplicate);
        }
        m.insert(fid, Feat { value: default, default, on_set });
        Ok(())
    }

    pub fn vendor_unregister_admin(&self, opcode: u8) -> bool {
        self.nvme.vendor.admin.borrow_mut().remove(&opcode).is_some()
    }

    pub fn vendor_unregister_io(&self, opcode: u8) -> bool {
        self.nvme.vendor.io.borrow_mut().remove(&opcode).is_some()
    }

    pub fn vendor_stats(&self) -> VendorStats {
        self.nvme.vendor.stats.get()
    }

    // ---- host API (test / host side; allocates) ---------------------------------------------------------------

    #[cfg(feature = "host")]
    /// Run a vendor admin command: `data_in` goes to the controller (if the opcode's direction says so),
    /// up to `out_len` bytes come back (if it says so).  `cdw12_15` are the vendor dwords.
    /// Returns `(data, DW0)`.
    pub async fn vendor_admin_cmd(
        &self,
        opcode: u8,
        nsid: u32,
        cdw12_15: [u32; 4],
        data_in: &[u8],
        out_len: usize,
    ) -> Result<(Vec<u8>, u32), NvmeStatus> {
        let len = data_in.len().max(out_len).div_ceil(4) * 4;
        assert!(len <= ADMIN_BUF_SIZE);
        let buf = self.admin_buf();
        if !data_in.is_empty() {
            self.host_copy_in(buf, data_in);
        }
        let c = self
            .admin(AdminCmd {
                opcode,
                nsid,
                prp1: buf,
                cdw10: (len / 4) as u32,
                cdw12: cdw12_15[0],
                cdw13: cdw12_15[1],
                cdw14: cdw12_15[2],
                cdw15: cdw12_15[3],
                ..Default::default()
            })
            .await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let out = if opcode & 2 != 0 { self.host_copy_out(buf, out_len) } else { Vec::new() };
        Ok((out, c.dw0))
    }

    #[cfg(feature = "host")]
    fn vendor_host_buf(&self) -> u64 {
        match self.nvme.vendor.host_buf.get() {
            Some(a) => a,
            None => {
                let a = self.host_alloc(MAX_XFER_BLOCKS * PAGE_SIZE);
                self.nvme.vendor.host_buf.set(Some(a));
                a
            }
        }
    }

    #[cfg(feature = "host")]
    /// Run a vendor I/O command on I/O queue 1.  Returns `(data, CQE DW0-1)`; an error is the NVMe status.
    pub async fn vendor_io_cmd(
        &self,
        opcode: u8,
        nsid: u32,
        cdw12_15: [u32; 4],
        data_in: &[u8],
        out_len: usize,
    ) -> Result<(Vec<u8>, u64), NvmeStatus> {
        let len = data_in.len().max(out_len).div_ceil(4) * 4;
        assert!(len <= MAX_XFER_BLOCKS * PAGE_SIZE);
        let buf = self.vendor_host_buf();
        if !data_in.is_empty() {
            self.host_copy_in(buf, data_in);
        }
        let mut cdw = [0u32; 16];
        cdw[0] = opcode as u32;
        cdw[10] = (len / 4) as u32;
        cdw[12..16].copy_from_slice(&cdw12_15);
        let c = self.execute_cmd(1, Op::VendorIo, nsid, cdw, buf).await.map_err(|_| NvmeStatus::INVALID_QID)?;
        if c.status != Status::Success {
            return Err(c.status.to_nvme());
        }
        let out = if opcode & 2 != 0 { self.host_copy_out(buf, out_len) } else { Vec::new() };
        Ok((out, c.result))
    }
}
