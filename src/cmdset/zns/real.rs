//! NVMe **Zoned Namespace command set** (CSI 02h), specification revision 1.2.
//!
//! One zoned namespace at a pool NSID (NVMe 2.0 and later): `ZNS_ZONES` sequential-
//! write-required zones of `ZNS_ZONE_SIZE` blocks, of which the first
//! `ZNS_ZONE_CAP` are writeable (zone capacity < zone size).  At most
//! `ZNS_MAX_ACTIVE` zones are active (open or closed) and `ZNS_MAX_OPEN` open.
//!
//! Commands (I/O): Read 02h, Write 01h, Flush 00h (NVM command set commands,
//! modified for zones), Zone Append 7Dh, Zone Management Send 79h
//! (Close/Finish/Open/Reset/Offline, Select All), Zone Management Receive 7Ah
//! (Report Zones with state filters, partial report).  Identify Namespace
//! (CNS 00h and CNS 05h/CSI 02h), Identify Controller (CNS 06h: ZASL).
//!
//! Zone random write area (ZRWA, `docs/ZNS.md`): a RAM window per explicitly opened zone (Zone Send Open with ZRWAA).
//!
//! Not implemented (see `docs/ZNS.md`): zone descriptor extensions (ZDES = 0),
//! zone active excursions, variable zone capacity, reads across
//! zone boundaries (RAZB = 0), Write Zeroes / Copy / Verify / Compare.
//!
//! Persistence: zone data and states are on the flash (`persist.rs`) and survive `Ssd::power_cycle` (open zones come
//! back Closed, or Empty if nothing was written).  Format NVM of its NSID / FFFFFFFFh
//! and Sanitize reset all zones to Empty.  Timing comes from the FTL and the NAND model.

// The bounce page (and, briefly, the zone table) are RefCells held across flash awaits in the functions marked below, on purpose: every command
// that touches the flash holds `Store::lock`, so no other task borrows them meanwhile.  The allow is per function so a new borrow elsewhere is caught.

#[path = "persist.rs"]
mod persist;
use persist::data_lba;

#[cfg(feature = "host")]
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::ns::ZoneRun;
use crate::nvme::*;
use crate::subsystem::MAX_CONTROLLERS;
use crate::system::Ssd;
use crate::time::sleep_ns;
use crate::types::*;

pub const NSZE_BLOCKS: u64 = ZNS_ZONES as u64 * ZNS_ZONE_SIZE;

/// Zone Send Action values (CDW13 bits 7:0).
pub const ZSA_CLOSE: u8 = 0x01;
pub const ZSA_FINISH: u8 = 0x02;
pub const ZSA_OPEN: u8 = 0x03;
pub const ZSA_RESET: u8 = 0x04;
pub const ZSA_OFFLINE: u8 = 0x05;
pub const ZSA_SET_ZDE: u8 = 0x10;
pub const ZSA_FLUSH_ZRWA: u8 = 0x11;
/// Select All, CDW13 bit 8.
pub const ZSA_SELECT_ALL: u32 = 1 << 8;

/// Zone Attributes bit: the zone has a ZRWA allocated (assumed position).
pub const ZA_ZRWAV: u8 = 1 << 3;
/// Zone Send Open: allocate a ZRWA, CDW13 bit 9.
pub const ZSA_ZRWAA: u32 = 1 << 9;

/// Report Zones filter (ZRAS) values.
pub const ZRAS_ALL: u8 = 0;
pub const ZRAS_EMPTY: u8 = 1;
pub const ZRAS_IMP_OPEN: u8 = 2;
pub const ZRAS_EXP_OPEN: u8 = 3;
pub const ZRAS_CLOSED: u8 = 4;
pub const ZRAS_FULL: u8 = 5;
pub const ZRAS_READ_ONLY: u8 = 6;
pub const ZRAS_OFFLINE: u8 = 7;
pub const ZRAS_ATTRIBUTES: u8 = 9;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ZoneState {
    Empty,
    ImpOpen,
    ExpOpen,
    Closed,
    ReadOnly,
    Full,
    Offline,
}

impl ZoneState {
    /// Zone State encoding (descriptor byte 1 bits 7:4).
    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            ZoneState::Empty => 1,
            ZoneState::ImpOpen => 2,
            ZoneState::ExpOpen => 3,
            ZoneState::Closed => 4,
            ZoneState::ReadOnly => 0xD,
            ZoneState::Full => 0xE,
            ZoneState::Offline => 0xF,
        }
    }
    #[must_use]
    pub fn from_code(c: u8) -> Option<Self> {
        Some(match c {
            1 => ZoneState::Empty,
            2 => ZoneState::ImpOpen,
            3 => ZoneState::ExpOpen,
            4 => ZoneState::Closed,
            0xD => ZoneState::ReadOnly,
            0xE => ZoneState::Full,
            0xF => ZoneState::Offline,
            _ => return None,
        })
    }
    fn is_open(self) -> bool {
        matches!(self, ZoneState::ImpOpen | ZoneState::ExpOpen)
    }
    fn is_active(self) -> bool {
        self.is_open() || self == ZoneState::Closed
    }
}

#[derive(Clone, Copy, Debug)]
struct Zone {
    state: ZoneState,
    /// Write pointer: blocks from the zone start, 0..=ZNS_ZONE_CAP (a finished zone reports the capacity).
    wp: u64,
    /// Blocks that really hold data (below `wp` only for a zone that was finished early); the rest read as zeros.
    written: u64,
}

/// What the controller hands to the next power cycle.  Nothing: the zones are on the flash and are recovered from it (`persist.rs`).
#[derive(Debug)]
pub struct ZnsPersist;

pub struct ZnsState {
    zones: RefCell<[Zone; ZNS_ZONES]>,
    store: persist::Store,
    host_buf: Cell<Option<u64>>,
    /// Zone random write areas (volatile: lost with power, committed blocks are on the flash).
    zrwa: RefCell<[Option<Zrwa>; ZNS_ZONES]>,
    /// Per controller: the zones whose descriptor changed without that controller's command causing it (Changed Zone List, log page BFh).
    zcl: [Cell<u64>; MAX_CONTROLLERS],
    /// The zoned namespace the host helpers address (`zns_select`); `None` = the lowest-numbered one.
    host_ns: Cell<Option<u32>>,
}

impl core::fmt::Debug for ZnsState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("ZnsState").finish_non_exhaustive()
    }
}
const _: () = assert!(ZNS_ZONES <= 64);

/// The write window of one zone: block `i` is zone block `wp + i`; `mask` bit `i` says the block was written.  The extra `ZNS_ZRWAFG` blocks are the
/// implicit flush region.
struct Zrwa {
    data: alloc::vec::Vec<u8>,
    mask: u64,
}

impl Zrwa {
    fn new() -> Self {
        Zrwa { data: alloc::vec![0u8; (ZNS_ZRWAS + ZNS_ZRWAFG) as usize * PAGE_SIZE], mask: 0 }
    }
    /// Drop the first `k` blocks (they were committed).
    fn advance(&mut self, k: u64) {
        let k = k as usize;
        self.data.copy_within(k * PAGE_SIZE.., 0);
        let n = self.data.len();
        self.data[n - k * PAGE_SIZE..].fill(0);
        self.mask >>= k;
    }
}

impl Default for ZnsState {
    fn default() -> Self {
        Self::new()
    }
}

impl ZnsState {
    #[must_use]
    pub fn new() -> Self {
        ZnsState {
            zones: RefCell::new([Zone { state: ZoneState::Empty, wp: 0, written: 0 }; ZNS_ZONES]),
            store: persist::Store::new(),
            host_buf: Cell::new(None),
            zrwa: RefCell::new(core::array::from_fn(|_| None)),
            zcl: core::array::from_fn(|_| Cell::new(0)),
            host_ns: Cell::new(None),
        }
    }

    /// Power loss: open zones are closed (or empty if nothing was written).
    /// Zones that have a write window: (zone, write pointer, blocks written inside the window, window size in blocks).
    pub fn zrwa_view(&self) -> alloc::vec::Vec<(usize, u64, u32, u32)> {
        let zs = self.zones.borrow();
        let zr = self.zrwa.borrow();
        zr.iter().enumerate().filter_map(|(i, w)| w.as_ref().map(|w| (i, zs[i].wp, w.mask.count_ones(), (ZNS_ZRWAS + ZNS_ZRWAFG) as u32))).collect()
    }

    /// (state, blocks written) of every zone, in zone order.
    pub fn snapshot(&self) -> [(ZoneState, u64); ZNS_ZONES] {
        let zs = self.zones.borrow();
        core::array::from_fn(|i| (zs[i].state, zs[i].wp))
    }

    /// The state of every zone.
    pub(crate) fn states(&self) -> [ZoneState; ZNS_ZONES] {
        let zs = self.zones.borrow();
        core::array::from_fn(|i| zs[i].state)
    }

    /// Controller `ix` has changed zones to report.
    pub(crate) fn zcl_any(&self, ix: usize) -> bool {
        self.zcl[ix].get() != 0
    }

    /// The zones controller `ix` has to report (bit z = zone z), without clearing.
    pub fn zcl_mask(&self, ix: usize) -> u64 {
        self.zcl.get(ix).map_or(0, Cell::get)
    }

    /// The FTL logical block that holds block `p` of zone `z`.
    pub fn zone_lba(&self, z: usize, p: u64) -> u32 {
        data_lba(z, p)
    }

    /// Forget the changed zones of the namespace with zones `r` for controller `ix`.
    pub(crate) fn zcl_clear(&self, ix: usize, r: Option<ZoneRun>) {
        let m = r.map_or(0, run_mask);
        self.zcl[ix].set(self.zcl[ix].get() & !m);
    }

    /// The Changed Zone List log page for controller `ix`: bytes 1:0 the number of zone identifiers (FFFFh = more than fit, no list), bytes 7:2
    /// reserved, then the ZSLBAs (8 bytes each, at most 511), lowest zone first.  Reading does not clear it (`zcl_clear` does).
    /// Only the zones of the namespace with zones `r`, at their namespace-relative ZSLBAs.
    pub(crate) fn zcl_into(&self, ix: usize, r: Option<ZoneRun>, out: &mut [u8]) -> usize {
        out[..4096].fill(0);
        let Some(r) = r else { return 4096 };
        let m = self.zcl[ix].get() & run_mask(r);
        let n = m.count_ones() as usize;
        if n > 511 {
            out[..2].copy_from_slice(&0xFFFFu16.to_le_bytes());
            return 4096;
        }
        out[..2].copy_from_slice(&(n as u16).to_le_bytes());
        for (k, z) in r.range().filter(|z| m >> z & 1 != 0).enumerate() {
            put_u64(out, 8 + k * 8, (z - r.first as usize) as u64 * ZNS_ZONE_SIZE);
        }
        4096
    }

    pub fn into_persist(self) -> ZnsPersist {
        ZnsPersist
    }

    pub fn restore(&self, _p: ZnsPersist) {}

    pub fn mounted(&self) -> bool {
        self.store.mounted.get()
    }

    /// Blocks written in the zones `r` (a namespace's NUSE).
    pub fn blocks_written(&self, r: ZoneRun) -> u64 {
        self.zones.borrow()[r.range()].iter().map(|z| z.wp).sum()
    }
}

/// The Changed Zone List bits of the zones `r`.
fn run_mask(r: ZoneRun) -> u64 {
    r.range().fold(0, |m, z| m | 1 << z)
}

/// Write block `p` of zone `z`: to the zone's die with the zone-to-die mapping, anywhere (striped) without it.
async fn zone_write(g: &mut crate::media::SealedMedia, z: usize, p: u64, data: &[u8]) -> Result<(), crate::ftl::FtlError> {
    if ZNS_DIE_MAP {
        g.write_die(data_lba(z, p), data, zns_zone_die(z)).await
    } else {
        g.write(data_lba(z, p), data).await
    }
}

// ---------------------------------------------------------------------------
// Wire formats (pure)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct ZoneDesc {
    /// Zone type: 2 = sequential write required.
    pub zt: u8,
    pub state: ZoneState,
    pub za: u8,
    pub zai: u8,
    pub zcap: u64,
    pub zslba: u64,
    /// `u64::MAX` when the write pointer is invalid (Full and Offline zones).
    pub wp: u64,
}

fn desc_bytes(d: &ZoneDesc) -> [u8; 64] {
    let mut b = [0u8; 64];
    b[0] = d.zt & 0xF;
    b[1] = d.state.code() << 4;
    b[2] = d.za;
    b[3] = d.zai;
    b[8..16].copy_from_slice(&d.zcap.to_le_bytes());
    b[16..24].copy_from_slice(&d.zslba.to_le_bytes());
    b[24..32].copy_from_slice(&d.wp.to_le_bytes());
    b
}

#[cfg(feature = "host")]
/// Report Zones data: 64-byte header (NZ in bytes 7:0), then 64-byte descriptors.
#[must_use]
pub fn build_zone_report(nz: u64, descs: &[ZoneDesc]) -> Vec<u8> {
    let mut b = alloc::vec![0u8; 64];
    b[0..8].copy_from_slice(&nz.to_le_bytes());
    for d in descs {
        b.extend_from_slice(&desc_bytes(d));
    }
    b
}

#[cfg(feature = "host")]
/// `(NZ, descriptors present in the buffer)`.
#[must_use]
pub fn parse_zone_report(b: &[u8]) -> (u64, Vec<ZoneDesc>) {
    let nz = get_u64(b, 0);
    let n = b.len().saturating_sub(64) / 64;
    let v = (0..n.min(nz as usize))
        .map(|i| {
            let o = 64 + 64 * i;
            ZoneDesc {
                zt: b[o] & 0xF,
                state: ZoneState::from_code(b[o + 1] >> 4).unwrap_or(ZoneState::Offline),
                za: b[o + 2],
                zai: b[o + 3],
                zcap: get_u64(b, o + 8),
                zslba: get_u64(b, o + 16),
                wp: get_u64(b, o + 24),
            }
        })
        .collect();
    (nz, v)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ZnsIdNs {
    pub zoc: u16,
    pub ozcs: u16,
    /// ZRWA: zones that can have one, window size and flush granularity (blocks).  Byte positions assumed.
    pub numzrwa: u32,
    pub zrwas: u32,
    pub zrwafg: u32,
    /// Max active / open resources (0's based; FFFFFFFFh = no limit).
    pub mar: u32,
    pub mor: u32,
    /// LBA format extension 0: zone size (blocks) and descriptor extension size (64-byte units).
    pub zsze: u64,
    pub zdes: u8,
}

#[cfg(feature = "host")]
/// I/O command set specific Identify Namespace (CNS 05h, CSI 02h).
#[must_use]
pub fn build_zns_identify_namespace() -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_zns_identify_namespace(&mut v);
    v
}

/// build_zns_identify_namespace into `out` (zero filled, at least 4096 bytes).
pub fn write_zns_identify_namespace(out: &mut [u8]) {
    let b = &mut out[..4096];
    put_u16(b, 0, 0); // ZOC: no variable capacity, no zone active excursions
    put_u16(b, 2, 1 << 1); // OZCS: reads must not cross zone boundaries (bit 0 = 0), ZRWASUP (bit 1)
    put_u32(b, 28, ZNS_MAX_ZRWA as u32); // NUMZRWA (position assumed)
    put_u32(b, 32, ZNS_ZRWAS as u32); // ZRWAS (assumed)
    put_u32(b, 36, ZNS_ZRWAFG as u32); // ZRWAFG (assumed)
    put_u32(b, 4, ZNS_MAX_ACTIVE as u32 - 1); // MAR
    put_u32(b, 8, ZNS_MAX_OPEN as u32 - 1); // MOR
    put_u64(b, 2816, ZNS_ZONE_SIZE); // LBAFE0.ZSZE
    b[2824] = 0; // LBAFE0.ZDES
}


#[cfg(feature = "host")]
#[must_use]
pub fn parse_zns_identify_namespace(b: &[u8]) -> ZnsIdNs {
    ZnsIdNs {
        zoc: get_u16(b, 0),
        ozcs: get_u16(b, 2),
        numzrwa: get_u32(b, 28),
        zrwas: get_u32(b, 32),
        zrwafg: get_u32(b, 36),
        mar: get_u32(b, 4),
        mor: get_u32(b, 8),
        zsze: get_u64(b, 2816),
        zdes: b[2824],
    }
}

#[cfg(feature = "host")]
/// I/O command set specific Identify Controller (CNS 06h, CSI 02h): ZASL and version.
#[must_use]
pub fn build_zns_identify_controller() -> Vec<u8> {
    let mut v = alloc::vec![0u8; 4096];
    write_zns_identify_controller(&mut v);
    v
}

/// build_zns_identify_controller into `out` (zero filled, at least 4096 bytes).
pub fn write_zns_identify_controller(out: &mut [u8]) {
    let b = &mut out[..4096];
    b[0] = ZNS_ZASL_LOG2;
    put_u32(b, 32, 0x0001_0200); // VER 1.2.0
}


#[cfg(feature = "host")]
#[must_use]
pub fn parse_zns_identify_controller(b: &[u8]) -> (u8, u32) {
    (b[0], get_u32(b, 32))
}

/// Identify Namespace (CNS 00h) of the zoned namespace: the NVM command set structure with the zoned size, capacity and
/// usage, written into the zeroed page `b`.
pub fn write_zns_nvm_identify(ver: NvmeVersion, nguid: &[u8], nuse: u64, zones: u32, b: &mut [u8]) {
    write_identify_ns(ver, LOGICAL_BLOCKS as u64, LOGICAL_BLOCKS as u64, nuse, nguid, true, b);
    put_u64(b, 0, u64::from(zones) * ZNS_ZONE_SIZE);
    put_u64(b, 8, u64::from(zones) * ZNS_ZONE_CAP);
    put_str(b, 104, 16, b"SSDEMU-NS5");
}

/// Zone Management Send CDW13 for `zsa` (optionally Select All).
#[must_use]
pub fn zsend_cdw13(zsa: u8, all: bool) -> u32 {
    u32::from(zsa) | if all { ZSA_SELECT_ALL } else { 0 }
}

// ---------------------------------------------------------------------------
// Zone state machine (pure over the zone table)
// ---------------------------------------------------------------------------

fn counts(zs: &[Zone]) -> (usize, usize) {
    (zs.iter().filter(|z| z.state.is_active()).count(), zs.iter().filter(|z| z.state.is_open()).count())
}

/// Make the resources for opening zone `z` (Empty or Closed) available.  When
/// the open limit is hit, an *implicitly* open zone is closed to make room.
fn acquire_open(zs: &mut [Zone], z: usize) -> Result<(), NvmeStatus> {
    let (active, open) = counts(zs);
    if zs[z].state == ZoneState::Empty && active >= ZNS_MAX_ACTIVE {
        return Err(NvmeStatus::TOO_MANY_ACTIVE_ZONES);
    }
    if open >= ZNS_MAX_OPEN {
        match zs.iter().position(|x| x.state == ZoneState::ImpOpen) {
            Some(i) => zs[i].state = ZoneState::Closed,
            None => return Err(NvmeStatus::TOO_MANY_OPEN_ZONES),
        }
    }
    Ok(())
}

fn state_error(s: ZoneState) -> Option<NvmeStatus> {
    match s {
        ZoneState::Full => Some(NvmeStatus::ZONE_IS_FULL),
        ZoneState::ReadOnly => Some(NvmeStatus::ZONE_IS_READ_ONLY),
        ZoneState::Offline => Some(NvmeStatus::ZONE_IS_OFFLINE),
        _ => None,
    }
}

/// One zone management action on zone `z`; returns whether it needed an erase.
fn zone_action(zs: &mut [Zone], z: usize, zsa: u8) -> Result<bool, NvmeStatus> {
    use ZoneState::*;
    let st = zs[z].state;
    let ro_off = |st| match st {
        ReadOnly => Some(NvmeStatus::ZONE_IS_READ_ONLY),
        Offline => Some(NvmeStatus::ZONE_IS_OFFLINE),
        _ => None,
    };
    match zsa {
        ZSA_CLOSE => {
            if let Some(e) = ro_off(st) {
                return Err(e);
            }
            match st {
                ImpOpen | ExpOpen => zs[z].state = Closed,
                Closed => {}
                _ => return Err(NvmeStatus::INVALID_ZONE_STATE_TRANSITION), // Empty, Full
            }
            Ok(false)
        }
        ZSA_FINISH => {
            if let Some(e) = ro_off(st) {
                return Err(e);
            }
            if st != Full {
                zs[z] = Zone { state: Full, wp: ZNS_ZONE_CAP, written: zs[z].written };
            }
            Ok(false)
        }
        ZSA_OPEN => {
            if let Some(e) = ro_off(st) {
                return Err(e);
            }
            match st {
                Empty | Closed => {
                    acquire_open(zs, z)?;
                    zs[z].state = ExpOpen;
                }
                ImpOpen => zs[z].state = ExpOpen,
                ExpOpen => {}
                _ => return Err(NvmeStatus::INVALID_ZONE_STATE_TRANSITION), // Full
            }
            Ok(false)
        }
        ZSA_RESET => {
            if let Some(e) = ro_off(st) {
                return Err(e);
            }
            if st == Empty {
                return Ok(false);
            }
            zs[z] = Zone { state: Empty, wp: 0, written: 0 };
            Ok(true) // the caller trims the zone's blocks
        }
        ZSA_OFFLINE => match st {
            ReadOnly => {
                zs[z].state = Offline;
                Ok(false)
            }
            Offline => Ok(false),
            _ => Err(NvmeStatus::INVALID_ZONE_STATE_TRANSITION),
        },
        _ => Err(NvmeStatus::INVALID_FIELD),
    }
}

/// Is zone state `st` one that "Select All" applies to for `zsa`?
fn select_all_eligible(zsa: u8, st: ZoneState) -> bool {
    use ZoneState::*;
    match zsa {
        ZSA_CLOSE => matches!(st, ImpOpen | ExpOpen),
        ZSA_FINISH => matches!(st, ImpOpen | ExpOpen | Closed),
        ZSA_OPEN => st == Closed,
        ZSA_RESET => matches!(st, ImpOpen | ExpOpen | Closed | Full),
        ZSA_OFFLINE => st == ReadOnly,
        _ => false,
    }
}

fn zone_desc(z: &Zone, idx: usize, zrwav: bool) -> ZoneDesc {
    ZoneDesc {
        zt: 2,
        state: z.state,
        za: if zrwav { ZA_ZRWAV } else { 0 },
        zai: 0,
        zcap: ZNS_ZONE_CAP,
        zslba: idx as u64 * ZNS_ZONE_SIZE,
        wp: match z.state {
            ZoneState::Full | ZoneState::Offline => u64::MAX,
            _ => idx as u64 * ZNS_ZONE_SIZE + z.wp,
        },
    }
}

fn filter_matches(zras: u8, st: ZoneState) -> bool {
    match zras {
        ZRAS_ALL => true,
        ZRAS_EMPTY => st == ZoneState::Empty,
        ZRAS_IMP_OPEN => st == ZoneState::ImpOpen,
        ZRAS_EXP_OPEN => st == ZoneState::ExpOpen,
        ZRAS_CLOSED => st == ZoneState::Closed,
        ZRAS_FULL => st == ZoneState::Full,
        ZRAS_READ_ONLY => st == ZoneState::ReadOnly,
        ZRAS_OFFLINE => st == ZoneState::Offline,
        _ => false, // ZRAS_ATTRIBUTES: no zone ever has RZR / FZR / ZFC set here
    }
}

// ---------------------------------------------------------------------------
// Controller side
// ---------------------------------------------------------------------------

use crate::controller::fw::{fail, IoRes};


impl Ssd {
    pub(crate) fn zns_identify_ns(&self, nsid: u32, b: &mut [u8]) {
        let Some(r) = self.ns.zones_of(nsid) else { return };
        let name = crate::ns::ns_name(nsid, self.ns.gen_of(nsid));
        write_zns_nvm_identify(self.nvme.version, &name, self.nvme.zns.blocks_written(r), r.count, b);
    }

    /// Entry point for every command addressed to a zoned namespace: its LBAs and zone numbers are relative to its own zones.
    pub(crate) async fn do_zns(&self, id: usize, sqe: &Sqe) -> IoRes {
        let Some(zr) = self.ns.zones_of(sqe.nsid) else { return fail(NvmeStatus::INVALID_NAMESPACE) };
        self.zns_mount().await; // normally done at start-up; a no-op then
        let before = self.nvme.zns.states();
        let r = self.do_zns_cmd(id, sqe, zr).await;
        self.zns_note(&before, Some(self.cix)); // the other controllers hear of the zones this command changed
        r
    }

    /// Zones whose state differs from `before` go on the Changed Zone List of every controller but `except`, and those controllers are woken to
    /// raise Zone Descriptor Changed.
    fn zns_note(&self, before: &[ZoneState; ZNS_ZONES], except: Option<usize>) {
        let now = self.nvme.zns.states();
        let mut m = 0u64;
        for z in 0..ZNS_ZONES {
            if before[z] != now[z] {
                m |= 1 << z;
            }
        }
        if m == 0 {
            return;
        }
        for ix in (0..MAX_CONTROLLERS).filter(|&i| self.sub.present(i) && Some(i) != except) {
            self.nvme.zns.zcl[ix].set(self.nvme.zns.zcl[ix].get() | m);
            self.sub.kick[ix].signal(());
        }
    }

    async fn do_zns_cmd(&self, id: usize, sqe: &Sqe, r: ZoneRun) -> IoRes {
        match sqe.op {
            Op::Flush => (Status::Success, 0, 0),
            Op::Read => self.fw_zns_read(id, sqe, r).await,
            Op::Write => self.fw_zns_write(id, sqe, false, r).await,
            Op::ZoneAppend => self.fw_zns_write(id, sqe, true, r).await,
            Op::ZoneSend => self.fw_zns_send(sqe, r).await,
            Op::ZoneRecv => self.fw_zns_recv(id, sqe, r).await,
            _ => fail(NvmeStatus::INVALID_OPCODE), // Dataset Management etc.
        }
    }

    #[allow(clippy::await_holding_refcell_ref)] // bounce page / zone table borrowed across flash awaits: the caller or this function holds `Store::lock`
    async fn fw_zns_read(&self, id: usize, sqe: &Sqe, r: ZoneRun) -> IoRes {
        let (slba, n) = (sqe.lba, u64::from(sqe.nblocks));
        if n == 0 || n > MAX_XFER_BLOCKS as u64 {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        if !crate::nvmcmd::lba_range_ok(slba, n, r.blocks()) {
            return fail(NvmeStatus::LBA_OUT_OF_RANGE);
        }
        let (z0, z1) = ((slba / ZNS_ZONE_SIZE) as usize, ((slba + n - 1) / ZNS_ZONE_SIZE) as usize);
        if z0 != z1 {
            return fail(NvmeStatus::ZONE_BOUNDARY_ERROR); // OZCS.RAZB = 0
        }
        let (z0, zslba) = (r.first as usize + z0, z0 as u64 * ZNS_ZONE_SIZE); // its index in the zone table, its first LBA
        {
            let zs = self.nvme.zns.zones.borrow();
            if zs[z0].state == ZoneState::Offline {
                return fail(NvmeStatus::ZONE_IS_OFFLINE);
            }
        }
        let len = n as usize * PAGE_SIZE;
        let zns = &self.nvme.zns;
        let _w = zns.store.lock.lock().await;
        let written = zns.zones.borrow()[z0].written;
        {
            // blocks at or beyond the end of the data were never written: they read as zeros; the others come from the flash
            let mut g = self.ftl.lock().await;
            let o = self.buf_off(id);
            for i in 0..n {
                let p = slba + i - zslba;
                let dst = o + i as usize * PAGE_SIZE;
                if p < written {
                    let mut b = zns.store.bounce.borrow_mut();
                    if g.read(data_lba(z0, p), &mut b).await.is_err() {
                        return fail(NvmeStatus::UNRECOVERED_READ);
                    }
                    self.mem.borrow_mut().dev[dst..dst + PAGE_SIZE].copy_from_slice(&b);
                } else {
                    let zs = zns.zones.borrow();
                    let zr = zns.zrwa.borrow();
                    let hit = match zr[z0].as_ref() {
                        Some(w) if zs[z0].state == ZoneState::ExpOpen && p >= zs[z0].wp && p - zs[z0].wp < ZNS_ZRWAS + ZNS_ZRWAFG => {
                            let ix = (p - zs[z0].wp) as usize;
                            (w.mask >> ix & 1 == 1).then(|| &w.data[ix * PAGE_SIZE..(ix + 1) * PAGE_SIZE])
                        }
                        _ => None,
                    };
                    match hit {
                        Some(s) => self.mem.borrow_mut().dev[dst..dst + PAGE_SIZE].copy_from_slice(s),
                        None => self.mem.borrow_mut().dev[dst..dst + PAGE_SIZE].fill(0),
                    }
                }
            }
        }
        if let Err(s) = self.dma_out(id, sqe, len).await {
                return (s, 0, 0);
        }
        (Status::Success, 0, 0)
    }

    /// Write (at the write pointer) or Zone Append (anywhere in the zone: the
    /// controller picks the address and returns it in DW0-1).
    #[allow(clippy::await_holding_refcell_ref)] // bounce page / zone table borrowed across flash awaits: the caller or this function holds `Store::lock`
    async fn fw_zns_write(&self, id: usize, sqe: &Sqe, append: bool, r: ZoneRun) -> IoRes {
        let c = &sqe.cdw;
        let (slba, n) = if append {
            (u64::from(c[10]) | (u64::from(c[11]) << 32), u64::from(c[12] & 0xFFFF) + 1)
        } else {
            (sqe.lba, u64::from(sqe.nblocks))
        };
        let max = if append { 1u64 << ZNS_ZASL_LOG2 } else { MAX_XFER_BLOCKS as u64 };
        if n == 0 || n > max {
            return fail(NvmeStatus::INVALID_FIELD); // includes exceeding ZASL
        }
        if slba >= r.blocks() {
            return fail(NvmeStatus::LBA_OUT_OF_RANGE);
        }
        let len = n as usize * PAGE_SIZE;
        if let Err(s) = self.dma_in(id, sqe, len).await {
                return (s, 0, 0);
        }
        // ---- one command at a time on the flash; validate and commit the zone state in one synchronous step, then program
        let zns = &self.nvme.zns;
        let _w = zns.store.lock.lock().await;
        let mut zs = zns.zones.borrow_mut();
        let z = (slba / ZNS_ZONE_SIZE) as usize;
        let zslba = z as u64 * ZNS_ZONE_SIZE;
        let z = r.first as usize + z; // its index in the zone table
        if let Some(e) = state_error(zs[z].state) {
            return fail(e);
        }
        let has_zrwa = zs[z].state == ZoneState::ExpOpen && zns.zrwa.borrow()[z].is_some();
        if has_zrwa {
            drop(zs);
            if append {
                return fail(NvmeStatus::INVALID_FIELD); // Zone Append is not allowed in a zone with a ZRWA
            }
            return self.zrwa_write(id, z, zslba, slba, n).await;
        }
        let at = if append {
            if slba != zslba {
                return fail(NvmeStatus::INVALID_FIELD); // ZSLBA must be the zone's first LBA
            }
            zs[z].wp
        } else {
            if slba + n > zslba + ZNS_ZONE_SIZE || slba - zslba + n > ZNS_ZONE_CAP {
                return fail(NvmeStatus::ZONE_BOUNDARY_ERROR);
            }
            if slba - zslba != zs[z].wp {
                return fail(NvmeStatus::ZONE_INVALID_WRITE);
            }
            slba - zslba
        };
        if at + n > ZNS_ZONE_CAP {
            return fail(NvmeStatus::ZONE_BOUNDARY_ERROR);
        }
        if matches!(zs[z].state, ZoneState::Empty | ZoneState::Closed) {
            if let Err(e) = acquire_open(&mut zs[r.range()], z - r.first as usize) {
                return fail(e);
            }
            zs[z].state = ZoneState::ImpOpen;
        }
        zs[z].wp = at + n;
        if zs[z].wp == ZNS_ZONE_CAP {
            zs[z].state = ZoneState::Full;
        }
        drop(zs);
        // the blocks go from the worker's staging buffer to the flash
        let mut g = self.ftl.lock().await;
        let mut failed_at = None;
        for i in 0..n {
            let r = {
                let mut b = zns.store.bounce.borrow_mut();
                let o = self.buf_off(id) + i as usize * PAGE_SIZE;
                b.copy_from_slice(&self.mem.borrow().dev[o..o + PAGE_SIZE]);
                zone_write(&mut g, z, at + i, &b).await
            };
            match r {
                Ok(()) => {}
                Err(_) => {
                    failed_at = Some(i);
                    break;
                }
            }
        }
        if let Some(i) = failed_at {
            // a program that could not be made: the zone can still be read but not written any more
            let mut zs = zns.zones.borrow_mut();
            zs[z] = Zone { state: ZoneState::ReadOnly, wp: at + i, written: at + i };
            drop(zs);
            let _ = self.zns_sync_table(&mut g).await;
            return fail(NvmeStatus::WRITE_FAULT);
        }
        zns.zones.borrow_mut()[z].written = at + n;
        // a zone that filled up on this write changes no sticky state; the table is only written when one does
        if self.zns_sync_table(&mut g).await.is_err() {
            return fail(NvmeStatus::WRITE_FAULT);
        }
        drop(g);
        (Status::Success, 0, if append { zslba + at } else { 0 })
    }

    /// Write into the ZRWA of zone `z` (the store lock is held by the caller): blocks land in the RAM window; a write past the window flushes the oldest
    /// blocks to the flash first (implicit flush, in units of `ZNS_ZRWAFG`).
    async fn zrwa_write(&self, id: usize, z: usize, zslba: u64, slba: u64, n: u64) -> IoRes {
        let zns = &self.nvme.zns;
        let off = slba - zslba;
        if slba + n > zslba + ZNS_ZONE_SIZE || off + n > ZNS_ZONE_CAP {
            return fail(NvmeStatus::ZONE_BOUNDARY_ERROR);
        }
        let wp = zns.zones.borrow()[z].wp;
        if off < wp || off + n > wp + ZNS_ZRWAS + ZNS_ZRWAFG {
            return fail(NvmeStatus::ZONE_INVALID_WRITE);
        }
        let end = off + n;
        let k = if end > wp + ZNS_ZRWAS { ((end - wp - ZNS_ZRWAS).div_ceil(ZNS_ZRWAFG) * ZNS_ZRWAFG).min(ZNS_ZONE_CAP - wp) } else { 0 };
        {
            let mut zr = zns.zrwa.borrow_mut();
            let w = zr[z].as_mut().expect("the caller checked that the zone has a ZRWA");
            let m = self.mem.borrow();
            for i in 0..n as usize {
                let ix = (off - wp) as usize + i;
                let s = self.buf_off(id) + i * PAGE_SIZE;
                w.data[ix * PAGE_SIZE..(ix + 1) * PAGE_SIZE].copy_from_slice(&m.dev[s..s + PAGE_SIZE]);
                w.mask |= 1 << ix;
            }
        }
        if k > 0 {
            if let Err(e) = self.zrwa_commit(z, k).await {
                return fail(e);
            }
        }
        (Status::Success, 0, 0)
    }

    /// Move the first `k` blocks of the ZRWA of zone `z` to the flash and advance the write pointer (unwritten blocks of the range become zeros).
    /// The store lock is held by the caller.
    #[allow(clippy::await_holding_refcell_ref)] // bounce page / zone table borrowed across flash awaits: the caller or this function holds `Store::lock`
    async fn zrwa_commit(&self, z: usize, k: u64) -> Result<(), NvmeStatus> {
        let zns = &self.nvme.zns;
        let wp0 = zns.zones.borrow()[z].wp;
        {
            let mut zs = zns.zones.borrow_mut();
            zs[z].wp = wp0 + k;
            if zs[z].wp == ZNS_ZONE_CAP {
                zs[z].state = ZoneState::Full;
            }
        }
        let mut g = self.ftl.lock().await;
        for i in 0..k {
            let mut b = zns.store.bounce.borrow_mut();
            {
                let zr = zns.zrwa.borrow();
                let w = zr[z].as_ref().expect("every caller checks that the zone has a ZRWA");
                let (o, e) = (i as usize * PAGE_SIZE, (i as usize + 1) * PAGE_SIZE);
                if w.mask >> i & 1 == 1 {
                    b.copy_from_slice(&w.data[o..e]);
                } else {
                    b.fill(0);
                }
            }
            if zone_write(&mut g, z, wp0 + i, &b).await.is_err() {
                drop(b);
                zns.zones.borrow_mut()[z] = Zone { state: ZoneState::ReadOnly, wp: wp0 + i, written: wp0 + i };
                zns.zrwa.borrow_mut()[z] = None;
                let _ = self.zns_sync_table(&mut g).await;
                return Err(NvmeStatus::WRITE_FAULT);
            }
        }
        {
            let mut zs = zns.zones.borrow_mut();
            zs[z].written = wp0 + k;
            let full = zs[z].state == ZoneState::Full;
            let mut zr = zns.zrwa.borrow_mut();
            if full {
                zr[z] = None; // a full zone has no ZRWA
            } else if let Some(w) = zr[z].as_mut() {
                w.advance(k);
            }
        }
        self.zns_sync_table(&mut g).await.map_err(|_| NvmeStatus::WRITE_FAULT)
    }

    /// Zone Management Send.
    async fn fw_zns_send(&self, sqe: &Sqe, r: ZoneRun) -> IoRes {
        let c = &sqe.cdw;
        let slba = u64::from(c[10]) | (u64::from(c[11]) << 32);
        let zsa = (c[13] & 0xFF) as u8;
        let all = c[13] & ZSA_SELECT_ALL != 0;
        if !(ZSA_CLOSE..=ZSA_OFFLINE).contains(&zsa) && zsa != ZSA_FLUSH_ZRWA {
            // Set Zone Descriptor Extension needs ZDES > 0
            return fail(NvmeStatus::INVALID_FIELD);
        }
        let zrwaa = c[13] & ZSA_ZRWAA != 0;
        if (zrwaa && (zsa != ZSA_OPEN || all)) || c[13] >> 24 != 0 || (zsa == ZSA_FLUSH_ZRWA && all) {
            return fail(NvmeStatus::INVALID_FIELD); // ZRWA allocate only with a single Open / reserved bits
        }
        let zns = &self.nvme.zns;
        let _w = zns.store.lock.lock().await;
        if !all {
            if slba >= r.blocks() {
                return fail(NvmeStatus::LBA_OUT_OF_RANGE);
            }
            if zsa != ZSA_FLUSH_ZRWA && slba % ZNS_ZONE_SIZE != 0 {
                return fail(NvmeStatus::INVALID_FIELD);
            }
        }
        let zone0 = r.first as usize + (slba.min(r.blocks()) / ZNS_ZONE_SIZE) as usize; // in the zone table (used without Select All only)
        // ---- ZRWA: explicit flush, allocate, and what happens to the window when its zone changes state
        if zsa == ZSA_FLUSH_ZRWA {
            // SLBA = the zone block that becomes the write pointer (assumed encoding)
            let (wp, ok) = {
                let zs = zns.zones.borrow();
                (zs[zone0].wp, zs[zone0].state == ZoneState::ExpOpen && zns.zrwa.borrow()[zone0].is_some())
            };
            if !ok {
                return fail(NvmeStatus::INVALID_ZONE_STATE_TRANSITION);
            }
            let to = slba % ZNS_ZONE_SIZE;
            if to <= wp || to - wp > ZNS_ZRWAS || to > ZNS_ZONE_CAP || (!(to - wp).is_multiple_of(ZNS_ZRWAFG) && to != ZNS_ZONE_CAP) {
                return fail(NvmeStatus::INVALID_FIELD);
            }
            return match self.zrwa_commit(zone0, to - wp).await {
                Ok(()) => (Status::Success, 0, 0),
                Err(e) => fail(e),
            };
        }
        if zrwaa {
            let (st, have, n) = {
                let zs = zns.zones.borrow();
                let zr = zns.zrwa.borrow();
                (zs[zone0].state, zr[zone0].is_some(), zr[r.range()].iter().filter(|x| x.is_some()).count())
            };
            if !matches!(st, ZoneState::Empty | ZoneState::Closed | ZoneState::ExpOpen) {
                return fail(state_error(st).unwrap_or(NvmeStatus::INVALID_ZONE_STATE_TRANSITION));
            }
            if st == ZoneState::ExpOpen && !have {
                return fail(NvmeStatus::INVALID_ZONE_STATE_TRANSITION); // a ZRWA can only be allocated when the zone is opened
            }
            if !have && n >= ZNS_MAX_ZRWA {
                return fail(NvmeStatus::TOO_MANY_OPEN_ZONES); // status for "no ZRWA resources" assumed
            }
        }
        if matches!(zsa, ZSA_CLOSE | ZSA_FINISH | ZSA_RESET | ZSA_OFFLINE) {
            for zz in r.range() {
                if (!all && zz != zone0) || zns.zrwa.borrow()[zz].is_none() {
                    continue;
                }
                let (st, wp) = {
                    let zs = zns.zones.borrow();
                    (zs[zz].state, zs[zz].wp)
                };
                let top = zns.zrwa.borrow()[zz].as_ref().map_or(0, |w| 64 - u64::from(w.mask.leading_zeros()));
                if st == ZoneState::ExpOpen && matches!(zsa, ZSA_CLOSE | ZSA_FINISH) && top > 0 {
                    // Close and Finish commit what was written (rounded up to the flush granularity)
                    let k = (top.div_ceil(ZNS_ZRWAFG) * ZNS_ZRWAFG).min(ZNS_ZONE_CAP - wp);
                    if let Err(e) = self.zrwa_commit(zz, k).await {
                        return fail(e);
                    }
                }
                if st != ZoneState::ExpOpen || matches!(zsa, ZSA_CLOSE | ZSA_FINISH | ZSA_RESET | ZSA_OFFLINE) {
                    zns.zrwa.borrow_mut()[zz] = None;
                }
            }
        }
        let mut erase = 0u64; // zones to trim (bit per zone)
        {
            let mut zs = zns.zones.borrow_mut();
            let first = r.first as usize;
            if all {
                for z in r.range() {
                    if select_all_eligible(zsa, zs[z].state) {
                        match zone_action(&mut zs[r.range()], z - first, zsa) {
                            Ok(e) => erase |= u64::from(e) << z,
                            Err(e) => return fail(e),
                        }
                    }
                }
            } else {
                if slba >= r.blocks() {
                    return fail(NvmeStatus::LBA_OUT_OF_RANGE);
                }
                if slba % ZNS_ZONE_SIZE != 0 {
                    return fail(NvmeStatus::INVALID_FIELD); // SLBA must be a zone start
                }
                let z = first + (slba / ZNS_ZONE_SIZE) as usize;
                match zone_action(&mut zs[r.range()], z - first, zsa) {
                    Ok(e) => erase |= u64::from(e) << z,
                    Err(e) => return fail(e),
                }
                if zrwaa && zsa == ZSA_OPEN {
                    let mut zr = zns.zrwa.borrow_mut();
                    if zr[z].is_none() {
                        zr[z] = Some(Zrwa::new());
                    }
                }
            }
        }
        // Reset trims the zone and the trims are durable before the command completes; sticky states (Finish, Offline) go into the zone table
        let mut g = self.ftl.lock().await;
        if erase != 0 {
            for z in 0..ZNS_ZONES {
                if erase >> z & 1 != 0 {
                    self.zns_trim_zone(&mut g, z);
                }
            }
            if g.flush_meta().await.is_err() {
                return fail(NvmeStatus::WRITE_FAULT);
            }
        }
        if self.zns_sync_table(&mut g).await.is_err() {
            return fail(NvmeStatus::WRITE_FAULT);
        }
        drop(g);
        (Status::Success, 0, 0)
    }

    /// Zone Management Receive: Report Zones.
    async fn fw_zns_recv(&self, id: usize, sqe: &Sqe, r: ZoneRun) -> IoRes {
        let c = &sqe.cdw;
        let slba = u64::from(c[10]) | (u64::from(c[11]) << 32);
        let bytes = ((u64::from(c[12]) + 1) * 4).min(SLM_MAX_XFER as u64) as usize;
        let zra = (c[13] & 0xFF) as u8;
        let zras = ((c[13] >> 8) & 0xFF) as u8;
        let partial = (c[13] >> 16) & 1 != 0;
        if zra != 0 {
            return fail(NvmeStatus::INVALID_FIELD); // 01h Extended Report needs ZDES > 0
        }
        if zras > ZRAS_OFFLINE && zras != ZRAS_ATTRIBUTES {
            return fail(NvmeStatus::INVALID_FIELD);
        }
        if slba >= r.blocks() {
            return fail(NvmeStatus::LBA_OUT_OF_RANGE);
        }
        let first = (slba / ZNS_ZONE_SIZE) as usize; // the namespace's own zone numbers from here on
        // the report is built in place in the worker's staging buffer: header, then one 64 byte descriptor per zone
        let dlen = {
            let all_zones = self.nvme.zns.zones.borrow();
            let zs = &all_zones[r.range()];
            let matching = |(_, z): &(usize, &Zone)| filter_matches(zras, z.state);
            let total = zs.iter().enumerate().skip(first).filter(matching).count();
            let fit = bytes.saturating_sub(64) / 64;
            let n = total.min(fit);
            let nz = if partial { n } else { total } as u64;
            let len = (64 + 64 * n).min(bytes);
            let o = self.buf_off(id);
            let mut m = self.mem.borrow_mut();
            let out = &mut m.dev[o..o + len];
            out.fill(0);
            let mut head = [0u8; 64];
            head[0..8].copy_from_slice(&nz.to_le_bytes());
            let hn = len.min(64);
            out[..hn].copy_from_slice(&head[..hn]);
            let zr = self.nvme.zns.zrwa.borrow();
            for (k, (i, z)) in zs.iter().enumerate().skip(first).filter(matching).take(n).enumerate() {
                let v = z.state == ZoneState::ExpOpen && zr[r.first as usize + i].is_some();
                out[64 + 64 * k..128 + 64 * k].copy_from_slice(&desc_bytes(&zone_desc(z, i, v)));
            }
            len
        };
        if let Err(s) = self.dma_out(id, sqe, dlen).await {
                return (s, 0, 0);
        }
        (Status::Success, 0, 0)
    }
}

// ---------------------------------------------------------------------------
// Host side API
// ---------------------------------------------------------------------------

impl Ssd {
    fn zns_buf(&self) -> u64 {
        match self.nvme.zns.host_buf.get() {
            Some(a) => a,
            None => {
                let a = self.host_alloc(SLM_MAX_XFER + 4096);
                self.nvme.zns.host_buf.set(Some(a));
                a
            }
        }
    }

    /// The zoned namespace the host helpers address: the one `zns_select` chose, else the lowest-numbered one; Invalid Namespace
    /// when there is none (the host helpers send nothing then).
    fn zns_ns(&self) -> Result<u32, NvmeStatus> {
        self.nvme.zns.host_ns.get().or_else(|| self.zns_nsid()).ok_or(NvmeStatus::INVALID_NAMESPACE)
    }

    /// The Changed Zone List (log page BFh) of the zoned namespace the helpers address: its ZSLBAs, lowest first.  Without `rae`
    /// reading it empties it.
    ///
    /// # Errors
    ///
    /// Invalid Namespace when there is no zoned namespace; the command's status.
    #[cfg(feature = "host")]
    pub async fn zns_changed_zones(&self, rae: bool) -> Result<Vec<u64>, NvmeStatus> {
        let nsid = self.zns_ns()?;
        let buf = self.admin_buf();
        self.host_fill(buf, 4096, 0);
        let c = self.admin(AdminCmd::get_log_page(LID_CHANGED_ZONE_LIST, nsid, buf, 4096, rae, 0)).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let log = self.host_copy_out(buf, 4096);
        let n = usize::from(get_u16(&log, 0));
        Ok((0..n).map(|i| get_u64(&log, 8 + 8 * i)).collect())
    }

    /// Address the host helpers (`zns_write`, `zns_report`, ...) to zoned namespace `nsid`; `None` = the lowest-numbered one.
    pub fn zns_select(&self, nsid: Option<u32>) {
        self.nvme.zns.host_ns.set(nsid);
    }

    /// Raw command to the zoned namespace with LBA / block count (Read, Write) or dwords (zone commands).
    ///
    /// # Errors
    ///
    /// Invalid Namespace when there is no zoned namespace (nothing is sent); Invalid QID when the I/O queue cannot take it.
    pub async fn zns_command(
        &self,
        op: Op,
        lba: u64,
        nblocks: u32,
        cdw: [u32; 16],
        host: u64,
    ) -> Result<Cqe, NvmeStatus> {
        let nsid = self.zns_ns()?;
        loop {
            match self.submit_raw(1, op, nsid, lba, nblocks, host, cdw) {
                Ok(t) => return Ok(self.wait(t).await),
                Err(HostError::QueueFull) => sleep_ns(1000).await,
                Err(_) => return Err(NvmeStatus::INVALID_QID),
            }
        }
    }

    fn zns_status(c: &Cqe) -> Result<u64, NvmeStatus> {
        if c.status == Status::Success { Ok(c.result) } else { Err(c.status.to_nvme()) }
    }

    /// Write whole blocks at `slba` (must be the zone's write pointer).
    pub async fn zns_write(&self, slba: u64, data: &[u8]) -> Result<(), NvmeStatus> {
        if data.is_empty() || !data.len().is_multiple_of(PAGE_SIZE) || data.len() > SLM_MAX_XFER {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let host = self.zns_buf();
        self.host_copy_in(host, data);
        let c = self.zns_command(Op::Write, slba, (data.len() / PAGE_SIZE) as u32, [0; 16], host).await?;
        Self::zns_status(&c).map(|_| ())
    }

    #[cfg(feature = "host")]
    pub async fn zns_read(&self, slba: u64, nblocks: u32) -> Result<Vec<u8>, NvmeStatus> {
        let host = self.zns_buf();
        let len = nblocks as usize * PAGE_SIZE;
        if len > SLM_MAX_XFER {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        self.host_fill(host, len, 0xEE);
        let c = self.zns_command(Op::Read, slba, nblocks, [0; 16], host).await?;
        Self::zns_status(&c)?;
        Ok(self.host_copy_out(host, len))
    }

    /// Zone Append to the zone starting at `zslba`; returns the LBA the data was written at.
    pub async fn zns_append(&self, zslba: u64, data: &[u8]) -> Result<u64, NvmeStatus> {
        if data.is_empty() || !data.len().is_multiple_of(PAGE_SIZE) || data.len() > SLM_MAX_XFER {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let host = self.zns_buf();
        self.host_copy_in(host, data);
        let mut cdw = [0u32; 16];
        cdw[10] = zslba as u32;
        cdw[11] = (zslba >> 32) as u32;
        cdw[12] = (data.len() / PAGE_SIZE - 1) as u32;
        let c = self.zns_command(Op::ZoneAppend, 0, 0, cdw, host).await?;
        Self::zns_status(&c)
    }

    pub async fn zns_flush(&self) -> Result<(), NvmeStatus> {
        let c = self.zns_command(Op::Flush, 0, 0, [0; 16], 0).await?;
        Self::zns_status(&c).map(|_| ())
    }

    /// Zone Management Send with a raw CDW13.
    pub async fn zns_send_raw(&self, slba: u64, cdw13: u32) -> Result<(), NvmeStatus> {
        let mut cdw = [0u32; 16];
        cdw[10] = slba as u32;
        cdw[11] = (slba >> 32) as u32;
        cdw[13] = cdw13;
        let c = self.zns_command(Op::ZoneSend, 0, 0, cdw, 0).await?;
        Self::zns_status(&c).map(|_| ())
    }

    pub async fn zns_send(&self, slba: u64, zsa: u8) -> Result<(), NvmeStatus> {
        self.zns_send_raw(slba, zsend_cdw13(zsa, false)).await
    }
    /// Apply `zsa` to all eligible zones (Select All).
    pub async fn zns_send_all(&self, zsa: u8) -> Result<(), NvmeStatus> {
        self.zns_send_raw(0, zsend_cdw13(zsa, true)).await
    }
    pub async fn zns_open(&self, zslba: u64) -> Result<(), NvmeStatus> {
        self.zns_send(zslba, ZSA_OPEN).await
    }
    /// Open the zone explicitly and allocate its ZRWA.
    pub async fn zns_open_zrwa(&self, zslba: u64) -> Result<(), NvmeStatus> {
        self.zns_send_raw(zslba, u32::from(ZSA_OPEN) | ZSA_ZRWAA).await
    }
    /// Explicit flush: the write pointer of the zone moves to `new_wp` (an LBA; assumed encoding).
    pub async fn zns_flush_zrwa(&self, new_wp: u64) -> Result<(), NvmeStatus> {
        self.zns_send_raw(new_wp, u32::from(ZSA_FLUSH_ZRWA)).await
    }
    pub async fn zns_close(&self, zslba: u64) -> Result<(), NvmeStatus> {
        self.zns_send(zslba, ZSA_CLOSE).await
    }
    pub async fn zns_finish(&self, zslba: u64) -> Result<(), NvmeStatus> {
        self.zns_send(zslba, ZSA_FINISH).await
    }
    pub async fn zns_reset(&self, zslba: u64) -> Result<(), NvmeStatus> {
        self.zns_send(zslba, ZSA_RESET).await
    }
    pub async fn zns_offline(&self, zslba: u64) -> Result<(), NvmeStatus> {
        self.zns_send(zslba, ZSA_OFFLINE).await
    }

    #[cfg(feature = "host")]
    /// Report Zones into a buffer of `buf_bytes`: `(NZ, descriptors that fit)`.
    pub async fn zns_report_raw(
        &self,
        slba: u64,
        cdw13: u32,
        buf_bytes: usize,
    ) -> Result<(u64, Vec<ZoneDesc>), NvmeStatus> {
        let host = self.zns_buf();
        let bytes = buf_bytes.min(SLM_MAX_XFER);
        self.host_fill(host, bytes, 0);
        let mut cdw = [0u32; 16];
        cdw[10] = slba as u32;
        cdw[11] = (slba >> 32) as u32;
        cdw[12] = (bytes / 4 - 1) as u32;
        cdw[13] = cdw13;
        let c = self.zns_command(Op::ZoneRecv, 0, 0, cdw, host).await?;
        Self::zns_status(&c)?;
        Ok(parse_zone_report(&self.host_copy_out(host, bytes)))
    }

    #[cfg(feature = "host")]
    /// Report zones from the one containing `slba` with state filter `zras`.
    pub async fn zns_report(&self, slba: u64, zras: u8, partial: bool) -> Result<(u64, Vec<ZoneDesc>), NvmeStatus> {
        self.zns_report_raw(slba, u32::from(zras) << 8 | u32::from(partial) << 16, 64 + 64 * ZNS_ZONES).await
    }

    /// Descriptor of the zone starting at `zslba`.
    #[cfg(feature = "host")]
    pub async fn zns_zone(&self, zslba: u64) -> Result<ZoneDesc, NvmeStatus> {
        let (_, v) = self.zns_report_raw(zslba, 1 << 16, 128).await?;
        v.into_iter().next().ok_or(NvmeStatus::INVALID_FIELD)
    }

    #[cfg(feature = "host")]
    pub async fn zns_identify_namespace(&self) -> Result<ZnsIdNs, NvmeStatus> {
        Ok(parse_zns_identify_namespace(&self.identify_csi(CNS_NVM_NAMESPACE, self.zns_ns()?, CSI_ZNS).await?))
    }

    #[cfg(feature = "host")]
    /// `(ZASL, version)` from the I/O command set specific Identify Controller.
    pub async fn zns_identify_controller(&self) -> Result<(u8, u32), NvmeStatus> {
        Ok(parse_zns_identify_controller(&self.identify_csi(CNS_NVM_CONTROLLER, 0, CSI_ZNS).await?))
    }

    #[cfg(feature = "host")]
    /// Format NVM of the zoned namespace (`nsid` = 5) or of everything (FFFFFFFFh).
    pub async fn zns_format(&self, nsid: u32) -> NvmeStatus {
        self.admin(AdminCmd::format_nvm(nsid, 0, 0)).await.status
    }

    // ---- emulator hooks: media events the controller would decide on its own -------------------

    /// The zone at index `zone` becomes Read Only (e.g. the media wore out): resources are released.  The state is on the flash when this returns.
    pub async fn zns_inject_read_only(&self, zone: usize) {
        self.zns_mount().await;
        let before = self.nvme.zns.states();
        self.nvme.zns.zones.borrow_mut()[zone].state = ZoneState::ReadOnly;
        self.nvme.zns.zrwa.borrow_mut()[zone] = None;
        self.zns_note(&before, None); // the device did it: every controller is told
        self.zns_persist_now().await;
    }

    /// The zone at index `zone` goes Offline (data lost).
    pub async fn zns_inject_offline(&self, zone: usize) {
        self.zns_mount().await;
        let before = self.nvme.zns.states();
        self.nvme.zns.zones.borrow_mut()[zone].state = ZoneState::Offline;
        self.nvme.zns.zrwa.borrow_mut()[zone] = None;
        self.zns_note(&before, None);
        self.zns_persist_now().await;
    }

    /// The shell's version of the hooks: the state changes now, and reaches the flash with the next Write or Zone Management Send.
    pub fn zns_inject_deferred(&self, zone: usize, read_only: bool) {
        let before = self.nvme.zns.states();
        self.nvme.zns.zones.borrow_mut()[zone].state = if read_only { ZoneState::ReadOnly } else { ZoneState::Offline };
        self.zns_note(&before, None);
    }

    async fn zns_persist_now(&self) {
        let zns = &self.nvme.zns;
        let _w = zns.store.lock.lock().await;
        let mut g = self.ftl.lock().await;
        let _ = self.zns_sync_table(&mut g).await;
    }
}
