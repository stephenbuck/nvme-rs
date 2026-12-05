//! TCG Opal 2 (storage security): Security Send / Receive, Level 0 Discovery and a TPer that
//! runs the session manager and the Admin SP / Locking SP methods needed to own and lock a drive.
//!
//! All UIDs, token encodings, table columns and status codes are written from memory of the
//! TCG Storage Architecture Core and Opal SSC specifications and have not been checked against
//! them.  See `docs/OPAL.md` for what is and is not modelled.
//!
//! Transport: admin Security Send (81h) carries a ComPacket to the TPer, which is processed at once;
//! the response waits for the next Security Receive (82h) on the same ComID.  SECP 01h SPSP 0001h
//! on Security Receive is Level 0 Discovery.

use alloc::collections::BTreeMap;
#[cfg_attr(not(feature = "host"), allow(unused_imports))]
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell, RefMut};

use crate::admin::PageW;
use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::types::*;
use crate::util::bytes::Reader;

/// Random, MBR shadow, DataStore, Single User Mode, session timeouts and ComID management (features `opal-*`).
#[path = "opal_ext.rs"]
mod ext;
pub use ext::{COMID_STACK_RESET, COMID_VERIFY, DATASTORE_SIZE, MBR_BLOCKS, MBR_SIZE, UID_DATASTORE, UID_LOCKING_TABLE, UID_M_RANDOM, UID_MBR, UID_MBRCONTROL};

/// Largest Security Send / Receive transfer (staged in adjacent PRP pool pages); also the advertised MaxComPacketSize.
pub const SEC_XFER_MAX: usize = ADMIN_XFER_MAX;

pub const SECP_INFO: u8 = 0x00;
pub const SECP_TCG: u8 = 0x01;
/// Security protocol 02h (IEEE 1667 / Block SID): ComID 0005h carries the Block SID Authentication command.
pub const SECP_BLOCK_SID: u8 = 0x02;
pub const SPSP_BLOCK_SID: u16 = 0x0005;
pub const COMID_BASE: u16 = 0x1001;
pub const COMID_COUNT: u16 = 1;
/// Locking ranges per namespace besides its global range.
pub const MAX_RANGES: usize = 8;
/// Rows of the Locking table, shared by all namespaces (Configurable Namespace Locking, CNL):
/// row 0 = NSID 1's global range, 1..=8 = ranges that start out on NSID 1, 9..=21 = the global ranges of the pool NSIDs 4..=16,
/// 22..=29 = spare ranges that start out unassigned (NamespaceID 0), 30..=31 = the global ranges of NSIDs 2 and 3 (compute, SLM).
/// A namespace without LBAs (compute, SLM, and the key-value and zoned namespaces wherever the pool put them) has no ranges to split:
/// its one global row locks the whole namespace.
pub const ROWS: usize = GLOBAL_EXT_ROW + (NS_EXT_LAST - NS_EXT_FIRST + 1) as usize;
/// Spare rows (unassigned at first).
pub const SPARE_ROWS: usize = 8;
/// First row of the global ranges of the compute and SLM namespaces (NSIDs 2 and 3).
const GLOBAL_EXT_ROW: usize = SPARE_ROW + SPARE_ROWS;
/// The first and last of those namespaces.
const NS_EXT_FIRST: u32 = 2;
const NS_EXT_LAST: u32 = 3;
/// First row of the dynamic namespaces' global ranges.
const GLOBAL_DYN_ROW: usize = 1 + MAX_RANGES;
/// First spare row.
pub const SPARE_ROW: usize = GLOBAL_DYN_ROW + NS_DYN_COUNT as usize;

/// Namespaces that have a global row.
const NS_COUNT: usize = 1 + NS_DYN_COUNT as usize + (NS_EXT_LAST - NS_EXT_FIRST + 1) as usize;
/// Each namespace that has a global row, with that row, in slot order (the index into the per-namespace arrays): NSID 1, the pool,
/// then 2 and 3.  The one statement of the layout: [`row_global_ns`] and [`ns_slot`] are read from it.
const GLOBAL: [(u32, usize); NS_COUNT] = {
    let mut a = [(NSID, 0); NS_COUNT];
    let mut i = 0;
    while i < NS_DYN_COUNT as usize {
        a[1 + i] = (NS_DYN_FIRST + i as u32, GLOBAL_DYN_ROW + i);
        i += 1;
    }
    let mut j = 0;
    while j <= (NS_EXT_LAST - NS_EXT_FIRST) as usize {
        a[1 + NS_DYN_COUNT as usize + j] = (NS_EXT_FIRST + j as u32, GLOBAL_EXT_ROW + j);
        j += 1;
    }
    a
};
/// The namespace whose global row each row is (0 = an ordinary range).
const ROW_NS: [u32; ROWS] = {
    let mut r = [0; ROWS];
    let mut k = 0;
    while k < NS_COUNT {
        assert!(GLOBAL[k].1 < ROWS && r[GLOBAL[k].1] == 0, "one global row per namespace, inside the table");
        r[GLOBAL[k].1] = GLOBAL[k].0;
        k += 1;
    }
    r
};

/// The namespace whose global range row `n` is (None for an ordinary range).
const fn row_global_ns(n: usize) -> Option<u32> {
    if n < ROWS && ROW_NS[n] != 0 { Some(ROW_NS[n]) } else { None }
}
/// The namespace a row starts out on.
const fn row_default_ns(n: usize) -> u32 {
    match row_global_ns(n) {
        Some(ns) => ns,
        None if n < GLOBAL_DYN_ROW => NSID,
        None => 0,
    }
}
/// Slot of a namespace in per-namespace arrays (its place in [`GLOBAL`]).
fn ns_slot(nsid: u32) -> Option<usize> {
    GLOBAL.iter().position(|g| g.0 == nsid)
}
/// What the locking rows of a namespace cover.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum NsExtent {
    /// No namespace there: no range can be set on it.
    #[default]
    None,
    /// An NVM namespace of this many blocks: ranges split it.
    Blocks(u64),
    /// A namespace without LBAs (compute, SLM, KV, ZNS): its global row locks and erases the whole of it.
    Whole,
}
/// One pending cryptographic erase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EraseOp {
    /// Blocks `start..start+len` of an NVM namespace.
    Range { nsid: u32, start: u64, len: u64 },
    /// Everything a namespace without LBAs holds.
    Whole(u32),
}
/// Pending cryptographic erases.
type Erase = Vec<EraseOp>;
/// Locking table columns added by Configurable Namespace Locking (numbers from memory, unchecked).
const COL_NSID: u64 = 0x0E;
const COL_NS_GLOBAL: u64 = 0x0F;
pub(crate) type NsSizes = [NsExtent; NS_COUNT];
pub const USERS: usize = 8;
/// Wrong passwords before an authority is locked out until the next power cycle.
pub const TRY_LIMIT: u8 = 5;
/// The PSID password: a factory constant, never changed by Revert and never readable through a table.
pub const PSID: &[u8] = b"EMBASSY-SSD-DMA-PSID-0123456789A";

/// The Admin SP's SID password before anyone takes ownership (what MSID reads as).
pub const MSID: &[u8] = b"EMBASSY-SSD-DMA-MSID-0123456789AB";

// ---- UIDs ------------------------------------------------------------------------------------------------
pub const UID_THISSP: u64 = 0x0000_0000_0000_0001;
pub const UID_SMUID: u64 = 0x0000_0000_0000_00FF;
pub const UID_M_PROPERTIES: u64 = 0x0000_0000_0000_FF01;
pub const UID_M_START_SESSION: u64 = 0x0000_0000_0000_FF02;
pub const UID_M_SYNC_SESSION: u64 = 0x0000_0000_0000_FF03;
pub const UID_ADMIN_SP: u64 = 0x0000_0205_0000_0001;
pub const UID_LOCKING_SP: u64 = 0x0000_0205_0000_0002;
pub const UID_M_GENKEY: u64 = 0x0000_0006_0000_0010;
pub const UID_M_REVERTSP: u64 = 0x0000_0006_0000_0011;
pub const UID_M_GET: u64 = 0x0000_0006_0000_0016;
pub const UID_M_SET: u64 = 0x0000_0006_0000_0017;
pub const UID_M_AUTHENTICATE: u64 = 0x0000_0006_0000_001C;
pub const UID_M_REVERT: u64 = 0x0000_0006_0000_0202;
pub const UID_M_ACTIVATE: u64 = 0x0000_0006_0000_0203;
pub const UID_AUTH_ANYBODY: u64 = 0x0000_0009_0000_0001;
pub const UID_AUTH_SID: u64 = 0x0000_0009_0000_0006;
pub const UID_AUTH_ADMIN1: u64 = 0x0000_0009_0001_0001;
/// Physical Presence SID: the Admin SP authority whose only power is Revert (the PIN is printed on the drive label).
pub const UID_AUTH_PSID: u64 = 0x0000_0009_0001_FF01;
#[must_use]
pub const fn uid_auth_user(n: usize) -> u64 {
    0x0000_0009_0003_0000 + n as u64
}
pub const UID_CPIN_SID: u64 = 0x0000_000B_0000_0001;
pub const UID_CPIN_MSID: u64 = 0x0000_000B_0000_8402;
pub const UID_CPIN_PSID: u64 = 0x0000_000B_0001_FF01;
pub const UID_CPIN_ADMIN1: u64 = 0x0000_000B_0001_0001;
#[must_use]
pub const fn uid_cpin_user(n: usize) -> u64 {
    0x0000_000B_0003_0000 + n as u64
}
pub const UID_LOCKING_INFO: u64 = 0x0000_0801_0000_0001;
/// Locking table row: 0 = global range, 1..=8 the others.
#[must_use]
pub const fn uid_range(n: usize) -> u64 {
    if n == 0 {
        0x0000_0802_0000_0001
    } else {
        0x0000_0802_0003_0000 + n as u64
    }
}
#[must_use]
pub const fn uid_key(n: usize) -> u64 {
    if n == 0 {
        0x0000_0806_0000_0001
    } else {
        0x0000_0806_0003_0000 + n as u64
    }
}
#[must_use]
pub const fn uid_ace_rd(n: usize) -> u64 {
    0x0000_0008_0003_E000 + n as u64
}
#[must_use]
pub const fn uid_ace_wr(n: usize) -> u64 {
    0x0000_0008_0003_E800 + n as u64
}

// ---- method status codes ----------------------------------------------------------------------------------
pub const MS_OK: u8 = 0;
pub const MS_NOT_AUTHORIZED: u8 = 1;
pub const MS_SP_BUSY: u8 = 3;
pub const MS_SP_DISABLED: u8 = 5;
pub const MS_NO_SESSIONS: u8 = 7;
pub const MS_INVALID_PARAMETER: u8 = 0x0C;
pub const MS_AUTHORITY_LOCKED_OUT: u8 = 0x12;
pub const MS_FAIL: u8 = 0x3F;

// ---- tokens ------------------------------------------------------------------------------------------------
pub const T_START_LIST: u8 = 0xF0;
pub const T_END_LIST: u8 = 0xF1;
pub const T_START_NAME: u8 = 0xF2;
pub const T_END_NAME: u8 = 0xF3;
pub const T_CALL: u8 = 0xF8;
pub const T_END_DATA: u8 = 0xF9;
pub const T_END_SESSION: u8 = 0xFA;
/// Start / End Transaction (each followed by a status byte: End 0 = commit, 1 = abort).
pub const T_START_TRANSACTION: u8 = 0xFB;
pub const T_END_TRANSACTION: u8 = 0xFC;

/// A decoded token tree.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum V {
    Int(u64),
    Bytes(Vec<u8>),
    List(Vec<V>),
    Named(alloc::boxed::Box<V>, alloc::boxed::Box<V>),
    /// Call, End of Data, End of Session, transactions, empty.
    Tok(u8),
}

impl V {
    #[must_use]
    pub fn int(&self) -> Option<u64> {
        if let V::Int(i) = self {
            Some(*i)
        } else {
            None
        }
    }
    pub fn uid(&self) -> Option<u64> {
        match self {
            V::Bytes(b) => <[u8; 8]>::try_from(b.as_slice()).ok().map(u64::from_be_bytes),
            _ => None,
        }
    }
    #[must_use]
    pub fn named(k: u64, v: V) -> V {
        V::Named(alloc::boxed::Box::new(V::Int(k)), alloc::boxed::Box::new(v))
    }
}

impl Wipe for V {
    fn wipe(&mut self) {
        match self {
            V::Bytes(b) => b.wipe(),
            V::List(l) => l.wipe(),
            V::Named(k, v) => {
                k.wipe();
                v.wipe();
            }
            V::Int(i) => *i = 0,
            V::Tok(_) => {}
        }
    }
}

impl Wipe for Vec<V> {
    fn wipe(&mut self) {
        for v in self.iter_mut() {
            v.wipe();
        }
    }
}

/// Token encoder.
#[derive(Clone, Default, Debug)]
pub struct Enc(pub Vec<u8>);

impl Enc {
    #[must_use]
    pub fn new() -> Self {
        Enc(Vec::with_capacity(64)) // most method calls and replies fit: avoids the 4 -> 8 -> 16 -> 32 regrowth of an empty Vec
    }
    #[must_use]
    pub fn tok(mut self, t: u8) -> Self {
        self.0.push(t);
        self
    }
    #[must_use]
    pub fn int(mut self, v: u64) -> Self {
        if v < 64 {
            self.0.push(v as u8);
        } else {
            let b = v.to_be_bytes();
            let skip = b.iter().take_while(|&&x| x == 0).count();
            self.0.push(0x80 | (8 - skip) as u8);
            self.0.extend_from_slice(&b[skip..]);
        }
        self
    }
    #[must_use]
    pub fn bytes(mut self, b: &[u8]) -> Self {
        if b.len() < 16 {
            self.0.push(0xA0 | b.len() as u8);
        } else if b.len() < 2048 {
            self.0.push(0xD0 | (b.len() >> 8) as u8);
            self.0.push(b.len() as u8);
        } else {
            self.0.push(0xE2);
            self.0.extend_from_slice(&(b.len() as u32).to_be_bytes()[1..]);
        }
        self.0.extend_from_slice(b);
        self
    }
    #[must_use]
    pub fn uid(self, u: u64) -> Self {
        self.bytes(&u.to_be_bytes())
    }
    #[must_use]
    pub fn start_list(self) -> Self {
        self.tok(T_START_LIST)
    }
    #[must_use]
    pub fn end_list(self) -> Self {
        self.tok(T_END_LIST)
    }
    /// Named value with an integer name.
    #[must_use]
    pub fn named_int(self, k: u64, v: u64) -> Self {
        self.tok(T_START_NAME).int(k).int(v).tok(T_END_NAME)
    }
    #[must_use]
    pub fn named_bytes(self, k: u64, v: &[u8]) -> Self {
        self.tok(T_START_NAME).int(k).bytes(v).tok(T_END_NAME)
    }
    #[must_use]
    pub fn v(mut self, v: &V) -> Self {
        match v {
            V::Int(i) => self = self.int(*i),
            V::Bytes(b) => self = self.bytes(b),
            V::List(l) => {
                self = self.start_list();
                for x in l {
                    self = self.v(x);
                }
                self = self.end_list();
            }
            V::Named(k, x) => self = self.tok(T_START_NAME).v(k).v(x).tok(T_END_NAME),
            V::Tok(t) => self = self.tok(*t),
        }
        self
    }
    #[must_use]
    pub fn finish(mut self) -> Vec<u8> {
        core::mem::take(&mut self.0)
    }
}

impl Drop for Enc {
    fn drop(&mut self) {
        self.0.wipe(); // an encoder that was not finished may hold a password
    }
}

fn parse_one(b: &[u8], pos: &mut usize) -> Option<V> {
    let t = *b.get(*pos)?;
    *pos += 1;
    let atom = |b: &[u8], pos: &mut usize, len: usize, is_bytes: bool| -> Option<V> {
        let s = b.get(*pos..*pos + len)?;
        *pos += len;
        Some(if is_bytes || len > 8 {
            V::Bytes(s.to_vec())
        } else {
            V::Int(s.iter().fold(0u64, |a, &x| a << 8 | u64::from(x)))
        })
    };
    match t {
        0x00..=0x7F => Some(V::Int(u64::from(t & 0x3F))),
        0x80..=0xBF => atom(b, pos, (t & 0x0F) as usize, t & 0x20 != 0),
        0xC0..=0xDF => {
            let len = ((t & 7) as usize) << 8 | *b.get(*pos)? as usize;
            *pos += 1;
            atom(b, pos, len, t & 0x10 != 0)
        }
        0xE0..=0xE3 => {
            let l = b.get(*pos..*pos + 3)?;
            let len = (l[0] as usize) << 16 | (l[1] as usize) << 8 | l[2] as usize;
            *pos += 3;
            atom(b, pos, len, t & 2 != 0)
        }
        T_START_LIST => {
            let mut v = Vec::new();
            loop {
                if *b.get(*pos)? == T_END_LIST {
                    *pos += 1;
                    return Some(V::List(v));
                }
                v.push(parse_one(b, pos)?);
            }
        }
        T_START_NAME => {
            let k = parse_one(b, pos)?;
            let x = parse_one(b, pos)?;
            if *b.get(*pos)? != T_END_NAME {
                return None;
            }
            *pos += 1;
            Some(V::Named(alloc::boxed::Box::new(k), alloc::boxed::Box::new(x)))
        }
        T_CALL | T_END_DATA | T_END_SESSION | T_START_TRANSACTION | T_END_TRANSACTION | 0xFF => Some(V::Tok(t)),
        _ => None,
    }
}

/// Decode a token stream (a packet payload) into its top level values.
#[must_use]
pub fn parse_tokens(b: &[u8]) -> Option<Vec<V>> {
    let mut pos = 0;
    let mut v = Vec::new();
    while pos < b.len() {
        if b[pos] == 0xFF && b[pos..].iter().all(|&x| x == 0xFF || x == 0) {
            break; // padding
        }
        v.push(parse_one(b, &mut pos)?);
    }
    Some(v)
}

// ---- ComPacket framing --------------------------------------------------------------------------------------

/// Wrap `payload` in a ComPacket / Packet / SubPacket.
#[must_use]
pub fn wrap_compacket(comid: u16, tsn: u32, hsn: u32, payload: &[u8]) -> Vec<u8> {
    let pad = (4 - payload.len() % 4) % 4;
    let sub_len = payload.len();
    let pkt_len = 12 + sub_len + pad;
    let mut b = vec![0u8; 20 + 24 + 12];
    b[4..6].copy_from_slice(&comid.to_be_bytes());
    b[16..20].copy_from_slice(&((24 + pkt_len) as u32).to_be_bytes());
    b[20..24].copy_from_slice(&tsn.to_be_bytes());
    b[24..28].copy_from_slice(&hsn.to_be_bytes());
    b[40..44].copy_from_slice(&(pkt_len as u32).to_be_bytes());
    b[50..52].copy_from_slice(&0u16.to_be_bytes());
    b[52..56].copy_from_slice(&(sub_len as u32).to_be_bytes());
    b.extend_from_slice(payload);
    b.extend(core::iter::repeat_n(0, pad));
    b
}

/// ComPacket parts: (ComID, TSN, HSN, payload).
#[must_use]
pub fn unwrap_compacket(b: &[u8]) -> Option<(u16, u32, u32, Vec<u8>)> {
    unwrap_compacket_ref(b).map(|(c, t, h, p)| (c, t, h, p.to_vec()))
}

/// [`unwrap_compacket`] without the copy: the payload is a view into `b`.
#[must_use]
pub fn unwrap_compacket_ref(b: &[u8]) -> Option<(u16, u32, u32, &[u8])> {
    if b.len() < 56 {
        return None;
    }
    let u32at = |o: usize| u32::from_be_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    let comid = u16::from_be_bytes([b[4], b[5]]);
    let sub_len = u32at(52) as usize;
    let payload = b.get(56..56 + sub_len)?;
    Some((comid, u32at(20), u32at(24), payload))
}

// ---- TPer state ------------------------------------------------------------------------------------------------

#[derive(Clone, Debug, Default)]
pub struct Range {
    pub start: u64,
    pub len: u64,
    pub rle: bool,
    pub wle: bool,
    pub rl: bool,
    pub wl: bool,
    /// LockOnReset contains 0 (power cycle).
    pub lor: bool,
    pub key_gen: u32,
    /// The namespace the row belongs to (0 = unassigned).  A global range row is bound to one namespace for good.
    pub nsid: u32,
}

#[derive(Clone, Debug, Default)]
struct User {
    enabled: bool,
    pin: Vec<u8>,
}

#[derive(Clone, Debug)]
struct Session {
    sp: u64,
    tsn: u32,
    hsn: u32,
    write: bool,
    auth: Vec<u64>,
    /// Idle limit (feature `opal-sessions`; 0 = none) and the last packet's time.
    timeout_ms: u64,
    last_ns: u64,
}

/// What a transaction can undo: everything the methods change (the failed-authentication counters are not part of it).
#[derive(Clone, Debug)]
struct Snap {
    sid_pin: Vec<u8>,
    admin1_a_enabled: bool,
    admin1_a_pin: Vec<u8>,
    active: bool,
    admin1_pin: Vec<u8>,
    users: [User; USERS],
    ranges: [Range; ROWS],
    ace_rd: [u16; ROWS],
    ace_wr: [u16; ROWS],
}

impl Drop for Snap {
    fn drop(&mut self) {
        // the copy holds passwords
        self.sid_pin.wipe();
        self.admin1_a_pin.wipe();
        self.admin1_pin.wipe();
        for u in &mut self.users {
            u.pin.wipe();
        }
    }
}

#[derive(Clone, Debug)]
struct Opal {
    sid_pin: Vec<u8>,
    admin1_a_enabled: bool,
    admin1_a_pin: Vec<u8>,
    active: bool,
    admin1_pin: Vec<u8>,
    users: [User; USERS],
    ranges: [Range; ROWS],
    /// Users (bit n-1 = User n) who may set ReadLocked / WriteLocked of a range, besides Admin1.
    ace_rd: [u16; ROWS],
    ace_wr: [u16; ROWS],
    tries: BTreeMap<(u64, u64), u8>,
    session: Option<Session>,
    next_tsn: u32,
    response: Option<Vec<u8>>,
    /// The open transaction: the state to go back to on abort.  One level (no nesting).
    txn: Option<alloc::boxed::Box<Snap>>,
    /// Cryptographic erases the transaction asked for; they run only if it commits.
    txn_erase: Erase,
    /// Block SID Authentication: SID authentication is refused until the next power cycle (PSID is not affected).
    block_sid: bool,
    /// The stored hash of the MSID (the factory password), computed once: PBKDF2 costs milliseconds on a microcontroller, and the
    /// durable record and Level 0 Discovery compare against it often.
    msid_hash: [u8; 32],
    /// The drive's random password salt (feature `encryption`; zeros and unused without it).
    salt: [u8; 16],
    /// Revert / RevertSP count: the media keys follow it (`crypto/sed.rs`).
    epoch: u32,
    /// MBR shadow, DataStore, Single User Mode, ComID management state (`opal_ext.rs`).
    ext: ext::Ext,
    /// Key-encryption keys of the Locking SP authorities that proved their password since the key store last looked, and of the
    /// passwords set since then (the latter wait for a transaction's commit).  Taken by `Ssd::crypt_sync`.
    #[cfg(feature = "encryption")]
    auth_keks: AuthKeks,
    #[cfg(feature = "encryption")]
    pin_keks: AuthKeks,
}

type FreshLocking = (Vec<u8>, [User; USERS], [Range; ROWS], [u16; ROWS], [u16; ROWS]);

fn fresh_locking() -> FreshLocking {
    let mut ranges: [Range; ROWS] = Default::default();
    for (n, r) in ranges.iter_mut().enumerate() {
        r.lor = true;
        r.nsid = row_default_ns(n);
    }
    (Vec::new(), Default::default(), ranges, [0; ROWS], [0; ROWS])
}

/// A new password salt: random with `encryption`, zeros (unused) without.
fn new_salt() -> [u8; 16] {
    let mut s = [0u8; 16];
    if cfg!(feature = "encryption") {
        crate::crypto::rng::SecretRng::new().fill(&mut s);
    }
    s
}

impl Opal {
    fn new() -> Self {
        Self::with_salt(new_salt())
    }

    fn with_salt(salt: [u8; 16]) -> Self {
        Self::factory(salt, hash_pin_arr(&salt, MSID))
    }

    /// The factory TPer for `salt`, whose MSID hash is already known (`msid_hash` of a TPer with the same salt): no password stretch.
    fn factory(salt: [u8; 16], msid_hash: [u8; 32]) -> Self {
        let (a1, users, ranges, rd, wr) = fresh_locking();
        Opal {
            sid_pin: msid_hash.to_vec(),
            admin1_a_enabled: false,
            admin1_a_pin: msid_hash.to_vec(),
            active: false,
            admin1_pin: a1,
            users,
            ranges,
            ace_rd: rd,
            ace_wr: wr,
            tries: BTreeMap::new(),
            session: None,
            next_tsn: 0x1000,
            response: None,
            txn: None,
            txn_erase: Erase::new(),
            block_sid: false,
            msid_hash,
            salt,
            epoch: 0,
            ext: ext::Ext::new(),
            #[cfg(feature = "encryption")]
            auth_keks: Vec::new(),
            #[cfg(feature = "encryption")]
            pin_keks: Vec::new(),
        }
    }

    /// Start a transaction.
    fn txn_begin(&mut self) {
        self.txn = Some(alloc::boxed::Box::new(Snap {
            sid_pin: self.sid_pin.clone(),
            admin1_a_enabled: self.admin1_a_enabled,
            admin1_a_pin: self.admin1_a_pin.clone(),
            active: self.active,
            admin1_pin: self.admin1_pin.clone(),
            users: self.users.clone(),
            ranges: self.ranges.clone(),
            ace_rd: self.ace_rd,
            ace_wr: self.ace_wr,
        }));
        self.txn_erase.clear();
    }

    /// Abort the open transaction (if any): the state goes back, the pending erases are dropped.
    fn txn_abort(&mut self) {
        if let Some(mut t) = self.txn.take() {
            self.sid_pin.wipe();
            self.admin1_a_pin.wipe();
            self.admin1_pin.wipe();
            self.sid_pin = core::mem::take(&mut t.sid_pin);
            self.admin1_a_enabled = t.admin1_a_enabled;
            self.admin1_a_pin = core::mem::take(&mut t.admin1_a_pin);
            self.active = t.active;
            self.admin1_pin = core::mem::take(&mut t.admin1_pin);
            for u in &mut self.users {
                u.pin.wipe();
            }
            self.users = core::mem::take(&mut t.users);
            self.ranges = core::mem::take(&mut t.ranges);
            self.ace_rd = t.ace_rd;
            self.ace_wr = t.ace_wr;
        }
        self.txn_erase.clear();
        #[cfg(feature = "encryption")]
        self.pin_keks.clear(); // passwords the transaction set are gone with it (the keys wipe themselves)
    }

    /// End the session; an open transaction ends with it, aborted.
    fn end_session(&mut self) {
        self.txn_abort();
        self.session = None;
        #[cfg(feature = "encryption")]
        self.auth_keks.clear();
    }
    fn reset_locking(&mut self) {
        let (a1, users, ranges, rd, wr) = fresh_locking();
        self.active = false;
        self.admin1_pin.wipe();
        self.admin1_pin = a1;
        self.users = users;
        self.ranges = ranges;
        self.ace_rd = rd;
        self.ace_wr = wr;
        self.ext = ext::Ext::new();
    }
}

impl Drop for User {
    fn drop(&mut self) {
        self.pin.wipe();
    }
}

impl Drop for Opal {
    fn drop(&mut self) {
        self.sid_pin.wipe();
        self.admin1_a_pin.wipe();
        self.admin1_pin.wipe();
        if let Some(r) = self.response.as_mut() {
            r.wipe();
        }
    }
}

pub struct OpalState {
    inner: RefCell<Opal>,
    /// Bumped by every mutable access ([`OpalState::edit`]): when it has not moved, the durable record has not changed either.
    gen: Cell<u32>,
    /// Cryptographic erases decided by a method call, carried out (trimmed on the media) once the command's data callback has returned.
    erase_q: RefCell<Erase>,
}

impl core::fmt::Debug for OpalState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("OpalState").finish_non_exhaustive()
    }
}

impl OpalState {
    /// For the shell: (active, a session is open, namespace-bound range rows that are enabled or locked, enabled users).
    pub fn view(&self) -> (bool, bool, Vec<(usize, Range)>, usize) {
        let o = self.inner.borrow();
        let rows = o.ranges.iter().enumerate().filter(|(_, r)| r.rle || r.wle || r.rl || r.wl || r.len > 0).map(|(i, r)| (i, r.clone())).collect();
        (o.active, o.session.is_some(), rows, o.users.iter().filter(|u| u.enabled).count())
    }
    /// Locking row `i` (0..ROWS) and, for a namespace's global row, that namespace; `None` past the last row.
    pub fn lock_row(&self, i: usize) -> Option<(Range, Option<u32>)> {
        self.inner.borrow().ranges.get(i).map(|r| (r.clone(), row_global_ns(i)))
    }
    /// Is a transaction open?
    pub fn txn_open(&self) -> bool {
        self.inner.borrow().txn.is_some()
    }
    #[must_use]
    pub fn new() -> Self {
        OpalState { inner: RefCell::new(Opal::new()), gen: Cell::new(0), erase_q: RefCell::new(Vec::new()) }
    }
    /// The state, to change it: counted, so that the NOR flush knows the durable record may have changed.
    fn edit(&self) -> RefMut<'_, Opal> {
        self.gen.set(self.gen.get().wrapping_add(1));
        self.inner.borrow_mut()
    }
    /// Changes so far (see `edit`).
    pub(crate) fn gen(&self) -> u32 {
        self.gen.get()
    }
}

impl Default for OpalState {
    fn default() -> Self {
        Self::new()
    }
}

/// What a power cycle keeps of the TPer.
pub struct OpalPersist(Opal);

impl core::fmt::Debug for OpalPersist {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("OpalPersist").finish_non_exhaustive()
    }
}

impl OpalState {
    /// SID authentication is blocked until the next power cycle (the shell's `crypto opal` reports it).
    #[cfg(feature = "shell")]
    pub(crate) fn sid_blocked(&self) -> bool {
        self.inner.borrow().block_sid
    }
    pub(crate) fn persist(&self) -> OpalPersist {
        let (salt, msid) = { let o = self.inner.borrow(); (o.salt, o.msid_hash) };
        OpalPersist(core::mem::replace(&mut *self.edit(), Opal::factory(salt, msid)))
    }
    /// Restore after a power cycle: sessions and tries are gone, ranges with LockOnReset lock.
    pub(crate) fn restore(&self, p: OpalPersist) {
        let mut o = p.0;
        o.end_session();
        o.response = None;
        o.tries.clear();
        o.block_sid = false; // the block lasts until a power cycle
        o.ext.power_on(); // MBR Done clears when DoneOnReset says so
        for r in &mut o.ranges {
            if r.lor {
                r.rl = r.rle;
                r.wl = r.wle;
            }
        }
        *self.edit() = o;
    }
}

// ---- durable state ----------------------------------------------------------------------------------------------
//
// What must outlive the process (and a board's reboot) goes to the NOR record log as one record, `nor::KEY_OPAL`: one record so that a power
// cut leaves the old state or the new one, never a mix.  It is written before a Security Send that changed it completes, and read back at
// boot (`nor_boot`), after which the usual restart rules apply (sessions end, failed tries and Block SID clear, LockOnReset ranges lock).
// While a transaction is open the record holds the state at its start: uncommitted changes are never made durable.
//
// Layout (version 1), compact because the whole live log must fit one erase sector: anything at its factory value costs a byte or nothing.
//   "OP" 1 | flags (bit 0 Admin1 of the Admin SP enabled, bit 1 Locking SP active)
//   | pin SID | pin Admin1 (Admin SP) | pin Admin1 (Locking SP)            pin = 0 (factory value) or 1, len u8, the stored hash
//   | users' Enabled u16 | 8 x pin
//   | n u8, n x (row u8, start v, length v, locks u8, key generation v, NSID v)    only rows that differ from their default; v = LEB128
//   | n u8, n x (row u8, read-lock users v, write-lock users v)                    only rows with an ACE

const DUR_MAGIC: &[u8; 2] = b"OP";
/// Version 1 without `encryption`; version 2 with it adds the password salt and the revert epoch after the version, and its stored
/// passwords are the stronger verifiers (`hash_pin_arr`), so neither build reads the other's record.
const DUR_VERSION: u8 = if cfg!(feature = "encryption") { 2 } else { 1 };

/// The largest record: every PIN set (a 32-byte hash), every row away from its default and with an ACE, every LEB128 value at its widest.
pub(crate) const DURABLE_MAX: usize = ext::Ext::DURABLE_LEN + 16 + 5 + 3 + 1 + 3 * PIN_REC + 2 + USERS * PIN_REC + 1 + ROWS * (1 + 10 + 10 + 1 + 5 + 5) + 1 + ROWS * (1 + 3 + 3);
const PIN_REC: usize = 2 + 32;

fn put_var(v: &mut Vec<u8>, mut x: u64) {
    loop {
        let b = (x & 0x7F) as u8;
        x >>= 7;
        if x == 0 {
            v.push(b);
            return;
        }
        v.push(b | 0x80);
    }
}

fn put_pin(v: &mut Vec<u8>, pin: &[u8], factory: &[u8]) {
    if pin == factory {
        v.push(0);
    } else {
        v.push(1);
        v.push(pin.len() as u8);
        v.extend_from_slice(pin);
    }
}

/// A stored PIN: the factory value, or its hash (see `put_pin`).
fn get_pin(r: &mut Reader<'_>, factory: &[u8]) -> Option<Vec<u8>> {
    match r.u8()? {
        0 => Some(factory.to_vec()),
        1 => {
            let n = r.u8()? as usize;
            Some(r.take(n)?.to_vec())
        }
        _ => None,
    }
}

/// The durable fields, from the live state or from a transaction's snapshot.
struct Dur<'a> {
    ext: &'a ext::Ext,
    msid_hash: &'a [u8; 32],
    salt: &'a [u8; 16],
    epoch: u32,
    sid_pin: &'a [u8],
    admin1_a_enabled: bool,
    admin1_a_pin: &'a [u8],
    active: bool,
    admin1_pin: &'a [u8],
    users: &'a [User; USERS],
    ranges: &'a [Range; ROWS],
    ace_rd: &'a [u16; ROWS],
    ace_wr: &'a [u16; ROWS],
}

fn lock_bits(r: &Range) -> u8 {
    u8::from(r.rle) | u8::from(r.wle) << 1 | u8::from(r.rl) << 2 | u8::from(r.wl) << 3 | u8::from(r.lor) << 4
}

impl Dur<'_> {
    /// Append the record to `v`.
    fn encode_into(&self, v: &mut Vec<u8>) {
        let start = v.len();
        self.encode_body(v);
        debug_assert!(v.len() - start <= DURABLE_MAX, "Opal record of {} bytes", v.len() - start);
    }

    fn encode_body(&self, v: &mut Vec<u8>) {
        let msid: &[u8] = self.msid_hash;
        v.extend_from_slice(DUR_MAGIC);
        v.push(DUR_VERSION);
        if cfg!(feature = "encryption") {
            v.extend_from_slice(self.salt);
            put_var(v, u64::from(self.epoch));
        }
        v.push(u8::from(self.admin1_a_enabled) | u8::from(self.active) << 1);
        put_pin(v, self.sid_pin, msid);
        put_pin(v, self.admin1_a_pin, msid);
        put_pin(v, self.admin1_pin, &[]);
        let en = self.users.iter().enumerate().fold(0u16, |a, (i, u)| a | u16::from(u.enabled) << i);
        v.extend_from_slice(&en.to_le_bytes());
        for u in self.users {
            put_pin(v, &u.pin, &[]);
        }
        let dflt = |n: usize, r: &Range| {
            r.start == 0 && r.len == 0 && lock_bits(r) == 1 << 4 && r.key_gen == 0 && r.nsid == row_default_ns(n)
        };
        let count = v.len();
        v.push(0);
        for (n, r) in self.ranges.iter().enumerate().filter(|&(n, r)| !dflt(n, r)) {
            v[count] += 1;
            v.push(n as u8);
            put_var(v, r.start);
            put_var(v, r.len);
            v.push(lock_bits(r));
            put_var(v, u64::from(r.key_gen));
            put_var(v, u64::from(r.nsid));
        }
        let count = v.len();
        v.push(0);
        for n in (0..ROWS).filter(|&n| self.ace_rd[n] != 0 || self.ace_wr[n] != 0) {
            v[count] += 1;
            v.push(n as u8);
            put_var(v, u64::from(self.ace_rd[n]));
            put_var(v, u64::from(self.ace_wr[n]));
        }
        if EXT_DURABLE {
            self.ext.durable_into(v);
        }
    }
}

impl Opal {
    fn durable_into(&self, v: &mut Vec<u8>) {
        match self.txn.as_deref() {
            Some(s) => Dur {
                ext: &self.ext,
                msid_hash: &self.msid_hash,
                salt: &self.salt,
                epoch: self.epoch,
                sid_pin: &s.sid_pin,
                admin1_a_enabled: s.admin1_a_enabled,
                admin1_a_pin: &s.admin1_a_pin,
                active: s.active,
                admin1_pin: &s.admin1_pin,
                users: &s.users,
                ranges: &s.ranges,
                ace_rd: &s.ace_rd,
                ace_wr: &s.ace_wr,
            },
            None => Dur {
                ext: &self.ext,
                msid_hash: &self.msid_hash,
                salt: &self.salt,
                epoch: self.epoch,
                sid_pin: &self.sid_pin,
                admin1_a_enabled: self.admin1_a_enabled,
                admin1_a_pin: &self.admin1_a_pin,
                active: self.active,
                admin1_pin: &self.admin1_pin,
                users: &self.users,
                ranges: &self.ranges,
                ace_rd: &self.ace_rd,
                ace_wr: &self.ace_wr,
            },
        }
        .encode_into(v);
    }

    /// The TPer a durable record describes (factory state for what it leaves out); `None` if the record is not one this build reads.
    fn from_durable(b: &[u8]) -> Option<Opal> {
        let mut r = Reader::new(b, 0);
        if r.take(2)? != DUR_MAGIC || r.u8()? != DUR_VERSION {
            return None;
        }
        let (salt, epoch) = if cfg!(feature = "encryption") { (r.take(16)?.try_into().ok()?, u32::try_from(r.var()?).ok()?) } else { ([0; 16], 0) };
        let mut o = Opal::with_salt(salt);
        o.epoch = epoch;
        let msid = o.msid_hash;
        let f = r.u8()?;
        o.admin1_a_enabled = f & 1 != 0;
        o.active = f & 2 != 0;
        o.sid_pin = get_pin(&mut r, &msid)?;
        o.admin1_a_pin = get_pin(&mut r, &msid)?;
        o.admin1_pin = get_pin(&mut r, &[])?;
        let en = r.u16()?;
        for (i, u) in o.users.iter_mut().enumerate() {
            u.enabled = en >> i & 1 != 0;
            u.pin = get_pin(&mut r, &[])?;
        }
        for _ in 0..r.u8()? {
            let n = r.u8()? as usize;
            let g = o.ranges.get_mut(n)?;
            g.start = r.var()?;
            g.len = r.var()?;
            let l = r.u8()?;
            (g.rle, g.wle, g.rl, g.wl, g.lor) = (l & 1 != 0, l & 2 != 0, l & 4 != 0, l & 8 != 0, l & 16 != 0);
            g.key_gen = u32::try_from(r.var()?).ok()?;
            g.nsid = u32::try_from(r.var()?).ok()?;
        }
        for _ in 0..r.u8()? {
            let n = r.u8()? as usize;
            if n >= ROWS {
                return None;
            }
            o.ace_rd[n] = u16::try_from(r.var()?).ok()?;
            o.ace_wr[n] = u16::try_from(r.var()?).ok()?;
        }
        if EXT_DURABLE {
            o.ext.read_durable(&mut r)?;
        }
        r.is_done().then_some(o)
    }
}

/// The MBR control flags and the Single User Mode rows follow the record (features `opal-mbr`, `opal-sum`).
const EXT_DURABLE: bool = cfg!(any(feature = "opal-mbr", feature = "opal-sum"));

impl OpalState {
    /// The record the NOR log keeps (`nor::KEY_OPAL`).
    pub(crate) fn durable(&self) -> Vec<u8> {
        let mut v = Vec::with_capacity(DURABLE_MAX);
        self.durable_into(&mut v);
        v
    }
    /// The record, appended to `v` (no allocation when `v` has [`DURABLE_MAX`] bytes to spare).
    pub(crate) fn durable_into(&self, v: &mut Vec<u8>) {
        self.inner.borrow().durable_into(v);
    }
    /// Take the state from a record read at boot, as after a power cycle.  `false` (and nothing changes) if the record cannot be read.
    pub(crate) fn restore_durable(&self, b: &[u8]) -> bool {
        match Opal::from_durable(b) {
            Some(o) => {
                self.restore(OpalPersist(o));
                true
            }
            None => false,
        }
    }
}

// ---- Level 0 Discovery ------------------------------------------------------------------------------------------

/// Parsed Level 0 Discovery response (the fields the host API reports).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Level0 {
    pub tper: bool,
    pub locking_supported: bool,
    pub locking_enabled: bool,
    pub locked: bool,
    pub media_encryption: bool,
    pub lba_size: u32,
    pub base_comid: u16,
    pub num_comids: u16,
    pub num_admin_auths: u16,
    pub num_user_auths: u16,
    /// Block SID feature: SID authentication is blocked until the next power cycle.
    pub sid_blocked: bool,
    /// Block SID feature: the SID password is not the MSID any more.
    pub sid_owned: bool,
    /// Feature codes in the order they appear.
    pub features: Vec<u16>,
}

#[must_use]
pub fn parse_level0(b: &[u8]) -> Level0 {
    let mut l = Level0::default();
    if b.len() < 48 {
        return l;
    }
    let total = (u32::from_be_bytes(crate::util::bytes::get_array(b, 0)) as usize + 4).min(b.len());
    let mut p = 48;
    while p + 4 <= total {
        let code = u16::from_be_bytes([b[p], b[p + 1]]);
        let len = b[p + 3] as usize;
        let d = &b[p + 4..(p + 4 + len).min(total)];
        l.features.push(code);
        match code {
            0x0001 => l.tper = true,
            0x0002 => {
                l.locking_supported = d[0] & 1 != 0;
                l.locking_enabled = d[0] & 2 != 0;
                l.locked = d[0] & 4 != 0;
                l.media_encryption = d[0] & 8 != 0;
            }
            0x0003 => l.lba_size = u32::from_be_bytes(crate::util::bytes::get_array(d, 8)),
            0x0203 => {
                l.base_comid = u16::from_be_bytes([d[0], d[1]]);
                l.num_comids = u16::from_be_bytes([d[2], d[3]]);
                l.num_admin_auths = u16::from_be_bytes([d[5], d[6]]);
                l.num_user_auths = u16::from_be_bytes([d[7], d[8]]);
            }
            0x0402 => {
                l.sid_owned = d[0] & 1 != 0;
                l.sid_blocked = d[0] & 2 != 0;
            }
            _ => {}
        }
        p += 4 + len;
    }
    l
}

/// Append a Level 0 Discovery feature descriptor (header + `len` data bytes filled by `f`) to the page being built.
fn put_feature(w: &mut PageW<'_>, code: u16, len: usize, f: impl FnOnce(&mut [u8])) {
    let start = w.len();
    w.skip(4 + len);
    if w.overflowed() {
        return;
    }
    let b = &mut w.raw()[start..start + 4 + len];
    b[0..2].copy_from_slice(&code.to_be_bytes());
    b[2] = 0x10; // version 1
    b[3] = len as u8;
    f(&mut b[4..]);
}

fn tok_status(results: Enc, status: u8) -> Vec<u8> {
    results.tok(T_END_DATA).start_list().int(u64::from(status)).int(0).int(0).end_list().finish()
}

// ---- the TPer ---------------------------------------------------------------------------------------------------

impl Ssd {
    /// Level 0 Discovery response, built in place in the output page.
    fn opal_level0_into(&self, w: &mut PageW<'_>) {
        let o = self.opal.inner.borrow();
        let locked = o.active && o.ranges.iter().any(|r| (r.rle && r.rl) || (r.wle && r.wl));
        w.skip(48); // header
        put_feature(w, 0x0001, 12, |d| d[0] = 0x11); // synchronous protocol, ComID management
        let mbr = cfg!(feature = "opal-mbr");
        let enc = self.media_encrypted();
        put_feature(w, 0x0002, 12, |d| {
            d[0] = 1 | u8::from(o.active) << 1 | u8::from(locked) << 2 | u8::from(enc) << 3;
            d[0] |= u8::from(mbr && o.ext.mbr_enable) << 4 | u8::from(mbr && o.ext.mbr_done) << 5 | u8::from(!mbr) << 6; // bit 6: MBR shadowing not supported
        });
        put_feature(w, 0x0003, 28, |d| {
            d[0] = 1; // alignment required
            d[8..12].copy_from_slice(&(PAGE_SIZE as u32).to_be_bytes());
            d[12..20].copy_from_slice(&1u64.to_be_bytes());
        });
        if cfg!(feature = "opal-sum") {
            // Single User Mode: number of locking objects supported, then bit 0 Any, bit 1 All, bit 2 Policy (0: the user configures its range)
            put_feature(w, 0x0201, 12, |d| {
                d[0..4].copy_from_slice(&(USERS as u32).to_be_bytes());
                d[4] = u8::from(o.ext.sum != 0) | u8::from(o.ext.sum == (1 << USERS) - 1) << 1;
            });
        }
        if cfg!(feature = "opal-datastore") {
            // Additional DataStore Tables: max tables (u16 at 2), max total size (u32 at 4), alignment (u32 at 8)
            put_feature(w, 0x0202, 12, |d| {
                d[2..4].copy_from_slice(&1u16.to_be_bytes());
                d[4..8].copy_from_slice(&(DATASTORE_SIZE as u32).to_be_bytes());
                d[8..12].copy_from_slice(&1u32.to_be_bytes());
            });
        }
        // features in ascending code order
        put_feature(w, 0x0203, 16, |d| {
            d[0..2].copy_from_slice(&COMID_BASE.to_be_bytes());
            d[2..4].copy_from_slice(&COMID_COUNT.to_be_bytes());
            d[4] = 0; // range crossing not allowed
            d[5..7].copy_from_slice(&1u16.to_be_bytes()); // Admin1 (Locking SP)
            d[7..9].copy_from_slice(&(USERS as u16).to_be_bytes());
            d[9] = 0; // initial SID PIN = MSID
            d[10] = 1; // PIN behaviour on revert
        });
        // Block SID Authentication: layout from memory, unchecked.  d[0]: bit 0 SID value state (the SID password is no longer MSID),
        // bit 1 SID authentication blocked
        put_feature(w, 0x0402, 16, |d| d[0] = u8::from(o.sid_pin[..] != o.msid_hash[..]) | u8::from(o.block_sid) << 1);
        // Configurable Namespace Locking: layout from memory, unchecked
        put_feature(w, 0x0403, 16, |d| {
            d[0] = 1 << 7; // Range_C: ranges can be bound to namespaces
            d[4..8].copy_from_slice(&(ROWS as u32).to_be_bytes()); // max key count
            let unused = o.ranges.iter().enumerate().filter(|(n, r)| row_global_ns(*n).is_none() && r.nsid == 0).count();
            d[8..12].copy_from_slice(&(unused as u32).to_be_bytes()); // unused key count
            d[12..16].copy_from_slice(&(MAX_RANGES as u32).to_be_bytes()); // max ranges per namespace
        });
        let n = w.len() as u32 - 4;
        let b = w.written();
        b[0..4].copy_from_slice(&n.to_be_bytes());
        b[4..8].copy_from_slice(&1u32.to_be_bytes());
    }

    /// Security Send (81h).
    pub(crate) async fn admin_security_send(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let secp = (cmd.cdw10 >> 24) as u8;
        let spsp = (cmd.cdw10 >> 8) as u16;
        let tl = cmd.cdw11 as usize;
        if secp == SECP_BLOCK_SID && spsp == SPSP_BLOCK_SID && tl > 0 && tl <= SEC_XFER_MAX {
            // Block SID Authentication: bit 0 of the first byte asks for the block
            return match self.admin_data_in_secret(cmd.prp1, cmd.prp2, tl, |d| d.first().copied()).await {
                Ok(first) => {
                    if first.is_some_and(|b| b & 1 != 0) {
                        self.opal.edit().block_sid = true;
                    }
                    (NvmeStatus::SUCCESS, 0)
                }
                Err(st) => (st, 0),
            };
        }
        if cfg!(feature = "opal-sessions") && secp == SECP_BLOCK_SID && spsp != SPSP_BLOCK_SID && tl > 0 && tl <= SEC_XFER_MAX {
            // ComID management on the ComID (VERIFY_COMID_VALID, STACK_RESET)
            let st = match self.admin_data_in_with(cmd.prp1, cmd.prp2, tl, |d| self.opal_comid_request(spsp, d)).await {
                Ok(s) => s,
                Err(s) => s,
            };
            #[cfg(feature = "encryption")]
            self.crypt_sync().await; // a stack reset ends the session: the Locking SP key closes
            return (st, 0);
        }
        if secp != SECP_TCG || spsp != COMID_BASE || tl == 0 || tl > SEC_XFER_MAX {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        // the ComPacket is parsed and executed straight out of the pool page (the TPer state does not touch `mem`);
        // the page is zeroed afterwards (it held passwords), and so are the heap copies the TPer made of them
        let before = Wiped(self.opal.durable()); // holds password hashes
        let gen = self.opal.gen();
        let resp = match self
            .admin_data_in_secret(cmd.prp1, cmd.prp2, tl, |data| match unwrap_compacket_ref(data) {
                Some((comid, tsn, hsn, payload)) if comid == COMID_BASE => self.opal_process(tsn, hsn, payload),
                _ => None,
            })
            .await
        {
            Ok(r) => r,
            Err(s) => return (s, 0),
        };
        let erases: Erase = core::mem::take(&mut *self.opal.erase_q.borrow_mut());
        for e in erases {
            self.opal_erase(e).await;
        }
        #[cfg(feature = "encryption")]
        let keys_changed = self.crypt_sync().await; // new keys for GenKey / Revert, sealing as ranges lock, the Locking SP key opened or closed
        #[cfg(not(feature = "encryption"))]
        let keys_changed = false;
        // a malformed ComPacket produces no response (the host reads an empty ComPacket)
        {
            // the response is not part of the durable record: not counted as a change
            let mut o = self.opal.inner.borrow_mut();
            if let Some(old) = o.response.as_mut() {
                old.wipe(); // an unread response is replaced
            }
            o.response = resp;
        }
        // a change of passwords, users, ranges, locks or activation is durable (in the NOR log) before the command completes
        // (and so is a change of the media keys: a new key whose record is lost would leave the data unreadable after a restart)
        let changed = (self.opal.gen() != gen && *Wiped(self.opal.durable()) != *before) || keys_changed;
        if changed && (self.nor_sync().await.is_err() || self.nor_record_unsaved()) {
            return (NvmeStatus::INTERNAL_ERROR, 0);
        }
        (NvmeStatus::SUCCESS, 0)
    }

    /// Security Receive (82h).
    pub(crate) async fn admin_security_receive(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let secp = (cmd.cdw10 >> 24) as u8;
        let spsp = (cmd.cdw10 >> 8) as u16;
        let al = cmd.cdw11 as usize;
        if al == 0 || al > SEC_XFER_MAX {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        // the response is assembled in adjacent PRP pool pages, as many as the allocation length needs (no heap buffer), and DMAed from there
        let page = self.admin_pages_begin(al).await;
        let _wipe = self.wipe_guard(&page); // the page is zeroed after the transfer, whatever happens
        let n = match (secp, spsp) {
            (SECP_INFO, 0) => self.admin_page_with(&page, |w| {
                w.skip(6);
                if cfg!(feature = "opal-sessions") {
                    w.bytes(&3u16.to_be_bytes());
                    w.bytes(&[SECP_INFO, SECP_TCG, SECP_BLOCK_SID]);
                } else {
                    w.bytes(&2u16.to_be_bytes());
                    w.bytes(&[SECP_INFO, SECP_TCG]);
                }
                w.len()
            }),
            (SECP_BLOCK_SID, c) if cfg!(feature = "opal-sessions") && c != SPSP_BLOCK_SID => {
                let r = self.opal_comid_reply(c);
                self.admin_page_with(&page, |w| {
                    w.bytes(&r);
                    w.len()
                })
            }
            (SECP_TCG, 1) => self.admin_page_with(&page, |w| {
                self.opal_level0_into(w);
                w.len()
            }),
            (SECP_TCG, COMID_BASE) => {
                let r = self.opal.inner.borrow_mut().response.take().map(Wiped);
                self.admin_page_with(&page, |w| match r {
                    Some(r) => {
                        w.bytes(&r.0);
                        w.len()
                    }
                    None => {
                        w.skip(20); // an empty ComPacket: nothing outstanding
                        w.written()[4..6].copy_from_slice(&COMID_BASE.to_be_bytes());
                        w.len()
                    }
                })
            }
            _ => return (NvmeStatus::INVALID_FIELD, 0),
        };
        self.admin_page_send(&page, cmd.prp1, cmd.prp2, n.min(al)).await.map_or_else(|s| (s, 0), |()| (NvmeStatus::SUCCESS, 0))
    }

    /// A controller reset aborts the session and drops a pending response.
    pub(crate) fn opal_stack_reset(&self) {
        let mut o = self.opal.edit();
        o.end_session(); // an open transaction is aborted
        if let Some(r) = o.response.as_mut() {
            r.wipe();
        }
        o.response = None;
        drop(o);
        #[cfg(feature = "encryption")]
        self.crypt_session_closed(); // the Locking SP key leaves RAM with the session
    }

    /// Process one packet; returns the response ComPacket.
    fn opal_process(&self, tsn: u32, hsn: u32, payload: &[u8]) -> Option<Vec<u8>> {
        // the parsed tokens, the arguments and the reply being built hold passwords: all are cleared on the way out
        let top = Wiped(parse_tokens(payload)?);
        let sizes: NsSizes = core::array::from_fn(|k| self.opal_ns_size(GLOBAL[k].0));
        let mut erase: Erase = Erase::new();
        let (rtsn, rhsn, body) = {
            let mut o = self.opal.edit();
            // a session idle past its timeout has ended (feature `opal-sessions`); a live one is touched
            let now = crate::time::now_ns();
            if let Some(se) = o.session.as_mut() {
                if se.timeout_ms > 0 && now.saturating_sub(se.last_ns) > se.timeout_ms * 1_000_000 {
                    o.end_session();
                } else {
                    se.last_ns = now;
                }
            }
            if tsn == 0 && hsn == 0 {
                let (inv, method, args) = call_parts(&top)?;
                let args = Wiped(args);
                if inv != UID_SMUID {
                    return Some(wrap_compacket(COMID_BASE, 0, 0, &tok_status(Enc::new().start_list().end_list(), MS_INVALID_PARAMETER)));
                }
                match method {
                    UID_M_PROPERTIES => (0, 0, tok_status(Enc::new().start_list().start_list().tok(T_START_NAME).bytes(b"MaxComPacketSize").int(SEC_XFER_MAX as u64).tok(T_END_NAME).tok(T_START_NAME).bytes(b"MaxPacketSize").int(SEC_XFER_MAX as u64 - 20).tok(T_END_NAME).tok(T_START_NAME).bytes(b"MaxIndTokenSize").int(SEC_XFER_MAX as u64 - 56).tok(T_END_NAME).tok(T_START_NAME).bytes(b"MaxPackets").int(1).tok(T_END_NAME).tok(T_START_NAME).bytes(b"MaxSubpackets").int(1).tok(T_END_NAME).tok(T_START_NAME).bytes(b"MaxMethods").int(1).tok(T_END_NAME).tok_all(&session_props()).end_list().end_list(), MS_OK)),
                    UID_M_START_SESSION => match start_session(&mut o, &args) {
                        Ok((ssn, host_sn)) => {
                            let e = Enc::new().tok(T_CALL).uid(UID_SMUID).uid(UID_M_SYNC_SESSION).start_list().int(u64::from(host_sn)).int(u64::from(ssn)).end_list().tok(T_END_DATA).start_list().int(0).int(0).int(0).end_list();
                            (0, 0, e.finish())
                        }
                        Err(s) => (0, 0, tok_status(Enc::new().start_list().end_list(), s)),
                    },
                    _ => (0, 0, tok_status(Enc::new().start_list().end_list(), MS_INVALID_PARAMETER)),
                }
            } else {
                let ok = o.session.as_ref().is_some_and(|s| s.tsn == tsn && s.hsn == hsn);
                if !ok {
                    return None;
                }
                if matches!(top.first(), Some(V::Tok(T_END_SESSION))) {
                    o.end_session();
                    (tsn, hsn, vec![T_END_SESSION])
                } else if matches!(top.first(), Some(V::Tok(T_START_TRANSACTION))) {
                    // Start Transaction + status byte; one level: a second one is refused and leaves the first open
                    let st = if o.txn.is_some() { MS_FAIL } else { 0 };
                    if st == 0 {
                        o.txn_begin();
                    }
                    (tsn, hsn, vec![T_START_TRANSACTION, st])
                } else if matches!(top.first(), Some(V::Tok(T_END_TRANSACTION))) {
                    if o.txn.is_none() {
                        (tsn, hsn, vec![T_END_TRANSACTION, MS_FAIL])
                    } else {
                        let abort = !matches!(top.get(1), Some(V::Int(0)));
                        if abort {
                            o.txn_abort();
                        } else {
                            o.txn = None; // commit: the changes stay, and the erases they asked for run
                            let held = core::mem::take(&mut o.txn_erase);
                            erase.extend(held);
                        }
                        (tsn, hsn, vec![T_END_TRANSACTION, 0])
                    }
                } else {
                    let (inv, method, args) = call_parts(&top)?;
                    let args = Wiped(args);
                    let (res, st) = if cfg!(feature = "opal-random") && method == UID_M_RANDOM && inv == UID_THISSP {
                        ext::random(&self.rng, &args) // any session may ask
                    } else {
                        method_call(&mut o, inv, method, &args, &sizes, &mut erase)
                    };
                    let res = Wiped(res);
                    if o.txn.is_some() {
                        if st != MS_OK {
                            o.txn_abort(); // a method that fails aborts the whole transaction
                            erase.clear();
                        } else {
                            let held = core::mem::take(&mut erase);
                            o.txn_erase.extend(held); // the erases wait for the commit
                        }
                    }
                    (tsn, hsn, tok_status(Enc::new().start_list().tok_all(&res).end_list(), st))
                }
            }
        };
        let body = Wiped(body);
        self.opal.erase_q.borrow_mut().extend(erase.iter().copied());
        Some(wrap_compacket(COMID_BASE, rtsn, rhsn, &body))
    }

    /// Size of a namespace a range can be set on: NSID 1 keeps its fixed size when it is not attached, the dynamic ones
    /// must exist (attached or not); anything else is 0.
    /// What the locking rows of namespace `nsid` cover.
    fn opal_ns_size(&self, nsid: u32) -> NsExtent {
        if self.ns_kind(nsid).is_some_and(|k| !k.has_lbas()) {
            return NsExtent::Whole;
        }
        // the namespace table says what an NVM NSID's ranges may cover (NSID 1's rows keep its size while it is deleted)
        self.ns_lock_blocks(nsid).map_or(NsExtent::None, NsExtent::Blocks)
    }

    /// A namespace was deleted: its rows lose their ranges and locks, and their keys change.
    pub(crate) fn opal_ns_removed(&self, nsid: u32) {
        let mut o = self.opal.edit();
        for n in 0..ROWS {
            if o.ranges[n].nsid != nsid {
                continue;
            }
            let global = row_global_ns(n).is_some();
            let r = &mut o.ranges[n];
            *r = Range { key_gen: r.key_gen + 1, lor: r.lor, nsid: if global { nsid } else { 0 }, ..Default::default() };
            if !global {
                o.ace_rd[n] = 0;
                o.ace_wr[n] = 0;
            }
        }
    }

    /// Cryptographic erase, modelled as deallocation of the blocks (and their metadata), of `start..start+len` of `nsid`.
    async fn opal_erase(&self, op: EraseOp) {
        let (nsid, start, len) = match op {
            EraseOp::Range { nsid, start, len } => (nsid, start, len),
            EraseOp::Whole(nsid) => {
                // the namespaces of the other command sets lose everything they hold
                use crate::ns::NsKind;
                match self.ns_kind(nsid) {
                    #[cfg(feature = "cs")]
                    Some(NsKind::Compute) => self.nvme.cs.erase_programs(),
                    #[cfg(feature = "cs")]
                    Some(NsKind::Memory) => self.nvme.cs.erase_slm(),
                    Some(NsKind::Kv) => {
                        let _ = self.kv_clear(nsid).await;
                    }
                    Some(NsKind::Zoned) => {
                        let _ = self.zns_clear(nsid).await;
                    }
                    _ => {}
                }
                return;
            }
        };
        let Some(e) = self.ns_io(nsid) else { return };
        let len = len.min(e.nsze.saturating_sub(start));
        let base = e.base;
        self.fw.unpoison(base + start, len);
        let mut ftl = self.ftl.lock().await;
        for i in 0..len {
            ftl.trim((base + start + i) as u32);
        }
    }

    /// Does a lock bar erasing `nsid` (Format NVM; `NSID_ALL` = every namespace, and what a Sanitize needs)?  A namespace is barred while any of its
    /// ranges, or its global range, has write locking enabled and engaged: a Format or Sanitize destroys data a locked drive must keep.  The compute, SLM, KV
    /// and zoned namespaces count too (their global rows).
    pub(crate) fn opal_erase_denied(&self, nsid: u32) -> bool {
        if !cfg!(feature = "tcg") {
            return false;
        }
        let o = self.opal.inner.borrow();
        o.active
            && o.ranges.iter().enumerate().any(|(i, r)| {
                (nsid == NSID_ALL || r.nsid == nsid) && ns_slot(r.nsid).is_some() && r.wle && r.wl && (row_global_ns(i).is_some() || r.len > 0)
            })
    }

    /// Is any of `n` blocks from `lba` of namespace `nsid` read locked?  (A cross-namespace Copy's source range.)
    pub(crate) fn opal_read_denied(&self, nsid: u32, lba: u64, n: u64) -> bool {
        let o = self.opal.inner.borrow();
        o.active && range_locked(&o, nsid, lba, n, true)
    }

    /// Does the lock state deny this I/O command on the namespace?  (`None` = allowed.)
    /// `kind` is what `sqe.nsid` holds, as the I/O path looked it up.
    pub(crate) fn opal_io_denied(&self, sqe: &Sqe, kind: Option<crate::ns::NsKind>) -> bool {
        if !cfg!(feature = "tcg") {
            return false;
        }
        if ns_slot(sqe.nsid).is_none() {
            return false; // only the namespaces with locking rows are covered
        }
        if cfg!(feature = "opal-mbr") && matches!(sqe.op, Op::Write | Op::WriteZeroes | Op::WriteUncorrectable | Op::Trim | Op::Dsm | Op::Copy) {
            // the MBR shadow is read-only; Trim and Copy are not parsed: any of them is refused while the shadow is up
            let (lba, n) = if matches!(sqe.op, Op::Trim | Op::Dsm | Op::Copy) { (0, 1) } else { (sqe.lba, u64::from(sqe.nblocks)) };
            if self.opal_mbr_denies_write(sqe.nsid, lba, n) {
                return true;
            }
        }
        let o = self.opal.inner.borrow();
        if !o.active {
            return false;
        }
        let nsid = sqe.nsid;
        if kind.is_some_and(|k| !k.has_lbas()) {
            return ext_denied(&o, sqe.op, nsid);
        }
        let nb = u64::from(sqe.nblocks);
        let any = |read: bool, write: bool| o.ranges.iter().any(|r| r.nsid == nsid && ((read && r.rle && r.rl) || (write && r.wle && r.wl)));
        match sqe.op {
            Op::Read | Op::Compare | Op::Verify => range_locked(&o, nsid, sqe.lba, nb, true),
            Op::Write | Op::WriteZeroes | Op::WriteUncorrectable => range_locked(&o, nsid, sqe.lba, nb, false),
            // the descriptors are not parsed here: any enabled lock denies them
            Op::Trim | Op::Dsm => any(false, true),
            Op::Copy => any(true, true),
            _ => false,
        }
    }
}

/// Is namespace `nsid` (one without LBAs) locked for reads / writes?  Its one row is the global range.
fn ns_locked(o: &Opal, nsid: u32, read: bool) -> bool {
    o.ranges.iter().enumerate().any(|(i, r)| row_global_ns(i) == Some(nsid) && if read { r.rle && r.rl } else { r.wle && r.wl })
}

/// The lock state against a command of the compute, SLM, KV or zoned namespace.  Execute runs programs that read and write the SLM, so it
/// needs both namespaces open; Flush moves no host data and is never denied.
fn ext_denied(o: &Opal, op: Op, nsid: u32) -> bool {
    use crate::nvme::NSID_SLM;
    match op {
        Op::Read | Op::Compare | Op::Verify | Op::MemRead | Op::KvRetrieve | Op::KvExist | Op::KvList | Op::ZoneRecv => ns_locked(o, nsid, true),
        Op::Write | Op::WriteZeroes | Op::WriteUncorrectable | Op::Trim | Op::Dsm | Op::MemWrite | Op::MemFill | Op::KvStore | Op::KvDelete | Op::ZoneAppend | Op::ZoneSend => {
            ns_locked(o, nsid, false)
        }
        Op::MemCopy | Op::Copy => ns_locked(o, nsid, true) || ns_locked(o, nsid, false),
        Op::Execute => [nsid, NSID_SLM].iter().any(|&n| ns_locked(o, n, true) || ns_locked(o, n, false)),
        _ => false,
    }
}

/// Is any block of `[lba, lba+n)` of namespace `nsid` in a locked range (for reads or writes)?  No heap.
fn range_locked(o: &Opal, nsid: u32, lba: u64, n: u64, read: bool) -> bool {
    let locked = |r: &Range| if read { r.rle && r.rl } else { r.wle && r.wl };
    let end = lba.saturating_add(n);
    let mut global = None;
    for (i, r) in o.ranges.iter().enumerate() {
        if r.nsid != nsid {
            continue;
        }
        if row_global_ns(i).is_some() {
            global = Some(r);
        } else if r.len > 0 && r.start < end && lba < r.start + r.len && locked(r) {
            return true;
        }
    }
    // blocks not covered by a defined range fall to the namespace's global range
    let Some(g) = global.filter(|g| locked(g)) else { return false };
    let _ = g;
    let mut at = lba;
    while at < end {
        // ranges of one namespace do not overlap: at most one holds `at`
        match o.ranges.iter().enumerate().find(|(i, r)| r.nsid == nsid && row_global_ns(*i).is_none() && r.len > 0 && r.start <= at && at < r.start + r.len) {
            Some((_, r)) => at = r.start + r.len,
            None => return true, // a gap: the global range blocks
        }
    }
    false
}

/// The session timeout properties (feature `opal-sessions`), as name / value pairs.
fn session_props() -> Vec<u8> {
    if !cfg!(feature = "opal-sessions") {
        return Vec::new();
    }
    let mut e = Enc::new();
    for (n, v) in [(&b"DefSessionTimeout"[..], ext::DEF_SESSION_TIMEOUT_MS), (b"MaxSessionTimeout", ext::MAX_SESSION_TIMEOUT_MS), (b"MinSessionTimeout", ext::MIN_SESSION_TIMEOUT_MS)] {
        e = e.tok(T_START_NAME).bytes(n).int(v).tok(T_END_NAME);
    }
    e.finish()
}

fn call_parts(top: &[V]) -> Option<(u64, u64, Vec<V>)> {
    if top.len() < 4 || top[0] != V::Tok(T_CALL) {
        return None;
    }
    let args = match &top[3] {
        V::List(a) => a.clone(),
        _ => return None,
    };
    Some((top[1].uid()?, top[2].uid()?, args))
}

impl Enc {
    fn tok_all(mut self, b: &[u8]) -> Self {
        self.0.extend_from_slice(b);
        self
    }
}

/// Passwords are kept as PBKDF2-HMAC-SHA-256 hashes (a fixed per-device salt and a small iteration count: this is not a vault),
/// so a copy of the TPer state does not hold them.  An empty stored value means the empty password (a user nobody has set).
const PIN_SALT: &[u8] = b"ssd-dma-fw opal pin v1";
#[cfg(not(feature = "encryption"))]
const PIN_ITERATIONS: u32 = 64;
/// PBKDF2 iterations with `encryption`, where a password also guards media keys.
#[cfg(feature = "encryption")]
const PIN_KDF_ITERATIONS: u32 = 10_000;

/// What a password stretches to.  With `encryption`: PBKDF2 over the drive's own salt, which gives both the stored verifier
/// ([`verifier`]) and the key that wraps the media keys (`keystore::password_kek`), so a password is stretched once for both; the stored
/// value must not reveal the key, hence the verifier.  Without: the hash that is stored.
#[cfg(feature = "encryption")]
type Stretched = zeroize::Zeroizing<[u8; 32]>;
#[cfg(not(feature = "encryption"))]
type Stretched = [u8; 32];

fn stretch(salt: &[u8; 16], pin: &[u8]) -> Stretched {
    #[cfg(feature = "encryption")]
    {
        let mut s = [0u8; PIN_SALT.len() + 16];
        s[..PIN_SALT.len()].copy_from_slice(PIN_SALT);
        s[PIN_SALT.len()..].copy_from_slice(salt);
        zeroize::Zeroizing::new(crate::crypto::sha256::pbkdf2_sha256(pin, &s, PIN_KDF_ITERATIONS))
    }
    #[cfg(not(feature = "encryption"))]
    {
        let _ = salt;
        crate::crypto::sha256::pbkdf2_sha256(pin, PIN_SALT, PIN_ITERATIONS)
    }
}

/// The value stored for a stretched password.
fn verifier(s: &Stretched) -> [u8; 32] {
    #[cfg(feature = "encryption")]
    {
        crate::crypto::sha256::hmac_sha256(&s[..], b"nvme-rs opal password verifier")
    }
    #[cfg(not(feature = "encryption"))]
    {
        *s
    }
}

/// The stored value of a password, without a heap allocation (Level 0 discovery uses it).
fn hash_pin_arr(salt: &[u8; 16], pin: &[u8]) -> [u8; 32] {
    verifier(&stretch(salt, pin))
}

/// Does `pin` match the stored value?  Also what it stretched to (`None` for the empty password, which is not stretched).
fn pin_matches(salt: &[u8; 16], stored: &[u8], pin: &[u8]) -> (bool, Option<Stretched>) {
    if stored.is_empty() {
        return (pin.is_empty(), None);
    }
    let st = stretch(salt, pin);
    let mut h = verifier(&st);
    let ok = crate::crypto::ct_eq(stored, &h);
    crate::types::wipe(&mut h);
    (ok, Some(st))
}

/// Does `pin` prove authority `auth` of SP `sp`, and what did it stretch to?  `None`: an unknown or disabled authority.
fn pin_ok(o: &Opal, sp: u64, auth: u64, pin: &[u8]) -> Option<(bool, Option<Stretched>)> {
    if sp == UID_ADMIN_SP && auth == UID_AUTH_PSID {
        return Some((crate::crypto::ct_eq(PSID, pin), None)); // the PSID is a factory constant, printed on the label
    }
    // None: unknown or disabled authority
    let right: &[u8] = if sp == UID_ADMIN_SP {
        match auth {
            UID_AUTH_SID => &o.sid_pin,
            UID_AUTH_ADMIN1 if o.admin1_a_enabled => &o.admin1_a_pin,
            _ => return None,
        }
    } else if auth == UID_AUTH_ADMIN1 {
        &o.admin1_pin
    } else {
        let n = (1..=USERS).find(|&n| uid_auth_user(n) == auth)?;
        let u = &o.users[n - 1];
        if !u.enabled {
            return None;
        }
        &u.pin
    };
    Some(pin_matches(&o.salt, right, pin))
}

/// Count a try; `Err` when the authority is locked out.
fn try_auth(o: &mut Opal, sp: u64, auth: u64, pin: &[u8]) -> Result<bool, u8> {
    if o.tries.get(&(sp, auth)).copied().unwrap_or(0) >= TRY_LIMIT {
        return Err(MS_AUTHORITY_LOCKED_OUT);
    }
    match pin_ok(o, sp, auth, pin) {
        None => Err(MS_NOT_AUTHORIZED),
        Some((true, st)) => {
            o.tries.remove(&(sp, auth));
            #[cfg(feature = "encryption")]
            if sp == UID_LOCKING_SP {
                // opens the Locking SP key (`crypto/keystore.rs`); the empty password was not stretched yet
                let st = st.unwrap_or_else(|| stretch(&o.salt, pin));
                put_kek(&mut o.auth_keks, auth, crate::crypto::keystore::password_kek(&st));
            }
            #[cfg(not(feature = "encryption"))]
            let _ = st;
            Ok(true)
        }
        Some((false, _)) => {
            *o.tries.entry((sp, auth)).or_insert(0) += 1;
            Ok(false)
        }
    }
}

fn start_session(o: &mut Opal, args: &[V]) -> Result<(u32, u32), u8> {
    let hsn = args.first().and_then(V::int).ok_or(MS_INVALID_PARAMETER)? as u32;
    let sp = args.get(1).and_then(V::uid).ok_or(MS_INVALID_PARAMETER)?;
    let write = args.get(2).and_then(V::int).ok_or(MS_INVALID_PARAMETER)? != 0;
    if sp != UID_ADMIN_SP && sp != UID_LOCKING_SP {
        return Err(MS_INVALID_PARAMETER);
    }
    if sp == UID_LOCKING_SP && !o.active {
        return Err(MS_SP_DISABLED);
    }
    if o.session.is_some() {
        return Err(MS_NO_SESSIONS);
    }
    let (mut challenge, mut authority) = (None, None);
    for a in &args[3..] {
        if let V::Named(k, v) = a {
            match (k.int(), &**v) {
                (Some(0), V::Bytes(b)) => challenge = Some(b.clone()),
                (Some(3), x) => authority = x.uid(),
                _ => {}
            }
        }
    }
    let mut auth = vec![UID_AUTH_ANYBODY];
    if let Some(a) = authority {
        let pin = challenge.ok_or(MS_NOT_AUTHORIZED)?;
        if o.block_sid && sp == UID_ADMIN_SP && a == UID_AUTH_SID {
            return Err(MS_NOT_AUTHORIZED); // blocked: not even a try is counted
        }
        if !try_auth(o, sp, a, &pin)? {
            return Err(MS_NOT_AUTHORIZED);
        }
        auth.push(a);
    }
    let timeout_ms = if cfg!(feature = "opal-sessions") { ext::session_timeout(&args[3..])? } else { 0 };
    let tsn = o.next_tsn;
    o.next_tsn += 1;
    o.session = Some(Session { sp, tsn, hsn, write, auth, timeout_ms, last_ns: crate::time::now_ns() });
    Ok((tsn, hsn))
}

fn is_admin(o: &Opal, s: &Session) -> bool {
    if s.sp == UID_ADMIN_SP {
        s.auth.contains(&UID_AUTH_SID) || s.auth.contains(&UID_AUTH_ADMIN1)
    } else {
        let _ = o;
        s.auth.contains(&UID_AUTH_ADMIN1)
    }
}

fn user_n(uid: u64, f: fn(usize) -> u64) -> Option<usize> {
    (1..=USERS).find(|&n| f(n) == uid)
}

/// Columns of one table row, `None` for no such row.
fn row(o: &Opal, s: &Session, uid: u64) -> Option<Vec<(u64, V)>> {
    let b = |x: bool| V::Int(u64::from(x));
    let u = |x: u64| V::Bytes(x.to_be_bytes().to_vec());
    if s.sp == UID_ADMIN_SP {
        return match uid {
            UID_CPIN_MSID => Some(vec![(0, u(uid)), (3, V::Bytes(MSID.to_vec()))]),
            UID_CPIN_SID | UID_CPIN_ADMIN1 | UID_CPIN_PSID => Some(vec![(0, u(uid))]),
            UID_AUTH_ANYBODY | UID_AUTH_SID | UID_AUTH_PSID => Some(vec![(0, u(uid)), (5, b(true))]),
            UID_AUTH_ADMIN1 => Some(vec![(0, u(uid)), (5, b(o.admin1_a_enabled))]),
            UID_ADMIN_SP => Some(vec![(0, u(uid)), (6, V::Int(9))]),
            UID_LOCKING_SP => Some(vec![(0, u(uid)), (6, V::Int(if o.active { 9 } else { 8 }))]),
            _ => None,
        };
    }
    if let Some(n) = (0..ROWS).find(|&n| uid_range(n) == uid) {
        let r = &o.ranges[n];
        return Some(vec![
            (0, u(uid)),
            (3, V::Int(r.start)),
            (4, V::Int(r.len)),
            (5, b(r.rle)),
            (6, b(r.wle)),
            (7, b(r.rl)),
            (8, b(r.wl)),
            (9, V::List(if r.lor { vec![V::Int(0)] } else { vec![] })),
            (10, u(uid_key(n))),
            (COL_NSID, V::Int(u64::from(r.nsid))),
            (COL_NS_GLOBAL, b(row_global_ns(n).is_some())),
        ]);
    }
    if let Some(n) = (0..ROWS).find(|&n| uid_key(n) == uid) {
        return Some(vec![(0, u(uid)), (0x80, V::Int(u64::from(o.ranges[n].key_gen)))]);
    }
    let ace = |mask: u16| {
        let mut l = Vec::new();
        l.push(V::Named(alloc::boxed::Box::new(V::Bytes(vec![0, 0, 0, 0x0C, 5, 0, 0, 0])), alloc::boxed::Box::new(u(UID_AUTH_ADMIN1))));
        for n in 1..=USERS {
            if mask & (1 << (n - 1)) != 0 {
                l.push(V::Named(alloc::boxed::Box::new(V::Bytes(vec![0, 0, 0, 0x0C, 5, 0, 0, 0])), alloc::boxed::Box::new(u(uid_auth_user(n)))));
            }
        }
        l
    };
    if let Some(n) = (0..ROWS).find(|&n| uid_ace_rd(n) == uid) {
        return Some(vec![(0, u(uid)), (3, V::List(ace(o.ace_rd[n])))]);
    }
    if let Some(n) = (0..ROWS).find(|&n| uid_ace_wr(n) == uid) {
        return Some(vec![(0, u(uid)), (3, V::List(ace(o.ace_wr[n])))]);
    }
    match uid {
        UID_LOCKING_INFO => Some(vec![(0, u(uid)), (3, V::Int(1)), (4, V::Int(MAX_RANGES as u64))]),
        UID_AUTH_ANYBODY => Some(vec![(0, u(uid)), (5, b(true))]),
        UID_AUTH_ADMIN1 => Some(vec![(0, u(uid)), (5, b(true))]),
        UID_CPIN_ADMIN1 => Some(vec![(0, u(uid))]),
        _ => {
            if let Some(n) = user_n(uid, uid_auth_user) {
                return Some(vec![(0, u(uid)), (5, b(o.users[n - 1].enabled))]);
            }
            if user_n(uid, uid_cpin_user).is_some() {
                return Some(vec![(0, u(uid))]);
            }
            None
        }
    }
}

fn get_method(o: &Opal, s: &Session, uid: u64, args: &[V]) -> Result<Vec<u8>, u8> {
    let cells = row(o, s, uid).ok_or(MS_INVALID_PARAMETER)?;
    let (mut lo, mut hi) = (0u64, u64::MAX);
    if let Some(V::List(cb)) = args.first() {
        for x in cb {
            if let V::Named(k, v) = x {
                match (k.int(), v.int()) {
                    (Some(3), Some(n)) => lo = n,
                    (Some(4), Some(n)) => hi = n,
                    _ => {}
                }
            }
        }
    }
    // PINs are never readable except MSID; the locking SP tables need an authenticated session
    if s.sp == UID_LOCKING_SP && s.auth.len() < 2 {
        return Err(MS_NOT_AUTHORIZED);
    }
    if (lo..=hi).contains(&3) && lo == hi && !cells.iter().any(|(c, _)| *c == 3) {
        return Err(MS_NOT_AUTHORIZED);
    }
    let mut e = Enc::new().start_list();
    for (c, v) in cells.iter().filter(|(c, _)| (lo..=hi).contains(c)) {
        e = e.tok(T_START_NAME).int(*c).v(v).tok(T_END_NAME);
    }
    Ok(e.end_list().finish())
}

fn set_values(args: &[V]) -> Option<Vec<(u64, V)>> {
    for a in args {
        if let V::Named(k, v) = a {
            if k.int() == Some(1) {
                if let V::List(l) = &**v {
                    return l
                        .iter()
                        .map(|x| match x {
                            V::Named(c, v) => Some((c.int()?, (**v).clone())),
                            _ => None,
                        })
                        .collect();
                }
            }
        }
    }
    None
}

fn ace_users(v: &V) -> u16 {
    let mut m = 0u16;
    if let V::List(l) = v {
        for x in l {
            if let V::Named(_, a) = x {
                if let Some(u) = a.uid() {
                    if let Some(n) = user_n(u, uid_auth_user) {
                        m |= 1 << (n - 1);
                    }
                }
            }
        }
    }
    m
}

fn set_method(o: &mut Opal, uid: u64, vals: &[(u64, V)], sizes: &NsSizes) -> Result<(), u8> {
    let s = o.session.clone().ok_or(MS_FAIL)?;
    if !s.write {
        return Err(MS_NOT_AUTHORIZED);
    }
    let admin = is_admin(o, &s);
    let pin_of = |v: &V| match v {
        V::Bytes(b) => Some(b.clone()),
        _ => None,
    };
    let salt = o.salt;
    // a replaced password is cleared before it is freed
    let put_pin = |dst: &mut Vec<u8>, mut new: Vec<u8>| {
        dst.wipe();
        *dst = if new.is_empty() { Vec::new() } else { hash_pin_arr(&salt, &new).to_vec() };
        new.wipe();
    };
    if s.sp == UID_ADMIN_SP {
        for (c, v) in vals {
            match (uid, *c) {
                (UID_CPIN_SID, 3) if s.auth.contains(&UID_AUTH_SID) => put_pin(&mut o.sid_pin, pin_of(v).ok_or(MS_INVALID_PARAMETER)?),
                (UID_CPIN_ADMIN1, 3) if admin => put_pin(&mut o.admin1_a_pin, pin_of(v).ok_or(MS_INVALID_PARAMETER)?),
                (UID_AUTH_ADMIN1, 5) if s.auth.contains(&UID_AUTH_SID) => o.admin1_a_enabled = v.int().ok_or(MS_INVALID_PARAMETER)? != 0,
                (UID_CPIN_SID | UID_CPIN_ADMIN1 | UID_AUTH_ADMIN1 | UID_CPIN_PSID | UID_AUTH_PSID, 3 | 5) => return Err(MS_NOT_AUTHORIZED),
                _ => return Err(MS_INVALID_PARAMETER),
            }
        }
        return Ok(());
    }
    if let Some(n) = (0..ROWS).find(|&n| uid_range(n) == uid) {
        let mut r = o.ranges.clone();
        for (c, v) in vals {
            let i = v.int();
            let flag = || -> Result<bool, u8> { Ok(i.ok_or(MS_INVALID_PARAMETER)? != 0) };
            match *c {
                3 | 4 | 5 | 6 | 9 => {
                    let may = ext::sum_may(o, &s, n, || admin);
                    if !may {
                        return Err(MS_NOT_AUTHORIZED);
                    }
                    match *c {
                        3 | 4 if row_global_ns(n).is_some() => return Err(MS_INVALID_PARAMETER),
                        3 => r[n].start = i.ok_or(MS_INVALID_PARAMETER)?,
                        4 => r[n].len = i.ok_or(MS_INVALID_PARAMETER)?,
                        5 => r[n].rle = flag()?,
                        6 => r[n].wle = flag()?,
                        _ => {
                            r[n].lor = matches!(v, V::List(l) if l.contains(&V::Int(0)));
                        }
                    }
                }
                COL_NSID => {
                    // rebinding a row: Admin1 only, never a global range row, to a namespace that exists (or none);
                    // the row starts over so a lock or a range cannot move to another namespace's blocks
                    if !s.auth.contains(&UID_AUTH_ADMIN1) || ext::sum_row(o, n) {
                        return Err(MS_NOT_AUTHORIZED);
                    }
                    let to = i.ok_or(MS_INVALID_PARAMETER)?;
                    let to = u32::try_from(to).map_err(|_| MS_INVALID_PARAMETER)?;
                    if row_global_ns(n).is_some() || (to != 0 && ns_slot(to).is_none_or(|k| !matches!(sizes[k], NsExtent::Blocks(_)))) {
                        return Err(MS_INVALID_PARAMETER);
                    }
                    if r[n].nsid != to {
                        r[n] = Range { key_gen: r[n].key_gen + 1, lor: r[n].lor, nsid: to, ..Default::default() };
                    }
                }
                7 | 8 => {
                    let mask = if *c == 7 { o.ace_rd[n] } else { o.ace_wr[n] };
                    let allowed = ext::sum_may(o, &s, n, || admin || s.auth.iter().any(|&a| user_n(a, uid_auth_user).is_some_and(|u| mask & (1 << (u - 1)) != 0)));
                    if !allowed {
                        return Err(MS_NOT_AUTHORIZED);
                    }
                    if *c == 7 {
                        r[n].rl = flag()?;
                    } else {
                        r[n].wl = flag()?;
                    }
                }
                _ => return Err(MS_INVALID_PARAMETER),
            }
        }
        // ranges must lie inside their namespace, must not overlap inside it, and a namespace has MAX_RANGES at most
        for (a, x) in r.iter().enumerate() {
            if row_global_ns(a).is_some() {
                continue;
            }
            // a namespace without blocks takes no range (only its global row)
            let size = match ns_slot(x.nsid).map(|k| sizes[k]) {
                Some(NsExtent::Blocks(b)) => b,
                _ => 0,
            };
            if x.len != 0 && x.start.checked_add(x.len).is_none_or(|e| e > size) {
                return Err(MS_INVALID_PARAMETER);
            }
            if x.nsid != 0 && r.iter().enumerate().filter(|(b, y)| y.nsid == x.nsid && row_global_ns(*b).is_none()).count() > MAX_RANGES {
                return Err(MS_INVALID_PARAMETER);
            }
            for (b, y) in r.iter().enumerate().skip(a + 1) {
                if row_global_ns(b).is_none() && y.nsid == x.nsid && x.len != 0 && y.len != 0 && x.start < y.start + y.len && y.start < x.start + x.len {
                    return Err(MS_INVALID_PARAMETER);
                }
            }
        }
        o.ranges = r;
        return Ok(());
    }
    if !admin {
        // a user may set its own password
        if let Some(n) = user_n(uid, uid_cpin_user) {
            if s.auth.contains(&uid_auth_user(n)) {
                return match vals {
                    [(3, v)] => set_lsp_pin(o, uid_auth_user(n), v, |o| &mut o.users[n - 1].pin),
                    _ => Err(MS_INVALID_PARAMETER),
                };
            }
        }
        return Err(MS_NOT_AUTHORIZED);
    }
    for (c, v) in vals {
        match *c {
            3 if uid == UID_CPIN_ADMIN1 => set_lsp_pin(o, UID_AUTH_ADMIN1, v, |o| &mut o.admin1_pin)?,
            3 => {
                if let Some(u) = user_n(uid, uid_cpin_user) {
                    if ext::sum_row(o, u - 1) {
                        return Err(MS_NOT_AUTHORIZED); // a Single User Mode user's password is its own
                    }
                    set_lsp_pin(o, uid_auth_user(u), v, |o| &mut o.users[u - 1].pin)?;
                } else if let Some(n) = (0..ROWS).find(|&n| uid_ace_rd(n) == uid) {
                    o.ace_rd[n] = ace_users(v);
                } else if let Some(n) = (0..ROWS).find(|&n| uid_ace_wr(n) == uid) {
                    o.ace_wr[n] = ace_users(v);
                } else {
                    return Err(MS_INVALID_PARAMETER);
                }
            }
            5 => match user_n(uid, uid_auth_user) {
                Some(u) if ext::sum_row(o, u - 1) => return Err(MS_NOT_AUTHORIZED),
                Some(u) => o.users[u - 1].enabled = v.int().ok_or(MS_INVALID_PARAMETER)? != 0,
                None => return Err(MS_INVALID_PARAMETER),
            },
            _ => return Err(MS_INVALID_PARAMETER),
        }
    }
    Ok(())
}

/// Run one method inside the open session.  Returns (result tokens, method status).
fn method_call(o: &mut Opal, inv: u64, method: u64, args: &[V], sizes: &NsSizes, erase: &mut Erase) -> (Vec<u8>, u8) {
    let Some(s) = o.session.clone() else {
        return (vec![], MS_FAIL);
    };
    if let Some(r) = ext::method(o, &s, inv, method, args) {
        return r; // MBRControl, MBR, DataStore
    }
    let fail = |st: u8| (Vec::new(), st);
    match method {
        UID_M_GET => match get_method(o, &s, inv, args) {
            Ok(b) => (b, MS_OK),
            Err(st) => fail(st),
        },
        UID_M_SET => match set_values(args) {
            None => fail(MS_INVALID_PARAMETER),
            Some(v) => match set_method(o, inv, &v, sizes) {
                Ok(()) => (vec![], MS_OK),
                Err(st) => fail(st),
            },
        },
        UID_M_AUTHENTICATE => {
            let a = args.first().and_then(V::uid);
            let pin = args
                .iter()
                .find_map(|x| match x {
                    V::Named(k, v) if k.int() == Some(0) => match &**v {
                        V::Bytes(b) => Some(b.clone()),
                        _ => None,
                    },
                    _ => None,
                })
                .map(Wiped);
            match (a, pin) {
                (Some(a), Some(pin)) => match try_auth(o, s.sp, a, &pin.0) {
                    Ok(true) => {
                        if let Some(se) = o.session.as_mut() {
                            if !se.auth.contains(&a) {
                                se.auth.push(a);
                            }
                        }
                        (Enc::new().int(1).finish(), MS_OK)
                    }
                    Ok(false) => (Enc::new().int(0).finish(), MS_OK),
                    Err(st) => fail(st),
                },
                _ => fail(MS_INVALID_PARAMETER),
            }
        }
        UID_M_ACTIVATE if s.sp == UID_ADMIN_SP && inv == UID_LOCKING_SP => {
            if !s.write || !is_admin(o, &s) {
                return fail(MS_NOT_AUTHORIZED);
            }
            let sum = match ext::sum_selection(args) {
                Ok(m) => m,
                Err(st) => return fail(st),
            };
            if !o.active {
                o.reset_locking();
                o.active = true;
                o.admin1_pin.wipe();
                o.admin1_pin = o.sid_pin.clone(); // Admin1 starts with the SID password
                if sum != 0 {
                    ext::sum_activate(o, sum); // Single User Mode: those ranges belong to their users
                }
            }
            (vec![], MS_OK)
        }
        UID_M_REVERT if s.sp == UID_ADMIN_SP && inv == UID_ADMIN_SP => {
            // SID, or PSID when the SID password is lost
            if !s.write || !(s.auth.contains(&UID_AUTH_SID) || s.auth.contains(&UID_AUTH_PSID)) {
                return fail(MS_NOT_AUTHORIZED);
            }
            erase_all(sizes, erase);
            let (nt, blocked, salt, epoch, msid) = (o.next_tsn, o.block_sid, o.salt, o.epoch, o.msid_hash);
            *o = Opal::factory(salt, msid);
            o.next_tsn = nt;
            o.block_sid = blocked;
            o.epoch = epoch.wrapping_add(1); // every media key is replaced
            (vec![], MS_OK)
        }
        UID_M_REVERTSP if s.sp == UID_LOCKING_SP => {
            if !s.write || !s.auth.contains(&UID_AUTH_ADMIN1) {
                return fail(MS_NOT_AUTHORIZED);
            }
            erase_all(sizes, erase);
            o.reset_locking();
            o.epoch = o.epoch.wrapping_add(1); // every media key is replaced
            o.txn = None; // the revert is final: it is not undone by an abort (the session, and with it the transaction, is gone)
            o.txn_erase.clear();
            o.session = None;
            (vec![], MS_OK)
        }
        UID_M_GENKEY if s.sp == UID_LOCKING_SP => {
            let row = (0..ROWS).find(|&n| uid_key(n) == inv);
            // Admin1, or in Single User Mode only the range's user
            let admin1 = || s.auth.contains(&UID_AUTH_ADMIN1);
            let may = row.map_or_else(admin1, |n| ext::sum_may(o, &s, n, admin1));
            if !s.write || !may {
                return fail(MS_NOT_AUTHORIZED);
            }
            match row {
                None => fail(MS_INVALID_PARAMETER),
                Some(n) => {
                    o.ranges[n].key_gen += 1;
                    let nsid = o.ranges[n].nsid;
                    let Some(k) = ns_slot(nsid) else { return (vec![], MS_OK) }; // an unassigned row holds no blocks
                    let size = match sizes[k] {
                        NsExtent::Blocks(b) => b,
                        NsExtent::Whole => {
                            erase.push(EraseOp::Whole(nsid)); // the whole namespace
                            return (vec![], MS_OK);
                        }
                        NsExtent::None => 0,
                    };
                    if row_global_ns(n).is_none() {
                        erase.push(EraseOp::Range { nsid, start: o.ranges[n].start, len: o.ranges[n].len });
                    } else {
                        // a global range is everything the namespace's other ranges do not cover
                        let mut at = 0u64;
                        loop {
                            let next = o.ranges.iter().enumerate().filter(|(i, r)| r.nsid == nsid && row_global_ns(*i).is_none() && r.len > 0 && r.start + r.len > at).map(|(_, r)| r.start).min();
                            match next {
                                Some(st) if st <= at => {
                                    let r = o.ranges.iter().enumerate().find(|(i, r)| r.nsid == nsid && row_global_ns(*i).is_none() && r.len > 0 && r.start <= at && at < r.start + r.len).map(|(_, r)| r.start + r.len);
                                    at = r.unwrap_or(at + 1);
                                }
                                Some(st) => {
                                    erase.push(EraseOp::Range { nsid, start: at, len: st - at });
                                    at = st;
                                }
                                None => {
                                    if at < size {
                                        erase.push(EraseOp::Range { nsid, start: at, len: size - at });
                                    }
                                    break;
                                }
                            }
                        }
                    }
                    (vec![], MS_OK)
                }
            }
        }
        _ => fail(MS_INVALID_PARAMETER),
    }
}

/// Cryptographic erase of every namespace the rows can belong to.
fn erase_all(sizes: &NsSizes, erase: &mut Erase) {
    for (&(nsid, _), &size) in GLOBAL.iter().zip(sizes) {
        match size {
            NsExtent::Blocks(len) if len > 0 => erase.push(EraseOp::Range { nsid, start: 0, len }),
            NsExtent::Whole => erase.push(EraseOp::Whole(nsid)),
            _ => {}
        }
    }
}

// ---- media keys (feature `encryption`) -------------------------------------------------------------------------------

/// One locking row as the media key store sees it (the committed state: a transaction's changes count once it commits).
#[cfg(feature = "encryption")]
#[derive(Clone, Copy, Debug)]
pub(crate) struct KeyRow {
    pub row: usize,
    pub nsid: u32,
    pub start: u64,
    pub len: u64,
    pub global: bool,
    /// Key generation (GenKey, a rebinding, a deleted namespace move it on).
    pub kgen: u32,
    /// Read locking is enabled and the range is locked, or locks again at power on: its key is wrapped under the passwords.
    pub sealed: bool,
    /// Read-locked now.
    pub locked: bool,
}

/// (authority number, password key-encryption key) pairs handed from Opal to the key store.
#[cfg(feature = "encryption")]
pub(crate) type AuthKeks = Vec<(u8, crate::crypto::keystore::Kek)>;

/// Record `k` as the key-encryption key of Locking SP authority `auth` (replacing an earlier one); an authority the key store does not
/// number is not recorded.
#[cfg(feature = "encryption")]
fn put_kek(v: &mut AuthKeks, auth: u64, k: crate::crypto::keystore::Kek) {
    let Some(n) = lsp_authority_number(auth) else { return };
    v.retain(|(a, _)| *a != n);
    v.push((n, k));
}

/// A Locking SP authority's new password, from a C_PIN Set: its verifier goes where `slot` says (the old value wiped), and (feature
/// `encryption`) its key-encryption key to the media key store, from the one stretch.
fn set_lsp_pin(o: &mut Opal, auth: u64, v: &V, slot: impl FnOnce(&mut Opal) -> &mut Vec<u8>) -> Result<(), u8> {
    let V::Bytes(new) = v else { return Err(MS_INVALID_PARAMETER) };
    let salt = o.salt;
    let st = stretch(&salt, new);
    let d = slot(o);
    d.wipe();
    *d = if new.is_empty() { Vec::new() } else { verifier(&st).to_vec() };
    #[cfg(feature = "encryption")]
    put_kek(&mut o.pin_keks, auth, crate::crypto::keystore::password_kek(&st));
    #[cfg(not(feature = "encryption"))]
    let _ = auth;
    Ok(())
}

/// A Locking SP authority as the key store numbers it: Admin1 is 0, User *n* is *n*.  One byte in the NOR key record instead of an
/// 8-byte UID; `None` for any other authority (only these have passwords that open the Locking SP key).
#[cfg(feature = "encryption")]
fn lsp_authority_number(uid: u64) -> Option<u8> {
    if uid == UID_AUTH_ADMIN1 {
        return Some(0);
    }
    (1..=USERS).find(|&n| uid_auth_user(n) == uid).and_then(|n| u8::try_from(n).ok())
}

#[cfg(feature = "encryption")]
impl Ssd {
    /// `f` on each row of the NVM namespaces (NSID 1 and the dynamic ones), in row order: each has a media key.
    pub(crate) fn opal_each_key_row(&self, mut f: impl FnMut(KeyRow)) {
        let o = self.opal.inner.borrow();
        let (ranges, active) = match o.txn.as_deref() {
            Some(s) => (&s.ranges, s.active),
            None => (&o.ranges, o.active),
        };
        let nvm = ranges.iter().enumerate().filter(|(_, r)| r.nsid == NSID || (NS_DYN_FIRST..NS_DYN_FIRST + NS_DYN_COUNT).contains(&r.nsid));
        for (n, r) in nvm {
            f(KeyRow { row: n, nsid: r.nsid, start: r.start, len: r.len, global: row_global_ns(n).is_some(), kgen: r.key_gen, sealed: active && r.rle && (r.rl || r.lor), locked: active && r.rle && r.rl });
        }
    }

    /// (revert epoch, key-encryption keys of authorities that authenticated, of passwords set and committed).
    /// Authorities are numbered for the key store (see [`lsp_authority_number`]).
    pub(crate) fn opal_take_keks(&self) -> (u32, AuthKeks, AuthKeks) {
        let mut o = self.opal.inner.borrow_mut();
        let auth = core::mem::take(&mut o.auth_keks);
        let pins = if o.txn.is_none() { core::mem::take(&mut o.pin_keks) } else { Vec::new() };
        (o.epoch, auth, pins)
    }

    pub(crate) fn opal_session_open(&self) -> bool {
        self.opal.inner.borrow().session.is_some()
    }
}

// ---- host API -----------------------------------------------------------------------------------------------------

/// An open TCG session as the host sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TcgSession {
    pub tsn: u32,
    pub hsn: u32,
}

impl Ssd {
    #[cfg(feature = "host")]
    /// Security Send of `data` (ComPacket or any other payload).
    pub async fn security_send(&self, secp: u8, spsp: u16, data: &[u8]) -> NvmeStatus {
        let buf = self.admin_buf();
        self.host_copy_in(buf, data);
        let mut c = AdminCmd { opcode: OP_SECURITY_SEND, ..Default::default() };
        c.prp1 = buf;
        c.prp2 = if data.len() > PAGE_SIZE { buf + PAGE_SIZE as u64 } else { 0 }; // the admin buffer is two contiguous pages
        c.cdw10 = u32::from(secp) << 24 | u32::from(spsp) << 8;
        c.cdw11 = data.len() as u32;
        let st = self.admin(c).await.status;
        self.host_fill(buf, data.len(), 0); // the host's copy of the payload (it may carry passwords) is cleared too
        st
    }

    #[cfg(feature = "host")]
    /// Security Receive of up to `len` bytes.
    pub async fn security_receive(&self, secp: u8, spsp: u16, len: usize) -> Result<Vec<u8>, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, len, 0);
        let mut c = AdminCmd { opcode: OP_SECURITY_RECEIVE, ..Default::default() };
        c.prp1 = buf;
        c.prp2 = if len > PAGE_SIZE { buf + PAGE_SIZE as u64 } else { 0 };
        c.cdw10 = u32::from(secp) << 24 | u32::from(spsp) << 8;
        c.cdw11 = len as u32;
        let r = self.admin(c).await;
        if !r.status.is_success() {
            self.host_fill(buf, len, 0);
            return Err(r.status);
        }
        let out = self.host_copy_out(buf, len);
        self.host_fill(buf, len, 0); // the host's buffer is cleared once the response has been copied out
        Ok(out)
    }

    #[cfg(feature = "host")]
    /// Level 0 Discovery.
    pub async fn opal_discovery(&self) -> Result<Level0, NvmeStatus> {
        Ok(parse_level0(&self.security_receive(SECP_TCG, 1, 512).await?))
    }

    #[cfg(feature = "host")]
    /// Send one packet and read the response payload (empty when there is none).
    pub async fn tcg_exchange(&self, tsn: u32, hsn: u32, payload: &[u8]) -> Result<Vec<u8>, NvmeStatus> {
        let st = self.security_send(SECP_TCG, COMID_BASE, &wrap_compacket(COMID_BASE, tsn, hsn, payload)).await;
        if !st.is_success() {
            return Err(st);
        }
        let r = self.security_receive(SECP_TCG, COMID_BASE, SEC_XFER_MAX).await?;
        Ok(unwrap_compacket(&r).map(|x| x.3).unwrap_or_default())
    }

    #[cfg(feature = "host")]
    /// Method call outside a session (Session Manager): returns (results, status).
    async fn tcg_sm_call(&self, method: u64, args: Enc) -> Result<(Vec<V>, u8), NvmeStatus> {
        let p = Enc::new().tok(T_CALL).uid(UID_SMUID).uid(method).start_list().tok_all(&args.finish()).end_list().tok(T_END_DATA).start_list().int(0).int(0).int(0).end_list().finish();
        let r = self.tcg_exchange(0, 0, &p).await?;
        Ok(split_response(&r))
    }

    #[cfg(feature = "host")]
    /// Properties of the TPer as (name, value).
    pub async fn opal_properties(&self) -> Result<Vec<(String, u64)>, u8> {
        let (res, st) = self.tcg_sm_call(UID_M_PROPERTIES, Enc::new()).await.map_err(|_| MS_FAIL)?;
        if st != MS_OK {
            return Err(st);
        }
        let mut out = Vec::new();
        if let Some(V::List(l)) = res.first() {
            for x in l {
                if let V::Named(k, v) = x {
                    if let (V::Bytes(k), Some(v)) = (&**k, v.int()) {
                        out.push((String::from_utf8_lossy(k).into_owned(), v));
                    }
                }
            }
        }
        Ok(out)
    }

    #[cfg(feature = "host")]
    /// StartSession on `sp` (write session), authenticating `auth` with `pin` when given.
    pub async fn opal_start_session(&self, sp: u64, write: bool, auth: Option<(u64, &[u8])>) -> Result<TcgSession, u8> {
        let hsn = 0x69;
        let mut a = Enc::new().int(hsn).uid(sp).int(u64::from(write));
        if let Some((id, pin)) = auth {
            a = a.named_bytes(0, pin).tok(T_START_NAME).int(3).uid(id).tok(T_END_NAME);
        }
        let p = Enc::new().tok(T_CALL).uid(UID_SMUID).uid(UID_M_START_SESSION).start_list().tok_all(&a.finish()).end_list().tok(T_END_DATA).start_list().int(0).int(0).int(0).end_list().finish();
        let r = self.tcg_exchange(0, 0, &p).await.map_err(|_| MS_FAIL)?;
        let top = parse_tokens(&r).ok_or(MS_FAIL)?;
        if top.first() == Some(&V::Tok(T_CALL)) {
            if let Some(V::List(l)) = top.get(3) {
                if let (Some(h), Some(t)) = (l.first().and_then(V::int), l.get(1).and_then(V::int)) {
                    return Ok(TcgSession { tsn: t as u32, hsn: h as u32 });
                }
            }
            return Err(MS_FAIL);
        }
        Err(split_response(&r).1)
    }

    #[cfg(feature = "host")]
    /// Call `method` on `inv` inside `s`; returns the result list contents or the method status.
    pub async fn opal_method(&self, s: &TcgSession, inv: u64, method: u64, args: Enc) -> Result<Vec<V>, u8> {
        let p = Enc::new().tok(T_CALL).uid(inv).uid(method).start_list().tok_all(&args.finish()).end_list().tok(T_END_DATA).start_list().int(0).int(0).int(0).end_list().finish();
        let r = self.tcg_exchange(s.tsn, s.hsn, &p).await.map_err(|_| MS_FAIL)?;
        let (res, st) = split_response(&r);
        if st != MS_OK {
            return Err(st);
        }
        Ok(res)
    }

    #[cfg(feature = "host")]
    pub async fn opal_end_session(&self, s: &TcgSession) -> bool {
        matches!(self.tcg_exchange(s.tsn, s.hsn, &[T_END_SESSION]).await, Ok(r) if r == [T_END_SESSION])
    }

    #[cfg(feature = "host")]
    /// Get columns `lo..=hi` of a row.
    pub async fn opal_get(&self, s: &TcgSession, uid: u64, lo: u64, hi: u64) -> Result<Vec<(u64, V)>, u8> {
        let a = Enc::new().start_list().named_int(3, lo).named_int(4, hi).end_list();
        let r = self.opal_method(s, uid, UID_M_GET, a).await?;
        let mut out = Vec::new();
        if let Some(V::List(l)) = r.first() {
            for x in l {
                if let V::Named(k, v) = x {
                    out.push((k.int().unwrap_or(0), (**v).clone()));
                }
            }
        }
        Ok(out)
    }

    #[cfg(feature = "host")]
    /// Start Transaction (one level): the changes the next methods make are kept only if it is ended with a commit.
    pub async fn opal_start_transaction(&self, s: &TcgSession) -> Result<(), u8> {
        let r = self.tcg_exchange(s.tsn, s.hsn, &[T_START_TRANSACTION, 0]).await.map_err(|_| MS_FAIL)?;
        match r.as_slice() {
            [T_START_TRANSACTION, 0] => Ok(()),
            [T_START_TRANSACTION, st] => Err(*st),
            _ => Err(MS_FAIL),
        }
    }

    #[cfg(feature = "host")]
    /// End Transaction: `commit` keeps the changes, otherwise they are undone.
    pub async fn opal_end_transaction(&self, s: &TcgSession, commit: bool) -> Result<(), u8> {
        let r = self.tcg_exchange(s.tsn, s.hsn, &[T_END_TRANSACTION, u8::from(!commit)]).await.map_err(|_| MS_FAIL)?;
        match r.as_slice() {
            [T_END_TRANSACTION, 0] => Ok(()),
            [T_END_TRANSACTION, st] => Err(*st),
            _ => Err(MS_FAIL),
        }
    }

    #[cfg(feature = "host")]
    /// Set columns of a row.
    pub async fn opal_set(&self, s: &TcgSession, uid: u64, vals: &[(u64, V)]) -> Result<(), u8> {
        let mut e = Enc::new().tok(T_START_NAME).int(1).start_list();
        for (c, v) in vals {
            e = e.tok(T_START_NAME).int(*c).v(v).tok(T_END_NAME);
        }
        let e = e.end_list().tok(T_END_NAME);
        self.opal_method(s, uid, UID_M_SET, e).await.map(|_| ())
    }

    #[cfg(feature = "host")]
    pub async fn opal_authenticate(&self, s: &TcgSession, auth: u64, pin: &[u8]) -> Result<bool, u8> {
        let a = Enc::new().uid(auth).named_bytes(0, pin);
        let r = self.opal_method(s, UID_THISSP, UID_M_AUTHENTICATE, a).await?;
        Ok(r.first().and_then(V::int) == Some(1))
    }

    #[cfg(feature = "host")]
    /// Take ownership in one step: SID password set to `pin` from the MSID (Admin SP).
    pub async fn opal_take_ownership(&self, pin: &[u8]) -> Result<(), u8> {
        let s = self.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, MSID))).await?;
        let r = self.opal_set(&s, UID_CPIN_SID, &[(3, V::Bytes(pin.to_vec()))]).await;
        self.opal_end_session(&s).await;
        r
    }

    #[cfg(feature = "host")]
    /// Block SID Authentication (security protocol 02h, ComID 0005h): SID authentication is refused until the next power cycle.
    pub async fn opal_block_sid(&self) -> NvmeStatus {
        let mut d = [0u8; 512];
        d[0] = 1;
        self.security_send(SECP_BLOCK_SID, SPSP_BLOCK_SID, &d).await
    }

    #[cfg(feature = "host")]
    /// Revert the whole drive with the PSID (physical presence): erases every namespace's locked data, returns the SID password to MSID
    /// and deactivates the Locking SP.  Works without knowing the SID password.
    pub async fn opal_psid_revert(&self, psid: &[u8]) -> Result<(), u8> {
        let s = self.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_PSID, psid))).await?;
        let r = self.opal_method(&s, UID_ADMIN_SP, UID_M_REVERT, Enc::new()).await.map(|_| ());
        self.opal_end_session(&s).await;
        r
    }

    #[cfg(feature = "host")]
    /// Activate the Locking SP (SID session); Admin1's password starts as the SID password.
    pub async fn opal_activate(&self, sid_pin: &[u8]) -> Result<(), u8> {
        let s = self.opal_start_session(UID_ADMIN_SP, true, Some((UID_AUTH_SID, sid_pin))).await?;
        let r = self.opal_method(&s, UID_LOCKING_SP, UID_M_ACTIVATE, Enc::new()).await.map(|_| ());
        self.opal_end_session(&s).await;
        r
    }
}

#[cfg_attr(not(feature = "host"), allow(dead_code))]
/// Split a response payload into (results inside the first list, method status).
fn split_response(r: &[u8]) -> (Vec<V>, u8) {
    match parse_tokens(r) {
        Some(top) if top.len() >= 3 => {
            let res = match &top[0] {
                V::List(l) => l.clone(),
                _ => vec![],
            };
            let st = match top.get(2) {
                Some(V::List(l)) => l.first().and_then(V::int).unwrap_or(u64::from(MS_FAIL)) as u8,
                _ => MS_FAIL,
            };
            (res, st)
        }
        _ => (vec![], MS_FAIL),
    }
}
