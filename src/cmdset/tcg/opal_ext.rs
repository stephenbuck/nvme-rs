//! Opal additions, each behind its own feature (a child module of `opal.rs`, so it reaches the TPer state directly):
//!
//! * `opal-random`: the **Random** method (on ThisSP, any session): up to 32 bytes from the drive's protocol random generator.
//! * `opal-mbr`: the **MBR shadow**: the MBRControl table (Enable, Done, DoneOnReset) and the MBR byte table.  While the Locking SP is active,
//!   Enable is set and Done is not, reads of NSID 1's first [`MBR_BLOCKS`] blocks return the MBR table (a pre-boot authentication image)
//!   and writes there are refused.  The table is [`MBR_SIZE`] bytes, far below the SSC's minimum, and lives in RAM (it survives a power
//!   cycle of this model, not a restart of the process); MBRControl is in the durable record.
//! * `opal-datastore`: the **DataStore** byte table ([`DATASTORE_SIZE`] bytes; Admin1 reads and writes it), kept like the MBR table.
//! * `opal-sum`: **Single User Mode**: Activate may name ranges (or the whole Locking table) in SingleUserSelectionList; each such range then
//!   belongs to its user (the global range to User1, range n to User n+1), who alone may lock, unlock, configure and erase it and set
//!   its password; Admin1 cannot.  Reactivate is not modelled.
//! * `opal-sessions`: **session timeouts** (StartSession's SessionTimeout, else [`DEF_SESSION_TIMEOUT_MS`]; an idle session is ended
//!   before the next packet is looked at) and **ComID management** (Security protocol 02h on the ComID: VERIFY_COMID_VALID, STACK_RESET).
//!
//! UIDs, column numbers and layouts are from memory of the TCG Storage Core and Opal SSC specifications, unchecked.

#[allow(unused_imports)] // which ones are used depends on the features
use super::*;

/// Random (method of `ThisSP`).
pub const UID_M_RANDOM: u64 = 0x0000_0006_0000_0601;
/// The `MBRControl` table's one row.
pub const UID_MBRCONTROL: u64 = 0x0000_0803_0000_0001;
/// The MBR byte table.
pub const UID_MBR: u64 = 0x0000_0804_0000_0000;
/// The `DataStore` byte table.
pub const UID_DATASTORE: u64 = 0x0000_1001_0000_0000;
/// The Locking table (Single User Mode: "every range").
pub const UID_LOCKING_TABLE: u64 = 0x0000_0802_0000_0000;

/// MBR table size.
pub const MBR_SIZE: usize = 128 * 1024;
/// The blocks of NSID 1 the shadow covers.
pub const MBR_BLOCKS: u64 = (MBR_SIZE / PAGE_SIZE) as u64;
/// `DataStore` table size.
pub const DATASTORE_SIZE: usize = 8 * 1024;
/// The session timeout when `StartSession` names none (milliseconds), and the bounds a host may ask for.
pub const DEF_SESSION_TIMEOUT_MS: u64 = 30_000;
pub const MIN_SESSION_TIMEOUT_MS: u64 = 1_000;
pub const MAX_SESSION_TIMEOUT_MS: u64 = 600_000;

/// `ComID` management request codes (Security protocol 02h).
pub const COMID_VERIFY: u32 = 1;
pub const COMID_STACK_RESET: u32 = 2;

/// What the extensions add to the `TPer` state.
#[derive(Clone, Debug, Default)]
pub(super) struct Ext {
    pub mbr_enable: bool,
    pub mbr_done: bool,
    /// `DoneOnReset` contains "power cycle": Done clears at power on.
    pub mbr_done_on_reset: bool,
    pub mbr: Vec<u8>,
    pub datastore: Vec<u8>,
    /// Rows in Single User Mode (bit n = row n).
    pub sum: u32,
    /// The answer to the last `ComID` management request.
    pub comid_reply: Option<Vec<u8>>,
}

impl Ext {
    pub(super) fn new() -> Self {
        Ext { mbr_done_on_reset: true, ..Default::default() }
    }
    /// The parts a power cycle changes.
    pub(super) fn power_on(&mut self) {
        if self.mbr_done_on_reset {
            self.mbr_done = false;
        }
        self.comid_reply = None;
    }
    /// Durable part: flags u8 (bit 0 Enable, bit 1 `DoneOnReset`, bit 2 Done), SUM rows u32.
    pub(super) fn durable_into(&self, v: &mut Vec<u8>) {
        v.push(u8::from(self.mbr_enable) | u8::from(self.mbr_done_on_reset) << 1 | u8::from(self.mbr_done) << 2);
        v.extend_from_slice(&self.sum.to_le_bytes());
    }
    pub(super) fn read_durable(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let f = r.u8()?;
        (self.mbr_enable, self.mbr_done_on_reset, self.mbr_done) = (f & 1 != 0, f & 2 != 0, f & 4 != 0);
        self.sum = r.u32()?;
        Some(())
    }
    pub(super) const DURABLE_LEN: usize = 5;
}

/// The user who owns row `n` in Single User Mode (global range: User1; range n: User n+1).
pub(super) fn sum_owner(n: usize) -> Option<u64> {
    (n < USERS).then(|| uid_auth_user(n + 1))
}

/// Is row `n` in Single User Mode?  (Then Admin1 loses its powers over the row, and its user is the only one with them.)
pub(super) fn sum_row(o: &Opal, n: usize) -> bool {
    cfg!(feature = "opal-sum") && o.ext.sum >> n & 1 != 0
}

/// May this session act on row `n`?  In Single User Mode only the row's user may; otherwise `otherwise` decides.
pub(super) fn sum_may(o: &Opal, s: &Session, n: usize, otherwise: impl FnOnce() -> bool) -> bool {
    if sum_row(o, n) { sum_owner(n).is_some_and(|u| s.auth.contains(&u)) } else { otherwise() }
}

/// The `SingleUserSelectionList` of an Activate (named argument 0x060000): the rows it puts in Single User Mode.
pub(super) fn sum_selection(args: &[V]) -> Result<u32, u8> {
    let mut m = 0u32;
    for a in args {
        if let V::Named(k, v) = a {
            if k.int() != Some(0x06_0000) {
                continue;
            }
            if !cfg!(feature = "opal-sum") {
                return Err(MS_INVALID_PARAMETER);
            }
            let uids: Vec<u64> = match &**v {
                V::List(l) => l.iter().filter_map(V::uid).collect(),
                x => x.uid().into_iter().collect(),
            };
            for u in uids {
                if u == UID_LOCKING_TABLE {
                    m |= (1 << USERS) - 1; // the global range and ranges 1..=7: one user each
                } else {
                    match (0..USERS).find(|&n| uid_range(n) == u) {
                        Some(n) => m |= 1 << n,
                        None => return Err(MS_INVALID_PARAMETER),
                    }
                }
            }
        }
    }
    Ok(m)
}

/// Rows put in Single User Mode by an Activate: their users are enabled, with an empty password until they set one.
pub(super) fn sum_activate(o: &mut Opal, rows: u32) {
    o.ext.sum = rows;
    for n in 0..USERS {
        if rows >> n & 1 != 0 {
            o.users[n].enabled = true;
            o.users[n].pin.wipe();
            o.users[n].pin = Vec::new();
        }
    }
}

/// `CellBlock` rows of a byte-table Get (startRow 1, endRow 2, inclusive).
fn rows(args: &[V], size: usize) -> Result<(usize, usize), u8> {
    let (mut lo, mut hi) = (0usize, size.saturating_sub(1));
    if let Some(V::List(cb)) = args.first() {
        for x in cb {
            if let V::Named(k, v) = x {
                match (k.int(), v.int()) {
                    (Some(1), Some(n)) => lo = usize::try_from(n).map_err(|_| MS_INVALID_PARAMETER)?,
                    (Some(2), Some(n)) => hi = usize::try_from(n).map_err(|_| MS_INVALID_PARAMETER)?,
                    _ => {}
                }
            }
        }
    }
    if lo > hi || hi >= size || hi - lo + 1 > SEC_XFER_MAX - 256 {
        return Err(MS_INVALID_PARAMETER);
    }
    Ok((lo, hi))
}

/// A byte-table Set: Where (named 0) = offset, Values (named 1) = bytes.
fn write_at(tbl: &mut Vec<u8>, size: usize, args: &[V]) -> Result<(), u8> {
    let (mut at, mut data) = (0usize, None);
    for a in args {
        if let V::Named(k, v) = a {
            match (k.int(), &**v) {
                (Some(0), x) => at = x.int().and_then(|n| usize::try_from(n).ok()).ok_or(MS_INVALID_PARAMETER)?,
                (Some(1), V::Bytes(b)) => data = Some(b),
                _ => {}
            }
        }
    }
    let d = data.ok_or(MS_INVALID_PARAMETER)?;
    if at.checked_add(d.len()).is_none_or(|e| e > size) {
        return Err(MS_INVALID_PARAMETER);
    }
    if tbl.len() < size {
        tbl.resize(size, 0);
    }
    tbl[at..at + d.len()].copy_from_slice(d);
    Ok(())
}

fn read_at(tbl: &[u8], lo: usize, hi: usize) -> Vec<u8> {
    let mut b = vec![0u8; hi - lo + 1];
    if lo < tbl.len() {
        let n = (tbl.len().min(hi + 1)) - lo;
        b[..n].copy_from_slice(&tbl[lo..lo + n]);
    }
    Enc::new().bytes(&b).finish()
}

/// Methods on the extensions' tables; `None` when `inv` is not one of them.
pub(super) fn method(o: &mut Opal, s: &Session, inv: u64, method: u64, args: &[V]) -> Option<(Vec<u8>, u8)> {
    let admin = s.sp == UID_LOCKING_SP && s.auth.contains(&UID_AUTH_ADMIN1);
    let r = |x: Result<Vec<u8>, u8>| Some(x.map_or_else(|st| (Vec::new(), st), |b| (b, MS_OK)));
    match inv {
        UID_MBRCONTROL if cfg!(feature = "opal-mbr") && s.sp == UID_LOCKING_SP => match method {
            UID_M_GET => {
                if s.auth.len() < 2 {
                    return r(Err(MS_NOT_AUTHORIZED));
                }
                let e = &o.ext;
                let dor = if e.mbr_done_on_reset { V::List(vec![V::Int(0)]) } else { V::List(vec![]) };
                let enc = Enc::new().start_list().v(&V::named(1, V::Int(u64::from(e.mbr_enable)))).v(&V::named(2, V::Int(u64::from(e.mbr_done)))).v(&V::named(3, dor)).end_list();
                r(Ok(enc.finish()))
            }
            UID_M_SET => {
                if !admin || !s.write {
                    return r(Err(MS_NOT_AUTHORIZED));
                }
                let Some(vals) = set_values(args) else { return r(Err(MS_INVALID_PARAMETER)) };
                // staged, so that a bad value changes nothing (the shadow itself is not copied)
                let e = &o.ext;
                let (mut enable, mut done, mut dor) = (e.mbr_enable, e.mbr_done, e.mbr_done_on_reset);
                for (c, v) in &vals {
                    match (*c, v) {
                        (1, V::Int(x)) => enable = *x != 0,
                        (2, V::Int(x)) => done = *x != 0,
                        (3, V::List(l)) => dor = l.contains(&V::Int(0)),
                        _ => return r(Err(MS_INVALID_PARAMETER)),
                    }
                }
                (o.ext.mbr_enable, o.ext.mbr_done, o.ext.mbr_done_on_reset) = (enable, done, dor);
                r(Ok(Vec::new()))
            }
            _ => r(Err(MS_INVALID_PARAMETER)),
        },
        UID_MBR | UID_DATASTORE if s.sp == UID_LOCKING_SP => {
            let (on, size) = if inv == UID_MBR { (cfg!(feature = "opal-mbr"), MBR_SIZE) } else { (cfg!(feature = "opal-datastore"), DATASTORE_SIZE) };
            if !on {
                return None;
            }
            if !admin || (method == UID_M_SET && !s.write) {
                return r(Err(MS_NOT_AUTHORIZED));
            }
            let tbl = if inv == UID_MBR { &mut o.ext.mbr } else { &mut o.ext.datastore };
            match method {
                UID_M_GET => r(rows(args, size).map(|(lo, hi)| read_at(tbl, lo, hi))),
                UID_M_SET => r(write_at(tbl, size, args).map(|()| Vec::new())),
                _ => r(Err(MS_INVALID_PARAMETER)),
            }
        }
        _ => None,
    }
}

/// Random: `count` (the first argument, 1..=32) random bytes.
pub(super) fn random(rng: &crate::crypto::rng::SecretRng, args: &[V]) -> (Vec<u8>, u8) {
    match args.first().and_then(V::int) {
        Some(n @ 1..=32) => {
            let mut b = vec![0u8; usize::from(n as u8)]; // 1..=32: fits
            rng.fill(&mut b);
            let e = Enc::new().bytes(&b).finish();
            b.wipe();
            (e, MS_OK)
        }
        _ => (Vec::new(), MS_INVALID_PARAMETER),
    }
}

/// The `SessionTimeout` of a `StartSession` (named argument 5, milliseconds), checked against the bounds.
pub(super) fn session_timeout(args: &[V]) -> Result<u64, u8> {
    let mut t = DEF_SESSION_TIMEOUT_MS;
    for a in args {
        if let V::Named(k, v) = a {
            if k.int() == Some(5) {
                t = v.int().ok_or(MS_INVALID_PARAMETER)?;
                if !(MIN_SESSION_TIMEOUT_MS..=MAX_SESSION_TIMEOUT_MS).contains(&t) {
                    return Err(MS_INVALID_PARAMETER);
                }
            }
        }
    }
    Ok(t)
}

impl Ssd {
    /// MBR shadow: fill `page` with block `lba` (namespace-relative) of NSID 1 when the shadow covers it.
    #[cfg(feature = "opal-mbr")]
    pub(crate) fn opal_mbr_fill(&self, nsid: u32, lba: u64, page: &mut [u8]) -> bool {
        if nsid != NSID || lba >= MBR_BLOCKS {
            return false;
        }
        let o = self.opal.inner.borrow();
        if !(o.active && o.ext.mbr_enable && !o.ext.mbr_done) {
            return false;
        }
        page.fill(0);
        let Ok(lba) = usize::try_from(lba) else { return false }; // below MBR_BLOCKS (checked above)
        let off = lba * PAGE_SIZE;
        if off < o.ext.mbr.len() {
            let n = (o.ext.mbr.len() - off).min(PAGE_SIZE);
            page[..n].copy_from_slice(&o.ext.mbr[off..off + n]);
        }
        true
    }

    /// Does the MBR shadow refuse a write of `lba .. lba + n` of `nsid` (namespace-relative)?
    pub(crate) fn opal_mbr_denies_write(&self, nsid: u32, lba: u64, n: u64) -> bool {
        let o = self.opal.inner.borrow();
        nsid == NSID && o.active && o.ext.mbr_enable && !o.ext.mbr_done && lba < MBR_BLOCKS && n > 0
    }

    /// `ComID` management request (Security Send, protocol 02h, SPSP = the `ComID`).
    pub(crate) fn opal_comid_request(&self, spsp: u16, d: &[u8]) -> NvmeStatus {
        if d.len() < 8 || u16::from_be_bytes([d[0], d[1]]) != spsp {
            return NvmeStatus::INVALID_FIELD;
        }
        let code = u32::from_be_bytes([d[4], d[5], d[6], d[7]]);
        let data: Vec<u8> = match code {
            COMID_VERIFY => {
                // ComID state: 2 issued (static ComID, no session), 3 associated (a session is open); then three empty 10-byte times
                let st: u32 = if spsp != COMID_BASE { 0 } else if self.opal.inner.borrow().session.is_some() { 3 } else { 2 };
                let mut v = st.to_be_bytes().to_vec();
                v.resize(4 + 30, 0);
                v
            }
            COMID_STACK_RESET => {
                if spsp == COMID_BASE {
                    self.opal_stack_reset();
                }
                u32::from(spsp != COMID_BASE).to_be_bytes().to_vec() // 0 = success
            }
            _ => return NvmeStatus::INVALID_FIELD,
        };
        let mut r = Vec::with_capacity(12 + data.len());
        r.extend_from_slice(&d[0..8]);
        r.extend_from_slice(&[0, 0]);
        r.extend_from_slice(&u16::try_from(data.len()).unwrap_or(u16::MAX).to_be_bytes()); // a few bytes
        r.extend_from_slice(&data);
        self.opal.inner.borrow_mut().ext.comid_reply = Some(r);
        NvmeStatus::SUCCESS
    }

    /// The answer to the last `ComID` management request (an empty one, with only the header, when there is none).
    pub(crate) fn opal_comid_reply(&self, spsp: u16) -> Vec<u8> {
        self.opal.inner.borrow_mut().ext.comid_reply.take().unwrap_or_else(|| {
            let mut v = vec![0u8; 12];
            v[0..2].copy_from_slice(&spsp.to_be_bytes());
            v
        })
    }

    /// Opal MBR shadow, for the shell: (enabled, done, done on reset).
    pub fn opal_mbr_state(&self) -> (bool, bool, bool) {
        let o = self.opal.inner.borrow();
        (o.ext.mbr_enable, o.ext.mbr_done, o.ext.mbr_done_on_reset)
    }

    /// Rows in Single User Mode (bit n = row n), for the shell.
    pub fn opal_sum_rows(&self) -> u32 {
        self.opal.inner.borrow().ext.sum
    }
}
