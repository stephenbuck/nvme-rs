//! Identify lists and structures: **16h** Namespace Granularity List, **17h** UUID List, **18h** Domain List,
//! **19h** Endurance Group List, **1Ah** allocated NSID list and **1Bh** allocated namespace structure per I/O command set,
//! **1Ch** I/O Command Set data structure.
//!
//! Layouts, CNS values and field positions are from memory of the NVMe specification and are **unverified**; the Domain List
//! and the I/O Command Set data structure are the least certain.
//!
//! * **16h** (1.4+): bytes 0..3 attributes (0), byte 4 NOD (descriptors - 1), 16-byte descriptors from byte 16: `u64` namespace
//!   size granularity, `u64` namespace capacity granularity, both in bytes.  One descriptor: one block ([`PAGE_SIZE`]), since
//!   Namespace Management takes any block count.  CTRATT bit 7 advertises it.
//! * **17h** (1.4+): 128 entries of 32 bytes; byte 0 bits 1:0 = UUID association (1 = vendor specific), bytes 16..31 = the UUID.
//!   Entry `i` is UUID index `i + 1`.  The controller has [`UUIDS`].  CTRATT bit 9 advertises it.
//! * **18h** (2.0+): bytes 0..1 = number of domain entries, 128-byte entries from byte 16: `u16` domain id, 128-bit total domain
//!   capacity (byte 16), unallocated domain capacity (byte 32), maximum endurance group domain capacity (byte 48), all in bytes
//!   (low 8 bytes filled).  One domain, id 1 ([`DOMAIN_ID`]), holding the whole drive.  CDW11 bits 15:0 = first domain id returned.
//! * **19h** (2.0+): `u16` number of identifiers at byte 0, then `u16` ids ascending from byte 2.  One endurance group, id 1
//!   ([`ENDURANCE_GROUP_ID`]), with every namespace in it.  CDW11 bits 15:0 = first id returned.  The Endurance Group Information log (09h),
//!   the events log (0Fh) and FID 18h exist (`logpages.rs`, `eg_event.rs`); CTRATT bit 4 (Endurance Groups) is set and Identify Namespace
//!   reports ENDGID 1.  The group is one fixed id: there is no Endurance Group management (Capacity Management).
//! * **1Ah** (2.0+): like 10h (allocated NSIDs above CDW1.NSID) but only namespaces of the command set in CDW11 bits 31:24.
//! * **1Bh** (2.0+): like 05h (command set specific Identify Namespace, CSI in CDW11 bits 31:24) but for an allocated namespace
//!   that need not be attached; a managed NSID that is not allocated returns zeros.
//! * **1Ch** (2.0+): 512 `u64` I/O command set combination vectors, bit *n* = the command set with CSI *n*.  Vector 0 = every command
//!   set this build has; vector 1 is the same without the computational sets (when the build has them) and the last is NVM alone; the
//!   rest are zero.  FID 19h selects one (the index in CDW11 bits 8:0), and the command sets it leaves out stop being active at once.
//!   CDW11 bits 15:0 of the Identify are ignored.

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;

pub const CNS_NS_GRANULARITY: u8 = 0x16;
pub const CNS_UUID_LIST: u8 = 0x17;
pub const CNS_DOMAIN_LIST: u8 = 0x18;
pub const CNS_ENDURANCE_GROUP_LIST: u8 = 0x19;
pub const CNS_ALLOC_NS_LIST_CS: u8 = 0x1A;
pub const CNS_ALLOC_NS_CS: u8 = 0x1B;
pub const CNS_IO_CMD_SET: u8 = 0x1C;

/// CTRATT bits set by these lists.
pub const CTRATT_NS_GRANULARITY: u32 = 1 << 7;
pub const CTRATT_UUID_LIST: u32 = 1 << 9;

pub const DOMAIN_ID: u16 = 1;
pub const ENDURANCE_GROUP_ID: u16 = 1;
/// Identify Controller CTRATT bit 4: Endurance Groups supported.
pub const CTRATT_EGS: u32 = 1 << 4;
/// The controller's UUIDs (UUID index 1 and 2), vendor specific association.
pub const UUIDS: [[u8; 16]; 2] = [*b"EmbassySsdDmaFW\x01", *b"EmbassySsdDmaFW\x02"];
const UUID_ENTRIES: usize = 128;
const VECTORS: usize = 512;

/// Does this CNS belong to these lists at version `ver`?
#[must_use]
pub fn is_idlist_cns(cns: u8, ver: NvmeVersion) -> bool {
    match cns {
        CNS_NS_GRANULARITY | CNS_UUID_LIST => true,
        CNS_DOMAIN_LIST | CNS_ENDURANCE_GROUP_LIST | CNS_ALLOC_NS_LIST_CS | CNS_ALLOC_NS_CS | CNS_IO_CMD_SET => ver >= NvmeVersion::V2_0,
        _ => false,
    }
}

pub fn write_ns_granularity(b: &mut [u8]) {
    b[4] = 0; // NOD: one descriptor
    put_u64(b, 16, PAGE_SIZE as u64); // namespace size granularity
    put_u64(b, 24, PAGE_SIZE as u64); // namespace capacity granularity
}

pub fn write_uuid_list(b: &mut [u8]) {
    debug_assert!(UUIDS.len() <= UUID_ENTRIES);
    for (i, u) in UUIDS.iter().enumerate() {
        b[32 * i] = 1;
        b[32 * i + 16..32 * i + 32].copy_from_slice(u);
    }
}

pub fn write_endurance_group_list(first: u16, b: &mut [u8]) {
    let mut n = 0u16;
    if ENDURANCE_GROUP_ID >= first {
        put_u16(b, 2, ENDURANCE_GROUP_ID);
        n = 1;
    }
    put_u16(b, 0, n);
}

/// Vector 0 of the I/O Command Set data structure: a bit per command set present in this build.
#[must_use]
pub fn command_set_bits() -> u64 {
    let mut v = 1u64 << CSI_NVM;
    if cfg!(feature = "kv") {
        v |= 1 << CSI_KV;
    }
    if cfg!(feature = "zns") {
        v |= 1 << CSI_ZNS;
    }
    if cfg!(feature = "cs") {
        v |= 1 << CSI_SLM | 1 << CSI_COMPUTE;
    }
    v
}

/// The I/O command set combinations a host can choose with FID 19h, as vectors (index = combination index, no duplicates):
/// 0 every command set of this build, then (when the build has computational sets) the same without them, then NVM alone.
#[must_use]
pub fn combinations() -> ([u64; 3], usize) {
    let all = command_set_bits();
    let no_cs = all & !(1 << CSI_SLM | 1 << CSI_COMPUTE);
    let nvm = 1u64 << CSI_NVM;
    let mut v = [all, 0, 0];
    let mut n = 1;
    for c in [no_cs, nvm] {
        if !v[..n].contains(&c) {
            v[n] = c;
            n += 1;
        }
    }
    (v, n)
}

pub fn write_io_command_sets(b: &mut [u8]) {
    debug_assert!(VECTORS * 8 <= b.len());
    let (v, n) = combinations();
    for (k, x) in v.iter().take(n).enumerate() {
        put_u64(b, 8 * k, *x);
    }
}

impl Ssd {
    /// Domain List into the zeroed page `b`.
    pub(crate) fn write_domain_list(&self, first: u16, b: &mut [u8]) {
        if DOMAIN_ID < first {
            return;
        }
        put_u16(b, 0, 1);
        let total = LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64;
        put_u16(b, 16, DOMAIN_ID);
        put_u64(b, 32, total);
        put_u64(b, 48, self.ns.free().0 * PAGE_SIZE as u64);
        put_u64(b, 64, total);
    }
}
