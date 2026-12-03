//! NVMe wire formats as `#[repr(C)]` structs over the [`zerocopy`] crate.
//!
//! Every field is a byte, a byte array or a little-endian integer of `zerocopy::little_endian` (alignment 1), so `#[repr(C)]` lays the
//! struct out exactly as the specification's table: no padding, any alignment, the same bytes on every target.  The derives prove it at
//! compile time (`IntoBytes` refuses a struct with padding), and each size is asserted against the spec below.  A buffer is read with
//! `T::ref_from_bytes` / `read_from_prefix` and written with `as_bytes` / `write_to_prefix`, with no `unsafe` and no offset arithmetic.
//!
//! What lives here:
//! * [`SqeWire`] (64 bytes), [`SglDesc`] (16), [`CqeWire`] (16): a submission / completion queue entry as on a queue or in a capsule.
//! * [`SmartLog`] (512): the SMART / Health Information log page (LID 02h).
//! * [`ErrorLogWire`] (64): one Error Information log entry (LID 01h).
//! * [`TcpCh`] (8): the NVMe/TCP PDU common header.

use zerocopy::little_endian::{U128, U16, U32, U64};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned};

/// SGL descriptor (NVMe 2.0 base specification, 4.3.2): address, length, 3 reserved bytes, SGL identifier (type << 4 | subtype).
#[derive(FromBytes, IntoBytes, KnownLayout, Immutable, Unaligned, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct SglDesc {
    pub addr: U64,
    pub len: U32,
    pub rsvd: [u8; 3],
    pub id: u8,
}

/// Submission queue entry, 64 bytes (base specification, Figure "Common Command Format").  The data pointer is an SGL descriptor;
/// for PRPs, PRP1 is `dptr.addr` and PRP2 the next 8 bytes ([`SqeWire::prp2`]).  A Fabrics command keeps FCTYPE in byte 4 (`nsid`'s
/// low byte, [`SqeWire::fctype`]).
#[derive(FromBytes, IntoBytes, KnownLayout, Immutable, Unaligned, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct SqeWire {
    pub opc: u8,
    /// FUSE (bits 1:0), PSDT (bits 7:6: 0 PRP, 1 or 2 SGL).
    pub flags: u8,
    pub cid: U16,
    pub nsid: U32,
    pub cdw2: U32,
    pub cdw3: U32,
    pub mptr: U64,
    pub dptr: SglDesc,
    /// CDW10-CDW15.
    pub cdw10: [U32; 6],
}

/// Completion queue entry, 16 bytes.  `status` is the 15-bit status field shifted left by one, with the phase tag in bit 0.
#[derive(FromBytes, IntoBytes, KnownLayout, Immutable, Unaligned, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct CqeWire {
    pub dw0: U32,
    pub dw1: U32,
    pub sqhd: U16,
    pub sqid: U16,
    pub cid: U16,
    pub status: U16,
}

/// SMART / Health Information log page (LID 02h), 512 bytes.  The 128-bit counters are `U128`.
#[derive(FromBytes, IntoBytes, KnownLayout, Immutable, Unaligned, Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SmartLog {
    pub critical_warning: u8,
    /// Composite temperature, kelvin.
    pub temperature: U16,
    pub available_spare: u8,
    pub available_spare_threshold: u8,
    pub percentage_used: u8,
    pub endurance_group_critical_warning: u8,
    pub rsvd7: [u8; 25],
    pub data_units_read: U128,
    pub data_units_written: U128,
    pub host_read_commands: U128,
    pub host_write_commands: U128,
    pub controller_busy_time: U128,
    pub power_cycles: U128,
    pub power_on_hours: U128,
    pub unsafe_shutdowns: U128,
    pub media_errors: U128,
    pub error_log_entries: U128,
    pub warning_temp_time: U32,
    pub critical_temp_time: U32,
    pub temp_sensor: [U16; 8],
    pub tmt1_transitions: U32,
    pub tmt2_transitions: U32,
    pub tmt1_total_time: U32,
    pub tmt2_total_time: U32,
    pub rsvd232: [u8; 280],
}

/// One Error Information log entry (LID 01h), 64 bytes.
#[derive(FromBytes, IntoBytes, KnownLayout, Immutable, Unaligned, Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct ErrorLogWire {
    pub error_count: U64,
    pub sqid: U16,
    pub cid: U16,
    /// Status field as in a CQE, without the phase tag.
    pub status: U16,
    /// Parameter error location: byte (bits 7:0) and bit (10:8); FFFFh = none.
    pub param_error_location: U16,
    pub lba: U64,
    pub nsid: U32,
    pub vendor_info: u8,
    pub trtype: u8,
    pub csi: u8,
    pub opc: u8,
    pub cmd_specific: U64,
    pub trtype_specific: U16,
    pub rsvd42: [u8; 21],
    pub log_page_version: u8,
}

/// NVMe/TCP PDU common header, 8 bytes (NVMe/TCP transport specification 3.6.2.1).
#[derive(FromBytes, IntoBytes, KnownLayout, Immutable, Unaligned, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct TcpCh {
    pub pdu_type: u8,
    pub flags: u8,
    /// Header length (without the header digest).
    pub hlen: u8,
    /// PDU data offset (0: no data).
    pub pdo: u8,
    /// PDU length, header + digests + data.
    pub plen: U32,
}

// The specification's sizes; a field added or resized by mistake fails the build.
const _: () = {
    assert!(size_of::<SglDesc>() == 16);
    assert!(size_of::<SqeWire>() == 64);
    assert!(size_of::<CqeWire>() == 16);
    assert!(size_of::<SmartLog>() == 512);
    assert!(size_of::<ErrorLogWire>() == 64);
    assert!(size_of::<TcpCh>() == 8);
    assert!(core::mem::offset_of!(SmartLog, data_units_read) == 32);
    assert!(core::mem::offset_of!(SmartLog, warning_temp_time) == 192);
    assert!(core::mem::offset_of!(SmartLog, tmt1_transitions) == 216);
    assert!(core::mem::offset_of!(ErrorLogWire, lba) == 16);
    assert!(core::mem::offset_of!(ErrorLogWire, cmd_specific) == 32);
    assert!(core::mem::offset_of!(SqeWire, dptr) == 24);
    assert!(core::mem::offset_of!(SqeWire, cdw10) == 40);
};

impl SqeWire {
    /// A command with its opcode, command identifier and namespace; everything else zero.
    #[must_use]
    pub fn new(opc: u8, cid: u16, nsid: u32) -> Self {
        Self { opc, cid: cid.into(), nsid: nsid.into(), ..Default::default() }
    }
    /// An entry from its 64 bytes (as a Fabrics capsule carries it).
    #[must_use]
    pub fn from_array(b: &[u8; 64]) -> Self {
        zerocopy::transmute!(*b)
    }
    /// The 64 bytes.
    #[must_use]
    pub fn to_array(self) -> [u8; 64] {
        zerocopy::transmute!(self)
    }
    /// A view of an entry in place.
    #[must_use]
    pub fn view(b: &[u8; 64]) -> &Self {
        // a [u8; 64] always is one (size and alignment 1 are asserted above)
        Self::ref_from_bytes(b).unwrap_or_else(|_| unreachable!())
    }
    /// Command dword `i` (0-15) in the numbering of the specification.
    #[must_use]
    pub fn cdw(&self, i: usize) -> u32 {
        let b = self.as_bytes();
        u32::from_le_bytes([b[i * 4], b[i * 4 + 1], b[i * 4 + 2], b[i * 4 + 3]])
    }
    /// Fabrics command type (byte 4).
    #[must_use]
    pub fn fctype(&self) -> u8 {
        self.nsid.get() as u8
    }
    pub fn set_fctype(&mut self, t: u8) {
        self.nsid = u32::from(t).into();
    }
    /// PRP entry 2 (bytes 32-39).
    pub fn prp2(&self) -> u64 {
        U64::read_from_bytes(&self.as_bytes()[32..40]).map_or(0, zerocopy::U64::get)
    }
}

impl CqeWire {
    /// A completion: result dwords, SQ head and id, command id and the status field (DNR | SCT | SC; phase 0).
    #[must_use]
    pub fn new(dw0: u32, dw1: u32, sqhd: u16, sqid: u16, cid: u16, status_field: u16) -> Self {
        Self { dw0: dw0.into(), dw1: dw1.into(), sqhd: sqhd.into(), sqid: sqid.into(), cid: cid.into(), status: status_field.into() }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sqe_fields_land_at_spec_offsets() {
        let mut s = SqeWire::new(0x02, 0x1234, 7);
        s.dptr.len = 4096.into();
        s.dptr.id = 0x5A;
        s.cdw10[0] = 0xAABB_CCDD.into();
        let b = s.to_array();
        assert_eq!((b[0], &b[2..4], &b[4..8]), (0x02, &[0x34, 0x12][..], &[7, 0, 0, 0][..]));
        assert_eq!((&b[32..36], b[39]), (&4096u32.to_le_bytes()[..], 0x5A));
        assert_eq!(&b[40..44], &0xAABB_CCDDu32.to_le_bytes());
        assert_eq!(SqeWire::from_array(&b), s);
        assert_eq!(SqeWire::view(&b).cdw(10), 0xAABB_CCDD);
        assert_eq!(SqeWire::view(&b).cdw(8), 4096);
    }

    #[test]
    fn cqe_and_tcp_header_roundtrip() {
        let c = CqeWire::new(1, 2, 3, 4, 5, 6);
        let b = c.as_bytes();
        assert_eq!(b, &[1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 4, 0, 5, 0, 6, 0]);
        let (h, rest) = TcpCh::read_from_prefix(&[4, 0, 72, 0, 72, 0, 0, 0, 9][..]).unwrap();
        assert_eq!((h.pdu_type, h.hlen, h.plen.get(), rest), (4, 72, 72, &[9u8][..]));
    }
}
