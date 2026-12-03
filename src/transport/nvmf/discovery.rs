//! A discovery controller for NVMe/TCP (feature `tcp`): what `nvme discover` talks to.
//!
//! A host that connects to the well-known discovery NQN gets a small controller of its own: Fabrics Property Get / Set (CAP, VS, CC, CSTS),
//! Identify Controller (controller type = discovery), Get Log Page 70h (the discovery log with one entry, the NVM subsystem) and Keep Alive.
//! It has no namespaces, no I/O queues and no association: it never touches the NVM controller's state.  The log carries the address
//! and port the listener told the model about ([`Ssd::tcp_set_listen`](crate::system::Ssd::tcp_set_listen); `127.0.0.1:4420` before that).
//!
//! The layouts (discovery log header and entries, the Identify fields a host reads) are from memory of the Fabrics specification and unchecked.

use alloc::string::String;
use alloc::vec::Vec;

/// The well-known discovery subsystem NQN.
pub const DISCOVERY_NQN: &str = "nqn.2014-08.org.nvmexpress.discovery";
/// Get Log Page identifier of the discovery log.
pub const LID_DISCOVERY: u8 = 0x70;
/// Size of the log header and of each entry.
pub const DISC_ENTRY: usize = 1024;

fn put(b: &mut [u8], at: usize, s: &str) {
    let n = s.len().min(b.len().saturating_sub(at));
    b[at..at + n].copy_from_slice(&s.as_bytes()[..n]);
}

/// Identify Controller of the discovery controller (4096 bytes).
#[must_use]
pub fn identify_discovery(vs: u32) -> Vec<u8> {
    let mut b = alloc::vec![0u8; 4096];
    b[4..24].fill(b' ');
    put(&mut b, 4, "DISC0001");
    b[24..64].fill(b' ');
    put(&mut b, 24, "ssd-dma-fw discovery");
    b[64..72].fill(b' ');
    put(&mut b, 64, "1.0");
    b[80..84].copy_from_slice(&vs.to_le_bytes()); // VER
    b[111] = 2; // CNTRLTYPE: discovery controller
    b[512] = 0x66; // SQES
    b[513] = 0x44; // CQES
    b[514..516].copy_from_slice(&32u16.to_le_bytes()); // MAXCMD
    put(&mut b, 768, DISCOVERY_NQN); // SUBNQN
    b
}

/// The discovery log: a 1024-byte header (GENCTR, NUMREC, RECFMT) and one entry for the NVM subsystem.
#[must_use]
pub fn discovery_log(genctr: u64, addr: &str, svcid: &str, subnqn: &str) -> Vec<u8> {
    let mut b = alloc::vec![0u8; DISC_ENTRY * 2];
    b[0..8].copy_from_slice(&genctr.to_le_bytes());
    b[8..16].copy_from_slice(&1u64.to_le_bytes()); // NUMREC
    // RECFMT (16..18) = 0
    let e = &mut b[DISC_ENTRY..];
    e[0] = 3; // TRTYPE: TCP
    e[1] = if addr.contains(':') { 2 } else { 1 }; // ADRFAM: IPv6 / IPv4
    e[2] = 2; // SUBTYPE: NVM subsystem
    e[3] = 0; // TREQ: not specified
    e[4..6].copy_from_slice(&1u16.to_le_bytes()); // PORTID
    e[6..8].copy_from_slice(&0xFFFFu16.to_le_bytes()); // CNTLID: dynamic
    e[8..10].copy_from_slice(&32u16.to_le_bytes()); // ASQSZ
    put(e, 32, svcid); // TRSVCID
    put(e, 256, subnqn); // SUBNQN
    put(e, 512, addr); // TRADDR
    // TSAS (768..): TCP: security type 0 (none)
    b
}

/// The listener address as text: `(address, service id)`.
pub type Listen = (String, String);
