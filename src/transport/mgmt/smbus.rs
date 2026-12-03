//! SMBus / I²C management binding: MCTP over SMBus (DMTF DSP0237) and the NVMe-MI "basic management command" (a one-block SMBus read of
//! the drive's health).
//!
//! **Frame layouts, the PEC, the basic management data layout and its default address are written from memory of DSP0237 and the NVMe
//! Management Interface specification (Appendix A, "NVMe Basic Management Command") and have not been checked against them.**  See `docs/SMBUS.md`.
//!
//! ## Bus access
//!
//! Embassy has no portable I²C *target* (slave) trait: `embedded-hal-async` only has the controller side, and the Embassy HALs that can
//! be a target (`embassy-rp`'s `i2c_slave`, ...) each have their own type.  So the firmware uses two small traits shaped like them:
//!
//! * [`SmbusTarget`]: the bus owner (BMC) writes to the drive, or writes a command byte and reads (repeated start).  One `listen` per transaction.
//! * [`SmbusController`]: the drive becomes bus master to send an MCTP packet to the BMC (MCTP over SMBus is always a master write).
//!   Same shape as `embedded_hal_async::i2c::I2c::write`, so an Embassy HAL I²C controller adapts in a few lines.
//!
//! [`Ssd::smbus_serve`] connects them to the endpoint; `smbus_write` / `smbus_read` / `smbus_tx_next` are the same logic without a bus
//! (used by the tests, and by a board that drives its own interrupt handler).
//!
//! ## MCTP over SMBus
//!
//! On the wire (after the address byte): `0Fh`, byte count (= 1 + MCTP packet length), source slave address (8 bit, bit 0 set), the MCTP packet,
//! PEC.  PEC = CRC-8 (polynomial 07h) over the whole transfer including the address byte.  The drive remembers the last source address and sends
//! its responses there.

use alloc::vec::Vec;
use core::cell::Cell;

use crate::regs::{CSTS_CFS, REG_CSTS};
use crate::system::Ssd;

/// SMBus command code of the MCTP binding.
pub const MCTP_SMBUS_CMD: u8 = 0x0F;
/// Default 7-bit address of the MCTP endpoint (a board setting in practice).
pub const MCTP_ADDR_DEFAULT: u8 = 0x1D;
/// Default 7-bit address of the NVMe-MI basic management command.
pub const MI_BASIC_ADDR_DEFAULT: u8 = 0x6A;
/// Data bytes of the basic management block (after the length byte, before the PEC).
pub const MI_BASIC_LEN: u8 = 6;

// Status flags (SFLGS).  Bit positions are from memory.
pub const SFLGS_DNR: u8 = 1 << 2; // drive not ready
pub const SFLGS_P0LA: u8 = 1 << 3; // port 0 PCIe link active
pub const SFLGS_RNR: u8 = 1 << 5; // reset not required
pub const SFLGS_DF: u8 = 1 << 6; // drive functional
// SMART warnings (SWARN): a bit is **clear** when the condition exists.  Bit n = critical warning bit n.

/// CRC-8, polynomial x^8 + x^2 + x + 1, initial 0 (the SMBus PEC).
#[must_use]
pub fn pec(mut crc: u8, data: &[u8]) -> u8 {
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x07 } else { crc << 1 };
        }
    }
    crc
}

/// The bytes a bus master writes after the address byte to send `pkt` (an MCTP packet) to `dest7`, from slave address `src7`.
#[must_use]
pub fn mctp_frame(dest7: u8, src7: u8, pkt: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(pkt.len() + 4);
    f.push(MCTP_SMBUS_CMD);
    f.push(pkt.len() as u8 + 1);
    f.push(src7 << 1 | 1);
    f.extend_from_slice(pkt);
    let p = pec(pec(0, &[dest7 << 1]), &f);
    f.push(p);
    f
}

/// A transaction seen by the drive acting as an I²C target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TargetEvent {
    /// The master wrote `len` bytes to `addr` (7 bit); they are in the buffer given to `listen`.
    Write { addr: u8, len: usize },
    /// The master wrote `len` bytes (a command code, possibly none), repeated start, then reads from `addr`.  Answer with `respond`.
    WriteRead { addr: u8, len: usize },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SmbusError {
    /// The addressed device did not acknowledge.
    Nak,
    /// Arbitration lost, bus error or timeout.
    Bus,
    /// No more transactions will come (a simulated bus ran out of script, or the peripheral was shut down): `smbus_serve` returns.
    Closed,
}

impl core::fmt::Display for SmbusError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            SmbusError::Nak => f.write_str("SMBus target did not acknowledge"),
            SmbusError::Bus => f.write_str("SMBus arbitration lost, bus error or timeout"),
            SmbusError::Closed => f.write_str("SMBus closed"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for SmbusError {}

/// I²C target role.  Shaped like `embassy_rp::i2c_slave::I2cSlave` (`listen` / `respond_to_read`).
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait SmbusTarget {
    /// Wait for the next transaction addressed to one of the drive's addresses.  Written bytes go into `buf` (longer writes are truncated).
    async fn listen(&mut self, buf: &mut [u8]) -> Result<TargetEvent, SmbusError>;
    /// Answer the read of a `WriteRead`.  Bytes beyond what the master clocks out are dropped.
    async fn respond(&mut self, data: &[u8]) -> Result<(), SmbusError>;
}

/// I²C controller role (the drive sending an MCTP packet).  `embedded_hal_async::i2c::I2c::write` has this shape.
#[allow(async_fn_in_trait)] // no Send bound wanted: the firmware runs on one single-threaded executor
pub trait SmbusController {
    async fn write(&mut self, addr7: u8, data: &[u8]) -> Result<(), SmbusError>;
}

/// An `embedded_hal_async::i2c::I2c` bus as the [`SmbusController`] (feature `embedded-hal-async`).  A NAK of the address or data is
/// [`SmbusError::Nak`], everything else [`SmbusError::Bus`].
#[cfg(feature = "embedded-hal-async")]
#[derive(Debug)]
pub struct HalI2c<T>(pub T);

#[cfg(feature = "embedded-hal-async")]
impl<T: embedded_hal_async::i2c::I2c> SmbusController for HalI2c<T> {
    async fn write(&mut self, addr7: u8, data: &[u8]) -> Result<(), SmbusError> {
        use embedded_hal_async::i2c::{Error as _, ErrorKind};
        self.0.write(addr7, data).await.map_err(|e| match e.kind() {
            ErrorKind::NoAcknowledge(_) => SmbusError::Nak,
            _ => SmbusError::Bus,
        })
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SmbusStats {
    pub rx_frames: u32,
    pub tx_frames: u32,
    /// Frames thrown away for a wrong PEC.
    pub pec_errors: u32,
    /// Malformed frames (command code, byte count, short).
    pub bad_frames: u32,
    pub mi_reads: u32,
    /// Transmissions the bus owner did not acknowledge or that failed.
    pub tx_failed: u32,
}

#[derive(Debug)]
pub struct SmbusState {
    mctp_addr: Cell<u8>,
    mi_addr: Cell<u8>,
    /// 7-bit address of the last bus owner that sent us an MCTP packet.
    peer: Cell<Option<u8>>,
    stats: Cell<SmbusStats>,
}

impl SmbusState {
    #[must_use]
    pub fn new() -> Self {
        SmbusState { mctp_addr: Cell::new(MCTP_ADDR_DEFAULT), mi_addr: Cell::new(MI_BASIC_ADDR_DEFAULT), peer: Cell::new(None), stats: Cell::new(SmbusStats::default()) }
    }

    fn bump(&self, f: impl FnOnce(&mut SmbusStats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }
}

impl Default for SmbusState {
    fn default() -> Self {
        Self::new()
    }
}

/// Composite temperature as the basic management command reports it: 0..=7Eh = 0..126 C, 7Fh = 127 C or more, C4h..=FFh = -60..-1 C.
#[must_use]
pub fn ctemp(kelvin: u16) -> u8 {
    let c = i32::from(kelvin) - 273;
    match c {
        i32::MIN..=-60 => 0xC4,
        -59..=-1 => c as i8 as u8,
        0..=126 => c as u8,
        _ => 0x7F,
    }
}

impl Ssd {
    /// The 7-bit addresses (MCTP endpoint, basic management command).
    pub fn smbus_addresses(&self) -> (u8, u8) {
        (self.smbus.mctp_addr.get(), self.smbus.mi_addr.get())
    }

    pub fn smbus_set_addresses(&self, mctp7: u8, mi7: u8) {
        self.smbus.mctp_addr.set(mctp7 & 0x7F);
        self.smbus.mi_addr.set(mi7 & 0x7F);
    }

    pub fn smbus_stats(&self) -> SmbusStats {
        self.smbus.stats.get()
    }

    /// The bus owner's address, once it has sent a packet.
    pub fn smbus_peer(&self) -> Option<u8> {
        self.smbus.peer.get()
    }

    /// A master wrote `data` (after the address byte) to `addr7`.
    pub async fn smbus_write(&self, addr7: u8, data: &[u8]) {
        let s = &self.smbus;
        if addr7 != s.mctp_addr.get() {
            return; // the basic management address takes only the command code of a read
        }
        // [cmd, count, src, packet.., pec]
        if data.len() < 5 || data[0] != MCTP_SMBUS_CMD || data[1] as usize + 3 != data.len() || data[2] & 1 == 0 {
            return s.bump(|x| x.bad_frames += 1);
        }
        let (body, got) = data.split_at(data.len() - 1);
        if pec(pec(0, &[addr7 << 1]), body) != got[0] {
            return s.bump(|x| x.pec_errors += 1);
        }
        s.bump(|x| x.rx_frames += 1);
        s.peer.set(Some(data[2] >> 1));
        self.mctp_deliver(&body[3..]).await;
    }

    /// A master wrote `cmd` (a command code, maybe empty), repeated start, and reads from `addr7`.  `None` = not acknowledged.
    pub fn smbus_read(&self, addr7: u8, cmd: &[u8]) -> Option<Vec<u8>> {
        let s = &self.smbus;
        if addr7 != s.mi_addr.get() || cmd.len() > 1 || cmd.first().copied().unwrap_or(0) != 0 {
            return None;
        }
        s.bump(|x| x.mi_reads += 1);
        let sm = self.smart_info();
        let csts = self.reg_read32(REG_CSTS);
        let mut sflgs = 0;
        if csts & 1 == 0 {
            sflgs |= SFLGS_DNR;
        }
        if csts & CSTS_CFS == 0 {
            sflgs |= SFLGS_RNR | SFLGS_DF;
        }
        #[cfg(feature = "pcie")]
        if self.pcie_link().0 != 0 {
            sflgs |= SFLGS_P0LA;
        }
        #[cfg(not(feature = "pcie"))]
        {
            sflgs |= SFLGS_P0LA;
        }
        let swarn = !sm.critical_warning & 0x1F;
        let mut r = Vec::with_capacity(MI_BASIC_LEN as usize + 2);
        r.push(MI_BASIC_LEN);
        r.extend_from_slice(&[sflgs, swarn, ctemp(sm.temperature_k), sm.percentage_used, 0, 0]);
        // PEC covers the address (write), command, address (read) and the whole block, count included
        let c = pec(pec(0, &[addr7 << 1, cmd.first().copied().unwrap_or(0), addr7 << 1 | 1]), &r);
        r.push(c);
        Some(r)
    }

    /// The next frame to send: (destination 7-bit address, bytes after the address byte).  Needs a known bus owner.
    pub fn smbus_tx_next(&self) -> Option<(u8, Vec<u8>)> {
        let peer = self.smbus.peer.get()?;
        let pkt = self.mctp_poll()?;
        Some((peer, mctp_frame(peer, self.smbus.mctp_addr.get(), &pkt)))
    }

    /// Serve the bus until the target reports `Closed`: take transactions from `target`, send the endpoint's packets with `ctl`.
    pub async fn smbus_serve<T: SmbusTarget, C: SmbusController>(&self, target: &mut T, ctl: &mut C) {
        let mut buf = [0u8; 272];
        loop {
            let ev = match target.listen(&mut buf).await {
                Ok(e) => e,
                Err(SmbusError::Closed) => return,
                Err(_) => {
                    self.smbus.bump(|x| x.bad_frames += 1);
                    continue;
                }
            };
            match ev {
                TargetEvent::Write { addr, len } => self.smbus_write(addr, &buf[..len.min(buf.len())]).await,
                TargetEvent::WriteRead { addr, len } => {
                    if let Some(r) = self.smbus_read(addr, &buf[..len.min(buf.len())]) {
                        let _ = target.respond(&r).await;
                    }
                }
            }
            while let Some((dest, f)) = self.smbus_tx_next() {
                match ctl.write(dest, &f).await {
                    Ok(()) => self.smbus.bump(|x| x.tx_frames += 1),
                    Err(_) => self.smbus.bump(|x| x.tx_failed += 1),
                }
            }
        }
    }
}
