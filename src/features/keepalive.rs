//! Keep Alive (admin opcode 18h) and the Keep Alive Timer feature (FID 0Fh, KATO).
//!
//! * **Set Features KATO** (CDW11 = milliseconds, 0 disables): rounded **up** to the granularity advertised in
//!   Identify Controller `KAS` (100 ms), so the value Get Features returns is the rounded one.  Not saveable.
//!   A non-zero value starts the timer when the command completes.
//! * **Keep Alive**: restarts the timer.  The timer is restarted when the command is *submitted*, not when it
//!   finally runs, so a Keep Alive queued behind a slow admin command is not lost.  With KATO = 0 the command
//!   still succeeds and does nothing.  Traffic Based Keep Alive is not supported (`TBKAS` = 0): only this command
//!   restarts the timer.
//! * **Expiry**: if the timer runs out the controller declares a fatal error: `CSTS.CFS` = 1, a telemetry
//!   controller-initiated capture is taken, and every further command is refused until the host resets the
//!   controller.  A controller reset (CC.EN 1 -> 0) puts KATO back to 0.
//! * Expiry is *evaluated lazily* (when a register is read or a command is submitted) rather than by a timer task,
//!   so the controller never notices a missed keep alive until somebody looks.  A host that reads CSTS sees it
//!   at the right moment, and no command is accepted after the deadline.
//!
//! Keep Alive is mandatory on NVMe over Fabrics and optional on PCIe; the behaviour here follows the fabrics
//! description, from memory of the specification.

use core::cell::Cell;

use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;

/// FID 0Fh.
pub const FID_KATO: u8 = 0x0F;
/// Granularity of KATO in milliseconds (Identify Controller `KAS` = 1: units of 100 ms).
pub const KATO_GRANULARITY_MS: u32 = 100;

#[derive(Debug)]
pub struct KaState {
    kato_ms: Cell<u32>,
    /// 0 = timer stopped.
    deadline: Cell<u64>,
    expirations: Cell<u32>,
    received: Cell<u32>,
}

impl KaState {
    #[must_use]
    pub fn new() -> Self {
        KaState { kato_ms: Cell::new(0), deadline: Cell::new(0), expirations: Cell::new(0), received: Cell::new(0) }
    }

    /// How often the timer has run out.
    #[allow(dead_code)] // not called in every feature set
    pub(crate) fn expirations(&self) -> u32 {
        self.expirations.get()
    }

    pub(crate) fn kato_ms(&self) -> u32 {
        self.kato_ms.get()
    }

    #[cfg_attr(not(any(feature = "tcp", feature = "rdma", feature = "migration")), allow(dead_code))]
    pub(crate) fn set_kato(&self, ms: u32) {
        self.kato_ms.set(ms);
        self.restart();
    }

    pub(crate) fn reset(&self) {
        self.kato_ms.set(0);
        self.deadline.set(0);
    }

    fn restart(&self) {
        let k = self.kato_ms.get();
        self.deadline.set(if k == 0 { 0 } else { now_ns() + u64::from(k) * 1_000_000 });
    }
}

impl Default for KaState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// Declare the keep alive timer expired if its deadline has passed.  Called on register reads and on every
    /// command submission.
    pub(crate) fn ka_poll(&self) {
        let ka = &self.nvme.ka;
        let d = ka.deadline.get();
        if d != 0 && now_ns() >= d {
            ka.deadline.set(0);
            ka.expirations.set(ka.expirations.get() + 1);
            self.trace("keep alive timer expired: CSTS.CFS");
            self.regs_set_cfs();
            self.telemetry_capture_ctrl("keep alive timeout");
        }
    }

    /// Called as a command is submitted (after `ka_poll`): a Keep Alive command restarts the timer.
    pub(crate) fn ka_on_submit(&self, opcode: u8) {
        if opcode == OP_KEEP_ALIVE {
            self.nvme.ka.received.set(self.nvme.ka.received.get() + 1);
            self.nvme.ka.restart();
        }
    }

    pub(crate) fn admin_keep_alive(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) fn admin_set_kato(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        if cmd.cdw10 >> 31 != 0 {
            return (NvmeStatus::FEATURE_NOT_SAVEABLE, 0);
        }
        let g = KATO_GRANULARITY_MS;
        let ms = cmd.cdw11.checked_add(g - 1).map(|v| v / g * g);
        let Some(ms) = ms else { return (NvmeStatus::INVALID_FIELD, 0) };
        self.nvme.ka.kato_ms.set(ms);
        self.nvme.ka.restart();
        (NvmeStatus::SUCCESS, 0)
    }

    pub(crate) fn admin_get_kato(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        match (cmd.cdw10 >> 8) & 7 {
            0 => (NvmeStatus::SUCCESS, self.nvme.ka.kato_ms.get()),
            1 => (NvmeStatus::SUCCESS, 0), // default: disabled
            2 => (NvmeStatus::SUCCESS, self.nvme.sf.value(FID_KATO, 0).unwrap_or(0)),
            3 => (NvmeStatus::SUCCESS, 0b101), // capabilities: saveable, changeable
            _ => (NvmeStatus::INVALID_FIELD, 0),
        }
    }

    // ---- host API ------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    /// Set the keep alive timeout (ms, 0 disables); returns the status.  See [`Ssd::get_kato`] for the rounded value.
    pub async fn set_kato(&self, ms: u32) -> NvmeStatus {
        let cmd = AdminCmd { cdw11: ms, ..AdminCmd::set_features(FID_KATO, 0, false) };
        self.admin(cmd).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_kato(&self) -> Result<u32, NvmeStatus> {
        let c = self.admin(AdminCmd::get_features(FID_KATO, 0)).await;
        if c.status.is_success() {
            Ok(c.dw0)
        } else {
            Err(c.status)
        }
    }

    #[cfg(feature = "host")]
    /// Send a Keep Alive command.
    pub async fn keep_alive(&self) -> NvmeStatus {
        self.admin(AdminCmd::keep_alive()).await.status
    }

    /// How many times the timer has run out (since power-on).
    pub fn keep_alive_expirations(&self) -> u32 {
        self.ka_poll();
        self.nvme.ka.expirations.get()
    }

    /// Keep Alive commands received since power-on.
    pub fn keep_alive_received(&self) -> u32 {
        self.nvme.ka.received.get()
    }

    /// Time left on the timer in nanoseconds, `None` when it is stopped.
    pub fn keep_alive_remaining_ns(&self) -> Option<u64> {
        self.ka_poll();
        match self.nvme.ka.deadline.get() {
            0 => None,
            d => Some(d.saturating_sub(now_ns())),
        }
    }
}
