//! Features and log pages: Set / Get Features, persistent state, health, thermal, power, reservations, event logs.

pub mod ana;
#[cfg(feature = "keepalive")]
pub mod keepalive;
#[cfg(not(feature = "keepalive"))]
#[path = "keepalive_stub.rs"]
pub mod keepalive;
pub mod timestamp;
pub mod msix;
pub mod arb;
#[cfg(feature = "ratelimit")]
pub mod ratelimit;
/// Without `ratelimit`: only the feature identifier, so the support tables can report it unsupported.
#[cfg(not(feature = "ratelimit"))]
pub mod ratelimit {
    /// Vendor feature CEh, I/O rate limits (absent in this build).
    pub const FID_RATE_LIMIT: u8 = 0xCE;
}
pub mod thermal;
pub mod power;
pub mod plp;
pub mod panicrec;
#[cfg(feature = "telemetry")]
pub mod telemetry;
#[cfg(not(feature = "telemetry"))]
pub mod telemetry {
    //! Stand-in for the compiled-out `telemetry` feature (src/features/telemetry.rs): the same names, doing nothing.
    use crate::system::Ssd;
    use core::fmt;

    #[derive(Default, Debug)]
    pub struct TelState;
    impl TelState {
        pub fn new() -> Self {
            TelState
        }
    }
    impl Ssd {
        pub(crate) fn trace(&self, _what: &str) {}
        pub(crate) fn trace_fmt(&self, _args: fmt::Arguments<'_>) {}
        pub(crate) fn telemetry_create_host(&self) {}
        pub(crate) fn telemetry_capture_ctrl(&self, _reason: &str) {}
        pub(crate) fn telemetry_into(&self, _lid: u8, _out: &mut [u8]) -> usize {
            0
        }
        pub(crate) fn telemetry_read_done(&self, _lid: u8, _rae: bool) {}
    }
}
pub mod errrec;
pub mod idlists;
pub mod logpages;
pub mod eg_event;
pub mod iocs_profile;
pub mod lba_status_attrs;
pub mod nops;
pub mod ns_label;
pub mod performance;
pub mod plm;
pub mod power_loss;
#[cfg(feature = "pwrmeas")]
pub mod pwrmeas;
pub mod sanitize_config;
pub mod spinup;
#[cfg(feature = "fdp")]
pub mod fdp;
pub mod lbastatus;
#[cfg(feature = "directives")]
pub mod directive;
#[cfg(not(feature = "directives"))]
#[path = "directive_stub.rs"]
pub mod directive;
pub mod dbbuf;
#[cfg(feature = "nswp")]
pub mod nswp;
#[cfg(feature = "hbs")]
pub mod hbs;
#[cfg(feature = "pel")]
pub mod pel;
#[cfg(feature = "rsv")]
pub mod rsv;
pub mod savefeat;
#[cfg(feature = "selftest")]
pub mod selftest;
#[cfg(not(feature = "selftest"))]
pub mod selftest {
    //! Stand-in for the compiled-out `selftest` feature (src/features/selftest.rs): the same names, doing nothing.
    use crate::nvme::*;
    use crate::system::Ssd;
    use core::convert::Infallible;

    pub const DST_ABORT_CMD: u8 = 1;
    pub const DST_ABORT_RESET: u8 = 2;

    #[derive(Default, Debug)]
    pub struct StState;
    impl StState {
        pub fn new() -> Self {
            StState
        }
    }
    pub fn extended_test_minutes() -> u16 {
        0
    }
    impl Ssd {
        pub(crate) fn self_test_into(&self, _out: &mut [u8]) -> usize {
            0
        }
        pub(crate) fn selftest_abort(&self, _status: u8) {}
        pub(crate) fn selftest_abort_format(&self) {}
        pub(crate) fn selftest_ns_removed(&self, _nsid: u32) {}
        pub(crate) fn admin_selftest(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
            (NvmeStatus::INVALID_OPCODE, 0)
        }
        /// Parks forever (the firmware task set has the same shape with or without the feature).
        pub async fn selftest_task(&self) -> Infallible {
            core::future::pending().await
        }
    }
}
#[cfg(feature = "lockdown")]
pub mod lockdown;
#[cfg(not(feature = "lockdown"))]
pub mod lockdown {
    //! Stand-in for the compiled-out `lockdown` feature (src/features/lockdown.rs): the same names, doing nothing.
    use crate::nvme::*;
    use crate::system::Ssd;

    pub const OP_LOCKDOWN: u8 = 0x24;
    pub const MIS_PROHIBITED: u8 = 0x0F;

    impl Ssd {
        pub(crate) fn lockdown_admin_blocked(&self, _cmd: &AdminCmd) -> bool {
            false
        }
        #[cfg(feature = "mctp")]
        pub(crate) fn lockdown_mi_blocked(&self, _op: u8) -> bool {
            false
        }
        pub(crate) fn admin_lockdown(&self, _cmd: &AdminCmd) -> (NvmeStatus, u32) {
            (NvmeStatus::INVALID_OPCODE, 0)
        }
    }
}
