//! Stand-in for the compiled-out `cs` feature (src/cmdset/cs/slm.rs): NSID 3 does not exist.
use crate::system::Ssd;

pub fn write_slm_identify_namespace(_size: u64, _out: &mut [u8]) {}
impl Ssd {
    #[must_use]
    pub fn slm_size(&self) -> u64 {
        0
    }
}

/// Without the SLM there is no SLM Identify Controller (never called: the CSI is refused first).
pub fn write_slm_identify_controller(_out: &mut [u8]) {}
