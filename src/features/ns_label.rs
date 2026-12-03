//! 1Fh Namespace Admin Label (namespace specific; a 64 byte UTF-8 label in a data buffer, NUL padded): kept with the namespace through
//! controller resets, deleted with it.

use core::cell::RefCell;

use crate::nvme::*;
use crate::ns::NS_SLOTS;
use crate::system::Ssd;

pub const FID_NS_ADMIN_LABEL: u8 = 0x1F;

/// Namespace Admin Label size.
pub const LABEL_LEN: usize = 64;

/// The label of every namespace slot.
#[derive(Debug)]
pub struct NsLabels(RefCell<[[u8; LABEL_LEN]; NS_SLOTS]>);

impl NsLabels {
    #[must_use]
    pub fn new() -> Self {
        NsLabels(RefCell::new([[0; LABEL_LEN]; NS_SLOTS]))
    }
    pub(crate) fn forget_ns(&self, nsid: u32) {
        if let Some(k) = crate::ns::ns_slot(nsid) {
            self.0.borrow_mut()[k] = [0; LABEL_LEN];
        }
    }
}

impl Default for NsLabels {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    fn label_slot(&self, nsid: u32) -> Result<usize, NvmeStatus> {
        if nsid == 0 || nsid == NSID_ALL {
            return Err(NvmeStatus::INVALID_FIELD);
        }
        let k = crate::ns::ns_slot(nsid).ok_or(NvmeStatus::INVALID_NAMESPACE)?;
        self.ns_io(nsid).ok_or(NvmeStatus::INVALID_NAMESPACE)?;
        Ok(k)
    }

    /// Set Features 1Fh: the label from the host's buffer.
    pub(crate) async fn set_ns_label(&self, cmd: &AdminCmd) -> (NvmeStatus, u32) {
        let k = match self.label_slot(cmd.nsid) {
            Ok(k) => k,
            Err(s) => return (s, 0),
        };
        let r = self
            .admin_data_in_with(cmd.prp1, cmd.prp2, LABEL_LEN, |d| {
                let end = d.iter().position(|&b| b == 0).unwrap_or(LABEL_LEN);
                if core::str::from_utf8(&d[..end]).is_err() || d[end..].iter().any(|&b| b != 0) {
                    return None; // UTF-8, NUL padded
                }
                let mut l = [0u8; LABEL_LEN];
                l[..end].copy_from_slice(&d[..end]);
                Some(l)
            })
            .await;
        match r {
            Ok(Some(l)) => {
                self.nvme.ns_labels.0.borrow_mut()[k] = l;
                (NvmeStatus::SUCCESS, 0)
            }
            Ok(None) => (NvmeStatus::INVALID_FIELD, 0),
            Err(s) => (s, 0),
        }
    }

    /// Get Features 1Fh: the label (`current`) or the default (empty) into the host's buffer.
    pub(crate) async fn get_ns_label(&self, cmd: &AdminCmd, current: bool) -> (NvmeStatus, u32) {
        let k = match self.label_slot(cmd.nsid) {
            Ok(k) => k,
            Err(s) => return (s, 0),
        };
        let l = if current { self.nvme.ns_labels.0.borrow()[k] } else { [0; LABEL_LEN] };
        match self.admin_data_out(cmd.prp1, cmd.prp2, &l).await {
            Ok(()) => (NvmeStatus::SUCCESS, 0),
            Err(s) => (s, 0),
        }
    }

    // ---- host side ----------------------------------------------------------------------------------------

    #[cfg(feature = "host")]
    pub async fn set_namespace_label(&self, nsid: u32, label: &str) -> NvmeStatus {
        let buf = self.admin_buf();
        let mut d = [0u8; LABEL_LEN];
        let n = label.len().min(LABEL_LEN);
        d[..n].copy_from_slice(&label.as_bytes()[..n]);
        self.host_copy_in(buf, &d);
        self.admin(AdminCmd { nsid, prp1: buf, ..AdminCmd::set_features(FID_NS_ADMIN_LABEL, 0, false) }).await.status
    }

    #[cfg(feature = "host")]
    pub async fn get_namespace_label(&self, nsid: u32) -> Result<alloc::string::String, NvmeStatus> {
        let buf = self.admin_buf();
        self.host_fill(buf, LABEL_LEN, 0xEE);
        let c = self.admin(AdminCmd { nsid, prp1: buf, ..AdminCmd::get_features(FID_NS_ADMIN_LABEL, 0) }).await;
        if !c.status.is_success() {
            return Err(c.status);
        }
        let d = self.host_copy_out(buf, LABEL_LEN);
        let end = d.iter().position(|&b| b == 0).unwrap_or(LABEL_LEN);
        Ok(alloc::string::String::from_utf8_lossy(&d[..end]).into_owned())
    }
}
