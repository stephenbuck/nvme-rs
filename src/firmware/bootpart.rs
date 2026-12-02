//! NVMe Boot Partitions (feature `bootpart`): two small partitions the host reads **through registers, before the controller is enabled and without any
//! queue**, to fetch a boot image from the drive; written by Firmware Image Download + Firmware Commit.
//!
//! **Everything about register layouts, field positions and commit actions is from memory of the NVM Express Base Specification (2.0 era) and is
//! unchecked against it** (docs/BOOTPART.md).  Only the model's own host side is tested; no real host driver has read from this.
//!
//! | Where | What |
//! |---|---|
//! | CAP bit 45 | BPS: boot partitions supported |
//! | 40h BPINFO | BPSZ \[14:0\] size in 128 KiB units (1), BRS \[25:24\] read status (0 none, 1 in progress, 2 success, 3 error), ABPID \[31\] active partition |
//! | 44h BPRSEL | BPRSZ \[9:0\] read size and BPROF \[29:10\] offset (both in 4 KiB units), BPID \[31\] partition; **the write starts the read** |
//! | 48h BPMBL | memory buffer location, bits 63:12 (4 KiB aligned); set it before BPRSEL |
//! | Firmware Commit CA 6 | replace the boot partition BPID (CDW10 bit 31) with the downloaded image |
//! | Firmware Commit CA 7 | mark the boot partition BPID active |
//! | Log page 15h | BPINFO (the rest of the page is zero here) |
//!
//! **Read.**  A BPRSEL write while a read is in progress is ignored.  Otherwise it checks the request (non-zero size, inside the partition, a buffer inside the
//! host memory window, BPMBL set) and sets BRS to 1; the bytes are copied to the host buffer at once and BRS becomes 2 after a modelled flash time
//! ([`BP_READ_BASE_NS`] + [`BP_READ_NS_PER_4K`] per 4 KiB); a bad request sets BRS to 3.  It works with CC.EN = 0.  A controller reset or NSSR clears BRS to 0 (and a read
//! that was in flight is dropped); the partitions and the active id survive.  The area after an image up to the partition size reads as zero.
//!
//! **Write.**  The downloaded bytes must cover one contiguous range from offset 0 (a partition image is opaque host data: no header and no root-of-trust
//! measurement; with the secure boot fuse and the `rot` feature it has to be a firmware image (`fwupdate.rs` format) with a valid signature trailer from a trusted key,
//! as for a slot, else Invalid Firmware Image), at most [`BP_BYTES`], else Invalid Firmware Image.  CA 6 needs FS = 0.  CA 7 on an empty partition is Invalid Firmware Image.  The
//! image replaces the partition; if it was the active one the active id stays.  A new drive has both partitions empty and BP0 active.
//!
//! **Not done:** boot partition write protection (Set Features, a later optional part), keeping the partitions in NOR (they are RAM, lost at power-off; with NOR
//! attached the host must rewrite them), reads that need bus mastering (no PCIe bus-master check), an error/AEN on a failed read, the exact log page 15h contents beyond BPINFO.

use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use crate::config::*;
use crate::nvme::*;
use crate::system::Ssd;
use crate::time::now_ns;

pub const REG_BPINFO: u32 = 0x40;
pub const REG_BPRSEL: u32 = 0x44;
pub const REG_BPMBL: u32 = 0x48; // low dword; the high dword is at 4Ch
pub const CA_REPLACE_BOOT: u8 = 6;
pub const CA_ACTIVATE_BOOT: u8 = 7;
/// Partition size in 128 KiB units (BPINFO.BPSZ).
pub const BP_UNITS: u32 = 1;
pub const BP_BYTES: usize = BP_UNITS as usize * 128 * 1024;
/// Modelled flash time of a boot partition read.
pub const BP_READ_BASE_NS: u64 = crate::config::model(50_000);
pub const BP_READ_NS_PER_4K: u64 = crate::config::model(20_000);

pub const BRS_NONE: u32 = 0;
pub const BRS_BUSY: u32 = 1;
pub const BRS_DONE: u32 = 2;
pub const BRS_ERROR: u32 = 3;

pub struct BootPart {
    parts: RefCell<[Vec<u8>; 2]>,
    active: Cell<u8>,
    brs: Cell<u32>,
    done_at: Cell<u64>,
    sel: Cell<u32>,
    mbl: Cell<u64>,
    reads: Cell<u32>,
}

impl BootPart {
    pub fn new() -> Self {
        BootPart {
            parts: RefCell::new([Vec::new(), Vec::new()]),
            active: Cell::new(0),
            brs: Cell::new(BRS_NONE),
            done_at: Cell::new(0),
            sel: Cell::new(0),
            mbl: Cell::new(0),
            reads: Cell::new(0),
        }
    }

    fn brs_now(&self) -> u32 {
        if self.brs.get() == BRS_BUSY && now_ns() >= self.done_at.get() {
            self.brs.set(BRS_DONE);
        }
        self.brs.get()
    }

    /// BPINFO.
    pub fn info(&self) -> u32 {
        BP_UNITS | self.brs_now() << 24 | (self.active.get() as u32) << 31
    }

    /// Controller reset / NSSR: the read status and the registers go back to 0; the images stay.
    pub(crate) fn reset(&self) {
        self.brs.set(BRS_NONE);
        self.sel.set(0);
        self.mbl.set(0);
    }

    /// Image bytes of partition `id` (0 / 1), without the zero padding.
    pub fn image(&self, id: usize) -> Vec<u8> {
        self.parts.borrow()[id].clone()
    }

    /// (active partition, reads completed or started since boot).
    pub fn counters(&self) -> (u8, u32) {
        (self.active.get(), self.reads.get())
    }

    pub(crate) fn replace(&self, id: usize, img: Vec<u8>) {
        self.parts.borrow_mut()[id] = img;
    }

    pub(crate) fn set_active(&self, id: u8) -> bool {
        if self.parts.borrow()[id as usize].is_empty() {
            return false;
        }
        self.active.set(id);
        true
    }
}

impl Default for BootPart {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// Register read at `off`, if it is a boot partition register.
    pub(crate) fn bp_reg_read(&self, off: u32) -> Option<u32> {
        let b = &self.nvme.bp;
        Some(match off {
            REG_BPINFO => b.info(),
            REG_BPRSEL => b.sel.get(),
            REG_BPMBL => b.mbl.get() as u32,
            0x4C => (b.mbl.get() >> 32) as u32,
            _ => return None,
        })
    }

    /// Register write at `off`; true if it was a boot partition register.
    pub(crate) fn bp_reg_write(&self, off: u32, v: u32) -> bool {
        let b = &self.nvme.bp;
        match off {
            REG_BPINFO => {} // read only
            REG_BPMBL => {
                if b.brs_now() != BRS_BUSY {
                    b.mbl.set(b.mbl.get() & !0xFFFF_FFFF | (v & !0xFFF) as u64);
                }
            }
            0x4C => {
                if b.brs_now() != BRS_BUSY {
                    b.mbl.set(b.mbl.get() & 0xFFFF_FFFF | (v as u64) << 32);
                }
            }
            REG_BPRSEL => {
                if b.brs_now() == BRS_BUSY {
                    return true; // ignored while a read is running
                }
                b.sel.set(v);
                self.bp_start_read(v);
            }
            _ => return false,
        }
        true
    }

    fn bp_start_read(&self, sel: u32) {
        let b = &self.nvme.bp;
        let size = (sel & 0x3FF) as usize * 4096;
        let off = ((sel >> 10) & 0xF_FFFF) as usize * 4096;
        let id = (sel >> 31) as usize;
        let mbl = b.mbl.get();
        let end = off + size;
        let in_host = mbl >= HOST_MEM_BASE && mbl.checked_add(size as u64).is_some_and(|e| e <= HOST_MEM_BASE + HOST_MEM_SIZE as u64);
        if size == 0 || end > BP_BYTES || mbl == 0 || !in_host {
            b.brs.set(BRS_ERROR);
            return;
        }
        let data = {
            let p = b.parts.borrow();
            let img = &p[id];
            let mut d = alloc::vec![0u8; size];
            if off < img.len() {
                let n = (img.len() - off).min(size);
                d[..n].copy_from_slice(&img[off..off + n]);
            }
            d
        };
        self.host_copy_in(mbl, &data);
        b.reads.set(b.reads.get() + 1);
        b.done_at.set(now_ns() + BP_READ_BASE_NS + (size as u64 / 4096) * BP_READ_NS_PER_4K);
        b.brs.set(BRS_BUSY);
    }

    /// Firmware Commit, boot partition actions.  `bpid` is CDW10 bit 31.
    pub(crate) fn bp_commit(&self, ca: u8, fs: u8, bpid: u8) -> (NvmeStatus, u32) {
        let b = &self.nvme.bp;
        if fs != 0 {
            return (NvmeStatus::INVALID_FIELD, 0);
        }
        match ca {
            CA_REPLACE_BOOT => match self.nvme.fwu.take_raw_download(BP_BYTES) {
                Some(img) => {
                    #[cfg(feature = "rot")]
                    if self.rot_check_opaque(&img).is_err() {
                        return (NvmeStatus::FW_INVALID_IMAGE, 0); // secure boot: the partition image has to be signed by a trusted key
                    }
                    b.replace(bpid as usize, img);
                    (NvmeStatus::SUCCESS, 0)
                }
                None => (NvmeStatus::FW_INVALID_IMAGE, 0),
            },
            _ => {
                if b.set_active(bpid) {
                    (NvmeStatus::SUCCESS, 0)
                } else {
                    (NvmeStatus::FW_INVALID_IMAGE, 0)
                }
            }
        }
    }

    /// Boot partition state for tests and the shell.
    pub fn bp_state(&self) -> &BootPart {
        &self.nvme.bp
    }
}
