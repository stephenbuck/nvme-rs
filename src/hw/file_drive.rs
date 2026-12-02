//! A whole drive on files (feature `file-media`, needs `std`): where the paths are given.
//!
//! [`DriveFiles`] names the two files a drive keeps:
//!
//! | file | holds |
//! |---|---|
//! | `flash.img` (`FileNand`) | all the flash: the block namespace, the key-value log, the zoned namespace, the FTL's own checkpoint and journal |
//! | `otp.bin` (`OtpFile`, with feature `otp`) | the fuse array |
//! | `nor.img` (`FileNor`, with feature `nor-media`) | what the controller keeps in NOR: SMART counters, the error log, saved features, firmware slots |
//!
//! ```ignore
//! let files = DriveFiles::in_dir("my-drive");           // my-drive/flash.img, my-drive/otp.bin
//! let ssd = open_drive(&files, NvmeVersion::default()).await?;
//! drive_files(&ssd, &files, async { ... }).await?;     // runs the firmware with the NOR file mounted (feature nor-media); `ssd.drive(..)` runs without it
//! ```
//!
//! `open_drive` creates what is missing, mounts the FTL from the image (so the mapping, the KV store and the zones come back), and attaches the OTP file.
//! The key-value store and the zones are *in* `flash.img` (hidden FTL pages): they have no files of their own.  Controller state that is not on the flash
//! in this build (the namespace table, SMART counters, saved features, TCG state, reservations ...) starts fresh every time a drive is opened.

use std::path::{Path, PathBuf};

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;

use crate::file_nand::FileNand;
use crate::ftl::Ftl;
use crate::nand_async::Cached;
use crate::{NvmeVersion, Ssd};

#[derive(Clone, Debug)]
pub struct DriveFiles {
    pub flash: PathBuf,
    pub otp: PathBuf,
    pub nor: PathBuf,
    pub pmr: PathBuf,
}

impl DriveFiles {
    /// `dir/flash.img` and `dir/otp.bin`.
    pub fn in_dir(dir: impl AsRef<Path>) -> Self {
        let d = dir.as_ref();
        DriveFiles { flash: d.join("flash.img"), otp: d.join("otp.bin"), nor: d.join("nor.img"), pmr: d.join("pmr.img") }
    }
}

/// Open (creating what is missing) the drive on `files`.
pub async fn open_drive(files: &DriveFiles, ver: NvmeVersion) -> Result<Ssd, String> {
    for p in [&files.flash, &files.otp, &files.nor, &files.pmr] {
        if let Some(d) = p.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(d).map_err(|e| format!("{}: {e}", d.display()))?;
        }
    }
    let nand = FileNand::open_or_create(&files.flash).map_err(|e| format!("{}: {e:?}", files.flash.display()))?;
    let nand = Cached::attach(nand).await;
    let mut ftl = Ftl::new(nand);
    ftl.mount().await;
    let ssd = Ssd::with_media(Box::new(ftl), ver);
    #[cfg(feature = "otp")]
    ssd.otp_attach_backing(Box::new(crate::file_otp::OtpFile::new(&files.otp))).map_err(|e| format!("{}: {e:?}", files.otp.display()))?;
    #[cfg(feature = "pmr")]
    ssd.pmr_attach_backing(Box::new(crate::file_pmr::PmrFile::new(&files.pmr))).map_err(|_| format!("{}: not a PMR image of this size", files.pmr.display()))?;
    Ok(ssd)
}

/// Run the firmware on `ssd` with the NOR file mounted (SMART, the error log, saved features and firmware slots are read from it and kept in it) while `body` runs.
#[cfg(feature = "nor-media")]
pub async fn drive_files<B: core::future::Future>(ssd: &Ssd, files: &DriveFiles, body: B) -> Result<B::Output, String> {
    let nor = crate::file_nor::FileNor::open_or_create(&files.nor).map_err(|e| format!("{}: {e}", files.nor.display()))?;
    ssd.drive_with_nor(nor, body).await.map_err(|e| format!("NOR: {e:?}"))
}
