//! The `--dir` option of the server binaries: the drive kept in files in that directory (feature `file-media`), or the simulated NAND (in memory) without one.
//! Exits with a message when the drive cannot be opened.

use nvme_rs::Ssd;

pub fn open(dir: Option<String>) -> Ssd {
    match dir {
        None => Ssd::new(),
        #[cfg(feature = "file-media")]
        Some(d) => {
            let f = nvme_rs::file_drive::DriveFiles::in_dir(&d);
            nvme_rs::sim::run(nvme_rs::file_drive::open_drive(&f, Default::default()))
                .unwrap_or_else(|e| {
                    eprintln!("cannot open the drive: {e}");
                    std::process::exit(1);
                })
        }
        #[cfg(not(feature = "file-media"))]
        Some(_) => {
            eprintln!("--dir needs the file-media feature");
            std::process::exit(2);
        }
    }
}
