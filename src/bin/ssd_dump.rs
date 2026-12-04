//! `ssd-dump`: print what is in the drive's backing files as JSON.  Read-only; it never modifies a file.
//!
//! ```text
//! ssd-dump otp   FILE [--secrets]
//! ssd-dump nor   FILE [--no-values] [--extract-fw SLOT OUT]
//! ssd-dump flash FILE [--blocks] [--pages] [--lba N [--data]] [--page PPN [--data]]
//! ssd-dump pmr   FILE [--data]
//! ssd-dump dir   DIR              (otp.bin, nor.img, flash.img and pmr.img of a `shell --dir` drive, in one object)
//! ```
//!
//! Output is pretty-printed JSON on stdout; errors are `{"error": ...}` on stdout and exit status 1 (2 for a bad command line).  The files are read directly
//! (no firmware is started), so a file that is damaged is still described: each part says whether its checks passed.
//!
//! * `otp`: the fuse words, the decoded lifecycle / configuration / locks, the counters and the CRC.  The UDS is **redacted** unless `--secrets` is given.
//! * `nor --extract-fw SLOT OUT`: also write the stored firmware image of slot SLOT (0-based, as listed; image and signature trailer) to OUT.  Every slot
//!   with an image shows its decoded header, the SHA-256 and, if there is a trailer, whether its LMS signature is valid (not whether the key is trusted).
//! * `nor`: the log sectors (header state, every record with key, length, sequence, CRC check and whether it is the live one for its key, and the value in
//!   hex), the decoded firmware slot table, and what each firmware image area holds.  The file stores the complement of the chip, this tool undoes that.
//! * `pmr`: the Persistent Memory Region image: its size (a valid image is exactly 128 KiB), how many bytes are nonzero, and the runs of nonzero bytes
//!   (stretches less than 16 bytes apart are one run; at most 64 are listed).  `--data` adds each run as hex.  The file holds only the bytes that are
//!   durable: writes of a lossy region that were not yet flushed are not in it.
//! * `flash`: the header and geometry, bad / erase-count summary, a count of erased / programmed / torn pages, and, from the newest page of every LBA, how
//!   many LBAs are mapped in the host, KV and zoned regions.  `--blocks` lists every block, `--pages` every programmed page, `--lba N` the pages that hold
//!   LBA N (newest first), `--page PPN` one slot; `--data` adds the 4 KiB of the page(s) as hex.
//!
//! Layouts are those of `src/hw/file_otp.rs`, `file_nor.rs`, `file_nand.rs`; what the logical addresses mean comes from this build's `config.rs`, so the
//! region counts are only given when the image has the geometry of this build.  Spec-style fields are decoded from memory of this firmware's own formats.

use nvme_rs::config as cfg;
use nvme_rs::util::crc::{crc32, crc32_parts};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};

// ---- a small JSON value ---------------------------------------------------------------------------------------------

enum J {
    Null,
    Bool(bool),
    Int(i128),
    Str(String),
    Arr(Vec<J>),
    Obj(Vec<(&'static str, J)>),
}

fn n(v: impl Into<i128>) -> J {
    J::Int(v.into())
}
fn s(v: impl Into<String>) -> J {
    J::Str(v.into())
}
fn hex(b: &[u8]) -> J {
    let mut o = String::with_capacity(b.len() * 2);
    for x in b {
        let _ = write!(o, "{x:02x}");
    }
    J::Str(o)
}
fn h32(v: u32) -> J {
    J::Str(format!("0x{v:08x}"))
}

impl J {
    fn put(&self, o: &mut String, ind: usize) {
        let pad = |o: &mut String, k: usize| o.push_str(&"  ".repeat(k));
        match self {
            J::Null => o.push_str("null"),
            J::Bool(b) => o.push_str(if *b { "true" } else { "false" }),
            J::Int(i) => {
                let _ = write!(o, "{i}");
            }
            J::Str(t) => {
                o.push('"');
                for c in t.chars() {
                    match c {
                        '"' => o.push_str("\\\""),
                        '\\' => o.push_str("\\\\"),
                        '\n' => o.push_str("\\n"),
                        c if (c as u32) < 0x20 => {
                            let _ = write!(o, "\\u{:04x}", c as u32);
                        }
                        c => o.push(c),
                    }
                }
                o.push('"');
            }
            J::Arr(v) if v.is_empty() => o.push_str("[]"),
            J::Arr(v) => {
                // arrays of scalars stay on one line
                if v.iter().all(|x| matches!(x, J::Int(_) | J::Bool(_) | J::Null)) && v.len() <= 16 {
                    o.push('[');
                    for (i, x) in v.iter().enumerate() {
                        if i > 0 {
                            o.push_str(", ");
                        }
                        x.put(o, ind);
                    }
                    o.push(']');
                    return;
                }
                o.push_str("[\n");
                for (i, x) in v.iter().enumerate() {
                    pad(o, ind + 1);
                    x.put(o, ind + 1);
                    o.push_str(if i + 1 < v.len() { ",\n" } else { "\n" });
                }
                pad(o, ind);
                o.push(']');
            }
            J::Obj(v) if v.is_empty() => o.push_str("{}"),
            J::Obj(v) => {
                o.push_str("{\n");
                for (i, (k, x)) in v.iter().enumerate() {
                    pad(o, ind + 1);
                    let _ = write!(o, "\"{k}\": ");
                    x.put(o, ind + 1);
                    o.push_str(if i + 1 < v.len() { ",\n" } else { "\n" });
                }
                pad(o, ind);
                o.push('}');
            }
        }
    }
}

type R<T> = Result<T, String>;

fn le16(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn le32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}
fn le64(b: &[u8], o: usize) -> u64 {
    u64::from_le_bytes(b[o..o + 8].try_into().unwrap())
}

fn read_all(path: &str) -> R<Vec<u8>> {
    let mut v = Vec::new();
    File::open(path).and_then(|mut f| f.read_to_end(&mut v)).map_err(|e| format!("{path}: {e}"))?;
    Ok(v)
}

// ---- otp.bin ---------------------------------------------------------------------------------------------------------

const OTP_WORDS: usize = 64;
const OTP_LEN: usize = 8 + 4 + 4 + 4 * OTP_WORDS + 24 + 4;

fn dump_otp(path: &str, secrets: bool) -> R<J> {
    let b = read_all(path)?;
    let mut o: Vec<(&'static str, J)> = vec![("file", s(path)), ("size", n(b.len() as u64)), ("expected_size", n(OTP_LEN as u64))];
    if b.is_empty() {
        o.push(("state", s("empty (created, never written: a blank chip)")));
        return Ok(J::Obj(o));
    }
    let magic_ok = b.len() >= 8 && &b[0..8] == b"SSDOTP01";
    if b.len() != OTP_LEN || !magic_ok {
        o.push(("state", s("corrupt (wrong size or magic): the firmware refuses to start with it")));
        o.push(("magic_ok", J::Bool(magic_ok)));
        return Ok(J::Obj(o));
    }
    let crc_ok = le32(&b, OTP_LEN - 4) == crc32(&b[..OTP_LEN - 4]);
    let version = le32(&b, 8);
    let words: Vec<u32> = (0..OTP_WORDS).map(|i| le32(&b, 16 + 4 * i)).collect();
    let st = 16 + 4 * OTP_WORDS;
    o.push(("state", s(if crc_ok && version == 1 { "valid" } else { "corrupt (CRC or version): the firmware refuses to start with it" })));
    o.push(("version", n(version)));
    o.push(("crc_ok", J::Bool(crc_ok)));
    o.push(("crc32", h32(le32(&b, OTP_LEN - 4))));
    o.push((
        "stats",
        J::Obj(vec![("programs", n(le64(&b, st))), ("bits_blown", n(le64(&b, st + 8))), ("rejected", n(le64(&b, st + 16)))]),
    ));
    let w = |i: usize| words[i];
    let range = |a: usize, c: usize| -> Vec<u8> { words[a..a + c].iter().flat_map(|x| x.to_le_bytes()).collect() };
    let lc = w(0);
    let lc_name = match lc {
        0 => "blank",
        1 => "manufacturing",
        2 => "provisioned",
        4 => "secured",
        8 => "RMA",
        _ => "unknown / several bits",
    };
    let cfgw = w(1);
    let locks = w(2);
    let flag = |v: u32, m: u32| J::Bool(v & m != 0);
    o.push((
        "decoded",
        J::Obj(vec![
            ("lifecycle", J::Obj(vec![("word", h32(lc)), ("name", s(lc_name))])),
            (
                "config",
                J::Obj(vec![
                    ("word", h32(cfgw)),
                    ("secure_boot", flag(cfgw, 1)),
                    ("debug_lock", flag(cfgw, 2)),
                    ("rollback_protect", flag(cfgw, 4)),
                    ("rotpk0_revoked", flag(cfgw, 1 << 8)),
                    ("rotpk1_revoked", flag(cfgw, 1 << 9)),
                ]),
            ),
            (
                "locks",
                J::Obj(vec![
                    ("word", h32(locks)),
                    ("config", flag(locks, 1)),
                    ("rotpk0", flag(locks, 2)),
                    ("rotpk1", flag(locks, 4)),
                    ("uid", flag(locks, 8)),
                    ("uds", flag(locks, 16)),
                    ("oem", flag(locks, 32)),
                ]),
            ),
            ("rotpk0", hex(&range(4, 8))),
            ("rotpk1", hex(&range(12, 8))),
            ("uid", hex(&range(20, 4))),
            ("uds", if secrets { hex(&range(24, 8)) } else { s("<redacted: --secrets shows it>") }),
            ("uds_blank", J::Bool(range(24, 8).iter().all(|&x| x == 0))),
            ("svn_words", J::Arr(vec![n(w(32)), n(w(33))])),
            ("oem", hex(&range(34, 30))),
        ]),
    ));
    let raw: Vec<J> = words
        .iter()
        .enumerate()
        .map(|(i, &x)| if (24..32).contains(&i) && !secrets { s("<redacted>") } else { h32(x) })
        .collect();
    o.push(("words", J::Arr(raw)));
    Ok(J::Obj(o))
}

// ---- nor.img ---------------------------------------------------------------------------------------------------------

const SECTOR: usize = 4096;
const SEC_MAGIC: u32 = 0x3152_4F4E;
const REC_MAGIC: u16 = 0xA55A;
const REC_HDR: usize = 16;
const HDR: usize = 16;

fn key_name(k: u16) -> String {
    match k {
        1 => "smart".into(),
        2 => "features".into(),
        3 => "clean_shutdown".into(),
        4 => "error_count".into(),
        0x10 => "fw_state".into(),
        0x11..=0x1F => format!("fw_slot_{}", k - 0x11),
        0x20 => "boot".into(),
        0x30 => "namespace_table".into(),
        0x31 => "ana".into(),
        0x32 => "lba_formats".into(),
        0x40 => "opal".into(),
        0x41 => "media_keys".into(),
        0x100..=0x1FF => format!("error_log_{}", k - 0x100),
        _ => "unknown".into(),
    }
}

/// The `lba_formats` record: per namespace slot (NSID 1, then the managed ones), the LBA format, its metadata size, PI type and location
/// (which end of the metadata the PI is at: what `flash` shows as `pi_if_first` / `pi_if_last`, or `if_first` / `if_last` of
/// `pi_32b` / `pi_64b`), its PI format, and extended LBAs.
fn lba_formats_json(v: &[u8]) -> J {
    J::Arr(
        v.as_chunks::<2>().0.iter()
            .enumerate()
            .map(|(i, b)| {
                let lbaf = usize::from(b[0] & 0xF);
                J::Obj(vec![
                    ("slot", n(i as u64)),
                    ("lbaf", n(lbaf as u64)),
                    ("metadata_bytes", nvme_rs::pi::LBAF_MS.get(lbaf).map_or(J::Null, |&m| n(m as u64))),
                    ("pi_format", nvme_rs::pi::LBAF_PIF.get(lbaf).map_or(J::Null, |p| s(pif_name(*p)))),
                    ("pi_type", n(u64::from(b[1]))),
                    ("pi_location", s(if b[1] == 0 { "none" } else if b[0] & 0x20 != 0 { "last" } else { "first" })),
                    ("extended_lbas", J::Bool(b[0] & 0x10 != 0)),
                ])
            })
            .collect(),
    )
}

fn dump_nor(path: &str, values: bool, extract: Option<(usize, &str)>) -> R<J> {
    let mut b = read_all(path)?;
    let expect = cfg::NOR_LOG_SECTORS * SECTOR + cfg::FW_SLOTS * cfg::FW_IMAGE_MAX.div_ceil(SECTOR) * SECTOR + 8 * SECTOR;
    for x in b.iter_mut() {
        *x = !*x; // the file holds the complement of the chip
    }
    let mut o: Vec<(&'static str, J)> = vec![("file", s(path)), ("size", n(b.len() as u64)), ("expected_size", n(expect as u64))];
    if b.len() < cfg::NOR_LOG_SECTORS * SECTOR {
        return Err(format!("{path}: too small for a NOR image"));
    }
    let mut live: BTreeMap<u16, (u32, Vec<u8>)> = BTreeMap::new();
    let mut sectors = Vec::new();
    for i in 0..cfg::NOR_LOG_SECTORS {
        let sec = &b[i * SECTOR..(i + 1) * SECTOR];
        let mut so: Vec<(&'static str, J)> = vec![("index", n(i as u64)), ("offset", n((i * SECTOR) as u64))];
        if sec.iter().all(|&x| x == 0xFF) {
            so.push(("state", s("erased")));
            sectors.push(J::Obj(so));
            continue;
        }
        let ok = le32(sec, 0) == SEC_MAGIC && crc32(&sec[0..8]) == le32(sec, 8);
        so.push(("state", s(if ok { "log" } else { "bad header (torn erase or program; the firmware erases it)" })));
        if !ok {
            sectors.push(J::Obj(so));
            continue;
        }
        so.push(("seq", n(le32(sec, 4))));
        let mut recs = Vec::new();
        let mut off = HDR;
        let mut clean = true;
        loop {
            if off + REC_HDR > SECTOR {
                break;
            }
            let h = &sec[off..off + REC_HDR];
            if h.iter().all(|&x| x == 0xFF) {
                break;
            }
            let (magic, key, len, seq, crc) = (le16(h, 0), le16(h, 2), le16(h, 4) as usize, le32(h, 8), le32(h, 12));
            if magic != REC_MAGIC || off + REC_HDR + len > SECTOR {
                clean = false;
                break;
            }
            let val = &sec[off + REC_HDR..off + REC_HDR + len];
            let good = crc32_parts(&[&key.to_le_bytes(), &(len as u16).to_le_bytes(), &seq.to_le_bytes(), val]) == crc;
            let mut ro: Vec<(&'static str, J)> =
                vec![("offset", n(off as u64)), ("key", h32(key as u32)), ("name", s(key_name(key))), ("len", n(len as u64)), ("seq", n(seq)), ("crc_ok", J::Bool(good))];
            if values {
                ro.push(("value", hex(val)));
            }
            if !good {
                recs.push(J::Obj(ro));
                clean = false;
                break;
            }
            if live.get(&key).is_none_or(|(q, _)| seq >= *q) {
                live.insert(key, (seq, val.to_vec()));
            }
            recs.push(J::Obj(ro));
            off += (REC_HDR + len).div_ceil(4) * 4;
        }
        so.push(("clean_tail", J::Bool(clean)));
        so.push(("used_bytes", n(off as u64)));
        so.push(("records", J::Arr(recs)));
        sectors.push(J::Obj(so));
    }
    o.push(("log_sectors", J::Arr(sectors)));
    let lv: Vec<J> = live
        .iter()
        .map(|(k, (q, v))| {
            let mut e: Vec<(&'static str, J)> = vec![("key", h32(*k as u32)), ("name", s(key_name(*k))), ("seq", n(*q)), ("len", n(v.len() as u64))];
            if *k == 0x32 {
                e.push(("formats", lba_formats_json(v)));
            }
            if values {
                e.push(("value", hex(v)));
            }
            J::Obj(e)
        })
        .collect();
    o.push(("live", J::Arr(lv)));

    // firmware slots: record + image area
    let base = cfg::NOR_LOG_SECTORS * SECTOR;
    let slot_bytes = cfg::FW_IMAGE_MAX.div_ceil(SECTOR) * SECTOR;
    let mut slots = Vec::new();
    for i in 0..cfg::FW_SLOTS {
        let mut e: Vec<(&'static str, J)> = vec![("slot", n(i as u64)), ("offset", n((base + i * slot_bytes) as u64))];
        let rec = live.get(&(0x11 + i as u16)).map(|(_, v)| v.clone());
        let mut want: Option<(usize, u32, usize)> = None; // image size, CRC of the stored bytes, trailer length
        match rec {
            Some(v) if v.len() >= 18 && v[0] == 1 => {
                let size = le32(&v, 10) as usize;
                let crc = le32(&v, 14);
                let tlen = if v.len() >= 20 { le16(&v, 18) as usize } else { 0 };
                want = Some((size, crc, tlen));
                e.push(("record", J::Obj(vec![
                    ("valid", J::Bool(true)),
                    ("activation", s(nvme_rs::fwupdate::Activation::from_code(v[1]).name().to_string())),
                    ("revision", s(String::from_utf8_lossy(&v[2..10]).trim_end_matches('\0').trim().to_string())),
                    ("size", n(size as u64)),
                    ("trailer_len", n(tlen as u64)),
                    ("crc32", h32(crc)),
                ])));
            }
            Some(_) => e.push(("record", J::Obj(vec![("valid", J::Bool(false))]))),
            None => e.push(("record", J::Null)),
        }
        let a = base + i * slot_bytes;
        if a + slot_bytes <= b.len() {
            let area = &b[a..a + slot_bytes];
            let used = area.iter().rposition(|&x| x != 0xFF).map_or(0, |p| p + 1);
            e.push(("image_bytes_programmed", n(used as u64)));
            if let Some((size, crc, tlen)) = want {
                let stored = size + tlen;
                let ok = stored <= area.len() && crc32(&area[..stored]) == crc;
                e.push(("image_crc_ok", J::Bool(ok)));
                if size > 0 && stored <= area.len() {
                    e.push(("image", describe_image(&area[..stored])));
                    if let Some((x, out)) = extract {
                        if x == i {
                            std::fs::write(out, &area[..stored]).map_err(|er| format!("{out}: {er}"))?;
                            e.push(("extracted_to", s(out)));
                        }
                    }
                }
            }
            if size_zero_factory(want) {
                e.push(("image", s("factory image: it has no copy in the NOR")));
            }
        }
        slots.push(J::Obj(e));
    }
    o.push(("firmware_slots", J::Arr(slots)));
    Ok(J::Obj(o))
}

fn size_zero_factory(w: Option<(usize, u32, usize)>) -> bool {
    matches!(w, Some((0, _, _)))
}

/// What the bytes of a stored firmware image say: header, payload CRC, and the signature trailer if there is one.
fn describe_image(b: &[u8]) -> J {
    let Some(info) = nvme_rs::fwupdate::parse_fw_image(b) else {
        return J::Obj(vec![("format", s("not a firmware image of this firmware (bad magic, length or payload CRC)"))]);
    };
    let size = info.size as usize;
    let mut o: Vec<(&'static str, J)> = vec![
        ("revision", s(String::from_utf8_lossy(&info.rev).trim().to_string())),
        ("activation", s(info.activation.name().to_string())),
        ("payload_bytes", n((size - 32) as u64)),
        ("image_sha256", hex(&nvme_rs::rot::sha256(&b[..size]))),
    ];
    let t = &b[size..];
    if t.is_empty() {
        o.push(("signature", s("none")));
        return J::Obj(o);
    }
    if t.len() != nvme_rs::rot::TRAILER_LEN || &t[..8] != b"SSDSIG01" {
        o.push(("signature", s("trailer present but not of the format of this firmware")));
        return J::Obj(o);
    }
    let svn = le32(t, 8);
    let pk = &t[12..12 + nvme_rs::rot::LMS_PUBKEY_LEN];
    let sig = &t[12 + nvme_rs::rot::LMS_PUBKEY_LEN..];
    let mut m = b[..size].to_vec();
    m.extend_from_slice(&svn.to_le_bytes());
    o.push((
        "signature",
        J::Obj(vec![
            ("scheme", s("LMS / LM-OTS, SHA-256, H=5, w=8")),
            ("svn", n(svn)),
            ("valid", J::Bool(nvme_rs::rot::lms_verify(pk, &m, sig))),
            ("key_sha256", hex(&nvme_rs::rot::sha256(pk))),
            ("note", s("valid says the signature matches the key in the trailer; whether the key is trusted depends on the ROTPK fuses (ssd-dump otp)")),
        ]),
    ));
    J::Obj(o)
}

// ---- flash.img -------------------------------------------------------------------------------------------------------

struct Opts {
    blocks: bool,
    pages: bool,
    data: bool,
    lba: Option<u32>,
    page: Option<u32>,
}

/// The page's record (`r`, the spare after the data) is whole: magic, and the CRC over the data, the record and the metadata it holds.
/// Returns the metadata (empty if the page has none), or `None` for a torn page.
fn page_rec<'a>(data: &[u8], r: &'a [u8]) -> Option<&'a [u8]> {
    let md_len = usize::from(r[24]);
    if le32(r, 0) != 0x4650_4731 || 32 + md_len > r.len() {
        return None;
    }
    let md = &r[32..32 + md_len];
    (le32(r, 28) == crc32_parts(&[data, &r[..28], md])).then_some(md)
}

/// A page's metadata: the bytes, and the protection information as it would read at the start (PIL = 0) and at the end (PIL = 1) of the
/// metadata, as the 8 byte tuple of the 16b guard and (from 16 bytes of metadata) the 16 byte ones of the 32b and 64b guards; the
/// drive's LBA format (in NOR) says which, if any, is the PI.  With the data: its guard in each format (CRC-16 T10-DIF, CRC-32C,
/// CRC-64/NVME), to compare.
fn md_json(md: &[u8], data: Option<&[u8]>) -> J {
    let pi = |b: &[u8]| {
        J::Obj(vec![
            ("guard", s(format!("{:04x}", u16::from_be_bytes([b[0], b[1]])))),
            ("application_tag", s(format!("{:04x}", u16::from_be_bytes([b[2], b[3]])))),
            ("reference_tag", s(format!("{:08x}", u32::from_be_bytes([b[4], b[5], b[6], b[7]])))),
        ])
    };
    let mut o: Vec<(&'static str, J)> = vec![("bytes", n(md.len() as u64)), ("hex", hex(md))];
    if md.len() >= 8 {
        o.push(("pi_if_first", pi(&md[..8])));
        if md.len() > 8 {
            o.push(("pi_if_last", pi(&md[md.len() - 8..])));
        }
        if let Some(d) = data {
            o.push(("data_guard", s(format!("{:04x}", nvme_rs::pi::crc16_update(0, d)))));
            if md.len() > 8 {
                // PIL = 1: the guard also covers the metadata before the PI
                o.push(("data_guard_if_last", s(format!("{:04x}", nvme_rs::pi::crc16_update(nvme_rs::pi::crc16_update(0, d), &md[..md.len() - 8])))));
            }
        }
    }
    // the 16 byte tuples of the 32b and 64b guard formats, read the same two ways
    for (key, pif, lbaf) in [("pi_32b", nvme_rs::pi::Pif::G32, 4u8), ("pi_64b", nvme_rs::pi::Pif::G64, 3)] {
        if md.len() >= 16 {
            o.push((key, wide_pi_json(md, data, pif, lbaf)));
        }
    }
    J::Obj(o)
}

fn pif_name(p: nvme_rs::pi::Pif) -> &'static str {
    match p {
        nvme_rs::pi::Pif::G16 => "16b_guard",
        nvme_rs::pi::Pif::G32 => "32b_guard",
        nvme_rs::pi::Pif::G64 => "64b_guard",
    }
}

/// A 16 byte PI tuple of format `pif` at the start and at the end of `md` (`lbaf`: a format whose metadata is just that tuple), and the
/// data's guard in that format (with the PI last, over the metadata before it as well).
fn wide_pi_json(md: &[u8], data: Option<&[u8]>, pif: nvme_rs::pi::Pif, lbaf: u8) -> J {
    use nvme_rs::pi::{get_pi, guard_over, NsFmt};
    let gw = if pif == nvme_rs::pi::Pif::G32 { 8 } else { 16 };
    let rw = pif.ref_bits().div_ceil(4) as usize;
    let tuple = |b: &[u8]| {
        let p = get_pi(b, NsFmt { lbaf, pit: 1, ..Default::default() });
        let mut t = vec![("guard", s(format!("{:0gw$x}", p.guard))), ("application_tag", s(format!("{:04x}", p.app)))];
        if pif.sts() > 0 {
            t.push(("storage_tag", s(format!("{:04x}", p.st))));
        }
        t.push(("reference_tag", s(format!("{:0rw$x}", p.rf))));
        J::Obj(t)
    };
    let mut o = vec![("if_first", tuple(&md[..16]))];
    if md.len() > 16 {
        o.push(("if_last", tuple(&md[md.len() - 16..])));
    }
    if let Some(d) = data {
        o.push(("data_guard", s(format!("{:0gw$x}", guard_over(pif, &[d])))));
        if md.len() > 16 {
            o.push(("data_guard_if_last", s(format!("{:0gw$x}", guard_over(pif, &[d, &md[..md.len() - 16]])))));
        }
    }
    J::Obj(o)
}

fn dump_flash(path: &str, op: &Opts) -> R<J> {
    let mut f = File::open(path).map_err(|e| format!("{path}: {e}"))?;
    let flen = f.metadata().map_err(|e| format!("{path}: {e}"))?.len();
    let mut h = [0u8; 4096];
    f.read_exact(&mut h).map_err(|_| format!("{path}: shorter than a header"))?;
    if &h[0..8] != b"SSDFNAN1" {
        return Err(format!("{path}: not a drive image (bad magic)"));
    }
    let hdr_crc_ok = le32(&h, 28) == crc32(&h[..28]);
    let (version, ps, spare, ppb, nb) = (le32(&h, 8), le32(&h, 12) as usize, le32(&h, 16) as usize, le32(&h, 20) as usize, le32(&h, 24) as usize);
    if ps == 0 || ps > 1 << 20 || !(32..=4096).contains(&spare) || ppb == 0 || nb == 0 || ppb * nb > 1 << 26 {
        return Err(format!("{path}: implausible geometry in the header"));
    }
    let slot = ps + spare;
    let table_bytes = (nb * 8).div_ceil(4096) * 4096;
    let data_off = 4096 + table_bytes as u64;
    let total_pages = ppb * nb;
    let need = data_off + (total_pages * slot) as u64;
    let mut o: Vec<(&'static str, J)> = vec![
        ("file", s(path)),
        ("size", n(flen)),
        ("expected_size", n(need)),
        (
            "header",
            J::Obj(vec![
                ("crc_ok", J::Bool(hdr_crc_ok)),
                ("version", n(version)),
                ("page_size", n(ps as u64)),
                ("spare_size", n(spare as u64)),
                ("pages_per_block", n(ppb as u64)),
                ("blocks", n(nb as u64)),
                ("pages", n(total_pages as u64)),
            ]),
        ),
    ];
    if flen < need {
        o.push(("error", s("file shorter than its geometry")));
        return Ok(J::Obj(o));
    }
    let same = (ps, spare, ppb, nb) == (cfg::PAGE_SIZE, 32 + nvme_rs::nand::PAGE_MD_MAX, cfg::PAGES_PER_BLOCK, cfg::TOTAL_BLOCKS);
    o.push(("geometry_matches_this_build", J::Bool(same)));

    // block table
    let mut tb = vec![0u8; nb * 8];
    f.seek(SeekFrom::Start(4096)).and_then(|_| f.read_exact(&mut tb)).map_err(|e| e.to_string())?;
    let blk: Vec<(u32, bool, bool)> = tb
        .chunks(8)
        .map(|e| {
            let fresh = e.iter().all(|&x| x == 0);
            let chk = e[0] ^ e[1] ^ e[2] ^ e[3] ^ e[4] ^ 0x5A == e[5];
            if fresh || !chk { (0, false, !fresh && !chk) } else { (le32(e, 0), e[4] & 1 != 0, false) }
        })
        .collect();
    let (mut bad, mut torn_entries, mut pe_max, mut pe_sum) = (0u64, 0u64, 0u32, 0u64);
    for &(pe, b, t) in &blk {
        bad += b as u64;
        torn_entries += t as u64;
        pe_max = pe_max.max(pe);
        pe_sum += pe as u64;
    }

    // pages
    let mut buf = vec![0u8; slot];
    #[derive(Clone, Copy)]
    struct Pg {
        ppn: u32,
        lba: u32,
        seq: u64,
        grp: u32,
        gi: u16,
        gn: u16,
        md: [u8; 64],
        md_len: u8,
    }
    let (mut erased, mut torn, mut ok_pages, mut with_md) = (0u64, 0u64, 0u64, 0u64);
    let mut newest: BTreeMap<u32, Pg> = BTreeMap::new();
    let mut by_lba: BTreeMap<u32, Vec<Pg>> = BTreeMap::new();
    let mut all_ok: Vec<Pg> = Vec::new();
    let mut per_block: Vec<(u32, u32, u32)> = vec![(0, 0, 0); nb]; // programmed, torn, erased
    f.seek(SeekFrom::Start(data_off)).map_err(|e| e.to_string())?;
    for ppn in 0..total_pages {
        f.read_exact(&mut buf).map_err(|e| e.to_string())?;
        let gb = ppn / ppb;
        if buf.iter().all(|&x| x == 0) {
            erased += 1;
            per_block[gb].2 += 1;
            continue;
        }
        let r = &buf[ps..];
        let Some(mdb) = page_rec(&buf[..ps], r) else {
            torn += 1;
            per_block[gb].1 += 1;
            continue;
        };
        ok_pages += 1;
        per_block[gb].0 += 1;
        let mut md = [0u8; 64];
        let md_len = mdb.len().min(64);
        md[..md_len].copy_from_slice(&mdb[..md_len]);
        with_md += u64::from(md_len > 0);
        let p = Pg { ppn: ppn as u32, lba: le32(r, 4), seq: le64(r, 8), grp: le32(r, 16), gi: le16(r, 20), gn: le16(r, 22), md, md_len: md_len as u8 };
        if newest.get(&p.lba).map_or(true, |x| p.seq > x.seq) {
            newest.insert(p.lba, p);
        }
        if op.lba == Some(p.lba) {
            by_lba.entry(p.lba).or_default().push(p);
        }
        if op.pages {
            all_ok.push(p);
        }
    }
    let read_page = |f: &mut File, ppn: u32| -> R<Vec<u8>> {
        let mut b = vec![0u8; ps];
        f.seek(SeekFrom::Start(data_off + ppn as u64 * slot as u64)).and_then(|_| f.read_exact(&mut b)).map_err(|e| e.to_string())?;
        Ok(b)
    };
    let pg_json = |p: &Pg, live: bool| {
        J::Obj(vec![
            ("ppn", n(p.ppn)),
            ("block", n(p.ppn / ppb as u32)),
            ("page_in_block", n(p.ppn % ppb as u32)),
            ("lba", n(p.lba)),
            ("seq", n(p.seq)),
            ("write_group", J::Obj(vec![("id", n(p.grp)), ("index", n(p.gi)), ("count", n(p.gn))])),
            ("newest_for_lba", J::Bool(live)),
            ("metadata_bytes", n(u64::from(p.md_len))),
        ])
    };
    o.push((
        "blocks_summary",
        J::Obj(vec![
            ("bad", n(bad)),
            ("torn_table_entries", n(torn_entries)),
            ("max_erase_count", n(pe_max)),
            ("mean_erase_count_x1000", n(pe_sum * 1000 / nb as u64)),
        ]),
    ));
    o.push((
        "pages_summary",
        J::Obj(vec![("erased", n(erased)), ("programmed", n(ok_pages)), ("torn", n(torn)), ("stale", n(ok_pages - newest.len() as u64)), ("with_metadata", n(with_md))]),
    ));
    let mapped = newest.len() as u64;
    let mut m: Vec<(&'static str, J)> = vec![("lbas_with_a_page", n(mapped))];
    if same {
        let (host, zns) = (cfg::LOGICAL_BLOCKS as u32, (cfg::ZNS_LBA_BASE + cfg::ZNS_PAGES) as u32);
        let c = |a: u32, z: u32| newest.range(a..z).count() as u64;
        m.push(("host", J::Obj(vec![("lbas", n(host)), ("mapped_or_with_a_page", n(c(0, host)))])));
        m.push(("zns", J::Obj(vec![("first_lba", n(host)), ("pages", n(cfg::ZNS_PAGES as u64)), ("with_a_page", n(c(host, zns)))])));
        m.push(("note", s("a page counts as 'with a page' even if the host later trimmed the LBA: trims live in the FTL's journal, not in the page")));
    }
    o.push(("regions", J::Obj(m)));
    if op.blocks {
        let v: Vec<J> = (0..nb)
            .map(|i| {
                let (pe, b, t) = blk[i];
                J::Obj(vec![
                    ("block", n(i as u64)),
                    ("erase_count", n(pe)),
                    ("bad", J::Bool(b)),
                    ("table_entry_torn", J::Bool(t)),
                    ("programmed", n(per_block[i].0)),
                    ("torn", n(per_block[i].1)),
                    ("erased", n(per_block[i].2)),
                ])
            })
            .collect();
        o.push(("blocks", J::Arr(v)));
    }
    if op.pages {
        o.push(("pages", J::Arr(all_ok.iter().map(|p| pg_json(p, newest.get(&p.lba).is_some_and(|x| x.ppn == p.ppn))).collect())));
    }
    if let Some(l) = op.lba {
        let mut v = by_lba.remove(&l).unwrap_or_default();
        v.sort_by_key(|p| std::cmp::Reverse(p.seq));
        let mut e: Vec<J> = Vec::new();
        for (i, p) in v.iter().enumerate() {
            let mut j = match pg_json(p, i == 0) {
                J::Obj(x) => x,
                _ => unreachable!(),
            };
            if p.md_len > 0 || (op.data && i == 0) {
                let d = read_page(&mut f, p.ppn)?;
                if p.md_len > 0 {
                    j.push(("metadata", md_json(&p.md[..usize::from(p.md_len)], Some(&d))));
                }
                if op.data && i == 0 {
                    j.push(("data", hex(&d)));
                }
            }
            e.push(J::Obj(j));
        }
        o.push(("lba", J::Obj(vec![("lba", n(l)), ("pages_newest_first", J::Arr(e))])));
    }
    if let Some(ppn) = op.page {
        if ppn as usize >= total_pages {
            return Err(format!("page {ppn} is out of range (0..{total_pages})"));
        }
        let mut b = vec![0u8; slot];
        f.seek(SeekFrom::Start(data_off + ppn as u64 * slot as u64)).and_then(|_| f.read_exact(&mut b)).map_err(|e| e.to_string())?;
        let r = &b[ps..];
        let md = page_rec(&b[..ps], r);
        let state = if b.iter().all(|&x| x == 0) {
            "erased"
        } else if md.is_some() {
            "programmed"
        } else {
            "torn"
        };
        let mut e: Vec<(&'static str, J)> = vec![("ppn", n(ppn)), ("state", s(state)), ("record", hex(&r[..32]))];
        if let (Some(md), "programmed") = (md, state) {
            e.push(("lba", n(le32(r, 4))));
            e.push(("seq", n(le64(r, 8))));
            if !md.is_empty() {
                e.push(("metadata", md_json(md, Some(&b[..ps]))));
            }
        }
        if op.data {
            e.push(("data", hex(&b[..ps])));
        }
        o.push(("page", J::Obj(e)));
    }
    Ok(J::Obj(o))
}

// ---- pmr.img ---------------------------------------------------------------------------------------------------------

/// The Persistent Memory Region is a raw image of exactly this many bytes (`PMR_SIZE` in the library).
const PMR_BYTES: usize = 128 * 1024;
/// Nonzero stretches closer together than this are shown as one run.
const PMR_GAP: usize = 16;
/// At most this many runs are listed (the count of all of them is given).
const PMR_MAX_RUNS: usize = 64;

fn dump_pmr(path: &str, data: bool) -> R<J> {
    let b = read_all(path)?;
    let size_ok = b.len() == PMR_BYTES;
    // runs of nonzero bytes: [start, end)
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut nonzero = 0usize;
    for (i, &x) in b.iter().enumerate() {
        if x == 0 {
            continue;
        }
        nonzero += 1;
        match runs.last_mut() {
            Some(r) if i - r.1 < PMR_GAP => r.1 = i + 1,
            _ => runs.push((i, i + 1)),
        }
    }
    let listed: Vec<J> = runs
        .iter()
        .take(PMR_MAX_RUNS)
        .map(|&(a, e)| {
            let mut o = vec![("offset", n(a as u64)), ("length", n((e - a) as u64))];
            if data {
                o.push(("data", hex(&b[a..e])));
            }
            J::Obj(o)
        })
        .collect();
    Ok(J::Obj(vec![
        ("bytes", n(b.len() as u64)),
        ("size_ok", J::Bool(size_ok)),
        ("expected_bytes", n(PMR_BYTES as u64)),
        ("nonzero_bytes", n(nonzero as u64)),
        ("all_zero", J::Bool(nonzero == 0)),
        ("runs", n(runs.len() as u64)),
        ("runs_listed", J::Arr(listed)),
        ("runs_truncated", J::Bool(runs.len() > PMR_MAX_RUNS)),
    ]))
}

// ---- command line ----------------------------------------------------------------------------------------------------

fn usage() -> ! {
    eprintln!(
        "usage: ssd-dump otp FILE [--secrets]\n       ssd-dump nor FILE [--no-values] [--extract-fw SLOT OUT]\n       ssd-dump flash FILE [--blocks] [--pages] [--lba N] [--page PPN] [--data]\n       ssd-dump pmr   FILE [--data]\n       ssd-dump dir DIR   (otp.bin, nor.img, flash.img, pmr.img)\n\nprints JSON; read-only"
    );
    std::process::exit(2)
}

fn num(a: Option<String>) -> u32 {
    let a = a.unwrap_or_else(|| usage());
    let r = match a.strip_prefix("0x") {
        Some(h) => u32::from_str_radix(h, 16),
        None => a.parse(),
    };
    r.unwrap_or_else(|_| usage())
}

fn main() {
    let mut a = std::env::args().skip(1);
    let (cmd, path) = match (a.next(), a.next()) {
        (Some(c), Some(p)) => (c, p),
        _ => usage(),
    };
    let rest: Vec<String> = a.collect();
    let mut it = rest.iter().cloned();
    let (mut secrets, mut values) = (false, true);
    let mut fw_extract: Option<(usize, String)> = None;
    let mut op = Opts { blocks: false, pages: false, data: false, lba: None, page: None };
    while let Some(x) = it.next() {
        match x.as_str() {
            "--secrets" => secrets = true,
            "--no-values" => values = false,
            "--extract-fw" => {
                let slot = num(it.next()) as usize;
                let out = it.next().unwrap_or_else(|| usage());
                fw_extract = Some((slot, out));
            }
            "--blocks" => op.blocks = true,
            "--pages" => op.pages = true,
            "--data" => op.data = true,
            "--lba" => op.lba = Some(num(it.next())),
            "--page" => op.page = Some(num(it.next())),
            _ => usage(),
        }
    }
    let r = match cmd.as_str() {
        "otp" => dump_otp(&path, secrets),
        "nor" => dump_nor(&path, values, fw_extract.as_ref().map(|(i, o)| (*i, o.as_str()))),
        "flash" => dump_flash(&path, &op),
        "pmr" => dump_pmr(&path, op.data),
        "dir" => {
            let p = |f: &str| format!("{}/{f}", path.trim_end_matches('/'));
            let part = |r: R<J>| r.unwrap_or_else(|e| J::Obj(vec![("error", s(e))]));
            Ok(J::Obj(vec![
                ("otp", part(dump_otp(&p("otp.bin"), secrets))),
                ("nor", part(dump_nor(&p("nor.img"), values, None))),
                ("flash", part(dump_flash(&p("flash.img"), &op))),
                // a drive that never had the region enabled has no pmr.img: say so, it is not an error
                ("pmr", if std::path::Path::new(&p("pmr.img")).exists() { part(dump_pmr(&p("pmr.img"), op.data)) } else { J::Obj(vec![("absent", J::Bool(true))]) }),
            ]))
        }
        _ => usage(),
    };
    match r {
        Ok(j) => {
            let mut o = String::new();
            j.put(&mut o, 0);
            println!("{o}");
        }
        Err(e) => {
            let mut o = String::new();
            J::Obj(vec![("error", s(e))]).put(&mut o, 0);
            println!("{o}");
            std::process::exit(1);
        }
    }
}
