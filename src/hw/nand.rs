//! Behavioural NAND flash array model (dies, blocks, pages, errors, ECC).
//!
//! Functional behaviour only: data is really stored, operations complete at once (there is no timing model).
//!
//! NAND rules enforced: pages of a block are programmed in order, a page is
//! not re-programmed without erasing the block, erase works on whole blocks.
//!
//! Physical addressing: `ppn = gb * PAGES_PER_BLOCK + page`,
//! `gb = die * BLOCKS_PER_DIE + block` ("global block").
//!
//! ## Power cuts
//! A cut is armed by operation count ([`Nand::arm_cut`]): the next `n` programs / erases complete, the one after is cut short (a torn page or
//! block), and the ones after that never reach the cells: they still happen (the FTL above keeps running until the power-loss path stops it), but
//! [`Nand::power_cut`] undoes them.  Without an armed cut, a power cut finds nothing in flight.
//!
//! ## Errors
//! mean raw bit errors = `(BASE + SLOPE * pe_cycles) / 1000`; actual errors =
//! `floor(mean) + Bernoulli(frac(mean)) + injected`.  ECC corrects up to
//! `ECC_T` bits; otherwise the controller re-reads with shifted reference
//! voltages (modelled as halving the error count) up to `READ_RETRY_MAX`
//! times before declaring the page uncorrectable.

use alloc::vec;
use alloc::vec::Vec;

use crate::config::*;

#[must_use]
pub fn ppn_to_gb(ppn: u32) -> usize {
    ppn as usize / PAGES_PER_BLOCK
}
#[must_use]
pub fn ppn_to_page(ppn: u32) -> usize {
    ppn as usize % PAGES_PER_BLOCK
}
#[must_use]
pub fn gb_to_die(gb: usize) -> usize {
    gb / BLOCKS_PER_DIE
}
/// The plane of a block: its number within the die, modulo [`PLANES`].
#[allow(clippy::modulo_one)] // PLANES is 1 unless `planes-2` / `planes-4`
#[must_use]
pub fn gb_to_plane(gb: usize) -> usize {
    (gb % BLOCKS_PER_DIE) % PLANES
}
#[must_use]
pub fn die_to_ch(die: usize) -> usize {
    die / DIES_PER_CHANNEL
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NandStatus {
    Ok,
    /// ECC + read-retry could not recover the page.
    Uncorrectable,
    ProgramFail,
    /// Block exceeded its endurance and is now bad.
    EraseFail,
    BadBlock,
}

/// Out-of-band (spare) area stored with every page.
#[derive(Clone, Copy, Default, Debug)]
pub struct Oob {
    /// Logical address this page held.
    pub lba: u32,
    /// Global write sequence number (used to rebuild the mapping).
    pub seq: u64,
    pub programmed: bool,
    /// The program (or a later erase) was cut short by a power loss: the page's data and record are not trustworthy.  On real flash this is
    /// what a failed CRC over the spare area or an uncorrectable ECC result on a freshly mounted page means; the model sets it itself.
    pub torn: bool,
    /// Write group this page belongs to (0 = none): the pages of one atomic multi-block write carry the same id, their index and the count, so mount
    /// can drop a group a power loss left incomplete.
    pub grp: u32,
    pub grp_idx: u16,
    pub grp_n: u16,
    /// Bytes of metadata stored with the page (0: none).
    pub md_len: u8,
}

/// Most metadata bytes a page can carry (the largest LBA format's metadata).
pub const PAGE_MD_MAX: usize = 64;

/// What a power loss did to the operations that were in flight (see [`Nand::power_cut`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PowerCutReport {
    /// Page programs interrupted while the cells were being written: the page is torn.
    pub torn_programs: u32,
    /// Page programs queued behind the die's current operation that never started: the page is still erased.
    pub reverted_programs: u32,
    /// Block erases interrupted: every page of the block is torn until the block is erased again.
    pub torn_erases: u32,
    /// Block erases that never started: the block keeps its contents.
    pub reverted_erases: u32,
}

/// What an armed power cut does to the next program or erase (see [`CutArm`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CutAct {
    /// No cut, or not yet: the operation completes.
    Run,
    /// The cut falls in this operation: it is cut short.
    Tear,
    /// The power is already gone: the operation never reaches the cells (it is undone at the power cut).
    Undo,
}

/// A power cut armed by operation count, for a simulated array: `arm(n)` lets `n` more programs / erases complete, tears the one after, and marks
/// every later one to be undone.  `take` ends it (at the power cut) and returns what it did.
#[derive(Clone, Copy, Default, Debug)]
pub struct CutArm {
    left: Option<u32>,
    gone: bool,
    pub report: PowerCutReport,
}

impl CutArm {
    pub fn arm(&mut self, n: u32) {
        *self = CutArm { left: Some(n), ..CutArm::default() };
    }
    /// The power is gone (the armed operation has been torn).
    #[must_use]
    pub fn gone(&self) -> bool {
        self.gone
    }
    /// The power went while another part of the array was working: every later operation here is undone.
    pub fn set_gone(&mut self) {
        *self = CutArm { gone: true, ..CutArm::default() };
    }
    /// A program or erase is starting: what happens to it.
    pub fn op(&mut self) -> CutAct {
        if self.gone {
            return CutAct::Undo;
        }
        match self.left {
            Some(0) => {
                self.left = None;
                self.gone = true;
                CutAct::Tear
            }
            Some(k) => {
                self.left = Some(k - 1);
                CutAct::Run
            }
            None => CutAct::Run,
        }
    }
    /// The power cut: disarm, and what the cut did.
    pub fn take(&mut self) -> PowerCutReport {
        let r = self.report;
        *self = CutArm::default();
        r
    }
}

/// An operation after the power was gone, to be undone at the power cut.
enum Undo {
    /// A page program: the page goes back to erased.
    Program(u32),
    /// A block erase: the block's contents before it.
    Erase { gb: usize, meta: BlockMeta, data: Vec<u8>, oob: Vec<Oob>, md: Vec<u8> },
}

#[derive(Clone, Default, Debug)]
pub struct NandStats {
    pub page_senses: u64,
    pub page_progs: u64,
    pub block_erases: u64,
    pub ecc_corrected_pages: u64,
    pub ecc_corrected_bits: u64,
    pub read_retries: u64,
    pub uncorrectable: u64,
    pub program_fails: u64,
    pub erase_fails: u64,
    pub bad_blocks: u32,
}

#[derive(Clone, Copy, Default)]
struct BlockMeta {
    /// The marker byte in the spare area: `None` = erased (0xFF), a factory bad block carries 0x00, a block retired later 0xF0.
    marker: Option<u8>,
    pe: u32,          // program/erase cycles
    bad: bool,
    next_page: u16,   // next programmable page (sequential-program rule)
    fail_next: bool,  // injected program failure
}

/// Result of a page read.
#[derive(Clone, Copy, Debug)]
pub struct ReadResult {
    pub status: NandStatus,
    /// Bit errors the ECC corrected (0 if uncorrectable).
    pub corrected_bits: u32,
}

pub struct Nand {
    data: Vec<u8>, // TOTAL_PAGES * PAGE_SIZE, stored inverted: an erased page (all ones) is all zeros, so the zeroed allocation is committed lazily
    oob: Vec<Oob>,
    injected: Vec<u16>,
    blkm: Vec<BlockMeta>,
    /// Error injection's random stream (reproducible from the seed).
    rng: crate::crypto::rng::SimRng,
    endurance: u32,
    /// The armed power cut, and the operations to undo when it happens.
    cut: CutArm,
    undo: Vec<Undo>,
    /// Group tag for the next program (see `Oob::grp`).
    pending_grp: Option<(u32, u16, u16)>,
    /// Metadata of every page, `md_stride` bytes each (the largest metadata size of the LBA formats in use: none without metadata formats).
    md: Vec<u8>,
    md_stride: usize,
    /// Metadata for the next program (`NandDriver::md_next_program`).
    pending_md: Option<([u8; PAGE_MD_MAX], u8)>,
    pub stats: NandStats,
}

impl core::fmt::Debug for Nand {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Nand").finish_non_exhaustive()
    }
}

impl Nand {
    /// Fresh, fully erased media with `factory_bad_blocks` random bad blocks.
    #[must_use]
    pub fn new(seed: u32, factory_bad_blocks: usize) -> Self {
        let mut n = Nand {
            data: vec![0; TOTAL_PAGES * PAGE_SIZE], // erased state = all ones (stored inverted)
            oob: vec![Oob::default(); TOTAL_PAGES],
            injected: vec![0; TOTAL_PAGES],
            blkm: vec![BlockMeta::default(); TOTAL_BLOCKS],
            rng: crate::crypto::rng::SimRng::new(u64::from(seed)),
            endurance: PE_ENDURANCE,
            cut: CutArm::default(),
            undo: Vec::new(),
            pending_grp: None,
            md: Vec::new(),
            md_stride: 0,
            pending_md: None,
            stats: NandStats::default(),
        };
        for _ in 0..factory_bad_blocks {
            loop {
                let gb = n.rnd() as usize % TOTAL_BLOCKS;
                if !n.blkm[gb].bad {
                    n.blkm[gb].bad = true;
                    n.blkm[gb].marker = Some(0x00);
                    n.stats.bad_blocks += 1;
                    break;
                }
            }
        }
        n
    }

    fn rnd(&mut self) -> u32 {
        self.rng.next_u32()
    }

    fn raw_bit_errors(&mut self, gb: usize, p: usize) -> u32 {
        let mean = RBER_BASE_MILLI + RBER_SLOPE_MILLI * self.blkm[gb].pe;
        let frac = u32::from((self.rnd() % 1000) < (mean % 1000));
        mean / 1000 + frac + u32::from(self.injected[p])
    }

    /// Page read through the ECC engine (with read-retry).
    /// `buf` must be at least `PAGE_SIZE` long.  On an uncorrectable error the
    /// buffer is zeroed: garbage is never handed to the caller.
    pub fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadResult {
        let p = ppn as usize;
        let gb = ppn_to_gb(ppn);
        if self.oob[p].torn {
            // a page cut short by a power loss never decodes
            buf[..PAGE_SIZE].fill(0);
            self.stats.page_senses += 1;
            self.stats.uncorrectable += 1;
            return ReadResult { status: NandStatus::Uncorrectable, corrected_bits: 0 };
        }
        let raw = if self.oob[p].programmed { self.raw_bit_errors(gb, p) } else { 0 };
        let mut bits = raw;
        let mut ok = false;
        for k in 0..=READ_RETRY_MAX {
            self.stats.page_senses += 1;
            bits = raw >> k; // each retry halves the raw errors
            if bits <= ECC_T {
                ok = true;
                self.stats.read_retries += u64::from(k);
                break;
            }
        }
        if !ok {
            self.stats.read_retries += u64::from(READ_RETRY_MAX);
        }
        if ok {
            read_inverted(&self.data[p * PAGE_SIZE..(p + 1) * PAGE_SIZE], buf);
            if bits > 0 {
                self.stats.ecc_corrected_pages += 1;
                self.stats.ecc_corrected_bits += u64::from(bits);
            }
            ReadResult { status: NandStatus::Ok, corrected_bits: bits }
        } else {
            buf[..PAGE_SIZE].fill(0);
            self.stats.uncorrectable += 1;
            ReadResult { status: NandStatus::Uncorrectable, corrected_bits: 0 }
        }
    }

    /// Page program.
    pub fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64) -> NandStatus {
        let p = ppn as usize;
        let gb = ppn_to_gb(ppn);
        let pending_md = self.pending_md.take(); // for this program only, whatever becomes of it
        if self.blkm[gb].bad {
            return NandStatus::BadBlock;
        }
        assert_eq!(ppn_to_page(ppn), self.blkm[gb].next_page as usize, "NAND: pages must be programmed in order");
        assert!(!self.oob[p].programmed, "NAND: page already programmed");
        let act = self.cut.op();
        self.blkm[gb].next_page += 1; // the page is consumed even on failure
        self.stats.page_progs += 1;
        if self.blkm[gb].fail_next {
            self.blkm[gb].fail_next = false;
            self.stats.program_fails += 1;
            return NandStatus::ProgramFail;
        }
        for (d, s) in self.data[p * PAGE_SIZE..(p + 1) * PAGE_SIZE].iter_mut().zip(&data[..PAGE_SIZE]) {
            *d = !*s;
        }
        let (grp, grp_idx, grp_n) = self.pending_grp.take().unwrap_or((0, 0, 0));
        let md_len = match pending_md {
            Some((b, n)) if self.md_stride > 0 => {
                let n = usize::from(n).min(self.md_stride);
                self.md[p * self.md_stride..p * self.md_stride + n].copy_from_slice(&b[..n]);
                n as u8
            }
            _ => 0,
        };
        self.oob[p] = Oob { lba, seq, programmed: true, torn: false, grp, grp_idx, grp_n, md_len };
        match act {
            CutAct::Run => {}
            CutAct::Tear => {
                self.tear(p);
                self.cut.report.torn_programs += 1;
            }
            CutAct::Undo => self.undo.push(Undo::Program(ppn)),
        }
        NandStatus::Ok
    }

    /// Block erase.  Fails (and the block becomes bad) once the block exceeds its endurance.
    pub fn erase(&mut self, gb: usize) -> NandStatus {
        if self.blkm[gb].bad {
            return NandStatus::BadBlock;
        }
        let first = gb * PAGES_PER_BLOCK;
        let act = self.cut.op();
        if act == CutAct::Undo {
            self.undo.push(Undo::Erase {
                gb,
                meta: self.blkm[gb],
                data: self.data[first * PAGE_SIZE..(first + PAGES_PER_BLOCK) * PAGE_SIZE].to_vec(),
                oob: self.oob[first..first + PAGES_PER_BLOCK].to_vec(),
                md: self.md[first * self.md_stride..(first + PAGES_PER_BLOCK) * self.md_stride].to_vec(),
            });
        }
        self.blkm[gb].pe += 1;
        self.stats.block_erases += 1;
        if self.blkm[gb].pe > self.endurance {
            self.blkm[gb].bad = true;
            self.stats.bad_blocks += 1;
            self.stats.erase_fails += 1;
            return NandStatus::EraseFail;
        }
        self.data[first * PAGE_SIZE..(first + PAGES_PER_BLOCK) * PAGE_SIZE].fill(0);
        for o in &mut self.oob[first..first + PAGES_PER_BLOCK] {
            *o = Oob::default();
        }
        for e in &mut self.injected[first..first + PAGES_PER_BLOCK] {
            *e = 0;
        }
        self.blkm[gb].next_page = 0;
        self.blkm[gb].fail_next = false;
        if act == CutAct::Tear {
            for p in 0..PAGES_PER_BLOCK {
                self.tear(first + p);
            }
            self.blkm[gb].next_page = PAGES_PER_BLOCK as u16; // nothing to program until it is erased again
            self.cut.report.torn_erases += 1;
        }
        NandStatus::Ok
    }

    // ---- power loss --------------------------------------------------------

    /// Arm a power cut: the next `n` programs / erases complete, the one after is cut short, the later ones are undone by [`Nand::power_cut`].
    pub fn arm_cut(&mut self, n: u32) {
        self.cut.arm(n);
        self.undo.clear();
    }

    /// Has the armed cut happened (the power is gone)?
    #[must_use]
    pub fn cut_gone(&self) -> bool {
        self.cut.gone()
    }

    /// Power is lost: the operation the armed cut fell in is torn (it already is), the ones after it are undone; what came before is intact.
    /// (Paired-page corruption of multi-level cells is not modelled.)  Disarms the cut.
    pub fn power_cut(&mut self) -> PowerCutReport {
        let mut undo = core::mem::take(&mut self.undo);
        while let Some(u) = undo.pop() {
            match u {
                Undo::Program(ppn) => {
                    let p = ppn as usize;
                    let gb = ppn_to_gb(ppn);
                    self.oob[p] = Oob::default();
                    self.data[p * PAGE_SIZE..(p + 1) * PAGE_SIZE].fill(0);
                    self.blkm[gb].next_page = self.blkm[gb].next_page.min(ppn_to_page(ppn) as u16);
                    self.stats.page_progs = self.stats.page_progs.saturating_sub(1);
                    self.cut.report.reverted_programs += 1;
                }
                Undo::Erase { gb, meta, data, oob, md } => {
                    let first = gb * PAGES_PER_BLOCK;
                    if self.blkm[gb].bad && !meta.bad {
                        // the erase that never happened is the one that wore the block out
                        self.stats.bad_blocks -= 1;
                        self.stats.erase_fails = self.stats.erase_fails.saturating_sub(1);
                    }
                    self.data[first * PAGE_SIZE..(first + PAGES_PER_BLOCK) * PAGE_SIZE].copy_from_slice(&data);
                    self.oob[first..first + PAGES_PER_BLOCK].copy_from_slice(&oob);
                    if md.len() == PAGES_PER_BLOCK * self.md_stride {
                        self.md[first * self.md_stride..(first + PAGES_PER_BLOCK) * self.md_stride].copy_from_slice(&md);
                    }
                    self.blkm[gb] = meta;
                    self.stats.block_erases = self.stats.block_erases.saturating_sub(1);
                    self.cut.report.reverted_erases += 1;
                }
            }
        }
        self.cut.take()
    }

    /// Keep `ms` bytes of metadata per page (see `NandDriver::set_md_size`): the store is rebuilt at the new stride, each page keeping its first
    /// `min(old, ms)` bytes.  `ms` = 0 frees it.
    pub fn set_md_size(&mut self, ms: usize) {
        let ms = ms.min(PAGE_MD_MAX);
        if ms == self.md_stride {
            return;
        }
        let mut md = vec![0u8; TOTAL_PAGES * ms];
        let keep = ms.min(self.md_stride);
        if keep > 0 {
            for p in 0..TOTAL_PAGES {
                md[p * ms..p * ms + keep].copy_from_slice(&self.md[p * self.md_stride..p * self.md_stride + keep]);
            }
        }
        for o in &mut self.oob {
            o.md_len = o.md_len.min(ms as u8);
        }
        self.md = md;
        self.md_stride = ms;
    }

    /// Bytes the per-page metadata store takes.
    #[must_use]
    pub fn md_bytes(&self) -> usize {
        self.md.len()
    }

    /// The metadata of page `ppn` into `out`; its length (0 for an erased, torn or metadata-less page).
    pub fn page_md(&self, ppn: u32, out: &mut [u8]) -> usize {
        let p = ppn as usize;
        let o = &self.oob[p];
        if !o.programmed || o.torn {
            return 0;
        }
        let n = usize::from(o.md_len).min(out.len());
        out[..n].copy_from_slice(&self.md[p * self.md_stride..p * self.md_stride + n]);
        n
    }

    /// Make page `p` a torn page: garbage data, a record nobody can trust.
    fn tear(&mut self, p: usize) {
        for i in 0..PAGE_SIZE {
            let r = self.rnd() as u8;
            self.data[p * PAGE_SIZE + i] = r;
        }
        let o = self.oob[p];
        self.oob[p] = Oob { torn: true, programmed: true, ..o };
        self.injected[p] = 0;
    }

    // ---- helpers ---------------------------------------------------

    /// Raw copy of a page, no errors.
    pub fn peek(&self, ppn: u32, buf: &mut [u8]) {
        let p = ppn as usize;
        read_inverted(&self.data[p * PAGE_SIZE..(p + 1) * PAGE_SIZE], buf);
    }
    #[must_use]
    pub fn oob(&self, ppn: u32) -> &Oob {
        &self.oob[ppn as usize]
    }
    #[must_use]
    pub fn is_bad(&self, gb: usize) -> bool {
        self.blkm[gb].bad
    }
    /// The marker byte of the block's spare area (`0xFF` when nothing was written there).
    #[must_use]
    pub fn block_marker(&self, gb: usize) -> u8 {
        self.blkm[gb].marker.unwrap_or(0xFF)
    }
    /// What a controller does when it retires a block: write the marker (the block is then bad for every later mount).
    pub fn mark_block_bad(&mut self, gb: usize) {
        self.blkm[gb].marker = Some(0xF0);
        if !self.blkm[gb].bad {
            self.blkm[gb].bad = true;
            self.stats.bad_blocks += 1;
        }
    }
    #[must_use]
    pub fn pe_cycles(&self, gb: usize) -> u32 {
        self.blkm[gb].pe
    }
    /// Number of pages written (or consumed) so far in the block.
    #[must_use]
    pub fn next_page(&self, gb: usize) -> usize {
        self.blkm[gb].next_page as usize
    }

    // ---- fault injection (tests / reliability studies) -----------------------

    /// Add `bits` raw bit errors to a page until its block is erased.
    pub fn inject_read_errors(&mut self, ppn: u32, bits: u16) {
        self.injected[ppn as usize] = bits;
    }
    /// Make the next program in this block fail.
    pub fn inject_program_fail(&mut self, gb: usize) {
        self.blkm[gb].fail_next = true;
    }
    pub fn set_endurance(&mut self, pe_cycles: u32) {
        self.endurance = pe_cycles;
    }
    pub fn stats_reset(&mut self) {
        let bb = self.stats.bad_blocks;
        self.stats = NandStats::default();
        self.stats.bad_blocks = bb;
    }
}

/// Copy a stored (inverted) page to `buf`, undoing the inversion.
fn read_inverted(stored: &[u8], buf: &mut [u8]) {
    for (b, s) in buf[..PAGE_SIZE].iter_mut().zip(stored) {
        *b = !*s;
    }
}

/// The simulated array as a [`NandDriver`].
impl crate::nand_driver::NandDriver for Nand {
    fn kind(&self) -> &'static str {
        "simulated NAND (RAM model)"
    }
    async fn read(&mut self, ppn: u32, buf: &mut [u8]) -> ReadResult {
        Nand::read(self, ppn, buf)
    }
    async fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64) -> NandStatus {
        Nand::program(self, ppn, data, lba, seq)
    }
    async fn erase(&mut self, gb: usize) -> NandStatus {
        Nand::erase(self, gb)
    }
    fn tag_next_program(&mut self, id: u32, idx: u16, n: u16) {
        self.pending_grp = Some((id, idx, n));
    }
    fn md_capacity(&self) -> usize {
        PAGE_MD_MAX
    }
    fn set_md_size(&mut self, ms: usize) {
        Nand::set_md_size(self, ms);
    }
    fn md_size(&self) -> usize {
        self.md_stride
    }
    fn md_next_program(&mut self, md: &[u8]) {
        let n = md.len().min(PAGE_MD_MAX);
        let mut b = [0u8; PAGE_MD_MAX];
        b[..n].copy_from_slice(&md[..n]);
        self.pending_md = Some((b, n as u8));
    }
    fn page_md(&mut self, ppn: u32, out: &mut [u8]) -> usize {
        Nand::page_md(self, ppn, out)
    }
    async fn peek(&mut self, ppn: u32, buf: &mut [u8]) {
        Nand::peek(self, ppn, buf);
    }
    fn oob(&self, ppn: u32) -> &Oob {
        Nand::oob(self, ppn)
    }
    fn is_bad(&self, gb: usize) -> bool {
        Nand::is_bad(self, gb)
    }
    fn block_marker(&self, gb: usize) -> u8 {
        Nand::block_marker(self, gb)
    }
    async fn mark_block_bad(&mut self, gb: usize) {
        Nand::mark_block_bad(self, gb);
    }
    fn pe_cycles(&self, gb: usize) -> u32 {
        Nand::pe_cycles(self, gb)
    }
    fn next_page(&self, gb: usize) -> usize {
        Nand::next_page(self, gb)
    }
    fn stats(&self) -> &NandStats {
        &self.stats
    }
    fn stats_reset(&mut self) {
        Nand::stats_reset(self);
    }
    fn arm_cut(&mut self, n: u32) {
        Nand::arm_cut(self, n);
    }
    fn power_cut(&mut self) -> PowerCutReport {
        Nand::power_cut(self)
    }
    fn cut_gone(&self) -> bool {
        Nand::cut_gone(self)
    }
    fn inject_read_errors(&mut self, ppn: u32, bits: u16) {
        Nand::inject_read_errors(self, ppn, bits);
    }
    fn inject_program_fail(&mut self, gb: usize) {
        Nand::inject_program_fail(self, gb);
    }
    fn set_endurance(&mut self, pe_cycles: u32) {
        Nand::set_endurance(self, pe_cycles);
    }
}
