//! Behavioural NAND flash array model (dies, blocks, pages, errors, ECC).
//!
//! Functional behaviour (data is really stored) plus a timing model.  Every
//! operation takes the virtual time `t` at which the controller issues it and
//! returns the time at which it completes, accounting for:
//!  * die busy time    (tR / tPROG / tBERS; one operation per die at a time)
//!  * channel bus time (page transfer; dies on one channel share the bus)
//!
//! NAND rules enforced: pages of a block are programmed in order, a page is
//! not re-programmed without erasing the block, erase works on whole blocks.
//!
//! Physical addressing: `ppn = gb * PAGES_PER_BLOCK + page`,
//! `gb = die * BLOCKS_PER_DIE + block` ("global block").
//!
//! ## Timing
//! * READ   : `tc = max(t, plane_free)`; per attempt: sense (tR) -> bus -> ECC decode
//! * PROGRAM: bus transfer in (die + bus free) -> tPROG
//! * ERASE  : die busy for tBERS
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

pub fn ppn_to_gb(ppn: u32) -> usize {
    ppn as usize / PAGES_PER_BLOCK
}
pub fn ppn_to_page(ppn: u32) -> usize {
    ppn as usize % PAGES_PER_BLOCK
}
pub fn gb_to_die(gb: usize) -> usize {
    gb / BLOCKS_PER_DIE
}
/// The plane of a block: its number within the die, modulo [`PLANES`].
pub fn gb_to_plane(gb: usize) -> usize {
    (gb % BLOCKS_PER_DIE) % PLANES
}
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
}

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

/// An operation the array has accepted but that is not finished at the current time.
#[derive(Clone, Copy)]
struct Flight {
    gb: u32,
    /// Page within the block for a program; `PAGES_PER_BLOCK` for an erase.
    page: u16,
    /// When the cells start to change (end of the bus transfer for a program, start of tBERS for an erase), and when the operation ends.
    start: u64,
    done: u64,
    /// For an erase: the slot of `Nand::images` holding the block's contents before the erase (`NO_IMAGE` if none was free).
    image: u16,
}

const NO_IMAGE: u16 = u16::MAX;

/// A block's contents before an erase that has not finished (kept so an erase that never started can be undone).
struct EraseImage {
    in_use: bool,
    pe: u32,
    next_page: u16,
    data: Vec<u8>,
    oob: Vec<Oob>,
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

/// Result of a (timed) page read.
#[derive(Clone, Copy, Debug)]
pub struct ReadResult {
    pub done: u64,
    pub status: NandStatus,
    /// Bit errors the ECC corrected (0 if uncorrectable).
    pub corrected_bits: u32,
}

/// Capacity of a channel's schedule (transfers booked ahead).
const CHAN_IV: usize = 192;

/// One channel's bus schedule: the transfers booked so far, as sorted, non-overlapping intervals.  An operation takes the first gap that fits at or
/// after the time it is ready, so a transfer booked for a die that is still busy does not keep an idle die from using the bus in front of it
/// (a single "busy until" time could not tell the two apart).  Fixed size: when full, the oldest interval is dropped.
#[derive(Clone, Copy)]
pub(crate) struct Chan {
    iv: [(u64, u64); CHAN_IV],
    n: usize,
}

impl Chan {
    pub(crate) const fn new() -> Self {
        Chan { iv: [(0, 0); CHAN_IV], n: 0 }
    }

    /// Book `dur` ns on the bus no earlier than `ready`; returns the start.
    pub(crate) fn reserve(&mut self, ready: u64, dur: u64) -> u64 {
        // forget what ended long before this operation could start
        let keep_from = ready.saturating_sub(2_000_000);
        let mut drop = 0;
        while drop < self.n && self.iv[drop].1 < keep_from {
            drop += 1;
        }
        if self.n == CHAN_IV && drop == 0 {
            drop = 1;
        }
        if drop > 0 {
            self.iv.copy_within(drop..self.n, 0);
            self.n -= drop;
        }
        let mut start = ready;
        let mut at = self.n;
        for i in 0..self.n {
            let (s, e) = self.iv[i];
            if e <= start {
                continue;
            }
            if start + dur <= s {
                at = i;
                break;
            }
            start = start.max(e);
        }
        self.iv.copy_within(at..self.n, at + 1);
        self.iv[at] = (start, start + dur);
        self.n += 1;
        start
    }
}

pub struct Nand {
    data: Vec<u8>, // TOTAL_PAGES * PAGE_SIZE, stored inverted: an erased page (all ones) is all zeros, so the zeroed allocation is committed lazily
    oob: Vec<Oob>,
    injected: Vec<u16>,
    blkm: Vec<BlockMeta>,
    /// When each plane of each die is free (its page register and array are busy until then).  The planes of one die are independent.
    plane_free: [[u64; PLANES]; NUM_DIES],
    chan: [Chan; NUM_CHANNELS],
    rng: u64,
    endurance: u32,
    /// Operations not finished yet (oldest first), for [`Nand::power_cut`].
    flights: Vec<Flight>,
    /// Group tag for the next program (see `Oob::grp`).
    pending_grp: Option<(u32, u16, u16)>,
    images: Vec<EraseImage>,
    pub stats: NandStats,
}

impl Nand {
    /// Fresh, fully erased media with `factory_bad_blocks` random bad blocks.
    pub fn new(seed: u32, factory_bad_blocks: usize) -> Self {
        let mut n = Nand {
            data: vec![0; TOTAL_PAGES * PAGE_SIZE], // erased state = all ones (stored inverted)
            oob: vec![Oob::default(); TOTAL_PAGES],
            injected: vec![0; TOTAL_PAGES],
            blkm: vec![BlockMeta::default(); TOTAL_BLOCKS],
            plane_free: [[0; PLANES]; NUM_DIES],
            chan: [Chan::new(); NUM_CHANNELS],
            rng: if seed != 0 { seed as u64 } else { 1 },
            endurance: PE_ENDURANCE,
            flights: Vec::with_capacity(64 * NUM_DIES + 1),
            pending_grp: None,
            images: (0..2 * NUM_DIES)
                .map(|_| EraseImage { in_use: false, pe: 0, next_page: 0, data: vec![0; PAGES_PER_BLOCK * PAGE_SIZE], oob: vec![Oob::default(); PAGES_PER_BLOCK] })
                .collect(),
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

    /// xorshift64*: deterministic PRNG.
    fn rnd(&mut self) -> u32 {
        let mut x = self.rng;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng = x;
        (x.wrapping_mul(2685821657736338717) >> 32) as u32
    }

    /// Power cycle: media persists, bus/die timelines restart.
    pub fn reset_timing(&mut self) {
        self.plane_free = [[0; PLANES]; NUM_DIES];
        self.chan = [Chan::new(); NUM_CHANNELS];
    }

    fn raw_bit_errors(&mut self, gb: usize, p: usize) -> u32 {
        let mean = RBER_BASE_MILLI + RBER_SLOPE_MILLI * self.blkm[gb].pe;
        let frac = if (self.rnd() % 1000) < (mean % 1000) { 1 } else { 0 };
        mean / 1000 + frac + self.injected[p] as u32
    }

    /// Timed page read through the ECC engine (with read-retry).
    /// `buf` must be at least `PAGE_SIZE` long.  On an uncorrectable error the
    /// buffer is zeroed: garbage is never handed to the caller.
    pub fn read(&mut self, ppn: u32, buf: &mut [u8], t: u64) -> ReadResult {
        let p = ppn as usize;
        let gb = ppn_to_gb(ppn);
        let die = gb_to_die(gb);
        let pl = gb_to_plane(gb);
        let ch = die_to_ch(die);

        if self.oob[p].torn {
            // a page cut short by a power loss never decodes
            let tc = t.max(self.plane_free[die][pl]) + T_READ_NS + xfer_ns(PAGE_SIZE, CHANNEL_MBPS) + ECC_DECODE_NS;
            self.plane_free[die][pl] = tc;
            buf[..PAGE_SIZE].fill(0);
            self.stats.page_senses += 1;
            self.stats.uncorrectable += 1;
            return ReadResult { done: tc, status: NandStatus::Uncorrectable, corrected_bits: 0 };
        }
        let mut tc = t.max(self.plane_free[die][pl]);
        let mut xfer_end = tc;
        let raw = if self.oob[p].programmed { self.raw_bit_errors(gb, p) } else { 0 };
        let mut bits = raw;
        let mut ok = false;

        for k in 0..=READ_RETRY_MAX {
            let sensed = tc + T_READ_NS;
            let xfer_start = self.chan[ch].reserve(sensed, xfer_ns(PAGE_SIZE, CHANNEL_MBPS));
            xfer_end = xfer_start + xfer_ns(PAGE_SIZE, CHANNEL_MBPS);
            tc = xfer_end + ECC_DECODE_NS;
            self.stats.page_senses += 1;

            bits = raw >> k; // each retry halves the raw errors
            if bits <= ECC_T {
                ok = true;
                self.stats.read_retries += k as u64;
                break;
            }
        }
        if !ok {
            self.stats.read_retries += READ_RETRY_MAX as u64;
        }
        self.plane_free[die][pl] = xfer_end;

        if ok {
            read_inverted(&self.data[p * PAGE_SIZE..(p + 1) * PAGE_SIZE], buf);
            if bits > 0 {
                self.stats.ecc_corrected_pages += 1;
                self.stats.ecc_corrected_bits += bits as u64;
            }
            ReadResult { done: tc, status: NandStatus::Ok, corrected_bits: bits }
        } else {
            buf[..PAGE_SIZE].fill(0);
            self.stats.uncorrectable += 1;
            ReadResult { done: tc, status: NandStatus::Uncorrectable, corrected_bits: 0 }
        }
    }

    /// Timed page program.  Returns `(completion_time, status)`.
    pub fn program(
        &mut self,
        ppn: u32,
        data: &[u8],
        lba: u32,
        seq: u64,
        t: u64,
    ) -> (u64, NandStatus) {
        let p = ppn as usize;
        let gb = ppn_to_gb(ppn);
        let die = gb_to_die(gb);
        let pl = gb_to_plane(gb);
        let ch = die_to_ch(die);

        let xs = self.chan[ch].reserve(t.max(self.plane_free[die][pl]), xfer_ns(PAGE_SIZE, CHANNEL_MBPS));
        let xe = xs + xfer_ns(PAGE_SIZE, CHANNEL_MBPS);
        let done = xe + T_PROG_NS;
        self.plane_free[die][pl] = done;

        if self.blkm[gb].bad {
            return (done, NandStatus::BadBlock);
        }
        self.note_flight(Flight { gb: gb as u32, page: ppn_to_page(ppn) as u16, start: xe, done, image: NO_IMAGE });
        assert_eq!(
            ppn_to_page(ppn),
            self.blkm[gb].next_page as usize,
            "NAND: pages must be programmed in order"
        );
        assert!(!self.oob[p].programmed, "NAND: page already programmed");

        self.blkm[gb].next_page += 1; // the page is consumed even on failure
        self.stats.page_progs += 1;
        if self.blkm[gb].fail_next {
            self.blkm[gb].fail_next = false;
            self.stats.program_fails += 1;
            return (done, NandStatus::ProgramFail);
        }
        for (d, s) in self.data[p * PAGE_SIZE..(p + 1) * PAGE_SIZE].iter_mut().zip(&data[..PAGE_SIZE]) {
            *d = !*s;
        }
        let (grp, grp_idx, grp_n) = self.pending_grp.take().unwrap_or((0, 0, 0));
        self.oob[p] = Oob { lba, seq, programmed: true, torn: false, grp, grp_idx, grp_n };
        (done, NandStatus::Ok)
    }

    /// Timed block erase.  Fails (and the block becomes bad) once the block
    /// exceeds its endurance.
    pub fn erase(&mut self, gb: usize, t: u64) -> (u64, NandStatus) {
        let (die, pl) = (gb_to_die(gb), gb_to_plane(gb));
        let done = t.max(self.plane_free[die][pl]) + T_ERASE_NS;
        self.plane_free[die][pl] = done;

        if self.blkm[gb].bad {
            return (done, NandStatus::BadBlock);
        }
        let image = self.save_image(gb);
        self.note_flight(Flight { gb: gb as u32, page: PAGES_PER_BLOCK as u16, start: done - T_ERASE_NS, done, image });
        self.blkm[gb].pe += 1;
        self.stats.block_erases += 1;
        if self.blkm[gb].pe > self.endurance {
            self.blkm[gb].bad = true;
            self.stats.bad_blocks += 1;
            self.stats.erase_fails += 1;
            return (done, NandStatus::EraseFail);
        }
        let first = gb * PAGES_PER_BLOCK;
        self.data[first * PAGE_SIZE..(first + PAGES_PER_BLOCK) * PAGE_SIZE].fill(0);
        for o in &mut self.oob[first..first + PAGES_PER_BLOCK] {
            *o = Oob::default();
        }
        for e in &mut self.injected[first..first + PAGES_PER_BLOCK] {
            *e = 0;
        }
        self.blkm[gb].next_page = 0;
        self.blkm[gb].fail_next = false;
        (done, NandStatus::Ok)
    }

    // ---- power loss --------------------------------------------------------

    fn note_flight(&mut self, f: Flight) {
        let now = crate::time::now_ns();
        // what has finished by now is on the flash for good (its erase image is no longer needed)
        let mut i = 0;
        while i < self.flights.len() {
            if self.flights[i].done <= now {
                let img = self.flights[i].image;
                if img != NO_IMAGE {
                    self.images[img as usize].in_use = false;
                }
                self.flights.remove(i);
            } else {
                i += 1;
            }
        }
        if self.flights.len() >= 64 * NUM_DIES {
            // far more than the dies can hold in flight: only the callers that ignore the clock get here; the oldest are done
            let img = self.flights[0].image;
            if img != NO_IMAGE {
                self.images[img as usize].in_use = false;
            }
            self.flights.remove(0);
        }
        self.flights.push(f);
    }

    /// Copy the block into a free image slot (before it is erased); `NO_IMAGE` if every slot is taken.
    fn save_image(&mut self, gb: usize) -> u16 {
        let Some(k) = self.images.iter().position(|i| !i.in_use) else { return NO_IMAGE };
        let first = gb * PAGES_PER_BLOCK;
        let blkm = self.blkm[gb];
        let im = &mut self.images[k];
        im.in_use = true;
        im.pe = blkm.pe;
        im.next_page = blkm.next_page;
        im.data.copy_from_slice(&self.data[first * PAGE_SIZE..(first + PAGES_PER_BLOCK) * PAGE_SIZE]);
        im.oob.copy_from_slice(&self.oob[first..first + PAGES_PER_BLOCK]);
        k as u16
    }

    /// Power is lost at time `t_cut`: every operation that has not finished by then is cut short.
    ///
    /// * a program whose cells had started to change leaves a **torn** page (garbage data, `Oob::torn`); the pages queued behind it never
    ///   started and are erased again (the block's next page moves back);
    /// * an erase that had started leaves the whole block torn (every page garbage, to be erased again); one that never started is undone.
    ///
    /// What finished before `t_cut` is intact.  (Paired-page corruption of multi-level cells, where losing power while the upper page is
    /// programmed damages the lower page that was already acknowledged, is not modelled.)
    pub fn power_cut(&mut self, t_cut: u64) -> PowerCutReport {
        let mut r = PowerCutReport::default();
        let flights = core::mem::take(&mut self.flights);
        for f in flights.iter().rev() {
            if f.done <= t_cut {
                continue;
            }
            let gb = f.gb as usize;
            let first = gb * PAGES_PER_BLOCK;
            if f.page as usize == PAGES_PER_BLOCK {
                if f.start >= t_cut {
                    // never started: the block is as it was
                    if f.image != NO_IMAGE {
                        let im = &self.images[f.image as usize];
                        self.data[first * PAGE_SIZE..(first + PAGES_PER_BLOCK) * PAGE_SIZE].copy_from_slice(&im.data);
                        self.oob[first..first + PAGES_PER_BLOCK].copy_from_slice(&im.oob);
                        self.blkm[gb].pe = im.pe;
                        self.blkm[gb].next_page = im.next_page;
                        self.stats.block_erases = self.stats.block_erases.saturating_sub(1);
                    }
                    r.reverted_erases += 1;
                } else {
                    for p in 0..PAGES_PER_BLOCK {
                        self.tear(first + p);
                    }
                    self.blkm[gb].next_page = PAGES_PER_BLOCK as u16;
                    r.torn_erases += 1;
                }
            } else {
                let p = first + f.page as usize;
                if f.start >= t_cut {
                    // never started
                    self.oob[p] = Oob::default();
                    self.data[p * PAGE_SIZE..(p + 1) * PAGE_SIZE].fill(0);
                    self.blkm[gb].next_page = f.page;
                    r.reverted_programs += 1;
                } else {
                    self.tear(p);
                    r.torn_programs += 1;
                }
            }
        }
        for im in self.images.iter_mut() {
            im.in_use = false;
        }
        r
    }

    /// Make page `p` a torn page: garbage data, a record nobody can trust.
    fn tear(&mut self, p: usize) {
        for i in 0..PAGE_SIZE {
            let r = self.rnd() as u8;
            self.data[p * PAGE_SIZE + i] = r;
        }
        let o = self.oob[p];
        self.oob[p] = Oob { torn: true, ..o };
        self.injected[p] = 0;
    }

    // ---- untimed helpers ---------------------------------------------------

    /// Raw copy of a page, no timing, no errors.
    pub fn peek(&self, ppn: u32, buf: &mut [u8]) {
        let p = ppn as usize;
        read_inverted(&self.data[p * PAGE_SIZE..(p + 1) * PAGE_SIZE], buf);
    }
    pub fn oob(&self, ppn: u32) -> &Oob {
        &self.oob[ppn as usize]
    }
    pub fn is_bad(&self, gb: usize) -> bool {
        self.blkm[gb].bad
    }
    /// The marker byte of the block's spare area (`0xFF` when nothing was written there).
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
    pub fn pe_cycles(&self, gb: usize) -> u32 {
        self.blkm[gb].pe
    }
    /// Number of pages written (or consumed) so far in the block.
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
    async fn read(&mut self, ppn: u32, buf: &mut [u8], t: u64) -> ReadResult {
        Nand::read(self, ppn, buf, t)
    }
    async fn program(&mut self, ppn: u32, data: &[u8], lba: u32, seq: u64, t: u64) -> (u64, NandStatus) {
        Nand::program(self, ppn, data, lba, seq, t)
    }
    async fn erase(&mut self, gb: usize, t: u64) -> (u64, NandStatus) {
        Nand::erase(self, gb, t)
    }
    fn tag_next_program(&mut self, id: u32, idx: u16, n: u16) {
        self.pending_grp = Some((id, idx, n));
    }
    async fn peek(&mut self, ppn: u32, buf: &mut [u8]) {
        Nand::peek(self, ppn, buf)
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
        Nand::mark_block_bad(self, gb)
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
        Nand::stats_reset(self)
    }
    fn reset_timing(&mut self) {
        Nand::reset_timing(self)
    }
    fn die_free_at(&self, die: usize) -> Option<u64> {
        self.plane_free.get(die).map(|p| p.iter().copied().max().unwrap_or(0))
    }
    fn power_cut(&mut self, t: u64) -> PowerCutReport {
        Nand::power_cut(self, t)
    }
    fn inject_read_errors(&mut self, ppn: u32, bits: u16) {
        Nand::inject_read_errors(self, ppn, bits)
    }
    fn inject_program_fail(&mut self, gb: usize) {
        Nand::inject_program_fail(self, gb)
    }
    fn set_endurance(&mut self, pe_cycles: u32) {
        Nand::set_endurance(self, pe_cycles)
    }
}
