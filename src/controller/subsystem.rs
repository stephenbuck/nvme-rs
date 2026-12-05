//! The NVM subsystem: everything that exists once per drive, shared by the controllers that present it.
//!
//! **Shared** (owned here, handed to each controller as `Rc` handles): the flash translation layer and NAND (`ftl`), the namespace table (`ns`),
//! the security provider (`opal`), the Key Value and Zoned Namespace data, reservations, namespace write protection, the uncorrectable-LBA set and
//! the metadata store.  **Per controller** (`Ssd`): registers, queues, features, AER, error and SMART logs, DMA engine and bus memory (a controller is
//! a separate PCIe function or port, with its own host), write cache and firmware CPU timeline, workers, interrupts, transports.
//! See `docs/MULTICTRL.md` for what is and is not modelled.

use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};

use embassy_sync::signal::Signal;

use crate::config::LOGICAL_BLOCKS;
use crate::media::AnyMedia;
use crate::fw::Rm;

/// Most controllers one subsystem presents: [`DYNAMIC_SLOTS`] ordinary ones plus the SR-IOV secondaries.
pub const MAX_CONTROLLERS: usize = 8;
/// Slots for the primary and the further controllers (dynamic fabrics controllers, `add_controller`).
pub const DYNAMIC_SLOTS: usize = 4;

/// A controller id list of at most the subsystem's controllers (and room for the secondaries), on the stack.
pub(crate) struct CtrlIds {
    n: usize,
    a: [u16; MAX_CONTROLLERS + 4],
}

impl CtrlIds {
    pub(crate) fn new() -> Self {
        CtrlIds { n: 0, a: [0; MAX_CONTROLLERS + 4] }
    }
    pub(crate) fn push(&mut self, id: u16) {
        if self.n < self.a.len() {
            self.a[self.n] = id;
            self.n += 1;
        }
    }
    pub(crate) fn sort(&mut self) {
        self.a[..self.n].sort_unstable(); // in place, no heap
    }
    pub(crate) fn as_slice(&self) -> &[u16] {
        &self.a[..self.n]
    }
}
/// Controller ids by slot.  Slots 0..4: the primary (0) and the further controllers (8, 9, 10).  Slots 4..8: the SR-IOV secondary controllers
/// (`virt.rs`), ids 1..=4, present while online.
pub const CNTLIDS: [u16; MAX_CONTROLLERS] = [0, 8, 9, 10, 1, 2, 3, 4];

/// Slot of the SR-IOV secondary controller `cntlid` (1..=4).
#[must_use]
pub fn secondary_slot(cntlid: u16) -> Option<usize> {
    (1..=4).contains(&cntlid).then(|| DYNAMIC_SLOTS + cntlid as usize - 1)
}

/// Index of controller `cntlid` in [`CNTLIDS`].
#[must_use]
pub fn cntlid_index(cntlid: u16) -> Option<usize> {
    CNTLIDS.iter().position(|&c| c == cntlid)
}

pub struct Subsystem {
    pub(crate) ftl: Rc<crate::media::MediaCell>,
    /// The inline cipher and the media keys (`crypto/sed.rs`).
    #[cfg(feature = "encryption")]
    pub(crate) crypt: Rc<crate::crypto::sed::Crypt>,
    pub(crate) ns: Rc<crate::ns::NsState>,
    pub(crate) opal: Rc<crate::opal::OpalState>,
    pub(crate) kv: Rc<crate::kv::KvState>,
    pub(crate) zns: Rc<crate::zns::ZnsState>,
    /// Programs, range sets, the SLM and the compute engine: one of each for the subsystem, whichever controller a command comes through.
    #[cfg(feature = "cs")]
    pub(crate) cs: Rc<crate::compute::CsState>,
    #[cfg(feature = "rsv")]
    pub(crate) rsv: Rc<crate::rsv::RsvState>,
    #[cfg(feature = "nswp")]
    pub(crate) nswp: Rc<crate::nswp::NswpState>,
    /// LBAs written with Write Uncorrectable.
    pub(crate) poison: Rc<RefCell<crate::util::bits::BitSet>>,
    pub(crate) lba_status_gen: Rc<Cell<u32>>,
    pub(crate) mdst: Rc<crate::pi::MdState>,
    /// Stream resources per namespace (`directive.rs`) and the FDP configuration and handles (`fdp.rs`): per namespace / endurance group, not per controller.
    pub(crate) dir: Rc<crate::directive::DirShared>,
    #[cfg(feature = "fdp")]
    pub(crate) fdp: Rc<crate::fdp::FdpState>,
    /// Asymmetric namespace access: groups and per-controller path states (`ana.rs`).
    pub(crate) ana: crate::ana::AnaState,
    /// Power Measurement (feature and log 25h): global to the subsystem.
    #[cfg(feature = "pwrmeas")]
    pub(crate) pwr: crate::pwrmeas::PwrMeasState,
    /// Controllers that are running a Format NVM / Sanitize right now: the others hold off new I/O meanwhile.
    pub(crate) fmt_active: Rc<Cell<u32>>,
    /// Commands in flight on all controllers (a Format waits for every controller's, not only its own).
    pub(crate) io_inflight: Rc<Cell<usize>>,
    /// Which of [`CNTLIDS`] exist.
    present: Cell<u8>,
    /// Namespaces whose attributes changed, per controller (Changed Namespace List, bit = namespace slot).
    changed: [Cell<u32>; MAX_CONTROLLERS],
    /// The same for the Changed Allocated Namespace List (1Ch), read and cleared separately.
    alloc_changed: [Cell<u32>; MAX_CONTROLLERS],
    /// Wakes a controller's `sub_task` when another controller changed a namespace.
    pub(crate) kick: [Signal<Rm, ()>; MAX_CONTROLLERS],
}

impl core::fmt::Debug for Subsystem {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Subsystem").finish_non_exhaustive()
    }
}

impl Subsystem {
    #[must_use]
    pub fn new(media: AnyMedia) -> Self {
        let mdst = crate::pi::MdState::new();
        mdst.md_cap.set(if cfg!(feature = "pi") { media.md_capacity().min(crate::pi::MD_MAX) } else { 0 }); // formats the media cannot store are not offered
        let ftl = Rc::new(crate::media::MediaCell::new(media));
        #[cfg(feature = "encryption")]
        let crypt = Rc::new(crate::crypto::sed::Crypt::new());
        #[cfg(feature = "encryption")]
        ftl.set_crypt(crypt.clone());
        Subsystem {
            ftl,
            #[cfg(feature = "encryption")]
            crypt,
            ns: Rc::new(crate::ns::NsState::new()),
            opal: Rc::new(crate::opal::OpalState::new()),
            kv: Rc::new(crate::kv::KvState::new()),
            zns: Rc::new(crate::zns::ZnsState::new()),
            #[cfg(feature = "cs")]
            cs: Rc::new(crate::compute::CsState::new()),
            #[cfg(feature = "rsv")]
            rsv: Rc::new(crate::rsv::RsvState::new()),
            #[cfg(feature = "nswp")]
            nswp: Rc::new(crate::nswp::NswpState::new()),
            poison: Rc::new(RefCell::new(crate::util::bits::BitSet::new(LOGICAL_BLOCKS))),
            lba_status_gen: Rc::new(Cell::new(0)),
            mdst: Rc::new(mdst),
            dir: Rc::new(crate::directive::DirShared::new()),
            #[cfg(feature = "fdp")]
            fdp: Rc::new(crate::fdp::FdpState::new()),
            ana: crate::ana::AnaState::new(),
            #[cfg(feature = "pwrmeas")]
            pwr: crate::pwrmeas::PwrMeasState::default(),
            fmt_active: Rc::new(Cell::new(0)),
            io_inflight: Rc::new(Cell::new(0)),
            present: Cell::new(0),
            changed: core::array::from_fn(|_| Cell::new(0)),
            alloc_changed: core::array::from_fn(|_| Cell::new(0)),
            kick: core::array::from_fn(|_| Signal::new()),
        }
    }

    /// Take the first free ordinary controller slot: (CNTLID, index).  `None` when [`DYNAMIC_SLOTS`] controllers exist.
    pub(crate) fn add_controller(&self) -> Option<(u16, usize)> {
        let p = self.present.get();
        let ix = (0..DYNAMIC_SLOTS).find(|&i| p & 1 << i == 0)?;
        self.present.set(p | 1 << ix);
        Some((CNTLIDS[ix], ix))
    }

    /// Take controller slot `ix` (a power cycle brings every controller back where it was).
    pub(crate) fn claim(&self, ix: usize) {
        assert!(!self.present(ix), "controller slot {ix} is taken");
        self.present.set(self.present.get() | 1 << ix);
    }

    /// Take the slot of SR-IOV secondary `cntlid`.  `None` if it is there already or is not a secondary id.
    #[cfg(feature = "virt")]
    pub(crate) fn add_secondary(&self, cntlid: u16) -> Option<usize> {
        let ix = secondary_slot(cntlid)?;
        let p = self.present.get();
        (p & 1 << ix == 0).then(|| {
            self.present.set(p | 1 << ix);
            ix
        })
    }

    /// Ordinary controllers that exist (not the secondaries).
    pub fn ordinary_count(&self) -> usize {
        (self.present.get() & ((1 << DYNAMIC_SLOTS) - 1)).count_ones() as usize
    }

    pub(crate) fn remove_controller(&self, ix: usize) {
        self.present.set(self.present.get() & !(1 << ix));
        self.changed[ix].set(0);
    }

    pub fn controller_count(&self) -> usize {
        self.present.get().count_ones() as usize
    }

    /// Is controller slot `ix` there?
    pub(crate) fn present(&self, ix: usize) -> bool {
        self.present.get() & 1 << ix != 0
    }

    /// CNTLIDs of the controllers, increasing.
    pub fn controller_ids(&self) -> Vec<u16> {
        let mut v: Vec<u16> = (0..MAX_CONTROLLERS).filter(|&i| self.present(i)).map(|i| CNTLIDS[i]).collect();
        v.sort_unstable();
        v
    }

    /// Namespace slot `bit` changed: every controller's Changed Namespace List gets it; the others are woken to raise their event.
    pub(crate) fn post_changed(&self, bit: u32, from: usize) {
        for ix in (0..MAX_CONTROLLERS).filter(|&i| self.present(i)) {
            self.changed[ix].set(self.changed[ix].get() | 1 << bit);
            self.alloc_changed[ix].set(self.alloc_changed[ix].get() | 1 << bit);
            if ix != from {
                self.kick[ix].signal(());
            }
        }
    }

    pub(crate) fn changed(&self, ix: usize) -> u32 {
        self.changed[ix].get()
    }

    pub(crate) fn clear_changed(&self, ix: usize) {
        self.changed[ix].set(0);
    }

    /// A namespace was created: only the Changed Allocated Namespace List (1Ch) lists it, of every controller.
    pub(crate) fn post_alloc_changed(&self, bit: u32) {
        for ix in (0..MAX_CONTROLLERS).filter(|&i| self.present(i)) {
            self.alloc_changed[ix].set(self.alloc_changed[ix].get() | 1 << bit);
        }
    }

    pub(crate) fn alloc_changed(&self, ix: usize) -> u32 {
        self.alloc_changed[ix].get()
    }

    pub(crate) fn clear_alloc_changed(&self, ix: usize) {
        self.alloc_changed[ix].set(0);
    }
}
