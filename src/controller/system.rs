//! The complete emulated system: one owner for every component.
//!
//! All components are shared by `&Ssd` between tasks; mutation goes through
//! `RefCell`/`Cell`/Embassy primitives and never spans an `.await`.

use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::RefCell;

use crate::admin::{NvmeCtl, Smart};
use crate::dma_drv::DmaSystem;
use crate::dma_hw::BusMemory;
use crate::fw::FwState;
use crate::host::HostState;
use crate::media::AnyMedia;
use crate::nvme::NvmeVersion;
use crate::subsystem::Subsystem;

/// A controller's place in its subsystem.  Dropping the controller without `detach` (a handle that simply goes out of scope, a panicking test, a
/// closed fabrics association) must not leave its registrations, reservations or presence bit behind, so the drop does what `detach` does.  A power
/// cycle takes the controller down itself and calls [`Presence::disarm`] first, because the slot is claimed again by the controller that replaces it.
pub(crate) struct Presence {
    sub: alloc::rc::Weak<Subsystem>, // weak: a strong handle would keep the subsystem alive through a power cycle
    cix: usize,
    #[cfg_attr(not(feature = "rsv"), allow(dead_code))]
    cntlid: u16,
    armed: core::cell::Cell<bool>,
}

impl Presence {
    fn new(sub: &Rc<Subsystem>, cix: usize, cntlid: u16) -> Self {
        Presence { sub: Rc::downgrade(sub), cix, cntlid, armed: core::cell::Cell::new(true) }
    }

    pub(crate) fn disarm(&self) {
        self.armed.set(false);
    }
}

impl Drop for Presence {
    fn drop(&mut self) {
        if self.armed.replace(false) {
            let Some(sub) = self.sub.upgrade() else { return };
            #[cfg(feature = "rsv")]
            sub.rsv.controller_gone(self.cntlid, self.cix);
            sub.remove_controller(self.cix);
        }
    }
}

pub struct Ssd {
    /// The NVM subsystem this controller belongs to (media, namespaces, ... shared with the other controllers).
    pub sub: Rc<Subsystem>,
    /// Controller id within the subsystem.
    pub(crate) cntlid: u16,
    /// Index of `cntlid` in `subsystem::CNTLIDS`.
    pub(crate) cix: usize,
    /// Takes the controller out of the subsystem when it is dropped (see [`Presence`]).
    pub(crate) presence: Presence,
    /// Bus-addressable memory: host RAM and controller DRAM.
    pub mem: RefCell<BusMemory>,
    /// DMA controller model + driver (registers in `dma.hw`).
    pub dma: DmaSystem,
    /// Flash translation layer (owns the NAND array in `ftl.nand`).
    pub ftl: Rc<crate::media::MediaCell>,
    /// Controller firmware state: I/O queue, workers, write cache, statistics.
    pub fw: FwState,
    /// NVMe controller state: admin queue, I/O queue table, features, SMART,
    /// logs, async events, interrupt coalescing.
    pub nvme: NvmeCtl,
    /// Host driver state.
    pub host: HostState,
    /// PRP list page pool and counters.
    pub prp: crate::prp::PrpState,
    /// Activity LED wire (see `led.rs`).
    pub led: crate::led::LedState,
    /// Watchdog supervision (see `watchdog.rs`).
    pub wd: crate::watchdog::WatchdogState,
    pub(crate) pf: crate::power_fail::PowerFailState,
    /// ADC temperature sensing (see `adc.rs`).
    pub adc: crate::adc::AdcState,
    /// NOR flash persistence (see `nor.rs`) and the boot decision (see `boot.rs`).
    pub nor: crate::nor::NorState,
    pub boot: crate::boot::BootCtl,
    /// Namespace table (see `ns.rs`).
    pub ns: Rc<crate::ns::NsState>,
    /// Controller registers (see `regs.rs`).
    pub regs: crate::regs::RegState,
    /// Device Self-test (see `selftest.rs`).
    pub st: crate::selftest::StState,
    /// Telemetry snapshots and the event trace (see `telemetry.rs`).
    pub tel: crate::telemetry::TelState,
    pub opal: Rc<crate::opal::OpalState>,
    pub mctp: crate::mctp::MctpState,
    /// Unpredictable bytes for protocols (authentication challenges); see `crypto/rng.rs` and [`Ssd::seed_entropy`].
    pub(crate) rng: crate::crypto::rng::SecretRng,
    #[cfg(feature = "smbus")]
    pub smbus: crate::smbus::SmbusState,
    #[cfg(feature = "uart")]
    pub uart: crate::uart::UartState,
    #[cfg(feature = "usb")]
    pub usb: crate::usb::UsbState,
    #[cfg(feature = "telnet")]
    pub telnet: crate::telnet::TelnetState,
    /// Shell state: command registry, command log, trace, history, aliases (see `shell.rs`; with `shell`).
    #[cfg(feature = "shell")]
    pub shell: crate::shell::ShellState,
    /// The supervisor nodes `tasks` lists (see `supervisor.rs`).
    pub sup: crate::supervisor::SupState,
}

impl core::fmt::Debug for Ssd {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Ssd").finish_non_exhaustive()
    }
}

impl Default for Ssd {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssd {
    /// Mix hardware entropy (32 bytes or more, e.g. the RP2350's TRNG) into the generator for protocol secrets.  A board without an
    /// operating system calls this at start; until then authentication challenges are unique but guessable.  A `std` build is
    /// seeded from the operating system already.
    pub fn seed_entropy(&self, entropy: &[u8]) {
        self.rng.seed(entropy);
        #[cfg(feature = "encryption")]
        self.crypt_entropy_seeded(entropy);
    }

    /// Without the `encryption` feature nothing is encrypted.
    #[cfg(not(feature = "encryption"))]
    pub fn media_encrypted(&self) -> bool {
        false
    }

    /// Whether the generator for protocol secrets has real entropy (see [`seed_entropy`](Self::seed_entropy)).
    pub fn entropy_seeded(&self) -> bool {
        self.rng.is_seeded()
    }

    /// First boot of a brand-new drive claiming the default NVMe revision (2.4).
    #[must_use]
    pub fn new() -> Self {
        Self::with_version(NvmeVersion::default())
    }

    /// First boot of a brand-new drive that implements NVMe Base Specification
    /// revision `ver` (1.4 ... 2.4).
    #[must_use]
    pub fn with_version(ver: NvmeVersion) -> Self {
        Self::with_media(crate::media::model(), ver)
    }

    /// First boot of a brand-new drive whose media is a RAM disk (`RamMedia`: no FTL, no flash model; the data is lost over a power cycle).
    #[must_use]
    pub fn new_ram() -> Self {
        Self::with_media(crate::media::ram(), NvmeVersion::default())
    }

    /// First boot of a new drive over the given media (`hw/media.rs`): a real NAND driver, or a wrapper around the model.
    /// The media is assumed to be blank: nothing on it is read back.
    pub fn with_media(media: impl Into<AnyMedia>, ver: NvmeVersion) -> Self {
        let ssd = Self::build(Rc::new(Subsystem::new(media.into())), Smart::first_boot(), ver);
        #[cfg(feature = "encryption")]
        ssd.crypt_init();
        #[cfg(feature = "pel")]
        ssd.pel_power_on(false);
        ssd
    }

    /// The NVMe revision this controller claims.
    pub fn nvme_version(&self) -> NvmeVersion {
        self.nvme.version
    }

    /// This controller's id within the subsystem (0 for the first one).
    pub fn cntlid(&self) -> u16 {
        self.cntlid
    }

    /// Add another controller to this subsystem: its own registers, queues, features, logs, DMA and host memory, over the same media,
    /// namespaces and reservations.  `None` when [`crate::subsystem::DYNAMIC_SLOTS`] ordinary controllers exist.  Run its tasks with `drive` / `firmware` like the first.
    pub fn add_controller(&self) -> Option<Ssd> {
        if self.sub.ordinary_count() >= crate::subsystem::DYNAMIC_SLOTS {
            return None;
        }
        Some(Self::build(self.sub.clone(), Smart::first_boot(), self.nvme.version))
    }

    /// Boot sequence: DMA controller init, FTL (already formatted/rebuilt by
    /// the caller), queues, workers, write cache, NVMe state, statistics.
    fn build(sub: Rc<Subsystem>, smart: Smart, ver: NvmeVersion) -> Self {
        let (cntlid, cix) = sub.add_controller().expect("too many controllers");
        Self::build_slot(sub, smart, ver, cntlid, cix)
    }

    /// A controller in a slot the subsystem has already handed out.
    pub(crate) fn build_slot(sub: Rc<Subsystem>, smart: Smart, ver: NvmeVersion, cntlid: u16, cix: usize) -> Self {
        let ssd = Ssd {
            cntlid,
            cix,
            presence: Presence::new(&sub, cix, cntlid),
            mem: RefCell::new(BusMemory::new()),
            dma: DmaSystem::new(),
            ftl: sub.ftl.clone(),
            fw: FwState::new(&sub),
            nvme: NvmeCtl::new(smart, ver, &sub),
            host: HostState::new(),
            prp: crate::prp::PrpState::new(),
            led: crate::led::LedState::new(),
            wd: crate::watchdog::WatchdogState::new(),
            pf: crate::power_fail::PowerFailState::default(),
            adc: crate::adc::AdcState::new(),
            nor: crate::nor::NorState::new(),
            boot: crate::boot::BootCtl::new(),
            ns: sub.ns.clone(),
            regs: crate::regs::RegState::new(ver),
            st: crate::selftest::StState::new(),
            tel: crate::telemetry::TelState::new(),
            opal: sub.opal.clone(),
            sub,
            mctp: crate::mctp::MctpState::new(),
            rng: crate::crypto::rng::SecretRng::new(),
            #[cfg(feature = "smbus")]
            smbus: crate::smbus::SmbusState::new(),
            #[cfg(feature = "uart")]
            uart: crate::uart::UartState::new(),
            #[cfg(feature = "usb")]
            usb: crate::usb::UsbState::new(),
            #[cfg(feature = "telnet")]
            telnet: crate::telnet::TelnetState::new(),
            #[cfg(feature = "shell")]
            shell: crate::shell::ShellState::new(),
            sup: crate::supervisor::SupState::new(),
        };
        ssd.dma.init().expect("DMA controller failed to come up");
        #[cfg(feature = "pcie")]
        ssd.pcie_apply(); // the link trains before the host looks
        ssd
    }

    /// Power cycle: all controller RAM state (queues, write cache, in-flight
    /// commands, parked async events, feature values, queue table) is lost;
    /// the NAND contents and the SMART counters persist (power cycles and
    /// unsafe shutdowns are incremented), and the mapping table is rebuilt
    /// from the pages' out-of-band data.  Make sure the old firmware future
    /// (`drive`) has been dropped first, as it would be on power loss.
    #[must_use = "the drive after the power cycle replaces this one"]
    pub fn power_cycle(self) -> Ssd {
        self.power_cycle_one() // no other controllers: nothing to collect or restore
    }

    /// Power cycle the whole subsystem when other controllers of it exist: pass them all in (every controller of the subsystem must be given, or
    /// the call panics, as `power_cycle` does).  Returns this controller first, then the others in the order given; each comes back in its slot,
    /// with the same CNTLID, its SMART counters (one more power cycle) and its saved features.  Anything else a controller holds (queues,
    /// registers, host memory) is gone, as after any power loss.
    pub fn power_cycle_with(self, others: Vec<Ssd>) -> Vec<Ssd> {
        let mut kept = Vec::with_capacity(others.len());
        for o in others {
            assert!(Rc::ptr_eq(&o.sub, &self.sub), "power_cycle_with: a controller of another subsystem");
            let sf = o.save_into_persist();
            let ver = o.nvme.version;
            let mut smart = o.nvme.smart.into_inner();
            smart.power_cycles += 1;
            if !o.regs.clean_shutdown() && !o.fw.plp.clean() {
                smart.unsafe_shutdowns += 1;
            }
            o.presence.disarm();
            o.sub.remove_controller(o.cix);
            kept.push((o.cix, ver, smart, sf));
        }
        let first = self.power_cycle_one();
        let mut out = Vec::with_capacity(kept.len() + 1);
        out.push(first);
        for (ix, ver, smart, sf) in kept {
            let sub = out[0].sub.clone();
            sub.claim(ix);
            let o = Ssd::build_slot(sub, smart, ver, crate::subsystem::CNTLIDS[ix], ix);
            o.save_restore(sf);
            out.push(o);
        }
        out
    }

    /// Remove this controller from its subsystem (the host unplugged it, the fabrics association ended): the registrations made through it are
    /// dropped as if the host had unregistered them, which releases reservations the host held and notifies the remaining registrants.  Namespace
    /// attachment is configuration and stays.  The other controllers carry on.
    pub fn detach(self) {
        drop(self); // `Presence::drop` does the work, the same as for a controller that is dropped without this call
    }

    fn power_cycle_one(self) -> Ssd {
        info!("power cycle");
        let ver = self.nvme.version; // firmware personality survives
        #[cfg(feature = "nswp")]
        let nswp = self.nvme.nswp.persist(); // write protection is non-volatile
        #[cfg(feature = "pel")]
        let pel = self.nvme.pel.persist(); // so is the persistent event log
        let sf = self.save_into_persist(); // saved features (Set Features with the Save bit)
        let mut smart = self.nvme.smart.into_inner();
        smart.power_cycles += 1;
        if !self.regs.clean_shutdown() && !self.fw.plp.clean() {
            smart.unsafe_shutdowns += 1; // no clean shutdown notification was given
        }
        let cix = self.cix;
        self.presence.disarm(); // the power cycle removes the controller itself
        let ana = self.sub.ana.persist(); // namespaces keep their ANA group
        #[cfg(feature = "encryption")]
        let crypt = self.sub.crypt.clone(); // the drive keeps its (wrapped) media keys
        self.sub.remove_controller(self.cix);
        #[allow(clippy::drop_non_drop)] // an explicit drop marks where the secondary controllers end
        drop(self.nvme.virt); // the secondary controllers (virtual functions) go with the primary
        drop(self.sub); // the controller's own handles are now the only ones, unless other controllers still share the subsystem
        let kv = own(self.nvme.kv).into_persist(); // the KV namespace lives on the media
        let zns = own(self.nvme.zns).into_persist(); // so do the zones
        let fwu = self.nvme.fwu.into_persist(); // and the firmware slots
        let ns = self.ns.persist(); // and the namespace table
        let poison = self.fw.poison.take(); // and blocks marked uncorrectable
        let md = self.fw.mdst.md.take(); // metadata and LBA formats travel with them
        let mdfmt = self.fw.mdst.fmt.take();
        #[cfg(feature = "rsv")]
        let rsv = own(self.nvme.rsv).into_persist(); // reservations with PTPL survive
        #[cfg(feature = "otp")]
        let otp = self.nvme.otp.into_persist(); // fuses are fuses
        #[cfg(feature = "rot")]
        let rot = self.nvme.rot.into_persist(); // and the root of trust keeps its verified images
        #[cfg(feature = "pmr")]
        let pmr = {
            self.nvme.pmr.power_loss(); // writes that were not persistent are lost (when the region is lossy)
            self.nvme.pmr.persist() // the rest is persistent memory
        };
        let opal = self.opal.persist(); // the TPer keeps its passwords, ranges and lock state
        let media = own(self.ftl).into_inner().power_cycle(); // the flash survives, the mapping is recovered from it
        let nsub = Rc::new(Subsystem::new(media));
        nsub.claim(cix);
        let ssd = Ssd::build_slot(nsub, smart, ver, crate::subsystem::CNTLIDS[cix], cix);
        ssd.sub.ana.restore(ana);
        ssd.nvme.kv.restore(kv);
        ssd.nvme.zns.restore(zns);
        ssd.ns.restore(ns);
        ssd.fw.poison.replace(poison);
        ssd.fw.mdst.md.replace(md);
        ssd.fw.mdst.fmt.replace(mdfmt);
        ssd.opal.restore(opal);
        #[cfg(feature = "encryption")]
        ssd.sub.crypt.take_over(&crypt); // only the unsealed keys come back: a sealed range needs its password again
        #[cfg(feature = "pmr")]
        ssd.nvme.pmr.restore(pmr);
        #[cfg(feature = "rsv")]
        ssd.nvme.rsv.restore(rsv);
        #[cfg(feature = "otp")]
        ssd.nvme.otp.restore(otp);
        #[cfg(feature = "rot")]
        ssd.nvme.rot.restore(rot);
        #[cfg(feature = "nswp")]
        ssd.nvme.nswp.restore(nswp);
        #[cfg(feature = "pel")]
        {
            ssd.nvme.pel.restore(pel);
            ssd.pel_power_on(false);
        }
        ssd.save_restore(sf); // saved features are what the controller comes up with
        ssd.nvme.fwu.restore(fwu); // a pending slot becomes the running firmware
        #[cfg(feature = "rot")]
        ssd.rot_boot(); // the boot ROM verifies and measures what is about to run
        ssd
    }
}

/// The one remaining owner of a shared handle.  A power cycle takes the whole subsystem down, so no other controller may still hold it.
fn own<T>(r: Rc<T>) -> T {
    match Rc::try_unwrap(r) {
        Ok(v) => v,
        Err(_) => panic!("power_cycle: other controllers still share this subsystem (use power_cycle_with, or detach them first)"),
    }
}
