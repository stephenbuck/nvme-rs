//! Firmware DMA driver and the (simulated) engine task.
//!
//! ```text
//!   worker task                     DMA engine task (hardware stand-in)
//!   ───────────                     ───────────────────────────────────
//!   transfer():  lock channel (FIFO)
//!                write descriptors
//!                CTRL = ENABLE|START ──► start signal ──► run chain, sleep T
//!                await IRQ signal   ◄── raise IRQ  ◄──── STATUS=DONE, IRQ_STATUS|=DONE
//!                ISR: ack IRQ_STATUS, read result
//! ```
//!
//! The engine moves each descriptor's bytes through a [`DmaCopy`] backend: a
//! memcpy ([`CpuCopy`]) by default and in the simulator; a board installs an
//! Embassy DMA channel with [`DmaSystem::set_copier`] (the RP2350
//! boards run `embassy_rp::dma::copy` to completion per descriptor).  The
//! model around it (address checks, CMB permissions, link timing, the
//! completion interrupt) is the same either way.
//!
//! Channel plan: `DMA_CH_H2D` = host->device (write data),
//!               `DMA_CH_D2H` = device->host (read data).

use alloc::boxed::Box;
use core::cell::RefCell;
use core::convert::Infallible;

use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::signal::Signal;

use crate::dma_hw::*;
use crate::sync::FifoLock;

pub const DMA_CH_H2D: usize = 0;
pub const DMA_CH_D2H: usize = 1;

#[derive(Clone, Default, Debug)]
pub struct DmaStats {
    pub xfers: u64,
    pub bytes: u64,
    pub errors: u64,
}

/// A transfer failed with a bus error.
#[derive(Debug, PartialEq, Eq)]
pub struct DmaError;

impl core::fmt::Display for DmaError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("DMA transfer failed with a bus error")
    }
}

#[cfg(feature = "std")]
impl std::error::Error for DmaError {}

/// The controller never reached `GLOBAL_STATUS.READY` after reset.
#[derive(Debug)]
pub struct DmaInitError;

impl core::fmt::Display for DmaInitError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("DMA controller did not become ready after reset")
    }
}

#[cfg(feature = "std")]
impl std::error::Error for DmaInitError {}

pub struct DmaSystem {
    /// Controller registers (public for inspection in tests).
    pub hw: RefCell<DmaHw>,
    chain: [RefCell<DescChain>; DMA_NUM_CHANNELS], // descriptor memory (fixed, no heap)
    start: [Signal<NoopRawMutex, ()>; DMA_NUM_CHANNELS], // START -> engine
    irq: [Signal<NoopRawMutex, ()>; DMA_NUM_CHANNELS],   // interrupt line -> driver
    lock: [FifoLock; DMA_NUM_CHANNELS],                  // per-channel FIFO queue
    /// What moves the bytes ([`CpuCopy`] until a board installs its DMA channel).
    copier: RefCell<Box<dyn DmaCopy>>,
    pub stats: RefCell<DmaStats>,
}

impl core::fmt::Debug for DmaSystem {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("DmaSystem").finish_non_exhaustive()
    }
}

impl Default for DmaSystem {
    fn default() -> Self {
        Self::new()
    }
}

impl DmaSystem {
    #[must_use]
    pub fn new() -> Self {
        Self {
            hw: RefCell::new(DmaHw::new()),
            chain: core::array::from_fn(|_| RefCell::new(DescChain::new())),
            start: core::array::from_fn(|_| Signal::new()),
            irq: core::array::from_fn(|_| Signal::new()),
            lock: core::array::from_fn(|_| FifoLock::new()),
            copier: RefCell::new(Box::new(CpuCopy)),
            stats: RefCell::new(DmaStats::default()),
        }
    }

    /// Move the data with `copier` from now on, e.g. a board's Embassy DMA channel (see [`DmaCopy`]).
    pub fn set_copier(&self, copier: Box<dyn DmaCopy>) {
        *self.copier.borrow_mut() = copier;
    }

    /// Name of the installed copy backend.
    pub fn copier_name(&self) -> &'static str {
        self.copier.borrow().name()
    }

    /// Initialization sequence:
    ///  1. Reset the controller and wait for `GLOBAL_STATUS.READY`.
    ///  2. Reset every channel and enable its DONE and ERR interrupts.
    ///  3. Set the global master enable.
    ///  4. Clear descriptor memory, signals and statistics.
    pub fn init(&self) -> Result<(), DmaInitError> {
        let mut hw = self.hw.borrow_mut();
        hw.reset();
        // The model is ready as soon as the reset returns; real hardware would poll the status register with a timeout here.
        if hw.global_status & GST_READY == 0 {
            return Err(DmaInitError); // controller never came up
        }
        for ch in 0..DMA_NUM_CHANNELS {
            hw.reset_channel(ch);
            hw.ch[ch].irq_enable = IRQ_DONE | IRQ_ERR;
            self.chain[ch].borrow_mut().clear();
            self.start[ch].reset();
            self.irq[ch].reset();
        }
        hw.global_ctrl = 1;
        *self.stats.borrow_mut() = DmaStats::default();
        Ok(())
    }

    /// Run a scatter-gather transfer on channel `ch` and wait for its
    /// completion interrupt.  Concurrent callers queue up in FIFO order.
    pub async fn transfer(
        &self,
        ch: usize,
        descs: &[DmaDesc],
    ) -> Result<(), DmaError> {
        let _turn = self.lock[ch].lock().await; // wait in the channel queue

        {
            // descriptors into descriptor memory; a chain longer than the memory is refused
            let mut c = self.chain[ch].borrow_mut();
            c.clear();
            for &d in descs {
                c.push(d);
            }
            if c.overflowed() {
                return Err(DmaError);
            }
        }
        let started = self.hw.borrow_mut().write_ctrl(ch, CTRL_ENABLE | CTRL_START);
        if !started {
            return Err(DmaError);
        }
        self.start[ch].signal(());
        self.irq[ch].wait().await; // sleep until the completion interrupt

        // --- interrupt service routine: acknowledge, read the result ---
        let irq = {
            let mut hw = self.hw.borrow_mut();
            let v = hw.ch[ch].irq_status;
            hw.clear_irq(ch, v);
            v
        };
        let err = irq & IRQ_ERR != 0;
        let bytes: u64 = self.chain[ch].borrow().iter().map(|d| u64::from(d.len)).sum();
        let mut st = self.stats.borrow_mut();
        st.xfers += 1;
        if err {
            st.errors += 1;
            Err(DmaError)
        } else {
            st.bytes += bytes;
            Ok(())
        }
    }

    /// The engine task for channel `ch` (simulated hardware): waits for
    /// START, copies the chain, raises the IRQ.
    pub async fn engine(
        &self,
        mem: &RefCell<BusMemory>,
        ch: usize,
    ) -> Infallible {
        loop {
            self.start[ch].wait().await;
            {
                let mut hw = self.hw.borrow_mut();
                let mut chain = self.chain[ch].borrow_mut();
                let mut m = mem.borrow_mut();
                let mut copier = self.copier.borrow_mut();
                hw.engine_run(ch, &mut chain[..], &mut m, &mut **copier);
            }
            let raised = self.hw.borrow_mut().chain_complete(ch);
            if raised {
                self.irq[ch].signal(());
            }
        }
    }
}
