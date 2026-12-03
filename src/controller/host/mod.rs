//! Host-side driver / test bench API: "system memory" allocation, command
//! submission, completion waiting.
//!
//! Submitting a command pushes an entry into the firmware's SQ channel (the
//! doorbell).  Completion is a per-command-id `Signal` (the "interrupt"), so
//! any number of host tasks can have commands in flight at once; there is no
//! shared CQ to steal entries from.

use core::cell::{Cell, RefCell};

use embassy_sync::signal::Signal;

use crate::config::*;
use crate::fw::Rm;
use crate::types::*;

/// Host driver state (not the drive's).
pub struct HostState {
    alloc_off: Cell<usize>,
    cid_used: RefCell<[bool; QUEUE_DEPTH]>,
    outstanding: Cell<usize>,
    last_lat: Cell<u64>,
    /// FUSE bits the next submitted command carries (set by the fused-pair helpers, taken by `submit_sqe_x`).
    next_fuse: Cell<u8>,
    cpl: [Signal<Rm, Cqe>; QUEUE_DEPTH], // completion "interrupts", one per cid
}

impl core::fmt::Debug for HostState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("HostState").finish_non_exhaustive()
    }
}

impl Default for HostState {
    fn default() -> Self {
        Self::new()
    }
}

impl HostState {
    #[must_use]
    pub fn new() -> Self {
        Self {
            alloc_off: Cell::new(0),
            cid_used: RefCell::new([false; QUEUE_DEPTH]),
            outstanding: Cell::new(0),
            last_lat: Cell::new(0),
            next_fuse: Cell::new(0),
            cpl: core::array::from_fn(|_| Signal::new()),
        }
    }

    pub fn outstanding(&self) -> usize {
        self.outstanding.get()
    }

    /// Firmware -> host: raise the completion for a command.
    pub(crate) fn complete(&self, cqe: Cqe) {
        self.cpl[cqe.cid as usize].signal(cqe);
    }
}

mod io;
mod memory;
mod submit;
