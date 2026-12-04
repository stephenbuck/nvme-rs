//! Types shared by host driver and controller firmware.
//!
//! The NVMe-style queue pair of the C/std versions is now: SQ = an Embassy
//! `Channel<Sqe>` into the dispatcher task, CQ = one `Signal<Cqe>` per command
//! id (the "interrupt").  The phase-bit protocol is therefore not needed.

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Op {
    Read,
    Write,
    Flush,
    Trim,
    /// Dataset Management (09h): up to 256 ranges in the data buffer, CDW10 = NR (0's based), CDW11 bit 2 = deallocate.
    Dsm,
    /// Computational Programs command set (CSI 04h): Execute Program.
    Execute,
    /// Subsystem Local Memory command set (CSI 03h).
    MemRead,
    MemWrite,
    MemFill,
    MemCopy,
    /// Key Value command set (CSI 01h).
    KvStore,
    KvRetrieve,
    KvDelete,
    KvExist,
    KvList,
    /// Zoned Namespace command set (CSI 02h).
    ZoneAppend,
    ZoneSend,
    ZoneRecv,
    /// Vendor specific NVM I/O command (opcode 80h-FFh in the low byte of `Sqe::cdw[0]`).
    VendorIo,
    /// More NVM command set I/O commands (see `nvmcmd.rs`).
    WriteUncorrectable,
    Compare,
    WriteZeroes,
    Verify,
    Copy,
    /// Reservation Register / Report / Acquire / Release (feature `rsv`, see `rsv.rs`); the command dwords are in `cdw`.
    RsvRegister,
    RsvReport,
    RsvAcquire,
    RsvRelease,
    /// I/O Management Receive / Send (opcodes 12h / 1Dh, feature `fdp`); the command dwords are in `cdw`.
    IoMgmtRecv,
    IoMgmtSend,
}

impl Op {
    /// Does this I/O command write user data (for the Sanitize Status log's Namespace Data Erased bit)?
    #[must_use]
    pub const fn writes_user_data(self) -> bool {
        matches!(
            self,
            Op::Write | Op::WriteZeroes | Op::WriteUncorrectable | Op::Copy | Op::ZoneAppend | Op::KvStore | Op::KvDelete | Op::MemWrite | Op::MemFill | Op::MemCopy
                | Op::Execute
        )
    }
}

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Status {
    Success,
    /// Bad LBA range / length.
    InvalidField,
    /// Uncorrectable ECC error.
    MediaError,
    /// Bus error during a data transfer.
    DmaError,
    /// Out of free flash.
    NoSpace,
    /// A sanitize operation is running; media commands are rejected (NVMe SC 1Dh).
    SanitizeInProgress,
    /// Any other NVMe status (command-set specific codes of the computational
    /// command sets, namespace errors, ...).
    Other(crate::nvme::NvmeStatus),
}

/// Submission queue entry.
///
/// `repr(C)` keeps the declaration order, so the fields are declared largest first: no padding, the same 112 bytes the compiler's own
/// reordering gave.  (Declared in wire-field order the struct grew by padding, which pushed a test over its 2 MiB thread stack.)
#[derive(Clone, Copy, Debug)]
#[repr(C)]
pub struct Sqe {
    pub lba: u64,
    /// PRP1 (`prp == true`), or the bus address of a contiguous host data buffer.
    pub host_addr: u64,
    /// PRP2 (only if `prp`).
    pub prp2: u64,
    /// Emulator extension: host timestamp for latency measurement.
    pub submit_ns: u64,
    /// Raw command dwords (index = dword number) for the computational command
    /// sets, which do not fit `lba` / `nblocks`: CDW2-4 and CDW10-15.
    pub cdw: [u32; 16],
    /// Number of 4 KiB logical blocks.
    pub nblocks: u32,
    /// Namespace the command addresses (1 = NVM, 2 = Compute, 3 = SLM).
    pub nsid: u32,
    /// Command id, echoed in the completion.
    pub cid: u16,
    /// I/O submission queue the command came in on (1..=MAX_IO_QUEUES).
    pub qid: u16,
    pub op: Op,
    /// `true`: `host_addr` / `prp2` are PRP1 / PRP2 (see `prp.rs`); `false`: flat contiguous buffer.
    pub prp: bool,
    /// `true`: SGL1 is carried in `host_addr` / `prp2` (see `sgl.rs`); `prp` is then `false`.
    pub sgl: bool,
    /// CDW0 FUSE: 0 = normal, 1 = first command of a fused pair, 2 = second.
    pub fuse: u8,
}

/// Completion entry (`repr(C)`, largest field first).
#[derive(Clone, Copy, Debug)]
#[repr(C)]
pub struct Cqe {
    /// Emulator extension: submit -> completion latency.
    pub latency_ns: u64,
    /// Command specific result (CQE DW0-1): Execute Program's return value (RVAL).
    pub result: u64,
    pub status: Status,
    pub cid: u16,
}

/// Handle for a submitted command; pass to `Ssd::wait`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket(pub u16);

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum HostError {
    /// SQ full: `QUEUE_DEPTH - 1` commands already outstanding.
    QueueFull,
    /// The I/O queue does not exist (never created, or deleted by an admin command).
    NoSuchQueue,
    /// The controller is not enabled / not ready / shutting down (see `regs.rs`).
    NotReady,
}

impl core::fmt::Display for HostError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            HostError::QueueFull => f.write_str("submission queue full"),
            HostError::NoSuchQueue => f.write_str("no such I/O queue"),
            HostError::NotReady => f.write_str("controller not ready"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for HostError {}

/// A bounded vector on the stack: at most `N` elements, no heap.  `push` returns `false` when full.
#[derive(Clone, Copy, Debug)]
pub struct SmallVec<T: Copy + Default, const N: usize> {
    n: usize,
    a: [T; N],
}

impl<T: Copy + Default, const N: usize> SmallVec<T, N> {
    #[must_use]
    pub fn new() -> Self {
        SmallVec { n: 0, a: [T::default(); N] }
    }
    pub fn push(&mut self, v: T) -> bool {
        if self.n == N {
            return false;
        }
        self.a[self.n] = v;
        self.n += 1;
        true
    }
}

impl<T: Copy + Default, const N: usize> SmallVec<T, N> {
    /// Remove element `i`, shifting the rest down.
    pub fn remove(&mut self, i: usize) -> T {
        let v = self.a[i];
        self.a.copy_within(i + 1..self.n, i);
        self.n -= 1;
        v
    }
    pub fn clear(&mut self) {
        self.n = 0;
    }
    /// Keep the elements for which `f` is true.
    pub fn retain(&mut self, mut f: impl FnMut(&T) -> bool) {
        let mut k = 0;
        for i in 0..self.n {
            if f(&self.a[i]) {
                self.a[k] = self.a[i];
                k += 1;
            }
        }
        self.n = k;
    }
}

impl<T: Copy + Default + PartialEq, const N: usize> PartialEq for SmallVec<T, N> {
    fn eq(&self, o: &Self) -> bool {
        **self == **o
    }
}

impl<T: Copy + Default + Eq, const N: usize> Eq for SmallVec<T, N> {}

impl<T: Copy + Default, const N: usize> core::ops::DerefMut for SmallVec<T, N> {
    fn deref_mut(&mut self) -> &mut [T] {
        &mut self.a[..self.n]
    }
}

impl<T: Copy + Default, const N: usize> Default for SmallVec<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Copy + Default, const N: usize> core::ops::Deref for SmallVec<T, N> {
    type Target = [T];
    fn deref(&self) -> &[T] {
        &self.a[..self.n]
    }
}

impl<'a, T: Copy + Default, const N: usize> IntoIterator for &'a SmallVec<T, N> {
    type Item = &'a T;
    type IntoIter = core::slice::Iter<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        self.a[..self.n].iter()
    }
}


// ---- zeroizing --------------------------------------------------------------------------------------------------

/// Overwrite `b` with zeros in a way the optimizer may not drop (the buffer is about to be freed or reused).
pub fn wipe(b: &mut [u8]) {
    for x in b.iter_mut() {
        // SAFETY: `x` is a valid, aligned, exclusive reference.
        unsafe { core::ptr::write_volatile(x, 0) };
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

/// Something that holds secret bytes and can clear them.
pub trait Wipe {
    fn wipe(&mut self);
}

impl Wipe for alloc::vec::Vec<u8> {
    fn wipe(&mut self) {
        wipe(self.as_mut_slice());
    }
}

/// Clears the value when it goes out of scope (including early returns).
#[derive(Debug)]
pub struct Wiped<T: Wipe>(pub T);

impl<T: Wipe> core::ops::Deref for Wiped<T> {
    type Target = T;
    fn deref(&self) -> &T {
        &self.0
    }
}
impl<T: Wipe> core::ops::DerefMut for Wiped<T> {
    fn deref_mut(&mut self) -> &mut T {
        &mut self.0
    }
}
impl<T: Wipe> Drop for Wiped<T> {
    fn drop(&mut self) {
        self.0.wipe();
    }
}
