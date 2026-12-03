//! vfio-user host transport (feature `vfio-user`, Linux): the controller as a PCI NVMe device of a QEMU guest.
//!
//! QEMU 10.1 and later has a vfio-user client: `-device '{"driver":"vfio-user-pci","socket":{"type":"unix","path":"nvme.sock"}}'`
//! makes the guest see a PCI function whose config space, BARs, interrupts and DMA are served by another process over a UNIX
//! socket.  The guest's stock `nvme` driver binds to it.  This module is that process's device side (see `docs/VFIO_USER.md`):
//!
//! * The protocol is the rust-vmm [`vfio_user`] crate's server.  It blocks, serving one client at a time, so it runs on a thread of its
//!   own ([`VfioUserServer::start`]) with a small backend that only queues work and keeps tables.
//! * The device logic is the PCIem transport's [`PciemBridge`](crate::pciem::PciemBridge): config and BAR accesses, the NVMe queue
//!   engine (SQE fetch, PRP / SGL, CQE posting) and interrupts.  [`VfioUserDev`] is its [`PciemDevice`] on the executor's side.
//!
//! | vfio-user | here |
//! |---|---|
//! | region 7 (config space, 4 KiB) | `CfgRead` / `CfgWrite` events, one per dword |
//! | regions 0, 2, 4 (BAR0 registers + doorbells, BAR2 CMB, BAR4 PMR) | `MmioRead` / `MmioWrite` events, aligned pieces of at most 8 bytes |
//! | `DMA_MAP` with a file descriptor | the guest memory is mapped into this process; `dma_read` / `dma_write` copy through the mapping |
//! | `SET_IRQS` (MSI-X, one eventfd per vector) | `inject_irq(v)` writes 1 to vector `v`'s eventfd |
//! | `DEVICE_RESET`, client gone | a `Reset` event (function level reset of the model) |
//!
//! A read waits on the bridge's answer (the server thread blocks; [`READ_TIMEOUT`] turns a lost answer into all ones); a write is
//! acknowledged as soon as it is queued, and the queue keeps the order of the accesses.  **Guest memory must be shareable**: the crate's
//! server cannot send DMA_READ / DMA_WRITE messages, so a `DMA_MAP` without a file descriptor leaves that memory out of reach (QEMU:
//! `-object memory-backend-memfd,id=m,size=..,share=on -machine memory-backend=m`).  [`VfioUserStats::unmapped`] counts such maps.
//!
//! QEMU emulates the MSI-X table itself (it reads the capability from config space and traps the table and PBA in BAR0), so the
//! model's table is not used; vectors are delivered by eventfd whatever the model's MSI-X state is.

use std::collections::{HashMap, VecDeque};
use std::fs::File;
use std::io::Write;
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, RwLock};
use std::time::Duration;
use std::vec::Vec;
use std::{eprintln, format};

use vfio_bindings::bindings::vfio::{
    vfio_region_info, VFIO_IRQ_INFO_EVENTFD, VFIO_IRQ_SET_ACTION_TRIGGER, VFIO_IRQ_SET_DATA_EVENTFD, VFIO_IRQ_SET_DATA_NONE,
    VFIO_PCI_CONFIG_REGION_INDEX, VFIO_PCI_MSIX_IRQ_INDEX, VFIO_PCI_NUM_IRQS, VFIO_PCI_NUM_REGIONS, VFIO_REGION_INFO_FLAG_READ,
    VFIO_REGION_INFO_FLAG_WRITE,
};
use vfio_user::{DmaMapFlags, DmaUnmapFlags, IrqInfo, Server, ServerBackend, ServerRegion};

use crate::pciem::{bars, EventKind, PciemDevice, PciemEvent};

/// Bytes of config space the guest sees (PCI Express: extended capabilities from 100h).
pub const CONFIG_SIZE: u64 = 4096;
/// How long a region read waits for the bridge before it answers all ones.
pub const READ_TIMEOUT: Duration = Duration::from_secs(5);

/// What the server has seen (shared with the device side).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VfioUserStats {
    pub connections: u64,
    pub region_reads: u64,
    pub region_writes: u64,
    pub read_timeouts: u64,
    pub dma_maps: u64,
    /// `DMA_MAP`s without a file descriptor (guest memory that is not shared): unreachable here.
    pub unmapped: u64,
    pub dma_unmaps: u64,
    pub irqs_set: u64,
    pub irqs_raised: u64,
    pub resets: u64,
}

/// A region of guest memory mapped into this process.
struct Map {
    iova: u64,
    len: u64,
    ptr: usize,
    /// Mapped with PROT_WRITE: a store into a read-only mapping would kill the process, so writes check this first.
    writable: bool,
}

/// What a guest memory access does with the bytes.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Access {
    Read,
    Write,
}

impl Drop for Map {
    fn drop(&mut self) {
        // SAFETY: `ptr`/`len` are exactly what mmap returned; no reference into the mapping outlives the table entry (copies are done under
        // the table's read lock, and entries are removed under its write lock).
        unsafe { libc::munmap(self.ptr as *mut libc::c_void, self.len as usize) };
    }
}

struct Shared {
    events: Mutex<VecDeque<PciemEvent>>,
    replies: Mutex<HashMap<u64, u64>>,
    answered: Condvar,
    seq: AtomicU64,
    maps: RwLock<Vec<Map>>,
    /// MSI-X vector -> eventfd.
    irqs: Mutex<Vec<Option<File>>>,
    stats: Mutex<VfioUserStats>,
    /// An eventfd written with each event: the bridge waits on it instead of polling the queue ([`PciemDevice::ready_fd`]).
    doorbell: File,
}

/// A non-blocking eventfd.
fn eventfd() -> std::io::Result<File> {
    // SAFETY: plain syscall; the descriptor is checked and owned by the File from here on.
    let fd = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) };
    if fd < 0 {
        return Err(std::io::Error::last_os_error());
    }
    // SAFETY: `fd` is a fresh descriptor nothing else owns.
    Ok(unsafe { <File as std::os::fd::FromRawFd>::from_raw_fd(fd) })
}

impl Shared {
    fn stats(&self) -> VfioUserStats {
        *self.stats.lock().expect("lock poisoned")
    }

    fn bump(&self, f: impl FnOnce(&mut VfioUserStats)) {
        f(&mut self.stats.lock().expect("lock poisoned"));
    }

    fn push(&self, kind: EventKind, bar: u32, offset: u64, size: u32, data: u64) -> u64 {
        let seq = self.seq.fetch_add(1, Ordering::Relaxed);
        self.events.lock().expect("lock poisoned").push_back(PciemEvent { seq, kind, bar, offset, size, data });
        let _ = (&self.doorbell).write(&1u64.to_ne_bytes()); // wake the bridge (a full counter is still readable: nothing lost)
        seq
    }

    fn wait(&self, seq: u64) -> Option<u64> {
        let mut r = self.replies.lock().expect("lock poisoned");
        let deadline = std::time::Instant::now() + READ_TIMEOUT;
        loop {
            if let Some(v) = r.remove(&seq) {
                return Some(v);
            }
            let left = deadline.checked_duration_since(std::time::Instant::now())?;
            r = self.answered.wait_timeout(r, left).expect("lock poisoned").0;
        }
    }

    /// Run `f` on the host bytes of `[iova, iova + len)`, which may span several mappings.  `false` if any of it is not mapped.
    /// A write is refused (nothing is copied) if any of the range is mapped read-only.
    fn with_guest(&self, iova: u64, len: usize, access: Access, mut f: impl FnMut(*mut u8, usize, usize)) -> bool {
        let maps = self.maps.read().expect("lock poisoned");
        // check the whole range first, so a refused access copies nothing
        let ok = spans(&maps, iova, len).all(|s| s.is_some_and(|(m, ..)| access == Access::Read || m.writable));
        if ok {
            for (m, a, done, n) in spans(&maps, iova, len).flatten() {
                f((m.ptr + (a - m.iova) as usize) as *mut u8, done, n);
            }
        }
        ok
    }

    fn forget_client(&self) {
        self.maps.write().expect("lock poisoned").clear();
        self.irqs.lock().expect("lock poisoned").clear();
    }
}

/// The mappings `[iova, iova + len)` falls in, in order: (map, guest address, offset into the range, bytes); `None` for a part that is not
/// mapped (and nothing after it).
fn spans(maps: &[Map], iova: u64, len: usize) -> impl Iterator<Item = Option<(&Map, u64, usize, usize)>> {
    let mut done = 0usize;
    core::iter::from_fn(move || {
        if done >= len {
            return None;
        }
        // guest addresses and lengths come from the guest and the client: an access that would wrap past u64::MAX is a gap, as is one
        // that is not mapped
        let Some(a) = iova.checked_add(done as u64) else {
            done = len;
            return Some(None);
        };
        let Some(m) = maps.iter().find(|m| a >= m.iova && a - m.iova < m.len) else {
            done = len; // stop after reporting the gap
            return Some(None);
        };
        let n = usize::try_from(m.len - (a - m.iova)).unwrap_or(usize::MAX).min(len - done);
        let at = done;
        done += n;
        Some(Some((m, a, at, n)))
    })
}

/// Splits an access into the pieces the bridge takes: naturally aligned, at most 8 bytes (4 in config space).
fn pieces(offset: u64, len: usize, max: usize) -> impl Iterator<Item = (u64, usize)> {
    let mut at = 0usize;
    core::iter::from_fn(move || {
        if at >= len {
            return None;
        }
        let o = offset + at as u64;
        let mut n = max;
        while n > 1 && (o % n as u64 != 0 || n > len - at) {
            n /= 2;
        }
        at += n;
        Some((o, n))
    })
}

/// The server thread's backend: turns requests into events and keeps the DMA and interrupt tables.
struct Backend {
    sh: Arc<Shared>,
    /// The model's BARs (region numbers).
    bars: Vec<u32>,
}

impl Backend {
    /// The event kind, BAR and largest piece for an access to `region`; `None` for a region the model does not have.
    fn target(&self, region: u32, access: Access) -> Option<(EventKind, u32, usize)> {
        let write = access == Access::Write;
        if region == VFIO_PCI_CONFIG_REGION_INDEX {
            Some((if write { EventKind::CfgWrite } else { EventKind::CfgRead }, 0, 4))
        } else if self.bars.contains(&region) {
            Some((if write { EventKind::MmioWrite } else { EventKind::MmioRead }, region, 8))
        } else {
            None
        }
    }
}

impl ServerBackend for Backend {
    fn region_read(&mut self, region: u32, offset: u64, data: &mut [u8]) -> Result<(), std::io::Error> {
        self.sh.bump(|s| s.region_reads += 1);
        let Some((kind, bar, max)) = self.target(region, Access::Read) else {
            data.fill(0xFF);
            return Ok(());
        };
        // every piece is queued before the first answer is waited for: the bridge answers them in one go
        let reads: Vec<(u64, u64, usize)> = pieces(offset, data.len(), max).map(|(o, n)| (self.sh.push(kind, bar, o, n as u32, 0), o, n)).collect();
        for (seq, o, n) in reads {
            let v = self.sh.wait(seq).unwrap_or_else(|| {
                self.sh.bump(|s| s.read_timeouts += 1);
                u64::MAX
            });
            let at = (o - offset) as usize;
            data[at..at + n].copy_from_slice(&v.to_le_bytes()[..n]);
        }
        Ok(())
    }

    fn region_write(&mut self, region: u32, offset: u64, data: &[u8]) -> Result<(), std::io::Error> {
        self.sh.bump(|s| s.region_writes += 1);
        let Some((kind, bar, max)) = self.target(region, Access::Write) else { return Ok(()) };
        for (o, n) in pieces(offset, data.len(), max) {
            let at = (o - offset) as usize;
            let mut v = [0u8; 8];
            v[..n].copy_from_slice(&data[at..at + n]);
            self.sh.push(kind, bar, o, n as u32, u64::from_le_bytes(v));
        }
        Ok(())
    }

    fn dma_map(&mut self, flags: DmaMapFlags, offset: u64, address: u64, size: u64, fd: Option<File>) -> Result<(), std::io::Error> {
        let Some(fd) = fd else {
            // memory the client would have to serve with DMA_READ / DMA_WRITE messages, which this server cannot send
            self.sh.bump(|s| s.unmapped += 1);
            return Ok(());
        };
        let mut prot = 0;
        if flags.contains(DmaMapFlags::READ) {
            prot |= libc::PROT_READ;
        }
        if flags.contains(DmaMapFlags::WRITE) {
            prot |= libc::PROT_WRITE;
        }
        // The mapping must lie inside the file: a page past its end raises SIGBUS on access, which would kill the server.  (A client that
        // shrinks the file afterwards can still do that: the client is trusted that far, as it is by QEMU's own vfio-user servers.)
        let (Ok(len), Ok(off)) = (usize::try_from(size), libc::off_t::try_from(offset)) else {
            return Err(std::io::Error::from(std::io::ErrorKind::InvalidInput));
        };
        let in_file = || offset.checked_add(size).is_some_and(|end| fd.metadata().is_ok_and(|m| end <= m.len()));
        if len == 0 || address.checked_add(size).is_none() || !in_file() {
            return Err(std::io::Error::from(std::io::ErrorKind::InvalidInput));
        }
        // SAFETY: a fresh shared mapping of the client's file, inside the file; nothing else in this process refers to the range.
        let p = unsafe { libc::mmap(core::ptr::null_mut(), len, prot, libc::MAP_SHARED, fd.as_raw_fd(), off) };
        if p == libc::MAP_FAILED {
            return Err(std::io::Error::last_os_error());
        }
        let writable = prot & libc::PROT_WRITE != 0;
        self.sh.maps.write().expect("lock poisoned").push(Map { iova: address, len: size, ptr: p as usize, writable });
        self.sh.bump(|s| s.dma_maps += 1);
        Ok(())
    }

    fn dma_unmap(&mut self, _flags: DmaUnmapFlags, address: u64, size: u64) -> Result<(), std::io::Error> {
        self.sh.maps.write().expect("lock poisoned").retain(|m| m.iova.saturating_add(m.len) <= address || m.iova >= address.saturating_add(size));
        self.sh.bump(|s| s.dma_unmaps += 1);
        Ok(())
    }

    fn reset(&mut self) -> Result<(), std::io::Error> {
        self.sh.push(EventKind::Reset, 0, 0, 0, 0);
        self.sh.bump(|s| s.resets += 1);
        Ok(())
    }

    fn set_irqs(&mut self, index: u32, flags: u32, start: u32, count: u32, fds: Vec<File>) -> Result<(), std::io::Error> {
        if index != VFIO_PCI_MSIX_IRQ_INDEX {
            return Ok(()); // only MSI-X is offered
        }
        self.sh.bump(|s| s.irqs_set += 1);
        let mut t = self.sh.irqs.lock().expect("lock poisoned");
        if flags & VFIO_IRQ_SET_DATA_EVENTFD != 0 && flags & VFIO_IRQ_SET_ACTION_TRIGGER != 0 {
            let end = (start + count) as usize;
            if t.len() < end {
                t.resize_with(end, || None);
            }
            let mut fds = fds.into_iter();
            for v in start as usize..end {
                t[v] = fds.next();
            }
        } else if flags & VFIO_IRQ_SET_DATA_NONE != 0 && count == 0 {
            t.clear(); // all vectors of the index off
        }
        Ok(())
    }
}

/// The vfio-user server: a socket and the thread serving it.
#[derive(Debug)]
pub struct VfioUserServer {
    path: PathBuf,
}

impl VfioUserServer {
    /// Listen on `path` (a stale socket file is replaced) and serve clients one after the other on a new thread.  Returns the device
    /// the bridge drives: `PciemBridge::new(&ssd, dev)` and run it on the executor.
    pub fn start(path: impl AsRef<Path>) -> std::io::Result<(VfioUserServer, VfioUserDev)> {
        let path = path.as_ref().to_path_buf();
        let _ = std::fs::remove_file(&path);
        let server = Server::new(&path, true, irqs(), regions()).map_err(|e| std::io::Error::other(format!("{e}")))?;
        let sh = Arc::new(Shared {
            events: Mutex::new(VecDeque::new()),
            replies: Mutex::new(HashMap::new()),
            answered: Condvar::new(),
            seq: AtomicU64::new(1),
            maps: RwLock::new(Vec::new()),
            irqs: Mutex::new(Vec::new()),
            stats: Mutex::new(VfioUserStats::default()),
            doorbell: eventfd()?,
        });
        let s2 = sh.clone();
        std::thread::Builder::new().name("vfio-user".into()).spawn(move || {
            let mut be = Backend { sh: s2.clone(), bars: bars().iter().map(|b| b.index).collect() };
            loop {
                if let Err(e) = server.run(&mut be) {
                    eprintln!("vfio-user: {e}");
                }
                // the client is gone (or failed): its memory and interrupts with it; the next one finds a freshly reset function
                s2.forget_client();
                s2.push(EventKind::Reset, 0, 0, 0, 0);
                s2.bump(|s| s.connections += 1);
            }
        })?;
        Ok((VfioUserServer { path }, VfioUserDev { sh }))
    }

    pub fn path(&self) -> &Path {
        &self.path
    }
}

/// The bridge's side of the server.
pub struct VfioUserDev {
    sh: Arc<Shared>,
}

impl core::fmt::Debug for VfioUserDev {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("VfioUserDev").finish_non_exhaustive() // the shared guest mappings and queues: not printable
    }
}

impl VfioUserDev {
    pub fn stats(&self) -> VfioUserStats {
        self.sh.stats()
    }
    /// A handle for reading the statistics from another task or thread.
    pub fn stats_handle(&self) -> VfioUserStatsHandle {
        VfioUserStatsHandle(self.sh.clone())
    }
}

/// See [`VfioUserDev::stats_handle`].
#[derive(Clone)]
pub struct VfioUserStatsHandle(Arc<Shared>);

impl core::fmt::Debug for VfioUserStatsHandle {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("VfioUserStatsHandle").finish_non_exhaustive() // the shared guest mappings and queues: not printable
    }
}

impl VfioUserStatsHandle {
    pub fn get(&self) -> VfioUserStats {
        self.0.stats()
    }
}

impl PciemDevice for VfioUserDev {
    fn poll_event(&mut self) -> Option<PciemEvent> {
        if let Some(e) = self.sh.events.lock().expect("lock poisoned").pop_front() {
            return Some(e);
        }
        // empty: clear the doorbell, then look again (an event pushed in between is taken now, one pushed after rings it again)
        let _ = std::io::Read::read(&mut (&self.sh.doorbell), &mut [0u8; 8]);
        self.sh.events.lock().expect("lock poisoned").pop_front()
    }

    fn ready_fd(&self) -> Option<i32> {
        Some(self.sh.doorbell.as_raw_fd())
    }

    fn respond(&mut self, seq: u64, data: u64, _status: i32) {
        self.sh.replies.lock().expect("lock poisoned").insert(seq, data);
        self.sh.answered.notify_all();
    }

    fn inject_irq(&mut self, vector: u32) {
        let t = self.sh.irqs.lock().expect("lock poisoned");
        if let Some(Some(f)) = t.get(vector as usize) {
            let _ = (&*f).write_all(&1u64.to_ne_bytes());
            drop(t);
            self.sh.bump(|s| s.irqs_raised += 1);
        }
    }

    fn dma_read(&mut self, iova: u64, buf: &mut [u8]) -> bool {
        // SAFETY: `with_guest` hands out ranges inside live mappings (held by the read lock for the duration).  The guest may write the
        // same memory meanwhile (it is shared with another process): the bytes read are then whatever it wrote, as with real DMA; the
        // copy never goes through a Rust reference to the guest memory, only raw pointers.
        self.sh.with_guest(iova, buf.len(), Access::Read, |p, at, n| unsafe { core::ptr::copy_nonoverlapping(p, buf[at..at + n].as_mut_ptr(), n) })
    }

    fn dma_write(&mut self, iova: u64, data: &[u8]) -> bool {
        // SAFETY: as in `dma_read`; `with_guest` hands out only writable mappings for a write (a read-only one fails the transfer, as an
        // unmapped address does).
        self.sh.with_guest(iova, data.len(), Access::Write, |p, at, n| unsafe { core::ptr::copy_nonoverlapping(data[at..at + n].as_ptr(), p, n) })
    }
}

fn regions() -> Vec<ServerRegion> {
    (0..VFIO_PCI_NUM_REGIONS)
        .map(|index| {
            let mut r = vfio_region_info { argsz: core::mem::size_of::<vfio_region_info>() as u32, index, ..Default::default() };
            let size = if index == VFIO_PCI_CONFIG_REGION_INDEX { Some(CONFIG_SIZE) } else { bars().iter().find(|b| b.index == index).map(|b| b.size) };
            if let Some(size) = size {
                r.size = size;
                r.flags = VFIO_REGION_INFO_FLAG_READ | VFIO_REGION_INFO_FLAG_WRITE;
            }
            ServerRegion { region_info: r, sparse_areas: Vec::new(), mmap_fd: None }
        })
        .collect()
}

fn irqs() -> Vec<IrqInfo> {
    (0..VFIO_PCI_NUM_IRQS)
        .map(|index| {
            let msix = index == VFIO_PCI_MSIX_IRQ_INDEX;
            IrqInfo { index, count: if msix { crate::msix::NVEC as u32 } else { 0 }, flags: if msix { VFIO_IRQ_INFO_EVENTFD } else { 0 } }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::pieces;
    use std::vec::Vec;

    #[test]
    fn accesses_split_into_aligned_pieces() {
        let v: Vec<_> = pieces(0x1001, 13, 8).collect();
        assert_eq!(v, [(0x1001, 1), (0x1002, 2), (0x1004, 4), (0x1008, 4), (0x100C, 2)]);
        assert_eq!(pieces(0, 16, 4).collect::<Vec<_>>(), [(0, 4), (4, 4), (8, 4), (12, 4)]);
        assert_eq!(pieces(8, 8, 8).collect::<Vec<_>>(), [(8, 8)]);
    }

    /// Guest addresses come from the guest: one that runs past the end of a mapping, or wraps past `u64::MAX`, is a gap (the access is
    /// refused), never a jump to some other mapping.
    #[test]
    fn spans_stop_at_a_gap_and_never_wrap() {
        use super::{spans, Map};
        // no real memory behind these: `spans` only does the arithmetic (`ptr` 0 is never unmapped: forget the maps, don't drop them)
        let maps = std::mem::ManuallyDrop::new(std::vec![Map { iova: 0, len: 0x1000, ptr: 0, writable: true }, Map { iova: u64::MAX - 0xFFF, len: 0x1000, ptr: 0, writable: true }]);
        let v: Vec<_> = spans(&maps, 0x800, 0x400).map(|s| s.map(|(m, a, at, n)| (m.iova, a, at, n))).collect();
        assert_eq!(v, [Some((0, 0x800, 0, 0x400))]);
        let v: Vec<_> = spans(&maps, 0xC00, 0x800).map(|s| s.map(|(_, a, at, n)| (a, at, n))).collect();
        assert_eq!(v, [Some((0xC00, 0, 0x400)), None], "past the end of the mapping: a gap");
        let v: Vec<_> = spans(&maps, u64::MAX - 0x7FF, 0x1000).map(|s| s.map(|(_, a, at, n)| (a, at, n))).collect();
        assert_eq!(v, [Some((u64::MAX - 0x7FF, 0, 0x800)), None], "wrapping past u64::MAX is a gap, not address 0");
    }
}
