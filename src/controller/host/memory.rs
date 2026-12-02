//! Host memory: a bump allocator over the simulated system memory, and access to it.

use alloc::vec::Vec;

use crate::config::*;
use crate::system::Ssd;



impl Ssd {
    // ---- host memory ---------------------------------------------------------

    /// Bump-allocate a page-aligned host buffer; returns its bus address.
    pub fn host_alloc(&self, bytes: usize) -> u64 {
        let off = (self.host.alloc_off.get() + 4095) & !4095usize;
        assert!(off + bytes <= HOST_MEM_SIZE, "host memory exhausted");
        self.host.alloc_off.set(off + bytes);
        HOST_MEM_BASE + off as u64
    }

    #[cfg_attr(not(feature = "shell"), allow(dead_code))]
    /// Bytes of host memory not yet handed out (after page alignment).
    pub(crate) fn host_alloc_left(&self) -> usize {
        HOST_MEM_SIZE.saturating_sub((self.host.alloc_off.get() + 4095) & !4095usize)
    }

    pub fn host_alloc_reset(&self) {
        self.host.alloc_off.set(0);
    }

    /// Run `f` on the host memory at a bus address (CPU view).
    pub fn host_with<R>(&self, addr: u64, len: usize, f: impl FnOnce(&mut [u8]) -> R) -> R {
        let o = (addr - HOST_MEM_BASE) as usize;
        let mut m = self.mem.borrow_mut();
        f(&mut m.host[o..o + len])
    }

    pub fn host_fill(&self, addr: u64, len: usize, byte: u8) {
        self.host_with(addr, len, |s| s.fill(byte));
    }

    pub fn host_copy_in(&self, addr: u64, data: &[u8]) {
        self.host_with(addr, data.len(), |s| s.copy_from_slice(data));
    }

    /// Copy host memory at `addr` into `out` (no allocation).
    pub fn host_copy_out_into(&self, addr: u64, out: &mut [u8]) {
        self.host_with(addr, out.len(), |s| out.copy_from_slice(s));
    }

    pub fn host_copy_out(&self, addr: u64, len: usize) -> Vec<u8> {
        self.host_with(addr, len, |s| s.to_vec())
    }
}
