//! NVMe over Fabrics: the shared Fabrics commands and connection port (`tcp` or `rdma`), NVMe/TCP (`tcp`), NVMe/RDMA (`rdma`).

#[cfg(any(feature = "tcp", feature = "rdma"))]
pub mod fabrics;
#[cfg(any(feature = "tcp", feature = "rdma"))]
pub mod port;
#[cfg(feature = "tcp")]
pub mod nvmetcp;
#[cfg(feature = "tcp")]
pub mod discovery;
#[cfg(feature = "tcp")]
pub mod auth;
#[cfg(all(feature = "tcp", feature = "std"))]
pub mod net;
#[cfg(feature = "rdma")]
pub mod nvmerdma;

// ---- connection tables ------------------------------------------------------------------------------------------------------------

/// A connection the host has let go of: its id will not be used again.
#[cfg(any(feature = "tcp", feature = "rdma"))]
pub(crate) trait Released {
    fn released(&self) -> bool;
}

/// Where a new connection goes in one of the connection tables (TCP, RDMA, the port's): the first `free` slot, else `v.len()` (append)
/// up to [`MAX_FABRIC_CONNS`](crate::config::MAX_FABRIC_CONNS); `None` when the table is full.
#[cfg(any(feature = "tcp", feature = "rdma"))]
pub(crate) fn free_slot<T>(v: &[T], free: impl Fn(&T) -> bool) -> Option<usize> {
    v.iter().position(free).or((v.len() < crate::config::MAX_FABRIC_CONNS).then_some(v.len()))
}

/// Put `c` in slot `i` (from [`free_slot`]); the connection's id.
#[cfg(any(feature = "tcp", feature = "rdma"))]
pub(crate) fn put_slot<T>(v: &mut alloc::vec::Vec<T>, i: usize, c: T) -> u16 {
    if i == v.len() {
        v.push(c);
    } else {
        v[i] = c;
    }
    u16::try_from(i).expect("MAX_FABRIC_CONNS fits a u16")
}

/// Add `c` to a table of shared connections, reusing a slot that was released and that no task still holds; `None` when full.
#[cfg(any(feature = "tcp", feature = "rdma"))]
pub(crate) fn put_conn<T: Released>(v: &mut alloc::vec::Vec<alloc::rc::Rc<T>>, c: alloc::rc::Rc<T>) -> Option<u16> {
    let i = free_slot(v, |o| o.released() && alloc::rc::Rc::strong_count(o) == 1)?;
    Some(put_slot(v, i, c))
}
