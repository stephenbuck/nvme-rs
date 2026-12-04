//! Small helpers shared across the crate: little-endian field access, fixed-width ASCII fields and CRC-32 (over the `crc` crate).
//!
//! No allocation, no features.  Accessors panic on a short buffer (slice bounds), as the per-file copies they
//! replace did; callers validate lengths first.

/// Little-endian field access and ASCII fields.
pub mod bytes {
    pub fn put_u16(b: &mut [u8], off: usize, v: u16) {
        b[off..off + 2].copy_from_slice(&v.to_le_bytes());
    }
    pub fn put_u32(b: &mut [u8], off: usize, v: u32) {
        b[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }
    pub fn put_u64(b: &mut [u8], off: usize, v: u64) {
        b[off..off + 8].copy_from_slice(&v.to_le_bytes());
    }
    #[must_use]
    pub fn get_u16(b: &[u8], off: usize) -> u16 {
        u16::from_le_bytes([b[off], b[off + 1]])
    }
    #[must_use]
    pub fn get_u32(b: &[u8], off: usize) -> u32 {
        u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
    }
    #[must_use]
    pub fn get_u64(b: &[u8], off: usize) -> u64 {
        let mut a = [0u8; 8];
        a.copy_from_slice(&b[off..off + 8]);
        u64::from_le_bytes(a)
    }
    #[must_use]
    pub fn get_u128(b: &[u8], off: usize) -> u128 {
        u128::from_le_bytes(get_array(b, off))
    }
    /// Reads fields one after another out of a byte string; every read is bounds-checked (`None` past the end).
    #[derive(Debug)]
    pub struct Reader<'a> {
        b: &'a [u8],
        at: usize,
    }

    impl<'a> Reader<'a> {
        #[must_use]
        pub fn new(b: &'a [u8], at: usize) -> Self {
            Reader { b, at }
        }
        /// Where the next read starts.
        #[must_use]
        pub fn pos(&self) -> usize {
            self.at
        }
        /// Everything has been read.
        #[must_use]
        pub fn is_done(&self) -> bool {
            self.at == self.b.len()
        }
        pub fn take(&mut self, n: usize) -> Option<&'a [u8]> {
            let s = self.b.get(self.at..self.at.checked_add(n)?)?;
            self.at += n;
            Some(s)
        }
        pub fn u8(&mut self) -> Option<u8> {
            Some(self.take(1)?[0])
        }
        pub fn u16(&mut self) -> Option<u16> {
            Some(u16::from_le_bytes(self.take(2)?.try_into().ok()?))
        }
        pub fn u32(&mut self) -> Option<u32> {
            Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
        }
        pub fn u64(&mut self) -> Option<u64> {
            Some(u64::from_le_bytes(self.take(8)?.try_into().ok()?))
        }
        /// An unsigned LEB128 value of at most 64 bits.
        pub fn var(&mut self) -> Option<u64> {
            let mut x = 0u64;
            for sh in (0..64).step_by(7) {
                let b = self.u8()?;
                x |= u64::from(b & 0x7F) << sh;
                if b & 0x80 == 0 {
                    return Some(x);
                }
            }
            None
        }
    }

    /// `N` bytes at `off` as an array (slice bounds panic on a short buffer, like the other accessors).
    #[must_use]
    pub fn get_array<const N: usize>(b: &[u8], off: usize) -> [u8; N] {
        let mut a = [0u8; N];
        a.copy_from_slice(&b[off..off + N]);
        a
    }
    /// ASCII field of `len` bytes at `off`, space padded (truncated if `s` is longer).
    pub fn put_str(b: &mut [u8], off: usize, len: usize, s: &[u8]) {
        for i in 0..len {
            b[off + i] = if i < s.len() { s[i] } else { b' ' };
        }
    }
    /// ASCII field read back, trimmed.
    #[cfg(feature = "host")]
    #[must_use]
    pub fn get_str(b: &[u8], off: usize, len: usize) -> alloc::string::String {
        alloc::string::String::from_utf8_lossy(&b[off..off + len]).trim().into()
    }
}

/// CRC-32 variants over the `crc` crate, bitwise (`NoTable`: tiny, no table in flash).
pub mod crc {
    use ::crc::{Crc, NoTable, CRC_32_ISCSI, CRC_32_ISO_HDLC};

    const IEEE: Crc<u32, NoTable> = Crc::<u32, NoTable>::new(&CRC_32_ISO_HDLC);
    const CASTAGNOLI: Crc<u32, NoTable> = Crc::<u32, NoTable>::new(&CRC_32_ISCSI);

    /// CRC-32 (IEEE 802.3, reflected, as zlib).
    #[must_use]
    pub fn crc32(data: &[u8]) -> u32 {
        IEEE.checksum(data)
    }
    /// CRC-32 of the concatenation of `parts`.
    #[must_use]
    pub fn crc32_parts(parts: &[&[u8]]) -> u32 {
        let mut d = IEEE.digest();
        for p in parts {
            d.update(p);
        }
        d.finalize()
    }
    /// CRC-32C (Castagnoli), e.g. the NVMe-MI message integrity check.
    #[must_use]
    pub fn crc32c(data: &[u8]) -> u32 {
        CASTAGNOLI.checksum(data)
    }
    /// Continue a CRC-32C: `crc32c_update(crc32c(a), b) == crc32c(a ++ b)`; seed 0 starts a new one.
    #[must_use]
    pub fn crc32c_update(seed: u32, data: &[u8]) -> u32 {
        // the register is the un-xored result; `digest_with_initial` reflects its argument for this reflected algorithm
        let mut d = CASTAGNOLI.digest_with_initial((!seed).reverse_bits());
        d.update(data);
        d.finalize()
    }
}

/// Fixed-size bit set, allocated once (one bit per element: 1/8 byte instead of a `BTreeSet` node of tens of bytes, and no allocation on
/// insert / remove).  Elements outside `0..len` are ignored on insert and absent on lookup.
pub mod bits {
    use alloc::boxed::Box;
    use alloc::vec;

    #[derive(Default, Debug)]
    pub struct BitSet {
        w: Box<[u64]>,
        len: usize,
        set: usize,
    }

    impl BitSet {
        #[must_use]
        pub fn new(len: usize) -> Self {
            BitSet { w: vec![0u64; len.div_ceil(64)].into_boxed_slice(), len, set: 0 }
        }
        #[must_use]
        pub fn contains(&self, i: u32) -> bool {
            let i = i as usize;
            i < self.len && self.w[i / 64] >> (i % 64) & 1 != 0
        }
        pub fn insert(&mut self, i: u32) -> bool {
            let i = i as usize;
            if i >= self.len || self.contains(i as u32) {
                return false;
            }
            self.w[i / 64] |= 1 << (i % 64);
            self.set += 1;
            true
        }
        pub fn remove(&mut self, i: u32) -> bool {
            if !self.contains(i) {
                return false;
            }
            let i = i as usize;
            self.w[i / 64] &= !(1 << (i % 64));
            self.set -= 1;
            true
        }
        #[must_use]
        pub fn is_empty(&self) -> bool {
            self.set == 0
        }
        #[must_use]
        pub fn count(&self) -> usize {
            self.set
        }
        pub fn clear(&mut self) {
            self.w.fill(0);
            self.set = 0;
        }
        /// Remove every element in `lo..hi`; returns whether any was present.
        pub fn clear_range(&mut self, lo: u32, hi: u32) -> bool {
            if self.set == 0 {
                return false;
            }
            let mut any = false;
            let hi = (hi as usize).min(self.len) as u32;
            let mut i = lo;
            while i < hi {
                if i.is_multiple_of(64) && i + 64 <= hi && self.w[i as usize / 64] == 0 {
                    i += 64;
                    continue;
                }
                any |= self.remove(i);
                i += 1;
            }
            any
        }
        /// Elements in `lo..hi`, ascending.
        pub fn iter_range(&self, lo: u32, hi: u32) -> impl Iterator<Item = u32> + '_ {
            let hi = (hi as usize).min(self.len) as u32;
            (lo..hi).filter(move |&i| self.contains(i))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{bits::BitSet, bytes::*, crc::*};

    #[test]
    fn crc_known_answers() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32c(b"123456789"), 0xE306_9283);
        assert_eq!(crc32_parts(&[b"1234", b"", b"56789"]), 0xCBF4_3926);
        assert_eq!(crc32c_update(crc32c(b"1234"), b"56789"), 0xE306_9283);
    }

    #[test]
    fn le_roundtrip_and_str() {
        let mut b = [0u8; 16];
        put_u16(&mut b, 1, 0x1234);
        put_u32(&mut b, 3, 0xDEAD_BEEF);
        put_u64(&mut b, 7, 0x0102_0304_0506_0708);
        assert_eq!((get_u16(&b, 1), get_u32(&b, 3), get_u64(&b, 7)), (0x1234, 0xDEAD_BEEF, 0x0102_0304_0506_0708));
        assert_eq!(b[1], 0x34);
        put_str(&mut b, 0, 4, b"ab");
        assert_eq!(&b[..4], b"ab  ");
    }

    #[test]
    fn bitset_basics() {
        let mut b = BitSet::new(200);
        assert!(b.is_empty() && !b.contains(5));
        assert!(b.insert(5) && !b.insert(5) && b.insert(130) && !b.insert(500));
        assert_eq!(b.iter_range(0, 200).collect::<alloc::vec::Vec<_>>(), [5, 130]);
        assert!(b.clear_range(0, 64) && !b.clear_range(0, 64));
        assert_eq!(b.count(), 1);
        assert!(b.remove(130) && b.is_empty());
    }
}
