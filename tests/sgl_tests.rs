//! Scatter Gather Lists.
//!
//! Run:  cargo test --release --features sim --test sgl_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::sgl::*;
use ssd_dma_fw_embassy::{Op, Ssd, Status};

mod common;
use common::run;

fn pat(n: usize, seed: u8) -> Vec<u8> {
    (0..n).map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)).collect()
}

/// Scattered one-page parts and their data.
fn scattered(ssd: &Ssd, pages: usize, seed: u8) -> (Vec<(u64, u32)>, Vec<u8>) {
    let ps = ssd.host_alloc_pages(pages);
    let data = pat(pages * PAGE_SIZE, seed);
    for (i, p) in ps.iter().enumerate() {
        ssd.host_copy_in(*p, &data[i * PAGE_SIZE..(i + 1) * PAGE_SIZE]);
    }
    (ps.iter().map(|&p| (p, PAGE_SIZE as u32)).collect(), data)
}

fn gather(ssd: &Ssd, parts: &[(u64, u32)]) -> Vec<u8> {
    parts.iter().flat_map(|&(a, l)| ssd.host_copy_out(a, l as usize)).collect()
}

#[test]
fn identify_reports_sgl_support() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let id = ssd.identify_controller().await.unwrap();
        assert_eq!(id.sgls & 3, 1);
        assert_ne!(id.sgls & (1 << 18), 0);
    });
}

#[test]
fn a_single_data_block_round_trips() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = ssd.host_alloc(2 * PAGE_SIZE);
        let d = pat(2 * PAGE_SIZE, 3);
        ssd.host_copy_in(a, &d);
        let c = ssd.execute_sgl(1, Op::Write, NSID, 4, 2, [0; 16], SglDesc::data_block(a, d.len() as u32)).await.unwrap();
        assert_eq!(c.status, Status::Success);
        let b = ssd.host_alloc(2 * PAGE_SIZE);
        let c = ssd.execute_sgl(1, Op::Read, NSID, 4, 2, [0; 16], SglDesc::data_block(b, d.len() as u32)).await.unwrap();
        assert_eq!(c.status, Status::Success);
        assert_eq!(ssd.host_copy_out(b, d.len()), d);
        assert_eq!(ssd.sgl_stats().segment_fetches, 0, "SGL1 is in the command: no fetch");
    });
}

#[test]
fn scattered_buffer_through_chained_segments() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (parts, data) = scattered(&ssd, 8, 9);
        let d = ssd.sgl_build(&parts, 3); // 3 descriptors per segment: 2 data + a link, several segments
        assert_eq!(d.kind(), SGL_SEGMENT);
        let c = ssd.execute_sgl(1, Op::Write, NSID, 0, 8, [0; 16], d).await.unwrap();
        assert_eq!(c.status, Status::Success);
        let s = ssd.sgl_stats();
        assert_eq!(s.segment_fetches, 4, "8 parts: 2+2+2+2 data, three links");
        // read back into a differently scattered buffer
        let (rparts, _) = scattered(&ssd, 8, 0);
        let rd = ssd.sgl_build(&rparts, 4);
        let c = ssd.execute_sgl(1, Op::Read, NSID, 0, 8, [0; 16], rd).await.unwrap();
        assert_eq!(c.status, Status::Success);
        assert_eq!(gather(&ssd, &rparts), data);
    });
}

#[test]
fn everything_in_one_last_segment() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let (parts, data) = scattered(&ssd, 3, 5);
        let d = ssd.sgl_build(&parts, 8);
        assert_eq!(d.kind(), SGL_LAST_SEGMENT);
        assert_eq!(ssd.execute_sgl(1, Op::Write, NSID, 10, 3, [0; 16], d).await.unwrap().status, Status::Success);
        assert_eq!(ssd.sgl_stats().segment_fetches, 1);
        let b = ssd.host_alloc(3 * PAGE_SIZE);
        assert_eq!(ssd.execute_sgl(1, Op::Read, NSID, 10, 3, [0; 16], SglDesc::data_block(b, 3 * PAGE_SIZE as u32)).await.unwrap().status, Status::Success);
        assert_eq!(ssd.host_copy_out(b, 3 * PAGE_SIZE), data);
    });
}

fn nv(s: Status) -> NvmeStatus {
    s.to_nvme()
}

#[test]
fn length_rules() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = ssd.host_alloc(4 * PAGE_SIZE);
        // too short
        let c = ssd.execute_sgl(1, Op::Write, NSID, 0, 2, [0; 16], SglDesc::data_block(a, PAGE_SIZE as u32)).await.unwrap();
        assert_eq!(nv(c.status), NvmeStatus::SGL_DATA_LENGTH_INVALID);
        // longer than the transfer is fine
        let c = ssd.execute_sgl(1, Op::Write, NSID, 0, 2, [0; 16], SglDesc::data_block(a, 4 * PAGE_SIZE as u32)).await.unwrap();
        assert_eq!(c.status, Status::Success);
        // zero length data block for a real transfer
        let c = ssd.execute_sgl(1, Op::Write, NSID, 0, 1, [0; 16], SglDesc::data_block(a, 0)).await.unwrap();
        assert_eq!(nv(c.status), NvmeStatus::SGL_DATA_LENGTH_INVALID);
        // null address
        let c = ssd.execute_sgl(1, Op::Write, NSID, 0, 1, [0; 16], SglDesc::data_block(0, PAGE_SIZE as u32)).await.unwrap();
        assert_eq!(nv(c.status), NvmeStatus::INVALID_FIELD);
    });
}

#[test]
fn bad_descriptors() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = ssd.host_alloc(PAGE_SIZE);
        let t = |d: SglDesc| {
            let ssd = &ssd;
            async move { nv(ssd.execute_sgl(1, Op::Write, NSID, 0, 1, [0; 16], d).await.unwrap().status) }
        };
        assert_eq!(t(SglDesc::bit_bucket(PAGE_SIZE as u32)).await, NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID);
        assert_eq!(t(SglDesc { addr: a, len: 16, id: SGL_KEYED_DATA_BLOCK << 4 }).await, NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID);
        assert_eq!(t(SglDesc { addr: a, len: PAGE_SIZE as u32, id: 1 }).await, NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID, "subtype");
        // segment length not a multiple of 16, or zero
        assert_eq!(t(SglDesc { addr: a, len: 20, id: SGL_LAST_SEGMENT << 4 }).await, NvmeStatus::SGL_SEGMENT_DESCRIPTOR_INVALID);
        assert_eq!(t(SglDesc { addr: a, len: 0, id: SGL_SEGMENT << 4 }).await, NvmeStatus::SGL_SEGMENT_DESCRIPTOR_INVALID);
        // more descriptors than one fetch holds
        assert_eq!(t(SglDesc::last_segment(a, 300)).await, NvmeStatus::SGL_DESCRIPTOR_COUNT_INVALID);
        // a Last Segment may not link on
        let seg = ssd.host_alloc(PAGE_SIZE);
        ssd.host_copy_in(seg, &SglDesc::last_segment(seg, 1).to_bytes());
        assert_eq!(t(SglDesc::last_segment(seg, 1)).await, NvmeStatus::SGL_SEGMENT_DESCRIPTOR_INVALID);
        // a data block before a link in the middle of a segment is fine, a link that is not last is not
        let mid = ssd.host_alloc(PAGE_SIZE);
        let mut bytes = SglDesc::segment(mid, 2).to_bytes().to_vec();
        bytes.extend_from_slice(&SglDesc::data_block(a, PAGE_SIZE as u32).to_bytes());
        ssd.host_copy_in(mid, &bytes);
        assert_eq!(t(SglDesc::segment(mid, 2)).await, NvmeStatus::SGL_SEGMENT_DESCRIPTOR_INVALID);
        // the chain ends without enough data
        let short = ssd.host_alloc(PAGE_SIZE);
        ssd.host_copy_in(short, &SglDesc::data_block(a, 100).to_bytes());
        assert_eq!(t(SglDesc::last_segment(short, 1)).await, NvmeStatus::SGL_DATA_LENGTH_INVALID);
        assert_eq!(ssd.sgl_stats().errors, 9);
        // a segment loop is cut off
        let lp = ssd.host_alloc(PAGE_SIZE);
        let mut b = SglDesc::data_block(a, 1).to_bytes().to_vec();
        b.extend_from_slice(&SglDesc::segment(lp, 2).to_bytes());
        ssd.host_copy_in(lp, &b);
        assert_eq!(t(SglDesc::segment(lp, 2)).await, NvmeStatus::SGL_DESCRIPTOR_COUNT_INVALID);
        // and the SSD still works afterwards
        assert_eq!(ssd.execute_sgl(1, Op::Write, NSID, 0, 1, [0; 16], SglDesc::data_block(a, PAGE_SIZE as u32)).await.unwrap().status, Status::Success);
    });
}

#[test]
fn a_failed_sgl_does_not_leak_pool_pages_or_write() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let free = ssd.prp_pool_free();
        let a = ssd.host_alloc(PAGE_SIZE);
        ssd.host_copy_in(a, &pat(PAGE_SIZE, 1));
        assert_eq!(ssd.execute_sgl(1, Op::Write, NSID, 20, 1, [0; 16], SglDesc::data_block(a, PAGE_SIZE as u32)).await.unwrap().status, Status::Success);
        let short = ssd.host_alloc(PAGE_SIZE);
        ssd.host_copy_in(short, &SglDesc::data_block(a, 100).to_bytes());
        ssd.host_copy_in(a, &pat(PAGE_SIZE, 2));
        let c = ssd.execute_sgl(1, Op::Write, NSID, 20, 1, [0; 16], SglDesc::last_segment(short, 1)).await.unwrap();
        assert_ne!(c.status, Status::Success);
        assert_eq!(ssd.prp_pool_free(), free);
        let b = ssd.host_alloc(PAGE_SIZE);
        assert_eq!(ssd.execute_sgl(1, Op::Read, NSID, 20, 1, [0; 16], SglDesc::data_block(b, PAGE_SIZE as u32)).await.unwrap().status, Status::Success);
        assert_eq!(ssd.host_copy_out(b, PAGE_SIZE), pat(PAGE_SIZE, 1), "the failed write left the block alone");
    });
}

#[test]
fn descriptor_bytes_round_trip() {
    let d = SglDesc { addr: 0x1122_3344_5566_7788, len: 0xAABB_CCDD, id: 0x31 };
    let b = d.to_bytes();
    assert_eq!(&b[0..8], &0x1122_3344_5566_7788u64.to_le_bytes());
    assert_eq!(&b[8..12], &0xAABB_CCDDu32.to_le_bytes());
    assert_eq!((b[12], b[13], b[14], b[15]), (0, 0, 0, 0x31));
    assert_eq!(SglDesc::from_bytes(&b), d);
}

#[test]
fn segment_entries_are_checked_like_the_first_descriptor() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let a = ssd.host_alloc(2 * PAGE_SIZE);
        // a data block with a subtype inside a Last Segment
        let seg = ssd.host_alloc(PAGE_SIZE);
        let bad = SglDesc { addr: a, len: PAGE_SIZE as u32, id: 1 };
        ssd.host_copy_in(seg, &bad.to_bytes());
        let c = ssd.execute_sgl(1, Op::Write, NSID, 0, 1, [0; 16], SglDesc::last_segment(seg, 1)).await.unwrap();
        assert_eq!(c.status.to_nvme(), NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID);
        // the last block of a segment is longer than what is left of the transfer: only the rest is used
        let mut b = SglDesc::data_block(a, PAGE_SIZE as u32).to_bytes().to_vec();
        b.extend_from_slice(&SglDesc::data_block(a + PAGE_SIZE as u64, 3 * PAGE_SIZE as u32).to_bytes());
        ssd.host_copy_in(seg, &b);
        let c = ssd.execute_sgl(1, Op::Write, NSID, 0, 2, [0; 16], SglDesc::last_segment(seg, 2)).await.unwrap();
        assert_eq!(c.status, Status::Success);
    });
}

#[test]
fn too_many_pieces_is_refused_and_the_pool_is_whole_again() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let max = ssd_dma_fw_embassy::prp::PAGELIST_MAX_SEGS;
        let pages = ssd.host_alloc_pages(max + 9); // descending addresses: never adjacent
        // exactly the limit: 32 pieces of 128 bytes make one 4096 byte block
        let ok: Vec<(u64, u32)> = pages[..max].iter().map(|&p| (p, (PAGE_SIZE / max) as u32)).collect();
        let d = ssd.sgl_build(&ok, 16);
        let c = ssd.execute_sgl(1, Op::Read, NSID, 0, 1, [0; 16], d).await.unwrap();
        assert_eq!(c.status, Status::Success);
        // 41 pieces of 100 bytes are needed for the same block: one more than a command may have
        let many: Vec<(u64, u32)> = pages.iter().map(|&p| (p, 100)).collect();
        let d = ssd.sgl_build(&many, 16);
        let c = ssd.execute_sgl(1, Op::Read, NSID, 0, 1, [0; 16], d).await.unwrap();
        assert_eq!(c.status, Status::Other(NvmeStatus::SGL_DESCRIPTOR_COUNT_INVALID));
        assert_eq!(ssd.prp_pool_free(), PRP_POOL_PAGES);
    });
}
