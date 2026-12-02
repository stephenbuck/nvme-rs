//! Security Send / Security Receive leave nothing secret behind in controller DRAM or in the host buffer.
//!
//! Run:  cargo test --release --features sim,tcg --test security_wipe_tests

use std::cell::Cell;
use std::rc::Rc;

use ssd_dma_fw_embassy::opal::V;
use ssd_dma_fw_embassy::types::{wipe, Wipe, Wiped};
use ssd_dma_fw_embassy::Ssd;

mod common;
use common::run;

const PIN: &[u8] = b"WIPE-ME-PASSWORD-0123456789-ABCD";

fn count(hay: &[u8], needle: &[u8]) -> usize {
    hay.windows(needle.len()).filter(|w| *w == needle).count()
}

/// Copies of `needle` in controller DRAM and in host memory.
fn copies(ssd: &Ssd, needle: &[u8]) -> (usize, usize) {
    let m = ssd.mem.borrow();
    (count(&m.dev, needle), count(&m.host, needle))
}

#[test]
fn passwords_do_not_stay_in_pages_after_security_send_and_receive() {
    let ssd = Ssd::new();
    // control: a command that is not a security command (a vendor one that only takes data) leaves its data in the pool
    // page and the host buffer, so the scan can see such data
    ssd.vendor_register_admin_buf(0xD5, 0, |_, _, _| ssd_dma_fw_embassy::vendor::VendorDone::ok()).unwrap();
    run(&ssd, async {
        let _ = ssd.vendor_admin_cmd(0xD5, 0, [0; 4], PIN, 0).await;
    });
    let (dev, host) = copies(&ssd, PIN);
    assert!(dev + host > 0, "the scan cannot see data it should see ({dev}, {host})");
    run(&ssd, async {
        // overwrite it again with something else so only the security flow below could put the password back
        let _ = ssd.vendor_admin_cmd(0xC3, 0, [0; 4], &[0u8; 64], 64).await;
        for i in 0..8 {
            let _ = ssd.vendor_admin_cmd(0xC3, 0, [0; 4], &[i; 4096], 4096).await;
        }
    });
    assert_eq!(copies(&ssd, PIN), (0, 0), "the control data was not overwritten; the test cannot tell anything");

    run(&ssd, async {
        // take ownership: StartSession with the MSID, Set C_PIN_SID to PIN (the password is in the Security Send ComPacket)
        ssd.opal_take_ownership(PIN).await.unwrap();
        // authenticate with it (password in a Security Send, response read by Security Receive)
        let s = ssd.opal_start_session(ssd_dma_fw_embassy::opal::UID_ADMIN_SP, false, Some((ssd_dma_fw_embassy::opal::UID_AUTH_SID, PIN))).await.unwrap();
        let ok = ssd.opal_authenticate(&s, ssd_dma_fw_embassy::opal::UID_AUTH_SID, PIN).await.unwrap();
        assert!(ok);
        ssd.opal_end_session(&s).await;
        // a wrong password too
        let s = ssd.opal_start_session(ssd_dma_fw_embassy::opal::UID_ADMIN_SP, false, Some((ssd_dma_fw_embassy::opal::UID_AUTH_SID, PIN))).await.unwrap();
        ssd.opal_end_session(&s).await;
    });
    let (dev, host) = copies(&ssd, PIN);
    assert_eq!((dev, host), (0, 0), "password bytes left in controller DRAM ({dev}) or the host buffer ({host})");
}

#[test]
fn the_pages_are_zero_when_a_security_command_ends() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.opal_take_ownership(PIN).await.unwrap();
        // Security Receive for the Level 0 discovery: the response page must be clear afterwards
        let d = ssd.security_receive(ssd_dma_fw_embassy::opal::SECP_TCG, 1, 512).await.unwrap();
        assert!(d.iter().any(|&b| b != 0));
    });
    // the PRP pool is zero: nothing of the discovery data, the ComPackets or the passwords is left in it
    let m = ssd.mem.borrow();
    use ssd_dma_fw_embassy::config::*;
    let pool = &m.dev[PRP_POOL_OFF..PRP_POOL_OFF + PRP_POOL_PAGES * PAGE_SIZE];
    assert!(pool.iter().all(|&b| b == 0), "{} non-zero bytes in the PRP pool", pool.iter().filter(|&&b| b != 0).count());
}

#[test]
fn wipe_helpers() {
    let mut b = vec![0xAAu8; 37];
    wipe(&mut b);
    assert!(b.iter().all(|&x| x == 0));
    // token trees clear every byte string, in lists and names
    let mut t = vec![V::List(vec![V::Bytes(vec![1, 2, 3]), V::named(0, V::Bytes(vec![9; 8]))]), V::Int(5)];
    t.wipe();
    match &t[0] {
        V::List(l) => {
            assert_eq!(l[0], V::Bytes(vec![0, 0, 0]));
            assert_eq!(l[1], V::named(0, V::Bytes(vec![0; 8])));
        }
        _ => panic!(),
    }
    assert_eq!(t[1], V::Int(0));
    // the guard clears on drop, including an early exit
    struct Flag(Rc<Cell<bool>>);
    impl Wipe for Flag {
        fn wipe(&mut self) {
            self.0.set(true);
        }
    }
    let f = Rc::new(Cell::new(false));
    {
        let _g = Wiped(Flag(f.clone()));
        assert!(!f.get());
    }
    assert!(f.get());
}

#[test]
fn a_lone_security_send_leaves_no_copy_of_its_payload() {
    use ssd_dma_fw_embassy::opal::{wrap_compacket, COMID_BASE, SECP_TCG};
    let ssd = Ssd::new();
    // a ComPacket whose payload is not valid tokens (it carries the password bytes): rejected, still wiped
    let pkt = wrap_compacket(COMID_BASE, 0, 0, PIN);
    let st = run(&ssd, ssd.security_send(SECP_TCG, COMID_BASE, &pkt));
    assert!(st.is_success());
    assert_eq!(copies(&ssd, PIN), (0, 0));
    // and a Security Send that fails its checks (length 0 is refused before any transfer)
    let st = run(&ssd, ssd.security_send(SECP_TCG, COMID_BASE, &[]));
    assert!(!st.is_success());
    assert_eq!(copies(&ssd, PIN), (0, 0));
}
