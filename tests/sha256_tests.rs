//! SHA-256, HMAC-SHA-256 and PBKDF2-HMAC-SHA-256 against published vectors.
//!
//! Run:  cargo test --release --features sim --test sha256_tests

use ssd_dma_fw_embassy::crypto::sha256::*;

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

#[test]
fn sha256_vectors() {
    assert_eq!(hex(&sha256(b"")), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    assert_eq!(hex(&sha256(b"abc")), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    let long = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    assert_eq!(hex(&sha256(long)), "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    // incremental equals one shot
    let mut h = Sha256::new();
    for c in long.chunks(7) {
        h.update(c);
    }
    assert_eq!(h.finalize(), sha256(long));
}

#[test]
fn hmac_rfc4231_case_1_and_2() {
    assert_eq!(hex(&hmac_sha256(&[0x0b; 20], b"Hi There")), "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7");
    assert_eq!(hex(&hmac_sha256(b"Jefe", b"what do ya want for nothing?")), "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
}

#[test]
fn pbkdf2_rfc7914_vector() {
    let k = pbkdf2_sha256(b"passwd", b"salt", 1);
    assert_eq!(hex(&k), "55ac046e56e3089fec1691c22544b605f94185216dde0465e68b9d57c20dacbc");
}

#[test]
fn hmac_rfc4231_case_6_key_longer_than_a_block() {
    let k = [0xaa; 131];
    let m = b"Test Using Larger Than Block-Size Key - Hash Key First";
    assert_eq!(hex(&hmac_sha256(&k, m)), "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54");
}

#[test]
fn pbkdf2_many_iterations() {
    let k = pbkdf2_sha256(b"password", b"salt", 4096);
    assert_eq!(hex(&k), "c5e478d59288c841aa530db6845c4c8d962893a001ce4e11a4963873aa98134a");
    assert_eq!(pbkdf2_sha256(b"p", b"s", 0), pbkdf2_sha256(b"p", b"s", 1), "0 iterations counts as 1");
}

#[test]
fn incremental_matches_one_shot() {
    let mut h = Sha256::new();
    for chunk in b"The quick brown fox jumps over the lazy dog".chunks(7) {
        h.update(chunk);
    }
    assert_eq!(h.finalize(), sha256(b"The quick brown fox jumps over the lazy dog"));
}
