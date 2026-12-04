//! The shell's `kv` command: put / putx / putp / get / del / exists / list / fill / clear on the key-value namespace.
//!
//! Run:  cargo test --release --features sim,shell --test shell_kv_tests
#![cfg(not(feature = "kv-stub"))] // the stub stores nothing: tests/kv_stub_tests.rs

use nvme_rs::{sim, Ssd};

fn run<R>(ssd: &Ssd, body: impl std::future::Future<Output = R>) -> R {
    sim::run(ssd.drive(body))
}

#[test]
fn put_get_exists_delete_roundtrip() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("kv put greeting hello  big world").await.contains("stored 15 B"));
        let g = ssd.shell_exec("kv get greeting").await;
        assert!(g.contains("15 B: hello big world"), "{g}");
        assert!(ssd.shell_exec("kv exists greeting").await.contains("yes"));
        assert!(ssd.shell_exec("kv exists nothing").await.contains("no"));
        assert!(ssd.shell_exec("kv del greeting").await.contains("deleted"));
        assert!(ssd.shell_exec("kv exists greeting").await.contains("no"));
        let miss = ssd.shell_exec("kv get greeting").await;
        assert!(!miss.contains("hello"), "{miss}");
    });
}

#[test]
fn binary_keys_and_values_and_store_options() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("kv putx 0x0102ff deadbeef").await.contains("stored 4 B"));
        let g = ssd.shell_exec("kv get 0x0102ff").await;
        assert!(g.contains("4 B:") && g.contains("de ad be ef"), "{g}");
        // -n: only if new; -e: only if it exists
        assert!(ssd.shell_exec("kv put -n k1 one").await.contains("stored"));
        assert!(ssd.shell_exec("kv put -n k1 two").await.contains("not stored"));
        assert!(ssd.shell_exec("kv get k1").await.contains("one"));
        assert!(ssd.shell_exec("kv put -e k1 three").await.contains("stored 5 B"));
        assert!(ssd.shell_exec("kv put -e absent x").await.contains("not stored"));
        // bad keys and values
        assert!(ssd.shell_exec("kv put 01234567890123456 x").await.contains("bad key"));
        assert!(ssd.shell_exec("kv putx k2 abc").await.contains("even number"));
    });
}

#[test]
fn patterned_values_list_fill_and_clear() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("kv putp big inc 3000").await.contains("stored 3000 B"));
        let g = ssd.shell_exec("kv get big").await;
        assert!(g.contains("3000 B:") && g.contains("more bytes"), "{g}");
        let f = ssd.shell_exec("kv fill 5 32").await;
        assert!(f.contains("stored 5 of 5"), "{f}");
        let l = ssd.shell_exec("kv list").await;
        assert!(l.contains("k0000") && l.contains("k0004") && l.contains("6 key(s)"), "{l}");
        assert!(ssd.shell_exec("kv list k000").await.contains("5 key(s)"));
        assert!(ssd.shell_exec("kv").await.contains("6 keys"));
        assert!(ssd.shell_exec("kv clear").await.contains("usage"), "clear needs confirm");
        assert!(ssd.shell_exec("kv clear confirm").await.contains("deleted 6 of 6"));
        assert!(ssd.shell_exec("kv list").await.contains("0 key(s)"));
        assert!(ssd.shell_exec("kv bogus").await.contains("usage"));
    });
}

#[test]
fn list_with_values_and_paging() {
    let ssd = Ssd::new();
    run(&ssd, async {
        ssd.shell_exec("kv put apple red fruit").await;
        ssd.shell_exec("kv putx 0x01 00ff10").await;
        ssd.shell_exec("kv putp longval inc 100").await;
        let l = ssd.shell_exec("kv list").await;
        assert!(l.contains("apple  (9 B) red fruit"), "{l}");
        assert!(l.contains("0x01  (3 B) 0x00ff10"), "{l}");
        assert!(l.contains("longval  (100 B) 0x000102030405060708090a0b0c0d0e0f..."), "{l}");
        assert!(l.contains("3 key(s)"), "{l}");
        // prefix and paging
        let p = ssd.shell_exec("kv list long").await;
        assert!(p.contains("longval") && !p.contains("apple") && p.contains("1 key(s)"), "{p}");
        ssd.shell_exec("kv fill 50 8").await;
        let first = ssd.shell_exec("kv list k").await;
        assert!(first.contains("k0000  (8 B)") && first.contains("... 10 more (kv list from 40)"), "{first}");
        let next = ssd.shell_exec("kv list k from 40").await;
        assert!(next.contains("k0049  (8 B)") && next.contains("50 key(s) matching, shown from #40"), "{next}");
        assert!(!next.contains("more ("), "{next}");
        // -k: keys only; -v (values, now the default) still accepted
        let keys = ssd.shell_exec("kv list -k k").await;
        assert!(keys.contains("  k0000\n") && !keys.contains("(8 B)") && keys.contains("... 10 more (kv list -k from 40)"), "{keys}");
        assert!(ssd.shell_exec("kv list -v long").await.contains("longval  (100 B)"));
        assert!(ssd.shell_exec("kv list from").await.contains("usage"));
        assert!(ssd.shell_exec("kv list a b").await.contains("usage"));
    });
}

/// `kv` and `nand` name the backends they report on.
#[test]
fn kv_and_nand_name_their_backends() {
    let ssd = Ssd::new();
    run(&ssd, async {
        let k = ssd.shell_exec("kv").await;
        assert!(k.starts_with(&format!("backend: {}\n", nvme_rs::kv::KV_BACKEND)), "{k}");
        let n = ssd.shell_exec("nand").await;
        assert!(n.starts_with("backend: FTL over simulated NAND (RAM model)\n"), "{n}");
        assert!(n.contains("blocks of"), "{n}");
    });
    let ram = Ssd::new_ram();
    run(&ram, async {
        let n = ram.shell_exec("nand").await;
        assert!(n.starts_with("backend: RAM disk (no FTL)\n"), "{n}");
        assert!(!n.contains("ECC"), "no flash, no controller counters: {n}");
    });
}

/// `kv bench`: put needs confirm; a put run stores the keys, a get run then finds them all (no misses, no errors), and a get with
/// another value length than was stored counts the size mismatch as errors.
#[test]
fn kv_bench_stores_then_retrieves() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assert!(ssd.shell_exec("kv bench put 1 32 8").await.to_string().starts_with("usage"), "put without confirm");
        assert!(ssd.shell_exec("kv bench nope 1").await.to_string().starts_with("usage"));
        let o = ssd.shell_exec("kv bench put 1 32 8 confirm").await.to_string();
        assert!(o.contains(" 0 errors") && o.contains("store"), "{o}");
        let o = ssd.shell_exec("kv bench get 1 32 8").await.to_string();
        assert!(o.contains(" 0 errors") && o.contains("(0 misses)"), "{o}");
        assert!(ssd.shell_exec("kv get kvb00007").await.to_string().starts_with("32 B"));
        let o = ssd.shell_exec("kv bench get 1 64 8").await.to_string();
        assert!(o.contains("first error: kvb000") && o.contains("expected 64"), "{o}");
    });
}
