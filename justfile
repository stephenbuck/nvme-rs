# Recipes for every target (docs/BOARDS.md).  `just --list` shows them.  Board recipes need the ARM target and probe-rs installed; none was run here.
default:
    @just --list

# simulator shell
sim:
    cargo run --release --features sim --bin shell

# the whole test suite on the simulator
test:
    cargo test --release

# examples/csd-wasm: build the word-count WebAssembly program and run it inside the drive, on a text file of yours if given
example-csd-wasm text="" wasm="":
    rustup target list --installed | grep -qx wasm32-unknown-unknown || rustup target add wasm32-unknown-unknown
    cargo build --release --target wasm32-unknown-unknown --manifest-path examples/csd-wasm/program/Cargo.toml
    cargo run --release --example csd-wasm --features sim,cs-wasm -- "{{wasm}}" "{{text}}"

# the drive as a PCIe function on this Linux machine (needs the PCIem kernel module and root)
pciem:
    scripts/pciem_build.sh
    sudo pciem-host/target/release/pciem-host

rp2350:
    cd boards/pico2 && cargo run --release

# every library configuration that is checked on the host
check-all:
    cargo check --release --lib
    cargo check --release --lib --no-default-features --features minimal
    cargo check --release --lib --no-default-features --features minimal,log-text   # the firmware log ring (critical-section mutex) without std
    cargo check --release --lib --no-default-features --features pcie,format   # a bare drive: no keep alive, coalescing, LEDs, directives, rate limits
    cargo check --release --lib --no-default-features --features pciem
    cargo check --release --lib --no-default-features --features pciem-linux   # the /dev/pciem backend (libc FFI, the event ring)
    cargo check --release --lib --features target-rp2350
    cargo check --release --lib --features target-sim
    cargo check --release --lib --features std,kv-redb-mem
    cargo check --release --lib --features kv-stub

# the key-value backends: host builds of each, and redb-mem and nand as no_std for the RP2350 (needs the thumbv8m.main-none-eabihf target)
check-kv:
    cargo check --release --lib --features sim
    cargo check --release --lib --features sim,kv-redb-mem
    cargo check --release --lib --features sim,kv-stub
    cargo check --release --lib --features sim,kv-nand
    cargo check --release --lib --target thumbv8m.main-none-eabihf --no-default-features --features target-rp2350,kv-redb-mem
    cargo check --release --lib --target thumbv8m.main-none-eabihf --no-default-features --features target-rp2350,kv-nand

# fio-like stress over NVMe/TCP loopback with data verification, no root needed (src/bin/nvmf_stress.rs; e.g. `just stress --seconds 60`)
stress *args:
    cargo run --release --features sim,tcp --bin nvmf-stress -- {{args}}

# real fio through the Linux NVMe/TCP initiator (needs fio, nvme-cli, sudo; scripts/fio_stress.sh).  RUNTIME=s per phase [60]
fio-stress runtime="60":
    RUNTIME={{runtime}} scripts/fio_stress.sh

# what the emulator costs: simulated workloads (virtual vs real speed, timer work) and NVMe/TCP QD1 over loopback (docs/TIMING_REMOVAL.md)
bench-timing part="":
    cargo run --release --features sim,tcp --bin timing-bench -- {{part}}

# the key-value tests on one backend: redb-file | redb-mem | nand | stub (docs/KV.md)
test-kv backend="redb-file":
    cargo test --release --features sim,kv-{{backend}} --test kv_tests --test kv_persist_tests --test kv_stub_tests --test shell_kv_tests --test ns_tests

# the key-value tests on every backend
test-kv-all:
    just test-kv redb-file
    just test-kv redb-mem
    just test-kv nand
    just test-kv stub

sed_bare := "sim,shell,otp,encryption,crypto-erase,nsmgmt,format,sanitize"

# the self-encrypting drive (docs/ENCRYPTION.md) in its three shapes: with Opal (keys per locking range), without (keys per namespace),
# and on the null cipher
# the NAND controller with each ECC backend (docs/NANDCTL.md): BCH, then LDPC (labrador-ldpc)
test-ecc:
    cargo test --release --features sim --test ecc_tests --test bch_tests --test nandctl_tests
    cargo test --release --features sim,ecc-ldpc --test ecc_tests --test ldpc_tests --test nandctl_tests

test-sed:
    cargo test --release --features sim --test encryption_tests
    cargo test --release --features sim --lib -- crypto::
    cargo test --release --no-default-features --features {{sed_bare}} --test encryption_tests
    cargo test --release --no-default-features --features {{sed_bare}} --lib -- crypto::
    cargo test --release --features sim,cipher-null --test encryption_tests

# Standalone key-value server: NVMe/TCP target (NSID 4 = key-value namespace) + telnet console; backend = redb-file | redb-mem | nand | stub
kv-server backend="redb-file" listen="127.0.0.1:4420" console="127.0.0.1:2323":
    cargo run --release --features sim,tcp,telnet,kv-{{backend}} --bin nvmf-server -- --listen {{listen}} --telnet {{console}}

# how the vfio-user server is built (`vfio-user` and `qemu`)
vfio_user_build := "--release --features sim,vfio-user --bin vfio-user-nvme"

# the drive as a PCI NVMe device of a QEMU guest over vfio-user (QEMU 10.1+, guest memory shared: docs/VFIO_USER.md)
vfio-user socket="/tmp/nvme-rs.sock":
    cargo run {{vfio_user_build}} -- --socket {{socket}}

# e.g.  just qemu -drive file=guest.qcow2,if=virtio -nographic        (QEMU=..., QEMU_MEM=..., NVME_RS_SOCK=... override the defaults)
# Starts `just vfio-user`'s server, then QEMU with ARGS (your guest disk, kernel, ...); the server stops when QEMU exits.
# the drive as a PCI NVMe device of a QEMU guest, server and QEMU in one (QEMU 10.1+: vfio-user-pci)
qemu *args:
    #!/usr/bin/env bash
    set -euo pipefail
    qemu="${QEMU:-qemu-system-x86_64}"; mem="${QEMU_MEM:-2G}"; sock="${NVME_RS_SOCK:-/tmp/nvme-rs.sock}"
    if ! "$qemu" -device help 2>/dev/null | grep -q '"vfio-user-pci"'; then
        echo "$qemu has no vfio-user-pci device: QEMU 10.1 or later is needed ($("$qemu" --version 2>/dev/null | head -1 || echo "$qemu not found")); set QEMU=/path/to/qemu-system-x86_64" >&2
        exit 1
    fi
    cargo build {{vfio_user_build}}
    target/release/vfio-user-nvme --socket "$sock" & server=$!
    trap 'kill $server 2>/dev/null || true' EXIT
    for _ in $(seq 100); do [ -S "$sock" ] && break; kill -0 $server 2>/dev/null || exit 1; sleep 0.1; done
    [ -S "$sock" ] || { echo "the server did not create $sock" >&2; exit 1; }
    kvm=(); [ -w /dev/kvm ] && kvm=(-enable-kvm)
    # guest memory must be shared: the server maps it from the descriptors QEMU sends (docs/VFIO_USER.md)
    "$qemu" "${kvm[@]}" -m "$mem" -object memory-backend-memfd,id=mem,size="$mem",share=on -machine q35,memory-backend=mem \
        -device '{"driver":"vfio-user-pci","socket":{"type":"unix","path":"'"$sock"'"}}' {{args}}

# the key-value server with the keys (redb, in DIR/kv) and the drive (namespace table, settings) kept in DIR between runs
kv-server-dir dir="my-kv" listen="127.0.0.1:4420" console="127.0.0.1:2323":
    SSD_KV_REDB_DIR={{dir}}/kv cargo run --release --features sim,tcp,telnet,file-media,kv-redb-file --bin nvmf-server -- --dir {{dir}} --listen {{listen}} --telnet {{console}}

# the console of a running `just kv-server` (same as `just fabrics-console`)
kv-console port="2323":
    telnet 127.0.0.1 {{port}}

# NVMe/TCP target with a telnet console on this machine (docs/NVMETCP.md).  `just fabrics` listens on 127.0.0.1:4420, console on 2323.
fabrics listen="127.0.0.1:4420" console="127.0.0.1:2323":
    cargo run --release --features sim,tcp,telnet --bin nvmf-server -- --listen {{listen}} --telnet {{console}}

# the same, reachable from other machines (the console has NO authentication: trusted networks only)
fabrics-lan:
    cargo run --release --features sim,tcp,telnet --bin nvmf-server -- --listen 0.0.0.0:4420 --telnet 0.0.0.0:2323

# the same with the drive kept in a directory between runs
fabrics-dir dir="my-drive":
    cargo run --release --features sim,tcp,telnet,file-media --bin nvmf-server -- --dir {{dir}}

# the console of a running `just fabrics`
fabrics-console port="2323":
    telnet 127.0.0.1 {{port}}

# connect the Linux initiator to a running `just fabrics` (needs nvme-cli, root and the nvme-tcp module)
fabrics-connect addr="127.0.0.1" port="4420":
    sudo modprobe nvme-tcp
    sudo nvme connect -t tcp -a {{addr}} -s {{port}} -n nqn.2024-01.org.example:ssd-dma-fw

# ask the discovery controller of a running `just fabrics` which subsystems it offers (needs nvme-cli, root and the nvme-tcp module)
fabrics-discover addr="127.0.0.1" port="4420":
    sudo modprobe nvme-tcp
    sudo nvme discover -t tcp -a {{addr}} -s {{port}}

fabrics-disconnect:
    sudo nvme disconnect -n nqn.2024-01.org.example:ssd-dma-fw
