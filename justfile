# Recipes for every target (docs/BOARDS.md).  `just --list` shows them.  Board recipes need the ARM target and probe-rs installed; none was run here.
default:
    @just --list

# simulator shell
sim:
    cargo run --release --features sim,telnet,usb --bin shell -- --supervised

# the whole test suite on the simulator
test:
    cargo test --release

# the drive as a PCIe function on this Linux machine (needs the PCIem kernel module and root)
pciem:
    scripts/pciem_build.sh
    sudo pciem-host/target/release/pciem-host

rp2040:
    cd board-rp2040 && cargo run --release

rp2350:
    cd board-pico2 && cargo run --release

# every library configuration that is checked on the host
check-all:
    cargo check --release --lib
    cargo check --release --lib --no-default-features --features minimal
    cargo check --release --lib --no-default-features --features pciem
    cargo check --release --lib --features target-rp2040
    cargo check --release --lib --features target-rp2350
    cargo check --release --lib --features target-sim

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
