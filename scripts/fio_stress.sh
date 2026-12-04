#!/usr/bin/env bash
# fio stress against nvme-rs through the Linux NVMe/TCP initiator (`just fio-stress`; job file scripts/fio/stress.fio).
#
# Starts `nvmf-server` on loopback, connects the kernel initiator to it, runs fio on the new namespace, then disconnects and stops the
# server, printing the server's counters and any kernel nvme messages from the run.  Needs fio, nvme-cli and root for `nvme connect`
# and fio on the device (sudo is called for those steps only).  Only the emulated drive is written.
#
# Environment: RUNTIME (seconds per fio phase, default 60), PORT (default 4430), CONSOLE (telnet port, default 2330),
#              FIO_ARGS (extra fio options, e.g. "--section=verify-randwrite").
set -euo pipefail
cd "$(dirname "$0")/.."
runtime="${RUNTIME:-60}"; port="${PORT:-4430}"; console="${CONSOLE:-2330}"
nqn="nqn.2024-01.org.example:ssd-dma-fw"
for t in fio nvme; do command -v "$t" >/dev/null || { echo "$t is not installed (sudo apt install ${t/nvme/nvme-cli})" >&2; exit 1; }; done
if nvme list-subsys 2>/dev/null | grep -q "$nqn"; then
    echo "$nqn is already connected (a running 'just fabrics'?): disconnect it first" >&2; exit 1
fi

cargo build --release --features sim,tcp,telnet --bin nvmf-server
target/release/nvmf-server --listen "127.0.0.1:$port" --telnet "127.0.0.1:$console" >/tmp/nvme-rs-fio-server.log 2>&1 & server=$!
connected=0
cleanup() {
    [ "$connected" = 1 ] && sudo nvme disconnect -n "$nqn" >/dev/null 2>&1 || true
    kill "$server" 2>/dev/null || true
}
trap cleanup EXIT
for _ in $(seq 50); do (exec 3<>"/dev/tcp/127.0.0.1/$port") 2>/dev/null && break; kill -0 $server 2>/dev/null || { cat /tmp/nvme-rs-fio-server.log >&2; exit 1; }; sleep 0.1; done

sudo modprobe nvme-tcp
before=$(ls /sys/block | grep -E '^nvme[0-9]+n[0-9]+$' || true)
marker="nvme-rs fio-stress $(date +%s)"; echo "$marker" | sudo tee /dev/kmsg >/dev/null || true
sudo nvme connect -t tcp -a 127.0.0.1 -s "$port" -n "$nqn"
connected=1
dev=""
for _ in $(seq 50); do
    for b in $(ls /sys/block | grep -E '^nvme[0-9]+n[0-9]+$' || true); do
        echo "$before" | grep -qx "$b" && continue
        grep -qs "$nqn" "/sys/block/$b/device/subsysnqn" && dev="/dev/$b"
    done
    [ -n "$dev" ] && break; sleep 0.1
done
[ -n "$dev" ] || { echo "no block device appeared for $nqn" >&2; exit 1; }
echo "== $dev ($(cat /sys/block/${dev#/dev/}/size) sectors), $runtime s per phase"

status=0
sudo env DEV="$dev" RUNTIME="$runtime" fio ${FIO_ARGS:-} scripts/fio/stress.fio || status=$?

echo "== server counters"
{ exec 3<>"/dev/tcp/127.0.0.1/$console" && printf 'tcp conns\nfabrics\nexit\n' >&3 && timeout 3 cat <&3; } 2>/dev/null | tr -d '\r' | grep -v '^\s*$' | tail -40 || echo "(console not reachable)"
echo "== kernel messages since the start"
sudo dmesg | sed -n "/$marker/,\$p" | grep -iE 'nvme|tcp' | tail -40 || true
[ "$status" = 0 ] && echo "fio-stress: PASSED" || echo "fio-stress: FAILED (fio exit $status)"
exit "$status"
