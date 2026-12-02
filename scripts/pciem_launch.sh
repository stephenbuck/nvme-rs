#!/usr/bin/env bash
# Load the PCIem module, start pciem-host in the background, rescan the PCI bus.  Needs root.
# UNTESTED against the real module.  Warning: this makes a *test* NVMe device appear on the machine you run it on;
# use a VM or a disposable box, and never point anything you care about at it.
#   PCIEM_SRC=/path/to/pciem  sudo scripts/pciem_launch.sh
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run as root" >&2; exit 1; }
here="$(cd "$(dirname "$0")/.." && pwd)"
src="${PCIEM_SRC:-$here/../pciem}"
ko="$(find "$src" -name 'pciem*.ko' 2>/dev/null | head -1 || true)"
bin="$here/pciem-host/target/release/pciem-host"
state="${PCIEM_STATE:-/run/pciem-host}"
[ -x "$bin" ] || { echo "build first: scripts/pciem_build.sh" >&2; exit 1; }
if ! lsmod | grep -q '^pciem'; then
  [ -n "$ko" ] || { echo "pciem module not loaded and no .ko found under $src" >&2; exit 1; }
  insmod "$ko"
fi
[ -e /dev/pciem ] || { echo "/dev/pciem missing after loading the module" >&2; exit 1; }
modprobe nvme 2>/dev/null || true
mkdir -p "$state"
if [ -f "$state/pid" ] && kill -0 "$(cat "$state/pid")" 2>/dev/null; then
  echo "already running (pid $(cat "$state/pid"))"; exit 0
fi
nohup "$bin" --dev /dev/pciem >"$state/log" 2>&1 &
echo $! >"$state/pid"
sleep 1
kill -0 "$(cat "$state/pid")" 2>/dev/null || { echo "pciem-host exited; log:" >&2; cat "$state/log" >&2; exit 1; }
echo 1 >/sys/bus/pci/rescan || true
sleep 2
echo "pciem-host pid $(cat "$state/pid"), log $state/log"
command -v nvme >/dev/null && nvme list || ls /dev/nvme* 2>/dev/null || echo "no /dev/nvme* yet: see dmesg and $state/log"
