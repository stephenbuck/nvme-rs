#!/usr/bin/env bash
# Build the PCIem kernel module (from a PCIem checkout) and the pciem-host binary.
# UNTESTED: written without the module or network available.
#   PCIEM_SRC=/path/to/pciem  scripts/pciem_build.sh
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
src="${PCIEM_SRC:-$here/../pciem}"
if [ ! -d "$src" ]; then
  echo "PCIem sources not found at $src; clone https://github.com/cakehonolulu/pciem and set PCIEM_SRC" >&2
  exit 1
fi
echo "== kernel module (needs headers for $(uname -r), gcc >= 12) =="
make -C "$src" -j"$(nproc)"
echo "== pciem-host =="
( cd "$here/pciem-host" && cargo build --release )
echo "module: $(find "$src" -name 'pciem*.ko' | head -1)"
echo "binary: $here/pciem-host/target/release/pciem-host"
