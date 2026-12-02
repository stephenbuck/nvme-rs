#!/usr/bin/env bash
# Stop pciem-host, remove the PCI function, optionally unload the module (PCIEM_UNLOAD=1).  Needs root.  UNTESTED.
set -euo pipefail
state="${PCIEM_STATE:-/run/pciem-host}"
if [ -f "$state/pid" ]; then
  kill "$(cat "$state/pid")" 2>/dev/null || true
  rm -f "$state/pid"
fi
sleep 1
[ "${PCIEM_UNLOAD:-0}" = 1 ] && rmmod pciem 2>/dev/null || true
echo "stopped"
