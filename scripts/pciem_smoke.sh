#!/usr/bin/env bash
# Smoke test against the running device: identify, smart-log, a write/read round trip.  Needs root and nvme-cli.
# UNTESTED.  Writes to namespace 1 of the *emulated* controller only.
set -euo pipefail
ctrl="${1:-$(ls /dev/nvme[0-9]* 2>/dev/null | grep -E '^/dev/nvme[0-9]+$' | tail -1)}"
[ -n "$ctrl" ] || { echo "no NVMe controller found" >&2; exit 1; }
ns="${ctrl}n1"
echo "== id-ctrl $ctrl =="; nvme id-ctrl "$ctrl" | head -12
echo "== smart-log =="; nvme smart-log "$ctrl" | head -8
if [ -b "$ns" ]; then
  echo "== round trip on $ns =="
  tmp="$(mktemp)"; trap 'rm -f "$tmp" "$tmp.out"' EXIT
  head -c 8192 /dev/urandom >"$tmp"
  nvme write "$ns" --start-block=0 --block-count=1 --data-size=4096 --data="$tmp"
  nvme read  "$ns" --start-block=0 --block-count=1 --data-size=4096 --data="$tmp.out"
  cmp <(head -c 4096 "$tmp") "$tmp.out" && echo "round trip OK"
else
  echo "$ns is not a block device (namespace not attached?)" >&2
fi
