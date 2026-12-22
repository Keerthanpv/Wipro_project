#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"
mkdir -p logs bin
make clean >/dev/null 2>&1 || true
make

START_CHARGE=""
if [[ "${1:-}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  START_CHARGE="$1"
  shift
fi
EXTRA_ARGS=("$@")
STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
if [[ -f logs/smartev.log ]]; then
  cp logs/smartev.log "logs/smartev-${STAMP}.previous.log"
fi
if [[ -f logs/gps.csv ]]; then
  cp logs/gps.csv "logs/gps-${STAMP}.previous.csv"
fi
if [[ -n "$START_CHARGE" ]]; then
  exec ./bin/smartev "$START_CHARGE" "${EXTRA_ARGS[@]}"
else
  exec ./bin/smartev "${EXTRA_ARGS[@]}"
fi
