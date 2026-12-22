#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

rm -f logs/telemetry.jsonl
./run.sh 80 --realtime >/dev/null &
controller_pid=$!
cleanup() { kill "$controller_pid" 2>/dev/null || true; wait "$controller_pid" 2>/dev/null || true; }
trap cleanup EXIT

for _ in $(seq 1 40); do [[ -s logs/telemetry.jsonl ]] && break; sleep 0.1; done
[[ -s logs/telemetry.jsonl ]]
send_control() { printf '%s' "$1" > /dev/udp/127.0.0.1/39002; }
send_control 'SPEED 60'
sleep 0.15
send_control 'CHARGE 19'
sleep 0.15
send_control 'COOLANT 95'
sleep 0.25
send_control 'COOLANT 78'
sleep 0.25
send_control 'BATTERY_TEMP 65'
sleep 0.25
sleep 0.25
sleep 0.25

python3 - <<'PY'
import json
from pathlib import Path

rows = [json.loads(line) for line in Path('logs/telemetry.jsonl').read_text().splitlines() if line.strip()]
if not any(row['coolant_temperature'] == 95.0 and row['fan'] == 'ON' for row in rows): raise SystemExit('missing coolant 95/fan ON acknowledgment')
if not any(row['coolant_temperature'] == 78.0 and row['fan'] == 'OFF' for row in rows): raise SystemExit('missing coolant 78/fan OFF acknowledgment')
if not any(row['battery_temperature'] == 65.0 and row['state'] == 'STOPPED' and 'P0A7E' in row['faults'] for row in rows): raise SystemExit('missing battery safety reaction')
if not any(row['charge'] == 19.0 and 'LOW_BATTERY' in row['warnings'] for row in rows): raise SystemExit('missing low-battery reaction')
if not any(row['driver_request_speed'] == 60.0 for row in rows): raise SystemExit('missing driver-request speed')
if 'CONTROL_ACCEPT' not in Path('logs/smartev.log').read_text(): raise SystemExit('missing accepted command log')
print('PASS: manual C inputs, safety reactions, and acknowledgments')
PY
