#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
RESULTS_DIR="$(mktemp -d)"
trap 'rm -rf "$RESULTS_DIR"' EXIT

./run.sh 80 --scenario=scenario.conf >/dev/null
cp logs/telemetry.jsonl "$RESULTS_DIR/telemetry.jsonl"

python3 - "$RESULTS_DIR/telemetry.jsonl" <<'PY'
import json
import sys

rows = {}
with open(sys.argv[1], encoding="utf-8") as stream:
    for line in stream:
        if line.strip():
            row = json.loads(line)
            rows.setdefault(row["tick"], row)

def check(tick, field, expected):
    actual = rows[tick][field]
    if actual != expected:
        raise SystemExit(f"tick {tick} {field}: expected {expected}, got {actual}")

check(45, "coolant_temperature", 95.0)
check(50, "coolant_temperature", 78.0)
check(55, "battery_temperature", 65.0)
check(65, "battery_temperature", 40.0)
check(45, "fan", "ON")
check(50, "fan", "OFF")
if "P0A7E" not in rows[55]["faults"]:
    raise SystemExit(f"tick 55 faults: expected P0A7E, got {rows[55]['faults']}")
if rows[65]["faults"]:
    raise SystemExit(f"tick 65 faults: expected clear after cooling, got {rows[65]['faults']}")
for tick in (45, 50, 55, 65):
    for field in ("charge", "battery_temperature", "coolant_temperature", "fan", "faults"):
        if field not in rows[tick]:
            raise SystemExit(f"tick {tick} missing telemetry field {field}")
print("PASS: C telemetry temperature, charge, fan and fault fields")
PY

grep -q 'id="liveChargeValue"' ui/index.html
grep -q 'id="liveBatteryTempValue"' ui/index.html
grep -q 'id="liveCoolantValue"' ui/index.html
grep -q 'state.battery.toFixed' ui/app.js
grep -q 'state.coolant.toFixed' ui/app.js
grep -q 'state.charge.toFixed' ui/app.js
grep -q 'battery_temperature' ui/app.js
grep -q 'coolant_temperature' ui/app.js
[[ "$(grep -c 'CAN_ACCEPT tick=25 id=0x160 row=4 col=7 checksum=valid' logs/smartev.log)" -eq 1 ]]
! grep -Eq 'CAN_ACCEPT tick=(0|[1-9]|1[0-9]|2[0-4]) id=0x160' logs/smartev.log
grep -q 'ROUTE_PROGRESS t=30.*current=(0,4).*next=(0,3).*direction=LEFT' logs/smartev.log
echo 'PASS: dashboard live telemetry bindings present'
