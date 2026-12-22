#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

port="${SMARTEV_TEST_PORT:-8781}"
SMARTEV_UI_PORT="$port" python3 ui/bridge_server.py >/tmp/smartev-bridge-test.log 2>&1 &
bridge_pid=$!
cleanup() {
  curl -fsS "http://127.0.0.1:${port}/api/live/stop" >/dev/null 2>&1 || true
  kill "$bridge_pid" 2>/dev/null || true
  wait "$bridge_pid" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 40); do
  if curl -fsS "http://127.0.0.1:${port}/api/status" >/dev/null 2>&1; then break; fi
  sleep 0.1
done

start="$(curl -fsS "http://127.0.0.1:${port}/api/live/start?charge=80&scenario=scenario.conf")"
echo "$start" | grep -q '"ok": true\|"ok":true'

pause="$(curl -fsS "http://127.0.0.1:${port}/api/live/control?command=pause")"
echo "$pause" | grep -q '"confirmed": true\|"confirmed":true'
echo "$pause" | grep -q 'command=PAUSE'

step="$(curl -fsS "http://127.0.0.1:${port}/api/live/control?command=step")"
echo "$step" | grep -q '"confirmed": true\|"confirmed":true'
echo "$step" | grep -q 'command=STEP'

resume="$(curl -fsS "http://127.0.0.1:${port}/api/live/control?command=resume")"
echo "$resume" | grep -q '"confirmed": true\|"confirmed":true'
echo "$resume" | grep -q 'command=RESUME'

stop="$(curl -fsS "http://127.0.0.1:${port}/api/live/control?command=stop")"
echo "$stop" | grep -q '"confirmed": true\|"confirmed":true'
echo "$stop" | grep -q 'command=STOP'

release="$(curl -fsS "http://127.0.0.1:${port}/api/live/control?command=release_stop")"
echo "$release" | grep -q '"confirmed": true\|"confirmed":true'
echo "$release" | grep -q 'command=RELEASE_STOP'

coolant="$(curl -fsS "http://127.0.0.1:${port}/api/live/control?command=coolant&value=95")"
echo "$coolant" | grep -q '"confirmed": true\|"confirmed":true'
echo "$coolant" | grep -q '"coolant_temperature": 95.0\|"coolant_temperature":95.0'
battery="$(curl -fsS "http://127.0.0.1:${port}/api/live/control?command=battery_temp&value=65")"
echo "$battery" | grep -q '"confirmed": true\|"confirmed":true'
echo "$battery" | grep -q 'P0A7E'
charge="$(curl -fsS "http://127.0.0.1:${port}/api/live/control?command=charge&value=19")"
echo "$charge" | grep -q '"confirmed": true\|"confirmed":true'
speed="$(curl -fsS "http://127.0.0.1:${port}/api/live/control?command=speed&value=60")"
echo "$speed" | grep -q '"driver_request_speed": 60.0\|"driver_request_speed":60.0'
echo 'PASS: bridge live command acknowledgments'
