#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

rm -f logs/telemetry.jsonl
./run.sh 80 --realtime >/dev/null &
controller_pid=$!
cleanup() {
  kill "$controller_pid" 2>/dev/null || true
  wait "$controller_pid" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 40); do
  [[ -s logs/telemetry.jsonl ]] && break
  sleep 0.1
done
[[ -s logs/telemetry.jsonl ]]

send_control() { printf '%s' "$1" > /dev/udp/127.0.0.1/39002; }
latest_tick() { tail -n 1 logs/telemetry.jsonl | sed -n 's/.*"tick":\([0-9][0-9]*\).*/\1/p'; }

send_control PAUSE
sleep 1.2
paused_tick="$(latest_tick)"
sleep 1.2
[[ "$(latest_tick)" == "$paused_tick" ]]
grep -q '"simulation_status":"PAUSED"' logs/telemetry.jsonl

send_control STEP
sleep 0.4
step_tick="$(latest_tick)"
[[ "$step_tick" -eq $((paused_tick + 1)) ]]
grep -q '"simulation_status":"PAUSED"' logs/telemetry.jsonl

send_control RESUME
sleep 1.2
[[ "$(latest_tick)" -gt "$step_tick" ]]

send_control STOP
sleep 1.0
stop_tick="$(latest_tick)"
grep -q '"simulation_status":"STOPPED"' logs/telemetry.jsonl
sleep 1.0
[[ "$(latest_tick)" -gt "$stop_tick" ]]

send_control RELEASE_STOP
sleep 0.5
grep -q 'CONTROL_ACCEPT.*command=RELEASE_STOP' logs/smartev.log
send_control PAUSE
sleep 0.5
grep -q 'CONTROL_ACCEPT.*command=PAUSE' logs/smartev.log
echo 'PASS: live control pause/resume/step/stop test'
