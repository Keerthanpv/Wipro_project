#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
RESULTS_DIR="$(mktemp -d)"
trap 'rm -rf "$RESULTS_DIR"' EXIT

./run.sh --scenario=scenario.conf >/dev/null
cp logs/smartev.log "$RESULTS_DIR/smartev-80.log"
cp logs/gps.csv "$RESULTS_DIR/gps-80.csv"

./run.sh 21 --scenario=scenario.conf >/dev/null
cp logs/smartev.log "$RESULTS_DIR/smartev-21.log"
cp logs/gps.csv "$RESULTS_DIR/gps-21.csv"

for result in "$RESULTS_DIR/smartev-80.log" "$RESULTS_DIR/smartev-21.log"; do
  grep -q 'SCENARIO source=scenario.conf' "$result"
  grep -q 'SCHEDULER task=dashboard' "$result"
  grep -q 'SCHEDULER task=route_gps' "$result"
  grep -q 'SAFETY_HEARTBEAT' "$result"
  grep -q 'ROUTE_UPDATE' "$result"
  grep -q 'SECURITY_REJECT' "$result"
  grep -q 'SECURITY_ALERT' "$result"
  grep -q 'OBD tick=60' "$result"
  grep -q 'P0A7E' "$result"
  grep -q 'V2V_ACCEPT tick=35' "$result"
  if [[ "$result" == *smartev-80.log ]]; then
    grep -q 'SUMMARY final_state=CRUISE' "$result"
  else
    grep -q 'SUMMARY final_state=STOPPED' "$result"
    grep -q 'SAFETY_STOP.*reason=zero_battery' "$result"
  fi
  awk '/DASHBOARD.*state=STOPPED/ { if ($0 !~ /speed= *0\.0/ || $0 !~ /pwm= *0\.0/) bad=1 } END { exit bad }' "$result"
done

grep -q 'SENSOR_FUSION tick=20 lidar=18.00 camera=19.00 fused=18.20 ttc=1.820 result=BRAKE' "$RESULTS_DIR/smartev-80.log"
grep -q 'REGEN' "$RESULTS_DIR/smartev-80.log"
grep -q 'A_STAR tick=0 planned_nodes=' "$RESULTS_DIR/smartev-80.log"
grep -q 'A_STAR tick=25 planned_nodes=' "$RESULTS_DIR/smartev-80.log"
grep -q 'ROUTE_VISUAL tick=0' "$RESULTS_DIR/smartev-80.log"
grep -q 'ROUTE_VISUAL tick=25' "$RESULTS_DIR/smartev-80.log"
grep -q '^0,0,0,' "$RESULTS_DIR/gps-80.csv"
grep -q '^0,0,0,' "$RESULTS_DIR/gps-21.csv"
grep -q 'FAULT_CLEAR_REJECT tick=60' "$RESULTS_DIR/smartev-80.log"
grep -q 'FAULT_CLEAR_ACCEPT tick=65' "$RESULTS_DIR/smartev-80.log"
grep -q 'DASHBOARD t=35.*state=SLOW' "$RESULTS_DIR/smartev-80.log"
grep -q 'DASHBOARD t=40.*state=CRUISE' "$RESULTS_DIR/smartev-80.log"
grep -q 'DASHBOARD t=45.*fan=ON' "$RESULTS_DIR/smartev-80.log"
grep -q 'DASHBOARD t=50.*fan=OFF' "$RESULTS_DIR/smartev-80.log"
for tick in 35 36 37 38 39; do
  grep -q "V2V_SPEED tick=$tick" "$RESULTS_DIR/smartev-80.log"
done

while read -r pwm; do
  awk -v p="$pwm" 'BEGIN { exit !(p >= 0 && p <= 100) }'
done < <(sed -n 's/.*DASHBOARD.*pwm= *\([0-9.]*\).*/\1/p' "$RESULTS_DIR/smartev-80.log")

speed36="$(sed -n 's/V2V_SPEED tick=36 speed= *\([0-9.]*\).*/\1/p' "$RESULTS_DIR/smartev-80.log")"
awk -v actual="$speed36" 'BEGIN { exit !(actual <= 20.0) }'

if ./run.sh --scenario=tests/invalid_scenario.conf >"$RESULTS_DIR/invalid.txt" 2>&1; then
  echo 'FAIL: invalid scenario was accepted' >&2
  exit 1
fi

./run.sh 80 --live >"$RESULTS_DIR/live.txt"
grep -q 'SmartEV LIVE DASHBOARD' "$RESULTS_DIR/live.txt"

./run.sh --scenario=tests/reachable_scenario.conf >/dev/null
grep -q 'A_STAR tick=0 planned_nodes=' logs/smartev.log
grep -q 'A_STAR tick=25 planned_nodes=' logs/smartev.log
! grep -q 'A_STAR_FAILURE tick=25' logs/smartev.log

./run.sh --scenario=tests/unreachable_scenario.conf >/dev/null
grep -q 'A_STAR_FAILURE tick=0 reason=blocked_start_or_goal' logs/smartev.log

./run.sh --scenario=tests/priority_conflict.conf >/dev/null
grep -q 'DASHBOARD t=20.*speed= *0\.0.*pwm= *0\.0.*state=STOPPED' logs/smartev.log
! grep -q 'V2V_SPEED' logs/smartev.log
grep -q 'FAULT_STORE.*P0A7E' logs/smartev.log
echo 'PASS: SmartEV smoke test'
