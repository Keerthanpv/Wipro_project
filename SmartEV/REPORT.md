# SmartEV Challenge Report

## Executive summary

SmartEV models a driver-assistance controller for a 70-second electric-vehicle test drive. The design prioritises deterministic safety behaviour, observable diagnostics, and separation between sensing and control. The result is a Linux-compatible C application that can be compiled and demonstrated in WSL without external libraries.

## Architecture

```text
sensor child --CAN-style frames/pipe--> controller parent --logs--> smartev.log
       \------ UDP BRAKE on 127.0.0.1:39001 ------/       \-----> gps.csv
```

The child owns the scenario timeline. The parent validates every frame's structure and XOR integrity before dispatching it through a function-pointer table; this is an integrity check, not cryptographic authentication. A cooperative scheduler table runs GPS, dashboard, and OBD tasks when their periods are due. The editable `scenario.conf` supports surprise-round changes without recompiling.

Live browser telemetry is emitted by the C parent as one JSON object per simulated tick in `logs/telemetry.jsonl`. The Python bridge exposes the latest object through `/api/status`; it does not create a second vehicle simulation. Windows-to-WSL control commands are routed into the WSL UDP namespace.

The live process lifecycle uses `exec` in `run.sh`, so the tracked process is the C controller rather than a shell wrapper. This prevents orphaned controllers and stale UDP listeners during reset or test cleanup. The bridge waits for a matching `CONTROL_ACCEPT`/`CONTROL_REJECT` log record before returning a command result.

## Safety and controls

The state machine is `CRUISE`, `SLOW`, `BRAKE`, and `STOPPED`. The effective priority is battery over-temperature, obstacle, V2V warning, low battery, then driver request. An overheated battery stores DTC `P0A7E`, stops the vehicle, and cannot be cleared unless battery temperature is at most 60 °C.

The PID loop converts speed error to 0–100% PWM. Battery charge is estimated by coulomb counting with a 50 Ah battery and 100 A nominal drive current. Regenerative braking adds 0.02% charge per km/h lost.

## Requirement, function, and test-result matrix

| Requirement | Function or module | Test result/evidence |
|---|---|---|
| Wake and dashboard | `task_dashboard`, scheduler table | **PASS** — dashboard at 0, 5, 10... seconds; `--live` tested |
| 90 km/h highway request | `handle_speed`, `pid_step` | **PASS** — target becomes 90 km/h at tick 10; PWM remains 0–100% |
| 21% low-charge proof | `control_tick` charge limit | **PASS** — `./run.sh 21`; actual speed is limited to 30 km/h |
| Obstacle fusion | `fused_distance`, `control_tick` | **PASS** — fused distance 18.20 m, TTC 1.820 s, BRAKE logged |
| Road closure | `handle_road`, `route_plan` | **PASS** — initial A* has 15 nodes; cell (4,7) updates the map and tick-25 replanning produces an 19-node alternative route |
| GPS logging | `task_route_gps` | **PASS** — tick 0 is (0,0); rows are emitted every configured period; stationary cells do not move |
| V2V BRAKE | UDP receiver and `v2v_until_tick` | **PASS** — accepted at tick 35, SLOW through tick 39, actual speed decelerates toward 20 km/h |
| Thermal safety | `handle_temperature`, fault list | **PASS** — P0A7E, zero speed/PWM, fan hysteresis, OBD at tick 60, clear at <=60 C |
| Network attack | `receive_tick` | **PASS** — unknown ID, exact-length failure, per-ID flood, checksum rejection |
| Scheduler requirement | `SchedulerTask[]`, `run_scheduler` | **PASS** — dashboard, GPS, and OBD tasks emit scheduler records |
| Build quality | `Makefile` | **PASS** — GCC `-Wall -Wextra -Wpedantic` clean build |

### Route-map note

The supplied challenge map uses row 5 `..####..`. The initial route is reachable with 15 nodes. After the `(4,7)` closure, replanning from the current cell produces an 19-node alternative route. A separate test changes the goal to blocked cell `(1,1)` and verifies `A_STAR_FAILURE reason=blocked_start_or_goal`, so unreachable destinations are handled explicitly.

### Navigation evidence from the official 80% run

The car is intentionally not accelerated to force `(7,7)` within 70 seconds. The GPS trace follows the active A* path and records one movement opportunity every five seconds:

| Tick | Cell | Direction / result |
|---:|---|---|
| 0 | `(0,0)` | Initial A* path, next `(0,1)` |
| 5 | `(0,1)` | RIGHT |
| 10 | `(0,2)` | RIGHT |
| 15 | `(0,3)` | RIGHT |
| 20 | `(0,4)` | RIGHT; obstacle braking begins |
| 25 | `(0,4)` | Road `(4,7)` closed; A* replanned, next `(0,3)` |
| 35 | `(0,3)` | LEFT on the recalculated alternate route |
| 50 | `(0,0)` | DOWN toward the alternate corridor |
| 65 | `(1,0)` | DOWN; thermal stop/resume has limited movement |

The apparent return toward the start is therefore expected: the closure blocks the original right-hand corridor, so the valid recalculated route must backtrack to the left-hand corridor. `ROUTE_PROGRESS` records the current cell, next cell, path step, remaining Manhattan distance, and direction in `logs/smartev.log`.

## Surprise-round examples

- LiDAR has variance 0.04 and camera has variance 0.16, so LiDAR receives four times the weight. If LiDAR changes from 18.0 m to 30.0 m while camera remains 19.0 m, the fused distance moves closer to the LiDAR reading; the TTC decision should be recalculated.
- If battery temperature is changed to 61 °C at tick 45, the controller enters `STOPPED` immediately and stores `P0A7E`.
- If starting charge is 21%, continued driving crosses the low-battery threshold and the target is limited to 30 km/h.

## Bonus marks

- **Scenario file, 4 marks:** `scenario.conf` is parsed at startup using `scenario_load`; use `--scenario=path` to select another file.
- **Live dashboard, 3 marks:** `./run.sh 80 --live` prints the dashboard with ANSI refresh while preserving the normal log.
- **Useful safety feature, 3 marks:** a sensor heartbeat sequence is validated every tick; a mismatch forces `STOPPED`. This is in addition to frame integrity checks, flood detection, fail-safe thermal shutdown, DTC handling, and safety-priority arbitration.

## Interactive live-control verification

| Test | Evidence | Result |
|---|---|---|
| Per-tick telemetry | `logs/telemetry.jsonl`, `/api/status` | **PASS** — C emitted structured snapshots while running |
| Pause | `tests/live_control_test.sh` | **PASS** — tick remained unchanged and status became `PAUSED` |
| Step | `tests/live_control_test.sh` | **PASS** — exactly one tick advanced while remaining paused |
| Resume | `tests/live_control_test.sh` | **PASS** — ticks continued from the stepped tick |
| Emergency stop | `STOP` / `RELEASE_STOP` | **PASS** — stopped state continued ticking independently of pause |
| Reset | `/api/live/reset` | **PASS** — old controller was stopped and a new session ID/telemetry stream was created |
| Bridge acknowledgments | `tests/bridge_live_test.sh` | **PASS** — browser API returned C `CONTROL_ACCEPT` records for pause, step, resume, stop, and release |

## Verified test results

```text
make test                         PASS
make asan                         PASS: no AddressSanitizer/UBSan errors
make package                      PASS: clean ZIP created
browser backend 80%               PASS: C telemetry imported; route, GPS, warnings, OBD, and P0A7E visible
browser backend 21%               PASS: STOPPED, 0.0% charge, LOW_BATTERY, 30 km/h target visible
initial A*                        PASS: 15 nodes, start (0,0), goal (7,7)
replanned A*                      PASS: 19 nodes after (4,7) closure
unreachable goal                 PASS: A_STAR_FAILURE for blocked (1,1)
sensor fusion                     PASS: 18.20 m, TTC 1.820 s
V2V speed                         PASS: 20.0 km/h at tick 36, within ticks 35–39
thermal stop                      PASS: speed 0.0, PWM 0.0, P0A7E stored
fault clear                       PASS: rejected at tick 60 / 65 C, accepted at tick 65 / 40 C
```

The clean submission archive is produced by `make package`; it contains source, tests, configuration, `run.sh`, README, report, browser UI, bridge, and final logs, but excludes compiled binaries and historical logs. The Linux project scripts and the staged archive entries are marked executable.

## Limitations and next steps

Production work would require a real-time OS, hardware watchdogs, redundant sensing, authenticated CAN/CAN-FD, ISO 26262 work products, static analysis, and hardware-in-the-loop validation. This project does not claim to be real CAN hardware or production vehicle software; it is an educational Linux simulation.
