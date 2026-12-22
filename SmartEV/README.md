# SmartEV Challenge — 70-Second Drive

SmartEV is a Linux/C vehicle-controller simulation based on the PES University EV challenge. It is designed as a portfolio project: deterministic enough to demo in ten minutes, but structured like a small automotive embedded system with safety, diagnostics, networking, and test evidence.

## What is implemented

- `fork()`-based sensor process and parent controller connected by a pipe.
- CAN-style fixed-width frames with ID, length, eight-byte payload, and XOR checksum.
- Function-pointer dispatch table for frame handlers.
- Cooperative scheduler table for GPS, dashboard, and OBD tasks.
- PID speed controller with PWM output and high-speed warning.
- Coulomb-counting battery estimate, low-charge speed limiting, and regenerative braking.
- Inverse-variance LiDAR/camera fusion and time-to-collision braking.
- A* route-planning event and GPS CSV telemetry every five seconds.
- UDP V2V `BRAKE` warning with five-second slow-down.
- Coolant fan hysteresis, battery over-temperature stop, linked-list DTC storage, OBD-style readout, and safe fault clearing.
- Unknown-ID, invalid-length, bad-checksum, and frame-flood detection.
- Previous-run log preservation by `run.sh`.
- Editable `scenario.conf` parser for surprise-round input changes.
- Optional live terminal dashboard with `./run.sh 80 --live`.

## Run in WSL

```bash
cd /mnt/c/Users/keert/OneDrive/Desktop/'Wipro training'/Projects/SmartEV
chmod +x run.sh tests/smoke_test.sh
./run.sh                 # official 80% start
./run.sh 21              # proves the low-battery limit
./run.sh 80 --live       # live ANSI dashboard plus normal logs
./run.sh 80 --realtime   # paced one-second ticks for browser control testing
./run.sh 80 --scenario=scenario.conf
make test                # automated smoke test
make asan                # AddressSanitizer + UBSan + leak detection
make package             # clean SmartEV-submission.zip with final logs, no bin/ or historical logs
```

The executable runs faster than vehicle time. Generated evidence is in `logs/smartev.log` and `logs/gps.csv`.

## Browser control center

The project includes a self-contained browser UI in [`ui/index.html`](ui/index.html). Open that file directly in a browser to use the SmartEV control center. It mirrors the controller concepts with working local interactions for body controls, speed and thermal inputs, simulation stepping, obstacle/V2V/thermal safety events, CAN ID decoding, OBD-II values, DTC clearing, and telemetry activity.

### Run the UI against the C backend

For a live browser-to-controller demo on Linux/WSL:

```bash
cd Projects/SmartEV/ui
python3 bridge_server.py
```

Open `http://127.0.0.1:8765`. The **Run C backend** buttons execute `../run.sh`, then import `logs/smartev.log` and `logs/gps.csv` into the dashboard. The API endpoints are `/api/run?charge=80&scenario=scenario.conf` and `/api/status`. Opening `ui/index.html` directly still provides the standalone browser simulation when the bridge is unavailable.

The supplied map uses row 5 `..####..`; the initial A* route is reachable and the `(4,7)` closure is replanned from the current cell. The test suite also verifies an explicitly blocked goal and reports `A_STAR_FAILURE` without inventing a route.

### Direct live C controls

The bridge also supports a paced C controller session. Start `python3 bridge_server.py`, open the UI, choose **Body controls**, and press **Start live C run**. Live C mode is authoritative: the browser consumes `logs/telemetry.jsonl`, a structured per-tick snapshot emitted by the C parent. The speed slider, **Pause**, **Resume**, **Step C +1 sec**, **C emergency stop**, **Release C stop**, media toggle, obstacle/V2V brake actions, **Clear C fault**, and **Reset C session** send confirmed commands to the controller over UDP port 39002. On Windows, the bridge routes those datagrams through WSL so they reach the Linux controller namespace. Local Demo Mode controls are disabled while Live C mode is active.

Pause freezes the simulation tick and preserves vehicle state. Step advances exactly one tick and remains paused. Resume continues from that tick. Emergency stop is independent of pause and the controller continues ticking in the stopped safety state. Reset terminates the current controller process, waits for cleanup, starts a new session, and assigns a session ID so stale polling responses cannot overwrite the new dashboard.

Every live command is confirmed by a newly appended C `CONTROL_ACCEPT` or `CONTROL_REJECT` record before the API reports success. A UDP send alone is never presented as a successful vehicle action. The bridge exposes the confirmation as `confirmed: true` and returns the acknowledgment line.

## Suggested demo flow

1. Show the architecture and the frame checksum in `src/main.c`.
2. Run `./run.sh 80`; point out dashboard, route, obstacle, V2V, heat, OBD, and security events.
3. Run `./run.sh 21`; show `WARN_LOW_BATTERY` and the target capped at 30 km/h.
4. Open `scenario.conf`, change one input, predict the outcome, rerun, and explain the safety priority.
5. Run `./run.sh 80 --live` to demonstrate the bonus dashboard.
6. Run `make test` and show clean compiler flags.
7. Optional memory check: run `make asan` to execute the AddressSanitizer and UndefinedBehaviorSanitizer build with leak detection.

## Safety priority

Battery over-temperature takes precedence over obstacle, V2V, low battery, and driver request. The controller uses `STOPPED` as the fail-safe state and only clears DTCs at or below 60 °C.

## Engineering notes

This is a simulation, not production vehicle software. A production implementation would add a real-time OS, watchdogs, redundant sensing, authenticated CAN/CAN-FD, ISO 26262 work products, unit/property tests, static analysis, and hardware-in-the-loop validation.
