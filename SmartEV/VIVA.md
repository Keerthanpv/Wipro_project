# SmartEV Surprise Round and Viva Guide

## Ten-minute demonstration

1. Run `make test` and point out the clean `-Wall -Wextra -Wpedantic` build.
2. Run `./run.sh --scenario=scenario.conf` and show the normal dashboard, `logs/smartev.log`, and `logs/gps.csv`.
3. Show the initial 15-node A* route and the 19-node route after the `(4,7)` closure.
4. Point out `SENSOR_FUSION` with 18.20 m and TTC 1.820 s, then the BRAKE and regeneration records.
5. Point out `V2V_SPEED` at 20.0 km/h during ticks 35–39.
6. Point out `FAULT_CLEAR_REJECT` at 65 °C, the OBD line at tick 60, and `FAULT_CLEAR_ACCEPT` at 40 °C.
7. Run `./run.sh 21` to demonstrate the low-battery limit and zero-battery fail-safe.
8. Run `./run.sh --live` to demonstrate the live terminal dashboard.
9. Run `make asan` and `make package` before submission.

## Surprise-round method

Before running a changed scenario, predict the result using this order:

```text
battery fault > obstacle > V2V BRAKE > low battery > driver request
```

Examples:

- Change `obstacle_lidar_m` to `30.0`: recompute the inverse-variance fused distance and TTC before deciding whether braking occurs.
- Change `battery_hot_c` to `61`: the controller enters `STOPPED`, sets speed/PWM to zero, and stores `P0A7E`.
- Change `goal_row=1` and `goal_col=1`: the goal is blocked, so A* reports `A_STAR_FAILURE`.
- Change `v2v_tick=20` and `battery_hot_tick=20`: battery safety wins; the vehicle must remain STOPPED and must not enter V2V SLOW.

## Viva questions to practise

- Why are two processes used, and why is the pipe unidirectional?
- How is the XOR frame checksum calculated, and why is it integrity checking rather than authentication?
- Why does LiDAR receive four times the weight of the camera in fusion?
- How is TTC calculated, and why is 1.820 seconds below the 2-second brake threshold?
- What does the PID integral term do, and how is PID state reset after a safety stop?
- Why are exact frame lengths validated per CAN ID?
- How does the per-ID flood detector work?
- Why does a heartbeat timeout force STOPPED?
- Why can fault clearing occur only at 60 °C or below?
- What would need to change for real CAN hardware or production vehicle deployment?
