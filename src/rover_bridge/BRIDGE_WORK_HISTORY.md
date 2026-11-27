# 507 ULV bridge work: full history and reasoning

Written 5 Nov 2026. This file is a backup of the project's context, so that someone
with no memory of the earlier conversations can continue. Read it fully before
changing anything in `rover_bridge`.

**Status:** built and tested only with automated tests and a fake ESP32 and vehicle.
**Nothing has run on the real vehicle.** Gains, deadband and feedforward are guesses.

## 1. Project background

`exp_ws` is the ROS 2 Humble autonomy stack for the **507 ULV**, a skid-steer unmanned
vehicle for the 507th Army Base Workshop (ABW). In documents call it "507 ULV", never
TROV. The `trov` package was inherited, and `src/trov/README.md` still describes the old
robot (AGX Orin, RoboSense, Pixhawk). Use `src/trov/README_mid360_pipeline.md` instead.

| Item | Real hardware |
|---|---|
| Computer | Jetson Orin NX |
| Lidar | Livox MID-360S, subnet 192.168.0.x, 590 mm high, 532 mm forward of chassis centre, pitched 25 deg down, rear caged |
| IMU | HWT605 on `/imu/data`, frame `imu_link` |
| Motor control | ESP32, UART `/dev/ttyTHS1`, 115200 baud, MCP4922 DAC into KLE drivers |
| Driver input | Voltage only, 0 to 3.3 V. No internal speed control |
| Direction | Relay per side, 12 V flips to reverse |
| Brakes | Mechanical, on the gearbox, relay controlled |
| Drivetrain | One motor per side, gearbox, chains drive both wheels on that side |
| Wheels | Radius 0.23 m, wheel base 1 m |
| Not fitted | No PTZ camera, no MAVROS |

Firmware source: `/home/edgeforce/Downloads/main_rover_pocket.cpp` (outside this repo).

## 2. The problem

The user reported three things:

1. Throttle and steering together behaved unpredictably.
2. They wanted small corrections combined with driving, but proper turns as in-place
   rotation.
3. Heavy loads badly affect left and right rotation, while forward and reverse stay fine.

Later they also reported that with the old bridge, `max_speed: 1.0` and a 1 m/s teleop
command went at a crazy speed.

## 3. What the investigation found

**Old bridge is open loop.** `throttle = cmd / max_speed`, so 1 m/s with `max_speed: 1.0`
means throttle 1.0, which is full voltage. `max_speed` never meant real speed. This
explains the crazy speed.

**The firmware mixer (`MIXER_MODE 0`) causes the unpredictable behaviour.** Yaw also cuts
forward speed, the inner wheel can reverse, and the turn flips around zero throttle:

| Throttle | Yaw | Left | Right | Result |
|---|---|---|---|---|
| 0.40 | 0.20 | 0.47 | 0.20 | Gentle arc |
| 0.40 | 0.60 | 0.62 | -0.20 | Inner wheel reverses |
| 0.00 | 0.60 | 0.60 | -0.60 | Full spin |
| 0.01 | 0.60 | 0.23 | -0.59 | About 30% less turn effort |
| -0.01 | 0.60 | -0.23 | 0.59 | Turn direction reverses |

**Yaw sign.** Positive firmware yaw turns RIGHT. Positive ROS `angular.z` turns LEFT. The
old bridge passes it straight through. This is from reading code and is not confirmed on
the vehicle.

**Hardware hazards in the firmware:**
- Direction relays and the DAC change in the same loop, with no delay.
- The brake opens the moment the DAC rises above 0, and closes instantly at exactly 0.
- With a voltage-only driver there is no active braking, only coasting.

**Physics of load.** Skid turning scrubs tyres sideways, so turning resistance grows with
weight. Rolling forward barely changes. Rolling also lowers turning resistance, because
sliding friction points against the contact patch's total motion.

## 4. Design decisions and why

| Decision | Why | Rejected alternative |
|---|---|---|
| Close the loop in the bridge | The user asked for this, and the firmware has no speed control | Firmware PID: needs a firmware change |
| No firmware changes | The user's explicit choice | `$WHL` direct wheel command, documented in `507_firmware_change_notes.txt` for later |
| Two loops: speed and yaw rate | Matches the physics, and fewer gains. The yaw loop also corrects left/right motor mismatch | One PID per wheel: a wheel can hit its target while the vehicle barely rotates |
| Speed from encoders, turn rate from raw gyro | Low delay, and the bridge survives localization failures | EKF as main feedback: see below |
| Nav2 decides WHEN to spin, the bridge decides HOW | Nav2 knows the path. RPP already has `use_rotate_to_heading: true` at 0.4 rad | Bridge overriding Nav2 |
| ARC never reverses a side, SPIN only from rest | Relays then switch at near zero speed, and it avoids the mixer's bad zone | Allowing mixed directions |
| Learned breakaway effort for spins | Estimates load without a load sensor | Load sensor, or fixed effort |
| Turn effort cannot exceed forward effort | Steering must never add speed | Keeping turn effort by raising the outer side: tested, reached 1.0 m/s when asked for 0.5 |
| PI + feedforward, no D term | Chain slack, 20 Hz encoders and delay would turn D into noise | Full PID |

**Why not the EKF for the loop?** The user proposed this. `ekf_pointlio` takes forward speed
only from the encoders and turn rate only from the gyro, so it adds no new velocity
information, just filtering and delay. A Point-LIO jump could also disturb motor control.
The EKF stays in the position layer used by Nav2. It is available as
`feedback_source:=ekf`, falling back to raw if data is stale or the twist is empty. The
`fastlio` and `pointlio` sources publish an empty twist, so ekf mode only works with
`ekf` or `ekf_pointlio`.

## 5. How the closed-loop bridge works

```
/cmd_vel -> mode logic -> speed PI (encoders) + yaw PI (gyro) -> deadband -> $CMD
```

| Mode | Behaviour |
|---|---|
| DISABLED | Not armed in AUTO, or `$STS` stale. All controller memory cleared |
| STOPPED | Sends 0,0, so the brake closes |
| PREPARE | Tiny effort in the next direction: opens the brake and sets relays near zero current |
| ARC | Both sides the same direction. Used when `linear.x` is nonzero |
| SPIN | Sides opposite. Used when `linear.x` is about 0 and `angular.z` is nonzero |
| STOPPING | Tiny effort keeps the brake open during coast down, so it cannot slam shut |
| FAULT | Sends 0,0. `SENSOR_STALE` clears after 1 s idle. Stall and wrong-sign faults need a toggle out of AUTO |

**Inverse mixer** (`OUTER_BOOST = 0.37`, must match the firmware):
- ARC, side magnitudes a (left) and b (right): `yaw = (a - b) / 1.37`, then
  `throttle = a - 0.37*yaw` if a >= b, otherwise `throttle = b + 0.37*yaw`.
- SPIN: throttle is exactly 0, and yaw equals the left side effort.
- After rounding to 3 decimals, throttle 0 always means yaw 0 in ARC, so the firmware's
  spin branch cannot be hit by accident.

**SPIN sequence:** start at 0.85 x learned breakaway, ramp until the gyro shows rotation,
blend that effort into the learned value, then PI runs from `spin_run_ratio` x effort.

**Speed integrator:** held during the ramp and unwound 3x faster when over speed, because
the vehicle can only coast down.

## 6. Files

In `src/rover_bridge/`:

| File | Purpose |
|---|---|
| `rover_bridge/cmd_vel_bridge.py` | The user's ORIGINAL open-loop bridge. Restored at their request. **Never overwrite it.** Defaults to `wheel_base: 0.90` |
| `rover_bridge/closed_loop_bridge.py` | The new node. Copy of the old serial and odometry code plus control |
| `rover_bridge/drive_controller.py` | Control logic. **Required at runtime, not a test file.** Contains no ROS code |
| `rover_bridge/drive_monitor.py` | Standalone watch-only tool, see section 7 |
| `launch/bridge_launch.py` | Starts the old bridge with 0.23 m and 1.0 m |
| `launch/closed_loop_bridge_launch.py` | Starts the new bridge. Args: `publish_tf`, `control_mode`, `feedback_source`, `params_file` |
| `config/bridge.yaml` | Closed-loop settings, under the `closed_loop_bridge` key |
| `CLOSED_LOOP_GUIDE.txt` | Start order and vehicle test steps |
| `CLOSED_LOOP_TUNING_NOTES.txt` | Every parameter, effects in both directions, where to start |
| `test/test_drive_controller.py` | 20 tests with a simulated vehicle |
| `ODOMETRY_TUNING.md` | Wheel odometry calibration |

`exp_ws/507_firmware_change_notes.txt` lists proposed firmware changes. None are applied.

**Run only one bridge at a time.** They share the serial port.

**Debug topics:** `/drive/status`, and `/drive/debug` in the order v_ref, v_meas, w_ref,
w_meas, left, right, throttle, yaw.

## 7. Drive monitor

The user drives by RC and reads real values. They insisted it runs alone, with no bridge:

```bash
ros2 run rover_bridge drive_monitor --ros-args -p label:=empty
```

It reads `$ODM` and `$STS` from the serial port, never writes to it, and starts the HWT605
driver if `/imu/data` has no publisher. It refuses to start if a bridge is publishing
`/wheel/odom`. Keys: `r` reset trip, `m` enter real distance, `q` finish. Reports go to
`~/507_drive_logs`.

It measures top speed, top turn rate, encoder distance, gyro direction, parked gyro noise
and data rates. It suggests `max_speed` and `max_yaw_rate` at 80% of what was reached.

**It cannot measure effort,** because the ESP32 does not send it to the Jetson in MANUAL. So
`deadband`, `speed_ff`, `yaw_ff` and `spin_breakaway_init` are not measured. The user
deferred the fix. Options, listed at the top of the file: ESP32 USB debug port (prints
`L=1200(0.97V)`, no firmware change), `$OUT` firmware packet, fixed `open_loop` steps from
the Jetson, or reading `/drive/debug` from closed-loop runs.

## 8. Lidar and IMU audit

**Fixed:**
- `nav2_params.yaml`: costmaps and collision monitor config used `/points`, which exists
  only in Gazebo. Now `/livox/points`.
- `rviz/bringup.rviz`: wrong topic, and `Reliable` QoS against a best-effort publisher.
- `livox_mid360.launch.py`: added `base_link -> imu_link`. Without it the EKF drops the IMU
  when `robot_state_publisher` is not running.
- `mapping.launch.py`: the `use_sim_time` argument now drives both SLAM nodes. Default stays
  true for sim. **On the real robot pass `use_sim_time:=false`.**
- `lidar_localization.launch.py`: topics only. It still points at a deleted config, so use
  `localization.launch.py`.

**Confirmed correct:** driver, relay, FAST-LIO and Point-LIO topics, mapping and localizer
topics, `Mid360s` JSON key, `/imu/data` topic, gyro in rad/s.

**Left alone on purpose:** `launch/indoor/` and `launch/outdoor/` (the README says so), and
`/odom` in Nav2. It has no publisher on the real robot, but RPP is not limited by this at
5 Hz: 4.0 x 0.2 = 0.8 rad/s, above the 0.5 requested.

**Do not "fix" the lidar position:** 0.552 m is correct. It is the measured 0.532 m plus
0.020 m to the sensor's measurement origin.

## 9. Decisions made by the user

- The bridge stays on raw `/cmd_vel`. The user wants to test autonomy first, and has not
  chosen stop polygons. **Do not rewire to the collision monitor or smoother unasked.**
- As wired, the chain would be `/cmd_vel` -> collision monitor -> `/cmd_vel_safe` -> smoother
  -> `/cmd_vel_smoothed`. The bridge bypasses it, and the monitor is commented out of the
  lifecycle list. **So only the operator can stop for an obstacle.**
- Leave the encoder setup alone. `/wheel/odom` maths is unchanged in both bridges.
- No firmware changes unless asked.
- IMU and bridge drivers start separately from `bringup` (decided earlier the same day).

## 10. Test evidence

**Mixer:** the Python copy matched the real firmware block, compiled with g++, across 40,500
cases. Worst difference 1e-16.

**Simulated vehicle** (rough model, same gains at every load, requests of 0.5 m/s with
0.2 rad/s, and a 0.5 rad/s spin):

| Load | ARC speed end / top | ARC turn | SPIN end / top | Learned breakaway |
|---|---|---|---|---|
| 1x | 0.50 / 0.54 | 0.20 | 0.50 / 0.55 | 0.28 |
| 2x | 0.50 / 0.53 | 0.20 | 0.50 / 0.58 | 0.33 |
| 3x | 0.50 / 0.53 | 0.20 | 0.50 / 0.60 | 0.38 |

This proves logic and safety rules, not final gains.

**Real ROS node against a fake ESP32 on a pty:** correct ARC and SPIN tracking, nothing sent
in MANUAL, a clean return after re-arming, `SENSOR_STALE` when the IMU was cut, 0 relay flips
while moving, and one brake event while moving, which was the intended stale-sensor stop.
EKF feedback worked and fell back to raw on an empty twist.

**Monitor:** read known speed, turn rates and distance correctly, wrote 0 bytes to the port,
and started and closed the IMU driver cleanly.

The fake ESP32 scripts were temporary and were not kept. To rebuild one: open a pty, run the
firmware mixer, send `$ODM` at 20 Hz and `$STS` at 5 Hz, and publish `/imu/data`.

## 11. Mistakes made and corrected

Useful so they are not repeated:

- Changing `graph_based_slam` to `use_sim_time: false` alone would have broken sim mapping.
  Fixed by driving both nodes from the launch argument.
- An edit to `launch/indoor/` went against the README. Reverted.
- The `wheel_radius 0.05` warning was overstated: the docs use `ros2 run`, so code defaults
  normally applied.
- The slow `max_decel` warning does not apply while the bridge bypasses the smoother.
- `pkill -f` with a plain pattern kills your own shell. Use a `[l]ib/...` style pattern.
- The first monitor counted the start of a spin as parked. It now needs 1 s with no ticks.

## 12. Open items

1. `nav2_params.yaml` lines 12-13 point to `/data/trov_ws/...`. Change them if the Jetson
   workspace is elsewhere, or Nav2 cannot load its behaviour trees.
2. `/wheel/odom` has zero twist covariance, which may make `ekf_pointlio` over-trust wheel
   speed. Not changed, because of the encoder instruction. Ask the user first.
3. `/wheel/odom` twist still uses `ds * 20.0`. The closed-loop controller and monitor use real
   time gaps instead.
4. Confirm `ticks_per_rev` (2400) with the monitor's distance check.
5. ARC and SPIN share `kp_yaw` and `ki_yaw`. Separate spin gains are a small change if needed.
6. The technical reference PDF does not yet describe the closed-loop bridge.
7. Nothing is committed to git, and several `trov` files are untracked.

## 13. Next steps

1. Copy to the Jetson: all of `src/rover_bridge/`, plus the `trov` files changed on 5 Nov
   (`nav2_params.yaml`, `lidarslam_mapping.yaml`, `ekf_pointlio.yaml`, `mapping.launch.py`,
   `livox_mid360.launch.py`, `lidar_localization.launch.py`, `ekf_pointlio_odometry.launch.py`,
   `localization.launch.py`, `bringup.launch.py`, `lio_odom_bridge.py`, `bringup.rviz`,
   `README_mid360_pipeline.md`). Never copy `build/`, `install/` or `log/`.
2. Build:
   ```bash
   sudo apt install python3-serial
   colcon build --symlink-install --packages-select rover_bridge trov
   source install/setup.bash
   ```
3. Check open item 1.
4. Wheels-off direction test, using `control_mode:=open_loop`.
5. Run `drive_monitor` empty, then at full load.
6. Measure deadband and feedforward, then tune using `CLOSED_LOOP_TUNING_NOTES.txt`.
7. Test Nav2 at low speed, with the RC disarm ready.

## 14. Earlier work this builds on

- **2 Nov:** tuned `lidarslam_mapping.yaml` on `bags/sim_lap1`. Map error fell from 0.13 to 0.04 m
  mean. Loop closure: GICP, score 0.3, distance 15, range 3. Backup is
  `lidarslam_mapping.ORIGINAL_2026-11-02.yaml`. Details in `src/trov/MAPPING_SLAM_DEBUG.md`. Sim only.
- **5 Nov morning:** added the 4th odometry source, `odom_source:=ekf_pointlio`, and the `publish_tf`
  option on the wheel bridge. With `ekf` or `ekf_pointlio`, run the bridge with `publish_tf:=false`.

- **6 Nov:** first real drive with `ekf_pointlio` (about 93 m, RC, lid partly over the lidar). Log and
  notes in `bags/odom_ekf_pointlio_2026-11-06_run1/`. Wheel yaw ran opposite to both gyro and Point-LIO
  (gain -1.22), while forward speed was correct. At the user's request, `closed_loop_bridge.py` gained
  `invert_wheel_yaw` (default true), which changes `/wheel/odom` yaw only. Set false for the old sign.
  Backup: `closed_loop_bridge.py.ORIGINAL_2026-11-06`. Root cause in wiring or firmware is unknown.
  `cmd_vel_bridge.py` and `drive_monitor.py` still have the old sign. Run with `publish_tf:=false` in
  every odometry mode, since all four publish `odom -> base_link`.
  Run 2, lidar uncovered, with the fix: 92 m, logged closure 0.09 m and 3.1 deg, wheel yaw scale +1.235,
  no alarms. Log in `bags/odom_ekf_pointlio_2026-11-06_run2/`. Comparison with other sources still to do.
  After run 2, Point-LIO diverged while parked at about 3.6 m/s^2, at a normal 10 Hz, and the EKF followed it.
  Cause unknown: a 5 s lidar cut on replay did not reproduce it. Replays of `bags/compare_2026-11-06`:
  Point-LIO 0.25 m, FAST-LIO 0.26 m, full `ekf_pointlio` 0.25 m and -0.8 deg (`bags/compare_2026-11-06_replays/`).
  Added `rover_bridge/odom_guard.py` (`ros2 run rover_bridge odom_guard`): compares pose speed with wheels and
  gyro, publishes `/odom_guard/healthy` and `/odom_guard/status`, reset with `/odom_guard/reset`. While healthy
  is false, `closed_loop_bridge.py` zeroes `/cmd_vel`; if the guard is not running the bridge behaves as before,
  so a dead guard gives no protection. RC manual is unaffected. `ekf_pointlio_odometry.launch.py` gained
  `use_sim_time` (default false) for replay. `wheel_base` left at 1.0: estimates of 1.2 to 1.4 m disagree and the
  bag has only about 1 s of pure spin. `ekf_pointlio` does not use wheel yaw.
  Divergence reproduced by replay: lidar and IMU stalled 1.7 s then delivered in a burst, while parked. Clean gaps
  up to 5 s did not fail. Point-LIO kept 5 IMU messages (25 ms) and FAST-LIO 10 (50 ms), so bursts dropped IMU but
  kept lidar. FAST-LIO failed on one burst, Point-LIO on repeated bursts. Fixed in both `src/laserMapping.cpp`: IMU
  queue 2000, lidar queue 100. All 8 repeat fault runs stayed under 6 cm and normal closure was unchanged. Whether
  this is what happened on the Jetson is not proven. Details in `bags/compare_2026-11-06_replays/stress/`.
  At the user's request, the default `odom_source` is now `ekf_pointlio`, was `fastlio`, in `trov/launch/localization.launch.py`
  and `bringup.launch.py`. Backups: `*.ORIGINAL_2026-11-06`. Hardware launches only, sim bringup not affected. The NX needs
  both files. No comparison has picked a winner: this is the user's choice. `ros2 launch trov localization.launch.py` fails
  by short name because `launch/indoor/localization.launch.py` shares it, so use the full path or `bringup.launch.py`.
  Localization replay results: `bags/localization_2026-11-06/`.
  Localization on replay with the yaml unchanged: tracks the whole drive once `ndt_omp_ros2` is built Release (1-8 s per
  scan became 4-5 ms; `build_ws.sh` sets no build type, so it had no optimisation, and the library is static, so the
  localizer must be relinked). Start pose must be within about 0.5 m and 5 degrees. The building repeats every 3.4 m, a
  wrong lock reports ok and never self-corrects, and fitness does not show it. `use_odom_tf_prediction` fixed 2 s and 5 s
  lidar gaps in a test copy; it is not applied. Next steps on the NX are in `transferrable.txt`.

- **7 Nov, first real bridge drive (open loop, on the ground, teleop):** the wheels cannot be lifted, so the
  direction test was done on the ground at low effort. All signs correct: forward, reverse, left and right
  (gyro confirmed), so `invert_turn: false` and `gyro_sign: 1.0` stay. Effort 0.14 gave 0.29 m/s and 0.17 gave
  0.41 m/s forward, 0.35 m/s reverse (encoder speeds). No spin at yaw effort 0.25, spin at 0.47, stick-slip and not
  in place. Encoders read 6% high against the map localizer over 72 m of straight driving (49 windows, 1.03-1.14).
  At the user's request `config/bridge.yaml` changed (backup `bridge.yaml.ORIGINAL_2026-11-07`, laptop and NX):
  `wheel_radius` 0.23 -> 0.217, `deadband` 0.10 -> 0.07, `speed_ff` 0.6 -> 0.28, `spin_breakaway_init` 0.25 -> 0.40.
  Gains unchanged. Only `closed_loop_bridge` reads this file; `cmd_vel_bridge` and `drive_monitor` keep 0.23.
  Fit model: side effort = deadband + (1 - deadband) * speed_ff * v. Single run, empty vehicle, one floor.
  First closed-loop run the same day: straight 0.2 m/s on target within 1 s, spins hold 17 deg/s, arcs at a 0.7 m
  radius took 4-5 s (turn effort is capped at the forward effort). `yaw_ff` measured 0.64-0.75, set 0.35 -> 0.7.

- **7 Nov evening, delivery runs (route_1 38.5 m and route_2 19.9 m, there and back, 0.6 m/s, 0 faults,
  every goal within about 0.5 m).** Analysis of the recording (`bags/live_2026-11-07/delivery_run1/analysis.txt`):
  straight 0.57 of 0.60 m/s; left curves got 71-76% of the turn rate, right curves only 36-38%, with the right
  (inner) side near zero 36-47% of the time. On right curves at speed a stick-slip cycle every ~1.5 s
  (lidar odometry confirms 0.15 <-> 0.80 m/s surges, gyro spikes to -26 deg/s). 11 on-the-spot turns, 6 of
  them small corrections after running wide. Start-up from PREPARE to motion median 0.8 s, max 1.35 s.
  Straight effort L 0.259 vs R 0.232. At the user's request (laptop and NX, backups in
  ~/ulv_backup_2026-11-07/*.before_tune2 on the NX): `kp_yaw` 0.3 -> 0.2, `ki_yaw` 0.5 -> 0.3, `accel_limit`
  0.4 -> 0.6, and new code: `DriveConfig.arc_left_scale` (default 1.0, set 1.16) multiplies the left side's
  effort in forward ARC only, before saturation. Backup `drive_controller.py.ORIGINAL_2026-11-07`. 3 new tests,
  23/23 pass on the laptop (pytest is broken on the NX); the simulated plant does not reproduce the stick-slip,
  so the benefit is unproven until the next vehicle run.

## 15. How the user likes to work

- Check memory, docs and earlier decisions first, so earlier work is not undone.
- "Discuss first" means make no edits.
- Keep a copy of a config before experimenting.
- Sim workflows must keep working alongside real-robot fixes.
- Wants short explanations of what changed and whether it affects the real robot.
- Prefers real files: a checked PDF for documents, text files for notes.
