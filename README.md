# 507 ULV — Autonomy Workspace

ROS 2 Humble autonomy stack for the **507 ULV**, a skid-steer unmanned logistics vehicle built for the 507th Army Base Workshop (ABW). Runs on a Jetson Orin NX.

> **Internal engineering documentation.** Older files in this tree call the vehicle "TROV" or refer to an AGX Orin / RoboSense / Pixhawk build. That hardware is retired. The real vehicle is the Orin NX / Livox MID-360S / HWT605 / ESP32 build described here.

## Contents

1. [System Overview](#1-system-overview)
2. [Hardware & Compute](#2-hardware--compute)
3. [Workspace Layout](#3-workspace-layout)
4. [Build Instructions](#4-build-instructions)
5. [Running the Stack](#5-running-the-stack)
6. [ROS 2 Package Map](#6-ros-2-package-map)
7. [Sensor & Odometry Pipeline](#7-sensor--odometry-pipeline)
8. [Localization](#8-localization)
9. [Navigation (Nav2)](#9-navigation-nav2)
10. [Drive Bridge](#10-drive-bridge-rover_bridge)
11. [Collision Monitor](#11-collision-monitor)
12. [Delivery Runner & Route Recorder](#12-delivery-runner--route-recorder)
13. [Phone Operator UI](#13-phone-operator-ui-507_ui)
14. [Launcher Service](#14-launcher-service-ulv-launcher)
15. [CCTV Recording](#15-cctv-recording-507_cam_rec)
16. [Systemd Services](#16-systemd-services)
17. [Network & Connectivity](#17-network--connectivity)
18. [Data Flow](#18-data-flow)
19. [Current Status & Known Issues](#19-current-status--known-issues)
20. [Key File Reference](#20-key-file-reference)
21. [Project History](#21-project-history)

---

## 1. System Overview

Five subsystems work together:

| Subsystem | What it does |
|---|---|
| **Autonomy stack** | LiDAR perception, IMU/wheel odometry, 3D localization against a pre-built map, Nav2 planning/following, collision monitoring, closed-loop drive bridge to the motor controllers |
| **Delivery system** | `delivery_runner`, a mission executor with an OUTBOUND → ARRIVED → DEPARTING → RETURNING → IDLE state machine, plus a waypoint recorder for creating new routes |
| **Phone operator UI** | `507_ui`, a React web app (port 5173) for CCTV live view, mission launch/dispatch/stop and route recording from an operator's phone |
| **CCTV recording** | Always-on ffmpeg recorder (`507_cam_rec`) writing timestamped MP4 clips from the mast camera to local storage |
| **Launcher service** | Lightweight HTTP server (`ulv-launcher`, port 8077) that lets the UI start/stop the whole autonomy stack, independent of rosbridge (which is itself part of the stack) |

## 2. Hardware & Compute

| Component | Details | Role |
|---|---|---|
| Jetson Orin NX | ARM64, Ubuntu 20.04/22.04, JetPack | All compute: ROS 2, Nav2, UI, CCTV |
| Livox Mid-360(S) | 3D LiDAR, 360° FoV, subnet 192.168.0.11 | Point clouds for SLAM, localization, collision. Mounted 0.590 m above ground, 0.532 m forward of chassis centre, pitched 25° down, rear caged |
| HWT605 IMU | RS-485, 6-axis, frame `imu_link` | Inertial data for odometry EKF / Point-LIO |
| Wheel encoders | 2400 counts/rev, 4 wheels | Wheel odometry via the drive bridge |
| RadioMaster Pocket TX | ExpressLRS, 6-channel, 915 MHz, ~1 km link | Manual control; ARM (CH8) / AUTO (CH5) mode switches |
| RadioMaster RP1 RX | On-board receiver | Receives TX commands, forwards to the motor-control MCU |
| Motor controller | ESP32, UART `/dev/ttyTHS1` @ 115200, MCP4922 DAC → KLE drivers | 4-wheel skid steer; voltage-only drivers (no internal speed control), relay-based direction flip, mechanical relay-controlled brakes |
| Wheels / drivetrain | Radius 0.217 m (measured; nameplate 0.23 m), wheel base 1.0 m, one motor + gearbox + chain per side | — |
| IP camera | Mast-mounted, RTSP stream | CCTV live view and recording | 192.168.0.250
| Beacon light | Amber, on mast | ARM status indicator |
| Buzzer | On chassis | AUTO-mode audible warning |
| E-stop button | Rear right | Physical emergency stop |
| Not fitted | No PTZ camera, no MAVROS/Pixhawk | Legacy `trov` docs describing an older AGX Orin build do not apply |

Firmware source (`main_rover_pocket.cpp`) lives outside this workspace.

## 3. Workspace Layout

`ulv_ws/` is not a git repository itself. Several folders under `src/` are independent git repos.

```
ulv_ws/
├── src/                          # ROS 2 packages (see §6 for origin of each)
│   ├── trov/                     #   main project package          — github.com/adhith-edgeforce/trov
│   ├── rover_bridge/             #   drive bridge                  — local repo, no remote yet
│   ├── hwt605_485_imu_ros2_driver/ # IMU driver                   — github.com/adhith-edgeforce/hwt605_485_imu_ros2_driver
│   ├── lidar_localization_ros2/  #   vendored: rsasaki0109
│   ├── lidar_slam_ros2/          #   vendored: rsasaki0109
│   ├── ndt_omp_ros2/             #   vendored: rsasaki0109
│   ├── FAST_LIO_ROS2/            #   vendored: Ericsii
│   ├── Point-LIO/                #   vendored: LihanChen2004
│   ├── livox_ros_driver2/        #   vendored: Livox-SDK
│   ├── Livox-SDK2/               #   vendored: Livox-SDK
│   └── pointcloud_to_grid/       #   vendored: jkk-research
├── 507_ui/                       # React phone operator UI (Vite + Tailwind)
├── extras/
│   ├── ulv_launcher/             # HTTP launcher service (launcher.py + .service, backup copy)
│   ├── 507_cam_rec/              # CCTV recorder (recorder.py + .service, backup copy)
│   └── systemd/                  # All systemd unit files, collected
├── docs/                         # Scripts that generate the PDF guides (make_team_guide.py etc.)
├── start_ulv_all.sh              # Main stack launcher (current — use this one)
├── start_ulv_akash_safe.sh       # Older "safe" bringup variant (lifecycle-get checks can hang)
├── build_ws.sh                   # Memory/thermal-aware colcon build wrapper
├── record_map_data.sh            # One-shot mapping-data bag recorder
├── map_build.sh                  # Offline map post-processing (lidar_slam_ros2 → .pcd)
├── send_start_pose.sh            # Publish an initial pose to the localizer
├── map2.pcd / map.pcd            # Active / previous localization maps (~110 MB each)
├── RESUME_<date>.md              # Latest self-contained session handoff — read first when resuming
├── 507_ULV_System_Architecture.{pdf,docx}
├── 507_ULV_Technical_Reference.pdf
├── 507_ULV_Team_Guide.pdf
├── 507_ULV_Payload_Tuning_Guide.pdf
├── 507_ULV_Autonomy_Handover_Guide.pdf
├── build/ install/ log/          # colcon artifacts — never copy between machines
└── CLAUDE.md                     # Project instructions for AI coding assistants
```

On the NX, outside the workspace:

```
~/ulv_launcher/     # live copy of the launcher service
~/507_cam_rec/      # live copy of the CCTV recorder; recordings/ holds the MP4 clips
~/ulv_logs/         # per-run log directories from start_ulv_all.sh
```

Two machines are kept in sync by hand: a laptop (`~/Projects/ulv_ws`) used for development and analysis, and the NX itself (`~/ulv_ws`, at `nvidia@192.168.0.10` over ethernet or `192.168.1.11` over WiFi), which runs the robot. Edits are copied with `scp` and verified with `md5` in both directions; there is no shared git remote.

## 4. Build Instructions

```bash
source /opt/ros/humble/setup.bash
./build_ws.sh                 # full build: Livox SDK + rosdep + colcon, laptop-safe
./build_ws.sh --no-sdk        # skip the Livox SDK install step
./build_ws.sh --jobs 2        # cap parallel compile jobs (heavy PCL/Eigen code can use 1.5–3 GB/job)
./build_ws.sh --max-temp 88   # pause compiling above this CPU temp (°C)
./build_ws.sh --add-swap      # add an 8 GB swapfile until next reboot
```

`build_ws.sh` auto-sizes parallelism from RAM/CPU, runs the build in a memory-capped cgroup (an OOM kills only the build, not the desktop) and pauses compilation under a thermal guard.

**Copy only `src/` to a new machine.** Never copy `build/`, `install/`, `log/` or `src/Livox-SDK2/build`: stale CMake caches hard-code the old absolute path, and the Livox SDK is linked statically, so NDT/localization code must be relinked after a Release rebuild (see §7).

To build a single package after a code change:

```bash
colcon build --symlink-install --packages-select rover_bridge trov
source install/setup.bash
```

## 5. Running the Stack

Single entry point. Run on the NX with the vehicle **parked and disarmed**, in a foreground terminal so Ctrl+C can cleanly stop everything:

```bash
~/ulv_ws/start_ulv_all.sh
```

| Step | Component | What it starts |
|---|---|---|
| 1 | Bringup | `ros2 launch trov live_nav_safe_bringup.launch.py`: sensors, odometry, localizer (against `map2.pcd`), Nav2, `collision_monitor_507`, the tuned drive bridge (`bridge_507.yaml`) |
| 2 | Rosbridge | `rosbridge_server` WebSocket on `:9090`, for the 507_ui pages |
| 3 | Route recorder | `outdoor_waypoints_recorder.py` |
| 4 | Readiness check | Waits for Nav2 publisher counts (graph discovery — **not** `ros2 topic hz` or `ros2 lifecycle get`, both unreliable/hanging under NX load) |
| 5 | Delivery runner | `delivery_runner_outdoor.py` |

The script streams every component's log live to the terminal (filtering known-noisy repeating warnings) and tracks every child under its own process group. On Ctrl+C / SIGTERM / SIGHUP / terminal close it kills the entire stack (group kill, then a name-based `pkill` fallback). Startup takes about 25–35 s; loading the ~3.3M-point map is the slow part. Logs go to `~/ulv_logs/<timestamp>_ulv/`.

On launch the script also clears stale DDS shared memory and refuses to start a second copy if a bringup/bridge is already running. To clear DDS shared memory manually after a crash:

```bash
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
```

## 6. ROS 2 Package Map

| Package | Type | Purpose | Origin |
|---|---|---|---|
| `trov` | Python/Launch | Main package: launch files, configs, delivery runner, waypoint recorder, behavior trees, routes | This team (own repo) |
| `rover_bridge` | Python | Closed-loop drive bridge: serial comms to the motor-control MCU, `cmd_vel` → wheel commands, encoder/gyro feedback | This team (local repo) |
| `hwt605_485_imu_ros2_driver` | Python | HWT605 IMU driver over RS-485 | This team (own repo) |
| `lidar_localization_ros2` | C++ | NDT/ICP scan-to-map localization against the `.pcd` map | Vendored (rsasaki0109) |
| `lidar_slam_ros2` | C++ | Graph-based SLAM for building the map | Vendored (rsasaki0109) |
| `ndt_omp_ros2` | C++ | OpenMP-accelerated NDT matching (used by localization) | Vendored (rsasaki0109) |
| `Point-LIO` | C++ | Tightly coupled real-time LiDAR-inertial odometry (current default `odom_source`) | Vendored (LihanChen2004) |
| `FAST_LIO_ROS2` | C++ | Fast LiDAR-inertial odometry (alternative odom source) | Vendored (Ericsii) |
| `livox_ros_driver2` | C++ | Livox Mid-360 LiDAR driver | Vendored (Livox-SDK) |
| `Livox-SDK2` | C++ | Livox SDK (driver dependency, linked statically) | Vendored (Livox-SDK) |
| `pointcloud_to_grid` | C++ | Converts 3D point clouds to a 2D occupancy grid for the Nav2 costmap | Vendored (jkk-research) |

## 7. Sensor & Odometry Pipeline

- **LiDAR (Livox Mid-360):** `livox_ros_driver2` publishes `PointCloud2` on `/livox/lidar` → `/livox/points`. Consumed by Point-LIO (odometry) and `lidar_localization_ros2` (scan-to-map matching).
- **IMU (HWT605):** publishes `sensor_msgs/Imu` on `/imu/data`. Fed to Point-LIO for pre-integration and to the EKF for orientation. Gyro is in rad/s.
- **Wheel encoders:** `rover_bridge` reads ticks over the serial link and publishes `nav_msgs/Odometry` on `/drive/odom` (previously `/wheel/odom`), scaled by `wheel_radius` (0.217 m) and `wheel_base` (1.0 m). Twist currently has zero covariance (see §19).
- **EKF fusion:** `robot_localization` fuses LiDAR-inertial odometry (`/lio_odom` via `lio_odom_bridge.py`) with wheel odometry and publishes `/odometry/filtered` for Nav2. Four odometry-source configs exist (`fastlio`, `pointlio`, `ekf`, `ekf_pointlio`); **`ekf_pointlio` is the default** on hardware launches (`localization.launch.py`, `bringup.launch.py`). The `fastlio`/`pointlio` sources publish an empty twist, so the drive bridge's `feedback_source:=ekf` only works with `ekf` or `ekf_pointlio`.
- **Transforms:** EKF publishes `odom → base_link`. Localization publishes `map → odom`. The LiDAR driver publishes the static `base_link → livox_frame` (added to fix IMU preintegration, see §8) and `lidar_link → livox_frame` (0.011, 0.02329, −0.04412 m, from the official Livox MID-360S manual).

**Build-type note.** `ndt_omp_ros2` is linked against the statically built `Livox-SDK2`. Rebuilding with optimizations (Release) dropped per-scan NDT time from 1–8 s to 4–5 ms in testing, but the localizer binary must be *relinked*, not just recompiled, for this to take effect, because `build_ws.sh` does not set a build type by default.

## 8. Localization

Real-time scan-to-map matching via `lidar_localization_ros2`.

- **Map:** pre-built 3D point cloud (`map2.pcd`, ~110 MB, ~3.3M points) made with `lidar_slam_ros2` (graph-based SLAM) from a recorded bag, then post-processed with `map_build.sh`.
- **Algorithm:** NDT (Normal Distributions Transform) via `ndt_omp_ros2`. Each incoming scan is matched against the map.
- **Output:** publishes the `map → odom` TF and `/localization/pose`. Fitness score on `/localization/fitness` / `/alignment_status`: **below 0.15 is a good match**. Current `map2` validation holds 0.03–0.12 with 0 rejects.
- **Config:** `src/trov/config/lidar_localization_mid360.yaml` (voxel sizes, NDT parameters, initial pose).

**Why this needed a real fix.** The warehouse has shelving repeating every ~3.4 m horizontally and vertically, which causes NDT perceptual aliasing: it locks onto the wrong aisle/shelf level with a good-looking fitness score, then slips. Root cause: `/livox/imu` was stamped with frame `livox_frame`, which had no TF, so IMU preintegration and continuous-time deskew in `lidar_localization_ros2` never ran (`imu_integrated_sample_count` stuck at 0). Adding the missing static TF (`livox_mid360.launch.py`) let deskew run; together with a freshly re-mapped environment (`map2.pcd`) this eliminated the aliasing. Validated on two full autonomous runs: 0 rejects, max pose jump 0.22–0.70 m, ~93% tracking.

**Motion-prior gotcha.** `use_odom` alone only enables the odom *bridge* (reads the `odom → base_link` TF); it does not feed odometry into the NDT registration seed. The parameter that does is `use_odom_tf_prediction` (set `true`, along with `use_odom: true`, in `lidar_localization_mid360.yaml`). The localizer also subscribes to a `/odom` topic that nothing publishes (the EKF publishes `/odometry/filtered`). This is harmless, because the seed comes from the TF.

**Mapping note.** A loop-closure attempt on a tuned re-map failed: `use_imu:true` during mapping made the Livox-IMU deskew emit empty clouds, so NDT got nothing. It was reverted; map building currently runs with IMU deskew off.

## 9. Navigation (Nav2)

Nav2 (ROS 2 Humble, version 1.1.20) handles planning and path following.

- **Costmap:** 2D costmap built from `pointcloud_to_grid` output (3D LiDAR cloud → 2D occupancy grid).
- **Planner:** SmacPlanner2D.
- **Controller:** RegulatedPurePursuitController (`use_rotate_to_heading` at 0.4 rad — Nav2 decides *when* to spin, the drive bridge decides *how*).
- **Behavior trees:** custom BTs in `src/trov/behavior_trees/`.
- **Config:** `src/trov/config/nav2_params.yaml`.
- The delivery runner drives Nav2 via `ComputePathThroughPoses` and `FollowPath` action clients for multi-waypoint routes.
- The collision monitor config inside `nav2_params.yaml` is **not used**; a separate node with its own config replaces it (§11).

## 10. Drive Bridge (`rover_bridge`)

The interface between ROS `cmd_vel` and the physical motor controllers.

### Two bridges — run only one at a time (they share the serial port)

| Node | File | Status |
|---|---|---|
| `cmd_vel_bridge` | `cmd_vel_bridge.py` | **Original, open-loop.** `throttle = cmd / max_speed`; `max_speed` never meant real speed, so e.g. `max_speed:=1.0` with a 1 m/s command sends full voltage. Kept as a fallback — **never overwrite it.** |
| `closed_loop_bridge` | `closed_loop_bridge.py` | **Current, closed-loop.** Two independent PI(+FF) loops: speed from wheel encoders, turn rate from the raw gyro. Run by `start_ulv_all.sh` / `live_nav_safe_bringup.launch.py`, configured by `src/trov/config/bridge_507.yaml`. |

Also in this package:

- `drive_controller.py` — pure control logic (no ROS code), required at runtime, unit-tested.
- `drive_monitor.py` — standalone, read-only RC-drive diagnostic tool.
- `odom_guard.py` — compares pose speed against wheels/gyro and zeroes `/cmd_vel` if they disagree. Only protects if it is running.

### Design rationale

The firmware mixer (`MIXER_MODE 0`) is nonlinear and has a bad zone around zero throttle: yaw cuts forward speed, the inner wheel can reverse, and turn direction flips sign near throttle 0. No firmware changes were in scope, so the bridge closes the loop entirely in software.

- **Two loops, not per-wheel PID.** Matches the physics (skid-turning drag scales with load); the yaw loop alone corrects left/right motor mismatch. A per-wheel PID could hit its target speed while the vehicle barely rotates.
- **Raw encoders + gyro feedback, not EKF.** `ekf_pointlio` derives forward speed from encoders and turn rate from the gyro anyway (no new information, just filtering/delay), and a Point-LIO jump could disturb motor control directly. EKF feedback is available (`feedback_source:=ekf`) with automatic fallback to raw if EKF data is stale or its twist is empty.
- **Turn effort capped ≤ forward effort.** Steering must never add speed. (Tested alternative — keeping turn effort by raising the outer side — reached 1.0 m/s when 0.5 was requested. Rejected.) This is also why tight arcs currently under-turn. Loosening the cap is a **design change, not a tuning change.**
- **ARC never reverses a side; SPIN only from rest.** Keeps relay switching near zero speed and avoids the mixer's bad zone.
- **Learned breakaway effort for spins.** Estimates load without a load sensor: start at 0.85× the learned value, ramp until the gyro shows rotation, blend into the learned value.
- **PI + feedforward, no D term.** Chain slack, 20 Hz encoders and delay would turn a D term into noise.

### Modes (`/drive/status`)

`DISABLED` (not armed/AUTO, or `$STS` stale) → `STOPPED` (0,0; brake closes) → `PREPARE` (tiny effort opens the brake, sets relays near zero) → `ARC` (both sides same direction, used for `linear.x≠0`) / `SPIN` (sides opposite, used for `angular.z≠0` at ~zero `linear.x`) → `STOPPING` (tiny effort keeps the brake open during coast-down) → `FAULT` (0,0).

Faults:

| Fault | Meaning / recovery |
|---|---|
| `SENSOR_STALE` | Clears after 1 s idle |
| `ARC_STALL` / `SPIN_STALL` | Full effort, no movement — toggle out of AUTO to clear |
| `WRONG_TURN_SIGN` / `WRONG_SPEED_SIGN` | Run the wheels-off / RC sign checks in `CLOSED_LOOP_GUIDE.txt` |

### Serial protocol (to the ESP32)

```
Format:   $CMD,<throttle>,<yaw>\n     20 Hz, 115200 8N1
Throttle: -1.000 to +1.000  (negative = reverse)
Yaw:      -1.000 to +1.000  (negative = left, positive = right)
```

Debug topics: `/drive/status` and `/drive/debug` (order: `v_ref, v_meas, w_ref, w_meas, left, right, throttle, yaw`). Gotchas: `w_ref` is **unsigned** during SPIN; `v_ref` is **stale** during STOPPED.

### Tuned parameters (`src/trov/config/bridge_507.yaml`)

| Param | Value | Param | Value |
|---|---|---|---|
| wheel_radius | 0.217 | deadband | 0.07 |
| wheel_base | 1.0 | speed_ff | 0.28 |
| ticks_per_rev | 2400 | yaw_ff | 0.8 |
| control_mode | closed_loop | arc_left_scale | 1.16 |
| feedback_source | raw (encoders + gyro) | spin_breakaway_init | 0.85 |
| max_speed | 0.7 | prepare_s | 0.4 |
| max_yaw_rate | 0.8 | kp_speed / ki_speed | 0.2 / 0.4 |
| max_arc_yaw_rate | 0.6 | kp_yaw / ki_yaw | 0.2 / 0.3 |
| accel_limit | 0.3 | yaw_accel_limit | 0.9 |
| max_effort_arc | 0.8 | max_effort_spin | 1.25 |

This is a tuned copy of `rover_bridge/config/bridge.yaml`, kept separate so the untouched original is always available for comparison (`bridge_params:=.../bridge.yaml` override). Only `closed_loop_bridge` reads this file; `cmd_vel_bridge` and `drive_monitor` always use the package defaults (0.23 m wheel radius).

Config is read **only at node startup**. Restart the full stack (`start_ulv_all.sh`) after any edit and confirm with `ros2 param get /closed_loop_bridge <param>`.

### Open tuning issues

From the 2026-11-07 `delivery_run1` analysis, the only full drive-data run so far:

- **Weak right curves:** only ~36–38% of commanded turn rate (left side physically stronger, hence `arc_left_scale`); inner (right) side near zero 36–47% of the time.
- **Stick-slip speed surges** on right curves at speed: ~1.5 s cycle, 0.15 ↔ 0.80 m/s (confirmed by encoders and LiDAR odometry; gyro spikes to −26°/s).
- **Start delay:** PREPARE → motion median 0.8 s, max 1.35 s (set by breakaway friction, not a tunable gain).
- **Spin drift:** spins drift rather than rotating cleanly in place; no fix identified yet (left side stronger).
- **Arc under-turn:** caused by the turn-effort ≤ forward-effort rule, so tight turns effectively become spins.

### Tuning workflow

1. Change **one** value in `bridge_507.yaml`.
2. Restart `start_ulv_all.sh`.
3. Drive a known route on `map2.pcd` (a reliable, repeatable testbed now that localization is fixed).
4. Record a bag: `/drive/debug /drive/status /cmd_vel /cmd_vel_safe /wheel/odom /imu/data /odometry/filtered /localization/pose_with_covariance /delivery/status /tf /tf_static`.
5. Compare `v_ref` vs `v_meas` and `w_ref` vs `w_meas` against the `delivery_run1` baseline (`bags/live_2026-11-07/delivery_run1/analysis.txt`).

Unit tests live in `src/rover_bridge/test/`. **pytest is broken on the NX — run tests on the laptop.**

### Standalone RC diagnostic tool

```bash
ros2 run rover_bridge drive_monitor --ros-args -p label:=empty
```

Reads `$ODM`/`$STS` from the serial port directly (never writes), refuses to start if a bridge is already publishing `/wheel/odom`, and starts the HWT605 driver itself if needed. Measures top speed, top turn rate, encoder distance, gyro direction, parked gyro noise and data rates, and suggests `max_speed` / `max_yaw_rate` at 80% of what was reached. It **cannot measure effort** (the ESP32 does not report it to the Jetson in MANUAL mode), so `deadband`, `speed_ff`, `yaw_ff` and `spin_breakaway_init` still have to be measured in `open_loop` mode or read from `/drive/debug` in closed-loop runs. Reports are saved to `~/507_drive_logs`.

## 11. Collision Monitor

A Nav2 `collision_monitor` node (`collision_monitor_507`) runs as part of the safe bringup, intercepting `/cmd_vel` → `/cmd_vel_safe` (which the bridge is remapped to read). It is a separate instance from the one defined in `nav2_params.yaml`, which is never activated: Humble 1.1.20's `max_points` semantics and per-node YAML precedence made the shared config unworkable.

- **Config:** `src/trov/config/collision_monitor_507.yaml`.
- **Source:** `/livox/points` (stays on the NX — never pulled to the laptop live), points between 0.25 m and 2.0 m above ground.
- **Zones:** polygon-based, selected at launch with `zones:=front|all`.
  - `front` (testing) watches only ahead of the bumper: PolygonStop near edge 0.70 m / far edge 1.1 m "stop", 1.35 m "slowdown", side half-width ±0.7 m (tuned 2026-11-11/12 to stop catching walls/kerbs beside the vehicle).
  - `all` (required before missions, because the delivery runner reverses on the return leg) uses the original all-round shapes from `nav2_params.yaml`.
- **Behavior:** passes `cmd_vel` through when clear, zeroes it when an obstacle is in a stop zone, slows to 50% in a slowdown zone. Publishes `/polygon_stop` only while `cmd_vel` is flowing — silence at idle is normal, not a fault.
- **Wiring:** during early autonomy testing the bridge was intentionally wired to raw `/cmd_vel` instead of `/cmd_vel_safe`. Confirm which wiring is live before assuming the collision monitor is in the loop. The "collision monitor active" readiness check in `start_ulv_all.sh` only confirms the node is up, not that the bridge subscribes to its output.

## 12. Delivery Runner & Route Recorder

### Delivery Runner (`delivery_runner_outdoor.py`)

- **State machine:** `IDLE → OUTBOUND → ARRIVED → DEPARTING → RETURNING → IDLE`.
- **Subscribes:** `/delivery/go` (route name), `/delivery/unloaded` (triggers return), `/delivery/cancel` (stops mission).
- **Publishes:** `/delivery/state`, `/delivery/available_routes` (JSON list, TRANSIENT_LOCAL QoS).
- **Navigation:** Nav2 `ComputePathThroughPoses` + `FollowPath`.
- **Routes:** stored in `src/trov/routes/outdoor_waypoints.yaml` as named routes, each a list of `[x, y, theta]` waypoints, grouped by the map they were recorded against. Routes recorded on the old map are **not** valid on `map2`, and vice versa.
- **Deletion:** `/delivery/delete_route`.

### Route Recorder (`outdoor_waypoints_recorder.py`)

- Captures the robot's pose at intervals while driven manually.
- **Topics:** `/waypoint_recorder/set_route`, `/start`, `/stop`, `/status`, `/available_routes_recorder`.
- Appends new routes to `outdoor_waypoints.yaml`; they then appear in Mission Control.

## 13. Phone Operator UI (`507_ui`)

React + Vite + Tailwind CSS, served on `:5173`, talking to ROS through the rosbridge WebSocket on `:9090`.

| Page | File | Function |
|---|---|---|
| Recording | `RecordingPage.jsx` | Live CCTV feed from the IP camera, playback with speed controls, calendar-based clip browsing |
| Mission Control | `MissionControl.jsx` | System launch/stop (via the :8077 launcher), health monitoring (rosbridge, odometry, localization, bridge), route selection, dispatch / unloaded / stop mission |
| Route Recorder | `RouteRecorder.jsx` | Name and record new delivery routes, view saved routes |

Key files: `src/App.jsx` (router), `src/components/DashboardLayout.jsx` (top nav), `src/lib/useRosBridge.js` (shared rosbridge WebSocket hook), `src/components/Collapsible.jsx` (accordion sections for phone layout).

**Mission Control flow:**

1. UI checks launcher `:8077/status` (OFFLINE / READY).
2. Operator presses LAUNCH SYSTEM → `POST :8077/launch` starts `start_ulv_all.sh`.
3. UI polls rosbridge for health topics (odometry, localization, bridge, rosbridge link) → ALL SYSTEMS GO.
4. Operator selects a route; DISPATCH publishes `/delivery/go`.
5. STOP MISSION publishes `/delivery/cancel`.
6. At the destination, UNLOADED publishes `/delivery/unloaded` and the rover returns.

## 14. Launcher Service (`ulv-launcher`)

Python standard-library HTTP server providing a start/stop control channel for the UI. It exists because rosbridge, the UI's normal ROS channel, is itself part of the stack it needs to start.

| Endpoint | Method | Action |
|---|---|---|
| `/status` | GET | `{"running": bool, "pid": int\|null}` |
| `/launch` | POST | Starts `start_ulv_all.sh` if not already running |
| `/stop` | POST | Sends SIGTERM to the running stack (its trap cleans up children) |

- **Location:** `~/ulv_launcher/launcher.py`, port `8077`.
- **Service:** `ulv-launcher.service` (`User=nvidia`, always-on).
- CORS is fully open: the service is intended for the robot's local WiFi network only. Do not expose this port beyond it.

## 15. CCTV Recording (`507_cam_rec`)

Always-on recording supervisor capturing RTSP video from the mast camera.

- **Location:** `~/507_cam_rec/recorder.py`.
- **Operation:** waits for the camera to respond → starts `ffmpeg` → writes fixed-length fragmented MP4 clips to `~/507_cam_rec/recordings/YYYY-MM-DD/HH-MM-SS.mp4` → restarts ffmpeg if it exits or the camera stops responding.
- **Service:** `cctv.service` (systemd, always-on).
- **UI integration:** the Recording page connects directly to the camera's RTSP/HTTP stream for live view and browses recorded clips through the camera's own API (not proxied through this recorder).

## 16. Systemd Services

| Service | Unit file | What it runs | Port |
|---|---|---|---|
| UI Server | `cctv-ui.service` | Vite dev server for `507_ui` (always-on, hot-reloads) | 5173 |
| Stack Launcher | `ulv-launcher.service` | HTTP launcher (`launcher.py`, `User=nvidia`) | 8077 |
| CCTV Recorder | `cctv.service` | Camera recording supervisor (`recorder.py`) | — |

All three are enabled (start on boot) and run independently. The autonomy stack (`start_ulv_all.sh`) is **not** a systemd service: it is started on demand via the launcher or a terminal, because it needs a parked, disarmed vehicle and an attentive operator.

## 17. Network & Connectivity

| Interface | Address / Port | Purpose |
|---|---|---|
| NX static IP | `192.168.1.11` (WiFi) / `nvidia@192.168.0.10` (ethernet) | All services |
| WiFi AP | `EF_507_2.4GHz` / `EF_507_5GHz` | Operator phone connects here |
| UI | `:5173` | Phone operator interface |
| Rosbridge WS | `:9090` | ROS ↔ UI communication (WebSocket) |
| Launcher HTTP | `:8077` | Stack start/stop control |
| Camera RTSP | Camera IP (local) | Live video + recording | 192.168.0.250
| SSH | `:22` | Development access (`nvidia@192.168.1.11`) |
| ExpressLRS | 915 MHz radio | TX ↔ RX manual control link (~1 km) |
| Livox LiDAR | `192.168.0.11` subnet | Point cloud data |

## 18. Data Flow

```
TRANSMITTER (RadioMaster)                     OPERATOR PHONE
      |                                             |
 ExpressLRS radio                              WiFi (192.168.1.11)
      |                                             v
 RECEIVER (RP1)                                507_ui (:5173)
      |                                         |        |
 MCU (Firmware)                           rosbridge     launcher
  |         |                               (:9090)      (:8077)
  v         v                                 |            |
Motors   Encoders                        ROS 2 GRAPH   start_ulv_all.sh
  |         |                                 v
  v         v
WHEELS   rover_bridge  <------>  /cmd_vel (Nav2)
         /drive/odom                    ^
             |                          |
             v                     Nav2 Planner
        EKF fusion  <-- Point-LIO       ^
             |            ^  ^          |
             v            |  |     /delivery/go
      /odometry/filtered  |  |   delivery_runner
             |           IMU LiDAR      ^
             v            |  |          |
      lidar_localization ---+---+  waypoint routes
        map2.pcd              outdoor_waypoints.yaml
             |
             v
       map -> odom TF

  IP CAMERA ----> 507_cam_rec (ffmpeg -> MP4 clips)
      |                |
      +----> 507_ui Recording Page (live RTSP view)
```

## 19. Current Status & Known Issues

- **Localization: done and validated.** `map2.pcd` is live on both machines, holding fitness 0.03–0.12, 0 rejects, ~93% tracking across two full autonomous route runs. Do not revisit unless new drift symptoms appear.
- **Active work: drive bridge tuning**, using `map2` localization as a stable, repeatable testbed. Open issues are listed in §10 (weak right turns, stick-slip surges, start delay, spin drift, turn-effort cap).
- **Collision monitor wiring:** confirm whether the bridge subscribes to `/cmd_vel` (raw, operator-only stop) or `/cmd_vel_safe` (collision-monitor-gated) before running any unattended mission. It was intentionally left on raw `/cmd_vel` during early autonomy testing.
- **Wheel odometry twist covariance is zero.** This may cause over-trust of wheel speed in `ekf_pointlio`; left as is pending a decision.
- **Hardcoded paths:** `nav2_params.yaml` historically contained hardcoded paths (`/data/trov_ws/...`) for behavior trees. Verify they match the deployment location.
- **pytest is broken on the NX.** Run `rover_bridge` / `trov` unit tests on the laptop.
- **Git state:** nothing in `rover_bridge` / `trov` had been committed as of the last recorded history note. Check current git status before assuming a commit reflects the running code.

## 20. Key File Reference

| File | Location | Purpose |
|---|---|---|
| `start_ulv_all.sh` | `~/ulv_ws/` | Main stack launcher |
| `live_nav_safe_bringup.launch.py` | `src/trov/launch/` | Launch: sensors + odom + localization + Nav2 + collision + bridge |
| `bridge_507.yaml` | `src/trov/config/` | Tuned drive bridge parameters (used by the safe bringup) |
| `bridge.yaml` | `src/rover_bridge/config/` | Original, untouched drive bridge parameters |
| `collision_monitor_507.yaml` | `src/trov/config/` | Collision zone configuration |
| `nav2_params.yaml` | `src/trov/config/` | Nav2 planner/controller/costmap config |
| `lidar_localization_mid360.yaml` | `src/trov/config/` | NDT localization parameters |
| `point_lio_mid360.yaml` | `src/trov/config/` | Point-LIO odometry config |
| `delivery_runner_outdoor.py` | `src/trov/scripts/` | Delivery mission state machine |
| `outdoor_waypoints_recorder.py` | `src/trov/scripts/` | Route recording node |
| `outdoor_waypoints.yaml` | `src/trov/routes/` | Saved delivery routes |
| `closed_loop_bridge.py` | `src/rover_bridge/rover_bridge/` | Closed-loop drive bridge node |
| `cmd_vel_bridge.py` | `src/rover_bridge/rover_bridge/` | Original open-loop bridge (fallback — never overwrite) |
| `drive_controller.py` | `src/rover_bridge/rover_bridge/` | Bridge control logic (pure, unit-tested) |
| `drive_monitor.py` | `src/rover_bridge/rover_bridge/` | Standalone RC-drive diagnostic tool |
| `BRIDGE_WORK_HISTORY.md` | `src/rover_bridge/` | History and reasoning behind the drive bridge design — read before changing it |
| `CLOSED_LOOP_GUIDE.txt` / `CLOSED_LOOP_TUNING_NOTES.txt` | `src/rover_bridge/` | Start order, vehicle test steps, per-parameter tuning guidance |
| `map2.pcd` / `map.pcd` | `~/ulv_ws/` | Active / previous 3D localization map |
| `launcher.py` | `~/ulv_launcher/` | HTTP stack launcher |
| `recorder.py` | `~/507_cam_rec/` | CCTV recording supervisor |
| `MissionControl.jsx` / `RouteRecorder.jsx` | `507_ui/src/pages/` | Mission control / route recorder UI pages |
| `useRosBridge.js` | `507_ui/src/lib/` | Rosbridge WebSocket hook |

## 21. Project History

Condensed from `BRIDGE_WORK_HISTORY.md` and the session resume notes; see those files for detail.

1. **Inherited the `trov` package** from an older AGX Orin / RoboSense / Pixhawk build; most of its original docs describe that retired hardware.
2. **Diagnosed the open-loop bridge and firmware mixer** (excessive speeds from a misunderstood `max_speed`, nonlinear mixer bad zone near zero throttle) and built the closed-loop `rover_bridge` without firmware changes. Validated first against a simulated vehicle / fake ESP32 (40,500-case mixer parity test, 20 unit tests), then on hardware.
3. **Compared odometry sources** (FAST-LIO, Point-LIO, EKF, `ekf_pointlio`); found and fixed an IMU-queue bug that caused divergence on sensor data bursts after a stall; settled on `ekf_pointlio` as default.
4. **First real hardware drives:** teleop, then closed-loop, then full delivery missions, including direction/sign checks, wheel radius / deadband / feedforward measurement, and the first two tuning passes from straight-line and delivery-run analysis.
5. **Fixed the localization aliasing problem** (missing `livox_frame` TF blocking IMU deskew) in the warehouse's repeating-shelf environment; rebuilt the map, validated it, and made `map2.pcd` the production map.
6. **Currently tuning the drive bridge** against the known issues (asymmetric turning, stick-slip, start delay, spin drift), using the now-reliable localization as a repeatable test harness.

---

Parameter values are tuned iteratively; verify against the current config files before relying on them.
