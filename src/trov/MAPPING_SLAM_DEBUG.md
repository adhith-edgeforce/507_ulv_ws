# TROV lidar_slam mapping — debugging notes

**Last updated:** 2026-11-02
**Pipeline:** `mapping.launch.py` → `scan_matcher` (front end) + `graph_based_slam` (loop
closure back end), from `src/lidar_slam_ros2`. Tested in Gazebo (`bringup_indoor.launch.py`).

> This file replaces the 2026-10-29 version. Several conclusions in that version were wrong
> (crash cause, "keep `launch_sensor:=true` in sim", workspace path `~/Projects/ros2_ws`).

---

## 1. How to run

**Simulation**
```bash
ros2 launch trov bringup_indoor.launch.py
ros2 launch trov mapping.launch.py launch_sensor:=false point_cloud:=/points
```
- `point_cloud` is an alias for `cloud_topic`. Other argument names are silently ignored
  by ROS 2 launch (that was the original "no map" bug: `point_cloud:=` was not declared,
  so scan_matcher listened on the dead `/livox/points`).
- `launch_sensor:=false` is **correct in sim**: `robot_state_publisher` already publishes
  `base_link→lidar_link` (0.6, 0, 0.6) from the URDF. `launch_sensor:=true` would add a
  second, conflicting identity `base_link→lidar_link`.
- In RViz, view **`/modified_map`** (loop-corrected). `/map` is the raw front-end map.

**Real robot (MID360)**
```bash
ros2 launch trov mapping.launch.py use_sim_time:=false
```
- Defaults: `launch_sensor:=true`, `cloud_topic:=/livox/points`.
- Set `use_sim_time: false` in `config/lidarslam_mapping.yaml` too (both nodes).
- `use_odom: true` requires a real `odom→base_link` publisher (wheel encoders or EKF).
  Without one, set `use_odom: false` **and** `publish_tf: true` (old behaviour).

**Save the map:** `ros2 service call /map_save std_srvs/srv/Empty` → `map.pcd` in the
directory graph_based_slam was launched from.

---

## 2. Problems found and fixed (all confirmed on the live sim)

### 2.1 No map at all — wrong launch argument
`point_cloud:=/points` was not a declared argument; scan_matcher subscribed to
`/livox/points` (0 publishers), `/points` had 0 subscribers, and the `map` frame never
existed. **Fix:** `point_cloud` alias added to `mapping.launch.py`.

### 2.2 Pose "stays back" in featureless areas — no motion prior
With `use_odom: false`, the initial guess for each scan is the previous pose (no motion
model). Where the scan does not constrain forward motion (along flat walls, facing a
corner, floor-dominated scans, 180° sim FOV) NDT stays near "no motion" and lags.
**Fix:** wheel-odom prior (`use_odom: true`). That required a new TF layout:

```
map --(static identity, placeholder)--> odom --(Gazebo DiffDrive)--> base_link --(URDF)--> lidar_link
```
- scan_matcher `publish_tf: false` (it hardcodes `map→base_link`, which would give
  `base_link` two parents).
- Gazebo DiffDrive `publish_odom_tf: true`, `tf_topic: /tf` (bridged by `gz_bridge_indoor.yaml`).
- Consequence: the robot model in RViz follows **raw wheel odom**; the SLAM pose is on
  `/current_pose` / `/path`. A proper `map→odom = slam_pose · odom_pose⁻¹` publisher is
  still TODO (Nav2 will need it).

### 2.3 Odom lookup errors corrupted the pose — scan_matcher bug
`Lookup would require extrapolation into the future` on ~2/3 of scans: the cloud arrives
a few ms before odom for the same stamp. On failure the original code kept going with
a default (identity) transform, so the guess jumped back by the whole odom offset.
Measured with the robot **stationary**: pose jumping between x≈−0.5 and x≈9.5 (~10 m).
**Fix** (`scanmatcher/src/scanmatcher_component.cpp`, `receiveCloud`): `lookupTransform`
with a 0.1 s timeout; on failure skip the prior for that scan (throttled WARN) and keep
`previous_odom_mat_`. After: pose stable within 1–2 cm, 0 failures.

### 2.4 graph_based_slam crash (`std::bad_alloc` / `std::length_error`, exit -6) — back-end bug
In `searchLoop()`, the neighbour-submap loop
`submaps[id_min + j - search_submap_num_]` only checked the lower bound. A pose jump larger
than `distance_loop_closure` (e.g. from 2.3) makes an early submap a loop candidate while
only 2–3 submaps exist → read past the end → copying a garbage `SubMap` throws. This is
why it only crashed on cold start. (The old claim "empty map is guarded" was also wrong:
`initial_map_array_received_` does not guarantee non-empty `submaps`.)
**Fix** (`graph_based_slam/src/graph_based_slam_component.cpp`): `num_submaps == 0`
early return + upper-bound `break` in the neighbour loop.
**Verified:** 50 s driving circles → no crash, 44 loop checks, 14 pose adjustments,
`/modified_map` published each time.

### 2.5 RViz sim time
The mapping launch's RViz ran with `use_sim_time: false`. Now driven by the `use_sim_time`
launch argument (default `true`).

---

## 3. Files changed

| File | Change | Real robot impact |
|---|---|---|
| `lidar_slam_ros2/scanmatcher/src/scanmatcher_component.cpp` | odom lookup timeout + skip on failure | bug fix, keep |
| `lidar_slam_ros2/graph_based_slam/src/graph_based_slam_component.cpp` | bounds checks in `searchLoop` | bug fix, keep |
| `trov/config/lidarslam_mapping.yaml` | `use_odom: true`, `publish_tf: false` | needs real `odom→base_link` |
| `trov/launch/mapping.launch.py` | `point_cloud` alias, `use_sim_time` arg (RViz), `publish_map_odom` placeholder TF | pass `use_sim_time:=false` |
| `trov/description/trov_shapes_indoor.urdf.xacro` | DiffDrive publishes `odom→base_link` on `/tf` | sim only |

`src/lidar_slam_ros2` is an upstream git checkout — the two C++ fixes are **uncommitted
local changes**; re-apply them if you re-clone or pull. Rebuild after editing:
`colcon build --symlink-install --packages-select scanmatcher graph_based_slam`.

---

## 4. Suggested parameter changes (tried 2026-11-02, REVERTED -- see section 7)

Observed in the 2026-11-02 run: accepted loop closures scored ~0.004–0.005, rejected
candidates ~34, so there is a large margin on `threshold_loop_closure_score`.

**scan_matcher**

| Param | Now | Suggest | Why |
|---|---|---|---|
| `ndt_resolution` | 1.5 | **1.0** | small indoor room; finer cells capture boxes/posts, better constraint along plain walls |
| `vg_size_for_input` | 0.1 | **0.2** | fewer (mostly floor) points, faster and steadier NDT; 0.1 is finer than NDT at 1.0 can use |
| `scan_max_range` | 80.0 | **30.0** sim / ~40 real | sim lidar max is 30 m; far MID360 returns are sparse and noisy |
| `num_targeted_cloud` | 30 | 20–30 | local map size (×0.5 m = 10–15 m of history); larger = steadier but bakes in older drift |
| `trans_for_mapupdate` | 0.5 | keep | |
| `use_odom` | true | keep (sim) | the main fix for "staying back" |

**graph_based_slam**

| Param | Now | Suggest | Why |
|---|---|---|---|
| `loop_detection_period` | 500 ms | **1000–2000** | each check runs NDT + g2o + full map republish; 500 ms is CPU-heavy and caused 14 adjustments in 50 s |
| `threshold_loop_closure_score` | 1.5 | **1.0** | stricter against false closures; real closures score far below |
| `range_of_searching_loop_closure` | 20.0 | **10.0** | room is ~20 m; 20 m makes almost every old submap a candidate |
| `distance_loop_closure` | 10.0 | keep (8–10) | |

**Driving (matters more on hardware than in sim):** ~0.3–0.5 m/s, slow turns (≤0.3 rad/s),
avoid driving nose-up to plain walls, close at least one loop by returning to the start.
Gazebo's lidar has no motion smear, so speed matters little in sim; the real MID360 does
smear, and lidar_slam only de-skews with `use_imu: true`.

---

## 5. Remaining TODO

- Real `map→odom` publisher (replace the identity placeholder) — needed for Nav2.
- Real robot: `odom→base_link` source (encoders / EKF with hwt605 IMU) before `use_odom: true`.
- Sim lidar is 180° × (−20°…+30°); MID360 is 360° × (−7°…+52°). Matching the sim sensor
  would make tuning transfer better.
- Compare against FAST-LIO / Point-LIO (already in workspace, MID360 configs exist) as the
  front end for the real sensor.

---

## 6. Health check

```bash
ros2 node list | grep -E "scan_matcher|graph_based_slam"   # both present
ros2 topic info /points                                     # Subscription count >= 1 in sim
ros2 run tf2_ros tf2_echo map lidar_link                    # chain resolves
ros2 topic echo /current_pose --field pose.position         # stable when robot is still
```

---

## 7. Replay tuning against ground truth (2026-11-02) — RESULT

**Setup.** Sim lidar changed to a Mid-360S approximation (front 180 deg because of the cage,
-7..+52 deg vertical, 40 m, mount 0.59 m, pitched 25 deg down). One recorded lap,
`bags/sim_lap1` (224 s, 114 m, includes `/gt_poses` = Gazebo ground truth). Each trial replays
the bag through scan_matcher + graph_based_slam on `ROS_DOMAIN_ID=42` and scores the poses
against ground truth (sim-time matched). Harness + all results: `bags/results_sim_lap1/`
(`trial.sh NAME sm.key=val gbs.key=val [save=1]`, `results.txt`, `map_original.pcd`,
`map_tuned.pcd`). Replay is repeatable (NDT runs identical; GICP within ~2 cm).

**Findings.**
1. **Floor filter** (`use_height_filter`, `min_height: 0.15`): front-end error 0.14 -> 0.05 m mean
   (max 0.21 -> 0.10). Floor was ~40% of every scan.
2. **Loop closure was making the map worse.** With radius 20 m / gap 10 m it "closed" every
   submap against the one ~10 m back on the same path (100 fake closures per lap, scores up to
   1.49 accepted). Even true revisits hurt with NDT @ 2.0 m (loop matches ~0.2-0.3 m off).
3. **Fix:** revisit-only search + GICP matching. Map error **0.13 -> 0.04 m mean, 0.32 -> 0.07 m max**.
   With a deliberately drifty front end (filter off) it halves the error (0.14 -> 0.07 m), so it
   really corrects drift.
4. Front-end variants tried and rejected: scan_matcher `ndt_resolution 1.0` (worse);
   `vg_size_for_input 0.2` (same front end, ~2x fewer points: an option if the robot PC is slow).

**Applied to `config/lidarslam_mapping.yaml`** (backup: `lidarslam_mapping.ORIGINAL_2026-11-02.yaml`):

| graph_based_slam | was | now |
|---|---|---|
| `registration_method` | NDT | **GICP** |
| `threshold_loop_closure_score` | 1.5 | **0.3** |
| `distance_loop_closure` | 10.0 | **15.0** |
| `range_of_searching_loop_closure` | 20.0 | **3.0** |

**Limits.** One lap in one simulated room; Gazebo cannot reproduce Livox's non-repetitive pattern
or real noise. Closures now only fire when the route passes **within 3 m** of a place visited
>15 m of travel earlier — plan routes that revisit aisle ends. Re-validate on a real-robot bag
(no ground truth there: judge by revisits / known distances).
