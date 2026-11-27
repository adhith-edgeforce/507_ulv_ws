# TROV — Livox MID360S Odometry / Mapping / Localization Pipeline

This document covers the consolidated LiDAR pipeline built around the **Livox
MID360S**. Everything lives flat under `trov/launch` and `trov/config` (no
indoor/outdoor split). The older `launch/indoor`, `launch/outdoor` and the
Gazebo `bringup_indoor.launch.py` are **not** part of this pipeline and are left
as-is.

---

## 1. Concept

Standard REP-105 TF tree:

```
map ──(localization)──> odom ──(odometry)──> base_link ──(URDF)──> lidar_link / imu_link / wheels ...
```

- **One** node owns `odom → base_link` at a time — the chosen odometry source.
  There are **four** interchangeable sources (see §3): `ekf` (wheel + IMU
  dead-reckoning), `fastlio`, `pointlio`, and `ekf_pointlio` (Point-LIO fused
  with wheel + IMU through an EKF).
- **lidar_localization** owns `map → odom` (no GPS, so no second EKF).
- Robot frames come from the URDF via `robot_state_publisher` (full bringup),
  or from a placeholder static TF in the sensor launch (standalone testing).

### The two IMUs (important)
- **`/livox/imu`** — the MID360's *internal* IMU. Used **only** by the LIO
  nodes (FAST-LIO / Point-LIO). They correct the small lidar↔IMU offset
  internally via `extrinsic_T/R`, so the LIO "body" frame is treated as
  **`lidar_link`**.
- **`imu/data`** — the *external* hwt605 IMU on the chassis (`imu_link` in the
  URDF). Used by the EKF, and its gyro is the yaw-rate feedback for the
  closed-loop `rover_bridge`.

### The cloud-format relay
The MID360 driver runs in **CustomMsg** mode (needed by the LIOs). A small C++
relay (`livox_to_pointcloud2`) republishes each scan as **PointCloud2** on
`/livox/points` (needed by mapping + localization), byte-identical to the
driver's native PointCloud2. Both formats are on the bus continuously.

```
MID360S → livox_ros_driver2 ─┬─> /livox/lidar (CustomMsg) → FAST-LIO / Point-LIO
                             └─> /livox/imu   (Imu)       → FAST-LIO / Point-LIO
            /livox/lidar → [livox_to_pointcloud2] → /livox/points (PointCloud2)
                                                     → lidar_slam / lidar_localization
                                                     → Nav2 costmaps
```

---

## 2. Standard interfaces

| Thing | Value |
|---|---|
| Lidar points (CustomMsg) | `/livox/lidar` |
| Lidar points (PointCloud2) | `/livox/points` |
| Lidar IMU (internal) | `/livox/imu` |
| External IMU (EKF) | `imu/data` |
| Wheel odometry | `/wheel/odom` |
| Odometry output (all sources) | `/odometry/filtered` |
| Lidar frame | `lidar_link` |
| Frames | `map` → `odom` → `base_link` |

All four odometry launches publish the **same** contract
(`/odometry/filtered` + `odom → base_link`), so they are drop-in swappable.

---

## 3. Launch files (`trov/launch/`)

| File | Purpose | Owns TF |
|---|---|---|
| `livox_mid360.launch.py` | Sensor bringup: driver (CustomMsg) + relay + sensor TFs | `base_link → lidar_link`, `base_link → imu_link` |
| `ekf_odometry.launch.py` | Wheel + external-IMU odometry (robot_localization) | `odom → base_link` |
| `fastlio_odometry.launch.py` | **Primary** lidar-inertial odometry (FAST-LIO2) | `odom → base_link` |
| `pointlio_odometry.launch.py` | Backup lidar-inertial odometry (Point-LIO) | `odom → base_link` |
| `ekf_pointlio_odometry.launch.py` | **Fused** Point-LIO + external-IMU + wheel (EKF) | `odom → base_link` |
| `mapping.launch.py` | Build a map (lidar_slam_ros2) | `map → odom → base_link` |
| `localization.launch.py` | Sensor + odometry + map-based localizer | `map → odom` |
| `bringup.launch.py` | **Combined hardware bringup** (RSP + sensor + odom + localize) | full tree |

## 4. Config files (`trov/config/`)

| File | Used by |
|---|---|
| `MID360s_config.json` | MID360S driver (set host/lidar IPs here) |
| `ekf.yaml` | `ekf_odometry` |
| `fast_lio_mid360.yaml` | `fastlio_odometry` |
| `point_lio_mid360.yaml` | `pointlio_odometry` / `ekf_pointlio_odometry` |
| `ekf_pointlio.yaml` | `ekf_pointlio_odometry` |
| `lidarslam_mapping.yaml` | `mapping` (scan_matcher + graph_based_slam) |
| `lidar_localization_mid360.yaml` | `localization` / `bringup` |

---

## 5. How to run

```bash
source /opt/ros/humble/setup.bash
source ~/Projects/ros2_ws/install/setup.bash
```

### Test each odometry on its own
```bash
ros2 launch trov ekf_odometry.launch.py            # wheel + external IMU
ros2 launch trov fastlio_odometry.launch.py        # FAST-LIO (primary)
ros2 launch trov pointlio_odometry.launch.py       # Point-LIO (backup)
ros2 launch trov ekf_pointlio_odometry.launch.py   # Point-LIO + IMU + wheel (EKF)
```
Check: `ros2 topic echo /odometry/filtered` and `ros2 run tf2_tools view_frames`.

> **`ekf_pointlio` prerequisites.** Like `ekf_odometry`, the fused source does
> **not** start the wheel/IMU drivers — it expects `/wheel/odom`, `imu/data`
> and the `imu_link` TF to already be up (hardware bringup). Critically, run the
> wheel bridge with **`publish_tf:=false`** so the EKF alone owns
> `odom → base_link`:
> ```bash
> ros2 run rover_bridge cmd_vel_bridge --ros-args -p publish_tf:=false
> ```
> The same applies to the plain `ekf` source. Point-LIO publishes a zero pose
> covariance, so the bridge injects a fixed one (`pose_covariance_diagonal` in
> `ekf_pointlio_odometry.launch.py`) — tune it on real data.

### Build a map
```bash
ros2 launch trov mapping.launch.py use_sim_time:=false
# drive the robot around, then:
ros2 service call /map_save std_srvs/srv/Empty
# writes map.pcd in the directory you launched from; move it into trov/maps/
mv map.pcd ~/Projects/ros2_ws/src/trov/maps/
```

### Localize against a map
```bash
ros2 launch trov localization.launch.py \
    odom_source:=fastlio \
    map_path:=/home/ef-software/Projects/ros2_ws/src/trov/maps/map.pcd
```
(`odom_source:=fastlio | pointlio | ekf | ekf_pointlio`)

### Full hardware bringup (robot model + sensor + odom + localization)
```bash
ros2 launch trov bringup.launch.py                      # fastlio + localize
ros2 launch trov bringup.launch.py localize:=false      # odometry only
ros2 launch trov bringup.launch.py odom_source:=pointlio
ros2 launch trov bringup.launch.py map_path:=/abs/path/map.pcd rviz:=true
```

> The Gazebo simulation bringup is still `ros2 launch trov bringup_indoor.launch.py`
> — separate and unchanged.

---

## 6. TODO when the MID360S arrives

1. **Lidar mounting TF.** Set the measured pose of the MID360S:
   - Full bringup: edit `lidar_joint` origin in `description/trov.urdf.xacro`.
   - Standalone leaf launches: edit the `base_to_lidar_tf` arguments in
     `launch/livox_mid360.launch.py` (currently identity placeholder).
2. **Network.** Put the real host/lidar IPs in `config/MID360s_config.json`.
3. **Tuning.** The LIO extrinsics and the localizer thresholds carry sensible
   MID360 defaults but will want a tuning pass on real data.

## 7. Notes & caveats
- The LIO nodes also broadcast their own `camera_init → body/aft_mapped` TF.
  That is a **separate** subtree and does not conflict with `odom → base_link`
  (owned by `lio_odom_bridge.py`).
- `lidar_localization` is a lifecycle node; its launch auto-activates it.
- Localization needs an odometry source running (for `odom → base_link`) and a
  valid `map_path`, or it will not produce `map → odom`.
