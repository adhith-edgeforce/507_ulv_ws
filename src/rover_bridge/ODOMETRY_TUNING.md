# Odometry Tuning Guide — `rover_bridge`

How the wheel odometry in `cmd_vel_bridge.py` works, why it needs tuning for a
**skid-steer** robot, and exactly what to change to make a drive-a-loop-and-
come-back test close to near-zero.

This covers three things people get wrong first:

1. The bridge publishing TF when the EKF should own it.
2. Measurement **covariance** on `/wheel/odom`.
3. The **diff-drive vs. skid-steer** kinematic model.

---

## 0. Pipeline recap

```
ESP32 encoders ──$ODM──> cmd_vel_bridge ──/wheel/odom──┐
                                                        ├─> ekf_filter_node ─> /odometry/filtered
hwt605 IMU ───────────────────────────── /imu/data ────┘        (owns odom -> base_link TF)
```

- `cmd_vel_bridge.py` integrates left/right ticks into a pose and publishes
  `nav_msgs/Odometry` on `/wheel/odom`.
- The EKF (`trov/config/ekf.yaml`) fuses **wheel Vx + Vyaw** and **IMU absolute
  yaw + yaw-rate** into `/odometry/filtered` and the `odom -> base_link` TF.
- There is **no global correction** (no GPS, no map EKF in this launch), so the
  fused pose is pure dead reckoning. The loop-closure error *is* the drift
  measurement. "Good" = small relative to distance travelled (~1–3 % of path
  length for a well-tuned skid-steer), **not** literally zero.

---

## 1. The bridge must NOT publish TF

**Problem.** `cmd_vel_bridge.py` broadcasts `odom -> base_link`
(`self.tf_broadcaster.sendTransform(...)`), *and* the EKF also publishes
`odom -> base_link` (`ekf.yaml: publish_tf: true`). Two publishers on one
transform produce a jittering, flip-flopping TF tree and will wreck any
localization / mapping that consumes it.

**Rule.** When the EKF runs, the bridge's raw pose is an **input only**. The EKF
owns `odom -> base_link`.

**What to change.** Gate the broadcast behind a param that defaults to `false`:

```python
self.declare_parameter('publish_tf', False)   # EKF owns odom->base_link
self.publish_tf = self.get_parameter('publish_tf').value
...
if self.publish_tf:
    self.tf_broadcaster.sendTransform(tf)
```

Run standalone (no EKF, just want the TF for a quick RViz check)? Launch with
`publish_tf:=true`. Running the EKF? Leave it `false`.

> The `/wheel/odom` **topic** keeps publishing either way — only the TF
> broadcast is gated. The EKF needs the topic.

---

## 2. Covariance — what it is, why it matters, how to tune it

### What it is
Each `nav_msgs/Odometry` carries a 6×6 **covariance** for pose and another for
twist (row-major, 36 floats). To the EKF this is the **measurement-noise matrix
`R`**: the variance (σ², in SI units²) it should assume for each measured
quantity.

- **Small covariance → "I trust this"** → the measurement pulls the fused
  estimate hard toward itself.
- **Large covariance → "I'm unsure"** → the measurement barely moves the
  estimate.

The EKF blends wheels and IMU weighted **inversely** by their covariances. If
two sensors disagree, the one with smaller covariance wins.

### Why you must change it
`cmd_vel_bridge.py` leaves the covariance all zeros. Zero variance means
"infinitely certain," which is meaningless and, in robot_localization,
unreliable (it can make the filter reject or mishandle the input). **You must
publish realistic, non-zero covariances** for the quantities the EKF actually
fuses.

### Which entries matter
The EKF config (`ekf.yaml`) fuses **only** these from `/wheel/odom`:

| quantity | state slot | twist.covariance index |
|---|---|---|
| Vx (forward velocity) | element 6 | **[0]** |
| Vyaw (yaw rate)       | element 11 | **[35]** |

So you only need to set `twist.covariance[0]` and `twist.covariance[35]`.
(Pose covariance on `/wheel/odom` is irrelevant here because the EKF does not
fuse wheel position — but setting the diagonal anyway is tidy.)

### How to pick the numbers
Covariance = (expected 1-σ error)². Start from a physical guess, then tune.

- Forward velocity good to ~±0.1 m/s → `Vx` var ≈ `0.1² = 0.01`.
- Yaw-rate from wheels on a **skid-steer** is poor (slip) → be pessimistic,
  `Vyaw` var ≈ `0.05`–`0.1` so the EKF leans on the IMU for heading.

```python
odom.twist.covariance[0]  = 0.01   # Vx   (m/s)^2
odom.twist.covariance[35] = 0.08   # Vyaw (rad/s)^2  -- loose; trust IMU for yaw
# optional, tidy pose diagonal (unused by this EKF):
# odom.pose.covariance[0]  = 0.05   # x
# odom.pose.covariance[7]  = 0.05   # y
# odom.pose.covariance[35] = 0.10   # yaw
```

### How to tune by observation
1. Drive and watch `/odometry/filtered` vs. each raw input.
2. **Fused output too jittery / chases a noisy sensor** → that sensor's
   covariance is too small. Increase it.
3. **Fused output ignores a sensor you trust / lags reality** → its covariance
   is too large. Decrease it.
4. On a skid-steer, if heading is off, make wheel `Vyaw` covariance *larger*
   (trust the IMU yaw more), not smaller.

> Secondary knob: `process_noise_covariance` in `ekf.yaml` (the `Q` matrix) sets
> how fast the filter lets the state change on its own. Tune it only after the
> per-sensor `R` values are sane. Bigger Q = filter reacts faster but noisier.

---

## 3. Diff-drive vs. skid-steer kinematics

### What the code does now (textbook differential drive)
`cmd_vel_bridge.py`:

```python
ds     = (dl + dr) / 2.0            # forward distance
dtheta = (dr - dl) / self.wheel_base
```

This is the exact **two-wheel differential-drive** model. It assumes wheels roll
without lateral slip and that turning rate is set by the *geometric* track
width.

### Why that is wrong for skid-steer
A skid-steer robot has no steering joints; it turns by **forcing the wheels to
skid sideways**. For a given left/right speed difference it rotates *less* than
the geometry predicts, as if the track were **wider** than it physically is.
Feeding the physical track into `dtheta = (dr - dl) / wheel_base` therefore
**over-estimates yaw** → the loop won't close.

### The textbook skid-steer model (ICR)
Yes, there is a standard one: the **Instantaneous Center of Rotation (ICR)
kinematic model** — Mandow et al., *"Experimental kinematics for wheeled
skid-steer mobile robots,"* IROS 2007. It adds a slip-correction term:

```
dtheta = (dr - dl) / (2 * y_ICR)
```

where `y_ICR` is the **effective** half-track found experimentally, always
larger than the physical half-track. A common equivalent form uses a scalar
slip/skid factor `α ∈ (0,1]`:

```
dtheta_skid = α * (dr - dl) / wheel_base_physical
```

### What this means for you (the practical part)
You do **not** need to rewrite the math. The ICR model collapses to: *treat
`wheel_base` as an empirical effective track width, not a tape measurement.*

So the code stays as-is; you **calibrate `wheel_base` upward** until odom yaw
matches reality (see §4). Document the tuned value as "effective track width,"
because it will not equal the physical dimension — that is expected and correct
for skid-steer.

> If you later want proper behaviour at very different turn radii (tight spins
> vs. gentle arcs slip differently), upgrade to the full ICR model with separate
> longitudinal/lateral ICR terms. For a drive-a-loop odom check, a single
> effective `wheel_base` is enough.

---

## 4. Calibration procedure

Do these **in order**. Each isolates one parameter. All params live in
`cmd_vel_bridge.py` (overridable from `launch/bridge_launch.py`).

> **Starting values (confirmed 2026-11-05):** `wheel_radius=0.23`,
> `wheel_base=1.0`, in the code defaults and `config/bridge.yaml`. The earlier
> mismatch with the launch file is resolved.

### 4a. Translation scale → `wheel_radius` (and `ticks_per_rev`)
`meters_per_tick = 2*pi*wheel_radius / ticks_per_rev`.

1. Confirm `ticks_per_rev` from the encoder datasheet
   (CPR × gear ratio × quadrature edges). Get this exact.
2. Mark a tape-measured straight line (≥10 m). Drive it straight, slow.
3. Read `/wheel/odom` `pose.position.x` over the run.
4. `wheel_radius_new = wheel_radius_old × (measured_distance / reported_distance)`.

**Do you have to change it?** Only if step 3 disagrees with the tape. Note
loaded rubber tires have an *effective rolling radius* a few % smaller than the
unloaded geometric radius, so a small correction is common — but **measure, do
not assume.**

### 4b. Heading scale → effective `wheel_base` (the skid-steer fix)
1. With translation calibrated, command a slow **in-place spin** of exactly N
   full turns (N=5–10 averages out start/stop error).
2. Compare the **odom** yaw change to ground truth (count physical turns, or use
   the IMU yaw which you trust more).
3. `wheel_base_new = wheel_base_old × (odom_yaw_change / true_yaw_change)`.
   Because skid-steer over-reports yaw, expect `wheel_base_new > physical track`.

### 4c. IMU yaw (dominates loop closure)
The EKF takes **absolute yaw from `/imu/data`**, so heading quality is mostly the
hwt605, not the wheels:
- Stationary yaw must be steady (`ros2 topic echo /imu/data`). Slow creep = gyro
  bias / mag disturbance.
- If yaw uses the magnetometer, do a hard/soft-iron cal away from motors and
  steel, or heading will be biased no matter how well the wheels are tuned.
- Verify REP-103 convention (ENU, yaw CCW-positive) and that the IMU is mounted
  aligned to `base_link`.

### 4d. Covariances → §2.

### 4e. Verify
```bash
# inputs live?
ros2 topic hz /wheel/odom
ros2 topic hz /imu/data
# watch fused pose
ros2 topic echo /odometry/filtered --field pose.pose.position
```
Mark a start spot + heading. Drive out, turn, return to the **exact** spot and
heading. Residual x/y/yaw is your drift. Run the loop 3–5× — consistent small
error (≈1–3 % of path length) = trustworthy odom. Error that grows every lap or
varies wildly = a calibration/slip problem, revisit 4b/4c.

---

## 5. Change checklist

- [x] Fix the code-vs-launch mismatch (`wheel_radius` / `wheel_base`).
- [ ] Confirm `ticks_per_rev`.
- [ ] Gate the TF broadcast behind `publish_tf` (default `false`). §1
- [ ] Publish non-zero `twist.covariance[0]` (Vx) and `[35]` (Vyaw). §2
- [ ] Calibrate `wheel_radius` via straight-line test. §4a
- [ ] Calibrate effective `wheel_base` via spin test (skid-steer). §4b
- [ ] Verify / calibrate IMU yaw. §4c
- [ ] Drive-the-loop verification, 3–5×. §4e

---

## References
- A. Mandow et al., "Experimental kinematics for wheeled skid-steer mobile
  robots," IROS 2007 — the ICR skid-steer model.
- `robot_localization` docs — "Preparing Your Data" and "Configuring
  robot_localization" (covariance / `R`, and `process_noise_covariance` / `Q`).
- REP-103 — standard units and axis/orientation conventions.
