# 507 ULV bridge tuning — session protocol

Layer-1 **verify-and-refine** pass for `src/trov/config/bridge_507.yaml`. The
feedforward baseline (speed_ff 0.28, yaw_ff 0.70, arc_left_scale 1.16,
spin_breakaway_init 0.40, deadband 0.07) was already measured on 2026-11-07, so
these tests only have to find where that baseline BREAKS:
right arcs, spin drift, and loaded rotation. Full theory: `../CLOSED_LOOP_TUNING_NOTES.txt`.

## Safety (every pulse)
- ARMED, AUTO, **deadman in hand**. **Disarm = the stop** — it cuts motors in
  firmware regardless of the scripts or the NX. The scripts' zeroing is tidy-up only.
- **Open space**, no people/obstacles in the lane (also keeps the collision
  monitor from interfering).
- Smallest values first. One pulse at a time, operator says go.

## Setup (ROS 2 sourced on the NX)
1. Bring up the stack (`start_ulv_all.sh`) so the closed-loop bridge is driving,
   publishing `/drive/debug` + `/drive/status`.
2. Start the logger ONCE, leave it running the whole session:
   ```
   python3 drive_logger.py
   ```
   (writes `~/ulv_ws/bags/bridge_tune_<date>.csv`; every pulse lands in it.)

## The four tests (fire each with drive_pulse.py; it auto-zeros)
Run at the **payload you actually carry**, on **firm ground** for the feedforward,
then repeat the arcs/spins on the rougher patch to check ki + headroom cope.

```
python3 drive_pulse.py 0.3  0.0  4     # 1 straight  -> speed_ff, deadband, L/R split
python3 drive_pulse.py 0.3  0.3  4     # 2 left arc   -> yaw_ff (left)
python3 drive_pulse.py 0.3 -0.3  4     # 3 right arc  -> yaw_ff (right) = the weak one
python3 drive_pulse.py 0.0  0.4  4     # 4 spin left  -> breakaway, drift
python3 drive_pulse.py 0.0 -0.4  4     #   spin right
```
Convention: `linear.x>0` forward, `angular.z>0` LEFT. Do each direction both ways.

Watch live while it runs: `ros2 topic echo /drive/status` (mode + learned
breakaway) and the vehicle itself.

## Read the results
Stop the logger (Ctrl-C), then:
```
python3 analyze_pulse.py ~/ulv_ws/bags/bridge_tune_<date>.csv
```
It prints, per pulse, **measured vs current (Δ)** for speed_ff / yaw_ff /
arc_left_scale / breakaway, plus turn-tracking %, spin ramp time, overshoot, and
in-place drift. Pass `--deadband`/`--speed-ff`/`--yaw-ff`/`--spin-breakaway` if
the config has moved.

## Then change ONE value, restart, re-run that ONE test
The bridge reads config only at startup — restart `start_ulv_all.sh` after any
edit and confirm with `ros2 param get /closed_loop_bridge <param>`. Keep both
machines in sync and back up `bridge_507.yaml` before each change.

## Known targets (what we expect to find)
- **Right arc weak**: single `yaw_ff` can't serve both sides; the outer (left)
  side hits `max_effort_arc` on right turns and the saturation handler eats the
  differential. Levers: `max_effort_arc` headroom; later, per-side gains or
  loosening the turn cap (**design changes — discuss first**).
- **Spin drift**: firmware spin path sends equal ± effort and does NOT
  compensate the weak left motor. Fix is a small code change (spin-side scale).
- **Loaded rotation**: needs higher spin effort, ramped SLOWLY so it doesn't
  break loose wildly. Governed by `spin_breakaway_init` (start point),
  `spin_ramp_rate` (how fast effort climbs — keep gentle), `max_effort_spin`
  (headroom), and `ki_yaw` (holds rate under load). Watch the analyzer's "ramp
  time" (too slow = raise init/ramp) and "overshoot" (>1.4 = lower
  spin_run_ratio / spin_ramp_rate).
```
```
