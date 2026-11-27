#!/bin/bash
# =============================================================================
# start_ulv_all.sh  --  507 ULV FULL mission stack  (consolidated 2026-11-16)
# =============================================================================
# One script, everything ported in:
#   * live_nav_safe_bringup.launch.py  -> sensors + odometry + localizer (map2.pcd)
#     + Nav2 + COLLISION MONITOR (collision_monitor_507) + the TUNED bridge
#     (bridge_507.yaml: accel_limit 0.4, kp_speed 0.2).
#   * rosbridge (ws :9090 for the 507_ui pages)
#   * route recorder, delivery runner.
#
# Readiness is checked by PUBLISHER COUNT (graph discovery) -- NOT `ros2 lifecycle
# get` (hangs under load) and NOT `ros2 topic hz` (needs message flow, unreliable
# while the NX is busy). The bringup log streams LIVE to this terminal (debug open).
# Ctrl+C (or TERM/HUP / closing the terminal) KILLS THE WHOLE STACK cleanly.
#
# Run on the NX, vehicle parked & DISARMED:   ~/ulv_ws/start_ulv_all.sh
# Logs: ~/ulv_logs/<time>_ulv/.   Stop from elsewhere: pkill -f start_ulv_all.sh
# =============================================================================
set -u
WS=~/ulv_ws
LOG=~/ulv_logs/$(date +%Y-%m-%d_%H-%M-%S)_ulv
mkdir -p "$LOG"
set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash" 2>/dev/null
set -u

say()  { echo "[$(date +%H:%M:%S)] $*"     | tee -a "$LOG/start.log"; }
warn() { echo "[$(date +%H:%M:%S)] !!! $*" | tee -a "$LOG/start.log" >&2; }

# --- refuse a second copy, then clear stale DDS shared memory -----------------
if pgrep -f "[c]losed_loop_bridge|[c]md_vel_bridge|[l]ive_nav_safe_bringup|[l]ive_nav_bringup|[l]ive_localization_test" >/dev/null; then
    warn "a bringup/bridge is already running -- stop it first:"
    pgrep -fa "[c]losed_loop_bridge|[c]md_vel_bridge|[l]ive_nav_safe_bringup|[l]ive_nav_bringup|[l]ive_localization_test" | cut -c1-100
    exit 1
fi
ls /dev/shm/ 2>/dev/null | grep -iE 'fastrtps|fast_dds' | while read -r f; do rm -f "/dev/shm/$f" 2>/dev/null; done

PIDS=(); NAMES=(); declare -a DEAD=(); TAILPID=""

start() {   # start NAME LOGFILE COMMAND...  (own session: a group-kill reaches every child)
    local name=$1 logf=$2; shift 2
    setsid "$@" > "$LOG/$logf" 2>&1 < /dev/null &
    PIDS+=($!); NAMES+=("$name")
    say "launched $name  (pid $!, log $LOG/$logf)"
}

ready_pub() {   # TOPIC SECONDS LABEL -- wait for publisher count >=1 (load-tolerant)
    local t=$1 secs=$2 label=$3
    local deadline=$(( $(date +%s) + secs ))
    while [ "$(date +%s)" -lt "$deadline" ]; do
        timeout 5 ros2 topic info "$t" 2>/dev/null | grep -qE 'Publisher count: [1-9]' && { say "   OK  $label  ($t up)"; return 0; }
        sleep 2
    done
    warn "  $label NOT confirmed ($t no publisher after ${secs}s) -- check the logs"; return 1
}

cleanup() {
    trap - INT TERM HUP
    [ -n "$TAILPID" ] && kill -- -"$TAILPID" 2>/dev/null   # kill the tail|grep group
    say "shutting down -- killing the whole stack cleanly..."
    local i p a
    for (( i=${#PIDS[@]}-1; i>=0; i-- )); do kill -INT -- -"${PIDS[$i]}" 2>/dev/null; done
    for _ in $(seq 1 24); do
        a=0; for p in "${PIDS[@]}"; do kill -0 "$p" 2>/dev/null && a=1; done
        [ "$a" = 0 ] && break; sleep 0.5
    done
    for p in "${PIDS[@]}"; do kill -TERM -- -"$p" 2>/dev/null; done; sleep 1
    for p in "${PIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
    pkill -9 -f '[l]ive_nav_safe_bringup|[l]idar_localization|[p]oint_lio|[e]kf_node|[c]ollision_monitor|[l]ifecycle_manager|[c]ontroller_server|[b]t_navigator|[p]lanner_server|[b]ehavior_server|[s]moother_server|[v]elocity_smoother|[w]aypoint_follower|[m]ap_server|[r]osbridge_websocket|[r]osapi|[c]losed_loop_bridge|[c]md_vel_bridge|[d]elivery_runner|[o]utdoor_waypoints|[l]ivox_ros_driver|[l]ivox_to_pointcloud2|[l]io_odom_bridge|[o]dom_guard|[h]wt605|[s]tatic_transform_publisher' 2>/dev/null
    say "all stopped. logs: $LOG"
    exit 0
}
trap cleanup INT TERM HUP

say "=== 507 ULV FULL stack (map2.pcd + collision monitor + bridge_507) ==="
say "logs: $LOG"

# --- 1. bringup (sensors + odometry + localizer + Nav2 + collision_monitor_507 + tuned bridge)
start bringup bringup.log ros2 launch trov live_nav_safe_bringup.launch.py
# stream the bringup log LIVE to this terminal from the start (debug open)
say "----- live logs: all nodes, low volume (lidar_localization scan-spam filtered) -----"
# Stream EVERY component's log to this terminal (not just bringup) and drop the
# per-scan lidar_localization flood (IMU smoother diverge / recovery supervisor /
# seed-consistency gate) so the other nodes stay readable. To hide more noise add
# patterns to the grep -vE below, e.g. |Failed to meet update rate  (EKF overload).
# setsid => own process group so cleanup kills tail+grep together; tail -F picks up
# the rosbridge/recorder/delivery logs when they are created later.
LOG_SPAM='IMU smoother diverged|Recovery supervisor state transition|IMU seed consistency gate'
setsid bash -c 'stdbuf -oL tail -q -n 2 -F "$@" 2>/dev/null | grep --line-buffered -vE "$0"' \
    "$LOG_SPAM" \
    "$LOG/bringup.log" "$LOG/rosbridge.log" "$LOG/recorder.log" "$LOG/delivery.log" &
TAILPID=$!
sleep 1

say "verifying each component (publisher-count -- load-tolerant):"
ready_pub /livox/points          60 "lidar driver"
ready_pub /imu/data              30 "chassis IMU"
ready_pub /odometry/filtered     60 "odometry (point_lio + EKF)"
ready_pub /alignment_status      90 "localizer (NDT on map2.pcd)" || warn "localizer unconfirmed -- check bringup.log above"

# --- 2. rosbridge (507_ui) ---
start rosbridge rosbridge.log ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090

# --- 3. route recorder (needs the localizer) ---
start recorder recorder.log ros2 run trov outdoor_waypoints_recorder.py

# --- 4. Nav2 + collision monitor must be up before a mission ---
ready_pub /local_costmap/costmap 90 "Nav2 (costmaps up)"
if ready_pub /polygon_stop 60 "collision monitor (zones active)"; then
    say "SAFE: collision monitor is active -- obstacles ahead will slow/stop the vehicle."
else
    warn "#### COLLISION MONITOR NOT CONFIRMED -- do NOT run autonomous missions ####"
fi

# --- 5. delivery runner (needs Nav2) ---
start delivery delivery.log ros2 run trov delivery_runner_outdoor.py

IP=$(ip -4 -o addr show enP8p1s0 2>/dev/null | awk '{print $4}' | cut -d/ -f1)
say "========================================================================"
say "ALL STARTED.  map2.pcd | rosbridge ws://${IP:-<NX IP>}:9090 | Ctrl+C = stop EVERYTHING"
say "========================================================================"

# --- stay foreground; report any component that dies (tail keeps streaming) ---
while true; do
    sleep 3
    for i in "${!PIDS[@]}"; do
        if ! kill -0 "${PIDS[$i]}" 2>/dev/null && [ -z "${DEAD[$i]:-}" ]; then
            DEAD[$i]=1; warn "component '${NAMES[$i]}' exited -- see $LOG/${NAMES[$i]}.log"
        fi
    done
done
