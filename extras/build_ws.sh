#!/usr/bin/env bash
#
# Build this workspace on any machine, under any workspace folder name.
# This version is tuned so a heavy build does not crash a laptop
# (out-of-memory freezes, thermal shutdowns, unresponsive desktop).
#
# Usage:
#   source /opt/ros/humble/setup.bash   # (or your distro)
#   ./build_ws.sh                        # full setup: SDK + rosdep + colcon
#   ./build_ws.sh --no-sdk               # skip the Livox SDK install step
#   ./build_ws.sh --no-rosdep            # skip rosdep
#   ./build_ws.sh --jobs 2               # cap parallel compile jobs
#   ./build_ws.sh --max-temp 88          # pause compiling above this CPU temp (C)
#   ./build_ws.sh --add-swap             # add an 8 GB swapfile until next reboot
#
# What keeps the laptop alive:
#   1. Fewer parallel jobs: ~1 per 3 GB RAM and at most half the CPU threads.
#   2. The build runs in a memory-capped cgroup (systemd-run), so if memory runs
#      out only the build is killed, not your desktop session.
#   3. Lowest CPU and disk priority (nice / ionice), so the UI stays responsive.
#   4. A thermal guard pauses the compilers when the CPU gets too hot and
#      resumes them once it cools down.
#
# IMPORTANT: copy only src/ to a new machine. Never copy build/ install/ log/
# or src/Livox-SDK2/build — stale CMake caches hard-code the old path.

set -euo pipefail

# Workspace root = the directory this script lives in (name-independent).
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS_DIR"

DO_SDK=1
DO_ROSDEP=1
DO_SWAP=0
JOBS=""
TEMP_PAUSE="${TEMP_PAUSE:-90}"     # pause compilers at/above this CPU temp (C)
TEMP_RESUME="${TEMP_RESUME:-80}"   # resume once at/below this temp (C)
while [ $# -gt 0 ]; do
  case "$1" in
    --no-sdk)     DO_SDK=0 ;;
    --no-rosdep)  DO_ROSDEP=0 ;;
    --add-swap)   DO_SWAP=1 ;;
    --jobs)       JOBS="${2:-}"; shift ;;
    --jobs=*)     JOBS="${1#*=}" ;;
    --max-temp)   TEMP_PAUSE="${2:-}"; shift ;;
    --max-temp=*) TEMP_PAUSE="${1#*=}" ;;
    *) echo "unknown option: $1"; exit 1 ;;
  esac
  shift
done
if [ "$TEMP_RESUME" -ge "$TEMP_PAUSE" ]; then
  TEMP_RESUME=$(( TEMP_PAUSE - 10 ))
fi

# --- Parallel job limit -----------------------------------------------------
# Heavy C++ (PCL/Eigen) can use 1.5-3 GB per g++. Allow ~1 job per 3 GB RAM,
# and never more than half the CPU threads, so the CPU does not sit at its
# thermal limit for the whole build.
NPROC="$(nproc)"
MEM_GB="$(awk '/MemTotal/ {printf "%d", $2/1024/1024}' /proc/meminfo)"
if [ -z "$JOBS" ]; then
  JOBS=$(( MEM_GB / 3 ))
  HALF=$(( NPROC / 2 ))
  if [ "$JOBS" -gt "$HALF" ]; then JOBS="$HALF"; fi
  if [ "$JOBS" -lt 1 ]; then JOBS=1; fi
  echo ">>> Auto job limit: $JOBS (RAM ${MEM_GB} GB, threads ${NPROC}). Override with --jobs N."
else
  echo ">>> Job limit: $JOBS (user-specified)"
fi
# Bound BOTH levels of parallelism:
#  - MAKEFLAGS caps compiler jobs inside each package
#  - --parallel-workers 1 builds one package at a time
# so at most JOBS g++ processes run at once -> predictable peak RAM.
export MAKEFLAGS="-j${JOBS}"
export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS}"

# --- ROS must be sourced ---
if [ -z "${ROS_DISTRO:-}" ]; then
  echo "ERROR: ROS_DISTRO is not set. Source your ROS first, e.g.:"
  echo "       source /opt/ros/humble/setup.bash"
  exit 1
fi
echo ">>> Workspace: $WS_DIR"
echo ">>> ROS_DISTRO: $ROS_DISTRO"

# --- Optional: extra swap (lasts until reboot) ------------------------------
if [ "$DO_SWAP" -eq 1 ]; then
  SWAPFILE=/swapfile_build
  if swapon --noheadings --show=NAME | grep -qx "$SWAPFILE"; then
    echo ">>> $SWAPFILE already active"
  else
    echo ">>> Adding 8 GB swap at $SWAPFILE (removed from use at reboot)"
    sudo swapoff "$SWAPFILE" 2>/dev/null || true
    sudo rm -f "$SWAPFILE"
    sudo fallocate -l 8G "$SWAPFILE"
    sudo chmod 600 "$SWAPFILE"
    sudo mkswap "$SWAPFILE" >/dev/null
    sudo swapon "$SWAPFILE"
  fi
fi

# --- Wrapper: low priority + memory cap -------------------------------------
# nice/ionice keep the desktop responsive. systemd-run puts the build in a
# cgroup: MemoryHigh makes it slow down before it can exhaust RAM, and
# MemoryMax kills only the build (never the desktop) if it still goes over.
RUN=(nice -n 19)
if command -v ionice >/dev/null 2>&1; then
  RUN=(ionice -c3 "${RUN[@]}")
fi
MEM_HIGH_MB=$(( MEM_GB * 1024 * 70 / 100 ))
MEM_MAX_MB=$(( MEM_GB * 1024 * 80 / 100 ))
if command -v systemd-run >/dev/null 2>&1 && \
   systemd-run --user --scope -q -p MemoryMax=64M true >/dev/null 2>&1; then
  RUN=(systemd-run --user --scope -q \
        -p "MemoryHigh=${MEM_HIGH_MB}M" -p "MemoryMax=${MEM_MAX_MB}M" "${RUN[@]}")
  echo ">>> Memory cap: high ${MEM_HIGH_MB} MB, max ${MEM_MAX_MB} MB (build only)"
else
  echo ">>> systemd-run memory cap unavailable; relying on the job limit only"
fi

# --- Thermal guard ----------------------------------------------------------
# Pauses the compiler processes (SIGSTOP) when the CPU is too hot and resumes
# them (SIGCONT) after it cools. The CPU sensor is k10temp (AMD) or coretemp.
TEMP_FILE=""
for h in /sys/class/hwmon/hwmon*; do
  case "$(cat "$h/name" 2>/dev/null || true)" in
    k10temp|coretemp) TEMP_FILE="$h/temp1_input"; break ;;
  esac
done

GUARD_PID=""
thermal_guard() {
  local paused=0 t
  while sleep 2; do
    t=$(( $(cat "$TEMP_FILE" 2>/dev/null || echo 0) / 1000 ))
    if [ "$paused" -eq 0 ] && [ "$t" -ge "$TEMP_PAUSE" ]; then
      paused=1
      echo ">>> [thermal] CPU ${t}C >= ${TEMP_PAUSE}C: pausing compilers to cool down" >&2
      pkill -STOP -u "$(id -u)" -x cc1plus || true
      pkill -STOP -u "$(id -u)" -x cc1 || true
    elif [ "$paused" -eq 1 ] && [ "$t" -le "$TEMP_RESUME" ]; then
      paused=0
      echo ">>> [thermal] CPU ${t}C <= ${TEMP_RESUME}C: resuming" >&2
      pkill -CONT -u "$(id -u)" -x cc1plus || true
      pkill -CONT -u "$(id -u)" -x cc1 || true
    fi
  done
}
cleanup() {
  if [ -n "$GUARD_PID" ]; then
    kill "$GUARD_PID" 2>/dev/null || true
  fi
  # Never leave compilers frozen if we exit while paused.
  pkill -CONT -u "$(id -u)" -x cc1plus 2>/dev/null || true
  pkill -CONT -u "$(id -u)" -x cc1 2>/dev/null || true
}
trap cleanup EXIT
if [ -n "$TEMP_FILE" ]; then
  thermal_guard &
  GUARD_PID=$!
  echo ">>> Thermal guard on: pause at ${TEMP_PAUSE}C, resume at ${TEMP_RESUME}C ($TEMP_FILE)"
else
  echo ">>> No CPU temp sensor found; thermal guard disabled"
fi

# --- 1. Livox SDK2: build fresh + install to /usr/local (needs sudo) ---
if [ "$DO_SDK" -eq 1 ]; then
  SDK_DIR="$WS_DIR/src/Livox-SDK2"
  if [ -d "$SDK_DIR" ]; then
    echo ">>> Building Livox-SDK2 (fresh build dir to avoid stale caches)"
    rm -rf "$SDK_DIR/build"
    mkdir -p "$SDK_DIR/build"
    ( cd "$SDK_DIR/build" && cmake .. && "${RUN[@]}" make -j"${JOBS}" && sudo make install )
    sudo ldconfig
  else
    echo ">>> src/Livox-SDK2 not found, skipping SDK install"
  fi
fi

# --- 2. Install system dependencies via rosdep ---
if [ "$DO_ROSDEP" -eq 1 ]; then
  if command -v rosdep >/dev/null 2>&1; then
    echo ">>> Running rosdep"
    rosdep update || true
    rosdep install --from-paths src --ignore-src -r -y || \
      echo ">>> rosdep reported issues (continuing)"
  else
    echo ">>> rosdep not installed, skipping (install: sudo apt install python3-rosdep)"
  fi
fi

# --- 3. Build the workspace ---
# -DDISTRO_ROS / -DROS_EDITION are read only by livox_ros_driver2; other
# packages ignore them. Keep --symlink-install consistent across all builds.
echo ">>> colcon build --symlink-install (parallel-workers 1, MAKEFLAGS=$MAKEFLAGS)"
if ! "${RUN[@]}" colcon build --symlink-install \
      --parallel-workers 1 \
      --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS="$ROS_DISTRO"; then
  echo ">>> BUILD FAILED. If a compiler was 'Killed', memory ran out. Check with:"
  echo "    dmesg | grep -i -E 'killed process|out of memory'"
  echo "    Then retry with fewer jobs (e.g. --jobs 2) and/or --add-swap."
  echo "    Details: $WS_DIR/log/latest_build/"
  exit 1
fi

echo ">>> Done. Source the workspace with:"
echo "    source $WS_DIR/install/setup.bash"
