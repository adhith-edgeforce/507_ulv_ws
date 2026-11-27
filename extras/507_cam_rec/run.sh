#!/usr/bin/env bash
#
# Launch the whole CCTV system as ONE process:
#   - recorder.py  (records + finalizes clips)
#   - server.py    (the web API on :8000)
#   - retention.py (14-day cleanup, re-run every hour)
#
# systemd runs this one script. If any part exits, the script stops them all
# and systemd restarts the lot.
#
cd "$(dirname "$0")"

# use the venv if one exists, otherwise system python3
PY="$(dirname "$0")/.venv/bin/python"
[ -x "$PY" ] || PY=python3

# when this script stops (or a child dies), stop every child it started
pids=()
cleanup() {
  trap - EXIT INT TERM
  kill "${pids[@]}" 2>/dev/null
}
trap cleanup EXIT INT TERM

# three direct children (no wrapper subshells, so nothing escapes cleanup):
"$PY" retention.py --loop &   # 14-day cleanup, loops hourly on its own
pids+=($!)

"$PY" server.py &             # the web API on :8000
pids+=($!)

"$PY" recorder.py &           # records + finalizes (also manages its own ffmpeg)
pids+=($!)

# wait for the first component to exit, then cleanup() stops the rest
wait -n
