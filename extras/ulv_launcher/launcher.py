#!/usr/bin/env python3
"""
507 ULV stack launcher  --  tiny HTTP control for start_ulv_all.sh.

The Mission Control UI (served on :5173) cannot start the stack over rosbridge,
because rosbridge itself lives *inside* the stack. This always-on service is the
one channel that is up before the stack, so the UI's "Launch System" button can
reach it. Python standard library only -- no pip, no internet, no extra deps.

Endpoints (CORS open; intended for the robot's local network only):
  GET  /status  -> {"running": bool, "pid": int|null}
  POST /launch  -> start start_ulv_all.sh if not already running
  POST /stop    -> TERM the running stack (its own trap kills every child)

Runs as user 'nvidia' via systemd (ulv-launcher.service). Fixed actions only --
it never executes arbitrary input from the request.
"""
import json
import os
import signal
import subprocess
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HOME    = os.path.expanduser("~")
WS_DIR  = os.path.join(HOME, "ulv_ws")
SCRIPT  = os.path.join(WS_DIR, "start_ulv_all.sh")
LOGDIR  = os.path.join(HOME, "ulv_logs")
PORT    = 8077
PATTERN = "start_ulv_all.sh"          # what identifies a running stack


def _pids():
    """PIDs of any running start_ulv_all.sh (the foreground supervisor)."""
    try:
        out = subprocess.run(["pgrep", "-f", PATTERN],
                             capture_output=True, text=True)
        return [int(x) for x in out.stdout.split()]
    except Exception:
        return []


def launch():
    pids = _pids()
    if pids:
        return {"ok": True, "already": True, "pid": pids[0]}
    os.makedirs(LOGDIR, exist_ok=True)
    logf = open(os.path.join(LOGDIR, "launcher_spawn.log"), "ab", buffering=0)
    env = dict(os.environ)
    env["HOME"] = HOME
    # start_new_session => independent of this service; the script sources ROS
    # itself and runs its own foreground supervisor loop.
    p = subprocess.Popen(
        ["/bin/bash", SCRIPT],
        stdout=logf, stderr=logf, stdin=subprocess.DEVNULL,
        start_new_session=True, env=env, cwd=WS_DIR,
    )
    return {"ok": True, "pid": p.pid}


def stop():
    pids = _pids()
    for pid in pids:
        # TERM the supervisor: start_ulv_all.sh traps TERM and its cleanup()
        # tears down the whole stack cleanly (documented stop path).
        try:
            os.kill(pid, signal.SIGTERM)
        except Exception:
            pass
    return {"ok": True, "stopped": pids}


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET,POST,OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "*")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        try:
            self.wfile.write(body)
        except Exception:
            pass

    def do_OPTIONS(self):
        self._send(204, {})

    def do_GET(self):
        if self.path.rstrip("/") in ("", "/status"):
            pids = _pids()
            self._send(200, {"running": bool(pids), "pid": pids[0] if pids else None})
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        path = self.path.rstrip("/")
        if path == "/launch":
            self._send(200, launch())
        elif path == "/stop":
            self._send(200, stop())
        else:
            self._send(404, {"error": "not found"})

    def log_message(self, *args):
        pass  # keep journald quiet


if __name__ == "__main__":
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print(f"ulv-launcher listening on :{PORT}  script={SCRIPT}", flush=True)
    srv.serve_forever()
