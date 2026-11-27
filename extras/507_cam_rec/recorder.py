#!/usr/bin/env python3
"""
CCTV recorder supervisor.

- Waits until the camera answers ping
- Starts ffmpeg, which writes fixed-length fragmented-MP4 clips to
      <dir>/YYYY-MM-DD/HH-MM-SS.mp4
- Restarts ffmpeg if it exits, stalls, or the camera stops answering ping
- Stops cleanly on SIGINT/SIGTERM (so the last clip is finalised)

Usage:
    python3 recorder.py                      # run with config.yaml
    python3 recorder.py --quality 5          # override quality preset
    python3 recorder.py --list-presets       # show presets + disk estimates
    python3 recorder.py --dry-run            # print the ffmpeg command only
"""
import argparse
import logging
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from datetime import datetime, timedelta
from urllib.parse import quote

import yaml

log = logging.getLogger("recorder")
AUDIO_KBPS = 64
DAY_RE = re.compile(r"^\d{4}-\d{2}-\d{2}$")


# ---------------------------------------------------------------- config
def load_config(path):
    with open(path) as f:
        return yaml.safe_load(f)


def get_preset(cfg, n):
    presets = cfg["presets"]
    if n not in presets:
        sys.exit(f"Quality {n} not found in config. Available: {sorted(presets)}")
    return presets[n]


def build_rtsp_url(cfg, preset, mask=False):
    cam = cfg["camera"]
    user = quote(str(cam["user"]), safe="")
    pw = "****" if mask else quote(str(cam["password"]), safe="")
    path = cam["rtsp_path"].format(stream=preset.get("stream", 0))
    return f"rtsp://{user}:{pw}@{cam['ip']}:{cam.get('port', 554)}{path}"


def list_presets(cfg):
    rec = cfg["recording"]
    days = rec.get("retention_days", 14)
    audio = AUDIO_KBPS if rec.get("audio", True) else 0
    print(f"{'#':<3} {'Preset':<42} {'GB/day':>8} {f'{days}-day total':>14}")
    for n in sorted(cfg["presets"]):
        p = cfg["presets"][n]
        if p["mode"] == "transcode":
            kbps = p["bitrate_kbps"] + audio
            gb = kbps * 1000 / 8 * 86400 / 1e9
            print(f"{n:<3} {p['name']:<42} {gb:>8.1f} {gb * days:>11.0f} GB")
        else:
            print(f"{n:<3} {p['name']:<42} {'camera':>8} {'camera-set':>14}")
    print(f"\nCurrent selection: quality = {rec['quality']}")


# ---------------------------------------------------------------- ffmpeg
def build_ffmpeg_cmd(cfg, preset, url):
    rec = cfg["recording"]
    audio = rec.get("audio", True)
    out = os.path.join(os.path.abspath(rec["dir"]), "%Y-%m-%d", "%H-%M-%S.mp4")

    cmd = [
        "ffmpeg", "-hide_banner", "-loglevel", "warning", "-nostdin",
        "-rtsp_transport", "tcp",
        "-use_wallclock_as_timestamps", "1",
        "-i", url,
        "-progress", "pipe:1", "-nostats",
        "-map", "0:v:0",
    ]
    if audio:
        cmd += ["-map", "0:a:0?"]  # '?' = don't fail if the camera has no audio

    # ---- video
    if preset["mode"] == "copy":
        cmd += ["-c:v", "copy"]
    else:
        fps = int(preset.get("fps", 25))
        br = int(preset["bitrate_kbps"])
        enc = rec.get("encoder", "libx264")
        vf = []
        if preset.get("height"):
            vf.append(f"scale=-2:{int(preset['height'])}")
        vf.append(f"fps={fps}")
        cmd += [
            "-vf", ",".join(vf),
            "-c:v", enc,
            "-b:v", f"{br}k", "-maxrate", f"{br}k", "-bufsize", f"{br * 2}k",
            "-g", str(fps * 2),            # keyframe every 2s so clips cut cleanly
            "-pix_fmt", "yuv420p",
        ]
        if enc == "libx264":
            cmd += ["-preset", "veryfast", "-keyint_min", str(fps * 2),
                    "-sc_threshold", "0"]

    # ---- audio (camera sends G.711 8kHz; MP4/browsers want AAC at a standard
    #      rate, so resample to 48kHz - this also clears ffmpeg's bitrate warning)
    if audio:
        cmd += ["-c:a", "aac", "-b:a", f"{AUDIO_KBPS}k", "-ac", "1", "-ar", "48000"]
    else:
        cmd += ["-an"]

    # ---- segmenting into dated folders, fragmented MP4 (survives power loss)
    cmd += [
        "-f", "segment",
        "-segment_time", str(rec.get("segment_seconds", 300)),
        "-segment_atclocktime", "1",
        "-reset_timestamps", "1",
        "-segment_format", "mp4",
        # flush_packets=1 is essential: without it the muxer keeps fragments in
        # a buffer and a power cut leaves an empty/unplayable file
        "-segment_format_options",
        "movflags=frag_keyframe+empty_moov+default_base_moof:flush_packets=1",
        "-strftime", "1",
        out,
    ]
    return cmd


# ---------------------------------------------------------------- finalizer
# Clips are recorded as fragmented MP4 (survives power loss) but that format
# stores duration=0 in the header, so simple players and browsers show the
# wrong length and can't seek. Once a clip is closed we remux it (copy, no
# re-encode) into a clean faststart MP4 with the real duration.

def needs_finalize(path):
    """True if the file is still a fragmented clip (header duration == 0).
    Reads only the start of the file, so it's cheap even for large clips."""
    try:
        with open(path, "rb") as f:
            head = f.read(2_000_000)
    except OSError:
        return False
    idx = head.find(b"mvhd")
    if idx < 0:
        return True                      # moov not readable at start -> not finalized
    p = idx + 4
    ver = head[p]
    try:
        if ver == 1:
            ts = struct.unpack(">I", head[p + 20:p + 24])[0]
            du = struct.unpack(">Q", head[p + 24:p + 32])[0]
        else:
            ts = struct.unpack(">I", head[p + 12:p + 16])[0]
            du = struct.unpack(">I", head[p + 16:p + 20])[0]
    except struct.error:
        return True
    return (du == 0 or ts == 0)


def finalize_clip(path):
    """Remux one closed clip in place to a clean faststart MP4. Returns True on success."""
    tmp = path + ".fin"
    r = subprocess.run(
        ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-y",
         "-i", path, "-c", "copy", "-movflags", "+faststart", "-f", "mp4", tmp],
        stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True,
    )
    if r.returncode == 0 and os.path.exists(tmp) and os.path.getsize(tmp) > 0:
        os.replace(tmp, path)            # atomic, same filesystem
        return True
    if os.path.exists(tmp):
        os.remove(tmp)
    log.warning("could not finalize %s: %s", path, (r.stderr or "").strip()[:200])
    return False


# ---------------------------------------------------------------- supervisor
def ensure_day_dirs(base):
    """ffmpeg's segment muxer does not create folders, so we pre-create
    today's and tomorrow's (tomorrow's must exist before the midnight cut)."""
    now = datetime.now()
    for d in (now, now + timedelta(days=1)):
        os.makedirs(os.path.join(base, d.strftime("%Y-%m-%d")), exist_ok=True)


def ping(ip, port=554):
    """True if the camera answers ping. If the ping binary is missing,
    fall back to a TCP connect on the RTSP port."""
    if shutil.which("ping"):
        return subprocess.run(
            ["ping", "-c", "1", "-W", "1", ip],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        ).returncode == 0
    try:
        with socket.create_connection((ip, int(port)), timeout=1):
            return True
    except OSError:
        return False


class Supervisor:
    def __init__(self, cfg, preset):
        self.cfg = cfg
        self.preset = preset
        self.rec = cfg["recording"]
        self.ip = cfg["camera"]["ip"]
        self.port = cfg["camera"].get("port", 554)
        self.stop = threading.Event()
        self.proc = None

    def kill(self):
        p = self.proc
        if p and p.poll() is None:
            p.terminate()  # SIGTERM -> ffmpeg finalises the current clip
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()

    def wait_for_camera(self):
        announced = False
        while not self.stop.is_set():
            if ping(self.ip, self.port):
                return True
            if not announced:
                log.warning("Camera %s not reachable, waiting...", self.ip)
                announced = True
            self.stop.wait(self.rec.get("ping_interval", 3))
        return False

    def run_once(self):
        url = build_rtsp_url(self.cfg, self.preset)
        cmd = build_ffmpeg_cmd(self.cfg, self.preset, url)
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, bufsize=1)
        state = {"t": time.monotonic(), "val": None}

        def reader(proc):
            for line in proc.stdout:
                if line.startswith("out_time_us="):
                    v = line.strip().split("=", 1)[1]
                    if v != "N/A" and v != state["val"]:
                        state["val"], state["t"] = v, time.monotonic()

        threading.Thread(target=reader, args=(self.proc,), daemon=True).start()

        stall = self.rec.get("stall_timeout", 30)
        fails, last_ping = 0, time.monotonic()
        while not self.stop.is_set():
            if self.proc.poll() is not None:
                log.warning("ffmpeg exited with code %s", self.proc.returncode)
                break
            now = time.monotonic()
            if now - state["t"] > stall:
                log.warning("No new video for %ss, restarting ffmpeg", stall)
                break
            if now - last_ping >= 5:
                last_ping = now
                fails = 0 if ping(self.ip, self.port) else fails + 1
                if fails >= 3:
                    log.warning("Camera stopped answering ping, restarting")
                    break
            self.stop.wait(1)
        self.kill()

    def keep_dirs(self):
        base = os.path.abspath(self.rec["dir"])
        while not self.stop.is_set():
            ensure_day_dirs(base)
            self.stop.wait(30)

    def finalize_pass(self, min_age, failed):
        """Remux every closed, still-fragmented clip. min_age is how many seconds
        a clip must have been untouched to count as closed (15 while recording, to
        skip the live clip; 0 at shutdown, when ffmpeg is already stopped)."""
        base = os.path.abspath(self.rec["dir"])
        now = time.time()
        for day in os.listdir(base) if os.path.isdir(base) else []:
            dpath = os.path.join(base, day)
            if not (os.path.isdir(dpath) and DAY_RE.match(day)):
                continue
            for name in os.listdir(dpath):
                if not name.endswith(".mp4"):
                    continue
                p = os.path.join(dpath, name)
                if p in failed:
                    continue
                try:
                    if now - os.path.getmtime(p) < min_age:
                        continue
                except OSError:
                    continue
                if needs_finalize(p):
                    if finalize_clip(p):
                        log.info("finalized %s", os.path.relpath(p, base))
                    else:
                        failed.add(p)

    def finalizer(self):
        """Background loop: finalize closed clips every 10s (live clip excluded)."""
        failed = set()
        while not self.stop.is_set():
            self.finalize_pass(15, failed)
            self.stop.wait(10)

    def run(self):
        ensure_day_dirs(os.path.abspath(self.rec["dir"]))
        threading.Thread(target=self.keep_dirs, daemon=True).start()
        threading.Thread(target=self.finalizer, daemon=True).start()
        while not self.stop.is_set():
            if not self.wait_for_camera():
                break
            log.info("Camera reachable, recording started (%s)", self.preset["name"].strip())
            self.run_once()
            if not self.stop.is_set():
                self.stop.wait(self.rec.get("restart_delay", 3))
        # clean shutdown: ffmpeg is stopped, so finalize the last clip too
        # (min_age=0). A real power cut skips this but self-heals on next start.
        log.info("finalizing last clip...")
        self.finalize_pass(0, set())
        log.info("Recorder stopped")


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="CCTV recorder")
    ap.add_argument("--config", default="config.yaml")
    ap.add_argument("--quality", type=int, help="override quality preset number")
    ap.add_argument("--list-presets", action="store_true")
    ap.add_argument("--dry-run", action="store_true", help="print ffmpeg command and exit")
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    cfg = load_config(args.config)
    if args.quality is not None:
        cfg["recording"]["quality"] = args.quality

    if args.list_presets:
        list_presets(cfg)
        return

    preset = get_preset(cfg, cfg["recording"]["quality"])

    if args.dry_run:
        masked = build_rtsp_url(cfg, preset, mask=True)
        print(" ".join(build_ffmpeg_cmd(cfg, preset, masked)))
        return

    if not shutil.which("ffmpeg"):
        sys.exit("ffmpeg not found. Install it: sudo apt install ffmpeg")
    os.makedirs(cfg["recording"]["dir"], exist_ok=True)

    sup = Supervisor(cfg, preset)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: sup.stop.set())
    sup.run()


if __name__ == "__main__":
    main()
