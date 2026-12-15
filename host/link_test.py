"""
Round-trip test of the command link (robot stopped, no runs).

Sends N "stop" commands to /cmd first without the video stream and then with
the stream open, to separate the delay of the wireless link from the load that
serving the video puts on the ESP32. Each command records its round trip and
the ESP32 clock in the answer; in the stream phase, the frames received and the
frames lost (gaps in X-Frame) up to that command are recorded as well.

Saved to data/experiments/link_test/link_test_<date>_<time>.csv, plus a JSON
with the settings, the code version and the firmware build.

Usage (from the repository root, host connected to ROBOT-AP):
  python host/link_test.py 200
"""

import argparse
import csv
import json
import re
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import requests

ROBOT_IP = "192.168.4.1"
STREAM = f"http://{ROBOT_IP}:81/stream"
CMD_URL = f"http://{ROBOT_IP}/cmd"
SPEED = 180            # same request as live_test.py sends
INTERVAL_S = 0.1       # pause between commands
WARMUP_S = 2.0         # stream open before the first command of the stream phase
OUT = Path("data/experiments/link_test")

X_FRAME = re.compile(rb"X-Frame: (\d+)\r\n")


class StreamLoad:
    # Keeps the MJPEG stream open in a background thread, as during a run, and
    # counts the frames by their X-Frame header. Frames are not decoded.
    def __init__(self, url):
        self.resp = requests.get(url, stream=True, timeout=(3, 5))
        self.resp.raise_for_status()
        self.received = self.missing = 0
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        last, buf = None, b""
        try:
            for chunk in self.resp.iter_content(chunk_size=8192):
                if not self.running:
                    break
                buf += chunk
                end = 0
                for m in X_FRAME.finditer(buf):
                    index = int(m.group(1))
                    if last is not None and index > last + 1:
                        self.missing += index - last - 1
                    last = index
                    self.received += 1
                    end = m.end()
                # keep only the tail, where a header may be split between chunks
                buf = buf[max(end, len(buf) - 64):]
        except requests.RequestException:
            pass

    def release(self):
        self.running = False
        self.resp.close()


def send_stop():
    t0 = time.perf_counter()
    ok, esp_t_us = False, None
    try:
        r = requests.get(CMD_URL, params={"dir": "stop", "speed": SPEED}, timeout=1.0)
        ok = r.ok
        esp_t_us = r.json().get("t_us")
    except (requests.RequestException, ValueError):
        pass
    return ok, (time.perf_counter() - t0) * 1000.0, esp_t_us


def code_version():
    def git(*args):
        try:
            return subprocess.run(["git", *args], capture_output=True, text=True,
                                  timeout=5).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            return ""
    return {"commit": git("rev-parse", "HEAD"),
            "uncommitted_changes": git("status", "--porcelain", "--untracked-files=no") != ""}


parser = argparse.ArgumentParser()
parser.add_argument("n", type=int, help="commands per phase")
args = parser.parse_args()

try:
    firmware_build = requests.get(CMD_URL, timeout=1.0).json().get("fw")
except (requests.RequestException, ValueError):
    raise SystemExit(f"no answer from {CMD_URL}: is the host connected to ROBOT-AP?")

OUT.mkdir(parents=True, exist_ok=True)
stamp = f"{datetime.now():%Y%m%d_%H%M%S}"
rows = []
for phase in ("no_stream", "stream"):
    load = StreamLoad(STREAM) if phase == "stream" else None
    if load:
        time.sleep(WARMUP_S)
    print(f"{phase}: {args.n} commands")
    for i in range(args.n):
        ok, rtt_ms, esp_t_us = send_stop()
        rows.append({"phase": phase, "i": i, "ok": ok, "rtt_ms": round(rtt_ms, 2),
                     "esp_t_us": "" if esp_t_us is None else esp_t_us,
                     "frames_received": load.received if load else "",
                     "frames_missing": load.missing if load else ""})
        time.sleep(INTERVAL_S)
    if load:
        load.release()
    rtts = np.array([r["rtt_ms"] for r in rows if r["phase"] == phase and r["ok"]], float)
    if len(rtts):
        print(f"  ok {len(rtts)}/{args.n} | median {np.median(rtts):.1f} ms | "
              f"p95 {np.percentile(rtts, 95):.1f} ms | max {rtts.max():.1f} ms")

path = OUT / f"link_test_{stamp}.csv"
with open(path, "w", newline="") as fp:
    w = csv.DictWriter(fp, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
version = code_version()
with open(OUT / f"link_test_{stamp}.json", "w") as fp:
    json.dump({"datetime": datetime.now().isoformat(timespec="seconds"),
               "n_per_phase": args.n, "interval_s": INTERVAL_S, "warmup_s": WARMUP_S,
               "timeout_s": 1.0, "firmware_build": firmware_build,
               "code_commit": version["commit"],
               "code_uncommitted_changes": version["uncommitted_changes"]}, fp, indent=2)
print(f"saved {path}")
