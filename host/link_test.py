"""
Round-trip test of the command link (robot stopped, no runs).

Sends N "stop" commands to /cmd first without the video stream and then with
the stream open, to separate the delay of the wireless link from the load that
serving the video puts on the ESP32. In the stream phase, the frames received
and the frames lost (gaps in X-Frame) up to each command are recorded as well.

Clock check: each command records the host clock when it was sent and when the
answer arrived (perf_counter, seconds since the start of the test) and the
ESP32 clock in the answer (t_us). The offset ESP32 - host of one command is
esp_t_s - (t_send_s + t_recv_s) / 2, the same estimate live_test.py uses before
each run; it assumes the answer took half the round trip, so its error is at
most half the round trip. At the end the script reports
  offset            from the command with the smallest round trip (as live_test.py)
  drift             slope of a line fitted to the offset over time, using only
                    the commands with the smallest round trips (RTT_QUANTILE),
                    in microseconds per second (= ppm), with its standard error;
                    the offset of each command is only as precise as the link is
                    symmetric, so a short test resolves only large drifts
  start/end offset  smallest-round-trip offset in the first and last WINDOW commands
  run error         drift times RUN_TIMEOUT_S: how far the offset estimated at
                    the start of a run can move by its end
An asymmetric link (answer slower than the request, or the reverse) shifts every
offset by the same amount and cannot be seen by this test.

Saved to data/experiments/link_test/link_test_<date>_<time>.csv and .json
(settings, code version, firmware build and the clock summary), relative to the
repository root wherever the script is called from.

Usage (host connected to ROBOT-AP):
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
RTT_QUANTILE = 0.25    # commands used to fit the drift: round trip at or below this quantile
WINDOW = 20            # commands used for the start and end offsets (live_test.py syncs on 20)
RUN_TIMEOUT_S = 10     # longest run in live_test.py

REPO = Path(__file__).resolve().parent.parent
OUT = REPO / "data" / "experiments" / "link_test"

X_FRAME = re.compile(rb"X-Frame: (\d+)\r\n")


class StreamLoad:
    # Keeps the MJPEG stream open in a background thread, as during a run, and
    # counts the frames by their X-Frame header. Frames are not decoded.
    def __init__(self, url):
        self.resp = requests.get(url, stream=True, timeout=(3, 5))
        self.resp.raise_for_status()
        self.received = self.missing = 0
        self.error = None
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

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
        except Exception as e:
            # closing the stream in release() breaks the read: not an error
            if self.running:
                self.error = repr(e)
                print(f"  stream interrupted: {self.error}")

    def release(self):
        self.running = False
        self.resp.close()
        self.thread.join(timeout=2.0)


def send_stop(t_ref):
    t0 = time.perf_counter()
    ok, esp_t_us = False, None
    try:
        r = requests.get(CMD_URL, params={"dir": "stop", "speed": SPEED}, timeout=1.0)
        ok = r.ok
        esp_t_us = r.json().get("t_us")
    except (requests.RequestException, ValueError):
        pass
    t1 = time.perf_counter()
    return ok, t0 - t_ref, t1 - t_ref, esp_t_us


def clock_summary(rows):
    # rows: commands that were answered and carry the ESP32 clock
    t_mid = np.array([(r["t_send_s"] + r["t_recv_s"]) / 2 for r in rows])
    rtt = np.array([r["rtt_ms"] for r in rows])
    offset = np.array([r["offset_s"] for r in rows])
    best = int(np.argmin(rtt))
    low = rtt <= np.quantile(rtt, RTT_QUANTILE)
    (slope, intercept), cov = np.polyfit(t_mid[low], offset[low], 1, cov=True)
    resid_us = (offset[low] - (slope * t_mid[low] + intercept)) * 1e6
    first = min(WINDOW, len(rows))
    i0 = int(np.argmin(rtt[:first]))
    i1 = len(rows) - first + int(np.argmin(rtt[-first:]))
    return {
        "n_commands": len(rows),
        "offset_min_rtt_s": round(float(offset[best]), 6),
        "min_rtt_ms": round(float(rtt[best]), 2),
        "drift_us_per_s": round(float(slope) * 1e6, 2),
        "drift_se_us_per_s": round(float(np.sqrt(cov[0, 0])) * 1e6, 2),
        "drift_fit_n": int(low.sum()),
        "drift_fit_residual_sd_us": round(float(resid_us.std(ddof=1)), 1),
        "duration_s": round(float(t_mid[-1] - t_mid[0]), 1),
        "start_offset_s": round(float(offset[i0]), 6),
        "start_offset_rtt_ms": round(float(rtt[i0]), 2),
        "end_offset_s": round(float(offset[i1]), 6),
        "end_offset_rtt_ms": round(float(rtt[i1]), 2),
        "end_minus_start_ms": round(float(offset[i1] - offset[i0]) * 1000, 3),
        "run_error_ms": round(abs(float(slope)) * RUN_TIMEOUT_S * 1000, 3),
    }


def code_version():
    def git(*args):
        try:
            return subprocess.run(["git", *args], capture_output=True, text=True,
                                  timeout=5, cwd=REPO).stdout.strip()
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
t_ref = time.perf_counter()
rows, stream_errors = [], {}
for phase in ("no_stream", "stream"):
    load = StreamLoad(STREAM) if phase == "stream" else None
    if load:
        time.sleep(WARMUP_S)
    print(f"{phase}: {args.n} commands")
    for i in range(args.n):
        ok, t_send, t_recv, esp_t_us = send_stop(t_ref)
        esp_t_s = esp_t_us / 1e6 if esp_t_us is not None else None
        rows.append({"phase": phase, "i": i, "ok": ok,
                     "rtt_ms": round((t_recv - t_send) * 1000.0, 2),
                     "t_send_s": round(t_send, 6), "t_recv_s": round(t_recv, 6),
                     "esp_t_us": "" if esp_t_us is None else esp_t_us,
                     "offset_s": "" if esp_t_s is None else round(esp_t_s - (t_send + t_recv) / 2, 6),
                     "frames_received": load.received if load else "",
                     "frames_missing": load.missing if load else ""})
        time.sleep(INTERVAL_S)
    if load:
        load.release()
        stream_errors[phase] = load.error
    rtts = np.array([r["rtt_ms"] for r in rows if r["phase"] == phase and r["ok"]], float)
    if len(rtts):
        print(f"  ok {len(rtts)}/{args.n} | median {np.median(rtts):.1f} ms | "
              f"p95 {np.percentile(rtts, 95):.1f} ms | max {rtts.max():.1f} ms")

timed = [r for r in rows if r["ok"] and r["offset_s"] != ""]
clock = {}
if len(timed) >= 2 * WINDOW:
    clock["all"] = clock_summary(timed)
    for phase in ("no_stream", "stream"):
        part = [r for r in timed if r["phase"] == phase]
        if len(part) >= 2 * WINDOW:
            clock[phase] = clock_summary(part)
    c = clock["all"]
    print(f"clock: offset {c['offset_min_rtt_s']:.6f} s (round trip {c['min_rtt_ms']:.1f} ms) | "
          f"drift {c['drift_us_per_s']:+.1f} +/- {c['drift_se_us_per_s']:.1f} us/s (SE) over {c['duration_s']:.0f} s "
          f"(fit on {c['drift_fit_n']} commands, residual sd {c['drift_fit_residual_sd_us']:.0f} us)")
    print(f"       end - start offset {c['end_minus_start_ms']:+.3f} ms | "
          f"drift over a {RUN_TIMEOUT_S} s run: {c['run_error_ms']:.3f} ms")
else:
    print("clock: not enough answers with the ESP32 clock (firmware without t_us?)")

path = OUT / f"link_test_{stamp}.csv"
with open(path, "w", newline="") as fp:
    w = csv.DictWriter(fp, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
version = code_version()
with open(OUT / f"link_test_{stamp}.json", "w") as fp:
    json.dump({"datetime": datetime.now().isoformat(timespec="seconds"),
               "n_per_phase": args.n, "interval_s": INTERVAL_S, "warmup_s": WARMUP_S,
               "timeout_s": 1.0, "rtt_quantile": RTT_QUANTILE, "window": WINDOW,
               "firmware_build": firmware_build,
               "code_commit": version["commit"],
               "code_uncommitted_changes": version["uncommitted_changes"],
               "stream_errors": stream_errors, "clock": clock}, fp, indent=2)
print(f"saved {path}")
