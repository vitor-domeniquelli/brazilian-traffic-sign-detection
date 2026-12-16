"""
Operation experiment: ESP32-CAM -> Wi-Fi -> host (YOLO) -> command -> robot.

The robot drives forward past a sign while the host detects it on every frame.
The only decision is when to stop (no maneuver): the stop depends on the
detections, the forward motion itself is a fixed command.

Stop rule, applied to the most confident detection with conf >= CONF_MIN:
  sign_lost     the sign was seen in at least N_SEEN processed frames and then
                missed in N_LOST consecutive processed frames (it left the view)
  stream_stall  no new frame for STALL_MS (stream interrupted): the robot does not drive blind
  timeout       none of the above within RUN_TIMEOUT_S
Every run records which rule stopped it. Lost frames do not count as misses:
only frames that arrived and were processed do.

Each run is saved to data/experiments/runs/<class>/runNN/ (pilot runs to
data/experiments/pilot/<class>/runNN/). The 60 runs of the first version of the
paper are in data/experiments/<class>/runNN/ and are not touched.
  frames/<stream index>.jpg  every processed frame as given to the model (flipped, JPEG q95)
  frames_raw/<n>.jpg         every frame received during the run, as the ESP32 sent it
                             (original JPEG bytes, not flipped), n = order of arrival
  received.csv               per received frame: n, stream index, arrival and ESP32 times
  frames.csv                 per processed frame: stream index, timing, top detection, state
  detections.csv             every box with conf >= CONF_LOG, so other thresholds can be applied offline
  commands.csv               every command sent: round trip and ESP32 clock in the answer
  video.mp4                  annotated frames, for viewing only
  meta.json                  settings, code version, model hash, clock offset and run summary

Timing (needs the firmware that sends X-Frame / X-Timestamp / X-Sent and t_us):
  frame_age_ms      capture on the ESP32 -> frame fully received by the host (clock offset applied)
  esp_queue_ms      capture -> start of sending on the ESP32 (same clock, no offset)
  host_wait_ms      frame received -> start of its processing (frames are not queued: only the newest is processed)
  loop_period_ms    start of the previous processed frame -> start of this one
  decode/preprocess/inference/postprocess/decision/command/display: each step separately
                    (saving frames and video runs in a background thread; t_save_ms is only the hand-off)
  capture_to_stop_ms (meta.json)  capture of the frame that triggered sign_lost -> ESP32
                    handling the stop command, both on the ESP32 clock (no offset needed);
                    motor ramp-down and mechanics are not included
The offset between the clocks is estimated before each run from round trips to /cmd
(sample with the smallest round trip) and logged for every command.

Usage (from the repository root):
  python host/live_test.py              runs
  python host/live_test.py --pilot      pilot runs (settings not final, saved apart)
The command round-trip test is a separate script: host/link_test.py.

MANUAL state keys:
  i/k/j/l = move | SPACE = stop | a/s/d/f/g/h = target class
  ENTER = start run | q = quit
STOPPED state keys:
  y/n = run valid or not, e.g. the robot left the track (saves the run either way)
"""

import argparse
import csv
import hashlib
import json
import queue
import subprocess
import threading
import time
from dataclasses import dataclass
from collections import Counter
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import requests
from ultralytics import YOLO

# ------------------------------ Settings ------------------------------
# Frozen after the pilot: the same values for every run of the experiment.

ROBOT_IP = "192.168.4.1"
STREAM   = f"http://{ROBOT_IP}:81/stream"
CMD_URL  = f"http://{ROBOT_IP}/cmd"

MODEL    = "models/yolov11n.pt"
CONF_MIN = 0.71           # decision threshold: lowest with mean precision >= 0.995 on the validation session (S4)
CONF_LOG = 0.10           # boxes logged in detections.csv

N_SEEN    = 3          # processed frames with the sign before a stop is possible (set in the pilot)
N_LOST    = 3          # consecutive processed frames without the sign that stop the robot (set in the pilot)
STALL_MS  = 1000       # stop if no new frame arrives for this long

SPEED          = 200
RUN_TIMEOUT_S  = 10       # a run without a decision ends here
RESEND_MS      = 300      # the firmware stops the motors after 900 ms without a command
FLIP           = True     # the firmware mirrors the image; flipping restores the sign orientation
VIDEO_FPS      = 7
JPEG_QUALITY   = 95       # saved frames
CLOCK_SYNC_N   = 20       # round trips used to estimate the clock offset before each run

ROOT = Path("data/experiments")

# ------------------------- Keys and mappings --------------------------

# Same keys and labels as capture_image.py
CLASSES = {
    ord("a"): "R-26_frente",
    ord("s"): "R-25b_direita",
    ord("d"): "R-25a_esquerda",
    ord("f"): "R-3_sentido-proibido",
    ord("g"): "R-4a_proibido-esquerda",
    ord("h"): "R-4b_proibido-direita",
}

# Manual driving, used to position the robot before each run
MANUAL = {
    ord("i"): "forward",
    ord("k"): "backward",
    ord("j"): "left",
    ord("l"): "right",
    ord(" "): "stop",
}

FRAME_COLUMNS = [
    "frame_id", "stream_index", "missing_before", "skipped_before", "t_rel_s",
    "frame_age_ms", "esp_queue_ms", "host_wait_ms", "loop_period_ms",
    "t_decode_ms", "t_preprocess_ms", "t_inference_ms", "t_postprocess_ms", "t_predict_ms",
    "t_decision_ms", "t_command_ms", "t_display_ms", "t_save_ms",
    "detected_class", "confidence", "bbox_w", "bbox_h", "n_boxes_logged",
    "state", "command_sent",
]
DETECTION_COLUMNS = ["frame_id", "stream_index", "class", "confidence", "x1", "y1", "x2", "y2"]
COMMAND_COLUMNS = ["t_rel_s", "dir", "ok", "rtt_ms", "esp_t_s", "offset_s"]
RAW_COLUMNS = ["n", "stream_index", "reconnects", "t_arrival_rel_s",
               "esp_capture_s", "esp_sent_s", "jpeg_bytes"]


def same_class(a, b):
    # Model and key labels share the code before "_" (e.g. R-4a)
    return a.split("_")[0] == b.split("_")[0]


# ---------------------------- Video stream ----------------------------

@dataclass
class Frame:
    index: int           # X-Frame
    esp_capture_s: float # X-Timestamp, ESP32 clock
    esp_sent_s: float    # X-Sent, ESP32 clock
    t_arrival: float     # host clock (perf_counter) when the last byte was read
    jpeg: bytes
    received: int        # frames received so far (all connections): identifies a new frame
    missing: int         # stream indices never received so far
    reconnects: int      # stream connections lost and reopened so far


class StreamReader:
    # Reads the MJPEG stream in a background thread, parsing the part headers
    # (frame index and ESP32 timestamps), and keeps only the latest frame, so
    # the main loop always processes the most recent image instead of a queue
    # of old ones. Frames lost on the way show up as gaps in the index. If the
    # connection breaks, it is reopened (the index restarts at 0); frames lost
    # during the outage are not counted as missing, but the run stops on
    # STALL_MS anyway.
    def __init__(self, url):
        self.url = url
        self.resp = self._connect()       # fails here if the robot cannot be reached
        self.latest = None
        self.sink = None                  # called with every frame received, if set
        self.last_error = None
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _connect(self):
        resp = requests.get(self.url, stream=True, timeout=(3, 5))
        resp.raise_for_status()
        return resp

    def _loop(self):
        received = missing = reconnects = 0
        while self.running:
            buf = b""
            last = None
            try:
                if self.resp is None:
                    self.resp = self._connect()
                    reconnects += 1
                chunks = self.resp.iter_content(chunk_size=8192)
                while self.running:
                    while (h := buf.find(b"\r\n\r\n")) < 0:
                        buf += next(chunks)
                    head, buf = buf[:h].decode("latin-1"), buf[h + 4:]
                    headers = {}
                    for line in head.split("\r\n"):
                        key, sep, value = line.partition(":")
                        if sep:
                            headers[key.strip().lower()] = value.strip()
                    if "content-length" not in headers:
                        continue
                    n = int(headers["content-length"])
                    while len(buf) < n:
                        buf += next(chunks)
                    data, buf = buf[:n], buf[n:]
                    t_arrival = time.perf_counter()
                    index = int(headers.get("x-frame", received))
                    if last is not None and index > last + 1:
                        missing += index - last - 1
                    last = index
                    received += 1
                    self.latest = Frame(index, float(headers.get("x-timestamp", "nan")),
                                        float(headers.get("x-sent", "nan")), t_arrival,
                                        data, received, missing, reconnects)
                    sink = self.sink
                    if sink is not None:
                        sink(self.latest)
            except Exception as e:      # connection closed, broken or timed out: reopen it
                if not self.running:
                    break
                self.last_error = e
                try:
                    self.resp.close()
                except Exception:
                    pass
                self.resp = None
                time.sleep(0.5)

    def release(self):
        self.running = False
        try:
            self.resp.close()
        except Exception:
            pass


# ------------------------------ Commands ------------------------------

def send_command(direction, log=None, t_ref=0.0):
    # Sends one command and returns its round trip in ms (None if it failed).
    # The answer carries the ESP32 clock (t_us), taken after the motors were set.
    t0 = time.perf_counter()
    ok, esp_t_s = False, None
    try:
        r = requests.get(CMD_URL, params={"dir": direction, "speed": SPEED}, timeout=1.0)
        ok = r.ok
        esp_t_s = r.json().get("t_us", None)
        esp_t_s = esp_t_s / 1e6 if esp_t_s is not None else None
    except (requests.RequestException, ValueError):
        pass
    t1 = time.perf_counter()
    rtt_ms = (t1 - t0) * 1000.0
    if log is not None:
        log.append({"t_rel_s": round(t0 - t_ref, 4), "dir": direction, "ok": ok,
                    "rtt_ms": round(rtt_ms, 2),
                    "esp_t_s": "" if esp_t_s is None else f"{esp_t_s:.6f}",
                    "offset_s": "" if esp_t_s is None else f"{esp_t_s - (t0 + t1) / 2:.6f}"})
    return (rtt_ms if ok else None), esp_t_s, t0, t1


def sync_clock(n=CLOCK_SYNC_N):
    # Offset = ESP32 clock - host clock, from the round trip with the smallest
    # delay (its midpoint is the best estimate of when the ESP32 answered).
    # The robot is stopped, so "stop" commands are harmless.
    best = None
    for _ in range(n):
        rtt_ms, esp_t_s, t0, t1 = send_command("stop")
        if rtt_ms is not None and esp_t_s is not None and (best is None or rtt_ms < best[0]):
            best = (rtt_ms, esp_t_s - (t0 + t1) / 2)
        time.sleep(0.02)
    return best  # (min round trip in ms, offset in s) or None


# ---------------------------- Code version ----------------------------

def code_version():
    def git(*args):
        try:
            return subprocess.run(["git", *args], capture_output=True, text=True,
                                  timeout=5).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            return ""
    return {"commit": git("rev-parse", "HEAD"),
            "uncommitted_changes": git("status", "--porcelain", "--untracked-files=no") != ""}


def file_sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fp:
        for block in iter(lambda: fp.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


# -------------------------------- Main --------------------------------

parser = argparse.ArgumentParser()
parser.add_argument("--pilot", action="store_true", help="pilot runs, saved apart")
args = parser.parse_args()

EXPERIMENT = "pilot" if args.pilot else "runs"
RUN_ROOT = ROOT / EXPERIMENT
VERSION = code_version()
MODEL_SHA256 = file_sha256(MODEL)
model = YOLO(MODEL)
cap = StreamReader(STREAM)

# Writes saved frames and video in the background, outside the timed steps
jobs = queue.Queue()


def writer():
    while True:
        job = jobs.get()
        try:
            job()
        finally:
            jobs.task_done()


threading.Thread(target=writer, daemon=True).start()

target_class = "R-25a_esquerda"
state = "MANUAL"

folder = run_name = video = None
frame_rows, det_rows, cmd_rows, raw_rows = [], [], [], []
frame_id = 0
t_start = 0.0
t_prev_start = None
last_index = None
last_received = 0
prev_missing = 0
prev_reconnects = 0
active_command = None
sent_command = None
last_send = 0.0
stop = None              # dict filled when the run stops
n_seen = n_lost = 0
seen_classes = []
t_last_new = 0.0
t_run_end = None
clock = None
view = None

print("MANUAL: i/k/j/l = move | SPACE = stop")
print("class: a=R-26  s=R-25b  d=R-25a  f=R-3  g=R-4a  h=R-4b")
print("ENTER = start run | y/n = run valid, at the end | q = quit")
if args.pilot:
    print("PILOT runs: saved to", RUN_ROOT)


def stop_run(mode, now, frm=None):
    global state, stop
    stop = {"mode": mode, "t_rel_s": round(now - t_start, 3),
            "stream_index": frm.index if frm else None,
            "esp_capture_s": frm.esp_capture_s if frm else None}
    state = "STOPPED"


# ----------------------------- Main loop ------------------------------

while True:
    frm = cap.latest
    new = frm is not None and frm.received != last_received
    now = time.perf_counter()
    running = state in ("SEARCHING", "APPROACHING")
    row = None

    if new:
        t_frame_start = now
        loop_period_ms = (now - t_prev_start) * 1000.0 if t_prev_start else None
        t_prev_start = now
        skipped = frm.received - last_received - 1 if last_index is not None else 0
        if frm.reconnects != prev_reconnects:
            print(f"stream reopened ({frm.reconnects}): {cap.last_error}")
            prev_reconnects = frm.reconnects
        missing_before = frm.missing - prev_missing if last_index is not None else 0
        prev_missing = frm.missing
        last_index, last_received = frm.index, frm.received
        t_last_new = now

        # (1) Decode
        t0 = time.perf_counter()
        frame = cv2.imdecode(np.frombuffer(frm.jpeg, np.uint8), cv2.IMREAD_COLOR)
        if FLIP:
            frame = cv2.flip(frame, 1)
        t_decode_ms = (time.perf_counter() - t0) * 1000.0

        # (2) Inference: all boxes down to CONF_LOG are kept for the log
        t0 = time.perf_counter()
        r = model.predict(frame, conf=CONF_LOG, verbose=False)[0]
        t_predict_ms = (time.perf_counter() - t0) * 1000.0

        boxes = []
        for b in range(len(r.boxes)):
            x1, y1, x2, y2 = map(int, r.boxes.xyxy[b].tolist())
            boxes.append((r.names[int(r.boxes.cls[b])], float(r.boxes.conf[b]), x1, y1, x2, y2))
        # Most confident detection above the decision threshold
        above = [b for b in boxes if b[1] >= CONF_MIN]
        top = max(above, key=lambda b: b[1]) if above else None
        has_det = top is not None
        det_name, det_conf, x1, y1, x2, y2 = top if has_det else ("", 0.0, 0, 0, 0, 0)

    # (3) Decision
    t0 = time.perf_counter()
    if state in ("SEARCHING", "APPROACHING"):
        active_command = "forward"
        if new:
            if has_det:
                n_seen += 1
                n_lost = 0
                seen_classes.append(det_name)
            elif n_seen:
                n_lost += 1
            state = "APPROACHING" if n_seen else "SEARCHING"
            if n_seen >= N_SEEN and n_lost >= N_LOST:
                stop_run("sign_lost", now, frm)
    if state in ("SEARCHING", "APPROACHING") and (now - t_last_new) * 1000.0 >= STALL_MS:
        stop_run("stream_stall", now)
    if state in ("SEARCHING", "APPROACHING") and (now - t_start) > RUN_TIMEOUT_S:
        stop_run("timeout", now)
    t_decision_ms = (time.perf_counter() - t0) * 1000.0

    # (4) Command: sent at once when it changes, and resent periodically to keep
    # the firmware failsafe from stopping the motors
    t_command_ms = None
    command_sent = ""
    if state == "STOPPED" and t_run_end is None:
        # Stop at once instead of waiting up to 900 ms for the firmware failsafe
        t_run_end = now
        cap.sink = None                   # frames_raw ends with the stop
        received_at_end, missing_at_end, reconnects_at_end = frm.received, frm.missing, frm.reconnects
        t_command_ms, esp_t_s, _, _ = send_command("stop", cmd_rows, t_start)
        stop["esp_command_s"] = esp_t_s
        command_sent = active_command = sent_command = "stop"
    elif state in ("SEARCHING", "APPROACHING") and \
            (active_command != sent_command or (now - last_send) * 1000.0 >= RESEND_MS):
        t_command_ms, _, _, _ = send_command(active_command, cmd_rows, t_start)
        command_sent = sent_command = active_command
        last_send = now

    # ----------------------------- Display ----------------------------
    t_display_ms = t_save_ms = None
    if new:
        t0 = time.perf_counter()
        view = frame.copy()
        if has_det:
            cv2.rectangle(view, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(view, f"{det_name} {det_conf:.2f}", (x1, max(20, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(view, f"bbox_w {x2 - x1}  seen {n_seen}  lost {n_lost}",
                        (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.putText(view, f"[{state}]", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.putText(view, f"target: {target_class}", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.putText(view, f"cmd: {active_command or '-'}", (10, 85),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        if state == "STOPPED":
            cv2.putText(view, "run valid?  y / n", (10, 140),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.imshow("experiment", view)
        t_display_ms = (time.perf_counter() - t0) * 1000.0

    # ------------------------------ Logging ---------------------------
    if new and running:
        frame_id += 1
        t0 = time.perf_counter()
        jpg_path = folder / "frames" / f"{frm.index:06d}.jpg"
        jobs.put(lambda p=jpg_path, f=frame: cv2.imwrite(str(p), f, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]))
        jobs.put(lambda v=view: video.write(v))
        t_save_ms = (time.perf_counter() - t0) * 1000.0
        for name, conf, bx1, by1, bx2, by2 in boxes:
            det_rows.append({"frame_id": frame_id, "stream_index": frm.index, "class": name,
                             "confidence": round(conf, 4), "x1": bx1, "y1": by1, "x2": bx2, "y2": by2})
        off = clock[1] if clock else None
        sp = r.speed
        frame_rows.append({
            "frame_id": frame_id,
            "stream_index": frm.index,
            "missing_before": missing_before,
            "skipped_before": skipped,
            "t_rel_s": round(t_frame_start - t_start, 4),
            "frame_age_ms": round((frm.t_arrival - (frm.esp_capture_s - off)) * 1000.0, 2) if off is not None else "",
            "esp_queue_ms": round((frm.esp_sent_s - frm.esp_capture_s) * 1000.0, 2),
            "host_wait_ms": round((t_frame_start - frm.t_arrival) * 1000.0, 2),
            "loop_period_ms": round(loop_period_ms, 2) if loop_period_ms else "",
            "t_decode_ms": round(t_decode_ms, 2),
            "t_preprocess_ms": round(sp["preprocess"], 2),
            "t_inference_ms": round(sp["inference"], 2),
            "t_postprocess_ms": round(sp["postprocess"], 2),
            "t_predict_ms": round(t_predict_ms, 2),
            "t_decision_ms": round(t_decision_ms, 3),
            "t_command_ms": round(t_command_ms, 2) if t_command_ms is not None else "",
            "t_display_ms": round(t_display_ms, 2),
            "t_save_ms": round(t_save_ms, 3),
            "detected_class": det_name,
            "confidence": round(det_conf, 4) if has_det else "",
            "bbox_w": x2 - x1 if has_det else "",
            "bbox_h": y2 - y1 if has_det else "",
            "n_boxes_logged": len(boxes),
            "state": state,
            "command_sent": command_sent,
        })

    k = cv2.waitKey(1) & 0xFF

    # ------------------------------- Keys -----------------------------
    if k == ord("q"):
        break

    if state == "STOPPED" and k in (ord("y"), ord("n")):
        # The robot already stopped on the first iteration of this state
        jobs.put(lambda v=video: v.release())   # the mp4 header is only written on release
        jobs.join()
        video = None

        for name, rows, cols in (("frames.csv", frame_rows, FRAME_COLUMNS),
                                 ("detections.csv", det_rows, DETECTION_COLUMNS),
                                 ("commands.csv", cmd_rows, COMMAND_COLUMNS),
                                 ("received.csv", raw_rows, RAW_COLUMNS)):
            with open(folder / name, "w", newline="") as fp:
                w = csv.DictWriter(fp, fieldnames=cols)
                w.writeheader()
                w.writerows(rows)

        cap_to_stop = None
        if stop["mode"] == "sign_lost" and stop.get("esp_command_s") and stop.get("esp_capture_s"):
            cap_to_stop = round((stop["esp_command_s"] - stop["esp_capture_s"]) * 1000.0, 1)
        majority, share = (None, None)
        if seen_classes:
            majority, count = Counter(seen_classes).most_common(1)[0]
            share = round(count / len(seen_classes), 3)
        with open(folder / "meta.json", "w") as fp:
            json.dump({
                "run": run_name,
                "experiment": EXPERIMENT,
                "pilot": args.pilot,
                "expected_class": target_class,
                "stop_mode": stop["mode"],
                "stop_t_rel_s": stop["t_rel_s"],
                "stop_stream_index": stop["stream_index"],
                "capture_to_stop_ms": cap_to_stop,
                "frames_with_sign": n_seen,
                "majority_class": majority,
                "majority_share": share,
                "majority_correct": same_class(majority, target_class) if majority else False,
                "run_valid": k == ord("y"),
                "datetime": run_datetime,
                "run_duration_s": round(t_run_end - t_start, 2),
                "n_frames_processed": frame_id,
                "stream_frames_received": received_at_end - received_at_start,
                "stream_frames_missing": missing_at_end - missing_at_start,
                "stream_reconnects": reconnects_at_end - reconnects_at_start,
                "clock_min_rtt_ms": round(clock[0], 2) if clock else None,
                "clock_offset_s": clock[1] if clock else None,
                "code_commit": VERSION["commit"],
                "code_uncommitted_changes": VERSION["uncommitted_changes"],
                "firmware_build": firmware_build,
                "model": MODEL,
                "model_sha256": MODEL_SHA256,
                "conf_min": CONF_MIN,
                "conf_log": CONF_LOG,
                "n_seen": N_SEEN,
                "n_lost": N_LOST,
                "stall_ms": STALL_MS,
                "speed": SPEED,
                "run_timeout_s": RUN_TIMEOUT_S,
                "resend_ms": RESEND_MS,
                "flip": FLIP,
            }, fp, indent=2, ensure_ascii=False)

        print(f"  saved: {folder} | stop={stop['mode']} | majority={majority} ({share}) "
              f"| expected={target_class}")
        frame_rows, det_rows, cmd_rows = [], [], []
        frame_id = 0
        active_command = sent_command = stop = None
        n_seen = n_lost = 0
        seen_classes = []
        t_run_end = None
        state = "MANUAL"
        continue

    if state == "MANUAL":
        if k in CLASSES:
            target_class = CLASSES[k]
            print(f"target class -> {target_class}")

        elif k in MANUAL:
            send_command(MANUAL[k])

        elif k in (10, 13) and frm is not None:   # ENTER is 10 or 13 depending on the OS
            clock = sync_clock()
            if clock is None:
                print("no answer from /cmd: run not started")
                continue
            try:
                firmware_build = requests.get(CMD_URL, timeout=1.0).json().get("fw")
            except (requests.RequestException, ValueError):
                firmware_build = None
            base = RUN_ROOT / target_class
            base.mkdir(parents=True, exist_ok=True)
            n = 1
            while (base / f"run{n:02d}").exists():
                n += 1
            run_name = f"run{n:02d}"
            folder = base / run_name
            (folder / "frames").mkdir(parents=True)
            (folder / "frames_raw").mkdir()
            height, width = view.shape[:2] if view is not None else (480, 640)
            video = cv2.VideoWriter(str(folder / "video.mp4"),
                                    cv2.VideoWriter_fourcc(*"mp4v"),
                                    VIDEO_FPS, (width, height))
            frame_rows, det_rows, cmd_rows, raw_rows = [], [], [], []
            frame_id = 0
            run_datetime = datetime.now().isoformat(timespec="seconds")
            t_start = time.perf_counter()
            last_send = 0.0
            sent_command = stop = None
            n_seen = n_lost = 0
            seen_classes = []
            t_last_new = t_start
            t_run_end = None

            # The run starts with the newest frame now; the stream counters are
            # taken here, after the clock sync, so frames received during the
            # sync are not counted as part of the run
            first_frame = cap.latest
            received_at_start = first_frame.received - 1
            missing_at_start, reconnects_at_start = first_frame.missing, first_frame.reconnects
            raw_lock, raw_saved = threading.Lock(), set()

            def save_raw(f, out=folder / "frames_raw", rows=raw_rows, t0=t_start,
                         first=received_at_start):
                # Runs in the stream thread: keeps the original bytes, writing is queued
                n = f.received - first - 1
                with raw_lock:
                    if n in raw_saved:
                        return
                    raw_saved.add(n)
                rows.append({"n": n, "stream_index": f.index, "reconnects": f.reconnects,
                             "t_arrival_rel_s": round(f.t_arrival - t0, 4),
                             "esp_capture_s": f.esp_capture_s, "esp_sent_s": f.esp_sent_s,
                             "jpeg_bytes": len(f.jpeg)})
                jobs.put(lambda path=out / f"{n:06d}.jpg", data=f.jpeg: path.write_bytes(data))

            cap.sink = save_raw
            save_raw(first_frame)
            if cap.latest is not first_frame:     # arrived while the sink was being set
                save_raw(cap.latest)
            state = "SEARCHING"
            print(f"START {target_class} / {run_name} | clock offset from "
                  f"{clock[0]:.1f} ms round trip")

# ------------------------------ Shutdown ------------------------------

cap.sink = None
send_command("stop")
if video is not None:
    jobs.put(lambda v=video: v.release())
jobs.join()
cap.release()
cv2.destroyAllWindows()
