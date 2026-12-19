# Brazilian Traffic Sign Detection on a Low-Cost Mobile Robot

Code and data for the paper *Can You See the Signs? Cross-Environment Indoor Detection of Brazilian Traffic Signs with YOLO on a Low-Cost Mobile Robot*.

A four-wheel robot with an ESP32-CAM streams video over Wi-Fi to an external host. The host runs a YOLO detector on each frame and sends motion commands back to the robot. The repository contains the robot firmware, the host scripts, the training and analysis notebooks with their results, the trained models and the data recorded in the 60 runs of the robot.

This is the version of the revised paper (second submission). The version of the first submission is tagged `v1-submission`; its material (single-split trainings, first runs of the robot, annotated videos) was removed from the current tree and remains in the history.

## Repository structure

| Folder | Contents |
|---|---|
| `firmware/` | ESP32-CAM firmware (video stream, Wi-Fi access point and motor control) |
| `host/` | Scripts that run on the inference host: image capture, robot runs and the command round-trip test |
| `training/` | Training and evaluation notebooks, and the results of every training in `training/results/` |
| `analysis/` | Notebooks that reproduce the results on the held-out sessions, the inference cost and the robot runs; tables and figures in `analysis/results/` |
| `models/` | Trained weights |
| `data/` | Reference sign images, reference video, robot runs and round-trip tests |

## Signs

| Code | Sign | Class label |
|---|---|---|
| R-25a | Turn left | `R-25a_esquerda` |
| R-25b | Turn right | `R-25b_direita` |
| R-26 | Go straight | `R-26_frente` |
| R-3 | No entry | `R-3_sentido-proibido` |
| R-4a | No left turn | `R-4a_proibido-esquerda` |
| R-4b | No right turn | `R-4b_proibido-direita` |

Class labels keep the Portuguese names used in the dataset and in the recorded data.

## Datasets

All datasets are hosted on Roboflow Universe and are downloaded by the notebooks through the Roboflow API. The notebooks download the data with the Roboflow API key written in their setup cell.

| Dataset | Roboflow project (version) | Used for |
|---|---|---|
| Robot-captured dataset: 1,232 images taken by the robot's ESP32-CAM in five sessions (S1 to S5), each in a different environment, CC BY 4.0 | [`robocar-dataset-c`](https://universe.roboflow.com/vitor-chagas/robocar-dataset-c) (version 4) | Training and evaluation on the held-out sessions |
| External test images: five sources (`ref01` to `ref05`) that differ from S1–S5 in camera and/or printed signs, described in `training/sources.csv` | `brazilian-traffic-sign` (version 3) | Evaluation outside the training conditions |
| Frames received in the 60 robot runs, labeled by hand | `btsd-robot-runs` (version 1) | Recall in operation |

The images of the robot-captured dataset are split by session, not at random: in each training one session is the test set, another the validation set and the remaining three the training set. `training/results/kfold_v4/sessions.csv` maps every image to its session.

## Models

| File | Description |
|---|---|
| `models/yolov11n.pt` | YOLO11n used in the robot runs: run `yolo11n_testS5_valS4_seed2` of `training/train_yolo.ipynb` (training S1–S3, validation S4, test S5), the seed with the highest mAP@0.5:0.95 on S4 among the 10 seeds of this assignment; confidence threshold 0.71 |
| `models/yolov8n.pt` | YOLOv8n with the same configuration, run `yolov8n_testS5_valS4_seed1`, used only in the inference cost comparison (Table V), where the weights do not affect the time per frame; confidence threshold 0.68 (precision rule of Section IV-D, rounded up) |
| `models/mlp.keras` | MLP classifier of the classical pipeline (Hough + MLP) |
| `models/cnn.keras` | CNN classifier of the classical pipeline (Hough + CNN) |

Confidence threshold of each detector: the lowest at which the mean precision over the six classes on the validation session (S4) is at least 0.995, at that threshold and every higher one, rounded up to two decimals (section 5 of `training/external_sets.ipynb`).

## Reproducing the results

Run the notebooks in VS Code or Jupyter. `training/train_yolo.ipynb` and `training/external_sets.ipynb` run from `training/` (their working folders are `training/results/` and `training/work/`); the other notebooks move to the repository root. Cells whose output goes into the paper are marked **→ Article**. Every notebook is saved with the outputs of the run that produced the paper.

| Result in the paper | Source | Where it runs |
|---|---|---|
| 400 trainings: 2 detectors × 5 test sessions × 4 validation sessions × 10 seeds, with the hyperparameters of Table III | `training/train_yolo.ipynb` → `training/results/kfold_v4/` | GPU (NVIDIA RTX 5060, or Google Colab) |
| Distribution of the metrics over the trainings (Fig. 7), paired comparison of the detectors, per-class performance (Table IV), confusion matrices and learning curves of the assignment of the robot (Fig. 8) (Section IV-A) | `analysis/held_out_sessions.ipynb`, figures in `analysis/results/figures/` | Any machine, CPU; reads only `training/results/kfold_v4/` |
| Evaluation of the 400 trainings on the external test images, distribution of recall and mAP@0.5:0.95 per source (Fig. 9) | `training/external_sets.ipynb`, sections 1–4 → `training/results/cross_domain_kfold_v4_rf_v3/evaluation.csv` and `confusion/`; Fig. 9 by its last cell → `training/results/cross_domain_kfold_v4_rf_v3/external_distribution.png`, from the saved results only | GPU, on the machine of the trainings (needs their weights in `training/work/`) |
| Operating threshold of the robot (0.71) and its sensitivity to the precision target (Section IV-D) | `training/external_sets.ipynb`, section 5 → `training/results/cross_domain_kfold_v4_rf_v3/curves_testS5_valS4.csv.gz` | Reads the saved curves; recomputing them needs the weights and folds of `train_yolo.ipynb` |
| Classical pipeline: synthetic dataset and classifiers (Section III-D) | `training/classical_pipeline.ipynb` | CPU |
| Inference cost on the reference video (Table V) | `analysis/inference_cost.ipynb` → `analysis/results/inference_cost_<host>.csv`, annotated videos in `analysis/results/videos/` | Host laptop, plugged in, maximum-performance power mode |
| Settings of the runs, loop period and round-trip test (Table VII), detections in operation from the logs, recall, false detections and results by run on the hand-labeled frames (Table VI), bounding box widths (Fig. 10) (Section IV-D) | `analysis/robot_runs.ipynb` | Any machine, CPU |
| Pre-labels of the reference video and of the frames of the runs, to be corrected by hand | `analysis/reference_prelabels.ipynb` | CPU |

Inference times vary slightly between executions, so rerunning `analysis/inference_cost.ipynb` gives values close to, but not identical to, those in Table V.

## Running the robot

### Hardware

KUONGSHUN AD174 four-wheel kit with an ESP32-CAM (AI Thinker, OV3660 sensor), an L298N motor driver and two 18650 cells in series. The two motors on each side are driven together.

| Function | ESP32-CAM GPIO |
|---|---|
| Left motors, forward | 15 |
| Left motors, backward | 33 |
| Right motors, forward | 13 |
| Right motors, backward | 14 |
| Left motors, enable (PWM) | 2 |
| Right motors, enable (PWM) | 12 |
| Light | 4 |

### Firmware

Built with the Arduino IDE and the arduino-esp32 core 3.3.10, board "ESP32 Dev Module" with PSRAM enabled. At startup the board creates the Wi-Fi network `ROBOT-AP` and serves:

| Endpoint | Description |
|---|---|
| `http://192.168.4.1/` | Manual control page |
| `http://192.168.4.1/cmd?dir=<forward,backward,left,right,stop>&speed=<0-255>` | Motion command |
| `http://192.168.4.1/light?level=<0-80>` | Light |
| `http://192.168.4.1/photo` | Single JPEG frame |
| `http://192.168.4.1:81/stream` | MJPEG stream, 640 × 480 |

The motors stop if no command arrives within 900 ms. Each part of the stream carries the frame index and its capture and sending times on the board clock (`X-Frame`, `X-Timestamp`, `X-Sent`), and `/cmd` and `/light` answer with the board clock, so the host can estimate the offset between the two clocks.

### Host

Requires Python 3.11 and the packages in `requirements.txt` (`pip install -r requirements.txt`). Connect the host to `ROBOT-AP` and run the scripts from the repository root.

- `host/capture_image.py` saves labeled frames from the stream, organized by session and class.
- `host/live_test.py` runs the operation experiment: the robot drives forward past a sign and the host stops it when the sign leaves the view. Each run is saved to `data/experiments/runs/<class>/runNN/` (with `--pilot`, to `data/experiments/pilot/<class>/runNN/`). The files, the meaning of each column, the stop rule and the keys are described at the top of the script.
- `host/link_test.py N` measures the command round trip with the robot stopped, N commands without and N with the video stream, and estimates the offset and drift between the host and board clocks; it saves to `data/experiments/link_test/` and does not need the detector.

## Recorded data

`data/experiments/runs/<class>/runNN/` holds the 60 runs of the revised protocol, 10 per sign, recorded with `host/live_test.py` and `models/yolov11n.pt` at the threshold 0.71. Each run has (as listed at the top of `host/live_test.py`)

| File | Contents |
|---|---|
| `frames/<stream index>.jpg` | Every processed frame as given to the model (flipped, JPEG quality 95) |
| `frames_raw/<n>.jpg` | Every frame received during the run, as the ESP32 sent it (original JPEG bytes, not flipped); `n` is the order of arrival |
| `received.csv` | Per received frame: `n`, stream index, arrival and ESP32 times |
| `frames.csv` | Per processed frame: stream index, timing, most confident detection, state |
| `detections.csv` | Every box with a confidence of at least 0.10 (`CONF_LOG`), so other thresholds can be applied offline |
| `commands.csv` | Every command sent: round trip and ESP32 clock in the answer |
| `video.mp4` | Annotated frames, for viewing only |
| `meta.json` | Settings, model hash, clock offset and run summary |

Timing columns:

| Column | Interval |
|---|---|
| `frame_age_ms` | Capture on the ESP32 → frame fully received by the host (clock offset applied) |
| `esp_queue_ms` | Capture → start of sending on the ESP32 (same clock, no offset) |
| `host_wait_ms` | Frame received → start of its processing (frames are not queued: only the newest is processed) |
| `loop_period_ms` | Start of the previous processed frame → start of this one |
| decode, preprocess, inference, postprocess, decision, command, display | Each step separately (saving frames and video runs in a background thread; `t_save_ms` is only the hand-off) |
| `capture_to_stop_ms` (`meta.json`) | Capture to stop command: capture of the frame that triggered the stop → ESP32 handling the stop command, both on the ESP32 clock; motor ramp-down and mechanics are not included |

The offset between the clocks is estimated before each run from round trips to `/cmd` (the sample with the smallest round trip) and logged for every command.

`data/experiments/link_test/` holds the two round-trip tests of `host/link_test.py` used in the paper, with the robot stopped, before (16/12, 21:15) and after (22:06) the runs: `link_test_<date>_<time>.csv`, one row per command, and `.json`, the summary and the estimated clock offset and drift.

`data/reference_signs/` holds the six reference images used to generate the synthetic dataset of the classical pipeline. `data/reference_video.mp4` is the reference video (source `ref01` of the external test images), recorded in another environment with a different camera and used for the inference cost comparison.
