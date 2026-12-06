# AeroSense: Multimodal AI Environment Perception and Drone Monitoring System

An anti-drone monitoring system that detects drones, identifies their type, and tracks their 3D position by fusing camera, acoustic, LiDAR, and mmWave radar models, with 3D geo-fence alerts on a web dashboard.

---

## Overview

**AeroSense** is a Final Year Project (**FAST-NUCES Islamabad**) for multimodal drone perception and airspace monitoring. It combines four complementary sensor modalities—an RGB camera, a 4-microphone acoustic array, LiDAR (Livox Avia + Mid360), and 77 GHz mmWave radar—where each sensor runs its own dedicated AI model.

An adaptive reliability-based fusion layer combines the per-sensor predictions so the system continues operating even when individual sensors drop out or degrade. The fused 3D position is checked against configurable geo-fence zones, and confirmed alerts are displayed in real time on a FastAPI-powered web dashboard.

---

## Features

- **Iteration 1 (Initial Pipeline & Dashboard):**
  - Camera-based drone detection using **YOLO11s** (**mAP@50: 87.21%**, **Precision: 93.60%**, **Recall: 82.16%**).
  - **FastAPI** backend with WebSocket streaming and an interactive **HTML/JS** operator dashboard.
- **Iteration 2 (Multimodal Training, Fusion & Replay):**
  - Fresh model training and evaluation across all **4 sensor modalities** (Camera, Acoustic, LiDAR, Radar).
  - Reproduction of published MMAUD / AV-FDTI baselines and comparison against our improved methods.
  - **Adaptive reliability-based late fusion** for 3D position tracking and drone-type classification.
  - **Geo-fencing and confirmed-track alerts** integrated into the backend.
  - **Server replay demo** streaming real held-out flights to the dashboard.

---

## System Architecture

```text
+-------------------------------------------------------------------------+
|                                 SENSORS                                 |
|   Camera (RGB)  |  4-Mic Acoustic Array  |  LiDAR (Avia+Mid360) | Radar |
+--------+--------------------+---------------------+-----------------+---+
         |                    |                     |                 |
         v                    v                     v                 v
+-------------------------------------------------------------------------+
|                            PER-SENSOR MODELS                            |
|  YOLOv5m (2D+Type) | ResNet18 + GCC-PHAT | DBSCAN+PointNet+KF | PointNet|
+--------+--------------------+---------------------+-----------------+---+
         |                    |                     |                 |
         +--------------------+----------+----------+-----------------+
                                         |
                                         v
+-------------------------------------------------------------------------+
|                        ADAPTIVE LATE FUSION LAYER                       |
|  * 3D Position: Multi-sensor Kalman filter (inverse-variance weighting  |
|    from validation error + Mahalanobis gating to reject outliers)       |
|  * Drone Type: Bayesian fusion (confusion-matrix likelihoods + online   |
|    reliability weighting that down-weights disagreeing sensors)         |
+------------------------------------+------------------------------------+
                                     |
                                     v
+-------------------------------------------------------------------------+
|                          GEO-FENCE & ALERTS                             |
|  * Track confirmation: LiDAR or Camera saw the drone in 3 of last 5     |
|    ticks before raising alerts                                          |
|  * Fused 3D position checked against geo-fence zones                    |
+------------------------------------+------------------------------------+
                                     |
                                     v
+-------------------------------------------------------------------------+
|                         WEB DASHBOARD (FastAPI)                         |
|  Per-sensor detections · Fused 3D position & type · Sensor trust levels |
|  Geo-fence zones · Alerts · Event log                                   |
+-------------------------------------------------------------------------+
```

![System Architecture](diagrams/system_architecture.png)

| Live Simulation Pipeline | Data Flow Diagram (Level 1) |
|---|---|
| ![Live Simulation Pipeline](diagrams/LiveSimulationPipeline.png) | ![DFD Level 1](diagrams/dfd_level1.png) |

---

## Dataset

- **Dataset:** **MMAUD V1** (rooftop recordings)
- **Drone Classes (5 DJI drones):** `Avata`, `M300`, `Mavic 2`, `Mavic 3`, `Phantom 4`
- **Synchronization:** All sensors are synchronized at **5 Hz** (**5,212 windows** of **0.2 s** each).
- **Ground Truth:** 3D positions from a **Leica tracker**.
- **Evaluation Protocol:** Strict contiguous test split — the **last 20% of every flight**, never seen during training.

---

## Key Results (Strict Test Split)

| Sensor / Method | Key Result |
|---|---|
| **Camera** (`YOLOv5m`) | **mAP@0.5: 89.1** (paper: 84.85) on the official MMAUD 2D test split; **96.3%** drone-type accuracy with temporal voting |
| **Acoustic** (`ResNet18 + log-mel + GCC-PHAT`) | **78.3%** drone-type accuracy (paper's VorasNet near chance) |
| **LiDAR** (`DBSCAN + PointNet + Kalman tracker`) | **97.3%** within 1 m, **median error 0.35 m** (CL-Det: 74.9%, UnLiDAR: 73.7%) |
| **Radar** | **24.5%** within 1 m (supporting sensor) |
| **Fusion (All 4 Sensors)** | **97.7%** within 1 m, **median error 0.35 m**, **100%** drone-type accuracy |

### Sensor Dropout Robustness

| Condition | Result |
|---|---|
| **Camera off** | Drone-type accuracy: **91.1%** |
| **Audio off** | Drone-type accuracy: **82.6%** |
| **LiDAR off** | Position hit rate (within 1 m) drops to **1.2%** *(LiDAR is the primary 3D position sensor)* |

### Result Figures

![Cross-Modal Comparison](results/cross_modal_comparison/cross_modal_comparison.png)

| Fixed vs. Adaptive Fusion | Sensor Dropout Robustness |
|---|---|
| ![Fixed vs Adaptive Fusion](results/fusion/figures/fusion_fixed_vs_adaptive.png) | ![Fusion Robustness Confusion](results/fusion/figures/fusion_robustness_confusion.png) |

---

## Demo

The FastAPI server replays **1,039 time-synchronized ticks** (~3.5 minutes) of held-out flights to the web dashboard, matching the offline evaluation results exactly. The dashboard displays:

- Per-sensor detections (Camera, Acoustic, LiDAR, Radar)
- Fused 3D position and predicted drone type
- Online sensor trust / reliability levels
- Geo-fence zones and confirmed alerts

| Dashboard View 1 | Dashboard View 2 |
|---|---|
| ![Dashboard View 1](diagrams/frontend1.jpeg) | ![Dashboard View 2](diagrams/frontend2.jpeg) |

| Dashboard View 3 | Dashboard View 4 |
|---|---|
| ![Dashboard View 3](diagrams/frontend3.jpeg) | ![Dashboard View 4](diagrams/frontend4.jpeg) |

![Dashboard View 5](diagrams/frontend5.jpeg)

---

## Repository Structure

```text
AeroSense/
├── server.py                  # FastAPI backend, WebSocket stream, geo-fence & replay API
├── sim_drone.py               # Simulated drone telemetry sender (MAVLink over UDP)
├── geofence.py                # Geo-fence zones, threat evaluation, and alert logic
├── geo.py                     # Coordinate conversions and polygon geometry
├── mavlink_lite.py            # Lightweight MAVLink v2 codec
├── qgc_plan.py                # QGroundControl .plan import/export
├── sensor_adapters.py         # Sensor feed replay adapters
├── test_dashboard.html        # Operator web dashboard (HTML/CSS/JS)
├── static/                    # Frontend map/UI assets
├── tools/                     # Data conversion and demo utilities
├── training/                  # Final AeroSense v3 training & export notebooks
│   ├── lidar/                 # AeroSense_v3_1_LiDAR.ipynb
│   ├── radar/                 # AeroSense_v3_2_Radar.ipynb
│   ├── camera/                # AeroSense_v3_3_Camera.ipynb, mmaud_yolo_detect_classify.ipynb
│   ├── acoustic/              # AeroSense_v3_4_Acoustic.ipynb
│   ├── fusion/                # AeroSense_v3_5_Fusion_final.ipynb
│   └── server/                # AeroSense_v3_6_Server_Export.ipynb
├── results/                   # Evaluation metrics, predictions, figures, and exported models
│   ├── lidar/
│   ├── radar/
│   ├── camera/
│   ├── acoustic/
│   ├── fusion/
│   ├── cross_modal_comparison/
│   └── server_export/
├── diagrams/                  # System architecture, pipeline, DFD, and dashboard screenshots
├── tests/                     # Unit/API tests and synchronized server_export/data/
├── requirements.txt           # Python dependencies
└── pyproject.toml             # Project configuration
```

---

## Installation & How to Run

### 1. Install Dependencies

```bash
git clone https://github.com/ayesha-khan-ak/AeroSense.git
cd AeroSense
pip install -r requirements.txt
```

### 2. Run the Server & Dashboard

Start the FastAPI server with the built-in simulated drone:

```bash
python server.py --sim
```

Or run the server and virtual drone as separate processes:

```bash
# Terminal 1 — FastAPI server (waits for MAVLink on UDP 14445)
python server.py

# Terminal 2 — Virtual drone flying a QGroundControl .plan mission
python sim_drone.py
```

Optional flags:

```bash
# Custom port or replay frame rate
python server.py --sim --port 8000 --fps 5

# Fly a specific mission once or override cruise speed
python sim_drone.py --once --speed 12
```

Then open `http://127.0.0.1:8000/dashboard` in your browser.

### 3. Run Tests

```bash
python -m pytest -v
```

---

## Tech Stack

- **Language:** Python
- **Deep Learning & Computer Vision:** PyTorch, Ultralytics YOLO
- **Machine Learning & Signal Processing:** scikit-learn
- **Backend & API:** FastAPI
- **Frontend:** HTML / CSS / JavaScript

---

## Limitations

- **Single-drone tracking only:** Current pipeline tracks one drone at a time.
- **Operating range:** Tested within **3–27 m** range.
- **LiDAR class confusion:** LiDAR confuses **Mavic 2** with **Mavic 3**.
- **Camera YOLO split caveat:** The YOLO model was trained on frames from the same flights, so its camera drone-type accuracy may be optimistic.
- **Acoustic 3D localization:** Acoustic 3D position estimation does not generalize on the strict test split.
- **Offline evaluation:** Tested on recorded MMAUD V1 data rather than live deployed hardware.

---

## Future Work

- Trajectory-level multi-target tracking.
- Command-and-control module integration.
- Live CPU inference optimization.
- Real-world live hardware validation.

---

## Team

- **Team Members:** Ayesha Khan, Wajeeha Mehmood, Zainab Naeem
- **Supervisor:** Dr. Atif
- **Institution:** FAST-NUCES Islamabad

---

## Acknowledgements

- **MMAUD Dataset** authors for the multimodal rooftop anti-drone dataset and Leica ground-truth trajectories.
- **AV-FDTI** authors for the baseline implementations and feature preprocessing references.
