<div align="center">

# 🦯 Blindsight

### An AI-Powered Autonomous Navigation Harness for the Visually Impaired

[![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Python](https://img.shields.io/badge/Python-3.10+-green?logo=python)](https://www.python.org/)
[![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%205-red?logo=raspberrypi)](https://www.raspberrypi.com/)
[![License](https://img.shields.io/badge/License-MIT-yellow)](LICENSE)
[![Phases](https://img.shields.io/badge/Phases-10%2F10-brightgreen)]()

> Blindsight is a wearable, intelligent navigation assistant that gives visually impaired users real-time environmental awareness, voice interaction, and autonomous path guidance — all running on a Raspberry Pi 5.

</div>

---

## 📋 Table of Contents

- [Overview](#-overview)
- [Hardware Requirements](#-hardware-requirements)
- [System Architecture](#-system-architecture)
- [Implementation Phases](#-implementation-phases)
- [Project Structure](#-project-structure)
- [Quick Start](#-quick-start)
- [Key Topics & Interfaces](#-key-ros-2-topics--interfaces)
- [Phase Validators](#-phase-validators)

---

## 🔭 Overview

Blindsight fuses **computer vision**, **LiDAR-based mapping**, **voice interaction**, and **autonomous navigation** into a single cohesive system. The user wears a harness containing the Raspberry Pi 5, camera, LiDAR, and ultrasonic sensor. The system:

- Detects hazards (stairs, potholes, people) in real-time using **YOLOv8**
- Maps the environment using **SLAM** and navigates using **Nav2**
- Answers spoken questions using a local **Llama.cpp LLM**
- Provides **turn-by-turn audio guidance** through any mapped indoor space
- Intelligently **throttles CPU usage** to maintain peak performance

---

## 🔧 Hardware Requirements

| Component | Model | Purpose |
|---|---|---|
| **Compute** | Raspberry Pi 5 (8GB) | Central processing unit |
| **Camera** | Pi Camera V2 (IMX219) | Object & hazard detection |
| **LiDAR** | RPLidar A1 | 360° obstacle scanning & SLAM |
| **Ultrasonic** | HC-SR04 | Precise distance to detected hazards |
| **Microphone** | USB Microphone | Voice command input |
| **Speaker** | 3.5mm or USB Speaker | Audio guidance & TTS output |
| **Button** | Tactile Switch (GPIO 17) | Push-to-talk trigger |

---

## 🏗️ System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                        Blindsight Stack                          │
│                                                                   │
│  ┌───────────┐    ┌───────────┐    ┌─────────────────────────┐  │
│  │ Camera    │    │  LiDAR    │    │   Microphone / Speaker  │  │
│  │ (IMX219)  │    │ (RPLidar) │    │   (Vosk → LLM → TTS)   │  │
│  └─────┬─────┘    └─────┬─────┘    └────────────┬────────────┘  │
│        │                │                        │               │
│  ┌─────▼─────┐    ┌─────▼─────┐    ┌────────────▼────────────┐  │
│  │ YOLO Node │    │ SLAM /    │    │     Dialog Node         │  │
│  │ (Phase 3) │    │ AMCL      │    │     (Phase 3)           │  │
│  └─────┬─────┘    │ (Ph 5-6)  │    └────────────┬────────────┘  │
│        │          └─────┬─────┘                 │               │
│  ┌─────▼─────┐          │          ┌────────────▼────────────┐  │
│  │ Hazard    │    ┌─────▼─────┐    │  System Monitor Node   │  │
│  │ Costmap   │    │  Nav2     │    │  (Phase 10)            │  │
│  │ (Phase 9) │───►│ (Phase 7) │    │  CPU/RAM/Temp watchdog │  │
│  └───────────┘    └─────┬─────┘    └────────────────────────┘  │
│                         │                                        │
│                   ┌─────▼─────┐                                  │
│                   │ Guidance  │                                   │
│                   │ Node      │                                   │
│                   │ (Phase 8) │                                   │
│                   └───────────┘                                  │
└─────────────────────────────────────────────────────────────────┘
```

---

## 🚀 Implementation Phases

### ✅ Phase 0: Step Hardware (Python Prototype)
The original standalone Python scripts that formed the proof-of-concept for the hardware layer. These run directly on the Pi without ROS 2.

- `main.py` — Entry point, boots all hardware modules
- `camera.py` — Raw picamera2 frame capture
- `detector.py` — YOLOv8 NCNN object detection
- `distance_sensor.py` — HC-SR04 ultrasonic ranging via GPIO
- `speaker.py` — pyttsx3 TTS audio output engine
- `dialog_manager.py` — Vosk STT → Llama.cpp LLM → TTS pipeline
- `obstacle_detector.py` — Fusion of YOLO + ultrasonic for hazard classification

---

### ✅ Phase 1: ROS 2 Core Architecture & Custom Messages
Migrated the prototype into a full **ROS 2 Jazzy** workspace with production-grade custom message definitions.

- **Packages**: `blindsight_core`, `blindsight_msgs`
- **Custom Messages**:
  - `HazardDetection.msg` — Single hazard with class, distance, confidence
  - `HazardArray.msg` — Array of hazards for a single frame
  - `EnvSnapshot.msg` — Full environmental state (hazards + scene description)
  - `GuidanceCommand.msg` — Audio instruction with priority and severity

---

### ✅ Phase 2: Camera Pipeline
Integrated the **Raspberry Pi Camera V2** (IMX219) into the ROS 2 graph.

- **Node**: `camera_node.py`
- **Topics Published**:
  - `/sensor/camera/image_raw` — Raw BGR frames at 15 FPS (`BEST_EFFORT` QoS)
  - `/sensor/camera/camera_info` — Intrinsic parameters and projection matrix
- **Key Detail**: Uses `BEST_EFFORT` QoS to prevent frame buffering and latency spikes

---

### ✅ Phase 3: Perception, Fusion & Dialog
The core AI perception and voice interaction engine.

- **`yolo_node.py`** — Dual-model YOLOv8 (NCNN): standard objects + custom hazards (potholes, stairs) at 15 FPS
- **`distance_node.py`** — HC-SR04 ultrasonic ranging, published to `/sensor/ultrasonic/distance`
- **`fusion_node.py`** — Fuses YOLO bounding boxes + ultrasonic depth into 3D hazard positions (`/perception/hazards`)
- **`dialog_node.py`** — Full duplex voice engine:
  - **Input**: Vosk (offline Speech-to-Text)
  - **Reasoning**: Llama.cpp (local LLM, no internet required)
  - **Output**: pyttsx3 (Text-to-Speech)

---

### ✅ Phase 4: LiDAR Integration
Integrated the **RPLidar A1** 360° laser scanner.

- **Node**: `lidar_node.py` (wraps `sllidar_node`)
- **Topics Published**: `/scan` — 360° laser scan at 10 Hz (`BEST_EFFORT` QoS)
- **TF Tree established**:
  - `map` → `odom` → `base_link` → `laser_frame`
  - `base_link` → `camera_frame`

---

### ✅ Phase 5: SLAM Mapping
Enabled the system to **build a 2D map from scratch** while exploring an unknown indoor environment.

- **Launch**: `slam.launch.py` using `slam_toolbox` (asynchronous mode)
- **How it works**: Scan matching + Pose Graph Optimization builds a 2D occupancy grid in real-time
- **`map_saver_node.py`**: Exports the live SLAM map to permanent files on demand
  - `blindsight_map.pgm` — Black/white occupancy grid image (1px = 5cm)
  - `blindsight_map.yaml` — Metadata: resolution, origin, thresholds

---

### ✅ Phase 6: Localization (AMCL)
Enabled the system to **pinpoint its exact location** within a previously saved SLAM map.

- **Launch**: `localization.launch.py`
- **Algorithm**: Adaptive Monte Carlo Localization (Particle Filter)
- **How it works**: Scatters 500+ pose "particles" across the map; particles that match live LiDAR scans to the saved `.pgm` walls survive and multiply
- **Topics**:
  - `/amcl_pose` — Best-estimate pose with covariance (`RELIABLE` QoS)
  - `/particle_cloud` — All surviving particles (visualization)

---

### ✅ Phase 7: Path Planning (Nav2)
Brought up the full **Nav2 autonomous navigation stack** for obstacle-free path calculation.

- **Launch**: `path_planning.launch.py`
- **Global Planner**: `SmacPlannerHybrid` (A* with kinodynamic constraints)
- **Local Controller**: `DWBLocalPlanner` (Dynamic Window Approach)
- **Costmaps**: Layered global + local costmaps (static, obstacle, inflation layers)
- **`path_planner_node.py`**: Maps named locations (e.g., `"Kitchen"`, `"Front Door"`) to real-world coordinates and dispatches Nav2 goals
- **Topic**: `/path_planner/status` — `NAVIGATING` / `ARRIVED` / `IDLE`

---

### ✅ Phase 8: Turn-by-Turn Audio Guidance
Translated Nav2 velocity commands into **natural language spoken directions**.

- **Node**: `guidance_node.py`
- **State Machine**: Subscribes to `/cmd_vel_smoothed` and classifies movement into discrete human-readable actions
- **Instructions Generated**: `"Walk straight"`, `"Turn slightly left"`, `"Turn sharply right"`, `"Stop"`, `"You have arrived"`
- **Hysteresis**: Time-gated filtering prevents audio chatter from rapid velocity oscillation
- **Topic**: `/audio/guidance` → `GuidanceCommand.msg`

---

### ✅ Phase 9: Sensor Fusion — Camera Hazards → Nav2 Costmap
Forced Nav2 to avoid **hazards that LiDAR physically cannot detect** (flat potholes, descending stairs).

- **Node**: `hazard_costmap_node.py`
- **How it works**:
  1. Takes YOLO bounding boxes for hazard classes (stairs, potholes)
  2. Projects the bottom edge of each bounding box into 3D world space using the camera intrinsic matrix
  3. Publishes the 3D points as a `PointCloud2` to `/hazard_pointcloud`
- **Nav2 Integration**: The costmap's `pointcloud_layer` ingests `/hazard_pointcloud` and marks those cells as **lethal** (cost 254), forcing the global planner to route around them
- **`is_dense = True`**: Set explicitly to satisfy Nav2 compatibility requirements

---

### ✅ Phase 10: System Optimization & Resource Throttling
Built an intelligent CPU budget manager to maintain stability on the Raspberry Pi 5 under simultaneous AI and navigation workloads.

- **Node**: `system_monitor_node.py`
- **Monitoring**: Reads CPU/RAM directly from `/proc/stat` and `/proc/meminfo` (zero external dependencies)
- **Thermal**: Reads Pi 5 CPU temperature from `/sys/class/thermal/thermal_zone0/temp`

**Dynamic Throttle Rules:**

| Condition | Action | Benefit |
|---|---|---|
| Nav2 status = `NAVIGATING` | LLM queries → `PAUSED` | Frees ~50% CPU core for path replanning |
| CPU > 85% | YOLO → `SLOW` (skip every other frame) | Halves inference load, prevents costmap lag |
| CPU recovers < 65% | YOLO → `NORMAL` | Restores full 15 FPS perception |
| CPU > 80% | TTS warning to user | Proactive thermal management |
| Temp > 75°C | TTS warning to user | Prevents thermal shutdown |
| RAM > 85% | TTS warning to user | Prevents OOM crash |

**Safety guarantee**: High-severity guidance events (e.g. `"Stop!"`) always bypass the LLM throttle gate.

- **Topics Published**: `/system/health`, `/system/llm_throttle`, `/system/yolo_throttle`, `/system/heartbeat`

---

## 📁 Project Structure

```
Blindsight/
├── step_hardware/              ← This repository (hardware layer + validators)
│   ├── main.py                 # Phase 0 entry point
│   ├── camera.py               # Camera capture
│   ├── detector.py             # YOLOv8 inference
│   ├── distance_sensor.py      # HC-SR04 ultrasonic
│   ├── speaker.py              # TTS audio engine
│   ├── dialog_manager.py       # LLM + STT + TTS pipeline
│   ├── obstacle_detector.py    # Hazard fusion
│   ├── intent_engine.py        # Spoken intent classification
│   ├── voice_listener.py       # Vosk speech recognition
│   ├── phase0_validator.py     # ─┐
│   ├── phase1_validator.py     #  │
│   ├── ...                     #  ├─ Phase validation test suites
│   ├── phase10_validator.py    # ─┘
│   ├── requirements.txt        # Python dependencies
│   └── README.md
│
└── ros2_ws/                    ← ROS 2 workspace (Phases 1–10)
    └── src/
        ├── blindsight_msgs/    # Custom ROS 2 message definitions
        └── blindsight_core/    # All ROS 2 nodes and launch files
            ├── blindsight_core/
            │   ├── camera_node.py
            │   ├── yolo_node.py
            │   ├── distance_node.py
            │   ├── fusion_node.py
            │   ├── dialog_node.py
            │   ├── lidar_node.py
            │   ├── localization_node.py
            │   ├── map_saver_node.py
            │   ├── path_planner_node.py
            │   ├── guidance_node.py
            │   ├── hazard_costmap_node.py
            │   └── system_monitor_node.py
            ├── launch/
            │   ├── perception.launch.py
            │   ├── slam.launch.py
            │   ├── localization.launch.py
            │   ├── path_planning.launch.py
            │   ├── guidance.launch.py
            │   ├── navigation.launch.py    # ← Master launch file
            │   └── system_monitor.launch.py
            └── config/
                ├── slam_toolbox_params.yaml
                ├── amcl_params.yaml
                ├── nav2_params.yaml
                └── costmap_params.yaml
```

---

## ⚡ Quick Start

### Step 1: Map a New Environment (Run Once)
```bash
ros2 launch blindsight_core navigation.launch.py mode:=slam
# Walk around the entire floor with the harness on
# When done, save the map:
ros2 run blindsight_core map_saver_node --ros-args -p map_name:=/home/pi/maps/my_floor
```

### Step 2: Navigate Using the Saved Map
**Terminal 1 — Perception stack:**
```bash
ros2 launch blindsight_core perception.launch.py \
    step_hw_path:=/home/pi/Blindsight/step_hardware
```

**Terminal 2 — Navigation stack:**
```bash
ros2 launch blindsight_core navigation.launch.py \
    mode:=navigation \
    map_yaml:=/home/pi/maps/my_floor.yaml \
    include_lidar:=true
```

### Step 3: Monitor System Health
```bash
ros2 topic echo /system/health         # CPU / RAM / temp live readout
ros2 topic echo /system/llm_throttle   # ACTIVE or PAUSED
ros2 topic echo /system/yolo_throttle  # NORMAL or SLOW
ros2 topic echo /audio/guidance        # Turn-by-turn instructions
```

---

## 📡 Key ROS 2 Topics & Interfaces

| Topic | Message Type | QoS | Description |
|---|---|---|---|
| `/sensor/camera/image_raw` | `sensor_msgs/Image` | BEST_EFFORT | Live camera frames at 15 FPS |
| `/sensor/ultrasonic/distance` | `std_msgs/Float32` | RELIABLE | Distance to nearest object (m) |
| `/scan` | `sensor_msgs/LaserScan` | BEST_EFFORT | 360° LiDAR scan |
| `/perception/hazards` | `HazardArray` | RELIABLE | Fused YOLO + ultrasonic hazards |
| `/hazard_pointcloud` | `sensor_msgs/PointCloud2` | RELIABLE | Camera hazards in 3D world space |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | RELIABLE | Best-estimate user location |
| `/path_planner/status` | `std_msgs/String` | RELIABLE | NAVIGATING / ARRIVED / IDLE |
| `/cmd_vel` | `geometry_msgs/Twist` | RELIABLE | Nav2 velocity commands |
| `/audio/guidance` | `GuidanceCommand` | RELIABLE | Turn-by-turn audio instructions |
| `/audio/tts_alerts` | `std_msgs/String` | RELIABLE | System health TTS warnings |
| `/system/health` | `std_msgs/String` | RELIABLE | CPU/RAM/temp summary string |
| `/system/llm_throttle` | `std_msgs/String` | RELIABLE | ACTIVE or PAUSED |
| `/system/yolo_throttle` | `std_msgs/String` | RELIABLE | NORMAL or SLOW |
| `/system/heartbeat` | `std_msgs/String` | RELIABLE | Node alive pulse every 5s |

---

## 🧪 Phase Validators

Each phase has a corresponding standalone Python validator that checks the correctness of the implementation without requiring a live ROS 2 environment. Run them on any machine (Windows or Linux):

```bash
python phase1_validator.py   # ROS 2 messages + workspace structure
python phase2_validator.py   # Camera node
python phase3_validator.py   # YOLO + dialog + fusion
python phase4_validator.py   # LiDAR integration
python phase5_validator.py   # SLAM mapping
python phase6_validator.py   # AMCL localization
python phase7_validator.py   # Nav2 path planning
python phase8_validator.py   # Turn-by-turn guidance
python phase9_validator.py   # Hazard costmap injection
python phase10_validator.py  # System monitor + throttle
```

All validators report `[PASS]` / `[FAIL]` for each individual check and exit with code `0` only when **all checks pass**.

---

## 📄 License

This project is licensed under the MIT License.
