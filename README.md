# Step Hardware — Raspberry Pi 5 Assistive Vision System

Real-time obstacle detection and voice announcement system for visually
impaired navigation, designed for **Raspberry Pi 5** deployment.

Consolidates all functionalities from steps 1–6 into a single, unified,
production-ready module.

---

## Features

- **Dual YOLO Detection** — Runs YOLOv8n (80 COCO classes) and a custom-trained
  model (speed_bump, pothole, stairs) with alternating inference for performance
- **Distance Estimation** — HC-SR04 ultrasonic sensor on Pi, monocular depth
  heuristic fallback on laptop
- **Direction Detection** — Determines obstacle position (left / front / right)
- **Voice Announcements** — Non-blocking text-to-speech with rate-limiting
  and hazard priority sorting
- **Duplex Voice Interaction** — Push-to-talk button with 3-tier query system:
  Tier 1 (instant regex), Tier 2 (Gemma3 1B local LLM), Tier 3 (Claude API)
- **Pi Camera Support** — Native `picamera2` (libcamera) with USB webcam fallback
- **Headless Mode** — Runs without display on Pi without monitor

---

## Architecture

```
┌──────────┐    ┌────────────┐    ┌─────────────────┐    ┌───────────┐
│  Camera  │───▶│  Dual YOLO │───▶│ Distance Sensor │───▶│ Direction │
│(picam/USB│    │  Detector  │    │ (HC-SR04/mono)  │    │ Detection │
└──────────┘    └────────────┘    └─────────────────┘    └─────┬─────┘
                                                               │
                ┌────────────┐    ┌─────────────────┐          │
                │  Speaker   │◀───│   Announcement  │◀─────────┘
                │  (TTS)     │    │   Builder        │
                └────────────┘    └─────────────────┘
```

---

## File Structure

```
step_hardware/
├── main.py                 # CLI entry point
├── config.py               # Centralized configuration
├── camera.py               # Pi Camera abstraction (picamera2 + USB)
├── detector.py             # Dual YOLO detector (COCO + custom)
├── distance_sensor.py      # HC-SR04 ultrasonic + monocular fallback
├── speaker.py              # Non-blocking TTS (pyttsx3 / espeak)
├── direction.py            # Direction detection + announcement builder
├── obstacle_detector.py    # Main pipeline (ties everything together)
├── utils.py                # Shared helpers (IoU, dedup, logging)
│
├── env_snapshot.py         # Shared thread-safe environment state
├── voice_listener.py       # GPIO button + Vosk gate + Whisper STT
├── tier2_llm.py            # Gemma3 1B via llama.cpp HTTP server
├── intent_engine.py        # 3-tier intent routing logic
├── dialog_manager.py       # Duplex state machine orchestrator
│
├── requirements.txt        # Dependencies
├── README.md               # This file
└── models/                 # Downloaded models (not in git)
    ├── vosk-model-small-en-us-0.15/
    └── gemma-3-1b-it-Q4_K_M.gguf
```

---

## Hardware Requirements

### Raspberry Pi 5

- Raspberry Pi 5 (4GB or 8GB RAM — 8GB recommended for Tier 2 LLM)
- Pi Camera Module v2/v3 (CSI) **OR** USB webcam
- HC-SR04 ultrasonic sensor (optional — for hardware distance)
- Push button between GPIO 17 and GND (for voice interaction)
- USB microphone or USB audio adapter with mic
- Speaker / headphones (for voice output)
- MicroSD card (32GB+) with Raspberry Pi OS

### HC-SR04 Wiring

```
HC-SR04         Raspberry Pi 5
───────         ──────────────
VCC     ───▶    5V (Pin 2)
TRIG    ───▶    GPIO 23 (Pin 16)
ECHO    ──┬──▶  GPIO 24 (Pin 18)  ← via voltage divider!
          │
          ├── 1kΩ resistor ── GPIO 24
          └── 2kΩ resistor ── GND

GND     ───▶    GND (Pin 6)
```

> ⚠️ **IMPORTANT**: The ECHO pin outputs 5V but RPi GPIO is 3.3V tolerant.
> Use a voltage divider (1kΩ + 2kΩ) to protect the Pi!

---

## Installation

### On Raspberry Pi 5

```bash
# 1. Update system
sudo apt update && sudo apt upgrade -y

# 2. Install system dependencies
sudo apt install -y python3-pip python3-picamera2 espeak libespeak1

# 3. Install Python packages
cd step_hardware
pip install -r requirements.txt

# 4. Install Pi-specific packages
pip install RPi.GPIO picamera2

# 5. Copy YOLO models to models directory
#    Ensure these files exist:
#      models/yolov8n.pt
#      models/best.pt
```

### On Laptop (for development/testing)

```bash
cd step_hardware
pip install -r requirements.txt
# HC-SR04 and picamera2 will be auto-skipped
```

---

## Usage

### Basic Obstacle Detection

```bash
# Auto-detect camera, with display
python main.py --mode detect

# Headless (no monitor)
python main.py --mode detect --headless

# Specify USB camera index
python main.py --mode detect --camera 0

# Force Pi CSI camera
python main.py --mode detect --picamera

# Force USB webcam
python main.py --mode detect --usb

# Custom confidence threshold
python main.py --mode detect --confidence 0.4

# Verbose logging
python main.py --mode detect --verbose

# Disable duplex voice (detection-only, no button/mic needed)
python main.py --mode detect --no-voice-query
```

### Controls (when display is available)

| Key | Action |
|-----|--------|
| `Q` / `ESC` | Quit |
| `V` | Toggle voice on/off |

---

## How It Works

### Detection Pipeline

1. **Camera** captures a BGR frame (640×480)
2. **Dual YOLO** runs inference:
   - Even frames → custom model (pothole, stairs, speed_bump)
   - Odd frames → COCO model (person, car, bicycle, etc.)
   - Results from both are merged with cached values
3. **IoU Deduplication** removes overlapping detections (prefer custom)
4. **Distance estimation**:
   - On Pi: HC-SR04 ultrasonic sensor reads physical distance (cm)
   - On laptop: `D_cm = (focal × baseline × 100) / bbox_height`
5. **Direction detection** splits frame into thirds (left / front / right)
6. **Priority sorting**: hazards first (pothole > stairs > speed_bump), then by distance
7. **Voice announcement** with rate-limiting (3s cooldown per object+direction)

### Distance Modes

| Mode | Platform | Method | Accuracy |
|------|----------|--------|----------|
| Ultrasonic | RPi 5 | HC-SR04 sensor | ±1 cm (2–400 cm) |
| Monocular | Any | bbox height heuristic | Approximate |

### Voice Urgency Levels

| Distance | Announcement |
|----------|-------------|
| < 50 cm | "Warning! pothole in front, 0.4 meters" |
| < 150 cm | "pothole in front, 1.2 meters" |
| ≥ 150 cm | "pothole detected in front" |

---

## Configuration

All tunable parameters are in `config.py`:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `TRIG_PIN` | 23 | HC-SR04 trigger GPIO pin |
| `ECHO_PIN` | 24 | HC-SR04 echo GPIO pin |
| `CONFIDENCE_THRESHOLD` | 0.5 | YOLO detection confidence |
| `COOLDOWN_SECONDS` | 3.0 | Min gap between repeated voice alerts |
| `DIST_WARNING_CM` | 50 | Distance for "Warning!" prefix |
| `DIST_ANNOUNCE_CM` | 150 | Distance for metric announcement |
| `FRAME_W × FRAME_H` | 640 × 480 | Camera resolution |
| `TTS_RATE` | 160 | Speech rate (words per minute) |

---

## Troubleshooting

### "ultralytics not installed"
```bash
pip install ultralytics
```

### "picamera2 not found" (on Pi)
```bash
sudo apt install python3-picamera2
```

### "Cannot open camera"
- Check camera is connected: `libcamera-hello` (Pi CSI) or `ls /dev/video*` (USB)
- Try different camera index: `--camera 1`

### "No audio output"
- Check speaker/headphones are connected
- Test: `espeak "hello"` or `python -c "import pyttsx3; e=pyttsx3.init(); e.say('hello'); e.runAndWait()"`

### GPIO permission errors
```bash
sudo usermod -a -G gpio $USER
# Then log out and back in
```

---

## Dependencies on Previous Steps

| Module | Uses From |
|--------|-----------|
| `detector.py` | `models/yolov8n.pt` (COCO model), `models/best.pt` (custom) |
| `distance_sensor.py` | HC-SR04 wiring from step_2 |
| All modules | Patterns proven in steps 1–6 |

---

## Duplex Voice Interaction

### How It Works

```
User presses GPIO button → LISTENING → release → PROCESSING
   ↓
[Tier 1] Regex match ("what's ahead?", "stop", "where am I?")
   ↓ no match
[Tier 2] Gemma3 1B local LLM (llama.cpp, ~2s, fully offline)
   ↓ ESCALATE
[Tier 3] Claude API (~3-5s, requires internet)
```

Auto-announcements are **suppressed** during LISTENING, PROCESSING, and RESPONDING.

### Download Models

```bash
# Vosk speech gate (~50MB)
mkdir -p models && cd models
wget https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip
unzip vosk-model-small-en-us-0.15.zip && cd ..

# Whisper (auto-downloaded on first run, ~150MB for small.en)

# Gemma3 1B for Tier 2 (~820MB)
mkdir -p models && cd models
wget -O gemma-3-1b-it-Q4_K_M.gguf https://huggingface.co/unsloth/gemma-3-1b-it-GGUF/resolve/main/gemma-3-1b-it-Q4_K_M.gguf
cd ..
```

### Build & Run llama.cpp Server (Tier 2)

```bash
# Build (one time)
git clone https://github.com/ggerganov/llama.cpp
cd llama.cpp
cmake -B build -DGGML_BLAS=ON -DGGML_BLAS_VENDOR=OpenBLAS
cmake --build build --config Release -j4 && cd ..

# Run server
./llama.cpp/build/bin/llama-server \
  -m models/gemma-3-1b-it-Q4_K_M.gguf \
  --host 127.0.0.1 --port 8080 \
  --ctx-size 512 --threads 3
```

### Set Claude API Key (Tier 3, optional)

```bash
export ANTHROPIC_API_KEY="sk-ant-..."
```

### Laptop Testing (no button/mic needed)

```python
from dialog_manager import DialogManager
from speaker import Speaker
s = Speaker()
dm = DialogManager(button_pin=17, speaker_fn=s.say)
dm.start()
dm.simulate_voice_query("what is in front of me")
dm.simulate_voice_query("where am I")
dm.simulate_voice_query("stop")
```

### Voice Commands

| Command | Tier | Response |
|---------|------|----------|
| "What's in front?" | 1 | Lists closest detected objects |
| "Where am I?" | 1 | Current waypoint + next waypoint |
| "Go to Lab 3" | 1 | Switches navigation target |
| "Repeat" | 1 | Replays last response |
| "Stop" | 1 | Mutes auto-announcements for 10s |
| "Is it safe to walk?" | 2 | Gemma3 answers from env data |
| "Explain surroundings" | 3 | Claude API detailed response |
