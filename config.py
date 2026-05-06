"""
Centralized Configuration — step_hardware
============================================
All tunable parameters for the Raspberry Pi 5 assistive vision system.

Auto-detects the runtime platform (Raspberry Pi vs. laptop/desktop)
and sets appropriate defaults for each.

Edit this file to change GPIO pins, model paths, detection thresholds,
camera resolution, or TTS settings.
"""

import os

# ═══════════════════════════════════════════════════════════════════════
# Platform Detection
# ═══════════════════════════════════════════════════════════════════════
ON_PI = os.path.exists("/sys/bus/gpio")

# ═══════════════════════════════════════════════════════════════════════
# Project Paths
# ═══════════════════════════════════════════════════════════════════════
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(_THIS_DIR)

# YOLO model paths (relative to this directory's models folder)
MODEL_COCO_PATH = os.path.join(_THIS_DIR, "models", "yolov8n.pt")
MODEL_CUSTOM_PATH = os.path.join(_THIS_DIR, "models", "best.pt")

# Step 3 routes directory (for navigation mode)
STEP3_ROUTES_DIR = os.path.join(PROJECT_ROOT, "step_3", "routes")

# ═══════════════════════════════════════════════════════════════════════
# Camera Settings
# ═══════════════════════════════════════════════════════════════════════
FRAME_W = 640
FRAME_H = 480
CAMERA_INDEX = 0       # USB webcam index (fallback when picamera2 unavailable)
CAMERA_FPS = 30        # target FPS

# ═══════════════════════════════════════════════════════════════════════
# GPIO Pins — HC-SR04 Ultrasonic Sensor
# ═══════════════════════════════════════════════════════════════════════
TRIG_PIN = 23          # BCM pin for TRIGGER
ECHO_PIN = 24          # BCM pin for ECHO

# ═══════════════════════════════════════════════════════════════════════
# YOLO Detection
# ═══════════════════════════════════════════════════════════════════════
CONFIDENCE_THRESHOLD = 0.5
IOU_DUPLICATE_THRESHOLD = 0.5   # IoU above this → treat as duplicate

# Only these COCO labels are relevant for blind-navigation context
RELEVANT_COCO_LABELS = {
    "person", "bicycle", "car", "motorcycle", "bus", "truck",
    "traffic light", "stop sign", "bench", "chair", "dining table",
    "dog", "cat",
}

# ═══════════════════════════════════════════════════════════════════════
# Distance Estimation
# ═══════════════════════════════════════════════════════════════════════
# HC-SR04 timeout (seconds) — max round-trip time
ULTRASONIC_TIMEOUT_S = 0.04

# Monocular depth heuristic (fallback when no ultrasonic sensor)
FOCAL_PX = 600.0               # camera focal length in pixels
MONO_BASELINE_M = 0.10         # virtual baseline for depth heuristic

# Distance thresholds for announcement urgency (centimetres)
DIST_WARNING_CM = 50           # < 50 cm → "Warning!"
DIST_ANNOUNCE_CM = 150         # < 150 cm → normal announcement
DIST_FALLBACK_CM = 999.0       # fallback when measurement fails

# Qualitative distance (bbox-area ratio thresholds)
RATIO_VERY_CLOSE = 0.15        # bbox_area / frame_area > 0.15 → "very close"
RATIO_NEARBY = 0.04            # bbox_area / frame_area > 0.04 → "nearby"

# ═══════════════════════════════════════════════════════════════════════
# Hazard Priority — lower number = higher urgency
# Labels not listed default to priority 99.
# ═══════════════════════════════════════════════════════════════════════
HAZARD_PRIORITY = {
    "pothole": 0,
    "stairs": 1,
    "speed_bump": 2,
}

# ═══════════════════════════════════════════════════════════════════════
# Voice / TTS
# ═══════════════════════════════════════════════════════════════════════
TTS_RATE = 140                 # words per minute (lower = clearer)
TTS_VOLUME = 1.0
COOLDOWN_SECONDS = 6.0         # min gap between repeated announcements
GLOBAL_COOLDOWN_SECONDS = 6.0  # min gap between ANY announcements
MAX_ANNOUNCEMENTS_PER_FRAME = 3

# ═══════════════════════════════════════════════════════════════════════
# Display / HUD
# ═══════════════════════════════════════════════════════════════════════
# Bounding-box colour palette (BGR) — wraps around
PALETTE = [
    (0, 255, 0), (0, 200, 255), (255, 100, 0), (255, 0, 200),
    (100, 255, 100), (0, 150, 255), (200, 0, 255), (255, 255, 0),
    (0, 255, 200), (128, 0, 255), (255, 128, 0), (0, 128, 255),
    (200, 255, 0), (0, 0, 255), (255, 0, 100), (150, 255, 150),
]

# ═══════════════════════════════════════════════════════════════════════
# Duplex Voice Interaction
# ═══════════════════════════════════════════════════════════════════════
GPIO_BUTTON_PIN = 17                    # BCM pin, push-to-talk button (active LOW)
VOSK_MODEL_PATH = os.path.join(
    _THIS_DIR, "models", "vosk-model-small-en-us-0.15"
)
WHISPER_MODEL = "small.en"              # or "base.en" for faster/smaller
ANTHROPIC_API_KEY = os.environ.get("ANTHROPIC_API_KEY", "")
TIER2_HOST = "127.0.0.1"               # llama.cpp server host
TIER2_PORT = 8080                       # llama.cpp server port
LISTEN_FEEDBACK = True                  # say "Listening" on button press
RESPONSE_COOLDOWN = 2.0                 # seconds before auto-announcements resume
STOP_COOLDOWN = 10.0                    # seconds of silence after "stop" command
