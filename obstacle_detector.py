"""
Obstacle Detector Pipeline — step_hardware
=============================================
The core real-time pipeline that ties all modules together:

    Camera Frame → YOLO Detection → Distance Estimation → Direction
                 → Deduplication → Priority Sorting → Voice Announcement

This is the main processing engine used by ``main.py``.

Features:
  - Dual YOLO models (COCO + custom hazard) with alternating inference
  - HC-SR04 ultrasonic distance on Pi / monocular heuristic on laptop
  - Direction detection (left / front / right)
  - Hazard priority sorting (pothole > stairs > speed_bump > general)
  - Rate-limited voice announcements (cooldown per object+direction key)
  - Optional OpenCV display with bounding boxes, FPS, distance overlay
  - Auto-detects headless Pi (disables display gracefully)

Public API
----------
    pipeline = ObstacleDetectorPipeline()
    pipeline.run()          # blocking main loop
    pipeline.stop()         # graceful shutdown
"""

import time
import logging
import difflib
from collections import defaultdict

import cv2
import numpy as np

from config import (
    FRAME_W,
    FRAME_H,
    COOLDOWN_SECONDS,
    GLOBAL_COOLDOWN_SECONDS,
    MAX_ANNOUNCEMENTS_PER_FRAME,
    HAZARD_PRIORITY,
    PALETTE,
    DIST_WARNING_CM,
    DIST_ANNOUNCE_CM,
    ON_PI,
    GPIO_BUTTON_PIN,
    VOSK_MODEL_PATH,
    WHISPER_MODEL,
    ANTHROPIC_API_KEY,
    TIER2_HOST,
    TIER2_PORT,
    LISTEN_FEEDBACK,
    RESPONSE_COOLDOWN,
    STOP_COOLDOWN,
)
from camera import Camera
from detector import DualDetector
from distance_sensor import DistanceSensor
from speaker import Speaker
from direction import get_direction, build_announcement, build_combined_announcement
from utils import filter_duplicate_detections, register_cleanup
from env_snapshot import live_env, Detection as EnvDetection

logger = logging.getLogger("step_hardware")


class ObstacleDetectorPipeline:
    """Real-time obstacle detection and voice announcement pipeline.

    Integrates camera, YOLO detection, distance estimation, direction
    detection, and text-to-speech into a single processing loop.

    Parameters
    ----------
    camera_index : int
        Camera index for USB webcam (default: 0).
    use_picamera : bool or None
        Force picamera2 (True), force USB (False), auto (None).
    headless : bool
        If True, skip OpenCV display window entirely.
    confidence : float
        YOLO confidence threshold.
    """

    def __init__(
        self,
        camera_index: int = 0,
        use_picamera: bool | None = None,
        headless: bool = False,
        confidence: float = 0.5,
        enable_dialog: bool = True,
    ):
        self._headless = headless
        self._enable_dialog = enable_dialog
        self._running = False

        # ── Initialize components ──────────────────────────────────
        logger.info("Initializing obstacle detection pipeline …")

        # Camera
        self._camera = Camera(
            width=FRAME_W,
            height=FRAME_H,
            camera_index=camera_index,
            use_picamera=use_picamera,
        )

        # YOLO detector (dual model) — device is explicit (Phase 0)
        self._detector = DualDetector(confidence=confidence, device="cpu")

        # Distance sensor (ultrasonic on Pi, monocular fallback)
        self._distance = DistanceSensor()

        # Text-to-speech
        self._speaker = Speaker()

        # Register cleanup handlers
        register_cleanup(self._camera.stop)
        register_cleanup(self._distance.cleanup)
        register_cleanup(self._speaker.shutdown)

        # ── Dialog Manager (duplex voice interaction) ──────────────
        self._dialog = None
        if self._enable_dialog:
            from dialog_manager import DialogManager
            self._dialog = DialogManager(
                button_pin=GPIO_BUTTON_PIN,
                vosk_model_path=VOSK_MODEL_PATH,
                whisper_model_size=WHISPER_MODEL,
                anthropic_api_key=ANTHROPIC_API_KEY,
                speaker_fn=self._speaker.say,
                live_env=live_env,
                tier2_host=TIER2_HOST,
                tier2_port=TIER2_PORT,
                on_navigate=self._handle_navigate_command,
                listen_feedback=LISTEN_FEEDBACK,
                response_cooldown=RESPONSE_COOLDOWN,
                stop_cooldown=STOP_COOLDOWN,
            )
            register_cleanup(self._dialog.stop)

        # Route waypoints (for navigation mode)
        self._route_waypoints: list[str] = []

        # ── State ──────────────────────────────────────────────────
        # Cooldown tracker: "label_direction" → last announced timestamp
        self._last_spoken: dict[str, float] = defaultdict(float)
        self._last_global_spoken: float = 0.0

        # FPS tracking
        self._prev_time = time.time()
        self._fps = 0.0

        # Display availability
        self._display_ok = not headless

    def run(self) -> None:
        """Start the main detection loop (blocking).

        Press Q to quit (when display is available).
        Press V to toggle voice on/off.
        Use Ctrl+C for headless shutdown.
        """
        # ── Start camera ───────────────────────────────────────────
        if not self._camera.start():
            logger.error("Failed to start camera. Exiting.")
            return

        logger.info(
            f"Camera backend: {self._camera.backend_name}"
        )

        # ── Check display availability ─────────────────────────────
        if self._display_ok:
            try:
                test_img = np.zeros((10, 10, 3), dtype=np.uint8)
                cv2.imshow("_probe_hw", test_img)
                cv2.waitKey(1)
                cv2.destroyWindow("_probe_hw")
            except cv2.error:
                self._display_ok = False
                logger.info("No display detected — running headless.")

        # ── Start dialog manager ────────────────────────────────────
        if self._dialog:
            self._dialog.start()
            logger.info("Duplex voice interaction enabled.")

        # ── Announce startup ───────────────────────────────────────
        mode_str = "Raspberry Pi" if ON_PI else "Laptop"
        dist_mode = self._distance.mode
        self._speaker.say("Obstacle detection system started")

        logger.info(f"Platform: {mode_str}")
        logger.info(f"Distance mode: {dist_mode}")
        logger.info("Detection loop running. Q=quit, V=toggle voice, M/ENTER=push-to-talk")

        self._running = True

        # ── Main loop ──────────────────────────────────────────────
        try:
            while self._running:
                # 1. Capture frame
                ret, frame = self._camera.read()
                if not ret:
                    logger.warning("Failed to grab frame.")
                    time.sleep(0.1)
                    continue

                # 2. Detect objects (dual YOLO)
                raw_detections = self._detector.detect(frame)

                # 3. Deduplicate across models
                detections = filter_duplicate_detections(raw_detections)

                # 4. Enrich with distance and direction
                for det in detections:
                    # Distance estimation
                    det["distance_cm"] = self._distance.get_distance(
                        frame=frame, bbox=det["bbox"]
                    )

                    # Qualitative distance (for display)
                    det["distance_qual"] = self._distance.get_qualitative_distance(
                        bbox=det["bbox"], frame_shape=frame.shape
                    )

                    # Direction
                    det["direction"] = get_direction(
                        bbox=det["bbox"], frame_shape=frame.shape
                    )

                # 5. Sort by hazard priority, then distance
                detections.sort(key=lambda d: (
                    HAZARD_PRIORITY.get(d["label"], 99),
                    d["distance_cm"],
                ))

                # 6. Voice announcements (rate-limited, gated by dialog state)
                self._announce(detections)

                # 6b. Update shared environment state for dialog system
                self._update_live_env(detections)

                # 7. FPS calculation
                now = time.time()
                self._fps = 1.0 / max(now - self._prev_time, 1e-6)
                self._prev_time = now

                # 8. Display (if available)
                if self._display_ok:
                    self._draw_frame(frame, detections)

                    try:
                        cv2.imshow("Obstacle Detection — RPi 5", frame)
                        key = cv2.waitKey(1) & 0xFF

                        if key in (ord("q"), ord("Q"), 27):
                            logger.info("Quit requested.")
                            break
                        elif key in (ord("v"), ord("V")):
                            self._speaker.enabled = not self._speaker.enabled
                            state = "ON" if self._speaker.enabled else "OFF"
                            logger.info(f"Voice toggled {state}")
                        elif key in (ord("m"), ord("M")):
                            if self._dialog:
                                listener = self._dialog._listener
                                if not listener._recording:
                                    listener.simulate_press()
                                else:
                                    listener.simulate_release()
                    except cv2.error:
                        self._display_ok = False

        except KeyboardInterrupt:
            logger.info("Interrupted by user.")

        # ── Cleanup ────────────────────────────────────────────────
        self.stop()

    def stop(self) -> None:
        """Gracefully shut down all components."""
        self._running = False
        if self._dialog:
            self._dialog.stop()
        self._camera.stop()
        self._distance.cleanup()
        self._speaker.shutdown()
        cv2.destroyAllWindows()
        logger.info("Pipeline shut down cleanly.")

    # ── Voice Announcement ─────────────────────────────────────────
    def _announce(self, detections: list[dict]) -> None:
        """Build and speak rate-limited announcements.

        Uses a cooldown per (label, direction) key to avoid repeating
        the same announcement too frequently.
        """
        now = time.time()
        
        if now - self._last_global_spoken < GLOBAL_COOLDOWN_SECONDS:
            return

        to_announce: list[dict] = []

        for det in detections:
            key = f"{det['label']}_{det['direction']}"
            if now - self._last_spoken[key] >= COOLDOWN_SECONDS:
                if len(to_announce) < MAX_ANNOUNCEMENTS_PER_FRAME:
                    to_announce.append(det)
                    self._last_spoken[key] = now

        if to_announce:
            self._last_global_spoken = now
            combined = build_combined_announcement(to_announce)
            # Gate through dialog manager if enabled, else speak directly
            if self._dialog:
                self._dialog.auto_announce(combined)
            else:
                self._speaker.say(combined)

            # Also log to console
            for det in to_announce:
                dist_m = det["distance_cm"] / 100.0
                logger.info(
                    f"  {det['label']} | {det['direction']} | "
                    f"{dist_m:.2f}m | {det['conf']:.0%} | "
                    f"{det['source']}"
                )

    # ── Display Drawing ────────────────────────────────────────────
    def _draw_frame(self, frame: np.ndarray, detections: list[dict]) -> None:
        """Draw bounding boxes, labels, distance, and HUD on the frame."""
        h, w = frame.shape[:2]

        # Draw each detection
        for i, det in enumerate(detections):
            x1, y1, x2, y2 = map(int, det["bbox"])
            color = PALETTE[i % len(PALETTE)]

            # Bounding box
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)

            # Label + confidence + distance
            dist_m = det["distance_cm"] / 100.0
            text = f"{det['label']} {det['conf']:.0%} | {dist_m:.2f}m | {det['direction']}"
            (tw, th), _ = cv2.getTextSize(
                text, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1
            )

            # Background rectangle for readability
            cv2.rectangle(
                frame, (x1, y1 - th - 8), (x1 + tw + 6, y1),
                color, -1,
            )
            cv2.putText(
                frame, text, (x1 + 3, y1 - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA,
            )

        # ── HUD: FPS ──────────────────────────────────────────────
        cv2.putText(
            frame, f"FPS: {self._fps:.1f}", (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2, cv2.LINE_AA,
        )

        # ── HUD: Mode indicator ───────────────────────────────────
        mode_text = f"{'PI' if ON_PI else 'LAPTOP'} | {self._distance.mode}"
        cv2.putText(
            frame, mode_text, (10, h - 12),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1, cv2.LINE_AA,
        )

        # ── HUD: Voice status ─────────────────────────────────────
        voice_text = "Voice: ON" if self._speaker.enabled else "Voice: OFF"
        voice_color = (0, 200, 0) if self._speaker.enabled else (0, 0, 200)
        cv2.putText(
            frame, voice_text, (w - 140, 25),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, voice_color, 2, cv2.LINE_AA,
        )

        # ── HUD: Detection count ──────────────────────────────────
        det_text = f"Detections: {len(detections)}"
        if self._dialog:
            state_name = self._dialog._state.name
            cv2.putText(
                frame, f"Dialog: {state_name}", (w - 180, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1, cv2.LINE_AA,
            )
        cv2.putText(
            frame, det_text, (w - 180, h - 12),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1, cv2.LINE_AA,
        )

    # ── Live Environment Update ────────────────────────────────────
    def _update_live_env(self, detections: list[dict]) -> None:
        """Write current frame's detections to the shared environment state.

        This allows the dialog system to answer questions about the
        user's surroundings without re-running YOLO.
        """
        import time as _time
        now = _time.time()
        env_dets = [
            EnvDetection(
                label=d["label"],
                distance_cm=float(d.get("distance_cm", 0)),
                direction=d.get("direction", "front"),
                confidence=float(d.get("conf", 1.0)),
                source=d.get("source", "coco"),
                timestamp=now,
            )
            for d in detections
        ]
        live_env.update(
            detections=env_dets,
            current_waypoint=None,   # populated when navigation mode is active
            next_waypoint=None,
            path_deviation_cm=0.0,
            path_deviation_direction="none",
            suggested_turn="straight",
        )

    # ── Navigate Command Handler ───────────────────────────────────
    def _handle_navigate_command(self, target: str) -> None:
        """Handle 'go to X' voice commands from the dialog manager.

        Uses fuzzy matching against known route waypoints.
        """
        if not self._route_waypoints:
            self._speaker.say(f"I don't know a route to {target}")
            return

        matches = difflib.get_close_matches(
            target.lower(),
            [w.lower() for w in self._route_waypoints],
            n=1, cutoff=0.5,
        )
        if matches:
            matched = matches[0]
            # Find original-case waypoint
            for wp in self._route_waypoints:
                if wp.lower() == matched:
                    self._speaker.say(f"Navigating to {wp}")
                    logger.info(f"Navigate command: target='{target}' matched='{wp}'")
                    return
        else:
            self._speaker.say(f"I don't know a route to {target}")
            logger.info(f"Navigate command: target='{target}' — no match found")

