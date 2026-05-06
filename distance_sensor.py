"""
Distance Sensor — step_hardware
===================================
Dual-mode distance estimation for the assistive vision system:

Mode 1 — Raspberry Pi (primary):
    HC-SR04 ultrasonic sensor on GPIO pins (TRIG=23, ECHO=24).
    Returns distance in centimetres — accurate hardware measurement.

Mode 2 — Laptop / Fallback (no GPIO):
    Monocular depth heuristic using bounding-box height:
        distance_cm ≈ (focal_px × baseline_m × 100) / bbox_height_px
    Fast enough for RPi (no heavy model like MiDaS needed).
    Falls back to bbox-area ratio estimation as last resort.

Public API
----------
    sensor = DistanceSensor()
    dist_cm = sensor.get_distance(frame, bbox)   # → float (centimetres)
    sensor.cleanup()                              # release GPIO
"""

import os
import sys
import time
import logging

import numpy as np

from config import (
    ON_PI,
    TRIG_PIN,
    ECHO_PIN,
    ULTRASONIC_TIMEOUT_S,
    FOCAL_PX,
    MONO_BASELINE_M,
    DIST_FALLBACK_CM,
    RATIO_VERY_CLOSE,
    RATIO_NEARBY,
)

logger = logging.getLogger("step_hardware")

# ═══════════════════════════════════════════════════════════════════════
# GPIO setup (only on Raspberry Pi)
# ═══════════════════════════════════════════════════════════════════════
_HAS_GPIO = False
_GPIO = None

if ON_PI:
    try:
        import RPi.GPIO as GPIO
        _HAS_GPIO = True
        _GPIO = GPIO
    except ImportError:
        logger.warning(
            "RPi.GPIO not installed — ultrasonic sensor unavailable. "
            "Install with: pip install RPi.GPIO"
        )


class DistanceSensor:
    """Dual-mode distance estimation — ultrasonic or monocular.

    Automatically selects the best available mode:
      - Raspberry Pi with RPi.GPIO → HC-SR04 ultrasonic
      - Laptop / fallback → monocular depth heuristic

    Parameters
    ----------
    use_ultrasonic : bool or None
        Force ultrasonic (True), force monocular (False),
        or auto-detect (None).
    """

    def __init__(self, use_ultrasonic: bool | None = None):
        if use_ultrasonic is True:
            if not _HAS_GPIO:
                raise RuntimeError(
                    "Ultrasonic sensor requested but RPi.GPIO not available."
                )
            self._mode = "ultrasonic"
        elif use_ultrasonic is False:
            self._mode = "monocular"
        else:
            # Auto-detect
            self._mode = "ultrasonic" if _HAS_GPIO else "monocular"

        self._gpio_initialized = False

        if self._mode == "ultrasonic":
            self._init_gpio()

        logger.info(f"Distance sensor mode: {self._mode}")

    @property
    def mode(self) -> str:
        """Return the active distance measurement mode."""
        return self._mode

    def get_distance(
        self,
        frame: np.ndarray | None = None,
        bbox: tuple | None = None,
    ) -> float:
        """Return estimated distance to the target in centimetres.

        Parameters
        ----------
        frame : np.ndarray or None
            Current BGR camera frame (used in monocular mode).
        bbox : tuple or None
            (x1, y1, x2, y2) bounding box of interest (used in monocular mode).

        Returns
        -------
        float
            Distance in centimetres.
        """
        if self._mode == "ultrasonic":
            return self._ultrasonic_distance()

        if frame is None:
            return DIST_FALLBACK_CM

        return self._monocular_distance(frame, bbox)

    def get_qualitative_distance(
        self,
        bbox: tuple,
        frame_shape: tuple,
    ) -> str:
        """Estimate qualitative distance from bounding-box area ratio.

        Parameters
        ----------
        bbox : tuple
            (x1, y1, x2, y2) bounding box.
        frame_shape : tuple
            (height, width, channels) of the frame.

        Returns
        -------
        str
            One of "very close", "nearby", "far".
        """
        x1, y1, x2, y2 = bbox
        box_area = (x2 - x1) * (y2 - y1)
        frame_area = frame_shape[0] * frame_shape[1]
        ratio = box_area / max(frame_area, 1)

        if ratio > RATIO_VERY_CLOSE:
            return "very close"
        elif ratio > RATIO_NEARBY:
            return "nearby"
        else:
            return "far"

    def cleanup(self) -> None:
        """Release GPIO resources (call on shutdown)."""
        if self._gpio_initialized and _HAS_GPIO:
            try:
                _GPIO.cleanup()
                logger.info("GPIO cleaned up.")
            except Exception as e:
                logger.warning(f"GPIO cleanup error: {e}")
            self._gpio_initialized = False

    # ── HC-SR04 Ultrasonic ─────────────────────────────────────────
    def _init_gpio(self) -> None:
        """Initialize GPIO pins for the HC-SR04 sensor."""
        _GPIO.setwarnings(False)
        _GPIO.setmode(_GPIO.BCM)
        _GPIO.setup(TRIG_PIN, _GPIO.OUT)
        _GPIO.setup(ECHO_PIN, _GPIO.IN)
        _GPIO.output(TRIG_PIN, False)
        time.sleep(0.3)  # let sensor settle
        self._gpio_initialized = True
        logger.info(
            f"HC-SR04 initialized (TRIG=GPIO{TRIG_PIN}, ECHO=GPIO{ECHO_PIN})"
        )

    def _ultrasonic_distance(self) -> float:
        """Read HC-SR04 sensor and return distance in centimetres.

        Returns 999.0 if the measurement times out (object too far or no echo).
        """
        # Send a 10 µs trigger pulse
        _GPIO.output(TRIG_PIN, True)
        time.sleep(0.00001)
        _GPIO.output(TRIG_PIN, False)

        # Wait for echo to go HIGH (start of return pulse)
        timeout = time.time() + ULTRASONIC_TIMEOUT_S
        pulse_start = time.time()
        while _GPIO.input(ECHO_PIN) == 0:
            pulse_start = time.time()
            if pulse_start > timeout:
                return DIST_FALLBACK_CM

        # Wait for echo to go LOW (end of return pulse)
        pulse_end = time.time()
        while _GPIO.input(ECHO_PIN) == 1:
            pulse_end = time.time()
            if pulse_end > timeout:
                return DIST_FALLBACK_CM

        elapsed = pulse_end - pulse_start
        # Speed of sound ≈ 34300 cm/s; divide by 2 for round-trip
        distance_cm = (elapsed * 34300) / 2
        return round(distance_cm, 1)

    # ── Monocular Depth Heuristic ──────────────────────────────────
    def _monocular_distance(
        self,
        frame: np.ndarray,
        bbox: tuple | None = None,
    ) -> float:
        """Estimate distance using bounding-box height heuristic.

        Formula: distance_cm ≈ (focal_px × baseline_m × 100) / bbox_height_px

        This is a rough approximation — directionally correct but not
        metrically precise. Good enough for "close / nearby / far"
        classifications on RPi without heavy models.

        Parameters
        ----------
        frame : np.ndarray
            BGR camera frame.
        bbox : tuple or None
            (x1, y1, x2, y2). If None, returns fallback distance.

        Returns
        -------
        float
            Estimated distance in centimetres.
        """
        if bbox is None:
            return DIST_FALLBACK_CM

        x1, y1, x2, y2 = bbox
        bbox_height = max(y2 - y1, 1.0)

        # D_cm = (f_px × B_m × 100) / h_px
        distance_cm = (FOCAL_PX * MONO_BASELINE_M * 100) / bbox_height
        return round(max(distance_cm, 1.0), 1)
