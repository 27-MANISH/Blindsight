"""
Camera Abstraction — step_hardware
=====================================
Provides a unified camera interface for the Raspberry Pi 5.

Priority order:
  1. **Picamera2** — native RPi 5 CSI camera (libcamera stack)
  2. **USB Webcam** — OpenCV VideoCapture fallback

Both backends expose the same API:
    cam = Camera()
    cam.start()
    ok, frame = cam.read()   # BGR numpy array
    cam.stop()

The Raspberry Pi 5 exclusively uses the ``libcamera`` stack.
The legacy ``raspicam`` / ``picamera`` library is NOT compatible.
"""

import sys
import logging

import cv2
import numpy as np

from config import FRAME_W, FRAME_H, CAMERA_INDEX, CAMERA_FPS, ON_PI

logger = logging.getLogger("step_hardware")


# ═══════════════════════════════════════════════════════════════════════
# Picamera2 availability check
# ═══════════════════════════════════════════════════════════════════════
_HAS_PICAMERA2 = False
if ON_PI:
    try:
        from picamera2 import Picamera2
        _HAS_PICAMERA2 = True
    except ImportError:
        logger.info(
            "picamera2 not installed — falling back to USB webcam. "
            "Install with:  sudo apt install python3-picamera2"
        )


class Camera:
    """Unified camera interface — picamera2 or USB webcam.

    Parameters
    ----------
    width : int
        Frame width in pixels (default: from config).
    height : int
        Frame height in pixels (default: from config).
    camera_index : int
        USB webcam index (used only when picamera2 is unavailable).
    use_picamera : bool or None
        Force picamera2 (True), force USB (False), or auto-detect (None).
    """

    def __init__(
        self,
        width: int = FRAME_W,
        height: int = FRAME_H,
        camera_index: int = CAMERA_INDEX,
        use_picamera: bool | None = None,
    ):
        self._width = width
        self._height = height
        self._camera_index = camera_index
        self._started = False

        # Decide backend
        if use_picamera is True:
            if not _HAS_PICAMERA2:
                raise RuntimeError(
                    "picamera2 requested but not available. "
                    "Install: sudo apt install python3-picamera2"
                )
            self._backend = "picamera2"
        elif use_picamera is False:
            self._backend = "usb"
        else:
            # Auto-detect: prefer picamera2 on Pi
            self._backend = "picamera2" if _HAS_PICAMERA2 else "usb"

        self._cap = None        # OpenCV VideoCapture (USB mode)
        self._picam = None      # Picamera2 instance (Pi mode)

    @property
    def backend_name(self) -> str:
        """Return the name of the active camera backend."""
        return self._backend

    def start(self) -> bool:
        """Initialize and start the camera.

        Returns
        -------
        bool
            True if camera opened successfully.
        """
        if self._started:
            return True

        if self._backend == "picamera2":
            return self._start_picamera2()
        else:
            return self._start_usb()

    def read(self) -> tuple[bool, np.ndarray | None]:
        """Capture a single frame.

        Returns
        -------
        tuple[bool, np.ndarray | None]
            (success, BGR frame) — same API as cv2.VideoCapture.read().
        """
        if not self._started:
            return False, None

        if self._backend == "picamera2":
            return self._read_picamera2()
        else:
            return self._read_usb()

    def stop(self) -> None:
        """Release the camera resources."""
        if self._backend == "picamera2" and self._picam is not None:
            try:
                self._picam.stop()
                self._picam.close()
            except Exception:
                pass
            self._picam = None
            logger.info("Picamera2 stopped.")
        elif self._cap is not None:
            self._cap.release()
            self._cap = None
            logger.info("USB camera released.")

        self._started = False

    # ── Picamera2 backend ──────────────────────────────────────────
    def _start_picamera2(self) -> bool:
        """Start the Pi CSI camera via picamera2."""
        try:
            self._picam = Picamera2()
            config = self._picam.create_preview_configuration(
                main={"size": (self._width, self._height), "format": "BGR888"}
            )
            self._picam.configure(config)
            self._picam.start()
            self._started = True
            logger.info(
                f"Picamera2 started — {self._width}×{self._height}"
            )
            return True
        except Exception as e:
            logger.error(f"Picamera2 failed to start: {e}")
            logger.info("Falling back to USB webcam …")
            self._backend = "usb"
            return self._start_usb()

    def _read_picamera2(self) -> tuple[bool, np.ndarray | None]:
        """Capture a frame from picamera2."""
        try:
            frame = self._picam.capture_array()
            if frame is None:
                return False, None
            # Ensure correct resolution
            if frame.shape[1] != self._width or frame.shape[0] != self._height:
                frame = cv2.resize(frame, (self._width, self._height))
            return True, frame
        except Exception as e:
            logger.warning(f"Picamera2 read error: {e}")
            return False, None

    # ── USB webcam backend ─────────────────────────────────────────
    def _start_usb(self) -> bool:
        """Start a USB webcam via OpenCV."""
        self._cap = cv2.VideoCapture(self._camera_index)
        if not self._cap.isOpened():
            logger.error(
                f"Cannot open USB camera at index {self._camera_index}"
            )
            return False

        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
        self._cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
        self._started = True
        logger.info(
            f"USB camera started — index {self._camera_index}, "
            f"{self._width}×{self._height}"
        )
        return True

    def _read_usb(self) -> tuple[bool, np.ndarray | None]:
        """Capture a frame from USB webcam."""
        ret, frame = self._cap.read()
        if not ret or frame is None:
            return False, None
        # Ensure correct resolution
        if frame.shape[1] != self._width or frame.shape[0] != self._height:
            frame = cv2.resize(frame, (self._width, self._height))
        return True, frame
