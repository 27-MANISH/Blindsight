"""
Dual YOLO Detector — step_hardware
=====================================
Loads two YOLOv8 models simultaneously and runs alternating inference
for optimal performance on Raspberry Pi 5:

  1. **yolov8n.pt** (COCO) — 80 general-purpose classes, filtered to
     navigation-relevant ones (person, car, bicycle, etc.)
  2. **best.pt** (Custom)  — domain-specific hazards:
     speed_bump, pothole, stairs

Performance strategy (from step_2):
    Even frames → custom model (hazards detected on the very first frame)
    Odd  frames → COCO model  (general obstacles)
    Cached results from the other model are merged into every response.

Phase 0 changes (ROS 2 readiness):
    - ``device`` is now an explicit constructor parameter (no blocking
      CUDA check during __init__; caller decides the device).
    - ``reset_cache()`` lets a ROS 2 node wipe stale inter-frame state
      when the node is paused or restarted.
    - ``ready`` property for clean health-checks without introspecting
      private members.

Public API
----------
    detector = DualDetector(device="cpu")  # explicit, no side-effects
    detections = detector.detect(frame)
    # → list[dict] each with: label, conf, bbox, cx, cy, source
    detector.reset_cache()  # call before re-using after a pause
"""

import os
import sys
import logging

import numpy as np

from config import (
    MODEL_COCO_PATH,
    MODEL_CUSTOM_PATH,
    CONFIDENCE_THRESHOLD,
    RELEVANT_COCO_LABELS,
)

logger = logging.getLogger("step_hardware")

# ═══════════════════════════════════════════════════════════════════════
# Graceful import of ultralytics
# ═══════════════════════════════════════════════════════════════════════
_HAS_ULTRALYTICS = True
try:
    from ultralytics import YOLO
except ImportError:
    _HAS_ULTRALYTICS = False
    logger.warning(
        "ultralytics not installed — YOLO detection disabled. "
        "Install with: pip install ultralytics"
    )


class DualDetector:
    """Alternating dual-model YOLO detector.

    Loads both models at construction time.  On each call to
    ``detect(frame)``, only ONE model runs inference (alternating per
    frame), while cached results from the other model are merged in.

    This halves per-frame compute cost — critical on RPi 5.

    Phase 0 (ROS 2 readiness):
        ``device`` is now an explicit parameter.  The caller (e.g. a
        ROS 2 node) decides the device at startup rather than having
        the constructor perform a blocking CUDA check.

    Parameters
    ----------
    confidence : float
        YOLO confidence threshold (default from config).
    device : str
        Inference device: "cpu" (default, safe for RPi 5) or "cuda".
    """

    def __init__(
        self,
        confidence: float = CONFIDENCE_THRESHOLD,
        device: str = "cpu",
    ):
        self._confidence = confidence
        self._device = device
        self._coco = None
        self._custom = None
        self._coco_names: dict = {}
        self._custom_names: dict = {}

        if not _HAS_ULTRALYTICS:
            logger.warning("[DualDetector] No ultralytics — detection disabled.")
            return

        # ── Load COCO model ────────────────────────────────────────
        if os.path.isfile(MODEL_COCO_PATH):
            logger.info(f"Loading COCO model: {MODEL_COCO_PATH}")
            self._coco = YOLO(MODEL_COCO_PATH)
            self._coco_names = self._coco.names
            logger.info(
                f"COCO model ready — {len(self._coco_names)} classes"
            )
        else:
            logger.warning(f"COCO model not found: {MODEL_COCO_PATH}")

        # ── Load custom model ──────────────────────────────────────
        if os.path.isfile(MODEL_CUSTOM_PATH):
            logger.info(f"Loading custom model: {MODEL_CUSTOM_PATH}")
            self._custom = YOLO(MODEL_CUSTOM_PATH)
            self._custom_names = self._custom.names
            logger.info(
                f"Custom model ready — "
                f"{len(self._custom_names)} classes: "
                f"{list(self._custom_names.values())}"
            )
        else:
            logger.warning(f"Custom model not found: {MODEL_CUSTOM_PATH}")

        logger.info(f"Inference device: {self._device}")

        # ── Alternation state ──────────────────────────────────────
        self._frame_idx = 0
        self._cached_coco: list[dict] = []
        self._cached_custom: list[dict] = []

    def detect(self, frame: np.ndarray) -> list[dict]:
        """Run detection on *frame*, alternating models each call.

        Parameters
        ----------
        frame : np.ndarray
            BGR image from the camera.

        Returns
        -------
        list[dict]
            Each dict has keys:
            - ``label``  (str)   : class name
            - ``conf``   (float) : confidence 0–1
            - ``bbox``   (tuple) : (x1, y1, x2, y2) absolute pixel coords
            - ``cx``     (float) : bounding-box centre X in pixels
            - ``cy``     (float) : bounding-box centre Y in pixels
            - ``source`` (str)   : "coco" or "custom"
        """
        if not _HAS_ULTRALYTICS:
            return []

        if self._frame_idx % 2 == 0:
            # Even frame → run custom model (hazards first)
            if self._custom is not None:
                self._cached_custom = self._run_model(
                    self._custom, self._custom_names, frame,
                    source_tag="custom", filter_labels=False,
                )
        else:
            # Odd frame → run COCO model
            if self._coco is not None:
                self._cached_coco = self._run_model(
                    self._coco, self._coco_names, frame,
                    source_tag="coco", filter_labels=True,
                )

        self._frame_idx += 1

        # Custom results first (hazards are higher priority)
        return self._cached_custom + self._cached_coco

    def detect_both(self, frame: np.ndarray) -> list[dict]:
        """Run BOTH models on the same frame (slower, more thorough).

        Use this when you need complete detection on a single frame,
        e.g., for snapshot analysis.
        """
        if not _HAS_ULTRALYTICS:
            return []

        dets_custom = []
        dets_coco = []

        if self._custom is not None:
            dets_custom = self._run_model(
                self._custom, self._custom_names, frame,
                source_tag="custom", filter_labels=False,
            )

        if self._coco is not None:
            dets_coco = self._run_model(
                self._coco, self._coco_names, frame,
                source_tag="coco", filter_labels=True,
            )

        return dets_custom + dets_coco

    def _run_model(
        self,
        model,
        names: dict,
        frame: np.ndarray,
        source_tag: str,
        filter_labels: bool,
    ) -> list[dict]:
        """Run a single YOLO model and parse results."""
        try:
            results = model.predict(
                source=frame,
                conf=self._confidence,
                device=self._device,
                verbose=False,
            )
        except Exception as e:
            logger.warning(f"YOLO inference error ({source_tag}): {e}")
            return []

        detections = []
        for result in results:
            if result.boxes is None:
                continue
            for box_data in result.boxes:
                cls_id = int(box_data.cls[0])
                label = names.get(cls_id, f"class_{cls_id}")

                # Skip irrelevant COCO classes
                if filter_labels and label not in RELEVANT_COCO_LABELS:
                    continue

                conf = float(box_data.conf[0])
                xyxy = box_data.xyxy[0].cpu().numpy()
                x1, y1, x2, y2 = map(float, xyxy)
                cx = (x1 + x2) / 2.0
                cy = (y1 + y2) / 2.0

                detections.append({
                    "label": label,
                    "conf": conf,
                    "bbox": (x1, y1, x2, y2),
                    "cx": cx,
                    "cy": cy,
                    "source": source_tag,
                })

        return detections

    @property
    def ready(self) -> bool:
        """True if at least one YOLO model loaded successfully.

        Use this in ROS 2 node health checks before calling detect().
        """
        return self._coco is not None or self._custom is not None

    def reset_cache(self) -> None:
        """Clear cached inter-frame detections.

        Call this when the ROS 2 node is paused, deactivated, or
        restarted so stale results from the previous session are not
        merged into the first frame of the new session.
        """
        self._frame_idx = 0
        self._cached_coco = []
        self._cached_custom = []
        logger.debug("[DualDetector] Cache cleared.")

    @staticmethod
    def _cuda_ok() -> bool:
        """Check for CUDA availability without importing torch at module level."""
        try:
            import torch
            return torch.cuda.is_available()
        except ImportError:
            return False
