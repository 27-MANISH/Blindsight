"""
Shared Utilities — step_hardware
===================================
Common helpers used across all modules:

- IoU computation for bounding-box overlap
- Cross-model duplicate detection filtering
- Logging setup
- Graceful shutdown signal handler
"""

import signal
import logging
from typing import Callable

import numpy as np

from config import IOU_DUPLICATE_THRESHOLD


# ═══════════════════════════════════════════════════════════════════════
# Logging
# ═══════════════════════════════════════════════════════════════════════
def setup_logging(level: int = logging.INFO) -> logging.Logger:
    """Configure and return a logger for the assistive system.

    Logs to both console and a file (``step_hardware.log``).
    """
    logger = logging.getLogger("step_hardware")
    if logger.handlers:
        return logger  # already configured

    logger.setLevel(level)
    formatter = logging.Formatter(
        "%(asctime)s [%(levelname)s] %(name)s — %(message)s",
        datefmt="%H:%M:%S",
    )

    # Console handler
    ch = logging.StreamHandler()
    ch.setLevel(level)
    ch.setFormatter(formatter)
    logger.addHandler(ch)

    # File handler
    try:
        import os
        log_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "step_hardware.log"
        )
        fh = logging.FileHandler(log_path, mode="a")
        fh.setLevel(level)
        fh.setFormatter(formatter)
        logger.addHandler(fh)
    except Exception:
        pass  # skip file logging if path is not writable

    return logger


# ═══════════════════════════════════════════════════════════════════════
# IoU — Intersection over Union
# ═══════════════════════════════════════════════════════════════════════
def iou(box_a: tuple, box_b: tuple) -> float:
    """Compute Intersection-over-Union for two (x1, y1, x2, y2) boxes.

    Parameters
    ----------
    box_a, box_b : tuple
        Bounding boxes as (x1, y1, x2, y2).

    Returns
    -------
    float
        IoU value in [0, 1].
    """
    xa = max(box_a[0], box_b[0])
    ya = max(box_a[1], box_b[1])
    xb = min(box_a[2], box_b[2])
    yb = min(box_a[3], box_b[3])
    inter = max(0, xb - xa) * max(0, yb - ya)
    area_a = (box_a[2] - box_a[0]) * (box_a[3] - box_a[1])
    area_b = (box_b[2] - box_b[0]) * (box_b[3] - box_b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


# ═══════════════════════════════════════════════════════════════════════
# Duplicate Detection Filtering (cross-model)
# ═══════════════════════════════════════════════════════════════════════
def filter_duplicate_detections(
    detections: list[dict],
    iou_thresh: float = IOU_DUPLICATE_THRESHOLD,
) -> list[dict]:
    """Remove near-duplicate boxes across the two YOLO models.

    When a COCO detection overlaps heavily with a custom detection,
    keep the **custom** one (it is more domain-specific and relevant).

    Parameters
    ----------
    detections : list[dict]
        Each dict must have ``"bbox"`` (x1, y1, x2, y2) and
        ``"source"`` ("coco" or "custom").
    iou_thresh : float
        IoU above this value → treat as duplicate.

    Returns
    -------
    list[dict]
        Filtered detections with duplicates removed.
    """
    keep: list[dict] = []
    for det in detections:
        is_dup = False
        for i, kept in enumerate(keep):
            if iou(det["bbox"], kept["bbox"]) > iou_thresh:
                # Prefer custom over coco
                if det["source"] == "custom" and kept["source"] == "coco":
                    keep[i] = det  # replace coco with custom
                is_dup = True
                break
        if not is_dup:
            keep.append(det)
    return keep


# ═══════════════════════════════════════════════════════════════════════
# Graceful Shutdown
# ═══════════════════════════════════════════════════════════════════════
_cleanup_callbacks: list[Callable] = []


def register_cleanup(callback: Callable) -> None:
    """Register a cleanup function to be called on SIGINT / SIGTERM.

    Parameters
    ----------
    callback : Callable
        A no-argument function (e.g., ``gpio_cleanup``, ``camera.stop``).
    """
    _cleanup_callbacks.append(callback)


def _signal_handler(signum, frame):
    """Handle SIGINT/SIGTERM — run all registered cleanup callbacks."""
    logger = logging.getLogger("step_hardware")
    logger.info(f"Signal {signum} received — cleaning up …")
    for cb in _cleanup_callbacks:
        try:
            cb()
        except Exception as e:
            logger.warning(f"Cleanup error: {e}")
    raise SystemExit(0)


def install_signal_handlers() -> None:
    """Install SIGINT and SIGTERM handlers for graceful shutdown."""
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)
