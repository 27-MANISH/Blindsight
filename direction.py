"""
Direction Detection — step_hardware
=======================================
Utilities for determining the horizontal position and direction of
detected obstacles, and building natural-language announcements.

Consolidated from step_1 (realtime_assistant.py) and step_2 (main.py).

Public API
----------
    get_direction(bbox, frame_shape) → "left" | "front" | "right"
    get_direction_phrase(direction)  → "on your left" | "in front" | …
    build_announcement(label, distance_cm, direction) → str
"""

import logging

logger = logging.getLogger("step_hardware")


# ═══════════════════════════════════════════════════════════════════════
# Direction Detection
# ═══════════════════════════════════════════════════════════════════════
def get_direction(bbox: tuple, frame_shape: tuple) -> str:
    """Determine the horizontal position of a detected object.

    Splits the frame into three equal vertical strips:
        [0 … w/3)     → "left"
        [w/3 … 2w/3)  → "front"
        [2w/3 … w]    → "right"

    Parameters
    ----------
    bbox : tuple
        (x1, y1, x2, y2) bounding box coordinates.
    frame_shape : tuple
        (height, width, channels) of the frame.

    Returns
    -------
    str
        "left", "front", or "right".
    """
    x1, y1, x2, y2 = bbox
    cx = (x1 + x2) / 2
    frame_w = frame_shape[1]
    third = frame_w / 3

    if cx < third:
        return "left"
    elif cx < 2 * third:
        return "front"
    else:
        return "right"


# ═══════════════════════════════════════════════════════════════════════
# Direction Phrases
# ═══════════════════════════════════════════════════════════════════════
_DIRECTION_PHRASES = {
    "left":  "on your left",
    "front": "in front",
    "right": "on your right",
}


def get_direction_phrase(direction: str) -> str:
    """Convert a direction keyword to a spoken phrase.

    Parameters
    ----------
    direction : str
        One of "left", "front", "right".

    Returns
    -------
    str
        Human-readable phrase, e.g. "on your left".
    """
    return _DIRECTION_PHRASES.get(direction, "ahead")


# ═══════════════════════════════════════════════════════════════════════
# Announcement Builder
# ═══════════════════════════════════════════════════════════════════════
def build_announcement(
    label: str,
    distance_cm: float,
    direction: str,
    warning_threshold_cm: float = 50.0,
    announce_threshold_cm: float = 150.0,
) -> str:
    """Build a natural-language announcement for a detection.

    The message urgency varies based on distance:
        < 50 cm   → "Warning! <label> <direction>, <dist> meters"
        < 150 cm  → "<label> <direction>, <dist> meters"
        >= 150 cm → "<label> detected <direction>"

    Parameters
    ----------
    label : str
        Object class name (underscores are replaced with spaces).
    distance_cm : float
        Estimated distance to the object in centimetres.
    direction : str
        "left", "front", or "right".
    warning_threshold_cm : float
        Distance below which a "Warning!" prefix is added.
    announce_threshold_cm : float
        Distance below which the metric distance is spoken.

    Returns
    -------
    str
        Human-readable announcement string.
    """
    label_clean = label.replace("_", " ")
    direction_phrase = get_direction_phrase(direction)
    dist_m = distance_cm / 100.0

    if distance_cm < warning_threshold_cm:
        return f"Warning! {label_clean} {direction_phrase}, {dist_m:.1f} meters"
    elif distance_cm < announce_threshold_cm:
        return f"{label_clean} {direction_phrase}, {dist_m:.1f} meters"
    else:
        return f"{label_clean} detected {direction_phrase}"


def build_combined_announcement(detections: list[dict], max_items: int = 3) -> str:
    """Combine multiple detection announcements into a single sentence.

    Parameters
    ----------
    detections : list[dict]
        Each dict must have "label", "distance_cm", and "direction".
    max_items : int
        Maximum number of items to include (default: 3).

    Returns
    -------
    str
        Combined announcement, e.g. "pothole in front, 0.4 meters. person on your left".
    """
    parts = []
    for det in detections[:max_items]:
        announcement = build_announcement(
            label=det["label"],
            distance_cm=det["distance_cm"],
            direction=det["direction"],
        )
        parts.append(announcement)

    return ". ".join(parts)
