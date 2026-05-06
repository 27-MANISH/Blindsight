"""
Environment Snapshot — step_hardware
=======================================
Thread-safe shared environment state written every frame by the
obstacle detection pipeline and read on demand by the dialog system.

This module has ZERO imports from the rest of the project — it is the
dependency root that other modules import from, never the reverse.

Public API
----------
    from env_snapshot import live_env, Detection, EnvironmentSnapshot

    # Writer side (obstacle_detector.py):
    live_env.update(detections=[...], current_waypoint="Lab 3", ...)
    live_env.log_alert("Person ahead, 1.2 metres")

    # Reader side (intent_engine.py):
    snap = live_env.snapshot()          # frozen, thread-safe copy
    prompt = snap.to_prompt_context()   # compact LLM context string
"""

from __future__ import annotations

import time
import copy
import threading
from dataclasses import dataclass, field
from typing import List, Optional


# ═══════════════════════════════════════════════════════════════════════
# Data classes — immutable after creation (safe to pass across threads)
# ═══════════════════════════════════════════════════════════════════════

@dataclass(frozen=True)
class Detection:
    """A single detected object in the current frame."""
    label: str
    distance_cm: float        # from distance_sensor or heuristic
    direction: str            # "front" | "left" | "right"
    confidence: float
    source: str               # "coco" | "custom"
    timestamp: float = 0.0    # time.time() when detected


@dataclass(frozen=True)
class EnvironmentSnapshot:
    """Immutable snapshot of the environment at a point in time.

    Created by ``LiveEnvironment.snapshot()`` — safe to pass to any
    thread without locks.
    """
    detections: List[Detection] = field(default_factory=list)
    current_waypoint: Optional[str] = None
    next_waypoint: Optional[str] = None
    path_deviation_cm: float = 0.0
    path_deviation_direction: str = "none"   # "left" | "right" | "none"
    suggested_turn: str = "straight"         # "left" | "right" | "straight"
    recent_alerts: List[str] = field(default_factory=list)  # with age info
    timestamp: float = 0.0

    def to_prompt_context(self) -> str:
        """Render snapshot as compact natural language for LLM context.

        Kept under 120 tokens for fast inference on Gemma3 1B.
        Format is terse but human-readable — designed for an LLM
        that has been instructed to interpret sensor data.
        """
        parts: list[str] = []

        # ── Detections ─────────────────────────────────────────────
        if self.detections:
            obj_strs = []
            # Limit to top 5 closest detections to stay under token budget
            sorted_dets = sorted(self.detections, key=lambda d: d.distance_cm)
            for det in sorted_dets[:5]:
                dist_m = det.distance_cm / 100.0
                obj_strs.append(
                    f"{det.label} ({dist_m:.1f}m, {det.direction}, "
                    f"{det.confidence:.0%})"
                )
            parts.append("Objects: " + "; ".join(obj_strs) + ".")
        else:
            parts.append("Objects: none detected.")

        # ── Navigation state ───────────────────────────────────────
        if self.current_waypoint:
            nav = f"Location: near {self.current_waypoint}."
            if self.next_waypoint:
                nav += f" Next: {self.next_waypoint}."
            if self.suggested_turn != "straight":
                nav += f" Turn {self.suggested_turn}."
            if self.path_deviation_cm > 10:
                nav += (
                    f" Off-path {self.path_deviation_cm:.0f}cm "
                    f"to the {self.path_deviation_direction}."
                )
            parts.append(nav)

        # ── Recent alerts ──────────────────────────────────────────
        if self.recent_alerts:
            # Only include last 2 alerts to save tokens
            alerts = self.recent_alerts[-2:]
            parts.append("Recent alerts: " + "; ".join(alerts) + ".")

        return " ".join(parts)


# ═══════════════════════════════════════════════════════════════════════
# LiveEnvironment — mutable, thread-safe state container
# ═══════════════════════════════════════════════════════════════════════

# How long to keep alert history (seconds)
_ALERT_MAX_AGE_S = 30.0


class LiveEnvironment:
    """Thread-safe mutable environment state.

    Written every frame by ``obstacle_detector.py``, read on demand
    by ``intent_engine.py`` and ``dialog_manager.py``.

    All public methods acquire ``self._lock`` — callers never need
    to worry about thread safety.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._detections: List[Detection] = []
        self._current_waypoint: Optional[str] = None
        self._next_waypoint: Optional[str] = None
        self._path_deviation_cm: float = 0.0
        self._path_deviation_direction: str = "none"
        self._suggested_turn: str = "straight"
        self._alert_log: list[tuple[float, str]] = []  # (timestamp, text)
        self._last_update: float = 0.0

    def update(
        self,
        detections: List[Detection],
        current_waypoint: Optional[str] = None,
        next_waypoint: Optional[str] = None,
        path_deviation_cm: float = 0.0,
        path_deviation_direction: str = "none",
        suggested_turn: str = "straight",
    ) -> None:
        """Replace the current environment state (called every frame).

        Parameters
        ----------
        detections : List[Detection]
            Current frame's detected objects.
        current_waypoint : str or None
            Label of the nearest waypoint on the route.
        next_waypoint : str or None
            Label of the next waypoint ahead.
        path_deviation_cm : float
            How far off the recorded route the user is (cm).
        path_deviation_direction : str
            Which side they've drifted to ("left", "right", "none").
        suggested_turn : str
            Recommended turn direction ("left", "right", "straight").
        """
        now = time.time()
        with self._lock:
            self._detections = detections
            self._current_waypoint = current_waypoint
            self._next_waypoint = next_waypoint
            self._path_deviation_cm = path_deviation_cm
            self._path_deviation_direction = path_deviation_direction
            self._suggested_turn = suggested_turn
            self._last_update = now
            # Prune stale alerts
            self._alert_log = [
                (ts, txt) for ts, txt in self._alert_log
                if now - ts < _ALERT_MAX_AGE_S
            ]

    def log_alert(self, text: str) -> None:
        """Record an auto-announcement for the recent-alerts log.

        Called by ``dialog_manager.auto_announce()`` so that the LLM
        knows what has already been said recently.
        """
        now = time.time()
        with self._lock:
            self._alert_log.append((now, text))
            # Prune stale entries
            self._alert_log = [
                (ts, txt) for ts, txt in self._alert_log
                if now - ts < _ALERT_MAX_AGE_S
            ]

    def snapshot(self) -> EnvironmentSnapshot:
        """Return an immutable copy of the current state.

        Safe to pass across threads — no locks needed after creation.
        """
        now = time.time()
        with self._lock:
            # Build age-annotated alert strings
            recent = []
            for ts, txt in self._alert_log:
                age_s = int(now - ts)
                recent.append(f"{txt} ({age_s}s ago)")

            return EnvironmentSnapshot(
                detections=list(self._detections),  # shallow copy of frozen items
                current_waypoint=self._current_waypoint,
                next_waypoint=self._next_waypoint,
                path_deviation_cm=self._path_deviation_cm,
                path_deviation_direction=self._path_deviation_direction,
                suggested_turn=self._suggested_turn,
                recent_alerts=recent,
                timestamp=self._last_update,
            )


# ═══════════════════════════════════════════════════════════════════════
# Module-level singleton — imported everywhere as `live_env`
# ═══════════════════════════════════════════════════════════════════════
live_env = LiveEnvironment()
