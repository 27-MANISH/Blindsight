"""
Intent Engine — 3-Tier Query Router
=======================================
Classifies user transcripts via regex (Tier 1), routes unmatched
queries to Gemma3 (Tier 2), then Claude API (Tier 3) as fallback.

Tier 1 intents (instant, <5ms):
    DESCRIBE   — "what's in front", "describe", "scan"
    WHERE_AM_I — "where am I", "what room", "my location"
    NAVIGATE   — "take me to X", "go to X"
    REPEAT     — "repeat", "say again"
    STOP       — "stop", "quiet", "silence"
    GENERAL    — everything else -> Tier 2 -> Tier 3

Phase 0 changes (ROS 2 readiness):
    - All internal ``threading.Thread`` spawning has been removed.
    - ``handle()`` is now fully synchronous (safe for Tier 1 paths).
    - ``handle_async(transcript, executor)`` submits Tier 2/3 work to
      an external executor supplied by the caller (e.g. a ROS 2 node's
      thread pool), so the ROS 2 executor remains in full control of
      all threading.
"""

from __future__ import annotations
import re, logging, difflib
from concurrent.futures import Executor
from enum import Enum, auto
from typing import Callable, Optional
from env_snapshot import LiveEnvironment, EnvironmentSnapshot
from tier2_llm import Tier2LLM

logger = logging.getLogger("step_hardware")

_HAS_ANTHROPIC = False
try:
    import anthropic; _HAS_ANTHROPIC = True
except ImportError:
    logger.debug("anthropic not installed — Tier 3 disabled.")


class IntentType(Enum):
    DESCRIBE = auto()
    WHERE_AM_I = auto()
    NAVIGATE = auto()
    REPEAT = auto()
    STOP = auto()
    GENERAL = auto()


# ═══════════════════════════════════════════════════════════════════════
# Regex patterns for Tier 1 classification
# ═══════════════════════════════════════════════════════════════════════
_PATTERNS: list[tuple[IntentType, re.Pattern]] = [
    (IntentType.DESCRIBE, re.compile(
        r"\b(what(?:'s|\s+is)?\s+(?:in\s+front|ahead|around|there)"
        r"|describe|scan"
        r"|what\s+do\s+you\s+see|look\s+around)\b", re.I)),
    (IntentType.WHERE_AM_I, re.compile(
        r"\b(where\s+am\s+i|what\s+room|my\s+location|current\s+location|"
        r"where\s+are\s+we)\b", re.I)),
    (IntentType.NAVIGATE, re.compile(
        r"\b(take\s+me\s+to|go\s+to|navigate\s+to|head\s+to|"
        r"bring\s+me\s+to)\s+(.+)", re.I)),
    (IntentType.REPEAT, re.compile(
        r"\b(repeat|say\s+again|what\s+did\s+you\s+say|pardon)\b", re.I)),
    (IntentType.STOP, re.compile(
        r"\b(stop|quiet|silence|pause|mute|shut\s+up)\b", re.I)),
]

CLAUDE_SYSTEM_PROMPT = (
    "You are the voice assistant in a wearable navigation aid "
    "for a visually impaired person. You have real-time sensor data from "
    "YOLO object detection and a distance sensor.\n\n"
    "Rules:\n"
    "- Responses must be under 40 words — they are spoken aloud.\n"
    "- Lead with safety-critical information first.\n"
    "- Use directions: left, right, front. No visual metaphors.\n"
    "- Never say \"based on the data\" or \"according to my sensors\" — speak naturally.\n"
    "- If environment is safe and clear, say so confidently.\n"
    "- Never ask clarifying questions — give the best answer possible."
)


def classify(transcript: str) -> tuple[IntentType, Optional[str]]:
    """Classify transcript into an intent type + optional payload."""
    text = transcript.strip()
    for intent_type, pattern in _PATTERNS:
        m = pattern.search(text)
        if m:
            payload = None
            if intent_type == IntentType.NAVIGATE:
                # Extract destination from the capture group
                payload = m.group(2).strip().rstrip(".")
            return intent_type, payload
    return IntentType.GENERAL, None


class IntentEngine:
    """3-tier intent classifier and response router.

    Parameters
    ----------
    live_env : LiveEnvironment
        Shared environment state.
    tier2 : Tier2LLM
        Gemma3 1B interface.
    anthropic_api_key : str
        Claude API key (empty = Tier 3 disabled).
    on_response : Callable[[str], None]
        Called with the final text to speak.
    on_stop : Callable or None
        Called when user says "stop".
    on_navigate : Callable[[str], None] or None
        Called with target string when user says "go to X".
    """

    def __init__(self, live_env: LiveEnvironment, tier2: Tier2LLM,
                 anthropic_api_key: str = "",
                 on_response: Callable[[str], None] = lambda t: None,
                 on_stop: Optional[Callable[[], None]] = None,
                 on_navigate: Optional[Callable[[str], None]] = None):
        self._env = live_env
        self._tier2 = tier2
        self._api_key = anthropic_api_key
        self._on_response = on_response
        self._on_stop = on_stop
        self._on_navigate = on_navigate
        self._last_response: str = ""

    def handle(self, transcript: str) -> None:
        """Classify and route transcript through the 3-tier system.

        Tier 1 intents are handled inline (synchronous, <5 ms).
        GENERAL intents fall through to ``handle_async`` — but here
        they are executed synchronously (blocking) so that the caller
        without an executor still gets a response.

        For non-blocking Tier 2/3, use ``handle_async()`` instead.
        """
        if not transcript or not transcript.strip():
            self._on_response("I didn't catch that. Please try again.")
            return

        intent, payload = classify(transcript)
        snap = self._env.snapshot()
        logger.info(f"Intent: {intent.name}, payload={payload}")

        if intent == IntentType.DESCRIBE:
            resp = self._build_describe(snap)
            self._respond(resp)
        elif intent == IntentType.WHERE_AM_I:
            resp = self._build_where(snap)
            self._respond(resp)
        elif intent == IntentType.NAVIGATE:
            if self._on_navigate and payload:
                self._on_navigate(payload)
                resp = f"Navigating to {payload}."
            else:
                resp = "Navigation is not active right now."
            self._respond(resp)
        elif intent == IntentType.REPEAT:
            resp = self._last_response if self._last_response else "Nothing to repeat."
            self._respond(resp)
        elif intent == IntentType.STOP:
            if self._on_stop:
                self._on_stop()
            self._respond("Announcements paused.")
        elif intent == IntentType.GENERAL:
            # Synchronous fallback — blocks the caller.
            self._handle_general(transcript, snap, executor=None)

    def handle_async(
        self,
        transcript: str,
        executor: Executor,
    ) -> None:
        """Classify and route transcript, running Tier 2/3 in *executor*.

        Tier 1 intents are handled inline (no thread needed).
        Tier 2 / Tier 3 work is submitted to *executor* so the caller
        (e.g. a ROS 2 node) owns the thread lifecycle.

        Parameters
        ----------
        transcript : str
            Raw transcription from Whisper/Vosk.
        executor : concurrent.futures.Executor
            Thread pool or process pool supplied by the caller.
        """
        if not transcript or not transcript.strip():
            self._on_response("I didn't catch that. Please try again.")
            return

        intent, payload = classify(transcript)
        snap = self._env.snapshot()
        logger.info(f"Intent: {intent.name}, payload={payload}")

        if intent == IntentType.DESCRIBE:
            self._respond(self._build_describe(snap))
        elif intent == IntentType.WHERE_AM_I:
            self._respond(self._build_where(snap))
        elif intent == IntentType.NAVIGATE:
            if self._on_navigate and payload:
                self._on_navigate(payload)
                self._respond(f"Navigating to {payload}.")
            else:
                self._respond("Navigation is not active right now.")
        elif intent == IntentType.REPEAT:
            self._respond(
                self._last_response if self._last_response else "Nothing to repeat."
            )
        elif intent == IntentType.STOP:
            if self._on_stop:
                self._on_stop()
            self._respond("Announcements paused.")
        elif intent == IntentType.GENERAL:
            # Submit Tier 2/3 to the caller-supplied executor.
            executor.submit(self._handle_general, transcript, snap, executor)

    def _respond(self, text: str) -> None:
        """Deliver response and store for REPEAT."""
        self._last_response = text
        self._on_response(text)

    # ── Tier 1 response builders ───────────────────────────────────
    def _build_describe(self, snap: EnvironmentSnapshot) -> str:
        """Build a natural-language description from live detections."""
        if not snap.detections:
            return "The path ahead appears clear."

        # Sort by distance, closest first
        dets = sorted(snap.detections, key=lambda d: d.distance_cm)
        parts = []
        for det in dets[:3]:
            dist_m = det.distance_cm / 100.0
            label = det.label.replace("_", " ")
            if det.direction == "front":
                parts.append(f"{label} {dist_m:.1f} metres ahead")
            else:
                parts.append(f"{label} {dist_m:.1f} metres to your {det.direction}")

        return ", ".join(parts) + "."

    def _build_where(self, snap: EnvironmentSnapshot) -> str:
        """Build a location response from navigation state."""
        if not snap.current_waypoint:
            return "Navigation is not active. I am in detection-only mode."

        resp = f"You are near {snap.current_waypoint}."
        if snap.next_waypoint:
            resp += f" Heading toward {snap.next_waypoint}."
        if snap.suggested_turn != "straight":
            resp += f" Turn {snap.suggested_turn}."
        return resp

    # ── Tier 2 + 3 routing ─────────────────────────────────────────
    def _handle_general(
        self,
        transcript: str,
        snap: EnvironmentSnapshot,
        executor: Optional[Executor] = None,
    ) -> None:
        """Try Tier 2 (Gemma3), escalate to Tier 3 (Claude) if needed.

        When *executor* is provided (via ``handle_async``), Tier 3 is
        submitted back to the same executor rather than spawning a raw
        daemon thread.  When *executor* is None (``handle`` sync path),
        Tier 3 runs inline (blocking).
        """
        # Try Tier 2 first
        if self._tier2.is_available():
            t2 = self._tier2.query(transcript, snap)
            if t2 != "ESCALATE":
                self._respond(t2)
                return

        # Tier 3: Claude API
        if self._api_key and _HAS_ANTHROPIC:
            if executor is not None:
                executor.submit(self._call_claude, transcript, snap)
            else:
                # Synchronous path (called from handle())
                self._call_claude(transcript, snap)
        else:
            # Final fallback: local describe
            fallback = "I can't reach the assistant. " + self._build_describe(snap)
            self._respond(fallback)

    def _call_claude(self, transcript: str, snap: EnvironmentSnapshot):
        """Call Claude API (Tier 3) — runs in background thread."""
        context = snap.to_prompt_context()
        user_msg = f"Environment: {context}\n\nUser asks: \"{transcript}\""

        try:
            client = anthropic.Anthropic(api_key=self._api_key)
            message = client.messages.create(
                model="claude-sonnet-4-20250514",
                max_tokens=150,
                system=CLAUDE_SYSTEM_PROMPT,
                messages=[{"role": "user", "content": user_msg}],
            )
            text = message.content[0].text.strip()
            if text:
                self._respond(text)
            else:
                self._respond("I can't reach the assistant. " + self._build_describe(snap))
        except Exception as e:
            logger.debug(f"Claude API error: {e}")
            self._respond("I can't reach the assistant. " + self._build_describe(snap))
