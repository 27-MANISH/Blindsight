"""
Dialog Manager — Duplex Voice Interaction Orchestrator
========================================================
Top-level state machine that owns VoiceListener + IntentEngine.
Gates auto-announcements during voice interaction.

State machine:
    IDLE -> [button press] -> LISTENING -> [release] -> PROCESSING
    PROCESSING -> [response ready] -> RESPONDING -> [cooldown] -> IDLE

Auto obstacle announcements are SUPPRESSED during LISTENING, PROCESSING,
and RESPONDING states. They resume after cooldown completes.

Phase 0 changes (ROS 2 readiness):
    - The internal ``threading.Thread`` that drove the IDLE transition
      timer has been removed. Instead, ``transition_to_idle()`` is a
      public method that a ROS 2 one-shot timer callback can invoke
      after the response cooldown expires.
    - Public ``state`` property for ROS 2 nodes to publish state
      transitions to a topic without accessing private members.
    - ``on_state_change`` callback hook fires on every state change.
"""

from __future__ import annotations
import time, logging, threading
from enum import Enum, auto
from typing import Callable, Optional

from env_snapshot import LiveEnvironment, live_env as _default_env
from voice_listener import VoiceListener
from tier2_llm import Tier2LLM
from intent_engine import IntentEngine

logger = logging.getLogger("step_hardware")

try:
    import psutil
    TOTAL_RAM_GB = psutil.virtual_memory().total / (1024**3)
except ImportError:
    TOTAL_RAM_GB = 8.0  # assume sufficient if psutil missing

from config import ON_PI


class DialogState(Enum):
    IDLE = auto()
    LISTENING = auto()
    PROCESSING = auto()
    RESPONDING = auto()


class DialogManager:
    """Duplex voice interaction orchestrator.

    Parameters
    ----------
    button_pin : int
        BCM GPIO pin for push-to-talk (active LOW).
    vosk_model_path : str
        Path to Vosk model directory.
    whisper_model_size : str
        Whisper model size ("small.en", "base.en").
    anthropic_api_key : str
        Claude API key (empty = Tier 3 disabled).
    speaker_fn : Callable[[str], None]
        Function to speak text (typically speaker.say).
    live_env : LiveEnvironment or None
        Shared environment state (uses module singleton if None).
    tier2_host : str
        llama.cpp server host.
    tier2_port : int
        llama.cpp server port.
    on_navigate : Callable[[str], None] or None
        Called when user says "go to X".
    listen_feedback : bool
        If True, say "Listening" on button press.
    response_cooldown : float
        Seconds before auto-announcements resume after response.
    stop_cooldown : float
        Seconds of silence after "stop" command.
    """

    def __init__(
        self,
        button_pin: int = 17,
        vosk_model_path: str = "",
        whisper_model_size: str = "small.en",
        anthropic_api_key: str = "",
        speaker_fn: Callable[[str], None] = lambda t: None,
        live_env: Optional[LiveEnvironment] = None,
        tier2_host: str = "127.0.0.1",
        tier2_port: int = 8080,
        on_navigate: Optional[Callable[[str], None]] = None,
        listen_feedback: bool = True,
        response_cooldown: float = 2.0,
        stop_cooldown: float = 10.0,
        on_state_change: Optional[Callable[[str], None]] = None,
    ):
        self._speaker_fn = speaker_fn
        self._env = live_env or _default_env
        self._listen_feedback = listen_feedback
        self._response_cooldown = response_cooldown
        self._stop_cooldown = stop_cooldown
        self._on_state_change = on_state_change

        # ── State machine ──────────────────────────────────────────
        self._state = DialogState.IDLE
        self._state_lock = threading.Lock()
        self._last_response_time: float = 0.0
        self._stop_until: float = 0.0  # time until auto-announce is muted

        # ── Tier 2 LLM ────────────────────────────────────────────
        # Skip Tier 2 on low-RAM devices (< 6GB)
        tier2_enabled = ON_PI and TOTAL_RAM_GB >= 6.0
        if not tier2_enabled:
            logger.info(
                f"Tier 2 disabled (RAM={TOTAL_RAM_GB:.1f}GB, "
                f"ON_PI={ON_PI}) — Tier 1 -> Tier 3"
            )
        self._tier2 = Tier2LLM(
            host=tier2_host, port=tier2_port
        ) if tier2_enabled else Tier2LLM(host="0.0.0.0", port=1)  # unreachable

        # ── Intent Engine ──────────────────────────────────────────
        self._engine = IntentEngine(
            live_env=self._env,
            tier2=self._tier2,
            anthropic_api_key=anthropic_api_key,
            on_response=self._on_response,
            on_stop=self._on_stop_command,
            on_navigate=on_navigate,
        )

        # ── Voice Listener ─────────────────────────────────────────
        self._listener = VoiceListener(
            button_pin=button_pin,
            vosk_model_path=vosk_model_path,
            whisper_model_size=whisper_model_size,
            on_transcript=self._on_transcript,
            on_listening_start=self._on_listening_start,
            on_listening_stop=self._on_listening_stop,
        )

    def start(self) -> None:
        """Start the voice listener and dialog system."""
        self._listener.start()
        logger.info("DialogManager started.")

    def stop(self) -> None:
        """Stop all components."""
        self._listener.stop()
        logger.info("DialogManager stopped.")

    # ── Public properties ──────────────────────────────────────────
    @property
    def state(self) -> DialogState:
        """Current dialog state (thread-safe read).

        ROS 2 nodes can publish this on a topic to reflect the dialog
        state without accessing private members.
        """
        with self._state_lock:
            return self._state

    def transition_to_idle(self) -> None:
        """Transition from RESPONDING back to IDLE.

        In the original code this was done by an internal daemon thread
        sleeping for ``response_cooldown`` seconds.  In ROS 2, the node
        should create a one-shot timer with the same duration and call
        this method in its callback, keeping the ROS 2 executor in full
        control of all scheduled work.
        """
        with self._state_lock:
            if self._state == DialogState.RESPONDING:
                self._state = DialogState.IDLE
                logger.info("State -> IDLE")
                if self._on_state_change:
                    self._on_state_change("IDLE")

    # ── Auto-announce gate (used by obstacle_detector.py) ──────────
    def auto_announce(self, text: str) -> None:
        """Gate for auto obstacle announcements.

        Drop-in replacement for speaker.say() in obstacle_detector.py.
        Suppresses announcements during voice interaction and cooldown.
        """
        now = time.time()

        # Check STOP cooldown
        if now < self._stop_until:
            return

        # Check state
        with self._state_lock:
            if self._state != DialogState.IDLE:
                return

        # Check response cooldown
        if now - self._last_response_time < self._response_cooldown:
            return

        # Allowed — log alert and speak
        self._env.log_alert(text)
        self._speaker_fn(text)

    # ── Simulation (laptop testing) ────────────────────────────────
    def simulate_voice_query(self, text: str) -> None:
        """Skip recording/Whisper — inject text directly into intent engine."""
        logger.info(f"[simulate] Voice query: '{text}'")
        self._on_transcript(text)

    # ── State machine callbacks ────────────────────────────────────
    def _on_listening_start(self) -> None:
        """Called when button is pressed — start recording."""
        with self._state_lock:
            if self._state == DialogState.RESPONDING:
                # Don't interrupt an active response
                return
            self._state = DialogState.LISTENING

        if self._listen_feedback:
            self._speaker_fn("Listening")
        logger.info("State -> LISTENING")

    def _on_listening_stop(self) -> None:
        """Called when button is released — recording stopped."""
        with self._state_lock:
            if self._state == DialogState.LISTENING:
                self._state = DialogState.PROCESSING
        logger.info("State -> PROCESSING")

    def _on_transcript(self, text: str) -> None:
        """Called by VoiceListener with the transcribed text."""
        with self._state_lock:
            self._state = DialogState.PROCESSING

        if not text or not text.strip():
            self._on_response("I didn't catch that. Please try again.")
            return

        # Acknowledge before LLM processing
        self._speaker_fn("Got it.")
        logger.info(f"Processing query: '{text}'")

        # Route through intent engine (may call Tier 2/3 in background)
        self._engine.handle(text)

    def _on_response(self, text: str) -> None:
        """Called by IntentEngine with the final response to speak."""
        logger.info(f"Response: '{text}'")
        self._speaker_fn(text)
        self._last_response_time = time.time()

        with self._state_lock:
            self._state = DialogState.RESPONDING
            if self._on_state_change:
                self._on_state_change("RESPONDING")

        # NOTE: In the original code a daemon thread slept here and then
        # called transition_to_idle().  That thread is now gone.
        # The ROS 2 dialog_node must create a one-shot timer:
        #
        #   self.create_timer(
        #       self._response_cooldown,
        #       lambda: self._dialog.transition_to_idle(),
        #       ...
        #   )
        #
        # For backward-compatible (non-ROS) usage, fall back to a daemon
        # thread so existing laptop tests still work.
        if not getattr(self, '_ros_mode', False):
            def _fallback_idle():
                import time as _t
                _t.sleep(self._response_cooldown)
                self.transition_to_idle()
            threading.Thread(target=_fallback_idle, daemon=True).start()

    def _on_stop_command(self) -> None:
        """Called when user says 'stop' — mute auto-announcements."""
        self._stop_until = time.time() + self._stop_cooldown
        logger.info(f"Auto-announce muted for {self._stop_cooldown}s")
