"""
Non-Blocking Text-to-Speech — step_hardware
===============================================
Wraps pyttsx3 in a background daemon thread with "latest wins" semantics:

- ``say(text)`` never blocks the caller.
- If a new message arrives while the previous utterance is still
  playing, the pending queue is replaced so the *most recent*
  message is spoken next.
- Falls back to ``espeak-ng`` / ``espeak`` subprocess if pyttsx3 is
  unavailable (common on headless Raspberry Pi setups).
- Enforces a minimum gap (UTTERANCE_GAP_S) between successive
  utterances to prevent rapid-fire / overlapping speech.

Public API
----------
    speaker = Speaker()
    speaker.say("Person ahead, 2 meters")
    speaker.shutdown()
"""

import sys
import time
import queue
import logging
import threading
import subprocess

from config import TTS_RATE, TTS_VOLUME, GLOBAL_COOLDOWN_SECONDS

logger = logging.getLogger("step_hardware")

# Minimum silence between successive utterances (seconds)
UTTERANCE_GAP_S = GLOBAL_COOLDOWN_SECONDS        # re-use the 6-second config value

# ═══════════════════════════════════════════════════════════════════════
# TTS backend detection — prefer espeak-ng (better quality) over espeak
# ═══════════════════════════════════════════════════════════════════════
_HAS_PYTTSX3 = True
try:
    import pyttsx3
except ImportError:
    _HAS_PYTTSX3 = False
    logger.info(
        "pyttsx3 not installed — checking for espeak fallback. "
        "Install with: pip install pyttsx3"
    )

# Try espeak-ng first (clearer synthesis), then legacy espeak
_ESPEAK_CMD = None          # will be "espeak-ng" or "espeak" or None
_HAS_ESPEAK = False
if not _HAS_PYTTSX3:
    for cmd in ("espeak-ng", "espeak"):
        try:
            result = subprocess.run(
                [cmd, "--version"],
                capture_output=True, timeout=3,
            )
            if result.returncode == 0:
                _ESPEAK_CMD = cmd
                _HAS_ESPEAK = True
                break
        except (FileNotFoundError, subprocess.TimeoutExpired):
            continue

    if _HAS_ESPEAK:
        logger.info(f"Using {_ESPEAK_CMD} as TTS fallback.")
    else:
        logger.warning("No TTS engine available — speech disabled.")


class Speaker:
    """Thread-safe, non-blocking TTS with "latest wins" queue.

    Parameters
    ----------
    rate : int
        Speech rate in words per minute.
    volume : float
        Volume level (0.0 – 1.0).
    enabled : bool
        If False, all speech is silently dropped.
    """

    def __init__(
        self,
        rate: int = TTS_RATE,
        volume: float = TTS_VOLUME,
        enabled: bool = True,
    ):
        self.enabled = enabled
        self._rate = rate
        self._volume = volume

        # Determine backend
        if _HAS_PYTTSX3:
            self._backend = "pyttsx3"
        elif _HAS_ESPEAK:
            self._backend = "espeak"
        else:
            self._backend = "none"

        # Queue: maxsize=1 → "latest wins" semantics
        self._queue: queue.Queue = queue.Queue(maxsize=1)
        self._running = True

        # Start background worker
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

        backend_str = self._backend if self._backend != "none" else "DISABLED"
        logger.info(f"Speaker started (backend={backend_str}, rate={rate})")

    def say(self, text: str) -> None:
        """Queue *text* for speech (non-blocking).

        If a previous message is still pending, it is replaced by *text*
        so only the most recent instruction is spoken.
        """
        if not self.enabled or self._backend == "none":
            return

        if not self._running:
            return

        # Drop old pending message (latest wins)
        try:
            self._queue.get_nowait()
        except queue.Empty:
            pass

        try:
            self._queue.put_nowait(text)
        except queue.Full:
            pass

    def shutdown(self) -> None:
        """Stop the background worker gracefully."""
        self._running = False
        # Unblock the worker
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            pass
        self._thread.join(timeout=3)
        logger.info("Speaker shut down.")

    def _worker(self) -> None:
        """Background loop: wait for messages and speak them."""
        engine = None
        if self._backend == "pyttsx3":
            try:
                engine = pyttsx3.init()
                engine.setProperty("rate", self._rate)
                engine.setProperty("volume", self._volume)
                # Try to use a clearer English voice
                voices = engine.getProperty('voices')
                # Prefer an English female voice (often clearer)
                best = None
                for v in voices:
                    vid = v.id.lower()
                    if 'en' in vid and ('female' in vid or 'f1' in vid):
                        best = v.id; break
                if best is None:
                    for v in voices:
                        if 'en-us' in v.id.lower() or 'en_us' in v.id.lower():
                            best = v.id; break
                if best:
                    engine.setProperty('voice', best)
            except Exception as e:
                logger.warning(f"pyttsx3 init error: {e}, falling back to espeak")
                self._backend = "espeak" if _HAS_ESPEAK else "none"
                engine = None

        last_spoke = 0.0

        while self._running:
            try:
                text = self._queue.get(timeout=0.2)
            except queue.Empty:
                continue

            if text is None:
                break  # shutdown signal

            # Enforce minimum gap between utterances
            elapsed = time.time() - last_spoke
            if elapsed < UTTERANCE_GAP_S:
                time.sleep(UTTERANCE_GAP_S - elapsed)

            self._speak(text, engine)
            last_spoke = time.time()

        # Cleanup
        if engine is not None:
            try:
                engine.stop()
            except Exception:
                pass

    def _speak(self, text: str, engine) -> None:
        """Speak text using the active backend."""
        if self._backend == "pyttsx3" and engine is not None:
            try:
                engine.say(text)
                engine.runAndWait()
            except RuntimeError:
                # pyttsx3 re-entrant run-loop issue
                pass
            except Exception as e:
                logger.warning(f"pyttsx3 error: {e}")
        elif self._backend == "espeak":
            try:
                cmd = _ESPEAK_CMD or "espeak"
                subprocess.run(
                    [
                        cmd,
                        "-s", str(self._rate),   # speech speed
                        "-a", "200",              # amplitude (louder)
                        "-g", "10",               # word gap (10 × 10ms = clearer)
                        text,
                    ],
                    capture_output=True, timeout=15,
                )
            except Exception as e:
                logger.warning(f"espeak error: {e}")
